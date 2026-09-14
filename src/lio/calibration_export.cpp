#include "lio/calibration_export.h"
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <stdexcept>

namespace zjloc
{
CalibrationExport::CalibrationExport(const std::string &directory, bool mapping_outputs,
                                     double map_voxel_size, const Eigen::Matrix4d &main_from_aux)
    : directory_(directory), mapping_outputs_(mapping_outputs), map_voxel_size_(map_voxel_size)
{
    if (directory.empty() || !std::isfinite(map_voxel_size))
        throw std::runtime_error("invalid calibration export directory or map_voxel_size");
    // Never mix a new sequence with old frames or overwrite calibration inputs.
    for (const auto *name : {"Base_LiDAR_Frames", "Target_LiDAR_Frames"})
    {
        const auto path = directory_ / name;
        if (std::filesystem::exists(path) && !std::filesystem::is_empty(path))
            throw std::runtime_error("calibration frame directory must be empty: " + path.string());
        std::filesystem::create_directories(path);
    }
    if (!mapping_outputs_)
        return;
    if (std::filesystem::exists(directory_ / "T_Matrix.txt") ||
        std::filesystem::exists(directory_ / "H-LiDAR-Map-data/H_LiDAR_Map.pcd"))
        throw std::runtime_error("existing calibration mapping outputs; use a fresh output directory");
    std::filesystem::create_directories(directory_ / "H-LiDAR-Map-data");
    if (!std::filesystem::exists(directory_ / "Init_Matrix.txt"))
    {
        std::ofstream initial(directory_ / "Init_Matrix.txt");
        initial.imbue(std::locale::classic());
        initial << std::setprecision(17) << main_from_aux << '\n';
        initial.close();
        if (!initial)
            throw std::runtime_error("cannot write Init_Matrix.txt");
    }
    poses_.open(directory_ / "T_Matrix.txt", std::ios::binary);
    poses_.imbue(std::locale::classic());
    poses_ << std::setprecision(std::numeric_limits<float>::max_digits10);
    if (!poses_)
        throw std::runtime_error("cannot open T_Matrix.txt");
}

bool CalibrationExport::writePair(const Cloud &base, const Cloud &target,
                                 const Eigen::Matrix4d &world_from_main)
{
    if (finished_ || base.empty() || target.empty() || !world_from_main.allFinite())
        return false;
    const auto base_path = directory_ / "Base_LiDAR_Frames" / (std::to_string(index_) + ".pcd");
    const auto target_path = directory_ / "Target_LiDAR_Frames" / (std::to_string(index_) + ".pcd");
    const auto base_tmp = base_path.string() + ".tmp";
    const auto target_tmp = target_path.string() + ".tmp";
    const auto pose_offset = mapping_outputs_ ? poses_.tellp() : std::streampos(0);
    bool base_written = false, target_written = false;
    try
    {
        if (std::filesystem::exists(base_path) || std::filesystem::exists(target_path))
            throw std::runtime_error("refusing to overwrite a calibration pair");
        Eigen::Matrix4f map_from_main = Eigen::Matrix4f::Identity();
        Cloud map_frame;
        if (mapping_outputs_)
        {
            if (index_ != 100000)
                map_from_main = (first_pose_.inverse() * world_from_main).cast<float>();
            // Use exactly the float XYZ written to Base PCD and the float matrix
            // read by official ReadMatrix4f(), before any map-only downsampling.
            pcl::transformPointCloud(base, map_frame, map_from_main);
            const size_t required = map_->size() + map_frame.size();
            if (map_->points.capacity() < required)
                map_->reserve(std::max(required, map_->points.capacity() * 2));
        }
        if (pcl::io::savePCDFileBinary(base_tmp, base) != 0 ||
            pcl::io::savePCDFileBinary(target_tmp, target) != 0)
            throw std::runtime_error("cannot write calibration PCD pair");
        std::filesystem::rename(base_tmp, base_path);
        base_written = true;
        std::filesystem::rename(target_tmp, target_path);
        target_written = true;
        if (mapping_outputs_)
        {
            poses_ << map_from_main << '\n';
            poses_.flush();
            if (!poses_)
                throw std::runtime_error("cannot append calibration pose");
            *map_ += map_frame;
        }
        if (index_ == 100000)
            first_pose_ = world_from_main;
        ++index_;
        return true;
    }
    catch (const std::exception &e)
    {
        std::cerr << "calibration pair " << index_ << " failed: " << e.what() << '\n';
        std::error_code ec;
        std::filesystem::remove(base_tmp, ec);
        std::filesystem::remove(target_tmp, ec);
        if (base_written) std::filesystem::remove(base_path, ec);
        if (target_written) std::filesystem::remove(target_path, ec);
        if (mapping_outputs_)
        {
            poses_.close();
            std::filesystem::resize_file(directory_ / "T_Matrix.txt", static_cast<uintmax_t>(pose_offset), ec);
            if (ec)
                throw std::runtime_error("cannot roll back T_Matrix.txt: " + ec.message());
            poses_.clear();
            poses_.open(directory_ / "T_Matrix.txt", std::ios::binary | std::ios::app);
            if (!poses_) throw std::runtime_error("cannot reopen T_Matrix.txt");
        }
        return false;
    }
}

void CalibrationExport::finish()
{
    if (finished_) return;
    finished_ = true;
    if (!mapping_outputs_) return;
    poses_.close();
    if (map_->empty()) return;
    Cloud filtered;
    const Cloud *output = map_.get();
    if (map_voxel_size_ > 0)
    {
        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(map_);
        voxel.setLeafSize(map_voxel_size_, map_voxel_size_, map_voxel_size_);
        voxel.filter(filtered);
        output = &filtered;
    }
    const auto path = directory_ / "H-LiDAR-Map-data/H_LiDAR_Map.pcd";
    if (pcl::io::savePCDFileBinary(path.string() + ".tmp", *output) != 0)
        throw std::runtime_error("cannot save calibration map");
    std::filesystem::rename(path.string() + ".tmp", path);
    std::cout << "Saved calibration map: " << path << " (" << index_ - 100000 << " pairs)\n";
}
}
