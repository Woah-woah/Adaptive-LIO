#include "lio/calibration_export.h"
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unistd.h>

using Export = zjloc::CalibrationExport;
namespace fs = std::filesystem;

void require(bool condition, const char *message)
{
    if (!condition) throw std::runtime_error(message);
}

Eigen::Matrix4f readMatrix(std::istream &input)
{
    Eigen::Matrix4f matrix;
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            require(bool(input >> matrix(row, col)), "ReadMatrix4f compatibility");
    return matrix;
}

int main()
{
    char path[] = "/tmp/adaptive-calibration-test-XXXXXX";
    require(mkdtemp(path) != nullptr, "temporary directory");
    const fs::path root(path);
    try
    {
        Export::Cloud base, target, empty;
        base.push_back(pcl::PointXYZ(1, 2, 3));
        base.push_back(pcl::PointXYZ(1.001f, 2, 3));
        target.push_back(pcl::PointXYZ(100, 200, 300));
        Eigen::Matrix4d first = Eigen::Matrix4d::Identity();
        first.block<3, 3>(0, 0) = Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        first.block<3, 1>(0, 3) = Eigen::Vector3d(5, -2, 1);
        Eigen::Matrix4d second = first;
        second(0, 3) += 2;
        const auto full = root / "full";
        fs::create_directories(full / "H-LiDAR-Map-data");
        {
            std::ofstream init(full / "Init_Matrix.txt");
            init << "preserve existing initial guess";
        }
        Export exporter(full.string(), true, 0, Eigen::Matrix4d::Identity());
        require(!exporter.writePair(base, empty, first), "reject missing target");
        Eigen::Matrix4d invalid = first;
        invalid(0, 0) = std::numeric_limits<double>::quiet_NaN();
        require(!exporter.writePair(base, target, invalid), "reject invalid pose");
        require(exporter.writePair(base, target, first), "first pair");
        require(!fs::exists(full / "H-LiDAR-Map-data/H_LiDAR_Map.pcd"), "map not saved per frame");
        fs::rename(full / "Target_LiDAR_Frames", full / "held");
        require(!exporter.writePair(base, target, second), "failed target write");
        require(!fs::exists(full / "Base_LiDAR_Frames/100001.pcd"), "rollback base");
        require(!fs::exists(full / "Base_LiDAR_Frames/100001.pcd.tmp"), "rollback staged base");
        fs::rename(full / "held", full / "Target_LiDAR_Frames");
        require(exporter.writePair(base, target, second), "retry same index");
        exporter.finish();
        const auto map_time = fs::last_write_time(full / "H-LiDAR-Map-data/H_LiDAR_Map.pcd");
        exporter.finish();
        require(map_time == fs::last_write_time(full / "H-LiDAR-Map-data/H_LiDAR_Map.pcd"), "save once");
        std::ifstream matrices(full / "T_Matrix.txt");
        const auto m0 = readMatrix(matrices);
        const auto m1 = readMatrix(matrices);
        require(m0.isIdentity(0), "first matrix identity");
        require(m1.isApprox((first.inverse() * second).cast<float>(), 1e-7f), "relative main pose");
        std::string extra;
        require(!(matrices >> extra), "exactly two matrices and no text");
        Export::Cloud reconstructed;
        for (int k = 0; k < 2; ++k)
        {
            Export::Cloud saved, transformed, saved_target;
            require(pcl::io::loadPCDFile((full / "Base_LiDAR_Frames" / (std::to_string(100000 + k) + ".pcd")).string(), saved) == 0, "read Base");
            require(pcl::io::loadPCDFile((full / "Target_LiDAR_Frames" / (std::to_string(100000 + k) + ".pcd")).string(), saved_target) == 0, "read Target");
            require(saved.size() == base.size() && saved_target.size() == target.size(), "no PCD downsample");
            require(saved_target[0].x == 100, "Target local coordinates");
            pcl::transformPointCloud(saved, transformed, k == 0 ? m0 : m1);
            reconstructed += transformed;
        }
        Export::Cloud map;
        require(pcl::io::loadPCDFile((full / "H-LiDAR-Map-data/H_LiDAR_Map.pcd").string(), map) == 0, "read map");
        require(map.size() == reconstructed.size(), "only Base points in map");
        for (size_t i = 0; i < map.size(); ++i)
            require(map[i].getVector3fMap() == reconstructed[i].getVector3fMap(), "exact Base plus T_Matrix reconstruction");
        std::ifstream initial(full / "Init_Matrix.txt");
        std::string initial_text;
        std::getline(initial, initial_text);
        require(initial_text == "preserve existing initial guess", "preserve Init_Matrix");
        bool collision_rejected = false;
        try { Export collision(full.string(), true, 0, first); }
        catch (const std::exception &) { collision_rejected = true; }
        require(collision_rejected, "reject previous session");

        const auto only = root / "pcd-only";
        Export pcd_only(only.string(), false, 0.02, first);
        require(pcd_only.writePair(base, target, first), "PCD-only pair");
        pcd_only.finish();
        require(!fs::exists(only / "T_Matrix.txt") && !fs::exists(only / "H-LiDAR-Map-data"), "PCD-only switch");
        const auto down = root / "down";
        Export voxel(down.string(), true, 0.1, first);
        require(voxel.writePair(base, target, first), "voxel pair");
        voxel.finish();
        require(pcl::io::loadPCDFile((down / "H-LiDAR-Map-data/H_LiDAR_Map.pcd").string(), map) == 0 && map.size() == 1, "final voxel filter");
        std::ifstream generated_initial(down / "Init_Matrix.txt");
        require(readMatrix(generated_initial).isApprox(first.cast<float>()), "generated initial extrinsic");
        fs::remove_all(root);
        std::cout << "Calibration export checks passed\n";
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << "; artifacts: " << root << '\n';
        return 1;
    }
}
