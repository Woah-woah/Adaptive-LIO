#pragma once

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <filesystem>
#include <fstream>

namespace zjloc
{
class CalibrationExport
{
public:
    using Cloud = pcl::PointCloud<pcl::PointXYZ>;
    CalibrationExport(const std::string &directory, bool mapping_outputs,
                      double map_voxel_size, const Eigen::Matrix4d &main_from_aux);
    bool writePair(const Cloud &base, const Cloud &target, const Eigen::Matrix4d &world_from_main);
    void finish();

private:
    std::filesystem::path directory_;
    bool mapping_outputs_;
    double map_voxel_size_;
    int index_ = 100000;
    bool finished_ = false;
    Eigen::Matrix4d first_pose_ = Eigen::Matrix4d::Identity();
    std::ofstream poses_;
    Cloud::Ptr map_{new Cloud};
};
}
