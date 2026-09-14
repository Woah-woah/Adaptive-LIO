#include "lio/lidarodom.h"
#include <pcl/io/pcd_io.h>
#include <thread>
#include <unistd.h>

namespace zjloc
{
struct CalibrationExportPipelineTest
{
    static void check(bool valid, const char *message)
    {
        if (!valid) throw std::runtime_error(message);
    }

    static void run(const std::filesystem::path &root)
    {
        lidarodom_m lio;
        // Verify that an idle measurement worker can be stopped and joined.
        std::thread worker(&lidarodom_m::run, &lio);
        lio.stop();
        worker.join();
        check(!lio.calibration_export_, "disabled exporter allocated");
        lio.finishCalibrationExport();

        lio.options_.motion_compensation = CONSTANT_VELOCITY;
        lio.TIL_ = SE3(Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY())),
                      Eigen::Vector3d(0.2, -0.1, 0.3));
        lio.R_imu_lidar = lio.TIL_.rotationMatrix();
        lio.t_imu_lidar = lio.TIL_.translation();
        lio.R_main_aux_ = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        lio.t_main_aux_ = Eigen::Vector3d(0.8, -0.4, 0.2);
        const SE3 body_pose(Eigen::Quaterniond(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ())),
                            Eigen::Vector3d(10, 20, 1));
        lio.current_state->rotation = body_pose.unit_quaternion();
        lio.current_state->translation = body_pose.translation();
        lio.current_state->rotation_begin = lio.current_state->rotation;
        lio.current_state->translation_begin = lio.current_state->translation;
        lio.imu_states_.emplace_back(-1, SE3(), Vec3d::Zero());
        lio.imu_states_.emplace_back(0, SE3(Eigen::Quaterniond::Identity(), Vec3d(1, 0, 0)), Vec3d::Zero());
        lio.eskf_.SetX(lio.imu_states_.back(), Vec3d(0, 0, -9.8));
        lio.cloud_pub_options.min_z_filter = 0.5f;
        lio.cloud_pub_options.max_z_filter = 2.5f;
        lio.cloud_pub_options.enable_body_filter = true;
        lio.cloud_pub_options.body_filter_z_min = -0.5f;
        lio.cloud_pub_options.body_filter_z_max = 0.5f;
        lio.calibration_export_enable_ = true;
        lio.calibration_export_ = std::make_unique<CalibrationExport>(
            root.string(), true, 0, Eigen::Matrix4d::Identity());

        auto make_points = [&](int lid)
        {
            std::vector<point3D> points;
            const Vec3d body_point = lid == 0 ? Vec3d(2, 0, 0) : Vec3d(3, 1, 0);
            const std::vector<Vec3d> positions{body_point, Vec3d::Zero(), body_point + Vec3d(0, 0, 5)};
            for (const auto &position : positions)
            {
                point3D p;
                // A translating IMU moves 0.5 m between acquisition and scan end.
                p.raw_point = lio.TIL_.inverse() * (position + Vec3d(0.5, 0, 0));
                p.point = p.raw_point;
                p.lid = lid;
                p.timestamp = -0.5;
                p.intensity = 1;
                points.push_back(p);
            }
            return points;
        };
        auto main_points = make_points(0);
        auto aux_points = make_points(1);
        auto *main = lio.buildFrame(main_points, lio.current_state, -1, 0);
        auto *aux = lio.buildFrame(aux_points, lio.current_state, -1, 0);
        const Vec3d expected_main = lio.TIL_.inverse() * Vec3d(2, 0, 0);
        const Vec3d expected_aux = lio.R_main_aux_.transpose() *
            (lio.TIL_.inverse() * Vec3d(3, 1, 0) - lio.t_main_aux_);
        check(main->point_surf[0].raw_point.isApprox(expected_main, 1e-12), "deskew reference time");
        check(lio.exportCalibrationPair(main, aux), "export independent frames");
        CalibrationExport::Cloud base, target;
        check(pcl::io::loadPCDFile((root / "Base_LiDAR_Frames/100000.pcd").string(), base) == 0, "read base");
        check(pcl::io::loadPCDFile((root / "Target_LiDAR_Frames/100000.pcd").string(), target) == 0, "read target");
        check(base.size() == 1 && target.size() == 1, "world z and body CropBox");
        check(base[0].getVector3fMap().isApprox(expected_main.cast<float>(), 1e-6f), "main local coordinates");
        check(target[0].getVector3fMap().isApprox(expected_aux.cast<float>(), 1e-6f), "aux inverse extrinsic");

        aux->time_frame_end = 1;
        check(!lio.exportCalibrationPair(main, aux), "reject reference-time mismatch");
        aux->time_frame_end = 0;
        lio.cloud_pub_options.enable_body_filter = false;
        lio.current_state->rotation = Eigen::Quaterniond(Eigen::AngleAxisd(0.9, Vec3d::UnitZ()));
        lio.current_state->translation.x() += 1;
        check(lio.exportCalibrationPair(main, aux), "second optimized pose");
        check(pcl::io::loadPCDFile((root / "Base_LiDAR_Frames/100001.pcd").string(), base) == 0 && base.size() == 2,
              "reuse body filter enable");
        main->point_surf.insert(main->point_surf.end(), aux->point_surf.begin(), aux->point_surf.end());
        check(lio.exportCalibrationPair(main, nullptr), "split fused frame sensor IDs");
        check(pcl::io::loadPCDFile((root / "Base_LiDAR_Frames/100002.pcd").string(), base) == 0 && base.size() == 2,
              "fused Base excludes aux");
        check(pcl::io::loadPCDFile((root / "Target_LiDAR_Frames/100002.pcd").string(), target) == 0 && target.size() == 2,
              "fused Target count");
        lio.finishCalibrationExport();
        std::ifstream poses(root / "T_Matrix.txt");
        Eigen::Matrix4f matrix;
        for (int frame = 0; frame < 2; ++frame)
            for (int row = 0; row < 4; ++row)
                for (int col = 0; col < 4; ++col)
                    check(bool(poses >> matrix(row, col)), "matrix reader");
        const SE3 second_pose(lio.current_state->rotation, lio.current_state->translation);
        check(matrix.isApprox(((body_pose * lio.TIL_).inverse() * second_pose * lio.TIL_).matrix().cast<float>(), 1e-6f),
              "optimized IMU pose must include TIL");
        main->release();
        aux->release();
        delete main;
        delete aux;
        delete lio.current_state;
    }
};
}

int main()
{
    char path[] = "/tmp/adaptive-pipeline-test-XXXXXX";
    if (!mkdtemp(path)) return 1;
    try
    {
        zjloc::CalibrationExportPipelineTest::run(path);
        std::filesystem::remove_all(path);
        std::cout << "Calibration pipeline checks passed\n";
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << "; artifacts: " << path << '\n';
        return 1;
    }
}
