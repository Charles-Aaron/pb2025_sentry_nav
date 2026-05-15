/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "small_point_lio.h"

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>

namespace small_point_lio {

    namespace {

        constexpr double kRadToDeg = 57.29577951308232;

        Eigen::Matrix3d yaw_rotation(const double yaw) {
            return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        }

        double yaw_from_rotation(const Eigen::Matrix3d &rotation) {
            return std::atan2(rotation(1, 0), rotation(0, 0));
        }

    }// namespace

    SmallPointLio::SmallPointLio(rclcpp::Node &node) {
        // init param
        parameters.read_parameters(node);
        preprocess.parameters = &parameters;
        estimator.parameters = &parameters;
        estimator.Lidar_T_wrt_IMU = parameters.extrinsic_T.cast<state::value_type>();
        estimator.Lidar_R_wrt_IMU = parameters.extrinsic_R.cast<state::value_type>();
        if (parameters.extrinsic_est_en) {
            estimator.kf.x.offset_T_L_I = parameters.extrinsic_T.cast<state::value_type>();
            estimator.kf.x.offset_R_L_I = parameters.extrinsic_R.cast<state::value_type>();
        }
        Q = estimator.process_noise_cov();
        estimator.imu_acceleration_scale = parameters.gravity.norm() / parameters.acc_norm;

        relocalization_map_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        relocalization_target_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        relocalization_tracking_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        relocalization_initial_guess = pose_vector_to_isometry(parameters.init_pose);
        load_relocalization_map();

        // init data
        reset();
    }

    void SmallPointLio::reset() {
        preprocess.reset();
        estimator.reset();
        add_relocalization_map_to_ivox();
        relocalization_completed = !(relocalization_enabled() && parameters.auto_initial_registration);
        relocalization_started = false;
        filter_state_initialized_for_relocalization = false;
        relocalization_started_at = std::chrono::steady_clock::time_point::min();
        last_relocalization_attempt_at = std::chrono::steady_clock::time_point::min();
        last_relocalization_status_log_at = std::chrono::steady_clock::time_point::min();
        pointcloud_odom_frame.clear();
        is_init = false;
    }

    void SmallPointLio::on_point_cloud_callback(const std::vector<common::Point> &pointcloud) {
        preprocess.on_point_cloud_callback(pointcloud);
    }

    void SmallPointLio::on_imu_callback(const common::ImuMsg &imu_msg) {
        preprocess.on_imu_callback(imu_msg);
    }

    void SmallPointLio::handle_once() {
        // we need to init small point lio
        if (!is_init) {
            if (relocalization_enabled() && !relocalization_completed) {
                handle_relocalization();
                return;
            }
            if (initialize_filter_state(true)) {
                preprocess.point_deque.clear();
                preprocess.dense_point_deque.clear();
                preprocess.imu_deque.clear();
                is_init = true;
            }
            return;
        }

        if (relocalization_enabled() && !relocalization_completed) {
            handle_relocalization();
            return;
        }

        // judge we should do point update or imu update
        bool is_publish_odometry = !preprocess.imu_deque.empty() && !preprocess.dense_point_deque.empty() && !preprocess.point_deque.empty() &&
                                   preprocess.imu_deque.front().timestamp < preprocess.point_deque.back().timestamp;
        while (!preprocess.imu_deque.empty() && !preprocess.dense_point_deque.empty() && !preprocess.point_deque.empty()) {
            const common::Point &point_lidar_frame = preprocess.point_deque.front();
            const common::Point &dense_point_lidar_frame = preprocess.dense_point_deque.front();
            const common::ImuMsg &imu_msg = preprocess.imu_deque.front();
            if (dense_point_lidar_frame.timestamp < point_lidar_frame.timestamp && dense_point_lidar_frame.timestamp < imu_msg.timestamp) {
                // collect odom frame pointcloud
                Eigen::Matrix<state::value_type, 3, 1> dense_point_imu_frame;
                if (parameters.extrinsic_est_en) {
                    dense_point_imu_frame = estimator.kf.x.offset_R_L_I * dense_point_lidar_frame.position.cast<state::value_type>() + estimator.kf.x.offset_T_L_I;
                } else {
                    dense_point_imu_frame = estimator.Lidar_R_wrt_IMU * dense_point_lidar_frame.position.cast<state::value_type>() + estimator.Lidar_T_wrt_IMU;
                }
                pointcloud_odom_frame.emplace_back((estimator.kf.x.rotation * dense_point_imu_frame + estimator.kf.x.position).cast<float>());

                preprocess.dense_point_deque.pop_front();
            } else if (point_lidar_frame.timestamp < imu_msg.timestamp) {
                // point update
                if (point_lidar_frame.timestamp < time_current) {
                    preprocess.point_deque.pop_front();
                    continue;
                }
                time_current = point_lidar_frame.timestamp;

                // predict
                estimator.kf.predict_state(time_current);

                // update
                estimator.point_lidar_frame = point_lidar_frame.position;
                estimator.kf.update_point();

                // publish odometry
                if (parameters.publish_odometry_without_downsample) {
                    publish_odometry(time_current);
                }

                // map incremental
                if (!relocalization_enabled()) {
                    estimator.ivox->add_point(estimator.point_odom_frame);
                }

                preprocess.point_deque.pop_front();
            } else {
                // imu update
                if (imu_msg.timestamp < time_current) {
                    preprocess.imu_deque.pop_front();
                    continue;
                }
                time_current = imu_msg.timestamp;

                // predict
                estimator.kf.predict_state(time_current);
                estimator.kf.predict_cov(time_current, Q);

                // update
                estimator.angular_velocity = imu_msg.angular_velocity.cast<state::value_type>();
                estimator.linear_acceleration = imu_msg.linear_acceleration.cast<state::value_type>();
                estimator.kf.update_imu();

                preprocess.imu_deque.pop_front();
            }
        }

        if (is_publish_odometry) {
            if (!parameters.publish_odometry_without_downsample) {
                publish_odometry(time_current);
            }
            if (!pointcloud_odom_frame.empty()) {
                if (pointcloud_callback) {
                    pointcloud_callback(pointcloud_odom_frame);
                }
                pointcloud_odom_frame.clear();
            }
        }
    }

    void SmallPointLio::set_pointcloud_callback(const std::function<void(const std::vector<Eigen::Vector3f> &pointcloud)> &pointcloud_callback) {
        this->pointcloud_callback = pointcloud_callback;
    }

    void SmallPointLio::set_odometry_callback(const std::function<void(const common::Odometry &odometry)> &odometry_callback) {
        this->odometry_callback = odometry_callback;
    }

    void SmallPointLio::request_relocalization(const Eigen::Isometry3d &initial_guess) {
        if (!parameters.enable_relocalization) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "ignore /initialpose because enable_relocalization is false");
            return;
        }
        if (!relocalization_map_loaded) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "ignore /initialpose because prior_pcd_file is not loaded");
            return;
        }

        relocalization_initial_guess = initial_guess;
        relocalization_completed = false;
        relocalization_started = false;
        filter_state_initialized_for_relocalization = is_init;
        relocalization_started_at = std::chrono::steady_clock::time_point::min();
        last_relocalization_attempt_at = std::chrono::steady_clock::time_point::min();
        last_relocalization_status_log_at = std::chrono::steady_clock::time_point::min();
        preprocess.point_deque.clear();
        preprocess.dense_point_deque.clear();
        pointcloud_odom_frame.clear();

        RCLCPP_INFO(
                rclcpp::get_logger("small_point_lio"),
                "manual relocalization requested, waiting for %zu lidar points",
                parameters.initial_registration_min_points);
    }

    bool SmallPointLio::apply_manual_pose_delta(const Eigen::Vector3d &translation_delta, const double yaw_delta, const bool delta_in_body_frame) {
        if (!parameters.enable_manual_pose_adjustment) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "ignore manual pose delta because enable_manual_pose_adjustment is false");
            return false;
        }
        if (!is_init) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "ignore manual pose delta because LIO is not initialized yet");
            return false;
        }

        if (!relocalization_completed) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "manual pose adjustment takes over; cancel pending ICP relocalization");
            relocalization_completed = true;
            relocalization_started = false;
            preprocess.point_deque.clear();
            preprocess.dense_point_deque.clear();
        }
        pointcloud_odom_frame.clear();

        Eigen::Vector3d odom_delta = translation_delta;
        if (delta_in_body_frame) {
            odom_delta = yaw_rotation(yaw_from_rotation(estimator.kf.x.rotation.cast<double>())) * translation_delta;
        }

        estimator.kf.x.position += odom_delta.cast<state::value_type>();
        if (std::abs(yaw_delta) > 1e-12) {
            estimator.kf.x.rotation =
                    (yaw_rotation(yaw_delta) * estimator.kf.x.rotation.cast<double>()).cast<state::value_type>();
        }
        publish_odometry(time_current);

        RCLCPP_INFO(
                rclcpp::get_logger("small_point_lio"),
                "manual pose delta applied: frame=%s translation=[%.3f %.3f %.3f] yaw=%.3f deg position=[%.3f %.3f %.3f]",
                delta_in_body_frame ? "body" : "odom",
                translation_delta.x(),
                translation_delta.y(),
                translation_delta.z(),
                yaw_delta * kRadToDeg,
                estimator.kf.x.position.x(),
                estimator.kf.x.position.y(),
                estimator.kf.x.position.z());
        return true;
    }

    void SmallPointLio::publish_odometry(double timestamp) {
        if (odometry_callback) {
            common::Odometry odometry;
            odometry.timestamp = timestamp;
            odometry.position = estimator.kf.x.position.cast<double>();
            odometry.velocity = estimator.kf.x.velocity.cast<double>();
            odometry.orientation = estimator.kf.x.rotation.cast<double>();
            odometry.angular_velocity = estimator.kf.x.omg.cast<double>();
            odometry_callback(odometry);
        }
    }

    bool SmallPointLio::relocalization_enabled() const {
        return parameters.enable_relocalization && relocalization_map_loaded;
    }

    void SmallPointLio::load_relocalization_map() {
        if (!parameters.enable_relocalization) {
            return;
        }
        if (parameters.prior_pcd_file.empty()) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "enable_relocalization is true, but prior_pcd_file is empty");
            return;
        }

        if (pcl::io::loadPCDFile<pcl::PointXYZ>(parameters.prior_pcd_file, *relocalization_map_cloud) == -1) {
            RCLCPP_ERROR(
                    rclcpp::get_logger("small_point_lio"),
                    "failed to load prior_pcd_file: %s",
                    parameters.prior_pcd_file.c_str());
            return;
        }
        if (relocalization_map_cloud->empty()) {
            RCLCPP_ERROR(
                    rclcpp::get_logger("small_point_lio"),
                    "prior_pcd_file is empty: %s",
                    parameters.prior_pcd_file.c_str());
            return;
        }

        if (parameters.global_leaf_size > 0.0) {
            pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
            voxel_filter.setInputCloud(relocalization_map_cloud);
            const auto leaf = static_cast<float>(parameters.global_leaf_size);
            voxel_filter.setLeafSize(leaf, leaf, leaf);
            voxel_filter.filter(*relocalization_target_cloud);
        } else {
            *relocalization_target_cloud = *relocalization_map_cloud;
        }

        if (parameters.map_resolution > 0.0) {
            pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
            voxel_filter.setInputCloud(relocalization_map_cloud);
            const auto leaf = static_cast<float>(parameters.map_resolution);
            voxel_filter.setLeafSize(leaf, leaf, leaf);
            voxel_filter.filter(*relocalization_tracking_cloud);
        } else {
            *relocalization_tracking_cloud = *relocalization_map_cloud;
        }

        relocalization_map_loaded = !relocalization_target_cloud->empty() && !relocalization_tracking_cloud->empty();
        if (relocalization_map_loaded) {
            RCLCPP_INFO(
                    rclcpp::get_logger("small_point_lio"),
                    "loaded relocalization map: raw=%zu target=%zu tracking=%zu",
                    relocalization_map_cloud->size(),
                    relocalization_target_cloud->size(),
                    relocalization_tracking_cloud->size());
        }
    }

    void SmallPointLio::add_relocalization_map_to_ivox() {
        if (!relocalization_enabled()) {
            return;
        }
        for (const auto &point: relocalization_tracking_cloud->points) {
            estimator.ivox->add_point(Eigen::Vector3f(point.x, point.y, point.z));
        }
        RCLCPP_INFO(
                rclcpp::get_logger("small_point_lio"),
                "seeded ivox with %zu prior-map points",
                relocalization_tracking_cloud->size());
    }

    bool SmallPointLio::initialize_filter_state(bool seed_map_with_startup_points) {
        if ((preprocess.point_deque.empty() && preprocess.imu_deque.empty()) ||
            preprocess.point_deque.size() < parameters.init_map_size ||
            (parameters.fix_gravity_direction && preprocess.imu_deque.size() < 200)) {
            return false;
        }

        const bool use_configured_initial_pose =
                seed_map_with_startup_points && !parameters.auto_initial_registration;
        if (use_configured_initial_pose) {
            apply_initial_pose_to_state(relocalization_initial_guess);
        }

        if (seed_map_with_startup_points) {
            for (const auto &point: preprocess.point_deque) {
                if (use_configured_initial_pose) {
                    Eigen::Matrix<state::value_type, 3, 1> point_imu_frame;
                    if (parameters.extrinsic_est_en) {
                        point_imu_frame = estimator.kf.x.offset_R_L_I * point.position.cast<state::value_type>() +
                                          estimator.kf.x.offset_T_L_I;
                    } else {
                        point_imu_frame = estimator.Lidar_R_wrt_IMU * point.position.cast<state::value_type>() +
                                          estimator.Lidar_T_wrt_IMU;
                    }
                    estimator.ivox->add_point(
                            (estimator.kf.x.rotation * point_imu_frame + estimator.kf.x.position).cast<float>());
                } else {
                    estimator.ivox->add_point(point.position);
                }
            }
        }

        if (parameters.fix_gravity_direction) {
            estimator.kf.x.gravity = Eigen::Matrix<state::value_type, 3, 1>::Zero();
            for (const auto &imu_msg: preprocess.imu_deque) {
                estimator.kf.x.gravity += imu_msg.linear_acceleration.cast<state::value_type>();
            }
            const state::value_type gravity_norm = estimator.kf.x.gravity.norm();
            if (gravity_norm > static_cast<state::value_type>(1e-6)) {
                state::value_type scale = -static_cast<state::value_type>(parameters.gravity.norm()) / gravity_norm;
                estimator.kf.x.gravity *= scale;
            } else {
                estimator.kf.x.gravity = parameters.gravity.cast<state::value_type>();
            }
        } else {
            estimator.kf.x.gravity = parameters.gravity.cast<state::value_type>();
        }
        estimator.kf.x.acceleration = -estimator.kf.x.gravity;

        if (preprocess.point_deque.empty()) {
            time_current = preprocess.imu_deque.back().timestamp;
        } else if (preprocess.imu_deque.empty()) {
            time_current = preprocess.point_deque.back().timestamp;
        } else {
            time_current = std::max(preprocess.point_deque.back().timestamp, preprocess.imu_deque.back().timestamp);
        }
        estimator.kf.init_timestamp(time_current);
        filter_state_initialized_for_relocalization = !seed_map_with_startup_points;
        return true;
    }

    bool SmallPointLio::handle_relocalization() {
        const auto now = std::chrono::steady_clock::now();
        if (preprocess.point_deque.size() < parameters.initial_registration_min_points) {
            if (last_relocalization_status_log_at == std::chrono::steady_clock::time_point::min() ||
                now - last_relocalization_status_log_at >= std::chrono::seconds(3)) {
                last_relocalization_status_log_at = now;
                RCLCPP_INFO(
                        rclcpp::get_logger("small_point_lio"),
                        "collecting lidar points for initial relocalization: %zu / %zu",
                        preprocess.point_deque.size(),
                        parameters.initial_registration_min_points);
            }
            return false;
        }

        if (!is_init && !initialize_filter_state(false)) {
            if (last_relocalization_status_log_at == std::chrono::steady_clock::time_point::min() ||
                now - last_relocalization_status_log_at >= std::chrono::seconds(3)) {
                last_relocalization_status_log_at = now;
                RCLCPP_INFO(
                        rclcpp::get_logger("small_point_lio"),
                        "waiting for enough IMU/lidar data before initial relocalization");
            }
            return false;
        }

        if (!relocalization_started) {
            relocalization_started = true;
            relocalization_started_at = now;
            RCLCPP_INFO(
                    rclcpp::get_logger("small_point_lio"),
                    "starting ICP relocalization with %zu lidar points",
                    preprocess.point_deque.size());
        }

        if (last_relocalization_attempt_at != std::chrono::steady_clock::time_point::min() &&
            now - last_relocalization_attempt_at < std::chrono::seconds(1)) {
            return false;
        }
        last_relocalization_attempt_at = now;

        if (run_relocalization_icp()) {
            relocalization_completed = true;
            is_init = true;
            preprocess.point_deque.clear();
            preprocess.dense_point_deque.clear();
            preprocess.imu_deque.clear();
            pointcloud_odom_frame.clear();
            publish_odometry(time_current);
            return true;
        }

        if (parameters.initial_registration_timeout_sec > 0.0 &&
            std::chrono::duration<double>(now - relocalization_started_at).count() >= parameters.initial_registration_timeout_sec) {
            if (last_relocalization_status_log_at == std::chrono::steady_clock::time_point::min() ||
                now - last_relocalization_status_log_at >= std::chrono::seconds(3)) {
                last_relocalization_status_log_at = now;
                RCLCPP_WARN(
                        rclcpp::get_logger("small_point_lio"),
                        "ICP relocalization has not succeeded after %.2f seconds; still waiting for a better initial pose or scan",
                        parameters.initial_registration_timeout_sec);
            }
        }
        return false;
    }

    bool SmallPointLio::run_relocalization_icp() {
        pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        source_cloud->reserve(preprocess.point_deque.size());
        for (const auto &point: preprocess.point_deque) {
            source_cloud->push_back(pcl::PointXYZ(point.position.x(), point.position.y(), point.position.z()));
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr source_downsampled(new pcl::PointCloud<pcl::PointXYZ>());
        if (parameters.registered_leaf_size > 0.0) {
            pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
            voxel_filter.setInputCloud(source_cloud);
            const auto leaf = static_cast<float>(parameters.registered_leaf_size);
            voxel_filter.setLeafSize(leaf, leaf, leaf);
            voxel_filter.filter(*source_downsampled);
        } else {
            *source_downsampled = *source_cloud;
        }

        if (source_downsampled->size() < 5 || relocalization_target_cloud->size() < 5) {
            RCLCPP_WARN(
                    rclcpp::get_logger("small_point_lio"),
                    "not enough points for ICP relocalization: source=%zu target=%zu",
                    source_downsampled->size(),
                    relocalization_target_cloud->size());
            return false;
        }

        pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        icp.setInputSource(source_downsampled);
        icp.setInputTarget(relocalization_target_cloud);
        icp.setMaximumIterations(parameters.registration_max_iterations);
        icp.setTransformationEpsilon(1e-8);
        icp.setEuclideanFitnessEpsilon(1e-8);
        icp.setMaxCorrespondenceDistance(parameters.max_correspondence_distance);

        pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
        const Eigen::Matrix4f initial_lidar_guess = initial_guess_to_lidar_pose(relocalization_initial_guess).matrix().cast<float>();
        icp.align(aligned_cloud, initial_lidar_guess);
        const double fitness_score = icp.getFitnessScore(parameters.max_correspondence_distance);

        if (!icp.hasConverged() || fitness_score > parameters.icp_fitness_score_threshold) {
            RCLCPP_WARN(
                    rclcpp::get_logger("small_point_lio"),
                    "ICP relocalization rejected: converged=%s fitness=%.6f threshold=%.6f",
                    icp.hasConverged() ? "true" : "false",
                    fitness_score,
                    parameters.icp_fitness_score_threshold);
            return false;
        }

        Eigen::Isometry3d final_lidar_pose = Eigen::Isometry3d::Identity();
        final_lidar_pose.matrix() = icp.getFinalTransformation().cast<double>();
        apply_lidar_pose_to_state(final_lidar_pose);
        RCLCPP_INFO(
                rclcpp::get_logger("small_point_lio"),
                "ICP relocalization succeeded: fitness=%.6f position=[%.3f %.3f %.3f]",
                fitness_score,
                estimator.kf.x.position.x(),
                estimator.kf.x.position.y(),
                estimator.kf.x.position.z());
        return true;
    }

    Eigen::Isometry3d SmallPointLio::initial_guess_to_lidar_pose(const Eigen::Isometry3d &initial_guess) const {
        Eigen::Isometry3d imu_from_lidar = Eigen::Isometry3d::Identity();
        if (parameters.extrinsic_est_en) {
            imu_from_lidar.linear() = estimator.kf.x.offset_R_L_I.cast<double>();
            imu_from_lidar.translation() = estimator.kf.x.offset_T_L_I.cast<double>();
        } else {
            imu_from_lidar.linear() = estimator.Lidar_R_wrt_IMU.cast<double>();
            imu_from_lidar.translation() = estimator.Lidar_T_wrt_IMU.cast<double>();
        }
        return initial_guess * imu_from_lidar;
    }

    void SmallPointLio::apply_lidar_pose_to_state(const Eigen::Isometry3d &lidar_pose) {
        Eigen::Isometry3d imu_from_lidar = Eigen::Isometry3d::Identity();
        if (parameters.extrinsic_est_en) {
            imu_from_lidar.linear() = estimator.kf.x.offset_R_L_I.cast<double>();
            imu_from_lidar.translation() = estimator.kf.x.offset_T_L_I.cast<double>();
        } else {
            imu_from_lidar.linear() = estimator.Lidar_R_wrt_IMU.cast<double>();
            imu_from_lidar.translation() = estimator.Lidar_T_wrt_IMU.cast<double>();
        }
        const Eigen::Isometry3d odom_from_imu = lidar_pose * imu_from_lidar.inverse();
        estimator.kf.x.position = odom_from_imu.translation().cast<state::value_type>();
        estimator.kf.x.rotation = odom_from_imu.rotation().cast<state::value_type>();
    }

    void SmallPointLio::apply_initial_pose_to_state(const Eigen::Isometry3d &initial_pose) {
        estimator.kf.x.position = initial_pose.translation().cast<state::value_type>();
        estimator.kf.x.rotation = initial_pose.rotation().cast<state::value_type>();
        RCLCPP_INFO(
                rclcpp::get_logger("small_point_lio"),
                "using configured initial pose without ICP relocalization: position=[%.3f %.3f %.3f]",
                estimator.kf.x.position.x(),
                estimator.kf.x.position.y(),
                estimator.kf.x.position.z());
    }

    Eigen::Isometry3d SmallPointLio::pose_vector_to_isometry(const std::vector<double> &pose) const {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        if (pose.size() < 6) {
            RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "init_pose must contain [x, y, z, roll, pitch, yaw]");
            return transform;
        }

        transform.translation() << pose[0], pose[1], pose[2];
        transform.linear() =
                (Eigen::AngleAxisd(pose[5], Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(pose[4], Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(pose[3], Eigen::Vector3d::UnitX()))
                        .toRotationMatrix();
        return transform;
    }

}// namespace small_point_lio
