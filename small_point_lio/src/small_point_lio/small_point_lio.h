/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include "common/common.h"
#include "estimator.h"
#include "parameters.h"
#include "preprocess.h"
#include <chrono>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pch.h>

namespace small_point_lio {

    class SmallPointLio {
    private:
        Parameters parameters;
        Preprocess preprocess;
        Estimator estimator;
        double time_current = 0.0;
        std::vector<Eigen::Vector3f> pointcloud_odom_frame;
        std::function<void(const std::vector<Eigen::Vector3f> &pointcloud)> pointcloud_callback;
        std::function<void(const common::Odometry &odometry)> odometry_callback;
        bool is_init = false;
        bool relocalization_map_loaded = false;
        bool relocalization_completed = true;
        bool relocalization_started = false;
        bool filter_state_initialized_for_relocalization = false;
        Eigen::Isometry3d relocalization_initial_guess = Eigen::Isometry3d::Identity();
        std::chrono::steady_clock::time_point relocalization_started_at;
        std::chrono::steady_clock::time_point last_relocalization_attempt_at;
        std::chrono::steady_clock::time_point last_relocalization_status_log_at;
        pcl::PointCloud<pcl::PointXYZ>::Ptr relocalization_map_cloud;
        pcl::PointCloud<pcl::PointXYZ>::Ptr relocalization_target_cloud;
        pcl::PointCloud<pcl::PointXYZ>::Ptr relocalization_tracking_cloud;

    public:
        Eigen::Matrix<state::value_type, state::DIM, state::DIM> Q;

        explicit SmallPointLio(rclcpp::Node &node);

        void reset();

        void on_point_cloud_callback(const std::vector<common::Point> &pointcloud);

        void on_imu_callback(const common::ImuMsg &imu_msg);

        void handle_once();

        void set_pointcloud_callback(const std::function<void(const std::vector<Eigen::Vector3f> &pointcloud)> &pointcloud_callback);

        void set_odometry_callback(const std::function<void(const common::Odometry &odometry)> &odometry_callback);

        void request_relocalization(const Eigen::Isometry3d &initial_guess);

        bool apply_manual_pose_delta(const Eigen::Vector3d &translation_delta, double yaw_delta, bool delta_in_body_frame);

    private:
        void publish_odometry(double timestamp);

        [[nodiscard]] bool relocalization_enabled() const;

        void load_relocalization_map();

        void add_relocalization_map_to_ivox();

        bool initialize_filter_state(bool seed_map_with_startup_points);

        bool handle_relocalization();

        bool run_relocalization_icp();

        Eigen::Isometry3d initial_guess_to_lidar_pose(const Eigen::Isometry3d &initial_guess) const;

        void apply_lidar_pose_to_state(const Eigen::Isometry3d &lidar_pose);

        void apply_initial_pose_to_state(const Eigen::Isometry3d &initial_pose);

        [[nodiscard]] Eigen::Isometry3d pose_vector_to_isometry(const std::vector<double> &pose) const;
    };

}// namespace small_point_lio
