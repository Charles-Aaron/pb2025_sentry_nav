/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include <pch.h>

namespace small_point_lio {

    class Parameters {
    public:
        int point_filter_num;
        float min_distance_squared;
        float max_distance_squared;
        bool self_filter_box_enabled;
        Eigen::Vector3f self_filter_box_min;
        Eigen::Vector3f self_filter_box_max;
        bool space_downsample;
        float space_downsample_leaf_size;

        Eigen::Vector3d gravity;
        bool check_satu;
        bool fix_gravity_direction;
        double satu_acc;
        double satu_gyro;
        double acc_norm;

        double map_resolution;
        size_t init_map_size;

        bool extrinsic_est_en;
        Eigen::Vector3d extrinsic_T;
        Eigen::Matrix3d extrinsic_R;

        double laser_point_cov;
        double imu_meas_acc_cov;
        double imu_meas_omg_cov;
        double velocity_cov;
        double omg_cov;
        double acceleration_cov;
        double bg_cov;
        double ba_cov;
        double plane_threshold;
        double match_sqaured;

        bool publish_odometry_without_downsample = false;

        bool enable_relocalization = false;
        bool enable_manual_pose_adjustment = false;
        bool auto_initial_registration = true;
        std::string prior_pcd_file;
        std::vector<double> init_pose;
        size_t initial_registration_min_points;
        double initial_registration_timeout_sec;
        int registration_max_iterations;
        double global_leaf_size;
        double registered_leaf_size;
        double max_correspondence_distance;
        double icp_fitness_score_threshold;

        void read_parameters(rclcpp::Node &node);
    };

}// namespace small_point_lio
