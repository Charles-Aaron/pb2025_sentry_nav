/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "parameters.h"

namespace small_point_lio {

    void Parameters::read_parameters(rclcpp::Node &node) {
        // 点云过滤
        point_filter_num = static_cast<int>(node.declare_parameter<long>("point_filter_num", 1));
        auto min_distance = node.declare_parameter<float>("min_distance", 0.5f);
        auto max_distance = node.declare_parameter<float>("max_distance", 1000.0f);
        min_distance_squared = min_distance * min_distance;
        max_distance_squared = max_distance * max_distance;
        self_filter_box_enabled = node.declare_parameter<bool>("self_filter_box_enabled", false);
        auto self_filter_box_min_temp = node.declare_parameter<std::vector<double>>(
                "self_filter_box_min", std::vector<double>{0.0, 0.0, 0.0});
        auto self_filter_box_max_temp = node.declare_parameter<std::vector<double>>(
                "self_filter_box_max", std::vector<double>{0.0, 0.0, 0.0});
        self_filter_box_min << static_cast<float>(self_filter_box_min_temp[0]),
                static_cast<float>(self_filter_box_min_temp[1]),
                static_cast<float>(self_filter_box_min_temp[2]);
        self_filter_box_max << static_cast<float>(self_filter_box_max_temp[0]),
                static_cast<float>(self_filter_box_max_temp[1]),
                static_cast<float>(self_filter_box_max_temp[2]);
        space_downsample = node.declare_parameter<bool>("space_downsample", true);
        space_downsample_leaf_size = node.declare_parameter<float>("space_downsample_leaf_size", 0.5f);

        // IMU处理
        std::vector<double> gravity_temp = node.declare_parameter<std::vector<double>>(
                "gravity", std::vector<double>{0.0, 0.0, -9.810});
        gravity << gravity_temp[0], gravity_temp[1], gravity_temp[2];
        check_satu = node.declare_parameter<bool>("check_satu", true);
        fix_gravity_direction = node.declare_parameter<bool>("fix_gravity_direction", true);
        satu_acc = node.declare_parameter<double>("satu_acc", 3.0) * 0.99;
        satu_gyro = node.declare_parameter<double>("satu_gyro", 35.0) * 0.99;
        acc_norm = node.declare_parameter<double>("acc_norm", 1.0);

        // 地图
        map_resolution = node.declare_parameter<float>("map_resolution", 0.5f);
        init_map_size = static_cast<size_t>(node.declare_parameter<long>("init_map_size", 10));

        // 雷达与IMU相对位姿
        extrinsic_est_en = node.declare_parameter<bool>("extrinsic_est_en", false);
        std::vector<double> extrinsic_T_temp = node.declare_parameter<std::vector<double>>(
                "extrinsic_T", std::vector<double>{-0.011, -0.02329, 0.04412});
        extrinsic_T << extrinsic_T_temp[0], extrinsic_T_temp[1], extrinsic_T_temp[2];
        std::vector<double> extrinsic_R_temp = node.declare_parameter<std::vector<double>>(
                "extrinsic_R", std::vector<double>{1.0, 0.0, 0.0,
                                                   0.0, 1.0, 0.0,
                                                   0.0, 0.0, 1.0});
        extrinsic_R << extrinsic_R_temp[0], extrinsic_R_temp[1], extrinsic_R_temp[2],
                extrinsic_R_temp[3], extrinsic_R_temp[4], extrinsic_R_temp[5],
                extrinsic_R_temp[6], extrinsic_R_temp[7], extrinsic_R_temp[8];

        // 滤波器参数
        laser_point_cov = node.declare_parameter<double>("laser_point_cov", 0.01);
        imu_meas_acc_cov = node.declare_parameter<double>("imu_meas_acc_cov", 0.01);
        imu_meas_omg_cov = node.declare_parameter<double>("imu_meas_omg_cov", 0.01);
        velocity_cov = node.declare_parameter<double>("velocity_cov", 20.0);
        acceleration_cov = node.declare_parameter<double>("acceleration_cov", 500.0);
        omg_cov = node.declare_parameter<double>("omg_cov", 1000.0);
        ba_cov = node.declare_parameter<double>("ba_cov", 0.0001);
        bg_cov = node.declare_parameter<double>("bg_cov", 0.0001);
        plane_threshold = node.declare_parameter<double>("plane_threshold", 0.1);
        match_sqaured = node.declare_parameter<double>("match_sqaured", 81.0);

        // 数据发布
        publish_odometry_without_downsample = node.declare_parameter<bool>("publish_odometry_without_downsample", false);

        // 初始重定位
        enable_relocalization = node.declare_parameter<bool>("enable_relocalization", false);
        enable_manual_pose_adjustment = node.declare_parameter<bool>("enable_manual_pose_adjustment", false);
        auto_initial_registration = node.declare_parameter<bool>("auto_initial_registration", true);
        prior_pcd_file = node.declare_parameter<std::string>("prior_pcd_file", "");
        init_pose = node.declare_parameter<std::vector<double>>(
                "init_pose", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        initial_registration_min_points = static_cast<size_t>(
                node.declare_parameter<long>("initial_registration_min_points", 2500));
        initial_registration_timeout_sec = node.declare_parameter<double>("initial_registration_timeout_sec", 80.0);
        registration_max_iterations = static_cast<int>(node.declare_parameter<long>("registration_max_iterations", 15));
        global_leaf_size = node.declare_parameter<double>("global_leaf_size", 0.1);
        registered_leaf_size = node.declare_parameter<double>("registered_leaf_size", 0.05);
        max_correspondence_distance = node.declare_parameter<double>("max_correspondence_distance", 1.0);
        icp_fitness_score_threshold = node.declare_parameter<double>("icp_fitness_score_threshold", 1.0);
    }

}// namespace small_point_lio
