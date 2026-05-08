/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#ifdef HAVE_LIVOX_DRIVER

#include "base_lidar.h"
#include <cmath>
#include <livox_ros_driver2/msg/custom_msg.hpp>

namespace small_point_lio {

    class LivoxCustomMsgAdapter : public LidarAdapterBase {
    private:
        rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr subscription;

    public:
        inline void setup_subscription(rclcpp::Node *node, const std::string &topic, std::function<void(const std::vector<common::Point> &)> callback) override {
            const auto time_source = node->declare_parameter<std::string>("livox_lidar_time_source", "ros_header");
            const auto time_offset_to_imu = node->declare_parameter<double>("lidar_time_offset_to_imu", 0.0);
            subscription = node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                    topic,
                    rclcpp::SensorDataQoS(),
                    [callback, time_source, time_offset_to_imu](const livox_ros_driver2::msg::CustomMsg &msg) {
                        const double header_time =
                                static_cast<double>(msg.header.stamp.sec) +
                                static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
                        const double timebase_time = static_cast<double>(msg.timebase) * 1e-9;
                        double base_time = header_time;
                        if (time_source == "timebase") {
                            base_time = timebase_time;
                        } else if (time_source == "auto" && std::abs(header_time - timebase_time) <= 0.2) {
                            base_time = timebase_time;
                        }

                        std::vector<common::Point> pointcloud;
                        pointcloud.reserve(msg.points.size());
                        for (const auto &point: msg.points) {
                            if ((point.tag & 0b00111111) == 0b00000000) {
                                common::Point new_point;
                                new_point.position << point.x, point.y, point.z;
                                new_point.timestamp =
                                        base_time + static_cast<double>(point.offset_time) * 1e-9 +
                                        time_offset_to_imu;
                                pointcloud.push_back(new_point);
                            }
                        }
                        callback(pointcloud);
                    });
        }
    };

}// namespace small_point_lio

#endif
