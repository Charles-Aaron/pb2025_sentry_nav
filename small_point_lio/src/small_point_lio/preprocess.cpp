/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "preprocess.h"
#include "parameters.h"

namespace small_point_lio {

    bool Preprocess::is_point_in_self_filter_box(const common::Point &point) const {
        if (parameters == nullptr || !parameters->self_filter_box_enabled) {
            return false;
        }

        const auto &position = point.position;
        return position.x() >= parameters->self_filter_box_min.x() &&
               position.x() <= parameters->self_filter_box_max.x() &&
               position.y() >= parameters->self_filter_box_min.y() &&
               position.y() <= parameters->self_filter_box_max.y() &&
               position.z() >= parameters->self_filter_box_min.z() &&
               position.z() <= parameters->self_filter_box_max.z();
    }

    void Preprocess::reset() {
        imu_deque.clear();
        point_deque.clear();
        dense_point_deque.clear();
        last_timestamp_lidar = -1;
        last_timestamp_imu = -1;
        last_timestamp_dense_point = -1;
    }

    void Preprocess::on_point_cloud_callback(const std::vector<common::Point> &pointcloud) {
        dense_points.clear();
        dense_points.reserve(pointcloud.size());
        filtered_points.clear();
        filtered_points.reserve(pointcloud.size());
        for (size_t i = 0; i < pointcloud.size(); i++) {
            const auto &point = pointcloud[i];
            bool in_self_filter_box = is_point_in_self_filter_box(point);
            if (point.timestamp >= last_timestamp_dense_point && !in_self_filter_box) {
                dense_points.push_back(point);
            }
            if (i % parameters->point_filter_num != 0) {
                continue;
            }
            if (point.timestamp < last_timestamp_lidar) {
                continue;
            }
            if (in_self_filter_box) {
                continue;
            }
            float dist = point.position.squaredNorm();
            if (dist < parameters->min_distance_squared || dist > parameters->max_distance_squared) {
                continue;
            }
            filtered_points.push_back(point);
        }
        if (parameters->space_downsample) {
            downsampler.voxelgrid_sampling(filtered_points, processed_pointcloud, parameters->space_downsample_leaf_size);
        } else {
            processed_pointcloud = std::move(filtered_points);
        }
        sort(dense_points.begin(), dense_points.end(),
             [](const auto &x, const auto &y) {
                 return x.timestamp < y.timestamp;
             });
        sort(processed_pointcloud.begin(), processed_pointcloud.end(),
             [](const auto &x, const auto &y) {
                 return x.timestamp < y.timestamp;
             });
        if (!dense_points.empty()) {
            last_timestamp_dense_point = dense_points.back().timestamp;
            dense_point_deque.insert(dense_point_deque.end(), dense_points.begin(), dense_points.end());
        }
        if (!processed_pointcloud.empty()) {
            last_timestamp_lidar = processed_pointcloud.back().timestamp;
            point_deque.insert(point_deque.end(), processed_pointcloud.begin(), processed_pointcloud.end());
        }
    }

    void Preprocess::on_imu_callback(const common::ImuMsg &imu_msg) {
        if (imu_msg.timestamp < last_timestamp_imu) {
            RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "imu loop back");
            return;
        }
        imu_deque.emplace_back(imu_msg);
        last_timestamp_imu = imu_msg.timestamp;
    }

}// namespace small_point_lio
