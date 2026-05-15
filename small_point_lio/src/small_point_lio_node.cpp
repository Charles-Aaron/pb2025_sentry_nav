/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "small_point_lio_node.hpp"
#include "io/pcd_io.h"
#include "lidar_adapter/custom_mid360_driver.h"
#include "lidar_adapter/livox_custom_msg.h"
#include "lidar_adapter/livox_pointcloud2.h"
#include "lidar_adapter/unitree_lidar.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace small_point_lio {

    namespace {

        builtin_interfaces::msg::Time to_builtin_time(const double timestamp) {
            builtin_interfaces::msg::Time time_msg;
            time_msg.sec = std::floor(timestamp);
            time_msg.nanosec = static_cast<uint32_t>((timestamp - static_cast<double>(time_msg.sec)) * 1e9);
            return time_msg;
        }

        builtin_interfaces::msg::Time latest_available_time() {
            builtin_interfaces::msg::Time time_msg;
            time_msg.sec = 0;
            time_msg.nanosec = 0;
            return time_msg;
        }

        sensor_msgs::msg::PointCloud2 create_xyz_i_cloud(
                const builtin_interfaces::msg::Time &stamp,
                const std::string &frame_id,
                const std::vector<Eigen::Vector3f> &pointcloud) {
            sensor_msgs::msg::PointCloud2 msg;
            msg.header.stamp = stamp;
            msg.header.frame_id = frame_id;
            msg.width = pointcloud.size();
            msg.height = 1;
            msg.fields.reserve(4);

            sensor_msgs::msg::PointField field;
            field.name = "x";
            field.offset = 0;
            field.datatype = sensor_msgs::msg::PointField::FLOAT32;
            field.count = 1;
            msg.fields.push_back(field);

            field.name = "y";
            field.offset = 4;
            msg.fields.push_back(field);

            field.name = "z";
            field.offset = 8;
            msg.fields.push_back(field);

            field.name = "intensity";
            field.offset = 12;
            msg.fields.push_back(field);

            msg.is_bigendian = false;
            msg.point_step = 16;
            msg.row_step = msg.width * msg.point_step;
            msg.data.resize(msg.row_step * msg.height);

            auto *pointer = reinterpret_cast<float *>(msg.data.data());
            for (const auto &point: pointcloud) {
                *pointer++ = point.x();
                *pointer++ = point.y();
                *pointer++ = point.z();
                *pointer++ = 0.0f;
            }
            msg.is_dense = false;
            return msg;
        }

    }// namespace

    SmallPointLioNode::SmallPointLioNode(const rclcpp::NodeOptions &options)
        : Node("small_point_lio", options) {
        std::string lidar_topic = declare_parameter<std::string>("lidar_topic", "/livox/lidar");
        std::string imu_topic = declare_parameter<std::string>("imu_topic", "/livox/imu");
        std::string lidar_type = declare_parameter<std::string>("lidar_type", "livox_pointcloud2");
        std::string lidar_frame = declare_parameter<std::string>("lidar_frame", "livox_frame");
        bool raw_output_mode = declare_parameter<bool>("raw_output_mode", false);
        std::string base_frame = declare_parameter<std::string>("base_frame", "base_link");
        std::string odom_frame = declare_parameter<std::string>("odom_frame", "odom");
        std::string body_frame = declare_parameter<std::string>("body_frame", "body");
        std::string odometry_topic = declare_parameter<std::string>("odometry_topic", "Odometry");
        std::string registered_cloud_topic = declare_parameter<std::string>("registered_cloud_topic", "cloud_registered");
        bool tf_send_en = declare_parameter<bool>("tf_send_en", false);
        std::string tf_child_frame = declare_parameter<std::string>("tf_child_frame", "aft_mapped");
        bool save_pcd = declare_parameter<bool>("save_pcd", false);
        small_point_lio = std::make_unique<small_point_lio::SmallPointLio>(*this);
        odometry_publisher = create_publisher<nav_msgs::msg::Odometry>(odometry_topic, 1000);
        pointcloud_publisher = create_publisher<sensor_msgs::msg::PointCloud2>(registered_cloud_topic, 1000);
        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        if (!raw_output_mode) {
            tf_buffer = std::make_unique<tf2_ros::Buffer>(get_clock());
            tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
        }
        if (save_pcd) {
            pointcloud_mapping = std::make_unique<util::PointcloudMapping>(0.02);
        }
        map_save_trigger = create_service<std_srvs::srv::Trigger>(
                "map_save",
                [this, save_pcd, lidar_frame](const std_srvs::srv::Trigger::Request::SharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res) {
                    if (!save_pcd) {
                        res->success = false;
                        res->message = "pcd save is disabled";
                        RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "pcd save is disabled");
                        return;
                    }
                    res->success = true;
                    RCLCPP_INFO(rclcpp::get_logger("small_point_lio"), "waiting for pcd saving ...");
                    auto pointcloud_to_save = std::make_shared<std::vector<Eigen::Vector3f>>();
                    {
                        std::scoped_lock lock(lio_mutex_);
                        *pointcloud_to_save = pointcloud_mapping->get_points();
                    }
                    std::thread([pointcloud_to_save, lidar_frame]() {
                        io::pcd::write_pcd(ROOT_DIR + "/pcd/scan.pcd", *pointcloud_to_save);
                        RCLCPP_INFO(rclcpp::get_logger("small_point_lio"), "save pcd success");
                    }).detach();
                });
        small_point_lio->set_odometry_callback([this, raw_output_mode, lidar_frame, base_frame, odom_frame, body_frame, tf_send_en, tf_child_frame](const common::Odometry &odometry) {
            last_odometry = odometry;

            const auto time_msg = to_builtin_time(odometry.timestamp);

            if (raw_output_mode) {
                nav_msgs::msg::Odometry odometry_msg;
                odometry_msg.header.stamp = time_msg;
                odometry_msg.header.frame_id = odom_frame;
                odometry_msg.child_frame_id = body_frame;
                odometry_msg.pose.pose.position.x = odometry.position.x();
                odometry_msg.pose.pose.position.y = odometry.position.y();
                odometry_msg.pose.pose.position.z = odometry.position.z();
                odometry_msg.pose.pose.orientation.x = odometry.orientation.x();
                odometry_msg.pose.pose.orientation.y = odometry.orientation.y();
                odometry_msg.pose.pose.orientation.z = odometry.orientation.z();
                odometry_msg.pose.pose.orientation.w = odometry.orientation.w();
                odometry_msg.twist.twist.linear.x = odometry.velocity.x();
                odometry_msg.twist.twist.linear.y = odometry.velocity.y();
                odometry_msg.twist.twist.linear.z = odometry.velocity.z();
                odometry_msg.twist.twist.angular.x = odometry.angular_velocity.x();
                odometry_msg.twist.twist.angular.y = odometry.angular_velocity.y();
                odometry_msg.twist.twist.angular.z = odometry.angular_velocity.z();
                odometry_publisher->publish(odometry_msg);

                if (tf_send_en && tf_broadcaster) {
                    geometry_msgs::msg::TransformStamped transform_stamped;
                    transform_stamped.header.stamp = time_msg;
                    transform_stamped.header.frame_id = odom_frame;
                    transform_stamped.child_frame_id = tf_child_frame;
                    transform_stamped.transform.translation.x = odometry.position.x();
                    transform_stamped.transform.translation.y = odometry.position.y();
                    transform_stamped.transform.translation.z = odometry.position.z();
                    transform_stamped.transform.rotation.x = odometry.orientation.x();
                    transform_stamped.transform.rotation.y = odometry.orientation.y();
                    transform_stamped.transform.rotation.z = odometry.orientation.z();
                    transform_stamped.transform.rotation.w = odometry.orientation.w();
                    tf_broadcaster->sendTransform(transform_stamped);
                }
                return;
            }

            if (!odom_alignment_initialized_) {
                try {
                    const auto base_frame_to_tracked_frame_transform =
                            tf_buffer->lookupTransform(base_frame, lidar_frame, latest_available_time());
                    tf2::fromMsg(base_frame_to_tracked_frame_transform.transform, odom_to_tracked_alignment_);
                    odom_alignment_initialized_ = true;
                    RCLCPP_INFO(
                            rclcpp::get_logger("small_point_lio"),
                            "Initialized odom alignment using %s -> %s static transform.",
                            base_frame.c_str(),
                            lidar_frame.c_str());
                } catch (tf2::TransformException &ex) {
                    RCLCPP_WARN_THROTTLE(
                            rclcpp::get_logger("small_point_lio"),
                            *get_clock(),
                            1000,
                            "Waiting for initial alignment transform from %s to %s: %s",
                            lidar_frame.c_str(),
                            base_frame.c_str(),
                            ex.what());
                    return;
                }
            }

            geometry_msgs::msg::TransformStamped tracked_frame_to_base_frame_transform;
            try {
                // The lidar can sit on a moving gimbal, so use the odometry timestamp
                // first and only fall back to the latest TF when the exact sample is unavailable.
                tracked_frame_to_base_frame_transform = tf_buffer->lookupTransform(lidar_frame, base_frame, time_msg);
            } catch (tf2::TransformException &ex) {
                try {
                    tracked_frame_to_base_frame_transform =
                            tf_buffer->lookupTransform(lidar_frame, base_frame, latest_available_time());
                    RCLCPP_WARN_THROTTLE(
                            rclcpp::get_logger("small_point_lio"),
                            *get_clock(),
                            1000,
                            "Falling back to latest TF from %s to %s after timestamped lookup failed: %s",
                            base_frame.c_str(),
                            lidar_frame.c_str(),
                            ex.what());
                } catch (tf2::TransformException &fallback_ex) {
                    RCLCPP_ERROR(
                            rclcpp::get_logger("small_point_lio"),
                            "Failed to lookup transform from %s to %s: %s",
                            base_frame.c_str(),
                            lidar_frame.c_str(),
                            fallback_ex.what());
                    return;
                }
            }

            tf2::Transform tf_odom_to_tracked_frame;
            tf_odom_to_tracked_frame.setOrigin(tf2::Vector3(odometry.position.x(), odometry.position.y(), odometry.position.z()));
            tf_odom_to_tracked_frame.setRotation(tf2::Quaternion(
                    odometry.orientation.x(),
                    odometry.orientation.y(),
                    odometry.orientation.z(),
                    odometry.orientation.w()));
            tf_odom_to_tracked_frame = odom_to_tracked_alignment_ * tf_odom_to_tracked_frame;

            tf2::Transform tf_tracked_frame_to_base_frame;
            tf2::fromMsg(tracked_frame_to_base_frame_transform.transform, tf_tracked_frame_to_base_frame);

            const tf2::Transform tf_odom_to_base_frame = tf_odom_to_tracked_frame * tf_tracked_frame_to_base_frame;

            geometry_msgs::msg::TransformStamped transform_stamped;
            transform_stamped.header.stamp = time_msg;
            transform_stamped.header.frame_id = odom_frame;
            transform_stamped.child_frame_id = base_frame;
            transform_stamped.transform = tf2::toMsg(tf_odom_to_base_frame);

            const Eigen::Quaterniond odom_to_tracked_frame_q(odometry.orientation.w(), odometry.orientation.x(), odometry.orientation.y(), odometry.orientation.z());
            const Eigen::Quaterniond odom_alignment_q(
                    odom_to_tracked_alignment_.getRotation().w(),
                    odom_to_tracked_alignment_.getRotation().x(),
                    odom_to_tracked_alignment_.getRotation().y(),
                    odom_to_tracked_alignment_.getRotation().z());
            const Eigen::Matrix3d odom_alignment_R = odom_alignment_q.normalized().toRotationMatrix();
            const Eigen::Matrix3d odom_to_tracked_frame_R = odom_alignment_R * odom_to_tracked_frame_q.normalized().toRotationMatrix();
            const Eigen::Quaterniond tracked_frame_to_base_frame_q(
                    tracked_frame_to_base_frame_transform.transform.rotation.w,
                    tracked_frame_to_base_frame_transform.transform.rotation.x,
                    tracked_frame_to_base_frame_transform.transform.rotation.y,
                    tracked_frame_to_base_frame_transform.transform.rotation.z);
            const Eigen::Matrix3d tracked_frame_to_base_frame_R = tracked_frame_to_base_frame_q.normalized().toRotationMatrix();
            const Eigen::Vector3d tracked_frame_to_base_frame_T(
                    tracked_frame_to_base_frame_transform.transform.translation.x,
                    tracked_frame_to_base_frame_transform.transform.translation.y,
                    tracked_frame_to_base_frame_transform.transform.translation.z);

            const Eigen::Vector3d tracked_linear_velocity_in_odom = odom_alignment_R * odometry.velocity;
            const Eigen::Vector3d base_linear_velocity_in_odom =
                    tracked_linear_velocity_in_odom + odom_to_tracked_frame_R * (odometry.angular_velocity.cross(tracked_frame_to_base_frame_T));
            const Eigen::Matrix3d odom_to_base_frame_R = odom_to_tracked_frame_R * tracked_frame_to_base_frame_R;
            const Eigen::Matrix3d base_frame_to_odom_R = odom_to_base_frame_R.transpose();
            const Eigen::Matrix3d base_frame_to_tracked_frame_R = tracked_frame_to_base_frame_R.transpose();
            const Eigen::Vector3d base_linear_velocity_in_base = base_frame_to_odom_R * base_linear_velocity_in_odom;
            const Eigen::Vector3d base_angular_velocity_in_base = base_frame_to_tracked_frame_R * odometry.angular_velocity;

            nav_msgs::msg::Odometry odometry_msg;
            odometry_msg.header.stamp = time_msg;
            odometry_msg.header.frame_id = odom_frame;
            odometry_msg.child_frame_id = base_frame;
            odometry_msg.pose.pose.position.x = transform_stamped.transform.translation.x;
            odometry_msg.pose.pose.position.y = transform_stamped.transform.translation.y;
            odometry_msg.pose.pose.position.z = transform_stamped.transform.translation.z;
            odometry_msg.pose.pose.orientation.x = transform_stamped.transform.rotation.x;
            odometry_msg.pose.pose.orientation.y = transform_stamped.transform.rotation.y;
            odometry_msg.pose.pose.orientation.z = transform_stamped.transform.rotation.z;
            odometry_msg.pose.pose.orientation.w = transform_stamped.transform.rotation.w;
            odometry_msg.twist.twist.linear.x = base_linear_velocity_in_base.x();
            odometry_msg.twist.twist.linear.y = base_linear_velocity_in_base.y();
            odometry_msg.twist.twist.linear.z = base_linear_velocity_in_base.z();
            odometry_msg.twist.twist.angular.x = base_angular_velocity_in_base.x();
            odometry_msg.twist.twist.angular.y = base_angular_velocity_in_base.y();
            odometry_msg.twist.twist.angular.z = base_angular_velocity_in_base.z();

            tf_broadcaster->sendTransform(transform_stamped);
            odometry_publisher->publish(odometry_msg);
        });
        small_point_lio->set_pointcloud_callback([this, save_pcd, odom_frame](const std::vector<Eigen::Vector3f> &pointcloud) {
            const auto time_msg = to_builtin_time(last_odometry.timestamp);
            pointcloud_publisher->publish(create_xyz_i_cloud(time_msg, odom_frame, pointcloud));
            if (save_pcd) {
                for (const auto &point: pointcloud) {
                    pointcloud_mapping->add_point(point);
                }
            }
        });
        initial_pose_subscriber = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "initialpose",
                10,
                [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
                    std::scoped_lock lock(lio_mutex_);
                    Eigen::Isometry3d initial_guess = Eigen::Isometry3d::Identity();
                    initial_guess.translation() << msg->pose.pose.position.x,
                            msg->pose.pose.position.y,
                            msg->pose.pose.position.z;

                    Eigen::Quaterniond q(
                            msg->pose.pose.orientation.w,
                            msg->pose.pose.orientation.x,
                            msg->pose.pose.orientation.y,
                            msg->pose.pose.orientation.z);
                    if (q.norm() < 1e-6) {
                        RCLCPP_WARN(rclcpp::get_logger("small_point_lio"), "ignore /initialpose with invalid quaternion");
                        return;
                    }
                    initial_guess.linear() = q.normalized().toRotationMatrix();
                    small_point_lio->request_relocalization(initial_guess);
                });
        manual_pose_delta_subscriber = create_subscription<geometry_msgs::msg::TwistStamped>(
                "manual_pose_delta",
                10,
                [this, base_frame, body_frame, odom_frame](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    std::scoped_lock lock(lio_mutex_);
                    const std::string &frame_id = msg->header.frame_id;
                    const bool delta_in_body_frame =
                            frame_id == "base_link" || frame_id == base_frame || frame_id == body_frame;
                    if (!frame_id.empty() && !delta_in_body_frame && frame_id != odom_frame && frame_id != "map" && frame_id != "camera_init") {
                        RCLCPP_WARN(
                                rclcpp::get_logger("small_point_lio"),
                                "manual_pose_delta frame_id [%s] is not recognized; treating it as odom-frame delta",
                                frame_id.c_str());
                    }

                    const Eigen::Vector3d translation_delta(
                            msg->twist.linear.x,
                            msg->twist.linear.y,
                            msg->twist.linear.z);
                    small_point_lio->apply_manual_pose_delta(
                            translation_delta,
                            msg->twist.angular.z,
                            delta_in_body_frame);
                });
        if (lidar_type == "livox_custom_msg") {
#ifdef HAVE_LIVOX_DRIVER
            lidar_adapter = std::make_unique<LivoxCustomMsgAdapter>();
#else
            RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "livox_custom_msg requested but not available!");
            rclcpp::shutdown();
            return;
#endif
        } else if (lidar_type == "livox_pointcloud2") {
            lidar_adapter = std::make_unique<LivoxPointCloud2Adapter>();
        } else if (lidar_type == "custom_mid360_driver") {
            lidar_adapter = std::make_unique<CustomMid360DriverAdapter>();
        } else if (lidar_type == "unilidar") {
            lidar_adapter = std::make_unique<UnilidarAdapter>();
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "unknwon lidar type");
            rclcpp::shutdown();
            return;
        }
        lidar_adapter->setup_subscription(this, lidar_topic, [this](const std::vector<common::Point> &pointcloud) {
            std::scoped_lock lock(lio_mutex_);
            try {
                small_point_lio->on_point_cloud_callback(pointcloud);
                small_point_lio->handle_once();
            } catch (const std::exception &ex) {
                RCLCPP_ERROR(
                        rclcpp::get_logger("small_point_lio"),
                        "Unhandled exception in lidar callback with %zu points: %s",
                        pointcloud.size(),
                        ex.what());
            }
        });
        imu_subsciber = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic,
                rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::Imu &msg) {
                    std::scoped_lock lock(lio_mutex_);
                    common::ImuMsg imu_msg;
                    imu_msg.angular_velocity = Eigen::Vector3d(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
                    imu_msg.linear_acceleration = Eigen::Vector3d(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
                    imu_msg.timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
                    try {
                        small_point_lio->on_imu_callback(imu_msg);
                        small_point_lio->handle_once();
                    } catch (const std::exception &ex) {
                        RCLCPP_ERROR(
                                rclcpp::get_logger("small_point_lio"),
                                "Unhandled exception in imu callback at %.9f: %s",
                                imu_msg.timestamp,
                                ex.what());
                    }
                });
    }

}// namespace small_point_lio

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(small_point_lio::SmallPointLioNode)
