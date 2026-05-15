#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <array>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

class PointCloudFilter : public rclcpp::Node
{
public:
  PointCloudFilter()
  : Node("pointcloud_filter")
  {
    z_threshold_ = this->declare_parameter<double>("z_threshold", 1.5);
    input_topic_ = this->declare_parameter<std::string>("input_topic", "registered_scan");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "filter_cloud");
    this->declare_parameter(
      "remove_boxes",
      rclcpp::ParameterValue(std::vector<std::string>{}));
    parse_remove_boxes(this->get_parameter("remove_boxes").as_string_array());

    auto subscriber_qos = rclcpp::QoS(rclcpp::KeepLast(10));
    subscriber_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    subscriber_qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_,
      subscriber_qos,
      std::bind(&PointCloudFilter::pointcloud_callback, this, std::placeholders::_1));

    auto publisher_qos = rclcpp::QoS(rclcpp::KeepLast(10));
    publisher_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    publisher_qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    publisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, publisher_qos);

    RCLCPP_INFO(
      this->get_logger(),
      "PointCloudFilter node started: input=%s output=%s z_threshold=%.2f remove_boxes=%zu",
      input_topic_.c_str(), output_topic_.c_str(), z_threshold_, remove_boxes_.size());
  }

private:
    struct Box
    {
      float min_x;
      float max_x;
      float min_y;
      float max_y;
      float min_z;
      float max_z;
    };

    void parse_remove_boxes(const std::vector<std::string> & box_specs)
    {
      for (const auto & spec : box_specs) {
        std::istringstream stream(spec);
        std::array<float, 6> values{};
        bool valid = true;
        for (auto & value : values) {
          if (!(stream >> value)) {
            RCLCPP_WARN(
              this->get_logger(),
              "Ignoring invalid remove box '%s'. Expected: min_x max_x min_y max_y min_z max_z",
              spec.c_str());
            valid = false;
            break;
          }
        }

        std::string trailing;
        if (valid && !(stream >> trailing)) {
          remove_boxes_.push_back(
            Box{values[0], values[1], values[2], values[3], values[4], values[5]});
        } else if (valid) {
          RCLCPP_WARN(
            this->get_logger(),
            "Ignoring invalid remove box '%s'. Too many values, expected 6 numbers",
            spec.c_str());
        }
      }
    }

    bool point_in_remove_box(const pcl::PointXYZI & point) const
    {
      for (const auto & box : remove_boxes_) {
        if (
          point.x >= box.min_x && point.x <= box.max_x &&
          point.y >= box.min_y && point.y <= box.max_y &&
          point.z >= box.min_z && point.z <= box.max_z)
        {
          return true;
        }
      }

      return false;
    }

    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZI>);
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZI>);

      try {
        pcl::fromROSMsg(*msg, *cloud_in);

        if (cloud_in->points.empty()) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000, "Received empty point cloud");
          return;
        }

        if (remove_boxes_.empty()) {
          pcl::PassThrough<pcl::PointXYZI> pass;
          pass.setInputCloud(cloud_in);
          pass.setFilterFieldName("z");
          pass.setFilterLimits(-std::numeric_limits<float>::max(), static_cast<float>(z_threshold_));
          pass.setKeepOrganized(false);
          pass.filter(*cloud_filtered);
        } else {
          cloud_filtered->header = cloud_in->header;
          cloud_filtered->is_dense = cloud_in->is_dense;
          cloud_filtered->points.reserve(cloud_in->points.size());

          for (const auto & point : cloud_in->points) {
            if (point.z <= z_threshold_ && !point_in_remove_box(point)) {
              cloud_filtered->points.push_back(point);
            }
          }

          cloud_filtered->width = static_cast<std::uint32_t>(cloud_filtered->points.size());
          cloud_filtered->height = 1;
        }

        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*cloud_filtered, output_msg);
        output_msg.header = msg->header;
        publisher_->publish(output_msg);

      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "Error processing point cloud: %s", e.what());
      }
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    double z_threshold_;
    std::string input_topic_;
    std::string output_topic_;
    std::vector<Box> remove_boxes_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PointCloudFilter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
