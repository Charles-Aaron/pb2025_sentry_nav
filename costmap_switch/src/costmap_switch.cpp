#include <rclcpp/rclcpp.hpp>
#include <nav2_msgs/srv/clear_entire_costmap.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <algorithm>
#include <string>
#include <vector>

/**
 * @class CostmapSwitch
 * @brief 根据机器人是否位于指定矩形区域内，决定是否向 costmap 转发点云数据
 *
 * 若机器人在矩形内 → 按策略停止发布或发布空点云
 * 若机器人在矩形外 → 原样转发接收到的点云消息
 */
class CostmapSwitch : public rclcpp::Node
{
public:
  CostmapSwitch()
  : Node("costmap_switch")
  {
    // ========== 声明参数 ==========
    // 矩形四个顶点
    this->declare_parameter<double>("p1_x", 0.0);
    this->declare_parameter<double>("p1_y", 0.0);
    this->declare_parameter<double>("p2_x", 10.0);
    this->declare_parameter<double>("p2_y", 0.0);
    this->declare_parameter<double>("p3_x", 10.0);
    this->declare_parameter<double>("p3_y", 10.0);
    this->declare_parameter<double>("p4_x", 0.0);
    this->declare_parameter<double>("p4_y", 10.0);

    // TF 坐标系
    this->declare_parameter<std::string>("robot_frame", "base_link");
    this->declare_parameter<std::string>("global_frame", "map");

    // 订阅 & 发布话题
    this->declare_parameter<std::string>("global_sub_topic", "global_cloud");
    this->declare_parameter<std::string>("local_sub_topic", "local_cloud");
    this->declare_parameter<std::string>("global_pub_topic", "global_costmap_cloud");
    this->declare_parameter<std::string>("local_pub_topic", "local_costmap_cloud");
    this->declare_parameter<std::string>("global_inside_action", "suppress");
    this->declare_parameter<std::string>("local_inside_action", "empty");
    this->declare_parameter<bool>("clear_costmaps_on_enter", true);
    this->declare_parameter<std::vector<std::string>>(
      "clear_costmap_services",
      {
        "local_costmap/clear_entirely_local_costmap",
        "global_costmap/clear_entirely_global_costmap"
      });

    // ========== 获取参数 ==========
    loadPolygonParams();
    robot_frame_    = this->get_parameter("robot_frame").as_string();
    global_frame_   = this->get_parameter("global_frame").as_string();

    std::string global_sub = this->get_parameter("global_sub_topic").as_string();
    std::string local_sub  = this->get_parameter("local_sub_topic").as_string();
    std::string global_pub = this->get_parameter("global_pub_topic").as_string();
    std::string local_pub  = this->get_parameter("local_pub_topic").as_string();
    global_inside_action_ = this->get_parameter("global_inside_action").as_string();
    local_inside_action_ = this->get_parameter("local_inside_action").as_string();
    clear_costmaps_on_enter_ = this->get_parameter("clear_costmaps_on_enter").as_bool();
    clear_costmap_services_ =
      this->get_parameter("clear_costmap_services").as_string_array();

    // ========== TF2 初始化 ==========
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ========== QoS 配置 (兼容 livox RELIABLE / 其他 BEST_EFFORT) ==========
    // 这里使用系统默认 QoS (rclcpp::SensorDataQoS)，兼容性最好
    auto sub_qos = rclcpp::SensorDataQoS();
    auto pub_qos = rclcpp::SensorDataQoS();

    // ========== 订阅者 ==========
    global_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      global_sub, sub_qos,
      std::bind(&CostmapSwitch::globalCloudCallback, this, std::placeholders::_1));

    local_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      local_sub, sub_qos,
      std::bind(&CostmapSwitch::localCloudCallback, this, std::placeholders::_1));

    // ========== 发布者 ==========
    global_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(global_pub, pub_qos);
    local_pub_  = this->create_publisher<sensor_msgs::msg::PointCloud2>(local_pub, pub_qos);

    // ========== 清代价地图服务客户端 ==========
    for (const auto & service_name : clear_costmap_services_) {
      clear_costmap_clients_.push_back(
        this->create_client<nav2_msgs::srv::ClearEntireCostmap>(service_name));
    }
    clear_costmap_requested_.assign(clear_costmap_clients_.size(), false);

    RCLCPP_INFO(this->get_logger(), "CostmapSwitch node started");
    RCLCPP_INFO(this->get_logger(), "Robot frame: %s, Global frame: %s",
                robot_frame_.c_str(), global_frame_.c_str());
    RCLCPP_INFO(this->get_logger(), "Rectangle: (%.2f,%.2f) -> (%.2f,%.2f) -> (%.2f,%.2f) -> (%.2f,%.2f)",
                polygon_[0].x, polygon_[0].y, polygon_[1].x, polygon_[1].y,
                polygon_[2].x, polygon_[2].y, polygon_[3].x, polygon_[3].y);
    RCLCPP_INFO(this->get_logger(), "Global sub: [%s] -> pub: [%s]",
                global_sub.c_str(), global_pub.c_str());
    RCLCPP_INFO(this->get_logger(), "Local  sub: [%s] -> pub: [%s]",
                local_sub.c_str(), local_pub.c_str());
    RCLCPP_INFO(this->get_logger(), "Inside action: global=[%s], local=[%s]",
                global_inside_action_.c_str(), local_inside_action_.c_str());
    if (clear_costmaps_on_enter_) {
      for (const auto & service_name : clear_costmap_services_) {
        RCLCPP_INFO(this->get_logger(), "Clear costmap on enter service: [%s]",
                    service_name.c_str());
      }
    }
  }

private:
  // ========================================================================
  //  全局点云回调
  // ========================================================================
  void globalCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    processAndPublish(msg, global_pub_, "global", global_inside_action_);
  }

  // ========================================================================
  //  局部点云回调
  // ========================================================================
  void localCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    processAndPublish(msg, local_pub_, "local", local_inside_action_);
  }

  // ========================================================================
  //  通用处理逻辑
  // ========================================================================
  void processAndPublish(
    const sensor_msgs::msg::PointCloud2::SharedPtr & msg,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub,
    const std::string & scope,
    const std::string & inside_action)
  {
    bool inside = isRobotInsidePolygon();
    handleInsideTransition(inside);

    if (inside) {
      if (inside_action == "empty") {
        auto empty_msg = std::make_unique<sensor_msgs::msg::PointCloud2>(*msg);
        empty_msg->height = 1;
        empty_msg->width = 0;
        empty_msg->row_step = 0;
        empty_msg->data.clear();
        empty_msg->is_dense = true;
        pub->publish(std::move(empty_msg));

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "[%s] Robot INSIDE polygon -> publishing EMPTY cloud heartbeat", scope.c_str());
        return;
      }

      // 机器人在矩形内 → 不发布该次点云
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "[%s] Robot INSIDE polygon -> suppressing cloud publish", scope.c_str());
      return;
    } else {
      // 机器人在矩形外 → 原样转发
      auto fwd_msg = std::make_unique<sensor_msgs::msg::PointCloud2>(*msg);
      pub->publish(std::move(fwd_msg));

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "[%s] Robot OUTSIDE polygon -> forwarding cloud (%u points)",
        scope.c_str(), msg->width);
    }
  }

  // ========================================================================
  //  进入矩形区域边沿触发一次清图，离开后复位
  // ========================================================================
  void handleInsideTransition(bool inside)
  {
    if (!inside) {
      was_inside_polygon_ = false;
      std::fill(clear_costmap_requested_.begin(), clear_costmap_requested_.end(), false);
      return;
    }

    if (!was_inside_polygon_) {
      was_inside_polygon_ = true;
      std::fill(clear_costmap_requested_.begin(), clear_costmap_requested_.end(), false);
    }

    if (clear_costmaps_on_enter_) {
      clearCostmapsOnce();
    }
  }

  void clearCostmapsOnce()
  {
    for (size_t i = 0; i < clear_costmap_clients_.size(); ++i) {
      const auto & client = clear_costmap_clients_[i];
      const auto & service_name = clear_costmap_services_[i];

      if (clear_costmap_requested_[i]) {
        continue;
      }

      if (!client->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "Costmap clear service [%s] is not ready, skip this enter event",
          service_name.c_str());
        continue;
      }

      auto request = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
      clear_costmap_requested_[i] = true;
      client->async_send_request(
        request,
        [this, service_name](
          rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedFuture future) {
          try {
            future.get();
            RCLCPP_INFO(this->get_logger(), "Called costmap clear service [%s]",
              service_name.c_str());
          } catch (const std::exception & ex) {
            RCLCPP_WARN(this->get_logger(), "Costmap clear service [%s] failed: %s",
              service_name.c_str(), ex.what());
          }
        });
    }
  }

  // ========================================================================
  //  射线法判断机器人 (x,y) 是否在矩形多边形内
  // ========================================================================
  bool isRobotInsidePolygon()
  {
    // 获取机器人在 global_frame 下的坐标
    double robot_x = 0.0, robot_y = 0.0;
    if (!getRobotPoseInGlobal(robot_x, robot_y)) {
      // TF 查询失败时，保守策略：视为在矩形外（正常转发点云）
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "TF lookup failed, assuming robot OUTSIDE polygon");
      return false;
    }

    return pointInPolygon(robot_x, robot_y);
  }

  // ========================================================================
  //  通过 TF 获取机器人在地图坐标系下的 (x,y) 坐标
  // ========================================================================
  bool getRobotPoseInGlobal(double & x, double & y)
  {
    try {
      geometry_msgs::msg::TransformStamped transform_stamped;
      transform_stamped = tf_buffer_->lookupTransform(
        global_frame_, robot_frame_, tf2::TimePointZero, tf2::durationFromSec(0.5));

      x = transform_stamped.transform.translation.x;
      y = transform_stamped.transform.translation.y;
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "TF exception: %s", ex.what());
      return false;
    }
  }

  // ========================================================================
  //  射线法（Ray Casting）判断点是否在多边形内
  //  支持任意凸/凹多边形，边界点视为内部
  // ========================================================================
  bool pointInPolygon(double px, double py) const
  {
    const size_t n = polygon_.size();
    if (n < 3) return false;   // 不足以构成多边形

    bool inside = false;
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
      double xi = polygon_[i].x, yi = polygon_[i].y;
      double xj = polygon_[j].x, yj = polygon_[j].y;

      // 射线从左向右穿过边的判定
      if (((yi > py) != (yj > py)) &&
          (px < (xj - xi) * (py - yi) / (yj - yi) + xi))
      {
        inside = !inside;
      }
    }
    return inside;
  }

  // ========================================================================
  //  从参数重新加载多边形顶点
  // ========================================================================
  void loadPolygonParams()
  {
    polygon_.clear();
    polygon_.push_back({
      this->get_parameter("p1_x").as_double(),
      this->get_parameter("p1_y").as_double()});
    polygon_.push_back({
      this->get_parameter("p2_x").as_double(),
      this->get_parameter("p2_y").as_double()});
    polygon_.push_back({
      this->get_parameter("p3_x").as_double(),
      this->get_parameter("p3_y").as_double()});
    polygon_.push_back({
      this->get_parameter("p4_x").as_double(),
      this->get_parameter("p4_y").as_double()});
  }

  // ========================================================================
  //  成员变量
  // ========================================================================
  struct Point { double x, y; };
  std::vector<Point> polygon_;

  std::string robot_frame_;
  std::string global_frame_;
  std::string global_inside_action_;
  std::string local_inside_action_;
  bool clear_costmaps_on_enter_ = true;
  bool was_inside_polygon_ = false;
  std::vector<std::string> clear_costmap_services_;
  std::vector<bool> clear_costmap_requested_;

  // TF2
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // 订阅者
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr global_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr local_sub_;

  // 发布者
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_pub_;

  std::vector<rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr>
    clear_costmap_clients_;
};

// ============================================================================
//  main
// ============================================================================
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CostmapSwitch>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
