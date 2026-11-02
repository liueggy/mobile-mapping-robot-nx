#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "unitree_navigation_msgs/action/navigate_to_node.hpp"
#include "unitree_topo_nav/arrival_evaluator.hpp"
#include "unitree_topo_nav/command_source_selector.hpp"
#include "unitree_topo_nav/graph_planner.hpp"
#include "unitree_topo_nav/localization_quality_adapter.hpp"
#include "unitree_topo_nav/navigation_session.hpp"
#include "unitree_topo_nav/obstacle_cloud_adapter.hpp"
#include "unitree_topo_nav/obstacle_wait_policy.hpp"
#include "unitree_topo_nav/pose_provider.hpp"
#include "unitree_topo_nav/route_context_builder.hpp"
#include "unitree_topo_nav/safety_runtime_adapter.hpp"
#include "unitree_topo_nav/segment_controller.hpp"
#include "unitree_topo_nav/start_boost_controller.hpp"
#include "unitree_topo_nav/srv/plan_path.hpp"
#include "unitree_topo_nav/srv/record_waypoint.hpp"
#include "unitree_topo_nav/srv/set_topology_file.hpp"
#include "unitree_topo_nav/topology_constraints.hpp"
#include "unitree_topo_nav/topology_store.hpp"
#include "unitree_topo_nav/tf_jump_guard.hpp"
#include "unitree_topo_nav/transition_heading.hpp"
#include "unitree_topo_nav/waypoint_verification.hpp"

namespace unitree_topo_nav
{

namespace
{

using NavigateToNode = unitree_navigation_msgs::action::NavigateToNode;
using GoalHandleNavigateToNode = rclcpp_action::ServerGoalHandle<NavigateToNode>;
using json = nlohmann::json;

double quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double distance2d(const Pose2D & a, const Pose2D & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::hypot(dx, dy);
}

std::optional<TopologyNode> findNode(const TopologyMap & topology, const std::string & name)
{
  const auto it = std::find_if(
    topology.nodes.begin(),
    topology.nodes.end(),
    [&](const TopologyNode & node) {return node.name == name;});
  if (it == topology.nodes.end()) {
    return std::nullopt;
  }
  return *it;
}

TopologyNode makeStartEdgeProjectionNode(
  const NearestEdgeResult & nearest_edge,
  const TopologyNode & projected_start,
  const std::optional<TopologyNode> & first_route_target)
{
  TopologyNode projection = projected_start;
  projection.pose = nearest_edge.projection;
  if (first_route_target) {
    const double dx = first_route_target->pose.x - projection.pose.x;
    const double dy = first_route_target->pose.y - projection.pose.y;
    if (std::hypot(dx, dy) > 1e-9) {
      projection.pose.yaw = std::atan2(dy, dx);
    }
  }
  return projection;
}

std::vector<std::string> externalPlannedNodes(
  const PlannedPath & planned,
  const ProjectedStartGraph & projected_start)
{
  auto node_names = planned.node_names;
  if (projected_start.temporary_start_node && !node_names.empty() &&
    node_names.front() == projected_start.start_node)
  {
    node_names.erase(node_names.begin());
  }
  return node_names;
}

json makeEmptyTopologyJson(const std::filesystem::path & path)
{
  return json{
    {"map_name", path.parent_path().filename().string()},
    {"nodes", json::array()},
    {"edges", json::array()},
    {"tasks", json::array()},
  };
}

json readTopologyJson(const std::filesystem::path & path)
{
  if (!std::filesystem::exists(path)) {
    return makeEmptyTopologyJson(path);
  }

  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("failed to open topology file: " + path.string());
  }
  json root = json::parse(input);
  if (!root.contains("nodes") || !root["nodes"].is_array()) {
    root["nodes"] = json::array();
  }
  if (!root.contains("edges") || !root["edges"].is_array()) {
    root["edges"] = json::array();
  }
  if (!root.contains("tasks") || !root["tasks"].is_array()) {
    root["tasks"] = json::array();
  }
  if (!root.contains("map_name") || !root["map_name"].is_string()) {
    root["map_name"] = path.parent_path().filename().string();
  }
  return root;
}

void writeTopologyJson(const std::filesystem::path & path, const json & root)
{
  if (!path.parent_path().empty()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("failed to write topology file: " + path.string());
  }
  output << root.dump(2) << '\n';
}

}  // namespace

class TopoNavNode : public rclcpp::Node
{
 public:
  TopoNavNode()
  : Node("topo_nav_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    topology_file_ = this->declare_parameter<std::string>("topology_file", "");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_nav");
    robot_model_ = this->declare_parameter<std::string>("robot_model", "g1");
    drive_mode_ = this->declare_parameter<std::string>("drive_mode", "forward_only");
    body_frame_ = this->declare_parameter<std::string>("body_frame", "body");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    tf_jump_guard_config_.odom_translation_jump_m =
      this->declare_parameter<double>("odom_body_translation_jump_m", 0.35);
    tf_jump_guard_config_.odom_yaw_jump_rad =
      this->declare_parameter<double>("odom_body_yaw_jump_rad", 0.60);
    tf_jump_guard_config_.map_translation_jump_m =
      this->declare_parameter<double>("map_body_translation_jump_m", 0.35);
    tf_jump_guard_config_.map_yaw_jump_rad =
      this->declare_parameter<double>("map_body_yaw_jump_rad", 0.60);
    tf_jump_guard_config_.window_sec =
      this->declare_parameter<double>("tf_guard_window_sec", 0.5);
    tf_jump_guard_config_.odom_window_translation_m =
      this->declare_parameter<double>("odom_body_window_translation_m", 1.0);
    tf_jump_guard_config_.odom_window_yaw_rad =
      this->declare_parameter<double>("odom_body_window_yaw_rad", 1.0);
    tf_jump_guard_config_.map_window_translation_m =
      this->declare_parameter<double>("map_body_window_translation_m", 1.0);
    tf_jump_guard_config_.map_window_yaw_rad =
      this->declare_parameter<double>("map_body_window_yaw_rad", 1.0);
    tf_jump_guard_config_.map_odom_window_translation_mismatch =
      this->declare_parameter<double>("map_odom_window_translation_mismatch", 0.5);
    tf_jump_guard_config_.map_odom_window_yaw_mismatch_rad =
      this->declare_parameter<double>("map_odom_window_yaw_mismatch_rad", 0.5);
    tf_jump_guard_config_.max_sample_gap_sec =
      this->declare_parameter<double>("tf_max_sample_gap_sec", 1.0);
    tf_jump_guard_config_.max_odom_translation_rate_mps =
      this->declare_parameter<double>("tf_max_odom_translation_rate_mps", 2.0);
    tf_jump_guard_config_.max_odom_yaw_rate_radps =
      this->declare_parameter<double>("tf_max_odom_yaw_rate_radps", 2.0);
    tf_jump_guard_config_.max_map_translation_rate_mps =
      this->declare_parameter<double>("tf_max_map_translation_rate_mps", 2.0);
    tf_jump_guard_config_.max_map_yaw_rate_radps =
      this->declare_parameter<double>("tf_max_map_yaw_rate_radps", 2.0);
    navigation_session_config_.normal_tf = tf_jump_guard_config_;
    pose_provider_config_.lookup_timeout_sec =
      this->declare_parameter<double>("tf_lookup_timeout_sec", 0.20);
    pose_provider_config_.source_stale_timeout_sec =
      this->declare_parameter<double>("tf_source_stale_timeout_sec", 0.50);
    pose_provider_config_.source_future_tolerance_sec =
      this->declare_parameter<double>("tf_source_future_tolerance_sec", 0.05);
    auto & stopped_tf = navigation_session_config_.stopped_tf;
    stopped_tf.observe_window_sec =
      this->declare_parameter<double>("stopped_tf_observe_window_sec", 0.50);
    stopped_tf.observe_timeout_sec =
      this->declare_parameter<double>("stopped_tf_observe_timeout_sec", 5.00);
    stopped_tf.sample_stale_timeout_sec =
      this->declare_parameter<double>("stopped_tf_sample_stale_timeout_sec", 0.50);
    stopped_tf.healthy_hold_sec =
      this->declare_parameter<double>("stopped_tf_healthy_hold_sec", 1.50);
    const int stopped_tf_minimum_fresh_samples =
      this->declare_parameter<int>("stopped_tf_minimum_fresh_samples", 6);
    stopped_tf.minimum_fresh_samples = stopped_tf_minimum_fresh_samples > 0 ?
      static_cast<std::uint32_t>(stopped_tf_minimum_fresh_samples) : 0U;
    stopped_tf.max_stopped_window_odom_translation_m = this->declare_parameter<double>(
      "stopped_tf_max_odom_window_translation_m", 0.05);
    stopped_tf.max_stopped_window_odom_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_odom_window_yaw_rad", 0.10);
    stopped_tf.max_stopped_window_map_translation_m = this->declare_parameter<double>(
      "stopped_tf_max_map_window_translation_m", 0.05);
    stopped_tf.max_stopped_window_map_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_map_window_yaw_rad", 0.10);
    stopped_tf.hard_odom_single_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_odom_single_translation_m", 0.35);
    stopped_tf.hard_odom_single_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_odom_single_yaw_rad", 0.60);
    stopped_tf.hard_map_single_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_map_single_translation_m", 1.00);
    stopped_tf.hard_map_single_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_map_single_yaw_rad", 0.60);
    stopped_tf.hard_odom_window_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_odom_window_translation_m", 1.00);
    stopped_tf.hard_odom_window_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_odom_window_yaw_rad", 1.00);
    stopped_tf.hard_map_window_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_map_window_translation_m", 1.00);
    stopped_tf.hard_map_window_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_map_window_yaw_rad", 1.00);
    stopped_tf.max_stopped_net_translation_m = this->declare_parameter<double>(
      "stopped_tf_max_net_translation_m", 0.15);
    stopped_tf.max_stopped_net_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_net_yaw_rad", 0.30);
    stopped_tf.max_stopped_cumulative_path_m = this->declare_parameter<double>(
      "stopped_tf_max_cumulative_path_m", 0.30);
    stopped_tf.max_stopped_cumulative_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_cumulative_yaw_rad", 0.60);
    stopped_tf.max_recovery_along_innovation_m = this->declare_parameter<double>(
      "stopped_tf_max_recovery_along_innovation_m", 0.20);
    stopped_tf.max_recovery_cross_innovation_m = this->declare_parameter<double>(
      "stopped_tf_max_recovery_cross_innovation_m", 0.15);
    stopped_tf.max_recovery_yaw_innovation_rad = this->declare_parameter<double>(
      "stopped_tf_max_recovery_yaw_innovation_rad", 0.30);
    stopped_tf.hard_along_innovation_m = this->declare_parameter<double>(
      "stopped_tf_hard_along_innovation_m", 1.00);
    stopped_tf.hard_cross_innovation_m = this->declare_parameter<double>(
      "stopped_tf_hard_cross_innovation_m", 1.00);
    stopped_tf.hard_yaw_innovation_rad = this->declare_parameter<double>(
      "stopped_tf_hard_yaw_innovation_rad", 0.60);
    stopped_tf.use_map_body_evidence = this->declare_parameter<bool>(
      "stopped_tf_use_map_body_evidence", true);
    route_recovery_tolerance_m_ =
      this->declare_parameter<double>("route_recovery_tolerance_m", 1.00);
    route_context_builder_config_.corridor_half_width =
      this->declare_parameter<double>("route_context_corridor_half_width", 1.00);
    route_context_builder_config_.absolute_max_deviation =
      this->declare_parameter<double>("route_context_absolute_max_deviation", 2.00);
    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 20.0);
    localization_quality_topic_ =
      this->declare_parameter<std::string>(
      "localization_quality_topic", "/localizer/quality");
    LocalizationQualityGateConfig localization_quality_config;
    localization_quality_config.stale_suspect_timeout_sec =
      this->declare_parameter<double>(
      "localization_quality_stale_suspect_timeout_sec", 1.5);
    localization_quality_config.stale_hard_timeout_sec =
      this->declare_parameter<double>(
      "localization_quality_stale_hard_timeout_sec", 2.5);
    localization_quality_config.suspect_consecutive_failures =
      this->declare_parameter<int>(
      "localization_quality_suspect_consecutive_failures", 1);
    localization_quality_config.hard_consecutive_failures =
      this->declare_parameter<int>(
      "localization_quality_hard_consecutive_failures", 2);
    localization_quality_config.recovery_consecutive_successes =
      this->declare_parameter<int>(
      "localization_quality_recovery_consecutive_successes", 2);
    localization_quality_config.producer_lost_after_failures =
      this->declare_parameter<int>(
      "localization_quality_producer_lost_after_failures", 2);
    localization_quality_config.producer_recover_after_successes =
      this->declare_parameter<int>(
      "localization_quality_producer_recover_after_successes", 2);
    goal_xy_tolerance_ = this->declare_parameter<double>("goal_xy_tolerance", 0.2);
    goal_yaw_tolerance_ = this->declare_parameter<double>("goal_yaw_tolerance", 0.15);
    arrival_config_.line_follow_position_tolerance =
      this->declare_parameter<double>("line_follow_position_tolerance", 0.10);
    arrival_config_.precise_xy_tolerance =
      this->declare_parameter<double>("precise_xy_tolerance", 0.02);
    arrival_config_.precise_yaw_tolerance =
      this->declare_parameter<double>("precise_yaw_tolerance", 0.05);
    arrival_config_.coarse_xy_tolerance =
      this->declare_parameter<double>("coarse_xy_tolerance", goal_xy_tolerance_);
    arrival_config_.coarse_yaw_tolerance =
      this->declare_parameter<double>("coarse_yaw_tolerance", goal_yaw_tolerance_);
    arrival_config_.final_relaxed_xy_tolerance =
      this->declare_parameter<double>(
      "final_relaxed_xy_tolerance", arrival_config_.final_relaxed_xy_tolerance);
    arrival_config_.final_relaxed_yaw_tolerance =
      this->declare_parameter<double>(
      "final_relaxed_yaw_tolerance", arrival_config_.final_relaxed_yaw_tolerance);
    transit_heading_tolerance_ =
      this->declare_parameter<double>(
      "transit_heading_tolerance", arrival_config_.coarse_yaw_tolerance);
    arrival_config_.fine_adjust_timeout_sec =
      this->declare_parameter<double>("fine_adjust_timeout_sec", 10.0);
    arrival_config_.final_adjust_timeout_sec =
      this->declare_parameter<double>("final_adjust_timeout_sec", 20.0);
    arrival_config_.coarse_adjust_timeout_sec = this->declare_parameter<double>("coarse_adjust_timeout_sec", 25.0);
    max_start_edge_distance_ = this->declare_parameter<double>("max_start_edge_distance", 1.0);
    min_waypoint_distance_ = this->declare_parameter<double>("min_waypoint_distance", 1.0);
    waypoint_verification_enabled_ =
      this->declare_parameter<bool>("waypoint_verification_enabled", true);
    waypoint_verification_config_.quality_stale_timeout_sec =
      this->declare_parameter<double>("waypoint_quality_stale_timeout_sec", 2.0);
    waypoint_verification_config_.max_map_odom_translation_mismatch_m =
      this->declare_parameter<double>(
      "waypoint_max_map_odom_translation_mismatch_m", 1.0);
    waypoint_verification_config_.max_map_odom_yaw_mismatch_rad =
      this->declare_parameter<double>(
      "waypoint_max_map_odom_yaw_mismatch_rad", 0.30);
    waypoint_verification_ = WaypointVerification(waypoint_verification_config_);
    controller_config_.max_vx = this->declare_parameter<double>("max_vx", 0.35);
    controller_config_.max_vy = this->declare_parameter<double>("max_vy", 0.2);
    controller_config_.max_wz = this->declare_parameter<double>("max_wz", 0.5);
    controller_config_.min_vx = this->declare_parameter<double>("min_vx", 0.10);
    controller_config_.min_wz = this->declare_parameter<double>("min_wz", 0.10);
    controller_config_.min_vy = this->declare_parameter<double>("min_vy", controller_config_.min_vx);
    start_boost_vx_ = this->declare_parameter<double>("start_boost_vx", 0.36);
    start_boost_timeout_sec_ =
      this->declare_parameter<double>("start_boost_timeout_sec", 1.0);
    start_boost_confirm_distance_m_ =
      this->declare_parameter<double>("start_boost_confirm_distance_m", 0.05);
    start_boost_wz_ = this->declare_parameter<double>("start_boost_wz", 0.75);
    start_yaw_boost_timeout_sec_ =
      this->declare_parameter<double>("start_yaw_boost_timeout_sec", 1.0);
    start_yaw_boost_confirm_rad_ =
      this->declare_parameter<double>("start_yaw_boost_confirm_rad", 1.047);
    controller_config_.kp_x = this->declare_parameter<double>("kp_x", 0.8);
    controller_config_.kp_y = this->declare_parameter<double>("kp_y", 0.8);
    controller_config_.kp_yaw = this->declare_parameter<double>("kp_yaw", 1.5);
    controller_config_.heading_align_tolerance =
      this->declare_parameter<double>("heading_align_tolerance", 0.8);
    controller_config_.max_line_heading_correction =
      this->declare_parameter<double>("max_line_heading_correction", 0.6);
    controller_config_.allow_reverse = this->declare_parameter<bool>("allow_reverse", false);
    controller_config_.allow_strafe = this->declare_parameter<bool>("allow_strafe", false);
    if (drive_mode_ != "forward_only") {
      RCLCPP_WARN(
        this->get_logger(),
        "drive_mode '%s' is not implemented yet; topo_nav_node will use forward_only control",
        drive_mode_.c_str());
    }

    obstacle_cloud_topic_ =
      this->declare_parameter<std::string>("obstacle_cloud_topic", "/fastlio2/body_cloud");
    const double obstacle_min_x = this->declare_parameter<double>("obstacle_min_x", 0.25);
    const double obstacle_max_x = this->declare_parameter<double>("obstacle_max_x", 0.9);
    const double obstacle_min_y = this->declare_parameter<double>("obstacle_min_y", -0.35);
    const double obstacle_max_y = this->declare_parameter<double>("obstacle_max_y", 0.35);
    const double obstacle_min_z = this->declare_parameter<double>("obstacle_min_z", -0.5);
    const double obstacle_max_z = this->declare_parameter<double>("obstacle_max_z", 0.5);
    const double robot_body_length = this->declare_parameter<double>("robot_body_length", 1.0);
    const double robot_body_width = this->declare_parameter<double>("robot_body_width", 0.6);
    const double obstacle_side_margin =
      this->declare_parameter<double>("obstacle_side_margin", 0.2);

    obstacle_roi_config_.front = {
      obstacle_min_x, obstacle_max_x,
      obstacle_min_y, obstacle_max_y,
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_front_roi_verified", false)};
    obstacle_roi_config_.rear = {
      this->declare_parameter<double>("obstacle_rear_min_x", -0.5),
      this->declare_parameter<double>("obstacle_rear_max_x", -0.25),
      this->declare_parameter<double>("obstacle_rear_min_y", -0.35),
      this->declare_parameter<double>("obstacle_rear_max_y", 0.35),
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_rear_roi_verified", false)};
    obstacle_roi_config_.left = {
      this->declare_parameter<double>("obstacle_left_min_x", -0.5),
      this->declare_parameter<double>("obstacle_left_max_x", 0.5),
      this->declare_parameter<double>("obstacle_left_min_y", 0.25),
      this->declare_parameter<double>("obstacle_left_max_y", 0.5),
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_left_roi_verified", false)};
    obstacle_roi_config_.right = {
      this->declare_parameter<double>("obstacle_right_min_x", -0.5),
      this->declare_parameter<double>("obstacle_right_max_x", 0.5),
      this->declare_parameter<double>("obstacle_right_min_y", -0.5),
      this->declare_parameter<double>("obstacle_right_max_y", -0.25),
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_right_roi_verified", false)};
    obstacle_rotation_roi_config_ = {
      robot_body_length,
      robot_body_width,
      this->declare_parameter<double>("rotation_center_x", 0.0),
      this->declare_parameter<double>("rotation_center_y", 0.0),
      this->declare_parameter<double>("rotation_clearance_margin", obstacle_side_margin),
      obstacle_min_z,
      obstacle_max_z,
      this->declare_parameter<bool>("obstacle_rotation_roi_verified", false)};
    const auto expanded_obstacle_roi = expandTranslationSafetyWidth(
      obstacle_roi_config_, robot_body_width, obstacle_side_margin);
    if (expanded_obstacle_roi) {
      obstacle_roi_config_ = *expanded_obstacle_roi;
    } else {
      obstacle_gate_config_.configuration_valid = false;
    }
    const int obstacle_min_points = this->declare_parameter<int>("obstacle_min_points", 5);
    obstacle_gate_config_.obstacle_min_points = obstacle_min_points > 0 ?
      static_cast<std::uint32_t>(obstacle_min_points) : 0U;
    obstacle_gate_config_.cloud_stale_timeout_sec =
      this->declare_parameter<double>("obstacle_cloud_stale_timeout_sec", 0.5);
    obstacle_gate_config_.require_verified_coverage =
      this->declare_parameter<bool>("obstacle_require_verified_coverage", false);
    obstacle_wait_sec_ = this->declare_parameter<double>("obstacle_wait_sec", 5.0);
    obstacle_max_wait_count_ =
      static_cast<unsigned int>(this->declare_parameter<int>("obstacle_max_wait_count", 6));

    const auto action_name =
      this->declare_parameter<std::string>("navigate_action_name", "/navigate_to_node");
    const auto set_topology_service =
      this->declare_parameter<std::string>("set_topology_service", "/topo_nav/set_topology_file");
    const auto plan_path_service =
      this->declare_parameter<std::string>("plan_path_service", "/topo_nav/plan_path");
    const auto record_waypoint_service =
      this->declare_parameter<std::string>("record_waypoint_service", "/topo_nav/record_waypoint");

    obstacle_cloud_adapter_ =
      std::make_unique<ObstacleCloudAdapter>(
      body_frame_, obstacle_roi_config_, obstacle_rotation_roi_config_);
    obstacle_safety_runtime_ = std::make_unique<ObstacleSafetyRuntime>(
      obstacle_roi_config_, obstacle_rotation_roi_config_, obstacle_gate_config_);
    localization_quality_gate_ =
      std::make_unique<LocalizationQualityCommandGate>(localization_quality_config);

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    safety_status_pub_ =
      this->create_publisher<unitree_navigation_msgs::msg::NavigationSafetyStatus>(
      this->declare_parameter<std::string>(
        "safety_status_topic", "/topo_nav/safety_status"),
      10);
    safety_event_pub_ = this->create_publisher<unitree_navigation_msgs::msg::SafetyEvent>(
      this->declare_parameter<std::string>("safety_event_topic", "/topo_nav/safety_event"),
      10);
    route_context_pub_ =
      this->create_publisher<unitree_navigation_msgs::msg::RouteContext>(
      this->declare_parameter<std::string>("route_context_topic", "/topo_nav/route_context"),
      10);
    if (!localization_quality_topic_.empty()) {
      localization_quality_sub_ =
        this->create_subscription<unitree_navigation_msgs::msg::LocalizationQuality>(
        localization_quality_topic_,
        localizationQualitySubscriptionQos(),
        std::bind(
          &TopoNavNode::localizationQualityCallback, this, std::placeholders::_1));
    }
    if (!obstacle_cloud_topic_.empty()) {
      obstacle_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        obstacle_cloud_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&TopoNavNode::obstacleCloudCallback, this, std::placeholders::_1));
    }

    set_topology_service_ = this->create_service<unitree_topo_nav::srv::SetTopologyFile>(
      set_topology_service,
      std::bind(&TopoNavNode::handleSetTopologyFile, this, std::placeholders::_1, std::placeholders::_2));
    plan_path_service_ = this->create_service<unitree_topo_nav::srv::PlanPath>(
      plan_path_service,
      std::bind(&TopoNavNode::handlePlanPath, this, std::placeholders::_1, std::placeholders::_2));
    record_waypoint_service_ = this->create_service<unitree_topo_nav::srv::RecordWaypoint>(
      record_waypoint_service,
      std::bind(&TopoNavNode::handleRecordWaypoint, this, std::placeholders::_1, std::placeholders::_2));

    navigate_action_server_ = rclcpp_action::create_server<NavigateToNode>(
      this,
      action_name,
      std::bind(&TopoNavNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TopoNavNode::handleCancel, this, std::placeholders::_1),
      std::bind(&TopoNavNode::handleAccepted, this, std::placeholders::_1));

    if (!topology_file_.empty()) {
      try {
        loadTopology(topology_file_, true);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load topology_file '%s': %s", topology_file_.c_str(), e.what());
      }
    }

    RCLCPP_INFO(
      this->get_logger(),
      "topo_nav_node started, robot_model=%s, drive_mode=%s, action=%s, topology_file=%s, cmd_vel=%s",
      robot_model_.c_str(),
      drive_mode_.c_str(),
      action_name.c_str(),
      topology_file_.empty() ? "<empty>" : topology_file_.c_str(),
      cmd_vel_topic_.c_str());
  }

 private:
  void loadTopology(const std::filesystem::path & path, bool create_if_missing)
  {
    if (path.empty()) {
      throw std::runtime_error("topology_path is empty");
    }
    if (!std::filesystem::exists(path)) {
      if (!create_if_missing) {
        throw std::runtime_error("topology file does not exist: " + path.string());
      }
      writeTopologyJson(path, makeEmptyTopologyJson(path));
    }

    auto loaded = topology_store_.load(path);
    std::lock_guard<std::mutex> lock(topology_mutex_);
    topology_ = std::move(loaded);
    topology_file_ = path.string();
    rebuildNodeIndexLocked();
  }

  TopologyMap topologySnapshot() const
  {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return topology_;
  }

  void rebuildNodeIndexLocked()
  {
    nodes_by_name_.clear();
    for (const auto & node : topology_.nodes) {
      nodes_by_name_[node.name] = node;
    }
  }

  std::optional<Pose2D> lookupBodyPose(
    const std::string & parent_frame,
    std::string * error_message = nullptr)
  {
    try {
      const auto tf = tf_buffer_.lookupTransform(
        parent_frame,
        body_frame_,
        tf2::TimePointZero,
        tf2::durationFromSec(0.2));

      Pose2D pose;
      pose.x = tf.transform.translation.x;
      pose.y = tf.transform.translation.y;
      pose.z = tf.transform.translation.z;
      pose.yaw = quatToYaw(tf.transform.rotation);
      if (
        !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) ||
        !std::isfinite(pose.yaw))
      {
        if (error_message != nullptr) {
          *error_message = "non-finite " + parent_frame + " -> " + body_frame_ + " transform";
        }
        return std::nullopt;
      }
      return pose;
    } catch (const std::exception & e) {
      if (error_message != nullptr) {
        *error_message = e.what();
      }
      return std::nullopt;
    }
  }

  std::optional<Pose2D> lookupCurrentPose(std::string * error_message = nullptr)
  {
    return lookupBodyPose(map_frame_, error_message);
  }

  WaypointVerificationDecision verifyWaypointEvidence(const Pose2D & map_pose)
  {
    WaypointEvidence evidence;
    evidence.pose_ready = true;
    evidence.map_body = {map_pose.x, map_pose.y, map_pose.yaw};

    std::string odom_error;
    const auto odom_pose = lookupBodyPose(odom_frame_, &odom_error);
    if (!odom_pose) {
      WaypointVerificationDecision decision;
      decision.reason = WaypointVerificationReason::kPoseUnavailable;
      decision.message = odom_error;
      return decision;
    }
    evidence.odom_body = {odom_pose->x, odom_pose->y, odom_pose->yaw};
    evidence.source_stamp_sec = this->now().seconds();
    evidence.steady_stamp_sec = steadyNowSeconds();

    const auto quality = evaluateLocalizationQualityRuntime(
      LocalizationQualityCommandCheckpoint::kFinalCommandPublish);
    evidence.quality_healthy =
      quality.action == LocalizationQualityGateAction::kAllowCommand;
    evidence.quality_fresh =
      quality.gate_decision.steady_age_sec <=
      waypoint_verification_config_.quality_stale_timeout_sec;
    return waypoint_verification_.evaluate(evidence, evidence.steady_stamp_sec);
  }

  void publishZeroCmd()
  {
    geometry_msgs::msg::Twist cmd;
    cmd_pub_->publish(cmd);
  }

  void publishTwist(const VelocityCommand & command)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = command.vx;
    msg.linear.y = controller_config_.allow_strafe ? command.vy : 0.0;
    msg.angular.z = command.wz;
    cmd_pub_->publish(msg);
  }

  static double steadyNowSeconds()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  static Pose2D toPose2D(
    const unitree_nav_safety::PlanarPose & pose,
    double z)
  {
    Pose2D converted;
    converted.x = pose.x;
    converted.y = pose.y;
    converted.z = z;
    converted.yaw = pose.yaw;
    return converted;
  }

  static unitree_nav_safety::PlanarPose toSafetyPose(const Pose2D & pose)
  {
    return {pose.x, pose.y, pose.yaw};
  }

  static SessionPoseSample toSessionPose(const CoherentPoseSample & sample)
  {
    SessionPoseSample converted;
    converted.map_body = sample.map_body;
    converted.odom_body = sample.odom_body;
    converted.source_stamp_sec = sample.source_stamp_sec;
    converted.steady_stamp_sec = sample.steady_stamp_sec;
    converted.unique_source_sample = sample.unique_source_sample;
    return converted;
  }

  static QualitySafetyView toQualityView(const LocalizationQualityDecision & decision)
  {
    QualitySafetyView view;
    view.evidence_state = decision.evidence_state;
    view.safety_state = decision.safety_state;
    view.command_allowed = decision.command_allowed;
    view.recovery_check_required = decision.recovery_check_required;
    view.hard_fault_latched = decision.hard_fault_latched;
    view.level1_recovery_eligible = decision.level1_recovery_eligible;
    view.sequence = decision.sequence;
    return view;
  }

  NavigationSessionTickInput makeSessionInput(
    const PoseProviderResult & pose_result,
    const LocalizationQualityRuntimeDecision & quality,
    const ObstacleRuntimeDecision & obstacle,
    const VelocityCommand & candidate,
    std::uint32_t segment_index,
    double steady_now_sec,
    bool cancel_requested) const
  {
    NavigationSessionTickInput input;
    input.cancel_requested = cancel_requested;
    input.active_segment_index = segment_index;
    input.steady_now_sec = steady_now_sec;
    input.pose_ready = pose_result.ready();
    if (pose_result.ready()) {
      input.pose = toSessionPose(pose_result.sample);
    }
    input.quality = toQualityView(quality.gate_decision);
    input.obstacle_evidence_valid =
      obstacle.gate_decision.cloud_valid &&
      obstacle.action != ObstacleGateAction::kFailSensor &&
      obstacle.action != ObstacleGateAction::kFailCommand;
    input.obstacle_clear = obstacle.action == ObstacleGateAction::kPublishCommand;
    input.required_inputs_fresh = rclcpp::ok();
    input.candidate_command = {candidate.vx, candidate.vy, candidate.wz};
    return input;
  }

  VelocityCommand obstacleEvidenceCandidate(const VelocityCommand & candidate) const
  {
    const auto probe = obstacleEvidenceProbeCommand(
      {candidate.vx, candidate.vy, candidate.wz}, controller_config_.max_vx);
    return {probe.vx, probe.vy, probe.wz};
  }

  std::uint64_t allocateSessionId()
  {
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (next_session_id_ == 0U) {
      next_session_id_ = 1U;
    }
    return next_session_id_++;
  }

  std::uint64_t allocateRouteId()
  {
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (next_route_id_ == 0U) {
      next_route_id_ = 1U;
    }
    return next_route_id_++;
  }

  void publishRouteContext(
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const TopologyNode & segment_start,
    const TopologyNode & target,
    const std::optional<TopologyNode> & next_node,
    bool final_goal)
  {
    if (!route_context_pub_) {
      return;
    }
    try {
      RouteContextBuilder builder(route_context_builder_config_);
      auto msg = builder.buildFollowEdge(
        route_id, segment_index, segment_start, target, next_node, final_goal);
      msg.header.stamp = this->now();
      msg.header.frame_id = map_frame_;
      route_context_pub_->publish(msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to build RouteContext for route=%lu segment=%u: %s",
        static_cast<unsigned long>(route_id),
        segment_index,
        e.what());
    }
  }

  ObstacleRuntimeDecision evaluateObstacleRuntime(
    const VelocityCommand & command)
  {
    const unitree_nav_safety::VelocityCommand safety_command{
      command.vx, command.vy, command.wz};
    return obstacle_safety_runtime_->evaluate(
      safety_command,
      obstacle_cloud_adapter_->snapshot(),
      this->now().seconds(),
      steadyNowSeconds());
  }

  LocalizationQualityRuntimeDecision evaluateLocalizationQualityRuntime(
    LocalizationQualityCommandCheckpoint checkpoint)
  {
    return localization_quality_gate_->evaluate(checkpoint);
  }

  unitree_nav_safety::SafetyCoordinatorDecision publishSafetyRuntime(
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const PoseProviderResult & pose_result,
    const LocalizationQualityRuntimeDecision & quality,
    const ObstacleRuntimeDecision & obstacle,
    const NavigationSessionTickOutput & output)
  {
    SafetyRuntimeContext context;
    context.route_id = route_id;
    context.segment_index = segment_index;
    context.pose_ready = pose_result.ready();
    context.pose_message = pose_result.message;
    context.stopped_tf_config = navigation_session_config_.stopped_tf;
    context.steady_now_sec = steadyNowSeconds();
    auto input = makeSafetyCoordinatorInput(context, quality, obstacle, output);
    auto decision = safety_coordinator_.evaluate(input);
    const auto stamp = this->now();
    safety_status_pub_->publish(
      toNavigationSafetyStatusMsg(decision.status, stamp, map_frame_));
    if (decision.event.has_value()) {
      safety_event_pub_->publish(toSafetyEventMsg(*decision.event, stamp, map_frame_));
      // Emit only on a new SafetyEvent, not every 20 Hz control tick.
      if (decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        RCLCPP_ERROR(
          this->get_logger(), "导航安全硬锁 route=%llu segment=%u event=%llu code=%s；%s",
          static_cast<unsigned long long>(route_id), segment_index,
          static_cast<unsigned long long>(decision.event->event_id),
          decision.status.fault_code.c_str(), decision.status.reason.c_str());
      }
    }
    return decision;
  }

  std::string sessionFailureMessage(const NavigationSessionTickOutput & output) const
  {
    if (output.reason != NavigationSessionReason::kStoppedTfFault) {
      return navigationSessionReasonCode(output.reason);
    }
    SafetyRuntimeContext context;
    context.stopped_tf_config = navigation_session_config_.stopped_tf;
    context.steady_now_sec = steadyNowSeconds();
    return stoppedTfFailureMessage(output, context);
  }

  static std::string localizationQualityFailureMessage(
    const LocalizationQualityRuntimeDecision & runtime)
  {
    return runtime.failure_code + ": " +
           localizationQualityReasonCode(runtime.gate_decision.reason);
  }

  void localizationQualityCallback(
    const unitree_navigation_msgs::msg::LocalizationQuality::SharedPtr msg)
  {
    localization_quality_gate_->updateEvidence(*msg);
  }

  void logObstacleGateLimitations(
    const unitree_nav_safety::DirectionalGateDecision & decision)
  {
    if (decision.unverified_directions != unitree_nav_safety::kDirectionNone) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Task 7A test profile is using unverified translation ROI mask=0x%02x; "
        "bridge-off test only",
        static_cast<unsigned int>(decision.unverified_directions));
    }
    if (decision.rotation_unchecked) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Angular command is not protected by a configured rotation swept ROI; "
        "bridge-off test only");
    }
    if (decision.rotation_unverified) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Task 7B test profile is using unverified rotation swept ROI; "
        "bridge-off test only");
    }
  }

  void obstacleCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    obstacle_cloud_adapter_->update(*msg, steadyNowSeconds());
    const auto health = obstacle_cloud_adapter_->snapshot();
    if (!health.frame_valid) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Obstacle cloud '%s' frame '%s' does not match required body frame '%s'",
        obstacle_cloud_topic_.c_str(),
        msg->header.frame_id.c_str(),
        body_frame_.c_str());
    } else if (!health.parse_valid) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to parse x/y/z fields from obstacle cloud '%s'",
        obstacle_cloud_topic_.c_str());
    }
  }

  void handleSetTopologyFile(
    const std::shared_ptr<unitree_topo_nav::srv::SetTopologyFile::Request> request,
    std::shared_ptr<unitree_topo_nav::srv::SetTopologyFile::Response> response)
  {
    const std::lock_guard<std::mutex> active_goal_lock(active_goal_mutex_);
    if (active_goal_reserved_) {
      publishZeroCmd();
      response->success = false;
      response->message = "cannot switch topology while a navigation goal is active";
      response->node_count = 0;
      response->edge_count = 0;
      return;
    }
    try {
      loadTopology(std::filesystem::path(request->topology_path), true);
      const auto snapshot = topologySnapshot();
      response->success = true;
      response->message = "topology loaded";
      response->node_count = static_cast<uint32_t>(snapshot.nodes.size());
      response->edge_count = static_cast<uint32_t>(snapshot.edges.size());
    } catch (const std::exception & e) {
      response->success = false;
      response->message = e.what();
      response->node_count = 0;
      response->edge_count = 0;
    }
  }

  void handlePlanPath(
    const std::shared_ptr<unitree_topo_nav::srv::PlanPath::Request> request,
    std::shared_ptr<unitree_topo_nav::srv::PlanPath::Response> response)
  {
    const auto topology = topologySnapshot();
    if (topology.nodes.empty()) {
      response->success = false;
      response->message = "topology has no nodes";
      return;
    }

    std::string start_node = request->start_node;
    TopologyMap planning_topology = topology;
    std::optional<ProjectedStartGraph> projected_start;
    std::optional<PlannedPath> projected_path;
    if (start_node.empty()) {
      std::string tf_error;
      const auto current_pose = lookupCurrentPose(&tf_error);
      if (!current_pose) {
        response->success = false;
        response->message = "cannot lookup current pose: " + tf_error;
        return;
      }
      const auto selected = selectRouteAwareStartPlan(
        topology, *current_pose, request->target_node, max_start_edge_distance_,
        controller_config_.max_vx, controller_config_.max_wz);
      if (!selected.success) {
        response->success = false;
        response->message = selected.message;
        return;
      }
      projected_start = selected.projected_start;
      projected_path = selected.path;
      start_node = projected_start->start_node;
      planning_topology = projected_start->topology;
    }

    const auto planned = projected_path ? *projected_path :
      GraphPlanner(planning_topology).plan(start_node, request->target_node);
    response->success = planned.success;
    response->message = planned.message;
    response->node_names = projected_start ?
      externalPlannedNodes(planned, *projected_start) : planned.node_names;
    response->total_weight = planned.total_weight;
  }

  void handleRecordWaypoint(
    const std::shared_ptr<unitree_topo_nav::srv::RecordWaypoint::Request> request,
    std::shared_ptr<unitree_topo_nav::srv::RecordWaypoint::Response> response)
  {
    const auto node_name = trim(request->node_name);
    const auto connect_from = trim(request->connect_from);
    if (node_name.empty()) {
      response->success = false;
      response->message = "node_name is empty";
      response->topology_path = topology_file_;
      return;
    }
    if (topology_file_.empty()) {
      response->success = false;
      response->message = "topology_file is not set";
      response->topology_path = topology_file_;
      return;
    }

    std::string tf_error;
    const auto current_pose = lookupCurrentPose(&tf_error);
    if (!current_pose) {
      response->success = false;
      response->message = "cannot lookup current pose: " + tf_error;
      response->topology_path = topology_file_;
      return;
    }

    if (waypoint_verification_enabled_) {
      const auto verification = verifyWaypointEvidence(*current_pose);
      if (!verification.allowed) {
        response->success = false;
        response->message = waypointVerificationReasonCode(verification.reason) +
          std::string(": ") + verification.message;
        response->topology_path = topology_file_;
        RCLCPP_WARN(
          this->get_logger(),
          "Waypoint verification rejected: %s",
          response->message.c_str());
        return;
      }
    }

    try {
      const std::filesystem::path path(topology_file_);
      auto root = readTopologyJson(path);

      auto & nodes = root["nodes"];
      auto & edges = root["edges"];
      const auto node_exists = [&](const std::string & name) {
        return std::any_of(nodes.begin(), nodes.end(), [&](const json & node) {
          return node.value("name", node.value("id", "")) == name;
        });
      };
      if (node_exists(node_name)) {
        response->success = false;
        response->message = "node already exists: " + node_name;
        response->topology_path = topology_file_;
        return;
      }
      if (request->create_edge && !connect_from.empty() && !node_exists(connect_from)) {
        response->success = false;
        response->message = "connect_from node not found: " + connect_from;
        response->topology_path = topology_file_;
        return;
      }

      TopologyMap existing_topology;
      for (const auto & raw_node : nodes) {
        const auto existing_name = raw_node.value("name", raw_node.value("id", ""));
        const auto parsed = nodeFromJson(nodes, existing_name);
        if (parsed) {
          existing_topology.nodes.push_back(*parsed);
        }
      }
      const auto spacing =
        validateWaypointSpacing(existing_topology, *current_pose, min_waypoint_distance_);
      if (!spacing.valid) {
        response->success = false;
        response->message =
          "waypoint is too close to node '" + spacing.nearest_node + "': " +
          std::to_string(spacing.distance) + "m < " +
          std::to_string(spacing.min_distance) + "m";
        response->topology_path = topology_file_;
        return;
      }

      nodes.push_back(json{
        {"name", node_name},
        {"x", current_pose->x},
        {"y", current_pose->y},
        {"z", current_pose->z},
        {"roll", current_pose->roll},
        {"pitch", current_pose->pitch},
        {"yaw", current_pose->yaw},
      });

      if (request->create_edge && !connect_from.empty() && connect_from != node_name) {
        const auto start_node = nodeFromJson(nodes, connect_from);
        if (!start_node) {
          throw std::runtime_error("connect_from node disappeared while recording edge");
        }
        const double length = std::sqrt(
          std::pow(current_pose->x - start_node->pose.x, 2.0) +
          std::pow(current_pose->y - start_node->pose.y, 2.0) +
          std::pow(current_pose->z - start_node->pose.z, 2.0));
        auto edge_name = connect_from + "_to_" + node_name;
        int suffix = 2;
        while (edgeNameExists(edges, edge_name)) {
          edge_name = connect_from + "_to_" + node_name + "_" + std::to_string(suffix++);
        }
        edges.push_back(json{
          {"name", edge_name},
          {"start_node", connect_from},
          {"end_node", node_name},
          {"length", length},
          {"weight", length},
          {"speed", 0.3},
          {"avoid_method", 0},
          {"obstacle_policy", "stop_wait"},
          {"bidirectional", true},
        });
      }

      root["metadata"] = json{
        {"updated_at", this->now().seconds()},
        {"node_count", nodes.size()},
        {"edge_count", edges.size()},
        {"task_count", root["tasks"].size()},
        {"topology_path", topology_file_},
      };
      writeTopologyJson(path, root);
      loadTopology(path, false);

      response->success = true;
      response->message = "waypoint recorded from map->body";
      response->topology_path = topology_file_;
    } catch (const std::exception & e) {
      response->success = false;
      response->message = e.what();
      response->topology_path = topology_file_;
    }
  }

  static std::string trim(const std::string & value)
  {
    const auto begin = std::find_if_not(value.begin(), value.end(), [](unsigned char c) {
      return std::isspace(c) != 0;
    });
    const auto end = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char c) {
      return std::isspace(c) != 0;
    }).base();
    if (begin >= end) {
      return "";
    }
    return std::string(begin, end);
  }

  static bool edgeNameExists(const json & edges, const std::string & name)
  {
    return std::any_of(edges.begin(), edges.end(), [&](const json & edge) {
      return edge.value("name", edge.value("id", "")) == name;
    });
  }

  static std::optional<TopologyNode> nodeFromJson(const json & nodes, const std::string & name)
  {
    for (const auto & raw : nodes) {
      if (raw.value("name", raw.value("id", "")) != name) {
        continue;
      }
      TopologyNode node;
      node.name = name;
      const auto pose = raw.contains("pose") && raw["pose"].is_object() ? raw["pose"] : raw;
      node.pose.x = pose.value("x", 0.0);
      node.pose.y = pose.value("y", 0.0);
      node.pose.z = pose.value("z", 0.0);
      node.pose.roll = pose.value("roll", 0.0);
      node.pose.pitch = pose.value("pitch", 0.0);
      node.pose.yaw = pose.value("yaw", 0.0);
      return node;
    }
    return std::nullopt;
  }

  enum class DriveStatus
  {
    kSucceeded,
    kFailed,
    kCanceled,
  };

  class ActiveGoalLease
  {
public:
    explicit ActiveGoalLease(TopoNavNode * owner)
    : owner_(owner)
    {
    }

    ~ActiveGoalLease()
    {
      if (owner_ != nullptr) {
        owner_->releaseActiveGoal();
      }
    }

    ActiveGoalLease(const ActiveGoalLease &) = delete;
    ActiveGoalLease & operator=(const ActiveGoalLease &) = delete;

private:
    TopoNavNode * owner_;
  };

  void releaseActiveGoal()
  {
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    active_goal_reserved_ = false;
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const NavigateToNode::Goal> goal)
  {
    if (trim(goal->target_node).empty()) {
      RCLCPP_WARN(this->get_logger(), "Reject empty navigate_to_node goal");
      return rclcpp_action::GoalResponse::REJECT;
    }
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (active_goal_reserved_) {
      RCLCPP_WARN(this->get_logger(), "Reject overlapping navigate_to_node goal");
      return rclcpp_action::GoalResponse::REJECT;
    }
    active_goal_reserved_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleNavigateToNode>)
  {
    publishZeroCmd();
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleNavigateToNode> goal_handle)
  {
    std::thread([this, goal_handle]() {executeGoal(goal_handle);}).detach();
  }

  struct InitialSafetyResult
  {
    DriveStatus status{DriveStatus::kFailed};
    std::optional<Pose2D> map_body_pose;
    std::string message;
  };

  InitialSafetyResult waitForInitialSafety(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    PoseProvider & pose_provider,
    std::uint64_t route_id,
    const std::string & target_node)
  {
    rclcpp::Rate rate(std::max(1.0, control_rate_hz_));
    std::unique_ptr<NavigationSession> session;
    constexpr std::uint32_t kPreflightSegmentIndex = 0U;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        publishZeroCmd();
        return {DriveStatus::kCanceled, std::nullopt, "navigation canceled"};
      }

      const double steady_now = steadyNowSeconds();
      const auto pose_result = pose_provider.sample(steady_now);
      if (!pose_result.ready() && !session) {
        publishZeroCmd();
        return {
          DriveStatus::kFailed, std::nullopt,
          "SAFETY_TF_EVIDENCE_UNAVAILABLE: " + pose_result.message};
      }

      if (!session) {
        NavigationSessionContext context;
        context.session_id = allocateSessionId();
        context.segment_index = kPreflightSegmentIndex;
        context.segment_start = pose_result.sample.map_body;
        context.segment_target = pose_result.sample.map_body;
        context.target_tolerance_m = std::max(0.05, goal_xy_tolerance_);
        context.route_recovery_tolerance_m = route_recovery_tolerance_m_;
        session = std::make_unique<NavigationSession>(context, navigation_session_config_);
      }

      const auto quality = evaluateLocalizationQualityRuntime(
        LocalizationQualityCommandCheckpoint::kActionInitialization);
      const VelocityCommand probe = obstacleEvidenceCandidate({});
      const auto obstacle = evaluateObstacleRuntime(probe);
      logObstacleGateLimitations(obstacle.gate_decision);
      auto input = makeSessionInput(
        pose_result, quality, obstacle, {}, kPreflightSegmentIndex, steady_now,
        goal_handle->is_canceling());
      const auto output = session->tick(input);
      const auto safety_decision = publishSafetyRuntime(
        route_id, kPreflightSegmentIndex, pose_result, quality, obstacle, output);
      publishZeroCmd();

      if (output.commit_quality_recovery) {
        localization_quality_gate_->completeProtectiveRecovery(
          output.quality_recovery_sequence);
      }
      if (output.directive == SessionActionDirective::kCanceled) {
        return {DriveStatus::kCanceled, std::nullopt, "navigation canceled"};
      }
      if (output.directive == SessionActionDirective::kAborted) {
        std::string message = sessionFailureMessage(output);
        if (!pose_result.ready() && !pose_result.message.empty()) {
          message += ": " + pose_result.message;
        } else if (!quality.failure_code.empty()) {
          message += ": " + localizationQualityFailureMessage(quality);
        } else if (!obstacle.failure_code.empty()) {
          message += ": " + obstacle.failure_code;
        }
        return {DriveStatus::kFailed, std::nullopt, message};
      }
      if (safety_decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        return {
          DriveStatus::kFailed, std::nullopt,
          safety_decision.status.fault_code.empty() ?
          std::string("SAFETY_FAULT_LOCKED") : safety_decision.status.fault_code};
      }

      publishFeedback(
        goal_handle,
        navigationSessionReasonCode(output.reason),
        "",
        target_node,
        0.0,
        0U);

      if (output.safety_state == unitree_nav_safety::SafetyState::kNormal &&
        output.phase == unitree_nav_safety::StopObservationPhase::kInactive &&
        output.reason == NavigationSessionReason::kNone &&
        pose_result.ready())
      {
        return {
          DriveStatus::kSucceeded,
          toPose2D(pose_result.sample.map_body, pose_result.sample.map_body_z),
          ""};
      }
      rate.sleep();
    }

    return {DriveStatus::kFailed, std::nullopt, "rclcpp shutdown during safety preflight"};
  }

  void executeGoal(const std::shared_ptr<GoalHandleNavigateToNode> goal_handle)
  {
    ActiveGoalLease active_goal_lease(this);
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<NavigateToNode::Result>();
    const auto target_node = trim(goal->target_node);
    std::string drive_error_message;

    auto finish_abort = [&](const std::string & message) {
        publishZeroCmd();
        result->success = false;
        if (goal_handle->is_canceling()) {
          result->message = "navigation canceled";
          goal_handle->canceled(result);
        } else {
          result->message = message;
          goal_handle->abort(result);
        }
      };
    auto finish_success = [&]() {
        publishZeroCmd();
        if (goal_handle->is_canceling()) {
          result->success = false;
          result->message = "navigation canceled";
          goal_handle->canceled(result);
        } else {
          result->success = true;
          result->message = "topology navigation finished";
          goal_handle->succeed(result);
        }
      };

    const auto topology = topologySnapshot();
    if (topology.nodes.empty()) {
      finish_abort("topology has no nodes");
      return;
    }

    PoseProvider pose_provider(
      tf_buffer_, {map_frame_, odom_frame_, body_frame_}, pose_provider_config_,
      [this]() {return this->now().seconds();});
    const auto route_id = allocateRouteId();
    const auto initial_safety = waitForInitialSafety(
      goal_handle, pose_provider, route_id, target_node);
    if (initial_safety.status == DriveStatus::kCanceled) {
      publishZeroCmd();
      result->success = false;
      result->message = initial_safety.message;
      goal_handle->canceled(result);
      return;
    }
    if (initial_safety.status != DriveStatus::kSucceeded ||
      !initial_safety.map_body_pose)
    {
      finish_abort(initial_safety.message);
      return;
    }
    const auto requested_target = findNode(topology, target_node);
    if (!requested_target) {
      finish_abort("target node not found: " + target_node);
      return;
    }

    const auto selected_start = selectRouteAwareStartPlan(
      topology, *initial_safety.map_body_pose, target_node, max_start_edge_distance_,
      controller_config_.max_vx, controller_config_.max_wz);
    if (!selected_start.success) {
      finish_abort(selected_start.message);
      return;
    }

    const auto & start_edge = selected_start.selected_edge;
    const auto & projected_start = selected_start.projected_start;
    const auto & planned = selected_start.path;
    result->planned_nodes = externalPlannedNodes(planned, projected_start);

    publishFeedback(
      goal_handle, "planned", start_edge.edge_name, target_node, planned.total_weight,
      0);

    const auto projected_start_node = findNode(
      projected_start.topology, projected_start.start_node);
    if (!projected_start_node) {
      finish_abort("projected start node missing from planning topology");
      return;
    }

    std::optional<TopologyNode> first_route_target;
    if (planned.node_names.size() > 1U) {
      first_route_target = findNode(projected_start.topology, planned.node_names[1U]);
      if (!first_route_target) {
        finish_abort("planned node missing from topology: " + planned.node_names[1U]);
        return;
      }
    }

    TopologyNode initial_pose_node;
    initial_pose_node.name = "__navigation_start_pose__";
    initial_pose_node.pose = *initial_safety.map_body_pose;
    const auto edge_projection = makeStartEdgeProjectionNode(
      start_edge, *projected_start_node, first_route_target);

    publishFeedback(
      goal_handle, "joining_nearest_edge", start_edge.edge_name, target_node,
      start_edge.distance, 0);

    if (planned.node_names.size() <= 1U) {
      const auto drive_status = driveToNode(
        goal_handle, pose_provider, route_id, 1U, initial_pose_node, edge_projection,
        std::nullopt, true, drive_error_message);
      if (drive_status == DriveStatus::kSucceeded) {
        finish_success();
        return;
      }
      finishDriveFailure(goal_handle, result, drive_status, drive_error_message);
      return;
    }

    auto drive_status = driveToNode(
      goal_handle, pose_provider, route_id, 1U, initial_pose_node, edge_projection,
      first_route_target, false, drive_error_message, true);
    if (drive_status != DriveStatus::kSucceeded) {
      finishDriveFailure(goal_handle, result, drive_status, drive_error_message);
      return;
    }

    for (std::size_t i = 1; i < planned.node_names.size(); ++i) {
      const auto previous = i == 1U ?
        std::optional<TopologyNode>{edge_projection} :
        findNode(projected_start.topology, planned.node_names[i - 1U]);
      const auto target = findNode(projected_start.topology, planned.node_names[i]);
      if (!previous) {
        finish_abort("planned node missing from topology: " + planned.node_names[i - 1U]);
        return;
      }
      if (!target) {
        finish_abort("planned node missing from topology: " + planned.node_names[i]);
        return;
      }

      const bool final_goal = (i + 1U) == planned.node_names.size();
      std::optional<TopologyNode> next_node;
      if (!final_goal) {
        next_node = findNode(projected_start.topology, planned.node_names[i + 1U]);
        if (!next_node) {
          finish_abort("planned node missing from topology: " + planned.node_names[i + 1U]);
          return;
        }
      }
      drive_status = driveToNode(
        goal_handle, pose_provider, route_id, static_cast<std::uint32_t>(i + 1U),
        *previous, *target, next_node, final_goal, drive_error_message);
      if (drive_status == DriveStatus::kSucceeded) {
        continue;
      }

      finishDriveFailure(goal_handle, result, drive_status, drive_error_message);
      return;
    }

    finish_success();
  }

  DriveStatus driveToNode(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    PoseProvider & pose_provider,
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const TopologyNode & segment_start,
    const TopologyNode & target,
    const std::optional<TopologyNode> & next_node,
    bool final_goal,
    std::string & drive_error_message,
    bool join_start_projection = false)
  {
    SegmentController controller(controller_config_);
    CommandSourceSelector command_source_selector;
    ObstacleWaitPolicy obstacle_wait_policy(obstacle_max_wait_count_);
    StartBoostController start_boost_controller(
      {start_boost_timeout_sec_, start_boost_confirm_distance_m_},
      {start_yaw_boost_timeout_sec_, start_yaw_boost_confirm_rad_});
    rclcpp::Rate rate(std::max(1.0, control_rate_hz_));
    std::optional<std::chrono::steady_clock::time_point> final_adjust_start;
    std::optional<std::chrono::steady_clock::time_point> start_boost_start;
    bool forward_motion_active = false;
    bool yaw_boost_active = false;
    std::optional<std::chrono::steady_clock::time_point> start_yaw_boost_start;
    std::optional<std::chrono::steady_clock::time_point> obstacle_wait_start;
    Pose2D arrival_pose = target.pose;
    ArrivalConfig segment_arrival_config = arrival_config_;
    const bool precise_arrival = final_goal;
    const auto arrival_mode = join_start_projection ?
      ArrivalMode::kProjectionJoin :
      (precise_arrival ? ArrivalMode::kPreciseWithFallback : ArrivalMode::kCoarse);
    const auto transit_heading = next_node ? headingToNextNode(target, *next_node) : std::nullopt;
    if (!precise_arrival) {
      segment_arrival_config.final_adjust_timeout_sec = arrival_config_.coarse_adjust_timeout_sec;
    }
    if (!final_goal) {
      if (transit_heading) {
        arrival_pose.yaw = *transit_heading;
        if (!join_start_projection) {
          segment_arrival_config.coarse_yaw_tolerance = transit_heading_tolerance_;
        }
      }
    }
    drive_error_message.clear();

    NavigationSessionContext session_context;
    session_context.session_id = allocateSessionId();
    session_context.segment_index = segment_index;
    session_context.segment_start = toSafetyPose(segment_start.pose);
    session_context.segment_target = toSafetyPose(target.pose);
    session_context.target_tolerance_m =
      std::isfinite(target.xy_tolerance) && target.xy_tolerance > 0.0 ?
      target.xy_tolerance : std::max(0.01, goal_xy_tolerance_);
    session_context.route_recovery_tolerance_m = route_recovery_tolerance_m_;
    NavigationSession navigation_session(session_context, navigation_session_config_);
    publishRouteContext(route_id, segment_index, segment_start, target, next_node, final_goal);

    const auto reset_both_boosts = [&]() {
        start_boost_controller.reset();
        start_boost_start.reset();
        forward_motion_active = false;
        start_boost_controller.resetYawBoost();
        start_yaw_boost_start.reset();
        yaw_boost_active = false;
      };
    const auto apply_boosts = [&](VelocityCommand command, const Pose2D & odom_body_pose) {
        if (command.vx <= 0.0) {
          reset_both_boosts();
          return command;
        }
        if (!forward_motion_active) {
          start_boost_controller.begin(odom_body_pose);
          start_boost_start = std::chrono::steady_clock::now();
          forward_motion_active = true;
        }
        const double elapsed_sec = start_boost_start ?
          std::chrono::duration<double>(
          std::chrono::steady_clock::now() -
          *start_boost_start).count() :
          0.0;
        const auto boost_decision = start_boost_controller.update(odom_body_pose, elapsed_sec);
        if (boost_decision == StartBoostDecision::kBoosting) {
          command.vx = std::clamp(
            start_boost_vx_, 0.0, std::fabs(controller_config_.max_vx));
        }
        constexpr double kWzEpsilon = 1e-6;
        if (std::fabs(command.wz) <= kWzEpsilon) {
          start_boost_controller.resetYawBoost();
          start_yaw_boost_start.reset();
          yaw_boost_active = false;
        } else {
          if (!yaw_boost_active) {
            start_boost_controller.beginYawBoost(odom_body_pose.yaw);
            start_yaw_boost_start = std::chrono::steady_clock::now();
            yaw_boost_active = true;
          }
          const double yaw_elapsed_sec = start_yaw_boost_start ?
            std::chrono::duration<double>(
            std::chrono::steady_clock::now() -
            *start_yaw_boost_start).count() :
            0.0;
          if (start_boost_controller.updateYawBoost(odom_body_pose.yaw, yaw_elapsed_sec) ==
            StartYawBoostDecision::kBoosting)
          {
            command.wz = std::copysign(
              std::clamp(start_boost_wz_, 0.0, controller_config_.max_wz),
              command.wz);
          }
        }
        return command;
      };

    const auto reset_control_timing = [&]() {
        reset_both_boosts();
        final_adjust_start.reset();
        obstacle_wait_start.reset();
      };

    const auto make_session_error = [&](
      const NavigationSessionTickOutput & output,
      const PoseProviderResult & pose_result,
      const LocalizationQualityRuntimeDecision & quality,
      const ObstacleRuntimeDecision & obstacle) {
        std::string message = sessionFailureMessage(output);
        if (!pose_result.ready() && !pose_result.message.empty()) {
          message += ": " + pose_result.message;
        } else if (!quality.failure_code.empty()) {
          message += ": " + localizationQualityFailureMessage(quality);
        } else if (!obstacle.failure_code.empty()) {
          message += ": " + obstacle.failure_code + ": " +
            unitree_nav_safety::directionalGateReasonCode(
            obstacle.gate_decision.reason);
        }
        return message;
      };

    const auto handle_obstacle_wait = [&](double xy_error) -> std::optional<DriveStatus> {
        reset_both_boosts();
        publishZeroCmd();
        publishFeedback(
          goal_handle,
          "blocked_waiting",
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        const auto now = std::chrono::steady_clock::now();
        if (!obstacle_wait_start) {
          obstacle_wait_start = now;
          return std::nullopt;
        }
        if (now - *obstacle_wait_start < std::chrono::duration<double>(obstacle_wait_sec_)) {
          return std::nullopt;
        }
        obstacle_wait_start = now;
        const auto decision = obstacle_wait_policy.update(true);
        if (decision != ObstacleDecision::kFailed) {
          return std::nullopt;
        }
        drive_error_message = "obstacle still exists after wait limit";
        publishFeedback(
          goal_handle,
          "blocked_failed",
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        return DriveStatus::kFailed;
      };

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        reset_control_timing();
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }

      const double steady_now = steadyNowSeconds();
      const auto pose_result = pose_provider.sample(steady_now);
      const auto checkpoint = obstacle_wait_start ?
        LocalizationQualityCommandCheckpoint::kObstacleWaitLoop :
        LocalizationQualityCommandCheckpoint::kMainControlLoop;
      const auto localization_quality = evaluateLocalizationQualityRuntime(
        checkpoint);
      std::optional<Pose2D> current_pose;
      std::optional<Pose2D> current_odom_pose;
      if (pose_result.ready()) {
        current_pose = toPose2D(
          pose_result.sample.map_body, pose_result.sample.map_body_z);
        current_odom_pose = toPose2D(pose_result.sample.odom_body, 0.0);
      }

      const double xy_error = current_pose ? distance2d(*current_pose, target.pose) : 0.0;
      const double yaw_error = current_pose ?
        std::fabs(normalizeAngle(arrival_pose.yaw - current_pose->yaw)) : 0.0;
      const auto now = std::chrono::steady_clock::now();
      double final_adjust_elapsed = 0.0;
      if (final_adjust_start) {
        final_adjust_elapsed = std::chrono::duration<double>(now - *final_adjust_start).count();
      }

      ArrivalStatus arrival_status;
      if (current_pose) {
        arrival_status = evaluateArrival(
          segment_arrival_config,
          arrival_mode,
          xy_error,
          yaw_error,
          final_adjust_start.has_value(),
          final_adjust_elapsed);
      }

      if (
        current_pose &&
        !final_adjust_start &&
        arrival_status.decision != ArrivalDecision::kFollowLine &&
        arrival_status.decision != ArrivalDecision::kSucceeded &&
        arrival_status.decision != ArrivalDecision::kFailed)
      {
        final_adjust_start = now;
        final_adjust_elapsed = 0.0;
        arrival_status = evaluateArrival(
          segment_arrival_config,
          arrival_mode,
          xy_error,
          yaw_error,
          true,
          final_adjust_elapsed);
      }

      VelocityCommand candidate_command;
      if (current_pose && arrival_status.decision == ArrivalDecision::kFollowLine) {
        candidate_command = controller.computeLineCommand(
          *current_pose, segment_start.pose, target.pose);
      } else if (arrival_status.decision == ArrivalDecision::kAdjustPosition) {
        candidate_command = controller.computeFinalPositionCommand(*current_pose, target.pose);
      } else if (current_pose && arrival_status.decision == ArrivalDecision::kAdjustYaw) {
        if (!final_goal && transit_heading) {
          arrival_status.state = "aligning_next_segment";
        }
        candidate_command = controller.computeYawCommand(*current_pose, arrival_pose);
      }

      CommandSelectionRequest command_request;
      command_request.route_id = route_id;
      command_request.segment_index = segment_index;
      command_request.fallback_command = candidate_command;
      const auto selected_command = command_source_selector.selectFallback(command_request);
      if (!selected_command.valid) {
        drive_error_message = "SAFETY_COMMAND_INVALID: " + selected_command.reason;
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      candidate_command = selected_command.command;

      publishRouteContext(route_id, segment_index, segment_start, target, next_node, final_goal);

      auto obstacle_runtime = evaluateObstacleRuntime(
        obstacleEvidenceCandidate(candidate_command));
      logObstacleGateLimitations(obstacle_runtime.gate_decision);
      auto session_input = makeSessionInput(
        pose_result, localization_quality, obstacle_runtime, candidate_command,
        segment_index, steady_now, goal_handle->is_canceling());
      auto session_output = navigation_session.tick(session_input);
      const auto safety_decision = publishSafetyRuntime(
        route_id, segment_index, pose_result, localization_quality,
        obstacle_runtime, session_output);
      if (session_output.reset_motion_state) {
        reset_control_timing();
      }
      if (session_output.commit_quality_recovery) {
        localization_quality_gate_->completeProtectiveRecovery(
          session_output.quality_recovery_sequence);
      }
      if (session_output.directive == SessionActionDirective::kCanceled) {
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }
      if (session_output.directive == SessionActionDirective::kAborted) {
        drive_error_message = make_session_error(
          session_output, pose_result, localization_quality, obstacle_runtime);
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      if (safety_decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        drive_error_message = safety_decision.status.fault_code.empty() ?
          "SAFETY_FAULT_LOCKED" : safety_decision.status.fault_code;
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      if (session_output.safety_state != unitree_nav_safety::SafetyState::kNormal ||
        session_output.phase != unitree_nav_safety::StopObservationPhase::kInactive)
      {
        // obstacle wait clock persists across safety stops
        publishZeroCmd();
        publishFeedback(
          goal_handle,
          navigationSessionReasonCode(session_output.reason),
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        rate.sleep();
        continue;
      }

      if (obstacle_runtime.action == ObstacleGateAction::kWaitForObstacle) {
        const auto wait_status = handle_obstacle_wait(xy_error);
        if (wait_status) {
          return *wait_status;
        }
        rate.sleep();
        continue;
      }

      if (arrival_status.decision == ArrivalDecision::kSucceeded) {
        reset_control_timing();
        publishFeedback(
          goal_handle,
          arrival_status.state,
          target.name,
          target.name,
          0.0,
          obstacle_wait_policy.waitCount());
        publishZeroCmd();
        return DriveStatus::kSucceeded;
      }
      if (arrival_status.decision == ArrivalDecision::kFailed) {
        reset_control_timing();
        drive_error_message = makeArrivalFailureMessage(target, precise_arrival, xy_error, yaw_error);
        publishFeedback(
          goal_handle,
          arrival_status.state,
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        publishZeroCmd();
        return DriveStatus::kFailed;
      }

      if (current_odom_pose) {
        candidate_command = apply_boosts(candidate_command, *current_odom_pose);
      }
      const double final_steady_now = steadyNowSeconds();
      const auto final_pose_result = pose_provider.sample(final_steady_now);
      const auto final_quality = evaluateLocalizationQualityRuntime(
        LocalizationQualityCommandCheckpoint::kFinalCommandPublish);
      auto final_obstacle = evaluateObstacleRuntime(
        obstacleEvidenceCandidate(candidate_command));
      logObstacleGateLimitations(final_obstacle.gate_decision);
      auto final_input = makeSessionInput(
        final_pose_result, final_quality, final_obstacle, candidate_command,
        segment_index, final_steady_now, goal_handle->is_canceling());
      session_output = navigation_session.tick(final_input);
      const auto final_safety_decision = publishSafetyRuntime(
        route_id, segment_index, final_pose_result, final_quality,
        final_obstacle, session_output);
      if (session_output.reset_motion_state) {
        reset_control_timing();
      }
      if (session_output.commit_quality_recovery) {
        localization_quality_gate_->completeProtectiveRecovery(
          session_output.quality_recovery_sequence);
      }
      if (session_output.directive == SessionActionDirective::kCanceled) {
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }
      if (session_output.directive == SessionActionDirective::kAborted) {
        drive_error_message = make_session_error(
          session_output, final_pose_result, final_quality, final_obstacle);
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      if (final_safety_decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        drive_error_message = final_safety_decision.status.fault_code.empty() ?
          "SAFETY_FAULT_LOCKED" : final_safety_decision.status.fault_code;
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      if (session_output.safety_state != unitree_nav_safety::SafetyState::kNormal ||
        session_output.phase != unitree_nav_safety::StopObservationPhase::kInactive)
      {
        // obstacle wait clock persists across safety stops
        publishZeroCmd();
        publishFeedback(
          goal_handle,
          navigationSessionReasonCode(session_output.reason),
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        rate.sleep();
        continue;
      }
      if (final_obstacle.action == ObstacleGateAction::kWaitForObstacle) {
        const auto wait_status = handle_obstacle_wait(xy_error);
        if (wait_status) {
          return *wait_status;
        }
        rate.sleep();
        continue;
      }
      obstacle_wait_start.reset();
      obstacle_wait_policy.update(false);
      if (goal_handle->is_canceling()) {
        reset_control_timing();
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }
      publishTwist(
        {session_output.command.vx,
          session_output.command.vy,
          session_output.command.wz});
      publishFeedback(
        goal_handle,
        arrival_status.state,
        segment_start.name,
        target.name,
        xy_error,
        obstacle_wait_policy.waitCount());
      rate.sleep();
    }

    drive_error_message = "rclcpp shutdown during navigation";
    return DriveStatus::kFailed;
  }

  void finishDriveFailure(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    const std::shared_ptr<NavigateToNode::Result> result,
    DriveStatus drive_status,
    const std::string & drive_error_message)
  {
    publishZeroCmd();
    if (drive_status == DriveStatus::kCanceled || goal_handle->is_canceling()) {
      result->success = false;
      result->message = "navigation canceled";
      goal_handle->canceled(result);
    } else {
      result->success = false;
      result->message = drive_error_message;
      goal_handle->abort(result);
    }
  }

  std::string makeArrivalFailureMessage(
    const TopologyNode & target,
    bool final_goal,
    double xy_error,
    double yaw_error) const
  {
    std::ostringstream stream;
    stream << "failed to reach node '" << target.name << "': xy_error=" << xy_error
           << "m, yaw_error=" << yaw_error << "rad";
    if (final_goal) {
      stream << ", precise_xy_tolerance=" << arrival_config_.precise_xy_tolerance
             << "m, precise_yaw_tolerance=" << arrival_config_.precise_yaw_tolerance
             << "rad";
    }
    stream << ", coarse_xy_tolerance=" << arrival_config_.coarse_xy_tolerance
           << "m, coarse_yaw_tolerance=" << arrival_config_.coarse_yaw_tolerance
           << "rad";
    if (
      arrival_config_.final_relaxed_xy_tolerance >= 0.0 &&
      arrival_config_.final_relaxed_yaw_tolerance >= 0.0)
    {
      stream << ", final_relaxed_xy_tolerance=" << arrival_config_.final_relaxed_xy_tolerance
             << "m, final_relaxed_yaw_tolerance="
             << arrival_config_.final_relaxed_yaw_tolerance << "rad";
    }
    return stream.str();
  }

  void publishFeedback(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    const std::string & state,
    const std::string & current_node,
    const std::string & target_node,
    double distance_remaining,
    uint32_t obstacle_wait_count)
  {
    auto feedback = std::make_shared<NavigateToNode::Feedback>();
    feedback->state = state;
    feedback->current_node = current_node;
    feedback->target_node = target_node;
    feedback->distance_remaining = static_cast<float>(std::max(0.0, distance_remaining));
    feedback->obstacle_wait_count = obstacle_wait_count;
    goal_handle->publish_feedback(feedback);
  }

  mutable std::mutex topology_mutex_;
  TopologyStore topology_store_;
  TopologyMap topology_;
  std::unordered_map<std::string, TopologyNode> nodes_by_name_;
  std::string topology_file_;
  std::string cmd_vel_topic_;
  std::string robot_model_;
  std::string drive_mode_;
  std::string body_frame_;
  std::string map_frame_;
  std::string odom_frame_;
  TfJumpGuardConfig tf_jump_guard_config_;
  PoseProviderConfig pose_provider_config_;
  NavigationSessionConfig navigation_session_config_;
  RouteContextBuilderConfig route_context_builder_config_;
  double route_recovery_tolerance_m_{1.0};
  double control_rate_hz_{20.0};
  double goal_xy_tolerance_{0.2};
  double goal_yaw_tolerance_{0.15};
  ArrivalConfig arrival_config_;
  double transit_heading_tolerance_{0.15};
  double max_start_edge_distance_{1.0};
  double min_waypoint_distance_{1.0};
  bool waypoint_verification_enabled_{true};
  WaypointVerificationConfig waypoint_verification_config_;
  WaypointVerification waypoint_verification_;
  SegmentControllerConfig controller_config_;
  double start_boost_vx_{0.36};
  double start_boost_timeout_sec_{1.0};
  double start_boost_confirm_distance_m_{0.05};
  double start_boost_wz_{0.75};
  double start_yaw_boost_timeout_sec_{1.0};
  double start_yaw_boost_confirm_rad_{1.047};

  std::string localization_quality_topic_;
  std::unique_ptr<LocalizationQualityCommandGate> localization_quality_gate_;

  std::string obstacle_cloud_topic_;
  unitree_nav_safety::DirectionalObstacleRoiConfig obstacle_roi_config_;
  unitree_nav_safety::RotationSweptRoiConfig obstacle_rotation_roi_config_;
  unitree_nav_safety::DirectionalCommandGateConfig obstacle_gate_config_;
  double obstacle_wait_sec_{5.0};
  unsigned int obstacle_max_wait_count_{6};
  std::unique_ptr<ObstacleCloudAdapter> obstacle_cloud_adapter_;
  std::unique_ptr<ObstacleSafetyRuntime> obstacle_safety_runtime_;
  unitree_nav_safety::SafetyCoordinator safety_coordinator_;

  mutable std::mutex active_goal_mutex_;
  bool active_goal_reserved_{false};
  std::uint64_t next_session_id_{1U};
  std::uint64_t next_route_id_{1U};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<unitree_navigation_msgs::msg::RouteContext>::SharedPtr route_context_pub_;
  rclcpp::Publisher<unitree_navigation_msgs::msg::NavigationSafetyStatus>::SharedPtr
    safety_status_pub_;
  rclcpp::Publisher<unitree_navigation_msgs::msg::SafetyEvent>::SharedPtr safety_event_pub_;
  rclcpp::Subscription<unitree_navigation_msgs::msg::LocalizationQuality>::SharedPtr
    localization_quality_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
  rclcpp::Service<unitree_topo_nav::srv::SetTopologyFile>::SharedPtr set_topology_service_;
  rclcpp::Service<unitree_topo_nav::srv::PlanPath>::SharedPtr plan_path_service_;
  rclcpp::Service<unitree_topo_nav::srv::RecordWaypoint>::SharedPtr record_waypoint_service_;
  rclcpp_action::Server<NavigateToNode>::SharedPtr navigate_action_server_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

}  // namespace unitree_topo_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<unitree_topo_nav::TopoNavNode>());
  rclcpp::shutdown();
  return 0;
}
