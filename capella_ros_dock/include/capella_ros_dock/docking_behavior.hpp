

#ifndef CAPELLA_ROS_DOCK__DOCKING_BEHAVIOR_HPP_
#define CAPELLA_ROS_DOCK__DOCKING_BEHAVIOR_HPP_

#include <stdint.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "capella_ros_dock_msgs/action/dock.hpp"
#include "capella_ros_dock_msgs/action/undock.hpp"
#include "capella_ros_dock/behaviors_scheduler.hpp"
#include "capella_ros_dock/dock_perf_logger.hpp"
#include "capella_ros_dock/simple_goal_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <tf2_ros/transform_broadcaster.h>
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include "capella_ros_service_interfaces/msg/charge_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "capella_ros_service_interfaces/msg/charge_marker_visible.hpp"
#include "capella_ros_msg/msg/velocities.hpp"
#include "rclcpp/qos.hpp"
#include "capella_ros_dock/utils.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "capella_ros_service_interfaces/action/undock.hpp"
#include "aruco_msgs/msg/pose_with_id.hpp"
#include "aruco_msgs/msg/marker_and_mac.hpp"
#include "std_msgs/msg/string.hpp"
#include "aruco_msgs/msg/marker_and_mac_vector.hpp"
#include "capella_ros_dock_msgs/msg/charger_contact_condition_type.hpp"
#include "capella_ros_dock_msgs/msg/charge_error_info.hpp"
#include "capella_ros_dock_msgs/msg/charge_error_code.hpp"

#include "std_msgs/msg/bool.hpp"

#include <visualization_msgs/msg/marker.hpp>


// collision check
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"

namespace capella_ros_dock
{

/**
 * @brief This class allows to create and manage Docking and Undocking action
 * servers.
 */
class DockingBehavior
{
public:
DockingBehavior(
	rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_interface,
	rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock_interface,
	rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging_interface,
	rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics_interface,
	rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr node_waitables_interface,
	rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph_interface,
	rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_service_interface,
  	motion_control_params *params_ptr,
	std::shared_ptr<BehaviorsScheduler> behavior_scheduler);
~DockingBehavior() = default;

private:
bool docking_behavior_is_done();
bool undocking_behavior_is_done();

void calibrate_docked_distance_offset(
	const tf2::Transform & docked_robot_pose,
	const tf2::Transform & dock_pose);

// callback
void robot_pose_callback(aruco_msgs::msg::PoseWithId::ConstSharedPtr msg);
// void dock_pose_callback(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
void dock_visible_callback(capella_ros_service_interfaces::msg::ChargeMarkerVisible::ConstSharedPtr msg);
void charge_state_callback(capella_ros_service_interfaces::msg::ChargeState::ConstSharedPtr msg);

// 回充性能日志辅助
DockPerfPoseSnapshot make_perf_snapshot(
	const tf2::Transform & robot_pose_map,
	const tf2::Transform & robot_pose_charger) const;
DockPerfChargeSnapshot make_charge_snapshot() const;
void finish_perf_session(
	bool success,
	const std::string & failure_reason,
	uint16_t error_code,
	const tf2::Transform & robot_pose_map,
	const tf2::Transform & robot_pose_charger);
std::string make_perf_session_id() const;
void abort_active_perf_session(const std::string & reason);

rclcpp_action::GoalResponse handle_dock_servo_goal(
	const rclcpp_action::GoalUUID & uuid,
	std::shared_ptr<const capella_ros_dock_msgs::action::Dock::Goal> goal);

rclcpp_action::CancelResponse handle_dock_servo_cancel(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_dock_msgs::action::Dock> > goal_handle);

void handle_dock_servo_accepted(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_dock_msgs::action::Dock> > goal_handle);

BehaviorsScheduler::optional_output_t execute_dock_servo(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_dock_msgs::action::Dock> > goal_handle,
	const RobotState & current_state);

rclcpp_action::GoalResponse handle_undock_goal(
	const rclcpp_action::GoalUUID & uuid,
	std::shared_ptr<const capella_ros_service_interfaces::action::Undock::Goal> goal);

rclcpp_action::CancelResponse handle_undock_cancel(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_service_interfaces::action::Undock> > goal_handle);

void handle_undock_accepted(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_service_interfaces::action::Undock> > goal_handle);

BehaviorsScheduler::optional_output_t execute_undock(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_service_interfaces::action::Undock> > goal_handle,
	const RobotState & current_state);

rclcpp_action::Server<capella_ros_dock_msgs::action::Dock>::SharedPtr docking_action_server_;
rclcpp_action::Server<capella_ros_service_interfaces::action::Undock>::SharedPtr undocking_action_server_;


rclcpp::Subscription<capella_ros_service_interfaces::msg::ChargeMarkerVisible>::SharedPtr dock_visible_sub_;
rclcpp::Subscription<capella_ros_service_interfaces::msg::ChargeState>::SharedPtr charge_state_sub_;
rclcpp::Subscription<aruco_msgs::msg::PoseWithId>::SharedPtr robot_pose_sub_;
rclcpp::Subscription<capella_ros_msg::msg::Velocities>::SharedPtr raw_vel_sub_;
rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

rclcpp::Subscription<std_msgs::msg::String>::SharedPtr charger_id_sub_;
rclcpp::Subscription<aruco_msgs::msg::MarkerAndMacVector>::SharedPtr marker_and_mac_sub_;

rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr client_clear_entire_local_costmap_;

rclcpp::Clock::SharedPtr clock_;
rclcpp::Logger logger_;
std::shared_ptr<BehaviorsScheduler> behavior_scheduler_;
std::atomic<bool> is_docked_ {false};
std::atomic<bool> sees_dock_ {false};
std::atomic<bool> running_dock_action_ {false};
std::atomic<bool> running_undock_action_ {false};
std::shared_ptr<SimpleGoalController> goal_controller_;
std::mutex robot_pose_mutex_;
tf2::Transform last_robot_pose_;
std::mutex dock_pose_mutex_;
tf2::Transform last_dock_pose_;
rclcpp::Time action_start_time_;
const rclcpp::Duration timeout_dock_action_;
double offset_last_docked_distance {0.32};
bool calibrated_offset_ {false};
double MAX_DOCK_INTERMEDIATE_GOAL_OFFSET {0.6};   // 0.5 + 0.1
double UNDOCK_GOAL_OFFSET {0.5};
rclcpp::Time last_feedback_time_;
const rclcpp::Duration report_feedback_interval_ {std::chrono::seconds(1)};
// 状态机停止输出速度指令的起始时刻(秒), <0 表示当前有指令; 用于收尾宽限期判定
double no_servo_cmd_since_ {-1.0};
capella_ros_msg::msg::Velocities raw_vel_msg;
nav_msgs::msg::Odometry odom_msg;
motion_control_params *params_ptr;

rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr undock_state_pub_;
rclcpp::Publisher<capella_ros_dock_msgs::msg::ChargerContactConditionType>::SharedPtr charger_contact_condition_type_pub_;

// /charge/error_info: dock 侧首个不可重试错误的上报(每次 dock 流程最多一条)
rclcpp::Publisher<capella_ros_dock_msgs::msg::ChargeErrorInfo>::SharedPtr charge_error_info_pub_;
std::string session_id_;
bool charge_error_reported_ {false};
// 回充性能日志(session 级)
std::unique_ptr<DockPerfLogger> perf_logger_;
std::string perf_session_id_;
bool perf_session_active_ {false};
bool perf_start_pose_recorded_ {false};
tf2::Transform perf_last_robot_pose_map_;
tf2::Transform perf_last_robot_pose_charger_;
bool perf_has_last_pose_ {false};
// 最新 /charger/state, 供成功时补充充电桩距离传感器读数
mutable std::mutex charge_state_mutex_;
capella_ros_service_interfaces::msg::ChargeState last_charge_state_;
bool has_charge_state_ {false};
std::atomic<bool> odom_received_ {false};
uint16_t reported_charge_error_code_ {0};

/// 上报不可重试错误, 返回本次流程生效的错误码(已上报过则返回首个码)
uint16_t report_charge_error(uint16_t code, const std::string & message);

void raw_vel_sub_callback(capella_ros_msg::msg::Velocities);
void odom_sub_callback(nav_msgs::msg::Odometry);

void charger_id_callback(std_msgs::msg::String);
void marker_and_mac_callback(aruco_msgs::msg::MarkerAndMacVector);

int marker_id_;
std::string charger_id_;
std::string protocol_;  // bluetooth protocol version from Dock goal (informational)
tf2::Transform delta_offset_;
aruco_msgs::msg::MarkerAndMacVector marker_and_mac_vector;
std::atomic<bool> bluetooth_connected {false};

int charger_contact_condition_type = 0; // default 0 => only use bluetooth data

// topic  /charger_contact_via_camera
double contact_state_change_time;
double contact_state_now_time;
bool contact_state_changed_recorded = false;
// bool contact_state_last = false;
bool contact_state_pubbed_init = false;
float contact_state_change_time_delta = 0.5;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr charger_contact_via_camera_pub_;

// test for double marker
int marker1_id = 0;
int marker2_id = 1;
std::string marker1_frame = std::string("apriltag36h11:0_dummy");
std::string marker2_frame = std::string("apriltag36h11:1_dummy");
float distance = -0.08;

bool getTransform(
        const std::string & refFrame, const std::string & childFrame,
        geometry_msgs::msg::TransformStamped & transform);
std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
tf2::Transform tf_2markers_fixed;
tf2::Transform tf_2markers_current;
double w_fixed, x_fixed, y_fixed, z_fixed;
double w_current, x_current, y_current, z_current;

bool contact_state_last_{false};


//  footprint collision check
nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*> footprint_collision_checker_;
nav2_costmap_2d::Costmap2D costmap2d_;
geometry_msgs::msg::PolygonStamped footprint_;
nav_msgs::msg::OccupancyGrid local_costmap_;
std::vector<geometry_msgs::msg::Point> footprint_vec_;
std::vector<geometry_msgs::msg::Point> footprint_base_;

rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_sub_;
rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_sub_;

void local_costmap_sub_callback_(const nav_msgs::msg::OccupancyGrid &msg);
void footprint_sub_callback_(const geometry_msgs::msg::PolygonStamped &msg);

tf2::Transform tf_robot_map;

rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr footprint_marker_pub_;


};

}  // namespace capella_ros_dock
#endif  // CAPELLA_ROS_DOCK__DOCKING_BEHAVIOR_HPP_
