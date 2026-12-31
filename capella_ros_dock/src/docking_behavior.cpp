

#include "capella_ros_dock/docking_behavior.hpp"

#include <chrono>
#include <memory>
#include <unistd.h>

namespace capella_ros_dock
{

using namespace std::placeholders;

DockingBehavior::DockingBehavior(
	rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_interface,
	rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock_interface,
	rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging_interface,
	rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics_interface,
	rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr node_waitables_interface,
	rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph_interface,
	rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_service_interface,
	motion_control_params* params_ptr,
	std::shared_ptr<BehaviorsScheduler> behavior_scheduler)
	: clock_(node_clock_interface->get_clock()),
	logger_(node_logging_interface->get_logger()),
	timeout_dock_action_(rclcpp::Duration(std::chrono::seconds(params_ptr->timeout_dock_action)))
{
	RCLCPP_INFO(logger_, "DockingBehavior constructor.");
	behavior_scheduler_ = behavior_scheduler;
	last_feedback_time_ = clock_->now();
	this->params_ptr = params_ptr;
	goal_controller_ = std::make_shared<SimpleGoalController>(node_base_interface, node_clock_interface, node_logging_interface, node_topics_interface, params_ptr);

	// 回充性能日志: 独立类, 由环境变量 DOCK_PERF_ENABLE / DOCK_PERF_DB_PATH 控制
	perf_logger_ = std::make_unique<DockPerfLogger>();
	RCLCPP_INFO(logger_, "dock perf logger: %s, db: %s",
		perf_logger_->enabled() ? "enabled" : "disabled", perf_logger_->db_path().c_str());
	goal_controller_->set_phase_transition_callback(
		[this](const std::string & old_phase, const std::string & new_phase,
			bool normal_transition, const DockPerfPoseSnapshot & snapshot) {
			if (perf_session_active_ && perf_logger_ && perf_logger_->enabled()) {
				perf_logger_->on_phase_transition(old_phase, new_phase, normal_transition,
					snapshot, clock_->now().seconds());
			}
		});

	// /charge/error_info: 只上报不可重试的错误码, 停止/收尾由上层(charge_manager 下发 stop)触发
	charge_error_info_pub_ = rclcpp::create_publisher<capella_ros_dock_msgs::msg::ChargeErrorInfo>(
		node_topics_interface,
		"/charge/error_info",
		rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile()
	);
	// 控制器里判定的错误(标靶不可见/蓝牙丢失/障碍物)统一由本节点带 session 上报
	goal_controller_->set_charge_error_callback(
		[this](uint16_t code, const std::string & message) { this->report_charge_error(code, message); });

	undock_state_pub_ = rclcpp::create_publisher<std_msgs::msg::Bool>(
		node_topics_interface,
		"is_undocking_state",
		5
	);

	dock_visible_sub_ = rclcpp::create_subscription<capella_ros_service_interfaces::msg::ChargeMarkerVisible>(
		node_topics_interface,
		"/marker_visible",
		rclcpp::QoS(1).transient_local().reliable(),
		std::bind(&DockingBehavior::dock_visible_callback, this, _1)
		);

	charge_state_sub_ = rclcpp::create_subscription<capella_ros_service_interfaces::msg::ChargeState>(
		node_topics_interface,
		"charger/state",
		rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
		std::bind(&DockingBehavior::charge_state_callback, this, _1)
		);

	robot_pose_sub_ = rclcpp::create_subscription<aruco_msgs::msg::PoseWithId>(
		node_topics_interface,
		"/pose_with_id_optimize",
		rclcpp::SensorDataQoS(),
		std::bind(&DockingBehavior::robot_pose_callback, this, _1));

	raw_vel_sub_ = rclcpp::create_subscription<capella_ros_msg::msg::Velocities>(
		node_topics_interface,
		"/raw_vel",
		rclcpp::SensorDataQoS(),
		std::bind(&DockingBehavior::raw_vel_sub_callback, this, _1)
		);
	odom_sub_ = rclcpp::create_subscription<nav_msgs::msg::Odometry>(
		node_topics_interface,
		"/odom",
		rclcpp::SensorDataQoS(),
		std::bind(&DockingBehavior::odom_sub_callback, this, _1)
		);
	
	charger_id_sub_ = rclcpp::create_subscription<std_msgs::msg::String>(
		node_topics_interface,
		"/charger/id",
		rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
		std::bind(&DockingBehavior::charger_id_callback, this, _1)
		);
	marker_and_mac_sub_ = rclcpp::create_subscription<aruco_msgs::msg::MarkerAndMacVector>(
		node_topics_interface,
		"/id_mac",
		rclcpp::QoS(1).transient_local().reliable(),
		std::bind(&DockingBehavior::marker_and_mac_callback, this, _1)
		);
	footprint_sub_ = rclcpp::create_subscription<geometry_msgs::msg::PolygonStamped>(
		node_topics_interface,
		"/local_costmap/published_footprint",
		rclcpp::QoS(rclcpp::KeepLast(1)),
		std::bind(&DockingBehavior::footprint_sub_callback_, this, _1)
	);
	local_costmap_sub_ = rclcpp::create_subscription<nav_msgs::msg::OccupancyGrid>(
		node_topics_interface,
		"/local_costmap/costmap",
		rclcpp::QoS(rclcpp::KeepLast(1)),
		std::bind(&DockingBehavior::local_costmap_sub_callback_, this, _1)
	);

	footprint_marker_pub_ = rclcpp::create_publisher<visualization_msgs::msg::Marker>(
    node_topics_interface,
    "motion_control_footprint_marker",
    rclcpp::QoS(rclcpp::KeepLast(1)).best_effort()
);

	rmw_qos_profile_t qos;
	qos = rmw_qos_profile_services_default;
	// qos.history = rmw_qos_history_policy_t::RMW_QOS_POLICY_HISTORY_KEEP_LAST;
	// qos.depth = 1;
	// qos.reliability = rmw_qos_reliability_policy_t::RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
	// qos.durability = rmw_qos_durability_policy_t::RMW_QOS_POLICY_DURABILITY_VOLATILE;
	
	rclcpp::CallbackGroup::SharedPtr cb_group1 = node_base_interface->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
	
	client_clear_entire_local_costmap_ = rclcpp::create_client<nav2_msgs::srv::ClearEntireCostmap>(
		node_base_interface,
		node_graph_interface,
		node_service_interface,
		"/local_costmap/clear_entirely_local_costmap",
		qos,
		cb_group1
	);

	docking_action_server_ = rclcpp_action::create_server<capella_ros_dock_msgs::action::Dock>(
		node_base_interface,
		node_clock_interface,
		node_logging_interface,
		node_waitables_interface,
		"dock",
		std::bind(&DockingBehavior::handle_dock_servo_goal, this, _1, _2),
		std::bind(&DockingBehavior::handle_dock_servo_cancel, this, _1),
		std::bind(&DockingBehavior::handle_dock_servo_accepted, this, _1));

	undocking_action_server_ = rclcpp_action::create_server<capella_ros_service_interfaces::action::Undock>(
		node_base_interface,
		node_clock_interface,
		node_logging_interface,
		node_waitables_interface,
		"undock",
		std::bind(&DockingBehavior::handle_undock_goal, this, _1, _2),
		std::bind(&DockingBehavior::handle_undock_cancel, this, _1),
		std::bind(&DockingBehavior::handle_undock_accepted, this, _1));
	// Give poses default value, will be over-written by subscriptions
	last_robot_pose_.setIdentity();
	last_dock_pose_.setIdentity();
	tf2::Quaternion dock_rotation;
	dock_rotation.setRPY(0, 0, 0);
	last_dock_pose_.setRotation(dock_rotation);
	// Set number from observation, but will repopulate on undock with calibrated value
	offset_last_docked_distance = 0.32;
	action_start_time_ = clock_->now();

	this->footprint_collision_checker_ =  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*>();
}

uint16_t DockingBehavior::report_charge_error(uint16_t code, const std::string & message)
{
	// 每次 dock 流程只上报首个不可重试错误, 之后返回同一个码, 保证 topic 与 action result 一致
	if (charge_error_reported_) {
		return reported_charge_error_code_;
	}
	charge_error_reported_ = true;
	reported_charge_error_code_ = code;

	capella_ros_dock_msgs::msg::ChargeErrorInfo msg;
	msg.session_id = session_id_;
	msg.code = code;
	msg.message = message;
	msg.source = "dock";
	charge_error_info_pub_->publish(msg);
	RCLCPP_INFO(logger_, "publish /charge/error_info: session=%s, code=%u, message=%s, source=dock",
		session_id_.empty() ? "<empty>" : session_id_.c_str(), code, message.c_str());
	return code;
}

void DockingBehavior::local_costmap_sub_callback_(const nav_msgs::msg::OccupancyGrid & msg)
{
	this->local_costmap_ = msg;
	costmap2d_ = nav2_costmap_2d::Costmap2D(this->local_costmap_);
	footprint_collision_checker_.setCostmap(&(this->costmap2d_));
}

void DockingBehavior::footprint_sub_callback_(const geometry_msgs::msg::PolygonStamped &msg)
{
	this->footprint_ = msg;

	std::vector<geometry_msgs::msg::Point>().swap(this->footprint_vec_);
	for (size_t i = 0; i < footprint_.polygon.points.size(); i++)
	{
		geometry_msgs::msg::Point point;
		point.x = footprint_.polygon.points[i].x;
		point.y = footprint_.polygon.points[i].y;
		point.z = footprint_.polygon.points[i].z;
		footprint_vec_.push_back(point);
	}

	// for (size_t i = 0; i < footprint_base_.size(); i++)
	// {
	// 	auto point = footprint_vec_[i];
	// 	RCLCPP_INFO(logger_, "published footprint Point(%f, %f)", point.x, point.y);
	// }
	
	// transform footprint from origin frame to base_link frame
	double x, y, theta;
	x = tf_robot_map.getOrigin().getX();
	y = tf_robot_map.getOrigin().getY();
	theta = tf2::getYaw(tf_robot_map.getRotation());
	// RCLCPP_INFO(logger_, "x: %f, y: %f, theta: %f", x, y, theta);

	std::vector<geometry_msgs::msg::Point> temp;
	nav2_costmap_2d::transformFootprint(-x, -y, 0, footprint_vec_, temp);
	nav2_costmap_2d::transformFootprint(0, 0, -theta, temp, footprint_base_);

	// for (size_t i = 0; i < footprint_base_.size(); i++)
	// {
	// 	auto point = footprint_base_[i];
	// 	RCLCPP_INFO(logger_, "base footprint Point(%f, %f)", point.x, point.y);
	// }

	// 在机器人基坐标系下缩放足迹（缩放大小）
	for (size_t i = 0; i < footprint_base_.size(); i++)
	{
		footprint_base_[i].x *= params_ptr->footprint_zoom_factor;
		footprint_base_[i].y *= params_ptr->footprint_zoom_factor;
		footprint_base_[i].z = 0.0;
	}

	// ---------- 新增：发布 footprint marker ----------
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "base_link";               // 改为机器人基坐标系
	marker.header.stamp = msg.header.stamp;              
    marker.ns = "motion_control_footprint";
    marker.id = 1;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;

    // 将 footprint_base_ 中的点按顺序添加，最后再回到第一个点形成闭合矩形
    if (footprint_base_.size() >= 4) {
        for (const auto& pt : footprint_base_) {
            geometry_msgs::msg::Point p;
            p.x = pt.x;
            p.y = pt.y;
            p.z = 0.0;                     // 默认在平面内
            marker.points.push_back(p);
        }
        // 闭合：添加第一个点
        geometry_msgs::msg::Point p0;
        p0.x = footprint_base_[0].x;
        p0.y = footprint_base_[0].y;
        p0.z = 0.0;
        marker.points.push_back(p0);
    } else {
        RCLCPP_WARN(logger_, "footprint_base_ size is %zu, cannot draw marker", footprint_base_.size());
        return;
    }

    // 设置线宽和颜色
    marker.scale.x = 0.05;      // 线宽 0.05m
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    marker.color.a = 1.0;       // 完全不透明

    // 生命周期为0表示永久显示（直到新消息覆盖）
    marker.lifetime = rclcpp::Duration(0, 0);

    footprint_marker_pub_->publish(marker);

}

void DockingBehavior::raw_vel_sub_callback(capella_ros_msg::msg::Velocities raw_vel)
{
	this->raw_vel_msg = raw_vel;
}

void DockingBehavior::odom_sub_callback(nav_msgs::msg::Odometry odom)
{
	this->odom_msg = odom;
	this->odom_received_ = true;
}



bool DockingBehavior::docking_behavior_is_done()
{
	return !running_dock_action_;
}

bool DockingBehavior::undocking_behavior_is_done()
{
	return !running_undock_action_;
}

rclcpp_action::GoalResponse DockingBehavior::handle_dock_servo_goal(
	const rclcpp_action::GoalUUID & /*uuid*/,
	std::shared_ptr<const capella_ros_dock_msgs::action::Dock::Goal>/*goal*/)
{
	RCLCPP_INFO(logger_, "Received new dock servo goal");

	// if (!docking_behavior_is_done()) {
	// 	RCLCPP_WARN(logger_, "A docking behavior is already running, reject");
	// 	return rclcpp_action::GoalResponse::REJECT;
	// }

	if (is_docked_) {
		RCLCPP_WARN(logger_, "Robot already docked, reject");
		return rclcpp_action::GoalResponse::REJECT;
	}
	if (!sees_dock_) {
		RCLCPP_INFO(logger_, "Robot doesn't see dock, begin roation ");
		// return rclcpp_action::GoalResponse::REJECT;
	}
	return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse DockingBehavior::handle_dock_servo_cancel(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_dock_msgs::action::Dock> >/*goal_handle*/)
{
	RCLCPP_INFO(logger_, "Received request to cancel dock servo goal");
	return rclcpp_action::CancelResponse::ACCEPT;
}

void DockingBehavior::handle_dock_servo_accepted(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_dock_msgs::action::Dock> > goal_handle)
{
	// Create new Docking state machine
	running_dock_action_ = true;
	running_undock_action_ = false;
	no_servo_cmd_since_ = -1.0;
	action_start_time_ = clock_->now();

	const auto goal = goal_handle->get_goal();
	charger_id_ = goal->mac;
	protocol_ = goal->protocol;
	// 本次回充流程的 session(start_docking2 生成, 经 Charge.Goal/Dock.Goal 透传), 并重置错误上报状态
	session_id_ = goal->session_id;
	charge_error_reported_ = false;
	reported_charge_error_code_ = 0;

	// 回充性能日志: 每个 Dock action 对应一条 session
	abort_active_perf_session("dock session aborted: new dock goal started before previous session finished");
	perf_session_active_ = false;
	perf_start_pose_recorded_ = false;
	perf_session_id_.clear();
	if (perf_logger_ && perf_logger_->enabled()) {
		perf_session_id_ = session_id_.empty() ? make_perf_session_id() : session_id_;
		perf_logger_->begin_session(perf_session_id_, clock_->now().seconds());
		perf_session_active_ = true;
		perf_has_last_pose_ = false;
		RCLCPP_INFO(logger_, "dock perf session: %s", perf_session_id_.c_str());
	}
	tf2::convert(goal->delta, delta_offset_);

	RCLCPP_INFO(logger_, "Dock goal => request.mac: %s, marker: %s, protocol: %s, delta: %f, %f, %f",
		charger_id_.c_str(), goal->marker.c_str(), goal->protocol.c_str(), 
		delta_offset_.getOrigin().getX(), delta_offset_.getOrigin().getY(), tf2::getYaw(delta_offset_.getRotation()));

	// marker_id_ from goal marker string when provided, else fall back to mac lookup
	marker_id_ = -1;
	if (!goal->marker.empty()) {
		try {
			marker_id_ = std::stoi(goal->marker);
			RCLCPP_INFO(logger_, "Dock goal marker: %s -> marker_id_: %d", goal->marker.c_str(), marker_id_);
		} catch (const std::exception & e) {
			RCLCPP_WARN(logger_, "parse Dock goal marker '%s' failed: %s, fallback to mac lookup",
				goal->marker.c_str(), e.what());
		}
	}
	if (marker_id_ < 0) {
		for(size_t i = 0; i < marker_and_mac_vector.marker_and_mac_vector.size(); i++)
		{
			if(charger_id_.compare(marker_and_mac_vector.marker_and_mac_vector[i].bluetooth_mac) == 0)
			{
				marker_id_ = marker_and_mac_vector.marker_and_mac_vector[i].marker_id;
				RCLCPP_INFO(logger_, "mac lookup => marker_id_: %d", marker_id_);
			}
		}
	}

	// Generate point 
	SimpleGoalController::CmdPath dock_path;	
	tf2::Transform dock_pose(tf2::Transform::getIdentity());
	{
		const std::lock_guard<std::mutex> lock(dock_pose_mutex_);
		dock_pose = last_dock_pose_;
		auto position = dock_pose.getOrigin();
		auto yaw = tf2::getYaw(dock_pose.getRotation());
		RCLCPP_INFO(logger_, "dock_pose  => x: %f, y: %f, yaw: %f", position.getX(), position.getY(), yaw);
	}
	
	MAX_DOCK_INTERMEDIATE_GOAL_OFFSET = params_ptr->offset_low_speed + params_ptr->offset_second_goal;
	offset_last_docked_distance = params_ptr->offset_last_docked_distance;
	const double max_goal_offset = MAX_DOCK_INTERMEDIATE_GOAL_OFFSET + offset_last_docked_distance;
	
	double dist_offset = max_goal_offset;	
	tf2::Transform dock_offset(tf2::Transform::getIdentity());
	tf2::Quaternion dock_rotation;

	float dx = 0.05;
	float start_point_x = -(dist_offset + params_ptr->offset_buffer_goal);
	float end_point_x = -params_ptr->offset_last_docked_distance;
	RCLCPP_INFO(logger_, "start_point_x: %f", start_point_x);
	RCLCPP_INFO(logger_, "end_point_x: %f", end_point_x);
	int size = std::ceil(std::abs(end_point_x - start_point_x) / dx);
	for (int i = 1; i <= size; i++)
	{
		float x_coord = start_point_x + dx * i;
		RCLCPP_INFO(logger_, "goal_x: %f", x_coord);
		dock_rotation.setRPY(0, 0, tf2::getYaw(delta_offset_.getRotation()));
		dock_offset.setOrigin(tf2::Vector3(x_coord + delta_offset_.getOrigin().getX(), 
			params_ptr->goal_y_correction + delta_offset_.getOrigin().getY(), 0));
		dock_offset.setRotation(dock_rotation);
		dock_path.emplace_back(dock_pose * dock_offset, 0.01, true); 
	}

	goal_controller_->initialize_goal(dock_path, delta_offset_);
	// Setup behavior to override other commanded motion
	BehaviorsScheduler::BehaviorsData data;
	data.run_func = std::bind(&DockingBehavior::execute_dock_servo, this, goal_handle, _1);
	data.is_done_func = std::bind(&DockingBehavior::docking_behavior_is_done, this);
	data.stop_on_new_behavior = true;
	data.apply_backup_limits = false;

	const bool ret = behavior_scheduler_->set_behavior(data);
	RCLCPP_DEBUG(logger_, "set behavior: %s", ret ? "true" : "false");
	if (!ret) {
		// for some reason we couldn't set the new behavior, treat this as a goal being cancelled
		RCLCPP_WARN(logger_, "Dock Servo behavior failed to start");
		auto result = std::make_shared<capella_ros_dock_msgs::action::Dock::Result>();
		result->is_docked = is_docked_;
		result->code = report_charge_error(
			capella_ros_dock_msgs::msg::ChargeErrorCode::INTERFACE_FAILED,
			"dock failed: dock servo behavior failed to start");
		goal_handle->abort(result);
		{
			tf2::Transform robot_pose(tf2::Transform::getIdentity());
			const std::lock_guard<std::mutex> lock(robot_pose_mutex_);
			robot_pose = last_robot_pose_;
			finish_perf_session(false, "dock failed: dock servo behavior failed to start",
				result->code, tf2::Transform::getIdentity(), robot_pose);
		}
		running_dock_action_ = false;
	}
	last_feedback_time_ = clock_->now();
}

BehaviorsScheduler::optional_output_t DockingBehavior::execute_dock_servo(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_dock_msgs::action::Dock> > goal_handle,
	const RobotState & current_state)
{
	this->tf_robot_map = current_state.pose;
	BehaviorsScheduler::optional_output_t servo_cmd;
	// Get next command
	tf2::Transform robot_pose(tf2::Transform::getIdentity());
	{
		const std::lock_guard<std::mutex> lock(robot_pose_mutex_);
		robot_pose = last_robot_pose_;
	}
	// 回充性能日志: 记录开始位姿与初始阶段, 并累计本次 session 的 odom 位移
	if (perf_session_active_ && perf_logger_ && perf_logger_->enabled()) {
		const double now = clock_->now().seconds();
		if (!perf_start_pose_recorded_) {
			const DockPerfPoseSnapshot snapshot = make_perf_snapshot(current_state.pose, robot_pose);
			perf_logger_->set_start_pose(snapshot,
				current_state.charger_pose.getOrigin().x(),
				current_state.charger_pose.getOrigin().y(),
				tf2::getYaw(current_state.charger_pose.getRotation()));
			perf_logger_->start_initial_phase("INIT", snapshot, now);
			perf_start_pose_recorded_ = true;
		}
		perf_last_robot_pose_map_ = current_state.pose;
		perf_last_robot_pose_charger_ = robot_pose;
		perf_has_last_pose_ = true;
		if (odom_received_) {
			perf_logger_->update_odom(odom_msg.pose.pose.position.x,
				odom_msg.pose.pose.position.y,
				tf2::getYaw(odom_msg.pose.pose.orientation), now);
		}
	}
	// Handle if goal is cancelling
	if (goal_handle->is_canceling()) {
		RCLCPP_INFO(logger_, "Cancelling the goal.");
		auto result = std::make_shared<capella_ros_dock_msgs::action::Dock::Result>();
		result->is_docked = is_docked_;
		result->code = capella_ros_dock_msgs::msg::ChargeErrorCode::CANCELLED;
		goal_handle->canceled(result);
		finish_perf_session(false, "cancelled",
			capella_ros_dock_msgs::msg::ChargeErrorCode::CANCELLED,
			current_state.pose, robot_pose);
		goal_controller_->reset();
		running_dock_action_ = false;
		return servo_cmd;
	}

	bool exceeded_runtime = false;
	if (clock_->now() - action_start_time_ > timeout_dock_action_) {
		RCLCPP_INFO(logger_, "Dock Servo Goal Exceeded Runtime");
		exceeded_runtime = true;
	}
	// auto hazards = current_state.hazards;
	// 状态机每 tick 输出的当前阶段与原因, 只在本次调用内使用
	std::string state;
	std::string infos;
	bool b_timeout_current_state = false;
	servo_cmd = goal_controller_->get_velocity_for_position(robot_pose, current_state.pose, current_state.charger_pose, sees_dock_, is_docked_,
							bluetooth_connected,  odom_msg,  state, infos, b_timeout_current_state, 
							footprint_collision_checker_, costmap2d_, footprint_base_, client_clear_entire_local_costmap_);
	// 状态机首次停止输出速度指令的时刻, 供收尾宽限期判定
	if (!servo_cmd) {
		if (no_servo_cmd_since_ < 0.0) {
			no_servo_cmd_since_ = clock_->now().seconds();
		}
	} else {
		no_servo_cmd_since_ = -1.0;
	}
	if(this->is_docked_)
	{
		RCLCPP_DEBUG(logger_, "zero cmd time => sec: %f", this->clock_.get()->now().seconds());
	}

	rclcpp::Time current_time = clock_->now();
	auto time_since_feedback = current_time - last_feedback_time_;
	if (time_since_feedback > report_feedback_interval_ || b_timeout_current_state) {
		// Publish feedback
		auto feedback = std::make_shared<capella_ros_dock_msgs::action::Dock::Feedback>();
		feedback->sees_dock = sees_dock_;
		feedback->state = state;
		feedback->infos = infos;
		goal_handle->publish_feedback(feedback);
		last_feedback_time_ = current_time;
	}

	if (b_timeout_current_state)
	{
		RCLCPP_INFO(logger_, "Dock Goal timout at state %s, infos: %s", state.c_str(), infos.c_str());
		auto result = std::make_shared<capella_ros_dock_msgs::action::Dock::Result>();
		result->is_docked = is_docked_;
		const std::string failure_reason = "timeout change pose: dock goal timeout at state " + state;
		const uint16_t code = report_charge_error(
			capella_ros_dock_msgs::msg::ChargeErrorCode::TIMEOUT_CHANGE_POSE, failure_reason);
		result->code = code;
		goal_handle->abort(result);
		finish_perf_session(false, failure_reason, code, current_state.pose, robot_pose);

		goal_controller_->reset();
		running_dock_action_ = false;
		return servo_cmd;
	}
	else
	{
		if (!servo_cmd || exceeded_runtime) 
		{
			// 状态机已收尾但接触上报(is_docked_)可能尚未更新: 未超时且仍未判定 docked 时,
			// 按宽限期继续等待(机器人保持停止), 避免本应成功的对接被误判为 NOT_IN_POSITION
			if (!exceeded_runtime && !is_docked_ && no_servo_cmd_since_ >= 0.0 &&
			    clock_->now().seconds() - no_servo_cmd_since_ < params_ptr->abort_grace_time)
			{
				return servo_cmd;
			}
			auto result = std::make_shared<capella_ros_dock_msgs::action::Dock::Result>();
			if (is_docked_) {
				result->is_docked = true;
				result->code = capella_ros_dock_msgs::msg::ChargeErrorCode::SUCCESS;
				RCLCPP_INFO(logger_, "Dock Servo Goal Succeeded\n");
				if (perf_session_active_ && perf_logger_ && perf_logger_->enabled()) {
					perf_logger_->mark_success(make_charge_snapshot(), clock_->now().seconds());
				}
				goal_handle->succeed(result);
				finish_perf_session(true, "",
					capella_ros_dock_msgs::msg::ChargeErrorCode::SUCCESS,
					current_state.pose, robot_pose);
			} else {
				result->is_docked = false;
				std::string failure_reason;
				if (exceeded_runtime) {
					failure_reason = "exceed runtime: dock action exceeded runtime without being docked";
					result->code = report_charge_error(
						capella_ros_dock_msgs::msg::ChargeErrorCode::EXCEED_RUNTIME, failure_reason);
				} else {
					failure_reason = "not in position: dock action finished without charger contact";
					result->code = report_charge_error(
						capella_ros_dock_msgs::msg::ChargeErrorCode::NOT_IN_POSITION, failure_reason);
				}
				RCLCPP_INFO(logger_, "Dock Servo Goal Aborted\n");
				goal_handle->abort(result);
				finish_perf_session(false, failure_reason, result->code, current_state.pose, robot_pose);
			}
			goal_controller_->reset();
			running_dock_action_ = false;
			return servo_cmd;
		}
	}

	return servo_cmd;
}

rclcpp_action::GoalResponse DockingBehavior::handle_undock_goal(
	const rclcpp_action::GoalUUID & /*uuid*/,
	std::shared_ptr<const capella_ros_service_interfaces::action::Undock::Goal>/*goal*/)
{
	RCLCPP_INFO(logger_, "Received new undock goal");

	if (!undocking_behavior_is_done()) {
		RCLCPP_WARN(logger_, "An un_docking behavior is already running, reject");
		return rclcpp_action::GoalResponse::REJECT;
	}

	return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse DockingBehavior::handle_undock_cancel(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_service_interfaces::action::Undock> >/*goal_handle*/)
{
	RCLCPP_INFO(logger_, "Received request to cancel undock goal");
	return rclcpp_action::CancelResponse::ACCEPT;
}

void DockingBehavior::handle_undock_accepted(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_service_interfaces::action::Undock> > goal_handle)
{
	// Create new Docking Action
	abort_active_perf_session("dock session aborted: undock goal started");
	running_undock_action_ = true;
	running_dock_action_ = false;
	action_start_time_ = clock_->now();

	SimpleGoalController::CmdPath undock_path;
	// Generate path with point offset from robot pose,
	// have robot drive backwards to offset then turn 180
	tf2::Transform robot_pose(tf2::Transform::getIdentity());
	{
		const std::lock_guard<std::mutex> lock(robot_pose_mutex_);
		robot_pose = last_robot_pose_;
	}
	if (!calibrated_offset_) {
		tf2::Transform dock_pose(tf2::Transform::getIdentity());
		{
			const std::lock_guard<std::mutex> lock(dock_pose_mutex_);
			dock_pose = last_dock_pose_;
		}
		calibrate_docked_distance_offset(robot_pose, dock_pose);
	}
	tf2::Transform dock_offset(tf2::Transform::getIdentity());
	dock_offset.setOrigin(tf2::Vector3(-UNDOCK_GOAL_OFFSET, 0, 0));
	tf2::Transform undock_offset = robot_pose * dock_offset;
	undock_path.emplace_back(undock_offset, 0.05, false);
	tf2::Transform face_away_dock(tf2::Transform::getIdentity());
	tf2::Quaternion undock_rotation;
	undock_rotation.setRPY(0, 0, M_PI);
	face_away_dock.setRotation(undock_rotation);
	tf2::Transform undocked_goal = undock_offset * face_away_dock;
	undock_path.emplace_back(undocked_goal, 0.05, false);
	goal_controller_->initialize_goal(undock_path, delta_offset_);

	BehaviorsScheduler::BehaviorsData data;
	data.run_func = std::bind(&DockingBehavior::execute_undock, this, goal_handle, _1);
	data.is_done_func = std::bind(&DockingBehavior::undocking_behavior_is_done, this);
	data.stop_on_new_behavior = true;
	data.apply_backup_limits = false;

	const bool ret = behavior_scheduler_->set_behavior(data);
	if (!ret) {
		// for some reason we couldn't set the new behavior, treat this as a goal being cancelled
		RCLCPP_WARN(logger_, "Undock behavior failed to start");
		auto result = std::make_shared<capella_ros_service_interfaces::action::Undock::Result>();
		result->is_docked = is_docked_;
		result->sees_charger = sees_dock_;
		result->success = false;
		goal_handle->abort(result);
		goal_controller_->reset();
		running_undock_action_ = false;
	}
	last_feedback_time_ = clock_->now();
}

BehaviorsScheduler::optional_output_t DockingBehavior::execute_undock(
	const std::shared_ptr<
		rclcpp_action::ServerGoalHandle<capella_ros_service_interfaces::action::Undock> > goal_handle,
	const RobotState & current_state)
{
	this->tf_robot_map = current_state.pose;
	BehaviorsScheduler::optional_output_t servo_cmd;
	// Handle if goal is cancelling
	if (goal_handle->is_canceling()) {
		auto result = std::make_shared<capella_ros_service_interfaces::action::Undock::Result>();
		result->is_docked = is_docked_;
		result->sees_charger = sees_dock_;
		result->success = false;
		goal_handle->canceled(result);
		goal_controller_->reset();
		running_undock_action_ = false;
		return BehaviorsScheduler::optional_output_t();
	}
	// Get next command
	tf2::Transform robot_pose(tf2::Transform::getIdentity());
	{
		const std::lock_guard<std::mutex> lock(robot_pose_mutex_);
		robot_pose = last_robot_pose_;
	}
	// auto hazards = current_state.hazards;
	// 状态机每 tick 输出的当前阶段与原因, 只在本次调用内使用
	std::string state;
	std::string infos;
	bool b_timeout_current_state = false;
	servo_cmd = goal_controller_->get_velocity_for_position(robot_pose, current_state.pose, current_state.charger_pose, sees_dock_,
	                                                        is_docked_, bluetooth_connected, odom_msg,
								state, infos, b_timeout_current_state, footprint_collision_checker_, costmap2d_,
								footprint_base_, client_clear_entire_local_costmap_);
	
	auto msg = std_msgs::msg::Bool();
	msg.data = true;
	undock_state_pub_->publish(msg);
	bool exceeded_runtime = false;
	if ((clock_->now() - action_start_time_) > rclcpp::Duration(std::chrono::seconds((int)(params_ptr->undock_timeout) + 2))) {
		RCLCPP_INFO(logger_, "Undock Goal Exceeded Runtime");
		exceeded_runtime = true;
	}

	if (b_timeout_current_state)
	{
		RCLCPP_INFO(logger_, "Undock Goal timout");
		auto result = std::make_shared<capella_ros_service_interfaces::action::Undock::Result>();
		result->success = false;
		goal_handle->abort(result);
		
		goal_controller_->reset();
		running_undock_action_ = false;
		return BehaviorsScheduler::optional_output_t();		
	}
	else
	{
		if (!servo_cmd || exceeded_runtime) 
		{
			auto result = std::make_shared<capella_ros_service_interfaces::action::Undock::Result>();
			result->is_docked = is_docked_;
			result->sees_charger = sees_dock_;
			if (!is_docked_) {
				RCLCPP_INFO(logger_, "Undock Goal Succeeded");
				result->success = true;
				goal_handle->succeed(result);
			} else {
				result->success = false;
				RCLCPP_INFO(logger_, "Undock Goal Aborted");
				goal_handle->abort(result);
			}
			goal_controller_->reset();
			running_undock_action_ = false;
			return BehaviorsScheduler::optional_output_t();
		}
	}

	return servo_cmd;
}

void DockingBehavior::dock_visible_callback(capella_ros_service_interfaces::msg::ChargeMarkerVisible::ConstSharedPtr msg)
{
	this->sees_dock_ = msg->marker_visible;
	// RCLCPP_INFO(logger_, "sees_dock: %d", sees_dock_.load());
}

void DockingBehavior::charge_state_callback(capella_ros_service_interfaces::msg::ChargeState::ConstSharedPtr msg)
{
	// if(!this->is_docked_ && msg->has_contact)
	// {
	// 	rclcpp::Time contact_time = this->clock_.get()->now();
	// 	RCLCPP_DEBUG(logger_, "First receive contact msg => sec: %f, nanosec: %ld ",
	// 	            contact_time.seconds(), contact_time.nanoseconds() % 1000000000);
	// 	RCLCPP_DEBUG(logger_, "First send contact msg    => sec: %d, nanosec: %d ",
	// 	            msg->stamp.sec, msg->stamp.nanosec);
	// } // 调试 需临时更改msg消息类型定义
	this->is_docked_ = msg->has_contact;
	if (this->is_docked_ != this->contact_state_last_)
	{
		RCLCPP_INFO(logger_, "motion_control node => contact state changed from %s to %s", 
			this->contact_state_last_?"true":"false",
			this->is_docked_?"true":"false");
		this->contact_state_last_ = this->is_docked_;
	}
	this->bluetooth_connected = !(msg->pid.compare("") == 0);
	{
		const std::lock_guard<std::mutex> lock(charge_state_mutex_);
		last_charge_state_ = *msg;
		has_charge_state_ = true;
	}
}

void DockingBehavior::robot_pose_callback(aruco_msgs::msg::PoseWithId::ConstSharedPtr msg)
{
	const std::lock_guard<std::mutex> lock(robot_pose_mutex_);
	if(msg->marker_id == this->marker_id_)
	{
		tf2::convert(msg->pose.pose, last_robot_pose_);
		// this->sees_dock_ = true;
	}
	else
	{
		RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 5000, "topic /pose_with_id's marker_id: %d, node's marker_id_: %d", (int)(msg->marker_id), marker_id_);
	}
}

// void DockingBehavior::dock_pose_callback(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
// {
//   const std::lock_guard<std::mutex> lock(dock_pose_mutex_);
//   tf2::convert(msg->pose, last_dock_pose_);
// }

DockPerfPoseSnapshot DockingBehavior::make_perf_snapshot(
	const tf2::Transform & robot_pose_map,
	const tf2::Transform & robot_pose_charger) const
{
	DockPerfPoseSnapshot snapshot;
	snapshot.map_x = robot_pose_map.getOrigin().getX();
	snapshot.map_y = robot_pose_map.getOrigin().getY();
	snapshot.map_yaw = tf2::getYaw(robot_pose_map.getRotation());
	snapshot.charger_x = robot_pose_charger.getOrigin().getX();
	snapshot.charger_y = robot_pose_charger.getOrigin().getY();
	snapshot.charger_yaw = tf2::getYaw(robot_pose_charger.getRotation());
	return snapshot;
}

DockPerfChargeSnapshot DockingBehavior::make_charge_snapshot() const
{
	DockPerfChargeSnapshot snapshot;
	const std::lock_guard<std::mutex> lock(charge_state_mutex_);
	if (has_charge_state_) {
		snapshot.valid = true;
		snapshot.left_dis_sensor = last_charge_state_.left_dis_sensor;
		snapshot.right_dis_sensor = last_charge_state_.right_dis_sensor;
	}
	return snapshot;
}

void DockingBehavior::finish_perf_session(
	bool success,
	const std::string & failure_reason,
	uint16_t error_code,
	const tf2::Transform & robot_pose_map,
	const tf2::Transform & robot_pose_charger)
{
	if (!perf_session_active_ || !perf_logger_) {
		return;
	}
	perf_logger_->finish_session(success, failure_reason, static_cast<int>(error_code),
		make_perf_snapshot(robot_pose_map, robot_pose_charger), clock_->now().seconds());
	perf_session_active_ = false;
	perf_start_pose_recorded_ = false;
	perf_has_last_pose_ = false;
}

std::string DockingBehavior::make_perf_session_id() const
{
	const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::system_clock::now().time_since_epoch()).count();
	return "dock-" + std::to_string(now_ms) + "-" +
		std::to_string(static_cast<long long>(::getpid()));
}

void DockingBehavior::abort_active_perf_session(const std::string & reason)
{
	if (!perf_session_active_ || !perf_logger_) {
		return;
	}
	tf2::Transform robot_pose_map(tf2::Transform::getIdentity());
	tf2::Transform robot_pose_charger(tf2::Transform::getIdentity());
	if (perf_has_last_pose_) {
		robot_pose_map = perf_last_robot_pose_map_;
		robot_pose_charger = perf_last_robot_pose_charger_;
	}
	perf_logger_->finish_session(false, reason,
		static_cast<int>(capella_ros_dock_msgs::msg::ChargeErrorCode::UNKNOWN),
		make_perf_snapshot(robot_pose_map, robot_pose_charger), clock_->now().seconds());
	perf_session_active_ = false;
	perf_start_pose_recorded_ = false;
	perf_has_last_pose_ = false;
}

void DockingBehavior::calibrate_docked_distance_offset(
	const tf2::Transform & docked_robot_pose,
	const tf2::Transform & dock_pose)
{
	tf2::Vector3 pos_diff = docked_robot_pose.getOrigin() - dock_pose.getOrigin();
	offset_last_docked_distance = std::hypot(pos_diff.getX(), pos_diff.getY());
	calibrated_offset_ = true;
	RCLCPP_DEBUG(logger_, "Setting robot dock offset to %f", offset_last_docked_distance);
}

void DockingBehavior::charger_id_callback(std_msgs::msg::String msg)
{
	charger_id_ = msg.data;
	for(size_t i = 0; i < marker_and_mac_vector.marker_and_mac_vector.size(); i++)
	{
		if(charger_id_.compare(marker_and_mac_vector.marker_and_mac_vector[i].bluetooth_mac) == 0)
		{
			marker_id_ = marker_and_mac_vector.marker_and_mac_vector[i].marker_id;
		}
	}
}

void DockingBehavior::marker_and_mac_callback(aruco_msgs::msg::MarkerAndMacVector msg)
{
	this->marker_and_mac_vector = msg;
}

}  // namespace capella_ros_dock
