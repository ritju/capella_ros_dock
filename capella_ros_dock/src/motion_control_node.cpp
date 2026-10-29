

#include "capella_ros_dock/motion_control_node.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace capella_ros_dock
{
using namespace std::placeholders;
using namespace std::chrono_literals;

MotionControlNode::MotionControlNode(const rclcpp::NodeOptions & options)
	: rclcpp::Node("motion_control", options)
{
	RCLCPP_INFO(this->get_logger(), "motion_control node constructor.");

	tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
	tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
	tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

	// only compatible for other behaviors
	current_state_.pose.setIdentity();
	current_state_.charger_pose.setIdentity();
	current_state_.hazards = capella_ros_dock_msgs::msg::HazardDetectionVector();

	init_params();

	// create subscription to hazards
	// auto options_hazard_detection = rclcpp::SubscriptionOptions();
	// cb_group_hazards_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
	// options_hazard_detection.callback_group = cb_group_hazards_;
	// sub_hazards_ = this->create_subscription<capella_ros_dock_msgs::msg::HazardDetectionVector>
	//                        ("hazard_detection", rclcpp::SensorDataQoS(), std::bind(&MotionControlNode::cb_hazard_detection, this, _1), options_hazard_detection);

	// create subscription to /charger/pose
	auto options_charger_pose = rclcpp::SubscriptionOptions();
	cb_group_charger_pose_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
	options_charger_pose.callback_group = cb_group_charger_pose_;
	sub_charger_pose_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>
	                       ("/charger/pose", rclcpp::QoS(5).transient_local().reliable(), std::bind(&MotionControlNode::cb_charger_pose, this, _1), options_charger_pose);

	// Create behaviors scheduler
	scheduler_ = std::make_shared<BehaviorsScheduler>();
	// Create Docking Behavior manager
	docking_behavior_ = std::make_shared<DockingBehavior>(
		this->get_node_base_interface(),
		this->get_node_clock_interface(),
		this->get_node_logging_interface(),
		this->get_node_topics_interface(),
		this->get_node_waitables_interface(),
		this->get_node_graph_interface(),
		this->get_node_services_interface(),
		&(this->params),
		scheduler_);

	cmd_vel_out_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
		"/cmd_vel", rclcpp::SystemDefaultsQoS());

	// Create timer to periodically execute behaviors and control the robot
	constexpr auto control_period = std::chrono::duration<double>(1.0 / 40);
	start_control_timer = rclcpp::create_timer(
		this,
		this->get_clock(),
		rclcpp::Duration(control_period),
		std::bind(&MotionControlNode::start_control_timer_callback, this));
}

void MotionControlNode::init_params()
{
	this->declare_parameter<int>("timeout_dock_action", 180);
	this->declare_parameter<float>("min_rotation", 0.15);
	this->declare_parameter<float>("max_rotation", 0.3);
	this->declare_parameter<float>("min_translation", 0.02);
	this->declare_parameter<float>("max_translation", 0.1);
	this->declare_parameter<float>("angle_to_goal_angle_converged", 0.10);
	this->declare_parameter<float>("go_to_goal_apply_rotation_angle", 0.10);
	this->declare_parameter<float>("goal_angle_converged", 0.15);
	this->declare_parameter<float>("offset_last_docked_distance", 0.32);
	this->declare_parameter<float>("offset_low_speed", 0.10);
	this->declare_parameter<float>("offset_second_goal", 0.5);
	this->declare_parameter<float>("offset_buffer_goal", 1.0);
	this->declare_parameter<float>("camera_horizontal_view", 64.0);
	this->declare_parameter<float>("localization_converged_time", 2);
	this->declare_parameter<float>("tolerance_angle", 0.05);
	this->declare_parameter<float>("tolerance_r", 0.1);
	this->declare_parameter<float>("deviate_second_goal_x", 0.2);
	this->declare_parameter<float>("dist_error_y_1", 0.05);
	this->declare_parameter<std::string>("motion_control_log_level", "info");
	this->declare_parameter<int>("cmd_vel_hz", 10);
	this->declare_parameter<float>("marker_size", 0.2);
	this->declare_parameter<float>("dock_valid_obstacle_x", 0.4);
	this->declare_parameter<float>("time_sleep", 3.0);
	this->declare_parameter<float>("marker_unseen_timeout", 18.0);
	this->declare_parameter<float>("bluetooth_lost_report_delay", 15.0);
	this->declare_parameter<float>("collision_blocked_report_delay", 30.0);
	this->declare_parameter<float>("abort_grace_time", 3.0);
	this->declare_parameter<float>("go_to_goal_rotation_min", 0.05);
	this->declare_parameter<float>("go_to_goal_rotation_max", 0.10);
	this->declare_parameter<float>("speed_rotation_acceleration", 0.20);
	this->declare_parameter<float>("speed_rotation_init_abs", 0.02);	
	this->declare_parameter<float>("contacted_keep_move_time", 0.1);
	this->declare_parameter<float>("undock_speed", 0.15);
	this->declare_parameter<float>("undock_timeout", 5.0);
	this->declare_parameter<float>("undock_dis", 0.5);
	this->declare_parameter<float>("undock_obstacle_lr", 0.25);
	this->declare_parameter<float>("undock_obstacle_front", 0.50);
	this->declare_parameter<int>("charger_contact_condition_type", 0);
	this->declare_parameter<float>("contact_state_change_time_delta", 0.5);
	this->declare_parameter<float>("similarity_threshold", 0.95);
	this->declare_parameter<float>("camera_baselink_dis", 0.30);
	this->declare_parameter<float>("goal_y_correction", 0.01);
	this->declare_parameter<float>("go_to_goal_linear_acc", 0.075);
	this->declare_parameter<float>("go_to_goal_translation_min", 0.05);
	this->declare_parameter<float>("go_to_goal_translation_max", 0.055);
	this->declare_parameter<float>("score_weight_similarity", 0.5);
	this->declare_parameter<float>("robot_rotate_radius", 1.25);
	this->declare_parameter<float>("base_link_y_thr", 0.05);
	this->declare_parameter<float>("base_link_dummy_dis", 0.474);
	this->declare_parameter<float>("last_goal_angle_to_x_positive_dis", 0.05);
	this->declare_parameter<float>("last_goal_angle_to_x_positive_y", 0.01);
	this->declare_parameter<bool>("collision_check", false);
	this->declare_parameter<std::string>("footprint", "[]");
	this->declare_parameter<float>("collision_predict_time", 2.0);
	this->declare_parameter<bool>("enable_clear_local_costmap", false);
	this->declare_parameter<float>("timout_clear_local_costmap", 4.5);
	this->declare_parameter<float>("odom_twist_scale", 0.85);
	this->declare_parameter<float>("timeout_lookup_marker", 30.0);
	this->declare_parameter<float>("timeout_angle_to_buffer_point", 30.0);
	this->declare_parameter<float>("timeout_move_to_buffer_point", 30.0);
	this->declare_parameter<float>("timeout_angle_to_x_positive_orientation", 30.0);
	this->declare_parameter<float>("timeout_angle_to_goal", 30.0);
	this->declare_parameter<float>("timeout_go_to_goal_position", 30.0);
	this->declare_parameter<float>("timeout_goal_angle", 30.0);
	this->declare_parameter<bool>("garage_test", "false");
	this->declare_parameter<float>("offset_buffer_goal2_x", 1.5);
	this->declare_parameter<float>("offset_buffer_goal2_y", 0.0);
	this->declare_parameter<std::string>("robot_version", "outdoor_robot_qp_2");
	this->declare_parameter<double>("footprint_zoom_factor", 1.0);
	this->declare_parameter<std::vector<std::string>>("robot_versions", std::vector<std::string>{"outdoor_robot_version", "outdoor_robot_qp", "outdoor_robot_qp_front_steer", "outdoor_robot_qp_2", "new_g3_robot_version", "ad_robot_version", "indoor_robot_version"});
	this->declare_parameter<std::vector<double>>("footprint_factors", std::vector<double>{0.9, 1.0, 1.0, 0.9, 1.0, 1.0, 1.0});
	this->declare_parameter<bool>("undock_collision_check_front_only", "false");

	params.min_rotation = this->get_parameter_or<float>("min_rotation", 0.15);
	params.max_rotation = this->get_parameter_or<float>("max_rotation", 0.30);
	params.min_translation = this->get_parameter_or<float>("min_translation", 0.02);
	params.max_translation = this->get_parameter_or<float>("max_translation", 0.10);
	params.angle_to_goal_angle_converged = this->get_parameter_or<float>("angle_to_goal_angle_converged", 0.10);
	params.go_to_goal_apply_rotation_angle = this->get_parameter_or<float>("go_to_goal_apply_rotation_angle", 0.10);
	params.goal_angle_converged = this->get_parameter_or<float>("goal_angle_converged", 0.15);
	params.offset_last_docked_distance = this->get_parameter_or<float>("offset_last_docked_distance", 0.32);
	params.offset_low_speed = this->get_parameter_or<float>("offset_low_speed", 0.10);
	params.offset_second_goal = this->get_parameter_or<float>("offset_second_goal", 0.50);
	params.offset_buffer_goal = this->get_parameter_or<float>("offset_buffer_goal", 1.0);
	params.camera_horizontal_view = this->get_parameter_or<float>("camera_horizontal_view", 64.0);
	params.localization_converged_time = this->get_parameter_or<float>("localization_converged_time", 2);
	params.tolerance_angle = this->get_parameter_or<float>("tolerance_angle", 0.05);
	params.tolerance_r = this->get_parameter_or<float>("tolerance_r", 0.1);
	params.deviate_second_goal_x = this->get_parameter_or<float>("deviate_second_goal_x", 0.2);
	params.dist_error_y_1 = this->get_parameter_or<float>("dist_error_y_1", 0.05);
	params.motion_control_log_level = this->get_parameter_or<std::string>("motion_control_log_level", "info");
	params.cmd_vel_hz = this->get_parameter("cmd_vel_hz").get_value<int>();
	params.marker_size = this->get_parameter("marker_size").get_value<float>();
	params.dock_valid_obstacle_x = this->get_parameter("dock_valid_obstacle_x").get_value<float>();
	params.time_sleep = this->get_parameter("time_sleep").get_value<float>();
	params.marker_unseen_timeout = this->get_parameter("marker_unseen_timeout").get_value<float>();
	params.bluetooth_lost_report_delay = this->get_parameter("bluetooth_lost_report_delay").get_value<float>();
	params.collision_blocked_report_delay = this->get_parameter("collision_blocked_report_delay").get_value<float>();
	params.abort_grace_time = this->get_parameter("abort_grace_time").get_value<float>();
	params.go_to_goal_rotation_min = this->get_parameter("go_to_goal_rotation_min").get_value<float>();
	params.go_to_goal_rotation_max = this->get_parameter("go_to_goal_rotation_max").get_value<float>();
	params.speed_rotation_acceleration = this->get_parameter("speed_rotation_acceleration").get_value<float>();
	params.speed_rotation_init_abs = this->get_parameter("speed_rotation_init_abs").get_value<float>();
	params.timeout_dock_action = this->get_parameter("timeout_dock_action").get_value<int>();
	params.contacted_keep_move_time = this->get_parameter("contacted_keep_move_time").get_value<float>();
	params.undock_speed = this->get_parameter("undock_speed").get_value<float>();
	params.undock_timeout = this->get_parameter("undock_timeout").get_value<float>();
	params.undock_dis = this->get_parameter("undock_dis").get_value<float>();
	params.undock_obstacle_lr = this->get_parameter("undock_obstacle_lr").get_value<float>();
	params.undock_obstacle_front = this->get_parameter("undock_obstacle_front").get_value<float>();
	params.charger_contact_condition_type = this->get_parameter("charger_contact_condition_type").get_value<int>();
	params.contact_state_change_time_delta = this->get_parameter("contact_state_change_time_delta").get_value<float>();
	params.similarity_threshold = this->get_parameter("similarity_threshold").get_value<float>();
	params.camera_baselink_dis = this->get_parameter("camera_baselink_dis").get_value<float>();
	params.goal_y_correction = this->get_parameter("goal_y_correction").get_value<float>();
	params.go_to_goal_linear_acc = this->get_parameter("go_to_goal_linear_acc").get_value<float>();
	params.go_to_goal_translation_min = this->get_parameter("go_to_goal_translation_min").get_value<float>();
	params.go_to_goal_translation_max = this->get_parameter("go_to_goal_translation_max").get_value<float>();
	params.score_weight_similarity = this->get_parameter("score_weight_similarity").get_value<float>();
	params.robot_rotate_radius = this->get_parameter("robot_rotate_radius").get_value<float>();
	params.base_link_y_thr = this->get_parameter("base_link_y_thr").get_value<float>();
	params.base_link_dummy_dis = this->get_parameter("base_link_dummy_dis").get_value<float>();
	params.last_goal_angle_to_x_positive_dis = this->get_parameter("last_goal_angle_to_x_positive_dis").get_value<float>();
	params.last_goal_angle_to_x_positive_y = this->get_parameter("last_goal_angle_to_x_positive_y").get_value<float>();
	params.collision_check = this->get_parameter("collision_check").get_value<bool>();
	params.footprint = this->get_parameter("footprint").get_value<std::string>();
	params.collision_predict_time = this->get_parameter("collision_predict_time").get_value<float>();
	params.enable_clear_local_costmap = this->get_parameter("enable_clear_local_costmap").get_value<bool>();
	params.timout_clear_local_costmap = this->get_parameter("timout_clear_local_costmap").get_value<float>();
	params.odom_twist_scale = this->get_parameter("odom_twist_scale").get_value<float>();
	params.timeout_lookup_marker = this->get_parameter("timeout_lookup_marker").get_value<float>();
	params.timeout_angle_to_buffer_point = this->get_parameter("timeout_angle_to_buffer_point").get_value<float>();
	params.timeout_move_to_buffer_point = this->get_parameter("timeout_move_to_buffer_point").get_value<float>();
	params.timeout_angle_to_x_positive_orientation = this->get_parameter("timeout_angle_to_x_positive_orientation").get_value<float>();
	params.timeout_angle_to_goal = this->get_parameter("timeout_angle_to_goal").get_value<float>();
	params.timeout_go_to_goal_position = this->get_parameter("timeout_go_to_goal_position").get_value<float>();
	params.timeout_goal_angle = this->get_parameter("timeout_goal_angle").get_value<float>();
	params.garage_test = this->get_parameter("garage_test").get_value<bool>();
	params.offset_buffer_goal2_x = this->get_parameter("offset_buffer_goal2_x").get_value<float>();
	params.offset_buffer_goal2_y = this->get_parameter("offset_buffer_goal2_y").get_value<float>();
	params.robot_version = this->get_parameter("robot_version").get_value<std::string>();
	params.footprint_zoom_factor = this->get_parameter("footprint_zoom_factor").get_value<float>();
	params.robot_versions = this->get_parameter("robot_versions").get_value<std::vector<std::string>>();
	params.footprint_factors = this->get_parameter("footprint_factors").get_value<std::vector<double>>();
	params.undock_collision_check_front_only = this->get_parameter("undock_collision_check_front_only").get_value<bool>();

	params.footprint_zoom_factor = 1.0;
	for (size_t i = 0; i < params.robot_versions.size(); ++i) {
		if (params.robot_versions[i] == params.robot_version) {
			params.footprint_zoom_factor = static_cast<float>(params.footprint_factors[i]);
			break;
		}
	}
	this->set_parameter(rclcpp::Parameter("footprint_zoom_factor", params.footprint_zoom_factor));

	RCLCPP_INFO_STREAM(this->get_logger(), "timeout_dock_action: " << params.timeout_dock_action 
		<< ", last_docked_distanace_offset: " << params.offset_last_docked_distance
		<< ", robot_version: " << params.robot_version
		<< ", footprint_zoom_factor: " << params.footprint_zoom_factor
	);
}

// void MotionControlNode::cb_hazard_detection(capella_ros_dock_msgs::msg::HazardDetectionVector::SharedPtr msg)
// {
// 	std::lock_guard<std::mutex> lock(current_state_mutex_);
// 	current_state_.hazards = *msg;

// }

void MotionControlNode::cb_charger_pose(geometry_msgs::msg::PoseWithCovarianceStamped msg)
{
	RCLCPP_INFO(get_logger(), "Receive a new charger/pose.");
	tf2::Stamped<tf2::Transform> stamped_tf;
	geometry_msgs::msg::TransformStamped msg_tf_stamped;
	msg_tf_stamped.header = msg.header;
	msg_tf_stamped.child_frame_id = std::string("charger");
	msg_tf_stamped.transform.translation.x = msg.pose.pose.position.x;
	msg_tf_stamped.transform.translation.y = msg.pose.pose.position.y;
	msg_tf_stamped.transform.translation.z = msg.pose.pose.position.z;
	msg_tf_stamped.transform.rotation = msg.pose.pose.orientation;
	tf2::fromMsg(msg_tf_stamped, stamped_tf);
	current_state_.charger_pose = static_cast<tf2::Transform>(stamped_tf);
}

bool MotionControlNode::getTransform(
	const std::string & refFrame, const std::string & childFrame,
	geometry_msgs::msg::TransformStamped & transform)
{
	std::string errMsg;

	if (!tf_buffer_->canTransform(
		    refFrame, childFrame, tf2::TimePointZero,
		    tf2::durationFromSec(0.5), &errMsg))
	{
		RCLCPP_ERROR_STREAM(this->get_logger(), "Unable to get pose from TF: " << errMsg);
		return false;
	} else {
		try {
			transform = tf_buffer_->lookupTransform(
				refFrame, childFrame, tf2::TimePointZero, tf2::durationFromSec(
					0.5));
		} catch (const tf2::TransformException & e) {
			RCLCPP_ERROR_STREAM(
				this->get_logger(),
				"Error in lookupTransform of " << childFrame << " in " << refFrame << " : " << e.what());
			return false;
		}
	}
	return true;
}

void MotionControlNode::start_control_timer_callback()
{
	if(scheduler_->has_behavior())
	{
		if(!control_timer_)
		{
			auto control_period = std::chrono::duration<double>(1.0 / params.cmd_vel_hz);
			control_timer_ = rclcpp::create_timer(
				this,
				this->get_clock(),
				rclcpp::Duration(control_period),
				std::bind(&MotionControlNode::control_robot, this));
		}
	}
	else
	{
		control_timer_.reset();
	}
}

void MotionControlNode::control_robot()
{
	// Handle behaviors
	BehaviorsScheduler::optional_output_t command;
	if (scheduler_->has_behavior()) {
		const std::lock_guard<std::mutex> lock(current_state_mutex_);
		geometry_msgs::msg::TransformStamped transform_stamped;
		tf2::Stamped<tf2::Transform> stamped_map2baselink;
		stamped_map2baselink.setIdentity();
		if (!getTransform(std::string("map"), std::string("base_link"), transform_stamped))
		{
			RCLCPP_INFO(get_logger(), "Failed to get tf from map to base_link.");
		}
		tf2::fromMsg(transform_stamped, stamped_map2baselink);
		current_state_.pose = static_cast<tf2::Transform>(stamped_map2baselink);

		command = scheduler_->run_behavior(current_state_);
	}

	// Create a null command if we don't have anything.
	if (!command) {
		command = geometry_msgs::msg::Twist();
	}
	auto cmd_out_msg = std::make_unique<geometry_msgs::msg::Twist>();
	*cmd_out_msg = *command;
	cmd_vel_out_pub_->publish(std::move(cmd_out_msg));
}
}  // namespace capella_ros_dock

RCLCPP_COMPONENTS_REGISTER_NODE(capella_ros_dock::MotionControlNode)
