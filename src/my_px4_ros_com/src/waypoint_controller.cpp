/**
 * @brief  Waypoint controller (streaming) — receives waypoints via service,
 *         queues them, and flies to each in order.  Hovers when the queue is
 *         empty and auto-lands after a timeout.
 * @file   waypoint_controller.cpp
 */

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>

#include <my_px4_ros_com/srv/waypoint_mission.hpp>

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <deque>
#include <string>

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;
using my_px4_ros_com::msg::Waypoint;

// ────────────────────────────────────────────────────────────────
class WaypointController : public rclcpp::Node
{
public:
	explicit WaypointController(const std::string &px4_namespace)
		: Node("waypoint_controller"),
		  state_{State::idle},
		  service_result_{0},
		  service_done_{false},
		  nav_state_{0},
		  flag_armed_{false},
		  origin_set_{false}
	{
		auto sensor_qos = rclcpp::SensorDataQoS();

		// ── PX4 subscriptions ───────────────────────────────
		vehicle_status_sub_ = this->create_subscription<VehicleStatus>(
			px4_namespace + "out/vehicle_status_v4", sensor_qos,
			std::bind(&WaypointController::vehicle_status_callback,
				  this, std::placeholders::_1));

		vehicle_control_mode_sub_ =
			this->create_subscription<VehicleControlMode>(
				px4_namespace + "out/vehicle_control_mode",
				sensor_qos,
				std::bind(&WaypointController::
						  vehicle_control_mode_callback,
					  this, std::placeholders::_1));

		local_position_sub_ =
			this->create_subscription<VehicleLocalPosition>(
				px4_namespace +
					"out/vehicle_local_position_v1",
				sensor_qos,
				std::bind(&WaypointController::
						  local_position_callback,
					  this, std::placeholders::_1));

		// ── PX4 publishers ──────────────────────────────────
		offboard_control_mode_publisher_ =
			this->create_publisher<OffboardControlMode>(
				px4_namespace + "in/offboard_control_mode", 10);

		trajectory_setpoint_publisher_ =
			this->create_publisher<TrajectorySetpoint>(
				px4_namespace + "in/trajectory_setpoint", 10);

		// ── PX4 vehicle_command client ─────────────────────
		vehicle_command_client_ =
			this->create_client<px4_msgs::srv::VehicleCommand>(
				px4_namespace + "vehicle_command");

		// ── waypoint service (server) ──────────────────────
		waypoint_srv_ = this->create_service<
			my_px4_ros_com::srv::WaypointMission>(
			"~/submit_waypoints",
			std::bind(
				&WaypointController::waypoint_service_callback,
				this, std::placeholders::_1,
				std::placeholders::_2));

		// ── startup ────────────────────────────────────────
		RCLCPP_INFO(this->get_logger(),
			    "Waypoint Controller (streaming) started");
		RCLCPP_INFO(this->get_logger(),
			    "  Waiting for %svehicle_command service …",
			    px4_namespace.c_str());
		while (!vehicle_command_client_->wait_for_service(1s)) {
			if (!rclcpp::ok())
				return;
			RCLCPP_INFO(this->get_logger(),
				    "  service not available, waiting …");
		}
		RCLCPP_INFO(this->get_logger(),
			    "  vehicle_command service connected.");

		// Init last reached to takeoff hover position
		last_reached_.x   = 0.0f;
		last_reached_.y   = 0.0f;
		last_reached_.z   = -TAKEOFF_ALTITUDE;
		last_reached_.yaw = NAN;

		timer_ = this->create_wall_timer(
			100ms,
			std::bind(&WaypointController::timer_callback,
				  this));
	}

private:
	// ── state machine ──────────────────────────────────────────
	enum class State {
		idle,
		offboard_requested,
		wait_for_stable_offboard_mode,
		arm_requested,
		takeoff,
		hover_wait,           // hovering, waiting for waypoints
		waypoint_navigation,  // flying to current target
		landing,
		done
	} state_;

	// ── PX4 helpers ───────────────────────────────────────────
	void switch_to_offboard_mode();
	void arm();
	void land();

	uint8_t service_result_;
	bool    service_done_;
	uint8_t nav_state_;
	bool    flag_armed_;

	// ── position (NED) ────────────────────────────────────────
	float current_x_{0.0f};
	float current_y_{0.0f};
	float current_z_{0.0f};
	float origin_x_{0.0f};
	float origin_y_{0.0f};
	float origin_z_{0.0f};
	bool  origin_set_;

	// ── waypoint queue ────────────────────────────────────────
	std::deque<Waypoint> waypoints_;
	Waypoint             current_target_;   // active target
	Waypoint             last_reached_{};
	rclcpp::Time         wp_arrival_time_{0, 0, RCL_ROS_TIME};
	rclcpp::Time         last_wp_received_{0, 0, RCL_ROS_TIME};

	static constexpr float WP_ACCEPTANCE_RADIUS = 0.5f;
	static constexpr float TAKEOFF_ALTITUDE     = 5.0f;
	static constexpr float HOVER_TIMEOUT_S      = 60.0f;  // land if no
							       // waypoint for
							       // 60 s
	static constexpr float SINGLE_WP_TIMEOUT_S  = 30.0f;

	// ── timer ─────────────────────────────────────────────────
	rclcpp::TimerBase::SharedPtr timer_;

	// ── subscriptions ─────────────────────────────────────────
	rclcpp::Subscription<VehicleStatus>::SharedPtr
		vehicle_status_sub_;
	rclcpp::Subscription<VehicleControlMode>::SharedPtr
		vehicle_control_mode_sub_;
	rclcpp::Subscription<VehicleLocalPosition>::SharedPtr
		local_position_sub_;

	// ── publishers ────────────────────────────────────────────
	rclcpp::Publisher<OffboardControlMode>::SharedPtr
		offboard_control_mode_publisher_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr
		trajectory_setpoint_publisher_;

	// ── clients ───────────────────────────────────────────────
	rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedPtr
		vehicle_command_client_;

	// ── service servers ───────────────────────────────────────
	rclcpp::Service<my_px4_ros_com::srv::WaypointMission>::SharedPtr
		waypoint_srv_;

	// ── low-level helpers ─────────────────────────────────────
	void publish_offboard_control_mode();
	void publish_trajectory_setpoint(float x, float y, float z,
					 float yaw = -3.14f);
	void request_vehicle_command(uint32_t command, float param1 = 0.0,
				     float param2 = 0.0);
	void response_callback(
		rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture
			future);

	// ── waypoint service (always-accept append) ──────────────
	void waypoint_service_callback(
		const std::shared_ptr<
			my_px4_ros_com::srv::WaypointMission::Request>
			request,
		std::shared_ptr<
			my_px4_ros_com::srv::WaypointMission::Response>
			response);

	// ── PX4 callbacks ────────────────────────────────────────
	void vehicle_status_callback(const VehicleStatus::SharedPtr msg)
	{
		nav_state_ = msg->nav_state;
	}

	void vehicle_control_mode_callback(
		const VehicleControlMode::SharedPtr msg)
	{
		flag_armed_ = msg->flag_armed;
	}

	void local_position_callback(
		const VehicleLocalPosition::SharedPtr msg)
	{
		current_x_ = msg->x;
		current_y_ = msg->y;
		current_z_ = msg->z;

		if (!origin_set_ && msg->z_valid && msg->xy_valid &&
		    msg->z != 0.0f) {
			origin_x_  = msg->x;
			origin_y_  = msg->y;
			origin_z_  = msg->z;
			origin_set_ = true;
			RCLCPP_INFO(this->get_logger(),
				    "Origin set: NED(%.2f, %.2f, %.2f)",
				    origin_x_, origin_y_, origin_z_);
		}
	}

	float distance_to_waypoint_xy(const Waypoint &wp) const
	{
		float dx = current_x_ - (origin_x_ + wp.x);
		float dy = current_y_ - (origin_y_ + wp.y);
		return std::sqrt(dx * dx + dy * dy);
	}

	/// @brief Pop next waypoint from queue into current_target_
	/// @return true if a waypoint was popped
	bool pop_next_waypoint()
	{
		if (waypoints_.empty())
			return false;
		current_target_ = waypoints_.front();
		waypoints_.pop_front();
		wp_arrival_time_ = this->now();
		return true;
	}

	// ── main loop ────────────────────────────────────────────
	void timer_callback();
};

// ================================================================
//  waypoint service — always accept, append to queue
// ================================================================
void WaypointController::waypoint_service_callback(
	const std::shared_ptr<
		my_px4_ros_com::srv::WaypointMission::Request> request,
	std::shared_ptr<my_px4_ros_com::srv::WaypointMission::Response>
		response)
{
	if (request->waypoints.empty()) {
		response->accepted = false;
		response->message  = "Empty waypoint list";
		return;
	}

	for (const auto &wp : request->waypoints) {
		waypoints_.push_back(wp);
	}

	last_wp_received_ = this->now();

	response->accepted = true;
	response->message =
		"Queued " + std::to_string(request->waypoints.size()) +
		" waypoint(s),  queue size now " +
		std::to_string(waypoints_.size());

	RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
}

// ────────────────────────────────────────────────────────────────
void WaypointController::request_vehicle_command(uint32_t command,
						  float param1, float param2)
{
	auto request =
		std::make_shared<px4_msgs::srv::VehicleCommand::Request>();

	VehicleCommand msg{};
	msg.param1           = param1;
	msg.param2           = param2;
	msg.command          = command;
	msg.target_system    = 1;
	msg.target_component = 1;
	msg.source_system    = 1;
	msg.source_component = 1;
	msg.from_external    = true;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	request->request = msg;

	service_done_ = false;
	vehicle_command_client_->async_send_request(
		request,
		std::bind(&WaypointController::response_callback, this,
			  std::placeholders::_1));
	RCLCPP_INFO(this->get_logger(), "Command sent (0x%x)", command);
}

void WaypointController::response_callback(
	rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future)
{
	auto status = future.wait_for(1s);
	if (status == std::future_status::ready) {
		auto reply       = future.get()->reply;
		service_result_  = reply.result;
		switch (service_result_) {
		case reply.VEHICLE_CMD_RESULT_ACCEPTED:
			RCLCPP_INFO(this->get_logger(), "command accepted");
			break;
		case reply.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
			RCLCPP_WARN(this->get_logger(),
				    "command temporarily rejected");
			break;
		case reply.VEHICLE_CMD_RESULT_DENIED:
			RCLCPP_WARN(this->get_logger(), "command denied");
			break;
		case reply.VEHICLE_CMD_RESULT_UNSUPPORTED:
			RCLCPP_WARN(this->get_logger(),
				    "command unsupported");
			break;
		case reply.VEHICLE_CMD_RESULT_FAILED:
			RCLCPP_WARN(this->get_logger(), "command failed");
			break;
		case reply.VEHICLE_CMD_RESULT_IN_PROGRESS:
			RCLCPP_WARN(this->get_logger(),
				    "command in progress");
			break;
		case reply.VEHICLE_CMD_RESULT_CANCELLED:
			RCLCPP_WARN(this->get_logger(),
				    "command cancelled");
			break;
		default:
			RCLCPP_WARN(this->get_logger(),
				    "command reply unknown");
			break;
		}
		service_done_ = true;
	} else {
		RCLCPP_INFO(this->get_logger(), "Service In-Progress…");
	}
}

// ────────────────────────────────────────────────────────────────
void WaypointController::switch_to_offboard_mode()
{
	RCLCPP_INFO(this->get_logger(), "requesting Offboard mode");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
}

void WaypointController::arm()
{
	RCLCPP_INFO(this->get_logger(), "requesting arm");
	request_vehicle_command(
		VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
}

void WaypointController::land()
{
	RCLCPP_INFO(this->get_logger(), "requesting land");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_SET_NAV_STATE,
				VehicleStatus::NAVIGATION_STATE_AUTO_LAND);
}

// ────────────────────────────────────────────────────────────────
void WaypointController::publish_offboard_control_mode()
{
	OffboardControlMode msg{};
	msg.position     = true;
	msg.velocity     = false;
	msg.acceleration = false;
	msg.attitude     = false;
	msg.body_rate    = false;
	msg.timestamp    = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}

void WaypointController::publish_trajectory_setpoint(float x, float y,
						      float z, float yaw)
{
	TrajectorySetpoint msg{};
	msg.position  = {x, y, z};
	msg.yaw       = yaw;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	trajectory_setpoint_publisher_->publish(msg);
}

// ================================================================
//  main state machine (10 Hz)
// ================================================================
void WaypointController::timer_callback()
{
	static uint8_t num_of_steps = 0;

	switch (state_) {

	// ── idle — wait for origin + first waypoints ────────────
	case State::idle:
		if (origin_set_ && !waypoints_.empty()) {
			// pop first waypoint
			pop_next_waypoint();
			RCLCPP_INFO(this->get_logger(),
				    "Origin acquired: NED(%.2f, %.2f, %.2f) — "
				    "first waypoint loaded. Starting mission.",
				    origin_x_, origin_y_, origin_z_);
			publish_offboard_control_mode();
			publish_trajectory_setpoint(
				origin_x_, origin_y_,
				origin_z_ - TAKEOFF_ALTITUDE);
			switch_to_offboard_mode();
			state_ = State::offboard_requested;
		}
		break;

	// ── offboard mode requested ─────────────────────────────
	case State::offboard_requested:
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_,
					    origin_z_ - TAKEOFF_ALTITUDE);
		if (service_done_) {
			if (service_result_ == 0) {
				RCLCPP_INFO(this->get_logger(),
					    "Entered offboard mode");
				state_ = State::wait_for_stable_offboard_mode;
			} else {
				RCLCPP_ERROR(this->get_logger(),
					     "Failed to enter offboard mode");
				rclcpp::shutdown();
			}
		}
		break;

	// ── wait for stable offboard mode ───────────────────────
	case State::wait_for_stable_offboard_mode:
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_,
					    origin_z_ - TAKEOFF_ALTITUDE);
		if (++num_of_steps > 10) {
			arm();
			state_ = State::arm_requested;
		}
		break;

	// ── arm requested ──────────────────────────────────────
	case State::arm_requested:
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_,
					    origin_z_ - TAKEOFF_ALTITUDE);
		if (service_done_) {
			if (service_result_ == 0) {
				RCLCPP_INFO(this->get_logger(),
					    "Vehicle is armed");
				wp_arrival_time_ = this->now();
				state_           = State::takeoff;
			} else {
				RCLCPP_ERROR(this->get_logger(),
					     "Failed to arm");
				rclcpp::shutdown();
			}
		}
		break;

	// ── takeoff — hold at origin+altitude for 3 s ───────────
	case State::takeoff: {
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_,
					    origin_z_ - TAKEOFF_ALTITUDE);

		if ((this->now() - wp_arrival_time_).seconds() > 3.0) {
			RCLCPP_INFO(this->get_logger(),
				    "Takeoff complete, entering hover_wait");
			wp_arrival_time_   = this->now();
			last_wp_received_  = this->now();
			state_             = State::waypoint_navigation;
		}
		break;
	}

	// ── hover_wait — hold at last reached position ──────────
	case State::hover_wait: {
		float hx = origin_x_ + last_reached_.x;
		float hy = origin_y_ + last_reached_.y;
		float hz = origin_z_ + last_reached_.z;

		publish_offboard_control_mode();
		publish_trajectory_setpoint(hx, hy, hz);

		// If waypoints have arrived, go fly
		if (!waypoints_.empty()) {
			pop_next_waypoint();
			RCLCPP_INFO(this->get_logger(),
				    "New waypoint: (%.2f, %.2f, %.2f),  "
				    "%zu remaining in queue",
				    current_target_.x, current_target_.y,
				    current_target_.z, waypoints_.size());
			state_ = State::waypoint_navigation;
			break;
		}

		// Timeout → land
		double idle_s =
			(this->now() - last_wp_received_).seconds();
		if (idle_s > HOVER_TIMEOUT_S) {
			RCLCPP_INFO(this->get_logger(),
				    "No waypoints for %.0f s, landing",
				    idle_s);
			state_ = State::landing;
			wp_arrival_time_ = this->now();
		}
		break;
	}

	// ── waypoint navigation — fly to current_target_ ────────
	case State::waypoint_navigation: {
		float tx = origin_x_ + current_target_.x;
		float ty = origin_y_ + current_target_.y;
		float tz = origin_z_ + current_target_.z;

		publish_offboard_control_mode();
		publish_trajectory_setpoint(tx, ty, tz,
					    current_target_.yaw);

		float dist = distance_to_waypoint_xy(current_target_);
		if (dist < WP_ACCEPTANCE_RADIUS) {
			RCLCPP_INFO(this->get_logger(),
				    "Waypoint reached (dist=%.2f m):  "
				    "NED(%.2f, %.2f, %.2f),  "
				    "%zu remaining in queue",
				    dist, current_target_.x,
				    current_target_.y, current_target_.z,
				    waypoints_.size());

			// Remember where we stopped
			last_reached_ = current_target_;

			// load next waypoint or go back to hover
			if (pop_next_waypoint()) {
				RCLCPP_INFO(this->get_logger(),
					    "Next waypoint: (%.2f, %.2f, %.2f)",
					    current_target_.x,
					    current_target_.y,
					    current_target_.z);
			} else {
				RCLCPP_INFO(this->get_logger(),
					    "Queue empty, hovering here");
				last_wp_received_ = this->now();
				state_            = State::hover_wait;
			}
		}

		// single-waypoint timeout
		if ((this->now() - wp_arrival_time_).seconds() >
		    SINGLE_WP_TIMEOUT_S) {
			RCLCPP_WARN(this->get_logger(),
				    "Timeout reaching waypoint, skipping");
			if (!pop_next_waypoint()) {
				last_wp_received_ = this->now();
				state_            = State::hover_wait;
			}
		}
		break;
	}

	// ── landing — hover then send land command ──────────────
	case State::landing: {
		// hover at current position (use last target or origin)
		float lx = origin_x_;
		float ly = origin_y_;
		float lz = origin_z_ - TAKEOFF_ALTITUDE;

		publish_offboard_control_mode();
		publish_trajectory_setpoint(lx, ly, lz);

		if ((this->now() - wp_arrival_time_).seconds() > 2.0) {
			land();
			state_ = State::done;
		}
		break;
	}

	// ── done — log, then reset for next mission ────────────
	case State::done:
		RCLCPP_INFO_THROTTLE(this->get_logger(),
				     *this->get_clock(), 3000,
				     "Mission complete. Land command sent.  "
				     "Returning to idle.");
		waypoints_.clear();
		num_of_steps  = 0;
		service_done_ = false;
		state_        = State::idle;
		break;

	default:
		break;
	}
}

// ================================================================
int main(int argc, char *argv[])
{
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<WaypointController>("/fmu/"));
	rclcpp::shutdown();
	return 0;
}
