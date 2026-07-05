/****************************************************************************
 *
 * Copyright 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software without
 * specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @brief Offboard control example - multi waypoint navigation
 * @file offboard_waypoint.cpp
 */

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

class OffboardControl : public rclcpp::Node
{
public:
	OffboardControl(std::string px4_namespace) :
		Node("offboard_waypoint"),
		state_{State::wait_for_origin},
		service_result_{0},
		service_done_{false},
		nav_state_{0},
		flag_armed_{false},
		wp_index_{0}
	{
		// PX4 out 订阅（BEST_EFFORT 匹配 PX4 发布端的 QoS）
		auto sensor_qos = rclcpp::SensorDataQoS();

		vehicle_status_sub_ = this->create_subscription<VehicleStatus>(
			px4_namespace + "out/vehicle_status_v4", sensor_qos,
			std::bind(&OffboardControl::vehicle_status_callback, this, std::placeholders::_1));

		vehicle_control_mode_sub_ = this->create_subscription<VehicleControlMode>(
			px4_namespace + "out/vehicle_control_mode", sensor_qos,
			std::bind(&OffboardControl::vehicle_control_mode_callback, this, std::placeholders::_1));

		local_position_sub_ = this->create_subscription<VehicleLocalPosition>(
			px4_namespace + "out/vehicle_local_position_v1", sensor_qos,
			std::bind(&OffboardControl::local_position_callback, this, std::placeholders::_1));

		// PX4 in 发布
		offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>(
			px4_namespace + "in/offboard_control_mode", 10);

		trajectory_setpoint_publisher_ = this->create_publisher<TrajectorySetpoint>(
			px4_namespace + "in/trajectory_setpoint", 10);

		// vehicle_command 服务客户端
		vehicle_command_client_ = this->create_client<px4_msgs::srv::VehicleCommand>(
			px4_namespace + "vehicle_command");

		RCLCPP_INFO(this->get_logger(), "Starting Offboard Waypoint Navigation");
		RCLCPP_INFO_STREAM(this->get_logger(), "Waiting for " << px4_namespace << "vehicle_command service");
		while (!vehicle_command_client_->wait_for_service(1s)) {
			if (!rclcpp::ok()) {
				RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
				return;
			}
			RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
		}

		// 预设航点列表（NED 坐标系，相对起飞原点）
		waypoints_.push_back({ 5.0,  0.0, -5.0});  // 航点1: 北5m, 高度5m
		waypoints_.push_back({ 5.0,  5.0, -5.0});  // 航点2: 北5m, 东5m
		waypoints_.push_back({ 0.0,  5.0, -5.0});  // 航点3: 东5m
		waypoints_.push_back({-5.0,  0.0, -5.0});  // 航点4: 南5m
		waypoints_.push_back({ 0.0, -5.0, -5.0});  // 航点5: 西5m
		waypoints_.push_back({ 0.0,  0.0, -5.0});  // 航点6: 回到原点上方

		timer_ = this->create_wall_timer(100ms, std::bind(&OffboardControl::timer_callback, this));
	}

	void switch_to_offboard_mode();
	void arm();
	void land();

private:
	/// @brief 航点结构体（NED 坐标系）
	struct Waypoint {
		float x;
		float y;
		float z;
	};

	enum class State {
		wait_for_origin,
		offboard_requested,
		wait_for_stable_offboard_mode,
		arm_requested,
		takeoff,
		waypoint_navigation,
		landing,
		done
	} state_;

	uint8_t service_result_;
	bool service_done_;
	uint8_t nav_state_;
	bool flag_armed_;

	// 位置
	float current_x_{0.0f};
	float current_y_{0.0f};
	float current_z_{0.0f};
	float origin_x_{0.0f};
	float origin_y_{0.0f};
	float origin_z_{0.0f};
	bool origin_set_{false};

	// 航点
	std::vector<Waypoint> waypoints_;
	size_t wp_index_;
	rclcpp::Time wp_arrival_time_{0, 0, RCL_ROS_TIME};
	static constexpr float WP_ACCEPTANCE_RADIUS = 0.5;  // 到达判定半径 [m]
	static constexpr float TAKEOFF_ALTITUDE = 5.0;       // 起飞高度 [m]

	rclcpp::TimerBase::SharedPtr timer_;

	// 订阅
	rclcpp::Subscription<VehicleStatus>::SharedPtr vehicle_status_sub_;
	rclcpp::Subscription<VehicleControlMode>::SharedPtr vehicle_control_mode_sub_;
	rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_position_sub_;

	// 发布
	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;

	// 服务
	rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedPtr vehicle_command_client_;

	void publish_offboard_control_mode();
	void publish_trajectory_setpoint(float x, float y, float z, float yaw = -3.14f);
	void request_vehicle_command(uint32_t command, float param1 = 0.0, float param2 = 0.0);
	void response_callback(rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future);
	void timer_callback(void);

	void vehicle_status_callback(const VehicleStatus::SharedPtr msg)
	{
		nav_state_ = msg->nav_state;
	}

	void vehicle_control_mode_callback(const VehicleControlMode::SharedPtr msg)
	{
		flag_armed_ = msg->flag_armed;
	}

	void local_position_callback(const VehicleLocalPosition::SharedPtr msg)
	{
		current_x_ = msg->x;
		current_y_ = msg->y;
		current_z_ = msg->z;

		if (!origin_set_ && msg->z_valid && msg->xy_valid && msg->z != 0.0f) {
			origin_x_ = msg->x;
			origin_y_ = msg->y;
			origin_z_ = msg->z;
			origin_set_ = true;
			RCLCPP_INFO(this->get_logger(), "Origin set: (%.2f, %.2f, %.2f)",
				    origin_x_, origin_y_, origin_z_);
		}
	}

	/// @brief 计算当前位置到目标航点的水平距离
	float distance_to_waypoint_xy(const Waypoint& wp) const
	{
		float dx = current_x_ - (origin_x_ + wp.x);
		float dy = current_y_ - (origin_y_ + wp.y);
		return std::sqrt(dx * dx + dy * dy);
	}
};

/**
 * @brief Send a command to switch to offboard mode
 */
void OffboardControl::switch_to_offboard_mode()
{
	RCLCPP_INFO(this->get_logger(), "requesting switch to Offboard mode");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
}

/**
 * @brief Send a command to Arm the vehicle
 */
void OffboardControl::arm()
{
	RCLCPP_INFO(this->get_logger(), "requesting arm");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
}

/**
 * @brief Send a command to Land the vehicle
 */
void OffboardControl::land()
{
	RCLCPP_INFO(this->get_logger(), "requesting land");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_SET_NAV_STATE,
				VehicleStatus::NAVIGATION_STATE_AUTO_LAND);
}

/**
 * @brief Publish the offboard control mode.
 *        For this example, only position and altitude controls are active.
 */
void OffboardControl::publish_offboard_control_mode()
{
	OffboardControlMode msg{};
	msg.position = true;
	msg.velocity = false;
	msg.acceleration = false;
	msg.attitude = false;
	msg.body_rate = false;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}

/**
 * @brief Publish a trajectory setpoint in NED frame
 * @param x     North position [m]
 * @param y     East position [m]
 * @param z     Down position [m] (negative = up)
 * @param yaw   Desired yaw angle [rad], range -PI..+PI
 */
void OffboardControl::publish_trajectory_setpoint(float x, float y, float z, float yaw)
{
	TrajectorySetpoint msg{};
	msg.position = {x, y, z};
	msg.yaw = yaw;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	trajectory_setpoint_publisher_->publish(msg);
}

/**
 * @brief Publish vehicle commands
 * @param command   Command code (matches VehicleCommand and MAVLink MAV_CMD codes)
 * @param param1    Command parameter 1
 * @param param2    Command parameter 2
 */
void OffboardControl::request_vehicle_command(uint32_t command, float param1, float param2)
{
	auto request = std::make_shared<px4_msgs::srv::VehicleCommand::Request>();

	VehicleCommand msg{};
	msg.param1 = param1;
	msg.param2 = param2;
	msg.command = command;
	msg.target_system = 1;
	msg.target_component = 1;
	msg.source_system = 1;
	msg.source_component = 1;
	msg.from_external = true;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	request->request = msg;

	service_done_ = false;
	auto result = vehicle_command_client_->async_send_request(
		request,
		std::bind(&OffboardControl::response_callback, this, std::placeholders::_1));
	RCLCPP_INFO(this->get_logger(), "Command send");
}

void OffboardControl::timer_callback(void)
{
	static uint8_t num_of_steps = 0;

	switch (state_)
	{
	// ================================================================
	// Step 0: 等待获取有效原点位置
	// ================================================================
	case State::wait_for_origin:
		if (origin_set_) {
			RCLCPP_INFO(this->get_logger(),
				    "Origin acquired: (%.2f, %.2f, %.2f)",
				    origin_x_, origin_y_, origin_z_);
			publish_offboard_control_mode();
			publish_trajectory_setpoint(origin_x_, origin_y_,
						    origin_z_ - TAKEOFF_ALTITUDE);
			switch_to_offboard_mode();
			state_ = State::offboard_requested;
		}
		break;

	// ================================================================
	// Step 2: 等待模式切换响应
	// ================================================================
	case State::offboard_requested:
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_, origin_z_ - TAKEOFF_ALTITUDE);
		if (service_done_) {
			if (service_result_ == 0) {
				RCLCPP_INFO(this->get_logger(), "Entered offboard mode");
				state_ = State::wait_for_stable_offboard_mode;
			} else {
				RCLCPP_ERROR(this->get_logger(), "Failed to enter offboard mode, exiting");
				rclcpp::shutdown();
			}
		}
		break;

	// ================================================================
	// Step 3: 等待 offboard 模式稳定后解锁
	// ================================================================
	case State::wait_for_stable_offboard_mode:
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_, origin_z_ - TAKEOFF_ALTITUDE);
		if (++num_of_steps > 10) {
			arm();
			state_ = State::arm_requested;
		}
		break;

	// ================================================================
	// Step 4: 等待解锁响应
	// ================================================================
	case State::arm_requested:
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_, origin_z_ - TAKEOFF_ALTITUDE);
		if (service_done_) {
			if (service_result_ == 0) {
				RCLCPP_INFO(this->get_logger(), "Vehicle is armed");
				wp_arrival_time_ = this->now();
				state_ = State::takeoff;
			} else {
				RCLCPP_ERROR(this->get_logger(), "Failed to arm, exiting");
				rclcpp::shutdown();
			}
		}
		break;

	// ================================================================
	// Step 5: 起飞爬升阶段 — 在原点上方悬停 3 秒
	// ================================================================
	case State::takeoff:
	{
		publish_offboard_control_mode();
		publish_trajectory_setpoint(origin_x_, origin_y_, origin_z_ - TAKEOFF_ALTITUDE);

		// 在起飞高度悬停 3 秒稳定
		if ((this->now() - wp_arrival_time_).seconds() > 3.0) {
			RCLCPP_INFO(this->get_logger(), "Takeoff complete, starting waypoint navigation");
			wp_index_ = 0;
			wp_arrival_time_ = this->now();
			state_ = State::waypoint_navigation;
		}
		break;
	}

	// ================================================================
	// Step 6: 航点巡航阶段
	// ================================================================
	case State::waypoint_navigation:
	{
		const auto& wp = waypoints_[wp_index_];
		float target_x = origin_x_ + wp.x;
		float target_y = origin_y_ + wp.y;
		float target_z = origin_z_ + wp.z;  // both in NED, z is negative

		publish_offboard_control_mode();
		publish_trajectory_setpoint(target_x, target_y, target_z);
		RCLCPP_INFO(this->get_logger(), "current_x_=%.2f",current_x_);

		// 判断是否到达当前航点
		float dist = distance_to_waypoint_xy(wp);
		if (dist < WP_ACCEPTANCE_RADIUS) {
			RCLCPP_INFO(this->get_logger(),
				    "Waypoint %zu reached (dist=%.2fm): (%.2f, %.2f, %.2f)",
				    wp_index_, dist, target_x, target_y, target_z);
			wp_index_++;
			wp_arrival_time_ = this->now();

			// 所有航点飞完 → 悬停1秒后降落
			if (wp_index_ >= waypoints_.size()) {
				RCLCPP_INFO(this->get_logger(), "All waypoints visited. Hovering before land...");
				state_ = State::landing;
				wp_arrival_time_ = this->now();
			}
		}

		// 30 秒超时保护：当前航点太久未到达则跳过
		if ((this->now() - wp_arrival_time_).seconds() > 30.0) {
			RCLCPP_WARN(this->get_logger(), "Timeout at waypoint %zu, skipping", wp_index_);
			wp_index_++;
			wp_arrival_time_ = this->now();
			if (wp_index_ >= waypoints_.size()) {
				state_ = State::landing;
				wp_arrival_time_ = this->now();
			}
		}
		break;
	}

	// ================================================================
	// Step 7: 降落阶段
	// ================================================================
	case State::landing:
	{
		publish_offboard_control_mode();
		// 维持在最后航点位置，等待 land 命令生效
		publish_trajectory_setpoint(origin_x_ + waypoints_.back().x,
					    origin_y_ + waypoints_.back().y,
					    origin_z_ + waypoints_.back().z);

		// 悬停 2 秒再 land（给 PX4 时间稳定）
		if ((this->now() - wp_arrival_time_).seconds() > 2.0) {
			land();
			state_ = State::done;
		}
		break;
	}

	// ================================================================
	// Step 8: 任务完成，保持空转
	// ================================================================
	case State::done:
		RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
				     "Mission complete. Land command sent.");
		break;

	default:
		break;
	}
}

void OffboardControl::response_callback(
	rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future)
{
	auto status = future.wait_for(1s);
	if (status == std::future_status::ready) {
		auto reply = future.get()->reply;
		service_result_ = reply.result;
		switch (service_result_) {
		case reply.VEHICLE_CMD_RESULT_ACCEPTED:
			RCLCPP_INFO(this->get_logger(), "command accepted");
			break;
		case reply.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
			RCLCPP_WARN(this->get_logger(), "command temporarily rejected");
			break;
		case reply.VEHICLE_CMD_RESULT_DENIED:
			RCLCPP_WARN(this->get_logger(), "command denied");
			break;
		case reply.VEHICLE_CMD_RESULT_UNSUPPORTED:
			RCLCPP_WARN(this->get_logger(), "command unsupported");
			break;
		case reply.VEHICLE_CMD_RESULT_FAILED:
			RCLCPP_WARN(this->get_logger(), "command failed");
			break;
		case reply.VEHICLE_CMD_RESULT_IN_PROGRESS:
			RCLCPP_WARN(this->get_logger(), "command in progress");
			break;
		case reply.VEHICLE_CMD_RESULT_CANCELLED:
			RCLCPP_WARN(this->get_logger(), "command cancelled");
			break;
		default:
			RCLCPP_WARN(this->get_logger(), "command reply unknown");
			break;
		}
		service_done_ = true;
	} else {
		RCLCPP_INFO(this->get_logger(), "Service In-Progress...");
	}
}

int main(int argc, char *argv[])
{
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<OffboardControl>("/fmu/"));

	rclcpp::shutdown();
	return 0;
}
