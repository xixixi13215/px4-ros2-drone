/**
 * @brief  Waypoint publisher (relay) — persistent background node.
 *         Receives waypoints from external nodes via a service and
 *         immediately forwards them to the waypoint controller.
 * @file   waypoint_publisher.cpp
 *
 * External nodes (vision, etc.) call ~/push_waypoints at any time.
 * This node forwards the request to the controller's ~/submit_waypoints.
 *
 * Usage
 *   ros2 run my_px4_ros_com waypoint_publisher
 *   ros2 service call /waypoint_publisher/push_waypoints \
 *     my_px4_ros_com/srv/WaypointMission \
 *     '{waypoints: [{x: 5.0, y: 0.0, z: -5.0, yaw: 0.0}]}'
 */

#include <my_px4_ros_com/srv/waypoint_mission.hpp>

#include <rclcpp/rclcpp.hpp>

#include <string>

using namespace std::chrono_literals;

class WaypointPublisher : public rclcpp::Node
{
public:
	WaypointPublisher()
		: Node("waypoint_publisher")
	{
		// ── parameters ────────────────────────────────────
		this->declare_parameter<std::string>(
			"controller_service",
			"/waypoint_controller/submit_waypoints");

		std::string controller_svc;
		this->get_parameter("controller_service", controller_svc);

		// ── service server (receives from external nodes) ──
		push_srv_ = this->create_service<
			my_px4_ros_com::srv::WaypointMission>(
			"~/push_waypoints",
			std::bind(&WaypointPublisher::push_callback, this,
				  std::placeholders::_1,
				  std::placeholders::_2));

		// ── service client (forwards to controller) ────────
		controller_client_ = this->create_client<
			my_px4_ros_com::srv::WaypointMission>(
			controller_svc);

		RCLCPP_INFO(this->get_logger(),
			    "Waypoint Publisher (relay) started");
		RCLCPP_INFO(this->get_logger(),
			    "  listen  : ~/push_waypoints");
		RCLCPP_INFO(this->get_logger(),
			    "  forward : %s", controller_svc.c_str());
	}

private:
	rclcpp::Service<my_px4_ros_com::srv::WaypointMission>::SharedPtr
		push_srv_;
	rclcpp::Client<my_px4_ros_com::srv::WaypointMission>::SharedPtr
		controller_client_;

	void push_callback(
		const std::shared_ptr<
			my_px4_ros_com::srv::WaypointMission::Request>
			request,
		std::shared_ptr<
			my_px4_ros_com::srv::WaypointMission::Response>
			response)
	{
		if (request->waypoints.empty()) {
			response->accepted = false;
			response->message  = "Empty waypoint list";
			return;
		}

		RCLCPP_INFO(this->get_logger(),
			    "Received %zu waypoint(s), forwarding to controller",
			    request->waypoints.size());

		// Quick check — is the controller there?
		if (!controller_client_->wait_for_service(2s)) {
			response->accepted = false;
			response->message =
				"Controller not reachable — is "
				"waypoint_controller running?";
			RCLCPP_ERROR(this->get_logger(), "%s",
				     response->message.c_str());
			return;
		}

		// Fire-and-forget forward (avoids blocking the executor).
		// The response callback logs the result asynchronously.
		controller_client_->async_send_request(
			request,
			[this](rclcpp::Client<my_px4_ros_com::srv::WaypointMission>::SharedFuture future) {
				auto status = future.wait_for(1s);
				if (status == std::future_status::ready) {
					auto r = future.get();
					RCLCPP_INFO(this->get_logger(),
						    "Controller: %s",
						    r->message.c_str());
				} else {
					RCLCPP_WARN(this->get_logger(),
						    "Controller response timed out "
						    "(forwarded anyway)");
				}
			});

		// Respond to caller immediately — don't wait for controller
		response->accepted = true;
		response->message =
			"Forwarded " +
			std::to_string(request->waypoints.size()) +
			" waypoint(s)";
	}
};

int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<WaypointPublisher>());
	rclcpp::shutdown();
	return 0;
}
