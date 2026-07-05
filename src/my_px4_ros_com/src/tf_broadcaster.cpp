/**
 * @brief TF broadcaster node — publishes map → base_link from PX4 local position
 * @file  tf_broadcaster.cpp
 *
 * Subscribes to PX4's VehicleLocalPosition (NED frame) and publishes the
 * corresponding ROS-standard ENU transform.  Designed to run independently
 * alongside offboard-control nodes without coupling.
 *
 * Frame topology  (published by this node)
 * ────────────────────────────────────────
 *   map ─── child: base_link
 *   · map        World-fixed ENU (East‑North‑Up), origin at first valid
 *                vehicle_local_position message.
 *   · base_link  Drone body frame, current ENU position + heading.
 *
 * Conversion  NED → ENU
 * ───────────────────────
 *   PX4 NED        x = North       y = East        z = Down (neg = up)
 *   ROS  ENU       x = East        y = North       z = Up   (pos = up)
 *
 *   translation:  enu.x = ned.y          ← y = East → x = East
 *                 enu.y = ned.x          ← x = North → y = North
 *                 enu.z = –ned.z         ← z = Down → Up
 *
 *   heading:  ROS yaw = π/2 – heading   (heading from N, CW pos in NED;
 *                                         yaw from E, CCW pos in ENU)
 */

#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <cmath>
#include <string>

class TFBroadcaster : public rclcpp::Node
{
public:
	TFBroadcaster()
		: Node("tf_broadcaster"),
		  origin_set_{false},
		  origin_ned_x_{0.0},
		  origin_ned_y_{0.0},
		  origin_ned_z_{0.0}
	{
		// ── parameters ──────────────────────────────────────────
		this->declare_parameter<std::string>("px4_namespace", "/fmu/");
		this->declare_parameter<std::string>("parent_frame", "map");
		this->declare_parameter<std::string>("child_frame", "base_link");
		this->declare_parameter<bool>("publish_ned_frames", false);

		std::string px4_ns;
		this->get_parameter("px4_namespace", px4_ns);
		this->get_parameter("parent_frame", parent_frame_);
		this->get_parameter("child_frame", child_frame_);
		bool publish_ned;
		this->get_parameter("publish_ned_frames", publish_ned);

		// ── QoS  must match PX4 writer: BEST_EFFORT + depth 1 ──
		auto qos = rclcpp::SensorDataQoS();
		qos.keep_last(1);

		local_position_sub_ =
			this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
				px4_ns + "out/vehicle_local_position_v1", qos,
				std::bind(&TFBroadcaster::local_position_callback,
					  this, std::placeholders::_1));

		tf_broadcaster_ =
			std::make_unique<tf2_ros::TransformBroadcaster>(*this);

		RCLCPP_INFO(this->get_logger(),
			    "TF Broadcaster started — waiting for %sout/vehicle_local_position_v1 …",
			    px4_ns.c_str());
		RCLCPP_INFO(this->get_logger(),
			    "  publish:  %s → %s   (ENU)",
			    parent_frame_.c_str(), child_frame_.c_str());
		if (publish_ned) {
			RCLCPP_INFO(this->get_logger(),
				    "            %s_ned → %s_ned   (NED)",
				    parent_frame_.c_str(), child_frame_.c_str());
		}
	}

private:
	/// @brief Callback for each VehicleLocalPosition message (NED)
	void local_position_callback(
		const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
	{
		// Discard messages with invalid data
		if (!msg->xy_valid || !msg->z_valid) {
			RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(),
					     5000,
					     "VehicleLocalPosition invalid, skipping TF");
			return;
		}

		// ── latch origin at first valid fix ─────────────────
		if (!origin_set_) {
			origin_ned_x_ = static_cast<double>(msg->x);
			origin_ned_y_ = static_cast<double>(msg->y);
			origin_ned_z_ = static_cast<double>(msg->z);
			origin_set_ = true;
			RCLCPP_INFO(this->get_logger(),
				    "Origin set  NED(%.2f, %.2f, %.2f)",
				    origin_ned_x_, origin_ned_y_, origin_ned_z_);
		}

		// ── NED → ENU translation (relative to origin) ─────
		const double ned_dx = static_cast<double>(msg->x) - origin_ned_x_;
		const double ned_dy = static_cast<double>(msg->y) - origin_ned_y_;
		const double ned_dz = static_cast<double>(msg->z) - origin_ned_z_;

		const double enu_x = ned_dy;          // NED East  → ENU X
		const double enu_y = ned_dx;          // NED North → ENU Y
		const double enu_z = -ned_dz;         // NED Down  → ENU Up

		// ── NED heading → ENU yaw ─────────────────────────
		//    heading  0  = North,  CW pos in NED (looking down)
		//    yaw      0  = East,  CCW pos in ENU (looking up)
		const double heading = static_cast<double>(msg->heading);
		double enu_yaw = M_PI_2 - heading;

		// Normalise to [-π,  π]
		while (enu_yaw > M_PI)  enu_yaw -= 2.0 * M_PI;
		while (enu_yaw < -M_PI) enu_yaw += 2.0 * M_PI;

		// ── build & send ENU transform ─────────────────────
		geometry_msgs::msg::TransformStamped t;
		t.header.stamp = this->now();
		t.header.frame_id = parent_frame_;
		t.child_frame_id = child_frame_;
		t.transform.translation.x = enu_x;
		t.transform.translation.y = enu_y;
		t.transform.translation.z = enu_z;

		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, enu_yaw);
		t.transform.rotation.x = q.x();
		t.transform.rotation.y = q.y();
		t.transform.rotation.z = q.z();
		t.transform.rotation.w = q.w();

		tf_broadcaster_->sendTransform(t);
	}

	// ── subscriptions ─────────────────────────────────────────
	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr
		local_position_sub_;

	// ── TF  broadcaster ───────────────────────────────────────
	std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

	// ── frames ────────────────────────────────────────────────
	std::string parent_frame_;
	std::string child_frame_;

	// ── origin (NED) ──────────────────────────────────────────
	bool   origin_set_;
	double origin_ned_x_;
	double origin_ned_y_;
	double origin_ned_z_;
};

// ────────────────────────────────────────────────────────────────
int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<TFBroadcaster>();
	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}
