// ROS2 node that connects to a Vicon Tracker server and republishes
// configured subjects as geometry_msgs/TransformStamped on
//   /vicon/<subject_name>
// and (optionally) geometry_msgs/TwistStamped on
//   /vicon/<subject_name>/twist
// computed via finite-difference linear velocity + quaternion-log angular
// velocity, smoothed with a tau-based EMA. Velocity frame is selectable
// (body/world) via `vel_frame`. Modelled after ethz-asl/vicon_bridge and
// the velocity computation in vicon2lcm/src/lcm_vicon_bridge.cpp.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "vicon_bridge/vicon_client.h"

namespace vicon_bridge {

namespace {

// Quaternion helpers, layout (w, x, y, z).
inline void normalize_quat(double q[4]) {
  const double n = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
  if (n > 0.0) { q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n; }
}

inline double quat_dot(const double a[4], const double b[4]) {
  return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
}

inline void quat_inv(const double q[4], double out[4]) {
  out[0] = q[0]; out[1] = -q[1]; out[2] = -q[2]; out[3] = -q[3];
}

inline void quat_mul(const double a[4], const double b[4], double out[4]) {
  out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

inline void quat_rotate(const double q[4], const double v[3], double out[3]) {
  const double qv[4] = {0.0, v[0], v[1], v[2]};
  double qinv[4]; quat_inv(q, qinv);
  double tmp[4];  quat_mul(q, qv, tmp);
  double res[4];  quat_mul(tmp, qinv, res);
  out[0] = res[1]; out[1] = res[2]; out[2] = res[3];
}

inline void quat_rotate_inv(const double q[4], const double v[3], double out[3]) {
  double qinv[4]; quat_inv(q, qinv);
  quat_rotate(qinv, v, out);
}

}  // namespace

class ViconBridgeNode : public rclcpp::Node {
 public:
  ViconBridgeNode() : Node("vicon_bridge") {
    host_ = declare_parameter<std::string>("host", "127.0.0.1:801");
    world_frame_ = declare_parameter<std::string>("world_frame", "vicon_world");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    publish_twist_ = declare_parameter<bool>("publish_twist", true);
    vel_frame_ = declare_parameter<std::string>("vel_frame", "body");
    vel_filter_tau_s_ = declare_parameter<double>("vel_filter_tau_s", 0.05);
    auto rate_hz = declare_parameter<double>("update_rate_hz", 200.0);

    if (vel_frame_ != "body" && vel_frame_ != "world") {
      RCLCPP_WARN(get_logger(),
                  "Unknown vel_frame='%s'; defaulting to 'body'",
                  vel_frame_.c_str());
      vel_frame_ = "body";
    }

    rcl_interfaces::msg::ParameterDescriptor list_desc;
    list_desc.dynamic_typing = true;
    robot_subjects_ = declare_parameter(
        "robot_subjects", std::vector<std::string>{}, list_desc);
    point_subjects_ = declare_parameter(
        "point_subjects", std::vector<std::string>{}, list_desc);

    client_ = std::make_unique<ViconClient>(host_);
    if (!client_->isConnected()) {
      RCLCPP_ERROR(get_logger(), "Failed to connect to Vicon at %s",
                   host_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Connected to Vicon at %s", host_.c_str());
    }

    client_->setRobotSubjects(robot_subjects_);
    client_->setPointSubjects(point_subjects_);

    for (const auto& name : robot_subjects_) {
      pubs_[name] = create_publisher<geometry_msgs::msg::TransformStamped>(
          "vicon/" + name, rclcpp::SensorDataQoS());
      if (publish_twist_) {
        twist_pubs_[name] = create_publisher<geometry_msgs::msg::TwistStamped>(
            "vicon/" + name + "/twist", rclcpp::SensorDataQoS());
      }
    }

    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    if (publish_twist_) {
      RCLCPP_INFO(get_logger(),
                  "Publishing twist (frame=%s, tau=%.3fs)",
                  vel_frame_.c_str(), vel_filter_tau_s_);
    }

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this] { tick(); });
  }

 private:
  struct PoseSample {
    rclcpp::Time stamp;
    std::array<double, 3> position;
    std::array<double, 4> quaternion;  // w, x, y, z
  };

  void tick() {
    if (!client_ || !client_->isConnected()) return;

    ViconClient::Frame frame;
    if (!client_->tryGetFrame(frame)) return;

    const auto stamp = now();
    for (const auto& [name, pose] : frame.robots) {
      if (pose.occluded) continue;

      geometry_msgs::msg::TransformStamped msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = world_frame_;
      msg.child_frame_id = name;
      msg.transform.translation.x = pose.position.x();
      msg.transform.translation.y = pose.position.y();
      msg.transform.translation.z = pose.position.z();
      msg.transform.rotation.x = pose.orientation.x();
      msg.transform.rotation.y = pose.orientation.y();
      msg.transform.rotation.z = pose.orientation.z();
      msg.transform.rotation.w = pose.orientation.w();

      auto it = pubs_.find(name);
      if (it != pubs_.end()) it->second->publish(msg);
      if (tf_broadcaster_) tf_broadcaster_->sendTransform(msg);

      if (publish_twist_) computeAndPublishTwist(name, stamp, pose);
    }
  }

  // Finite-difference twist with quaternion-log angular velocity and EMA
  // smoothing. Ported from vicon2lcm/src/lcm_vicon_bridge.cpp.
  void computeAndPublishTwist(const std::string& name,
                              const rclcpp::Time& stamp,
                              const ViconClient::RobotPose& pose) {
    const std::array<double, 3> pos = {pose.position.x(), pose.position.y(),
                                       pose.position.z()};
    const std::array<double, 4> quat = {
        pose.orientation.w(), pose.orientation.x(), pose.orientation.y(),
        pose.orientation.z()};

    auto it = last_pose_.find(name);
    if (it == last_pose_.end()) {
      last_pose_[name] = PoseSample{stamp, pos, quat};
      return;  // need two samples for a velocity estimate
    }

    PoseSample& prev = it->second;
    const double dt = (stamp - prev.stamp).seconds();
    if (dt <= 0.0) {
      prev = PoseSample{stamp, pos, quat};
      return;
    }

    // Linear velocity, world frame.
    const double v_world[3] = {
        (pos[0] - prev.position[0]) / dt,
        (pos[1] - prev.position[1]) / dt,
        (pos[2] - prev.position[2]) / dt,
    };

    // Hemisphere continuity to avoid quaternion sign flips.
    double q_prev[4] = {prev.quaternion[0], prev.quaternion[1],
                        prev.quaternion[2], prev.quaternion[3]};
    double q_curr[4] = {quat[0], quat[1], quat[2], quat[3]};
    normalize_quat(q_prev);
    normalize_quat(q_curr);
    if (quat_dot(q_curr, q_prev) < 0.0) {
      for (int i = 0; i < 4; ++i) q_curr[i] = -q_curr[i];
    }

    // Δq = q_prev^{-1} ⊗ q_curr ; shortest arc (Δq_w ≥ 0).
    double q_prev_inv[4]; quat_inv(q_prev, q_prev_inv);
    double dq[4];         quat_mul(q_prev_inv, q_curr, dq);
    if (dq[0] < 0.0) for (int i = 0; i < 4; ++i) dq[i] = -dq[i];

    const double w_clamped = std::max(-1.0, std::min(1.0, dq[0]));
    const double theta = 2.0 * std::acos(w_clamped);
    const double s = std::sqrt(std::max(1e-16, 1.0 - w_clamped * w_clamped));
    double axis[3] = {dq[1] / s, dq[2] / s, dq[3] / s};
    if (s < 1e-8) {  // tiny rotation: fall back to normalized dq_xyz
      const double n = std::sqrt(dq[1]*dq[1] + dq[2]*dq[2] + dq[3]*dq[3]) + 1e-12;
      axis[0] = dq[1] / n; axis[1] = dq[2] / n; axis[2] = dq[3] / n;
    }
    const double w_body[3] = {
        (theta / dt) * axis[0],
        (theta / dt) * axis[1],
        (theta / dt) * axis[2],
    };

    // EMA: alpha = dt / (tau + dt). tau<=0 falls back to a fixed alpha.
    const double alpha_raw = (vel_filter_tau_s_ > 0.0)
                                 ? (dt / (vel_filter_tau_s_ + dt))
                                 : 0.3;
    const double alpha = std::min(1.0, std::max(0.0, alpha_raw));

    auto fit = filt_.find(name);
    if (fit == filt_.end()) {
      filt_[name] = {w_body[0], w_body[1], w_body[2]};
    } else {
      fit->second[0] += alpha * (w_body[0] - fit->second[0]);
      fit->second[1] += alpha * (w_body[1] - fit->second[1]);
      fit->second[2] += alpha * (w_body[2] - fit->second[2]);
    }
    const auto& wf = filt_[name];

    // Frame conversion.
    double v_out[3], w_out[3];
    if (vel_frame_ == "body") {
      quat_rotate_inv(q_prev, v_world, v_out);
      w_out[0] = wf[0]; w_out[1] = wf[1]; w_out[2] = wf[2];
    } else {
      v_out[0] = v_world[0]; v_out[1] = v_world[1]; v_out[2] = v_world[2];
      const double w_b[3] = {wf[0], wf[1], wf[2]};
      quat_rotate(q_prev, w_b, w_out);
    }

    geometry_msgs::msg::TwistStamped tw;
    tw.header.stamp = stamp;
    tw.header.frame_id = (vel_frame_ == "body") ? name : world_frame_;
    tw.twist.linear.x = v_out[0];
    tw.twist.linear.y = v_out[1];
    tw.twist.linear.z = v_out[2];
    tw.twist.angular.x = w_out[0];
    tw.twist.angular.y = w_out[1];
    tw.twist.angular.z = w_out[2];
    auto tit = twist_pubs_.find(name);
    if (tit != twist_pubs_.end()) tit->second->publish(tw);

    prev = PoseSample{stamp, pos, quat};
  }

  std::string host_;
  std::string world_frame_;
  bool publish_tf_;
  bool publish_twist_;
  std::string vel_frame_;
  double vel_filter_tau_s_;
  std::vector<std::string> robot_subjects_;
  std::vector<std::string> point_subjects_;

  std::unique_ptr<ViconClient> client_;
  std::unordered_map<
      std::string,
      rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr>
      pubs_;
  std::unordered_map<
      std::string,
      rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr>
      twist_pubs_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unordered_map<std::string, PoseSample> last_pose_;
  std::unordered_map<std::string, std::array<double, 3>> filt_;
};

}  // namespace vicon_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<vicon_bridge::ViconBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
