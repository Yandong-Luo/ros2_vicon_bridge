#pragma once

#include <Eigen/Dense>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace ViconDataStreamSDK {
namespace CPP {
class Client;
}
}

// Thin C++ wrapper around the Vicon DataStream SDK.
// Connects to Vicon Tracker (default port 801) and exposes a frame API
// containing per-subject 6-DoF poses and unlabelled marker points.
namespace vicon_bridge {

class ViconClient {
 public:
  struct RobotPose {
    Eigen::Vector3d position{0.0, 0.0, 0.0};            // meters, world frame
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0}; // (w, x, y, z)
    double yaw = 0.0;                                   // radians, about Z
    bool occluded = false;
  };

  struct Frame {
    double timestamp = 0.0;
    std::map<std::string, RobotPose> robots;
    std::map<std::string, Eigen::Vector3d> points;
  };

  explicit ViconClient(const std::string& host);
  ~ViconClient();

  ViconClient(const ViconClient&) = delete;
  ViconClient& operator=(const ViconClient&) = delete;

  bool isConnected() const;

  void setRobotSubjects(const std::vector<std::string>& names);
  void setPointSubjects(const std::vector<std::string>& names);

  // Pull one frame from Vicon. Returns false on failure / no new frame.
  bool tryGetFrame(Frame& out);

  // Discovery helper: return all subject names currently published.
  std::vector<std::string> listAllSubjects();

 private:
  std::unique_ptr<ViconDataStreamSDK::CPP::Client> client_;
  std::vector<std::string> robot_subjects_;
  std::vector<std::string> point_subjects_;
  bool connected_ = false;
};

}  // namespace vicon_bridge
