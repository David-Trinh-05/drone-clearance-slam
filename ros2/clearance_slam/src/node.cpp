#include "backend.hpp"
#include <clearance_slam/srv/push_keyframe.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tbb/global_control.h>
#include <tf2_ros/transform_broadcaster.hpp>

namespace {
using Push = clearance_slam::srv::PushKeyframe;
using Reset = std_srvs::srv::Trigger;
using PoseMsg = geometry_msgs::msg::PoseStamped;
using Transform = geometry_msgs::msg::TransformStamped;

aerial::Frame decode(const Push::Request &r) {
  const auto &stamp = r.header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000)
    throw std::invalid_argument("invalid timestamp");
  aerial::Frame f{r.index, stamp.sec * 1000000000LL + stamp.nanosec,
                  Eigen::Map<const aerial::Pose>(r.odom_pose.data()),
                  r.yaw_sigma_rad, std::nullopt};
  if (r.has_candidate) {
    const auto &c = r.candidate;
    using RowMajor = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;
    f.candidate = aerial::Candidate{
        c.anchor,
        c.query,
        Eigen::Map<const aerial::Pose>(c.relative_pose.data()),
        Eigen::Map<const RowMajor>(c.information.data()),
        c.height_m,
        c.mad_m,
        c.jackknife_m,
        c.support,
        c.runner_up,
        c.sectors};
  }
  return f;
}

template <typename T>
void encode(const aerial::Pose &p, T &xyz, geometry_msgs::msg::Quaternion &q) {
  xyz.x = p.x();
  xyz.y = p.y();
  xyz.z = p.z();
  q.z = std::sin(p[3] * .5);
  q.w = std::cos(p[3] * .5);
}

class GraphNode final : public rclcpp::Node {
  template <typename T> T setting(const std::string &name, T fallback) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, fallback, descriptor);
  }

  aerial::Solver solver() {
    const auto name = setting<std::string>("solver", "batch");
    if (name == "batch")
      return aerial::Solver::Batch;
    if (name == "isam2")
      return aerial::Solver::Isam2;
    throw std::invalid_argument("solver must be batch or isam2");
  }

  aerial::Verification verification() {
    const auto mode = setting<std::string>("verification", "fixed");
    if (mode == "fixed")
      return aerial::Verification::Fixed;
    if (mode == "past")
      return aerial::Verification::Past;
    if (mode == "strict")
      return aerial::Verification::Strict;
    if (mode == "adaptive")
      return aerial::Verification::Adaptive;
    throw std::invalid_argument("unknown verification policy");
  }

  uint32_t capacity() {
    const auto n = setting<int64_t>("max_keyframes", 2000);
    if (n < 1 || n > 100000)
      throw std::invalid_argument("invalid max_keyframes");
    return static_cast<uint32_t>(n);
  }

public:
  GraphNode()
      : Node("clearance_graph"), graph_(capacity(), solver(), verification()) {
    map_ = setting<std::string>("map_frame", "clearance_map");
    odom_ = setting<std::string>("odom_frame", "clearance_odom");
    for (const auto &name : {map_, odom_})
      if (name.empty() || name.front() == '/' ||
          name.find_first_of(" \n\t") != std::string::npos || map_ == odom_)
        throw std::invalid_argument(
            "use distinct, nonempty TF frame names without leading slashes");
    if (setting<bool>("publish_tf", false))
      broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    poses_ = create_publisher<PoseMsg>("~/pose", 10);
    corrections_ = create_publisher<Transform>("~/correction", 10);
    push_ = create_service<Push>(
        "~/push", [this](const Push::Request::SharedPtr r,
                         Push::Response::SharedPtr s) { process(*r, *s); });
    reset_ =
        create_service<Reset>("~/reset", [this](const Reset::Request::SharedPtr,
                                                Reset::Response::SharedPtr s) {
          graph_.reset();
          s->success = true;
          s->message = "ready for keyframe 0";
        });
    RCLCPP_INFO(get_logger(), "Ready for %s keyframes. %s -> %s TF %s",
                odom_.c_str(), map_.c_str(), odom_.c_str(),
                broadcaster_ ? "on" : "off");
  }

private:
  void process(const Push::Request &r, Push::Response &s) {
    aerial::Output out;
    try {
      if (r.header.frame_id != odom_)
        throw std::invalid_argument("unexpected odometry frame");
      out = graph_.push(decode(r));
    } catch (const std::exception &ex) {
      s.success = false;
      s.reason = ex.what();
      return;
    }
    s.success = true;
    s.decision = static_cast<uint8_t>(out.decision);
    s.xy_peer = out.xy_peer;
    s.z_peer = out.z_peer;
    s.loop_count = out.loops;
    s.step_m = out.step_m;
    s.step_rad = out.step_rad;
    s.pose.header.stamp = r.header.stamp;
    s.pose.header.frame_id = map_;
    s.correction.header = s.pose.header;
    s.correction.child_frame_id = odom_;
    encode(out.pose, s.pose.pose.position, s.pose.pose.orientation);
    encode(out.correction, s.correction.transform.translation,
           s.correction.transform.rotation);
    poses_->publish(s.pose);
    corrections_->publish(s.correction);
    if (broadcaster_)
      broadcaster_->sendTransform(s.correction);
  }

  aerial::Backend graph_;
  std::string map_, odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<PoseMsg>::SharedPtr poses_;
  rclcpp::Publisher<Transform>::SharedPtr corrections_;
  rclcpp::Service<Push>::SharedPtr push_;
  rclcpp::Service<Reset>::SharedPtr reset_;
};
} // namespace

int main(int argc, char **argv) {
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism, 1);
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<GraphNode>());
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(rclcpp::get_logger("clearance_graph"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
