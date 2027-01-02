#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace aerial {
using Pose = Eigen::Vector4d;
using Matrix = Eigen::Matrix4d;
struct Candidate {
  uint32_t anchor, query;
  Pose relative;
  Matrix information;
  double height, mad, jackknife;
  uint32_t support, runner, sectors;
};
struct Frame {
  uint32_t index;
  int64_t stamp_ns;
  Pose odom;
  double yaw_sigma;
  std::optional<Candidate> candidate;
};
enum class Decision { None, Rejected, Horizontal, Vertical };
struct Output {
  Pose pose, correction;
  Decision decision = Decision::None;
  int xy_peer = -1, z_peer = -1;
  uint32_t loops = 0;
  double step_m = 0, step_rad = 0;
};
struct Node {
  int64_t stamp;
  Pose odom;
  double yaw_sigma;
};
struct Proposal {
  uint32_t i, j, release;
  Pose delta;
  bool xy, z;
};
struct Edge {
  uint32_t i, j, release;
  Pose measurement;
  Matrix weight;
};
Pose relative(const Pose &a, const Pose &b);
Pose compose(const Pose &a, const Pose &b);
Pose solve(const std::vector<Node> &nodes, const std::vector<Edge> &edges);

enum class Verification { Fixed, Past, Strict, Adaptive };
enum class Solver { Batch, Isam2 };

class Incremental {
  struct State;
  std::unique_ptr<State> state_;

public:
  Incremental();
  ~Incremental();
  Pose update(const std::vector<Node> &nodes, const std::vector<Edge> &edges);
  void clear();
};

class Backend {
public:
  explicit Backend(uint32_t limit = 2000, Solver solver = Solver::Batch,
                   Verification verification = Verification::Fixed);
  Output push(const Frame &frame);
  void reset();

private:
  uint32_t limit_;
  Solver solver_;
  Verification verification_;
  Incremental incremental_;
  std::vector<Node> nodes_;
  std::vector<Proposal> history_;
  std::optional<uint32_t> last_query_;
  std::vector<Edge> edges_;
  std::optional<Pose> target_;
  Pose emitted_ = Pose::Zero();
};
} // namespace aerial
