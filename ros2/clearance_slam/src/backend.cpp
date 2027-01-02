#include "backend.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace aerial {
namespace {
constexpr int64_t second = 1000000000LL;
constexpr double degree = 0.017453292519943295;
constexpr double eps = 1e-12;
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
Pose rotate(Pose p, double yaw) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double x = c * p.x() - s * p.y();
  p.y() = s * p.x() + c * p.y();
  p.x() = x;
  return p;
}
void check_pose(const Pose &p) {
  if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 1e6)
    throw std::invalid_argument("invalid pose");
}
void validate(const Candidate &c, uint32_t index, Verification mode) {
  if (c.query > index || c.anchor >= c.query)
    throw std::invalid_argument("invalid loop endpoints");
  const auto delay = index - c.query;
  const bool allowed =
      (mode == Verification::Fixed && delay == 2) ||
      (mode == Verification::Strict && delay == 1) ||
      (mode == Verification::Past && delay == 0) ||
      (mode == Verification::Adaptive && (delay == 1 || delay == 2));
  if (!allowed)
    throw std::invalid_argument("invalid loop release index");
  check_pose(c.relative);
  const auto &w = c.information;
  if (!w.allFinite() || !w.isApprox(w.transpose(), 1e-10) ||
      Eigen::LLT<Matrix>(w - 1e-8 * Matrix::Identity()).info() !=
          Eigen::Success ||
      Eigen::LLT<Matrix>(1.000001 * Matrix::Identity() - w).info() !=
          Eigen::Success)
    throw std::invalid_argument(
        "expected symmetric normalized positive loop information");
  if (!(std::abs(c.height) <= 1e6 && c.mad >= 0 && c.mad <= 1e6 &&
        c.jackknife >= 0 && c.jackknife <= 1e6) ||
      c.runner > c.support || c.sectors > 8 || c.sectors > c.support ||
      (c.sectors == 0) != (c.support == 0))
    throw std::invalid_argument("invalid reserved height statistics");
}

// Match the two independent support histories from bounded.py and
// observability.py.
Proposal match(const Candidate &c, const std::vector<Node> &nodes,
               const std::vector<Proposal> &history, Output &out) {
  auto i = c.anchor, j = c.query;
  Pose d = compose(nodes[i].odom, c.relative) - nodes[j].odom;
  d[3] = wrap(d[3]);
  auto age = nodes[j].stamp - nodes[i].stamp;
  const bool valid =
      d.head<3>().norm() <= 2 + eps && std::abs(d[3]) <= 5 * degree + eps;
  Proposal p{i,
             j,
             static_cast<uint32_t>(nodes.size() - 1),
             d,
             valid && age >= 20 * second && d.head<2>().norm() >= .15 - eps,
             valid && age >= 60 * second && std::abs(d.z()) >= .15 - eps &&
                 c.information(2, 2) >= .5};
  for (auto it = history.rbegin(); it != history.rend(); ++it) {
    const auto &q = *it;
    if (nodes.back().stamp - nodes[q.release].stamp > 12 * second)
      break;
    if (i == q.j || std::abs(nodes[i].stamp - nodes[q.i].stamp) < 2 * second ||
        nodes[j].stamp - nodes[q.j].stamp < 2 * second)
      continue;
    Pose delta = d - q.delta;
    const double dist = delta.head<3>().norm();
    if (dist > .20 + eps || std::abs(wrap(delta[3])) > 2 * degree + eps)
      continue;
    if (out.xy_peer < 0 && p.xy && q.xy && dist <= .12 + eps)
      out.xy_peer = q.j;
    if (out.z_peer < 0 && p.z && q.z && std::abs(delta.z()) <= .08 + eps)
      out.z_peer = q.j;
  }
  return p;
}

double square(double x) { return x * x; }
// P5.14 changes only additional vertical edges. The two estimates share a
// sensor.
bool blend(const Candidate &c, Edge &edge) {
  if (c.support < 30 || c.support < 1.25 * c.runner)
    return false;
  const double v = square(.02) + square(1.4826 * c.mad) + square(c.jackknife) +
                   square(.05 * c.runner / c.support) + square(.04 / c.sectors);
  const double u = square(.05) / c.information(2, 2);
  const double gap = c.height - c.relative.z();
  if (std::abs(gap) > std::min(.13, 2 * std::sqrt(u + v)) + eps)
    return false;
  const double share = u / (u + v);
  edge.measurement.z() += share * gap;
  const double variance =
      (1 - share) * u + share * v + share * (1 - share) * square(gap);
  const double root = std::sqrt(std::min(1., u / variance));
  edge.weight.row(2) *= root;
  edge.weight.col(2) *= root;
  return true;
}
} // namespace

Pose relative(const Pose &a, const Pose &b) {
  Pose p = rotate(b - a, -a[3]);
  p[3] = wrap(p[3]);
  return p;
}
Pose compose(const Pose &a, const Pose &b) {
  Pose p = a + rotate(b, a[3]);
  p[3] = wrap(p[3]);
  return p;
}

Backend::Backend(uint32_t limit, Solver solver, Verification verification)
    : limit_(limit), solver_(solver), verification_(verification) {
  if (!limit || limit > 100000)
    throw std::invalid_argument("max_keyframes must be in [1,100000]");
  nodes_.reserve(limit);
  edges_.reserve(limit);
  history_.reserve(limit);
}
void Backend::reset() {
  incremental_.clear();
  nodes_.clear();
  history_.clear();
  last_query_.reset();
  edges_.clear();
  target_.reset();
  emitted_.setZero();
}

Output Backend::push(const Frame &f) {
  if (nodes_.size() == limit_)
    throw std::length_error("keyframe capacity reached");
  if (f.index != nodes_.size() || f.stamp_ns < 0 ||
      (f.index && f.stamp_ns <= nodes_.back().stamp))
    throw std::invalid_argument(
        "expected contiguous index and increasing stamp");
  if (f.index && !(f.yaw_sigma >= 1e-8 && f.yaw_sigma <= 3.142))
    throw std::invalid_argument("invalid yaw sigma");
  check_pose(f.odom);
  if (f.candidate) {
    validate(*f.candidate, f.index, verification_);
    if (last_query_ && f.candidate->query <= *last_query_)
      throw std::invalid_argument("duplicate or reordered loop query");
  }

  Output out;
  out.pose = f.odom;
  auto target = target_;
  if (target) {
    const Pose motion = relative(nodes_.back().odom, f.odom);
    out.pose = compose(emitted_, motion);
    target = compose(*target, motion);
  }
  // A failed solve must leave the same index available for a corrected request.
  const auto old_edges = edges_.size();
  nodes_.push_back({f.stamp_ns, f.odom, f.yaw_sigma});
  std::optional<Proposal> proposal;
  try {
    if (f.candidate) {
      const Candidate &c = *f.candidate;
      proposal = match(c, nodes_, history_, out);
      Edge edge{c.anchor, c.query, f.index, c.relative, c.information};
      if (out.xy_peer >= 0)
        out.decision = Decision::Horizontal;
      else if (out.z_peer >= 0 && blend(c, edge))
        out.decision = Decision::Vertical;
      else
        out.decision = Decision::Rejected;
      if (out.decision != Decision::Rejected)
        edges_.push_back(edge);
    }
    const bool inserted = edges_.size() != old_edges;
    if (solver_ == Solver::Isam2) {
      const Pose estimate = incremental_.update(nodes_, edges_);
      check_pose(estimate);
      // Propagate the previous target between releases, exactly as in batch
      // mode.
      if (inserted)
        target = estimate;
    } else if (inserted) {
      target = solve(nodes_, edges_);
      check_pose(*target);
    }
  } catch (...) {
    // An optimizer can throw after partially updating its Bayes tree.
    incremental_.clear();
    edges_.resize(old_edges);
    nodes_.pop_back();
    throw;
  }

  if (target) {
    Pose step = *target - out.pose;
    const double distance = step.head<3>().norm();
    if (distance > .05)
      step.head<3>() *= .05 / distance;
    step[3] = std::clamp(wrap(step[3]), -.25 * degree, .25 * degree);
    out.pose += step;
    out.pose[3] = wrap(out.pose[3]);
    out.step_m = step.head<3>().norm();
    out.step_rad = std::abs(step[3]);
  }
  const double yaw = wrap(out.pose[3] - f.odom[3]);
  out.correction = out.pose - rotate(f.odom, yaw);
  out.correction[3] = yaw;
  out.loops = edges_.size();
  if (proposal)
    last_query_ = proposal->j;
  if (proposal && (proposal->xy || proposal->z))
    history_.push_back(*proposal);
  emitted_ = out.pose;
  target_ = target;
  return out;
}
} // namespace aerial
