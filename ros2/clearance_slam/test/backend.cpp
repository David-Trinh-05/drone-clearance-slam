#include "backend.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace aerial;
namespace {
void expect(bool ok, const char *why) {
  if (!ok)
    throw std::runtime_error(why);
}
Frame frame(uint32_t k) {
  return {k, k * 1000000000LL, Pose::Zero(), .0013, std::nullopt};
}
Frame loop(uint32_t k, double gap = 0., bool horizontal = false) {
  auto f = frame(k);
  Pose z = Pose::Zero();
  z[horizontal ? 0 : 2] = .25;
  f.candidate =
      Candidate{k - 62, k - 2, z, Matrix::Identity() * .7, z[2] + gap, .04, .02,
                60,     10,    6};
  return f;
}
void invalid(Backend &g, const Frame &f) {
  try {
    g.push(f);
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("bad request committed");
}

void validate_retry() {
  Backend g(4);
  invalid(g, frame(1));
  g.push(frame(0));
  invalid(g, frame(0));
  auto f = frame(1);
  f.odom.x() = std::numeric_limits<double>::quiet_NaN();
  invalid(g, f);
  f = frame(1);
  f.stamp_ns = 0;
  invalid(g, f);
  f = frame(1);
  f.yaw_sigma = 0;
  invalid(g, f);
  g.push(frame(1));
  g.push(frame(2));
  auto broken = loop(62);
  broken.index = 3;
  invalid(g, broken);
  broken.candidate->query = 1;
  broken.candidate->information(0, 1) = .5;
  invalid(g, broken);
  broken.candidate->information = -Matrix::Identity();
  invalid(g, broken);
  broken.candidate->information = Matrix::Identity();
  broken.candidate->runner = 61;
  invalid(g, broken);
  g.push(frame(3));
  bool limited = false;
  try {
    g.push(frame(4));
  } catch (const std::length_error &) {
    limited = true;
  }
  expect(limited, "capacity ignored");
  g.reset();
  expect(g.push(frame(0)).loops == 0, "reset");
}

Output pair(double gap, bool xy = false, bool weak = false,
            bool expired = false) {
  Backend g;
  for (uint32_t k = 0; k < 62; k++)
    g.push(frame(k));
  auto first = loop(62, .5, xy);
  expect(g.push(first).decision == Decision::Rejected, "early loop");
  g.push(frame(63));
  auto f = loop(64, gap, xy);
  if (weak)
    f.candidate->support = 29;
  if (expired)
    f.stamp_ns += 11000000000LL;
  return g.push(f);
}
void admissions() {
  auto result = pair(.13);
  expect(result.z_peer == 60 && result.decision == Decision::Vertical &&
             result.loops == 1,
         "inclusive cap");
  expect(result.step_m > 0 && result.step_m <= .05000001,
         "bounded translation");
  expect(pair(.130001).decision == Decision::Rejected, "large gap");
  expect(pair(.01, false, true).decision == Decision::Rejected, "weak vote");
  expect(pair(.1, false, false, true).z_peer == -1, "expired support");
  expect(pair(.5, true, true).decision == Decision::Horizontal,
         "horizontal branch");
}

void transform(Solver mode) {
  Pose a(2, -1, 4, 3.14), b(-3, 5, .5, -3.14);
  expect((compose(a, relative(a, b)) - b).norm() < 1e-10, "yaw wrap");
  Backend g(72, mode);
  for (uint32_t k = 0; k < 72; k++) {
    auto f = (k == 62 || k == 64) ? loop(k, 0, true) : frame(k);
    if (f.candidate)
      f.candidate->relative[3] = .045;
    f.odom = k < 65 ? a : b;
    f.yaw_sigma = .02;
    auto r = g.push(f);
    expect((compose(r.correction, f.odom) - r.pose).norm() < 1e-9,
           "correction frame");
    expect(r.step_rad <= .25 * std::acos(-1) / 180 + 1e-12 &&
               r.step_m <= .05 + 1e-12,
           "step limit");
    if (k == 64)
      expect(r.step_rad > .004, "yaw correction not active");
    if (k == 65)
      expect(r.step_m > 0 && r.loops == 1, "target must persist");
  }
  g.reset();
  auto r = g.push(frame(0));
  expect(r.pose.isZero() && r.loops == 0,
         "reset didn't clear pending correction");
}
void incremental() {
  Backend graph(100, Solver::Isam2);
  std::vector<Pose> first;
  for (int pass = 0; pass < 2; ++pass) {
    unsigned count = 0;
    for (uint32_t k = 0; k < 100; ++k) {
      Frame f = (k >= 62 && k % 2 == 0) ? loop(k) : frame(k);
      if (k == 66) {
        auto wrong = f;
        wrong.candidate->query = k;
        invalid(graph, wrong);
      }
      const auto r = graph.push(f);
      if (k >= 64 && k % 2 == 0)
        ++count;
      expect(r.loops == count, "lost switch or duplicate commit");
      if (!pass)
        first.push_back(r.pose);
      else
        expect((first[k] - r.pose).norm() < 1e-10, "reset retained old tree");
    }
    graph.reset();
  }
  // Rebuild after dropping derived state, including two delayed edges.
  Incremental cache;
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  Pose fit;
  for (uint32_t k = 0; k < 20; ++k) {
    nodes.push_back({k * 1000000000LL, Pose::Zero(), .001});
    if (k == 5 || k == 10)
      edges.push_back({0, k - 2, Pose(.1, 0, 0, 0), Matrix::Identity()});
    fit = cache.update(nodes, edges);
  }
  expect(fit.x() > .01, "incremental factors had no effect");
  cache.clear();
  expect((cache.update(nodes, edges) - fit).norm() < 1e-10,
         "prefix recovery changed pose");
}
} // namespace

int main() try {
  validate_retry();
  admissions();
  transform(Solver::Batch);
  transform(Solver::Isam2);
  incremental();
  std::cout << "Backend invariants passed\n";
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
