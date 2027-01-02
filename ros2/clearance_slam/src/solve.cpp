#include "backend.hpp"
#include "switch_factor.hpp"
#include <Eigen/Cholesky>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

namespace aerial {
namespace {
void addState(gtsam::NonlinearFactorGraph &graph, gtsam::Values &initial,
              const std::vector<Node> &nodes, size_t j, const Pose &seed) {
  using namespace gtsam;
  const auto &node = nodes[j];
  initial.insert(j, seed);
  if (!j) {
    graph.addPrior(j, node.odom, noiseModel::Isotropic::Sigma(4, 1e-6));
    return;
  }
  Pose sigma(.06, .06, .058, node.yaw_sigma);
  graph.emplace_shared<clearance::YawFactor>(
      j - 1, j, relative(nodes[j - 1].odom, node.odom),
      noiseModel::Diagonal::Sigmas(sigma));
}

void addSwitch(gtsam::NonlinearFactorGraph &graph, gtsam::Values &initial,
               const Edge &e, gtsam::Key key) {
  using namespace gtsam;
  initial.insert(key, 1.);
  graph.addPrior(key, 1., noiseModel::Isotropic::Sigma(1, .25));
  const Pose scale(.045, .045, .05, .035);
  Eigen::LLT<Matrix> llt(e.weight);
  if (llt.info() != Eigen::Success)
    throw std::runtime_error("invalid loop weight");
  Matrix upper = llt.matrixU();
  upper = upper * scale.cwiseInverse().asDiagonal();
  graph.emplace_shared<clearance::SwitchFactor>(
      e.i, e.j, key, e.measurement,
      noiseModel::Gaussian::SqrtInformation(upper, false));
}
} // namespace

// Rebuild only on insertion. Keep the factor ordering of slam/gtsam/main.cpp.
Pose solve(const std::vector<Node> &nodes, const std::vector<Edge> &edges) {
  using namespace gtsam;
  NonlinearFactorGraph graph;
  Values initial;
  size_t k = 0;
  for (size_t j = 0; j < nodes.size(); ++j) {
    const auto &node = nodes[j];
    addState(graph, initial, nodes, j, node.odom);
    if (k == edges.size() || edges[k].j != j)
      continue;
    const Edge &e = edges[k];
    Key key = nodes.size() + k++;
    addSwitch(graph, initial, e, key);
  }
  if (k != edges.size())
    throw std::logic_error("unconsumed loop");
  LevenbergMarquardtParams params;
  params.setLinearSolverType("MULTIFRONTAL_QR");
  return LevenbergMarquardtOptimizer(graph, initial, params)
      .optimize()
      .at<Pose>(nodes.size() - 1);
}

struct Incremental::State {
  static gtsam::ISAM2Params parameters() {
    gtsam::ISAM2Params p;
    p.relinearizeSkip = 1;
    p.relinearizeThreshold = 0.001;
    p.factorization = gtsam::ISAM2Params::QR;
    return p;
  }
  gtsam::ISAM2 tree{parameters()};
  size_t count = 0, switches = 0;
};

Incremental::Incremental() = default;
Incremental::~Incremental() = default;
void Incremental::clear() { state_.reset(); }

Pose Incremental::update(const std::vector<Node> &nodes,
                         const std::vector<Edge> &edges) {
  if (!state_)
    state_ = std::make_unique<State>();
  auto &s = *state_;
  // Normally one iteration. After rollback reconstruct the committed prefix
  // at its original release times before processing the retried frame.
  while (s.count < nodes.size()) {
    const size_t j = s.count;
    gtsam::NonlinearFactorGraph added;
    gtsam::Values initial;
    Pose seed = nodes[j].odom;
    if (j)
      seed = compose(s.tree.calculateEstimate<Pose>(j - 1),
                     relative(nodes[j - 1].odom, seed));
    addState(added, initial, nodes, j, seed);
    const bool loop =
        s.switches < edges.size() && edges[s.switches].release == j;
    if (loop) {
      // Graph size changes every frame. Switch keys must never alias pose keys.
      addSwitch(added, initial, edges[s.switches],
                gtsam::Symbol('s', s.switches));
      ++s.switches;
    }
    s.tree.update(added, initial);
    if (loop) {
      s.tree.update();
      s.tree.update();
    }
    ++s.count;
  }
  if (s.switches != edges.size() || s.count != nodes.size() || nodes.empty())
    throw std::logic_error("invalid incremental graph prefix");
  return s.tree.calculateEstimate<Pose>(s.count - 1);
}
} // namespace aerial
