#include "backend.hpp"
#include "switch_factor.hpp"
#include <Eigen/Cholesky>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

namespace aerial {
// Rebuild only on insertion. Keep the factor ordering of slam/gtsam/main.cpp.
Pose solve(const std::vector<Node> &nodes, const std::vector<Edge> &edges) {
  using namespace gtsam;
  NonlinearFactorGraph graph;
  Values initial;
  size_t k = 0;
  for (size_t j = 0; j < nodes.size(); ++j) {
    const auto &node = nodes[j];
    initial.insert(j, node.odom);
    if (!j) {
      graph.addPrior(j, node.odom, noiseModel::Isotropic::Sigma(4, 1e-6));
      continue;
    }
    Pose sigma(.06, .06, .058, node.yaw_sigma);
    graph.emplace_shared<clearance::YawFactor>(
        j - 1, j, relative(nodes[j - 1].odom, node.odom),
        noiseModel::Diagonal::Sigmas(sigma));
    if (k == edges.size() || edges[k].j != j)
      continue;
    const Edge &e = edges[k];
    Key key = nodes.size() + k++;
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
  if (k != edges.size())
    throw std::logic_error("unconsumed loop");
  LevenbergMarquardtParams params;
  params.setLinearSolverType("MULTIFRONTAL_QR");
  return LevenbergMarquardtOptimizer(graph, initial, params)
      .optimize()
      .at<Pose>(nodes.size() - 1);
}
} // namespace aerial
