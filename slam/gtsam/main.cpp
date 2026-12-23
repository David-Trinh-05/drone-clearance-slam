#include "switch_factor.hpp"
#include <chrono>
#include <ctime>
#include <fstream>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <tbb/global_control.h>

namespace {
using namespace gtsam;
using namespace clearance;
using Clock = std::chrono::steady_clock;

void require(bool value, const char *message) {
  if (!value)
    throw std::runtime_error(message);
}
void check() {
  YawFactor factor(0, 1, State(.3, .4, -.5, .05), noiseModel::Unit::Create(4));
  SwitchFactor gated(0, 1, 2, State(.3, .4, -.5, .05),
                     noiseModel::Unit::Create(4));
  auto dcs = noiseModel::mEstimator::DCS::Create(16.);
  require(dcs->weight(4.) == 1. && std::abs(dcs->weight(8.) - .16) < 1e-12,
          "unexpected DCS weight");
  for (double yaw : {0., -2.7, 3.13}) {
    State a(.5, -1, .6, yaw), b(2., 3., 4., -3.1);
    Matrix ja, jb;
    const auto r = factor.evaluateError(a, b, ja, jb);
    for (double s : {0., .35, 1.}) {
      Matrix a1, b1, ds;
      const auto value = gated.evaluateError(a, b, s, a1, b1, ds);
      const Vector numerical = (gated.evaluateError(a, b, s + 1e-6) -
                                gated.evaluateError(a, b, s - 1e-6)) /
                               2e-6;
      require((value - s * r).norm() < 1e-10 &&
                  (ds - numerical).norm() < 1e-8 &&
                  (a1 - s * ja).norm() < 1e-10 && (b1 - s * jb).norm() < 1e-10,
              "switch residual or Jacobian mismatch");
    }
    require(yaw != 3.13 || std::abs(r[3]) < .01, "yaw wrap failed");
    for (int k = 0; k < 4; k++) {
      State d = State::Zero();
      d[k] = 1e-6;
      const Vector ca =
          (factor.evaluateError(a + d, b) - factor.evaluateError(a - d, b)) /
          2e-6;
      const Vector cb =
          (factor.evaluateError(a, b + d) - factor.evaluateError(a, b - d)) /
          2e-6;
      require((ca - ja.col(k)).norm() < 1e-8 && (cb - jb.col(k)).norm() < 1e-8,
              "Jacobian mismatch");
    }
  }
}

Vector read(int count) {
  Vector x(count);
  for (auto &v : x)
    require(bool(std::cin >> v) && std::isfinite(v), "invalid scalar");
  return x;
}
Pose3 pose(const Vector &v) {
  require(std::abs(v.tail(4).norm() - 1) < 1e-6, "non-unit quaternion");
  return Pose3(Rot3::Quaternion(v[6], v[3], v[4], v[5]), v.head<3>());
}
SharedNoiseModel model(const Vector &sigma, const std::string &loss) {
  require(sigma.minCoeff() > 0, "nonpositive standard deviation");
  auto base = noiseModel::Diagonal::Sigmas(sigma);
  if (loss == "dcs")
    return noiseModel::Robust::Create(noiseModel::mEstimator::DCS::Create(16.),
                                      base);
  if (loss == "cauchy")
    return noiseModel::Robust::Create(noiseModel::mEstimator::Cauchy::Create(4),
                                      base);
  if (loss == "huber")
    return noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(4),
                                      base);
  require(loss == "gaussian", "unknown kernel");
  return base;
}

struct Step {
  Values seed;
  NonlinearFactorGraph factors;
};

// Upper triangle in row order. The factor cost is ||R e||².
SharedNoiseModel loopInformation() {
  Matrix4 r = Matrix4::Zero();
  const Vector packed = read(10);
  int index = 0;
  for (int row = 0; row < 4; ++row)
    for (int col = row; col < 4; ++col)
      r(row, col) = packed[index++];
  require(r.diagonal().minCoeff() > 0, "invalid information factor");
  return noiseModel::Gaussian::SqrtInformation(r, false);
}

std::vector<Step> parse(bool full, bool directional, const std::string &loss) {
  int n, m;
  require(bool(std::cin >> n >> m) && n >= 2 && n <= 100000 && m >= n - 1 &&
              m <= 1000000,
          "invalid graph size");
  std::vector<Step> steps(n);
  const int width = full ? 7 : 4;
  for (int i = 0; i < n; i++) {
    Vector v = read(width);
    if (full)
      steps[i].seed.insert(i, pose(v));
    else
      steps[i].seed.insert(i, State(v));
    if (i == 0) {
      auto prior = noiseModel::Isotropic::Sigma(full ? 6 : 4, 1e-6);
      if (full)
        steps[0].factors.addPrior(0, pose(v), prior);
      else
        steps[0].factors.addPrior(0, State(v), prior);
    }
  }
  std::vector<bool> chain(n);
  size_t switch_count = 0;
  for (int e = 0; e < m; e++) {
    int i, j, loop;
    require(bool(std::cin >> i >> j >> loop) && i >= 0 && i < j && j < n &&
                (loop == 0 || loop == 1),
            "invalid edge");
    if (!loop) {
      require(i + 1 == j && !chain[j], "invalid chain");
      chain[j] = true;
    }
    Vector z = read(width);
    auto noise = (loop && directional)
                     ? loopInformation()
                     : model(read(full ? 6 : 4),
                             loop && loss != "switch" ? loss : "gaussian");
    if (loop && loss == "switch") {
      const Key key = n + switch_count++;
      steps[j].seed.insert(key, 1.);
      steps[j].factors.addPrior(key, 1., noiseModel::Isotropic::Sigma(1, .25));
      steps[j].factors.emplace_shared<SwitchFactor>(i, j, key, State(z), noise);
      continue;
    }
    if (full)
      steps[j].factors.emplace_shared<BetweenFactor<Pose3>>(i, j, pose(z),
                                                            noise);
    else
      steps[j].factors.emplace_shared<YawFactor>(i, j, State(z), noise);
  }
  std::string extra;
  require(!(std::cin >> extra) && std::all_of(chain.begin() + 1, chain.end(),
                                              [](bool b) { return b; }),
          "trailing data or missing odometry");
  return steps;
}

Values solve(const std::vector<Step> &steps, bool incremental, bool qr) {
  if (incremental) {
    ISAM2Params p;
    p.relinearizeSkip = 1;
    p.relinearizeThreshold = 0.001;
    ISAM2 smoother(p);
    for (const auto &step : steps) {
      smoother.update(step.factors, step.seed);
      if (step.factors.size() > 1) {
        for (int k = 0; k < 4; ++k)
          smoother.update();
      }
    }
    return smoother.calculateEstimate();
  }
  NonlinearFactorGraph graph;
  Values initial;
  for (const auto &step : steps) {
    graph.push_back(step.factors);
    initial.insert(step.seed);
  }
  LevenbergMarquardtParams params;
  // The default factorization can stall on a single scalar switch.
  if (qr)
    params.setLinearSolverType("MULTIFRONTAL_QR");
  return LevenbergMarquardtOptimizer(graph, initial, params).optimize();
}

long peak_kib() {
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line))
    if (line.rfind("VmHWM:", 0) == 0)
      return std::stol(line.substr(6));
  return -1;
}
} // namespace

int main(int argc, char **argv) try {
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism, 1);
  if (argc == 2 && std::string(argv[1]) == "check") {
    check();
    return 0;
  }
  require(argc == 5,
          "usage: clearance_graph yaw|yaw-info|se3 batch|batch-qr|isam2 "
          "gaussian|cauchy|huber|dcs|switch repeats");
  const std::string mode = argv[1], method = argv[2], loss = argv[3];
  const int repeats = std::stoi(argv[4]);
  require(
      (mode == "yaw" || mode == "yaw-info" || mode == "se3") &&
          (method == "batch" || method == "batch-qr" || method == "isam2") &&
          repeats >= 1 && repeats <= 1000,
      "invalid settings");
  const bool full = mode == "se3";
  require(loss == "gaussian" || loss == "cauchy" || loss == "huber" ||
              loss == "dcs" || (loss == "switch" && !full && method != "isam2"),
          "unknown kernel or unsupported switch mode");
  const bool directional = mode == "yaw-info";
  require(!directional || loss == "switch", "yaw-info requires switches");
  const auto steps = parse(full, directional, loss);
  std::cout << std::setprecision(17);
  for (int k = 0; k < repeats; k++) {
    const auto start = Clock::now();
    const auto cpu = std::clock();
    const Values output = solve(steps, method == "isam2",
                                method == "batch-qr" || loss == "switch");
    double cpu_ms = 1000. * (std::clock() - cpu) / CLOCKS_PER_SEC;
    double ms =
        std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    std::cout << ms << " " << cpu_ms << " " << peak_kib() << "\n";
    if (k == repeats - 1)
      for (size_t i = 0; i < steps.size(); i++) {
        if (full) {
          const auto p = output.at<Pose3>(i);
          std::cout << p.translation().transpose() << " "
                    << p.rotation().toQuaternion().coeffs().transpose() << "\n";
        } else {
          auto v = output.at<State>(i);
          v[3] = wrap(v[3]);
          std::cout << v.transpose() << "\n";
        }
      }
    if (k == repeats - 1 && loss == "switch")
      for (size_t i = steps.size(); i < output.size(); ++i)
        std::cout << output.at<double>(i) << "\n";
  }
  return 0;
} catch (const std::exception &ex) {
  std::cerr << ex.what() << "\n";
  return 1;
}
