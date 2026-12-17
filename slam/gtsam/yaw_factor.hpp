#pragma once
#include <cmath>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace clearance {
using State = gtsam::Vector4;

inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// World xyz and yaw, with increments expressed in the world frame.
class YawFactor final : public gtsam::NoiseModelFactor2<State, State> {
  State measured_;

public:
  YawFactor(gtsam::Key a, gtsam::Key b, const State &z,
            const gtsam::SharedNoiseModel &noise)
      : NoiseModelFactorN(noise, a, b), measured_(z) {}

  gtsam::Vector evaluateError(
      const State &a, const State &b,
      boost::optional<gtsam::Matrix &> ha = boost::none,
      boost::optional<gtsam::Matrix &> hb = boost::none) const override {
    const double c = std::cos(a[3]), s = std::sin(a[3]);
    gtsam::Matrix4 inverse = gtsam::Matrix4::Identity();
    inverse.topLeftCorner<2, 2>() << c, s, -s, c;
    const State prediction = inverse * (b - a);
    if (ha) {
      *ha = -inverse;
      (*ha)(0, 3) = prediction[1];
      (*ha)(1, 3) = -prediction[0];
    }
    if (hb)
      *hb = inverse;
    State e = prediction - measured_;
    e[3] = wrap(e[3]);
    return e;
  }
};
} // namespace clearance
