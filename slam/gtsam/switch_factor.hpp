#pragma once
#include "yaw_factor.hpp"

namespace clearance {
// Linear switch, one scalar per loop. Its independent prior pulls it to 1.
class SwitchFactor final
    : public gtsam::NoiseModelFactor3<State, State, double> {
  YawFactor edge_;

public:
  SwitchFactor(gtsam::Key a, gtsam::Key b, gtsam::Key key, const State &z,
               const gtsam::SharedNoiseModel &noise)
      : NoiseModelFactorN(noise, a, b, key), edge_(a, b, z, noise) {}

  gtsam::Vector evaluateError(
      const State &a, const State &b, const double &s,
      boost::optional<gtsam::Matrix &> ha = boost::none,
      boost::optional<gtsam::Matrix &> hb = boost::none,
      boost::optional<gtsam::Matrix &> hs = boost::none) const override {
    const auto r = edge_.evaluateError(a, b, ha, hb);
    if (ha)
      *ha *= s;
    if (hb)
      *hb *= s;
    if (hs)
      *hs = r;
    return s * r;
  }
};
} // namespace clearance
