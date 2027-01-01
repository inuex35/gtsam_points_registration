// SPDX-License-Identifier: MIT
#include "vendor/smart_geometry_factor.hpp"
#include <iostream>
#include <stdexcept>

using namespace gtsam;

#if SMART_DIM == 2
using Pose = Pose2;
#else
using Pose = Pose3;
#endif
using Smart = gtsam_points::SmartGeometryFactor<Pose>;
using Tangent = Pose::TangentVector;

void check(const Smart::shared_ptr& factor) {
  constexpr int d = Smart::DoF;
  constexpr int n = 2 * d;
  const Key keys[] = {9, 3};
  for (int i = 0; i < 16; ++i) {
    Smart::Point p;
    for (int j = 0; j < Smart::Dim; ++j) p[j] = std::sin((j + 1.1) * i) / (j + 1);
    factor->add(p, keys[i % 2]);
  }
  if (factor->numPoints() != 16 || factor->keys() != KeyVector{9, 3}) throw std::runtime_error("observation grouping");
  const Pose second = Pose::Expmap(Tangent::LinSpaced(d, -0.15, 0.25));
  auto values = [&](const Vector& dx) {
    Values x;
    x.insert(keys[0], Pose::Expmap(dx.head(d)));
    x.insert(keys[1], second.compose(Pose::Expmap(dx.tail(d))));
    return x;
  };
  const Vector zero = Vector::Zero(n);
  const Matrix H = factor->linearize(values(zero))->augmentedInformation();
  auto cost = [&](const Vector& dx) { return factor->error(values(dx)); };
  if (!H.allFinite() || std::abs(H(n, n) - 2 * cost(zero)) > 1e-12) throw std::runtime_error("constant");
  // GTSAM stores -gradient in the last column. Probe all within-pose and cross-pose entries.
  const double h = 1e-4;
  for (int i = 0; i < n; ++i) {
    const Vector a = h * Vector::Unit(n, i);
    if (std::abs((cost(a) - cost(-a)) / (2 * h) + H(i, n)) > 1e-6) throw std::runtime_error("gradient");
    for (int j = i; j < n; ++j) {
      const Vector b = h * Vector::Unit(n, j);
      const double numerical = (cost(a + b) - cost(a - b) - cost(-a + b) + cost(-a - b)) / (4 * h * h);
      if (std::abs(numerical - H(i, j)) > 1e-5) throw std::runtime_error("Hessian");
    }
  }
  auto projected = Smart(factor->weights());
  for (int i = 0; i < 8; ++i) projected.add(Smart::Point::Zero(), keys[i % 2]);
  const Matrix flat = projected.linearize(values(zero))->augmentedInformation();
  if (!flat.allFinite()) throw std::runtime_error("repeated eigenvalues");
  if (!factor->equals(*factor->clone())) throw std::runtime_error("clone");
}

int main() {
#if SMART_DIM == 2
  check(Smart::Line2D(2.5, false));
#else
  check(Smart::Plane(2.5, false));
  check(Smart::Edge(2.5, false));
  check(Smart::PointClusterFactor(2.5, false));
#endif
  std::cout << "SmartGeometryFactor " << SMART_DIM << "D passed\n";
}
