#include "sura_localization/calibration/magnetometer_fit.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <tuple>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>

namespace sura_localization::calibration
{

namespace
{

constexpr int kSectors2d = 12;   // 30 deg each
constexpr int kOctants3d = 8;
constexpr double kOutlierSigma = 3.0;

template<int N>
using VecN = Eigen::Matrix<double, N, 1>;

template<int N>
using MatN = Eigen::Matrix<double, N, N>;

// Result of fitting an ellipse (N = 2) or ellipsoid (N = 3):
//   |transform * (p - center)| ~= radius   for every sample p.
template<int N>
struct QuadricFit
{
  bool ok{false};
  std::string message;
  VecN<N> center{VecN<N>::Zero()};
  MatN<N> transform{MatN<N>::Identity()};
  double radius{0.0};
};

// Algebraic least-squares fit of a general conic / quadric:
//   u^T M u + 2 b^T u + J = 0
// The parameters are the eigenvector of D^T D with the smallest eigenvalue
// (minimizes the algebraic error with |params| = 1). Samples are centered and
// scaled first for numerical conditioning.
template<int N>
QuadricFit<N> fit_quadric(const std::vector<VecN<N>> & points)
{
  constexpr int K = (N == 2) ? 6 : 10;
  QuadricFit<N> result;

  VecN<N> mean = VecN<N>::Zero();
  for (const auto & p : points) {
    mean += p;
  }
  mean /= static_cast<double>(points.size());

  double scale = 0.0;
  for (const auto & p : points) {
    scale += (p - mean).squaredNorm();
  }
  scale = std::sqrt(scale / static_cast<double>(points.size()));
  if (!std::isfinite(scale) || scale < 1.0e-12) {
    result.message = "the samples do not change: the vehicle was not rotated";
    return result;
  }

  Eigen::Matrix<double, K, K> scatter = Eigen::Matrix<double, K, K>::Zero();
  Eigen::Matrix<double, K, 1> row;
  for (const auto & p : points) {
    const VecN<N> u = (p - mean) / scale;
    if constexpr (N == 2) {
      row << u.x() * u.x(), u.y() * u.y(), 2.0 * u.x() * u.y(),
        2.0 * u.x(), 2.0 * u.y(), 1.0;
    } else {
      row << u.x() * u.x(), u.y() * u.y(), u.z() * u.z(),
        2.0 * u.x() * u.y(), 2.0 * u.x() * u.z(), 2.0 * u.y() * u.z(),
        2.0 * u.x(), 2.0 * u.y(), 2.0 * u.z(), 1.0;
    }
    scatter.noalias() += row * row.transpose();
  }

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, K, K>> solver(scatter);
  if (solver.info() != Eigen::Success) {
    result.message = "least-squares solver failed";
    return result;
  }
  const Eigen::Matrix<double, K, 1> v = solver.eigenvectors().col(0);

  MatN<N> M;
  VecN<N> b;
  double J = 0.0;
  if constexpr (N == 2) {
    M << v(0), v(2),
      v(2), v(1);
    b << v(3), v(4);
    J = v(5);
  } else {
    M << v(0), v(3), v(4),
      v(3), v(1), v(5),
      v(4), v(5), v(2);
    b << v(6), v(7), v(8);
    J = v(9);
  }

  if (std::abs(M.determinant()) < 1.0e-12) {
    result.message = "degenerate fit: rotate the vehicle through more orientations";
    return result;
  }

  // (u - c)^T M (u - c) = k, with c = -M^-1 b and k = c^T M c - J.
  const VecN<N> center_u = -M.inverse() * b;
  const double k = center_u.dot(M * center_u) - J;
  const MatN<N> Q = M / k;

  const Eigen::SelfAdjointEigenSolver<MatN<N>> q_solver(Q);
  const VecN<N> eigenvalues = q_solver.eigenvalues();
  if (!std::isfinite(k) || eigenvalues.minCoeff() <= 0.0) {
    result.message =
      "the samples do not form an ellipse: rotate the vehicle through more orientations";
    return result;
  }

  // Q^(1/2) maps the ellipse to the unit circle/sphere. Multiplying by the
  // geometric mean of the semi-axes keeps the original magnitude.
  const MatN<N> sqrt_q = q_solver.eigenvectors() *
    eigenvalues.cwiseSqrt().asDiagonal() *
    q_solver.eigenvectors().transpose();
  const double radius_u = std::pow(eigenvalues.prod(), -1.0 / (2.0 * N));

  // Back to sensor units: center = mean + scale * c_u. The transform is
  // scale-invariant (Q_v = Q_u / scale^2 and radius_v = radius_u * scale).
  result.ok = true;
  result.center = mean + scale * center_u;
  result.transform = radius_u * sqrt_q;
  result.radius = radius_u * scale;
  return result;
}

// Fits, removes samples whose corrected norm is far from the rest (spikes from
// thrusters, nearby metal) and fits again.
template<int N>
QuadricFit<N> robust_fit(std::vector<VecN<N>> & points, int & outliers_removed)
{
  outliers_removed = 0;
  auto fit = fit_quadric<N>(points);
  if (!fit.ok) {
    return fit;
  }

  std::vector<double> norms;
  norms.reserve(points.size());
  double mean = 0.0;
  for (const auto & p : points) {
    norms.push_back((fit.transform * (p - fit.center)).norm());
    mean += norms.back();
  }
  mean /= static_cast<double>(norms.size());
  double variance = 0.0;
  for (const double n : norms) {
    variance += (n - mean) * (n - mean);
  }
  const double sigma = std::sqrt(variance / static_cast<double>(norms.size()));

  std::vector<VecN<N>> inliers;
  inliers.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::abs(norms[i] - mean) <= kOutlierSigma * sigma) {
      inliers.push_back(points[i]);
    }
  }

  outliers_removed = static_cast<int>(points.size() - inliers.size());
  if (outliers_removed == 0 || inliers.size() < points.size() / 2) {
    return fit;
  }

  points.swap(inliers);
  return fit_quadric<N>(points);
}

int sector_of(const double x, const double y)
{
  constexpr double kTwoPi = 2.0 * M_PI;
  double angle = std::atan2(y, x);
  if (angle < 0.0) {
    angle += kTwoPi;
  }
  return std::min(kSectors2d - 1, static_cast<int>(angle / kTwoPi * kSectors2d));
}

int count_sectors(const std::vector<Eigen::Vector2d> & centered)
{
  std::array<bool, kSectors2d> seen{};
  for (const auto & p : centered) {
    seen[sector_of(p.x(), p.y())] = true;
  }
  return static_cast<int>(std::count(seen.begin(), seen.end(), true));
}

int count_octants(const std::vector<Vector3> & centered)
{
  std::set<std::tuple<bool, bool, bool>> octants;
  for (const auto & p : centered) {
    octants.emplace(p.x() >= 0.0, p.y() >= 0.0, p.z() >= 0.0);
  }
  return static_cast<int>(octants.size());
}

std::string quality_label(const int coverage, const int total, const double residual_percent)
{
  if (coverage == total && residual_percent < 5.0) {
    return "good";
  }
  if (coverage >= total - 2 && residual_percent < 10.0) {
    return "acceptable";
  }
  return "poor";
}

double relative_stddev_percent(const std::vector<double> & values)
{
  double mean = 0.0;
  for (const double v : values) {
    mean += v;
  }
  mean /= static_cast<double>(values.size());
  double variance = 0.0;
  for (const double v : values) {
    variance += (v - mean) * (v - mean);
  }
  variance /= static_cast<double>(values.size());
  return mean > 0.0 ? 100.0 * std::sqrt(variance) / mean : 0.0;
}

}  // namespace

int coverage_total(const FitMode mode)
{
  return mode == FitMode::PLANAR_2D ? kSectors2d : kOctants3d;
}

int estimate_coverage(const std::vector<Vector3> & samples, const FitMode mode)
{
  if (samples.empty()) {
    return 0;
  }

  Vector3 min = samples.front();
  Vector3 max = samples.front();
  for (const auto & s : samples) {
    min = min.cwiseMin(s);
    max = max.cwiseMax(s);
  }
  const Vector3 center = 0.5 * (min + max);

  if (mode == FitMode::PLANAR_2D) {
    std::vector<Eigen::Vector2d> centered;
    centered.reserve(samples.size());
    for (const auto & s : samples) {
      centered.emplace_back(s.x() - center.x(), s.y() - center.y());
    }
    return count_sectors(centered);
  }

  std::vector<Vector3> centered;
  centered.reserve(samples.size());
  for (const auto & s : samples) {
    centered.push_back(s - center);
  }
  return count_octants(centered);
}

MagnetometerFitResult fit_magnetometer(
  const std::vector<Vector3> & samples,
  const FitMode mode,
  const double inclination_deg)
{
  MagnetometerFitResult result;
  result.coverage_total = coverage_total(mode);

  std::vector<Vector3> valid;
  valid.reserve(samples.size());
  for (const auto & s : samples) {
    if (s.allFinite()) {
      valid.push_back(s);
    }
  }

  const std::size_t min_samples = mode == FitMode::PLANAR_2D ? 50 : 100;
  if (valid.size() < min_samples) {
    result.message = "not enough samples (" + std::to_string(valid.size()) + ", at least " +
      std::to_string(min_samples) + " needed)";
    return result;
  }

  std::vector<double> fitted_norms;

  if (mode == FitMode::PLANAR_2D) {
    std::vector<Eigen::Vector2d> points;
    points.reserve(valid.size());
    for (const auto & s : valid) {
      points.emplace_back(s.x(), s.y());
    }

    auto fit = robust_fit<2>(points, result.outliers_removed);
    if (!fit.ok) {
      result.message = fit.message;
      return result;
    }

    result.offset = Vector3(fit.center.x(), fit.center.y(), 0.0);
    result.soft_iron.setIdentity();
    result.soft_iron.topLeftCorner<2, 2>() = fit.transform;

    std::vector<Eigen::Vector2d> corrected;
    corrected.reserve(points.size());
    for (const auto & p : points) {
      corrected.push_back(fit.transform * (p - fit.center));
      fitted_norms.push_back(corrected.back().norm());
    }
    result.coverage = count_sectors(corrected);
    result.samples_used = static_cast<int>(points.size());

    // z offset from the known inclination: level, z measures bz + offset_z,
    // with bz = horizontal radius * tan(inclination).
    if (inclination_deg > 0.0 && inclination_deg < 90.0) {
      double mean_z = 0.0;
      for (const auto & s : valid) {
        mean_z += s.z();
      }
      mean_z /= static_cast<double>(valid.size());
      const double vertical = fit.radius * std::tan(inclination_deg * M_PI / 180.0);
      result.offset.z() = mean_z - vertical;
    }
  } else {
    std::vector<Vector3> points = valid;

    auto fit = robust_fit<3>(points, result.outliers_removed);
    if (!fit.ok) {
      result.message = fit.message;
      return result;
    }

    result.offset = fit.center;
    result.soft_iron = fit.transform;

    std::vector<Vector3> corrected;
    corrected.reserve(points.size());
    for (const auto & p : points) {
      corrected.push_back(fit.transform * (p - fit.center));
      fitted_norms.push_back(corrected.back().norm());
    }
    result.coverage = count_octants(corrected);
    result.samples_used = static_cast<int>(points.size());
  }

  // Expected norm of the full corrected vector. In 2D mode without
  // inclination the z offset is unknown, so the norm is meaningless: 0 disables
  // the disturbance check in the controller.
  const bool z_known = mode == FitMode::FULL_3D || (inclination_deg > 0.0 && inclination_deg < 90.0);
  if (z_known) {
    double norm_sum = 0.0;
    for (const auto & s : valid) {
      norm_sum += (result.soft_iron * (s - result.offset)).norm();
    }
    result.expected_norm = norm_sum / static_cast<double>(valid.size());
  } else {
    result.expected_norm = 0.0;
  }

  result.residual_percent = relative_stddev_percent(fitted_norms);
  result.quality = quality_label(result.coverage, result.coverage_total, result.residual_percent);
  result.success = true;
  result.message = "ok";
  return result;
}

}  // namespace sura_localization::calibration
