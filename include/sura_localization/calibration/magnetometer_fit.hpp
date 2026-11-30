#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

namespace sura_localization::calibration
{

// Least-squares fit of the hard-iron offset and soft-iron matrix of a
// magnetometer from raw samples taken while the vehicle is rotated.
//
// 2D mode: the vehicle is rotated only in yaw, kept level. The x-y samples
//   form an ellipse; it is fitted and turned into a circle. The z offset is
//   not observable this way: if the local magnetic inclination is given, it is
//   estimated as mean(z) - R * tan(inclination), where R is the radius of the
//   horizontal circle (z scale assumed 1). Otherwise it is left at 0 and the
//   disturbance check (expected_norm) is disabled.
// 3D mode: the vehicle is rotated in every orientation. The samples form an
//   ellipsoid; it is fitted and turned into a sphere.
//
// The result is meant for the MadgwickController (magnetometer_calibration.*):
//   m_corrected = soft_iron * (m_raw - offset), |m_corrected| ~= expected_norm

using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;

enum class FitMode
{
  PLANAR_2D,
  FULL_3D,
};

struct MagnetometerFitResult
{
  bool success{false};
  std::string message;

  Vector3 offset{Vector3::Zero()};
  Matrix3 soft_iron{Matrix3::Identity()};
  double expected_norm{0.0};

  // Quality indicators.
  int samples_used{0};
  int outliers_removed{0};
  double residual_percent{0.0};  // stddev / mean of the corrected norm (fitted axes)
  int coverage{0};               // 2D: 30 deg sectors covered (of 12). 3D: octants (of 8)
  int coverage_total{0};
  std::string quality;           // "good", "acceptable" or "poor"
};

// inclination_deg: local magnetic inclination (dip), positive when the field
// points down (northern hemisphere). Only used in 2D mode; <= 0 disables the
// z offset estimation.
MagnetometerFitResult fit_magnetometer(
  const std::vector<Vector3> & samples,
  FitMode mode,
  double inclination_deg = 0.0);

// Coverage of the samples around an approximate center (min/max midpoint).
// Used to show progress while capturing.
int estimate_coverage(const std::vector<Vector3> & samples, FitMode mode);

int coverage_total(FitMode mode);

}  // namespace sura_localization::calibration
