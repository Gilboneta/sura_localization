#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sura_localization::controllers
{

class MadgwickFilter
{
public:
  using Vector3 = Eigen::Vector3d;
  using Quaternion = Eigen::Quaterniond;

  using Vector4 = Eigen::Vector4d;

  // Sensor sample expressed in the body frame (FRD).
  // The orientation estimated by the filter is body (FRD) -> world (NED).
  struct SensorSample
  {
    Vector3 gyroscope{Vector3::Zero()};       // [rad/s]
    Vector3 acceleration{Vector3::Zero()};    // specific force, [0, 0, -g] at rest and level
    Vector3 magnetic_field{Vector3::Zero()};  // any unit, only its direction is used
    bool use_magnetic_field{true};            // false -> IMU-only correction for this sample
  };

  explicit MadgwickFilter(double beta = 0.1);

  void reset(const Quaternion & initial_orientation = Quaternion::Identity());

  // Roll and pitch from a specific force measured at rest (FRD body, NED world,
  // [0, 0, -g] when level). Yaw is not observable from gravity and is set to 0.
  // Returns identity if the vector is not valid.
  static Quaternion orientation_from_acceleration(const Vector3 & acceleration);

  // Same, plus yaw from a (calibrated) magnetic field: tilt-compensated
  // magnetic heading. Falls back to yaw = 0 if the field is not valid.
  static Quaternion orientation_from_acceleration_and_magnetic_field(
    const Vector3 & acceleration,
    const Vector3 & magnetic_field);

  Quaternion update(const SensorSample & sample, double dt);

  const Quaternion & orientation() const;

  void set_beta(double beta);

  double beta() const;

private:
  // Normalized gradient of the Madgwick objective function, in (w, x, y, z) order.
  // Returns false when no correction can be computed (invalid or degenerate measurements).
  bool compute_correction_step(const SensorSample & sample, Vector4 & step) const;

  Quaternion orientation_{Quaternion::Identity()};
  double beta_{0.1};
};

}  // namespace sura_localization::controllers
