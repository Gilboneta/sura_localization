#pragma once

#include <Eigen/Core>

namespace sura_localization::controllers
{

// Estimates the gyroscope bias while the vehicle is at rest.
//
// Samples are accumulated during a time window. When the window is complete,
// the estimator checks that the vehicle was actually still (low gyroscope and
// accelerometer dispersion, acceleration norm close to g). If so, the mean of
// the gyroscope is the bias. Otherwise the window is discarded and a new one
// starts.
//
// Pure math: no ROS dependencies and no dynamic memory (Welford running
// statistics), so it can be used inside the real-time loop.
class GyroBiasEstimator
{
public:
  using Vector3 = Eigen::Vector3d;

  struct Config
  {
    double window_duration{3.0};        // [s] time the vehicle must stay still
    double max_gyro_stddev{0.02};       // [rad/s] per axis
    double max_accel_stddev{0.2};       // [m/s^2] per axis
    double max_accel_norm_error{0.5};   // [m/s^2] | |mean(a)| - g |
    double gravity{9.80665};            // [m/s^2]
    int min_samples{10};
  };

  enum class Status
  {
    COLLECTING,       // window not finished yet
    READY,            // window finished and vehicle was still: bias available
    MOTION_DETECTED,  // window finished but vehicle moved: a new window starts
  };

  GyroBiasEstimator();
  explicit GyroBiasEstimator(const Config & config);

  // Throws std::invalid_argument if the configuration is not valid.
  void configure(const Config & config);

  // Discards the current window and any previous result.
  void reset();

  // Adds one raw sample (gyroscope in rad/s, specific force in m/s^2).
  Status add_sample(const Vector3 & gyroscope, const Vector3 & acceleration, double dt);

  // Results of the last window (valid after add_sample returned READY or
  // MOTION_DETECTED).
  const Vector3 & bias() const {return bias_;}
  const Vector3 & gyro_stddev() const {return gyro_stddev_;}
  const Vector3 & accel_stddev() const {return accel_stddev_;}
  const Vector3 & mean_acceleration() const {return mean_acceleration_;}

private:
  void start_window();

  Config config_;

  // Running statistics of the current window (Welford).
  int count_{0};
  double elapsed_{0.0};
  Vector3 gyro_mean_{Vector3::Zero()};
  Vector3 gyro_m2_{Vector3::Zero()};
  Vector3 accel_mean_{Vector3::Zero()};
  Vector3 accel_m2_{Vector3::Zero()};

  // Results of the last finished window.
  Vector3 bias_{Vector3::Zero()};
  Vector3 gyro_stddev_{Vector3::Zero()};
  Vector3 accel_stddev_{Vector3::Zero()};
  Vector3 mean_acceleration_{Vector3::Zero()};
};

}  // namespace sura_localization::controllers
