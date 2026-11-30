#include "sura_localization/controllers/gyro_bias_estimator.hpp"

#include <cmath>
#include <stdexcept>

namespace sura_localization::controllers
{

GyroBiasEstimator::GyroBiasEstimator()
: GyroBiasEstimator(Config{})
{
}

GyroBiasEstimator::GyroBiasEstimator(const Config & config)
{
  configure(config);
}

void GyroBiasEstimator::configure(const Config & config)
{
  const auto positive = [](const double value) {
      return std::isfinite(value) && value > 0.0;
    };

  if (!positive(config.window_duration) || !positive(config.max_gyro_stddev) ||
    !positive(config.max_accel_stddev) || !positive(config.max_accel_norm_error) ||
    !positive(config.gravity) || config.min_samples < 2)
  {
    throw std::invalid_argument("Invalid GyroBiasEstimator configuration");
  }

  config_ = config;
  reset();
}

void GyroBiasEstimator::reset()
{
  start_window();
  bias_.setZero();
  gyro_stddev_.setZero();
  accel_stddev_.setZero();
  mean_acceleration_.setZero();
}

void GyroBiasEstimator::start_window()
{
  count_ = 0;
  elapsed_ = 0.0;
  gyro_mean_.setZero();
  gyro_m2_.setZero();
  accel_mean_.setZero();
  accel_m2_.setZero();
}

GyroBiasEstimator::Status GyroBiasEstimator::add_sample(
  const Vector3 & gyroscope,
  const Vector3 & acceleration,
  const double dt)
{
  if (!std::isfinite(dt) || dt <= 0.0 || !gyroscope.allFinite() || !acceleration.allFinite()) {
    return Status::COLLECTING;
  }

  // Welford: numerically stable running mean and variance.
  ++count_;
  elapsed_ += dt;

  const Vector3 gyro_delta = gyroscope - gyro_mean_;
  gyro_mean_ += gyro_delta / count_;
  gyro_m2_ += gyro_delta.cwiseProduct(gyroscope - gyro_mean_);

  const Vector3 accel_delta = acceleration - accel_mean_;
  accel_mean_ += accel_delta / count_;
  accel_m2_ += accel_delta.cwiseProduct(acceleration - accel_mean_);

  if (elapsed_ < config_.window_duration || count_ < config_.min_samples) {
    return Status::COLLECTING;
  }

  // Window finished: store its statistics.
  bias_ = gyro_mean_;
  gyro_stddev_ = (gyro_m2_ / (count_ - 1)).cwiseSqrt();
  accel_stddev_ = (accel_m2_ / (count_ - 1)).cwiseSqrt();
  mean_acceleration_ = accel_mean_;

  const bool gyro_still = gyro_stddev_.maxCoeff() <= config_.max_gyro_stddev;
  const bool accel_still = accel_stddev_.maxCoeff() <= config_.max_accel_stddev;
  const bool only_gravity =
    std::abs(mean_acceleration_.norm() - config_.gravity) <= config_.max_accel_norm_error;

  start_window();

  return (gyro_still && accel_still && only_gravity) ? Status::READY : Status::MOTION_DETECTED;
}

}  // namespace sura_localization::controllers
