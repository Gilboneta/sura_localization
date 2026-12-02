#include "sura_localization/controllers/madgwick_controller.hpp"

#include <cmath>
#include <exception>
#include <string>
#include <vector>

#include <Eigen/LU>

#include "pluginlib/class_list_macros.hpp"

namespace sura_localization::controllers
{

controller_interface::CallbackReturn MadgwickController::on_init()
{
  try {
    auto_declare<std::string>("imu_sensor_name", "imu_sensor");
    auto_declare<std::string>("magnetometer_sensor_name", "magnetometer_sensor");
    auto_declare<double>("max_imu_dt", 0.5);
    auto_declare<double>("beta", 0.1);
    auto_declare<bool>("use_magnetometer", true);
    auto_declare<double>("max_magnetometer_age", 0.1);
    auto_declare<std::string>("frame_id", "imu_link");
    auto_declare<double>("orientation_stddev", 0.02);

    // Gyroscope calibration.
    auto_declare<std::vector<double>>("gyro_bias", {0.0, 0.0, 0.0});
    auto_declare<double>("gyro_scale", 1.0);
    auto_declare<bool>("startup_calibration.enabled", true);
    auto_declare<double>("startup_calibration.window_duration", 3.0);
    auto_declare<double>("startup_calibration.timeout", 30.0);
    auto_declare<double>("startup_calibration.max_gyro_stddev", 0.02);
    auto_declare<double>("startup_calibration.max_accel_stddev", 0.2);
    auto_declare<double>("startup_calibration.max_accel_norm_error", 0.5);
    auto_declare<bool>("startup_calibration.initialize_orientation", true);

    // Magnetometer calibration (values from the magnetometer_calibration tool).
    auto_declare<std::vector<double>>("magnetometer_calibration.offset", {0.0, 0.0, 0.0});
    auto_declare<std::vector<double>>(
      "magnetometer_calibration.soft_iron",
      {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
    auto_declare<double>("magnetometer_calibration.expected_norm", 0.0);
    auto_declare<double>("magnetometer_calibration.norm_tolerance", 0.2);

    // Rotation added to the published yaw (e.g. to align yaw = 0 with the tank).
    auto_declare<double>("heading_offset_deg", 0.0);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Failed to declare MadgwickController parameters: %s",
      exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
MadgwickController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE};
}

controller_interface::InterfaceConfiguration
MadgwickController::state_interface_configuration() const
{
  const auto imu_sensor_name = get_node()->get_parameter("imu_sensor_name").as_string();
  const auto magnetometer_sensor_name =
    get_node()->get_parameter("magnetometer_sensor_name").as_string();

  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {
      imu_sensor_name + "/angular_velocity.x",
      imu_sensor_name + "/angular_velocity.y",
      imu_sensor_name + "/angular_velocity.z",
      imu_sensor_name + "/linear_acceleration.x",
      imu_sensor_name + "/linear_acceleration.y",
      imu_sensor_name + "/linear_acceleration.z",
      imu_sensor_name + "/sample_time.sec",
      imu_sensor_name + "/sample_time.nanosec",
      magnetometer_sensor_name + "/magnetic_field.x",
      magnetometer_sensor_name + "/magnetic_field.y",
      magnetometer_sensor_name + "/magnetic_field.z",
      magnetometer_sensor_name + "/sample_time.sec",
      magnetometer_sensor_name + "/sample_time.nanosec",
    }};
}

controller_interface::CallbackReturn MadgwickController::on_configure(
  const rclcpp_lifecycle::State &)
{
  imu_sensor_name_ = get_node()->get_parameter("imu_sensor_name").as_string();
  magnetometer_sensor_name_ = get_node()->get_parameter("magnetometer_sensor_name").as_string();

  if (imu_sensor_name_.empty() || magnetometer_sensor_name_.empty()) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "imu_sensor_name and magnetometer_sensor_name must not be empty");
    return controller_interface::CallbackReturn::ERROR;
  }

  max_imu_dt_ = get_node()->get_parameter("max_imu_dt").as_double();
  if (!std::isfinite(max_imu_dt_) || max_imu_dt_ <= 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "max_imu_dt must be a positive finite value, got %f", max_imu_dt_);
    return controller_interface::CallbackReturn::ERROR;
  }

  const double beta = get_node()->get_parameter("beta").as_double();
  if (!std::isfinite(beta) || beta < 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "beta must be a non-negative finite value, got %f", beta);
    return controller_interface::CallbackReturn::ERROR;
  }
  filter_.set_beta(beta);

  use_magnetometer_ = get_node()->get_parameter("use_magnetometer").as_bool();

  max_magnetometer_age_ = get_node()->get_parameter("max_magnetometer_age").as_double();
  if (!std::isfinite(max_magnetometer_age_) || max_magnetometer_age_ <= 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "max_magnetometer_age must be a positive finite value, got %f", max_magnetometer_age_);
    return controller_interface::CallbackReturn::ERROR;
  }

  frame_id_ = get_node()->get_parameter("frame_id").as_string();

  orientation_stddev_ = get_node()->get_parameter("orientation_stddev").as_double();
  if (!std::isfinite(orientation_stddev_) || orientation_stddev_ < 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "orientation_stddev must be a non-negative finite value, got %f", orientation_stddev_);
    return controller_interface::CallbackReturn::ERROR;
  }

  const auto gyro_bias = get_node()->get_parameter("gyro_bias").as_double_array();
  if (gyro_bias.size() != 3 ||
    !std::isfinite(gyro_bias[0]) || !std::isfinite(gyro_bias[1]) || !std::isfinite(gyro_bias[2]))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "gyro_bias must contain 3 finite values [x, y, z] in rad/s");
    return controller_interface::CallbackReturn::ERROR;
  }
  parameter_gyro_bias_ = {gyro_bias[0], gyro_bias[1], gyro_bias[2]};
  
  gyro_scale_ = get_node()->get_parameter("gyro_scale").as_double();
  if (!std::isfinite(gyro_scale_) || gyro_scale_ <= 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "gyro_scale must be a positive finite value, got %f", gyro_scale_);
    return controller_interface::CallbackReturn::ERROR;
  }

  startup_calibration_enabled_ =
    get_node()->get_parameter("startup_calibration.enabled").as_bool();
  initialize_orientation_ =
    get_node()->get_parameter("startup_calibration.initialize_orientation").as_bool();

  startup_calibration_timeout_ =
    get_node()->get_parameter("startup_calibration.timeout").as_double();
  if (!std::isfinite(startup_calibration_timeout_) || startup_calibration_timeout_ <= 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "startup_calibration.timeout must be a positive finite value, got %f",
      startup_calibration_timeout_);
    return controller_interface::CallbackReturn::ERROR;
  }

  GyroBiasEstimator::Config estimator_config;
  estimator_config.window_duration =
    get_node()->get_parameter("startup_calibration.window_duration").as_double();
  estimator_config.max_gyro_stddev =
    get_node()->get_parameter("startup_calibration.max_gyro_stddev").as_double();
  estimator_config.max_accel_stddev =
    get_node()->get_parameter("startup_calibration.max_accel_stddev").as_double();
  estimator_config.max_accel_norm_error =
    get_node()->get_parameter("startup_calibration.max_accel_norm_error").as_double();

  try {
    gyro_bias_estimator_.configure(estimator_config);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Invalid startup_calibration parameters (all must be positive): %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  const auto mag_offset =
    get_node()->get_parameter("magnetometer_calibration.offset").as_double_array();
  const auto mag_soft_iron =
    get_node()->get_parameter("magnetometer_calibration.soft_iron").as_double_array();
  if (mag_offset.size() != 3 || mag_soft_iron.size() != 9) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "magnetometer_calibration.offset needs 3 values and soft_iron 9 values (row-major)");
    return controller_interface::CallbackReturn::ERROR;
  }

  const MadgwickFilter::Vector3 offset{mag_offset[0], mag_offset[1], mag_offset[2]};
  Eigen::Matrix3d soft_iron;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      soft_iron(row, col) = mag_soft_iron[3 * row + col];
    }
  }
  const double expected_norm =
    get_node()->get_parameter("magnetometer_calibration.expected_norm").as_double();
  const double norm_tolerance =
    get_node()->get_parameter("magnetometer_calibration.norm_tolerance").as_double();

  if (!offset.allFinite() || !soft_iron.allFinite()) {
    RCLCPP_ERROR(get_node()->get_logger(), "magnetometer_calibration values must be finite");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (std::abs(soft_iron.determinant()) < 1.0e-9) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "magnetometer_calibration.soft_iron must be invertible");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!std::isfinite(expected_norm) || expected_norm < 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "magnetometer_calibration.expected_norm must be >= 0");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!std::isfinite(norm_tolerance) || norm_tolerance <= 0.0) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "magnetometer_calibration.norm_tolerance must be > 0");
    return controller_interface::CallbackReturn::ERROR;
  }

  mag_offset_ = offset;
  mag_soft_iron_ = soft_iron;
  mag_expected_norm_ = expected_norm;
  mag_norm_tolerance_ = norm_tolerance;

  const double heading_offset_deg = get_node()->get_parameter("heading_offset_deg").as_double();
  if (!std::isfinite(heading_offset_deg)) {
    RCLCPP_ERROR(get_node()->get_logger(), "heading_offset_deg must be finite");
    return controller_interface::CallbackReturn::ERROR;
  }
  heading_offset_ = MadgwickFilter::Quaternion(
    Eigen::AngleAxisd(heading_offset_deg * M_PI / 180.0, MadgwickFilter::Vector3::UnitZ()));

  try {
    imu_publisher_ = get_node()->create_publisher<ImuMsg>("~/imu", rclcpp::SystemDefaultsQoS());
    realtime_imu_publisher_ = std::make_unique<ImuPublisher>(imu_publisher_);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Failed to create the orientation publisher: %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Fields that never change are filled once, outside the real-time loop.
  realtime_imu_publisher_->lock();
  auto & msg = realtime_imu_publisher_->msg_;
  msg.header.frame_id = frame_id_;
  msg.orientation_covariance.fill(0.0);
  const double orientation_variance = orientation_stddev_ * orientation_stddev_;
  msg.orientation_covariance[0] = orientation_variance;
  msg.orientation_covariance[4] = orientation_variance;
  msg.orientation_covariance[8] = orientation_variance;
  realtime_imu_publisher_->unlock();

  RCLCPP_INFO(
    get_node()->get_logger(),
    "MadgwickController configured: beta=%.3f, use_magnetometer=%s, frame_id='%s', "
    "startup_calibration=%s, gyro_bias parameter=[%.5f, %.5f, %.5f] rad/s, gyro_scale=%.4f, "
    "mag offset=[%.3f, %.3f, %.3f], mag expected_norm=%.3f, heading_offset=%.2f deg",
    beta, use_magnetometer_ ? "true" : "false", frame_id_.c_str(),
    startup_calibration_enabled_ ? "true" : "false",
    parameter_gyro_bias_.x(), parameter_gyro_bias_.y(), parameter_gyro_bias_.z(), gyro_scale_,
    mag_offset_.x(), mag_offset_.y(), mag_offset_.z(),
    mag_expected_norm_, heading_offset_deg);

  state_interfaces_mapped_ = false;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MadgwickController::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Every activation starts from the identity orientation and waits for a
  // first IMU sample to use as time reference.
  filter_.reset();
  has_last_imu_sample_time_ = false;
  state_interfaces_mapped_ = false;

  // The gyroscope bias changes with temperature and between power cycles, so
  // it is estimated again on every activation (the vehicle must be still).
  gyro_bias_ = parameter_gyro_bias_;
  gyro_bias_estimator_.reset();
  calibration_elapsed_ = 0.0;

  if (startup_calibration_enabled_) {
    state_ = State::CALIBRATING;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "Gyroscope calibration started: keep the vehicle still");
  } else {
    state_ = State::RUNNING;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MadgwickController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  state_interfaces_mapped_ = false;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type MadgwickController::update(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!state_interfaces_mapped_ && !map_state_interfaces()) {
    return controller_interface::return_type::ERROR;
  }

  const auto read_interface = [this](const std::size_t index) {
      return state_interfaces_[index].get_value();
    };

  gyro_x_ = read_interface(state_interface_indices_.gyro_x);
  gyro_y_ = read_interface(state_interface_indices_.gyro_y);
  gyro_z_ = read_interface(state_interface_indices_.gyro_z);

  acceleration_x_ = read_interface(state_interface_indices_.acceleration_x);
  acceleration_y_ = read_interface(state_interface_indices_.acceleration_y);
  acceleration_z_ = read_interface(state_interface_indices_.acceleration_z);

  imu_sample_time_sec_ = read_interface(state_interface_indices_.imu_sample_time_sec);
  imu_sample_time_nanosec_ = read_interface(state_interface_indices_.imu_sample_time_nanosec);

  magnetic_field_x_ = read_interface(state_interface_indices_.magnetic_field_x);
  magnetic_field_y_ = read_interface(state_interface_indices_.magnetic_field_y);
  magnetic_field_z_ = read_interface(state_interface_indices_.magnetic_field_z);

  magnetometer_sample_time_sec_ = read_interface(state_interface_indices_.magnetometer_sample_time_sec);
  magnetometer_sample_time_nanosec_ = read_interface(state_interface_indices_.magnetometer_sample_time_nanosec);

  const double values[] = {
    gyro_x_, gyro_y_, gyro_z_,
    acceleration_x_, acceleration_y_, acceleration_z_,
    imu_sample_time_sec_, imu_sample_time_nanosec_,
    magnetic_field_x_, magnetic_field_y_, magnetic_field_z_,
    magnetometer_sample_time_sec_, magnetometer_sample_time_nanosec_};

  for (const double value : values) {
    if (!std::isfinite(value)) {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(),
        *get_node()->get_clock(),
        1000,
        "MadgwickController received a non-finite sensor interface value");
      return controller_interface::return_type::ERROR;
    }
  }

  // The integration step is driven by the IMU sample time, so the filter only
  // advances when the hardware reports a new IMU sample.
  const double imu_sample_time = imu_sample_time_sec_ + imu_sample_time_nanosec_ * 1.0e-9;

  if (!has_last_imu_sample_time_) {
    last_imu_sample_time_ = imu_sample_time;
    has_last_imu_sample_time_ = true;
    return controller_interface::return_type::OK;
  }

  const double dt = imu_sample_time - last_imu_sample_time_;

  if (dt == 0.0) {
    // No new IMU sample since the previous update.
    return controller_interface::return_type::OK;
  }

  if (dt < 0.0 || dt > max_imu_dt_) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      1000,
      "Invalid IMU dt (%f s, max %f s); resetting time reference without integrating",
      dt, max_imu_dt_);
    last_imu_sample_time_ = imu_sample_time;
    return controller_interface::return_type::OK;
  }

  last_imu_sample_time_ = imu_sample_time;

  const MadgwickFilter::Vector3 raw_gyroscope{gyro_x_, gyro_y_, gyro_z_};
  const MadgwickFilter::Vector3 acceleration{acceleration_x_, acceleration_y_, acceleration_z_};

  // Hard/soft-iron correction of the magnetometer.
  const MadgwickFilter::Vector3 magnetic_field = correct_magnetic_field(
    {magnetic_field_x_, magnetic_field_y_, magnetic_field_z_});

  // The magnetometer is only used when enabled, when its last sample is close
  // in time to the IMU sample (a stale field would bias the yaw) and when its
  // norm matches the calibration (otherwise it is disturbed by thrusters or
  // nearby metal).
  const double magnetometer_sample_time = magnetometer_sample_time_sec_ + magnetometer_sample_time_nanosec_ * 1.0e-9;
  const bool magnetometer_is_fresh = std::abs(imu_sample_time - magnetometer_sample_time) <= max_magnetometer_age_;
  const bool magnetometer_norm_ok = is_magnetic_field_norm_valid(magnetic_field);
  const bool use_magnetic_field = use_magnetometer_ && magnetometer_is_fresh && magnetometer_norm_ok;

  if (use_magnetometer_ && magnetometer_is_fresh && !magnetometer_norm_ok) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      5000,
      "Magnetic field disturbed (|m| = %.3f, expected %.3f): ignoring the magnetometer",
      magnetic_field.norm(), mag_expected_norm_);
  }

  if (state_ == State::CALIBRATING) {
    // The estimator needs the raw gyroscope; nothing is published meanwhile.
    update_calibration(raw_gyroscope, acceleration, magnetic_field, use_magnetic_field, dt);
    return controller_interface::return_type::OK;
  }

  // gyro_scale compensates a gyroscope that over-reads (1.0 = no correction).
  const MadgwickFilter::Vector3 gyroscope = gyro_scale_ * (raw_gyroscope - gyro_bias_);
  gyro_x_ = gyroscope.x();
  gyro_y_ = gyroscope.y();
  gyro_z_ = gyroscope.z();

  MadgwickFilter::SensorSample sample;
  sample.gyroscope = gyroscope;
  sample.acceleration = acceleration;
  sample.magnetic_field = magnetic_field;
  sample.use_magnetic_field = use_magnetic_field;

  filter_.update(sample, dt);

  publish_orientation();

  return controller_interface::return_type::OK;
}

void MadgwickController::update_calibration(
  const MadgwickFilter::Vector3 & gyroscope,
  const MadgwickFilter::Vector3 & acceleration,
  const MadgwickFilter::Vector3 & magnetic_field,
  const bool magnetic_field_valid,
  const double dt)
{
  calibration_elapsed_ += dt;

  const auto status = gyro_bias_estimator_.add_sample(gyroscope, acceleration, dt);

  if (status == GyroBiasEstimator::Status::READY) {
    gyro_bias_ = gyro_bias_estimator_.bias();
    const auto & noise = gyro_bias_estimator_.gyro_stddev();

    if (initialize_orientation_) {
      // Roll/pitch from gravity; yaw from the magnetometer when it is used,
      // so the filter does not need to slowly converge from yaw = 0.
      const auto & mean_acceleration = gyro_bias_estimator_.mean_acceleration();
      filter_.reset(
        magnetic_field_valid ?
        MadgwickFilter::orientation_from_acceleration_and_magnetic_field(
          mean_acceleration, magnetic_field) :
        MadgwickFilter::orientation_from_acceleration(mean_acceleration));
    }

    state_ = State::RUNNING;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "Gyroscope calibration done in %.1f s: bias=[%.5f, %.5f, %.5f] rad/s, "
      "noise stddev=[%.5f, %.5f, %.5f] rad/s",
      calibration_elapsed_,
      gyro_bias_.x(), gyro_bias_.y(), gyro_bias_.z(),
      noise.x(), noise.y(), noise.z());
    return;
  }

  if (status == GyroBiasEstimator::Status::MOTION_DETECTED) {
    const auto & gyro_noise = gyro_bias_estimator_.gyro_stddev();
    const auto & accel_noise = gyro_bias_estimator_.accel_stddev();
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Gyroscope calibration: vehicle moved (gyro stddev max %.4f rad/s, accel stddev max "
      "%.3f m/s^2, |a| = %.3f m/s^2). Retrying, keep the vehicle still",
      gyro_noise.maxCoeff(), accel_noise.maxCoeff(),
      gyro_bias_estimator_.mean_acceleration().norm());
  }

  if (calibration_elapsed_ >= startup_calibration_timeout_) {
    gyro_bias_ = parameter_gyro_bias_;
    state_ = State::RUNNING;
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Gyroscope calibration timed out after %.1f s; using the gyro_bias parameter "
      "[%.5f, %.5f, %.5f] rad/s",
      calibration_elapsed_, gyro_bias_.x(), gyro_bias_.y(), gyro_bias_.z());
  }
}

MadgwickFilter::Vector3 MadgwickController::correct_magnetic_field(
  const MadgwickFilter::Vector3 & raw) const
{
  return mag_soft_iron_ * (raw - mag_offset_);
}

bool MadgwickController::is_magnetic_field_norm_valid(
  const MadgwickFilter::Vector3 & corrected) const
{
  if (mag_expected_norm_ <= 0.0) {
    return true;
  }

  const double relative_error =
    std::abs(corrected.norm() - mag_expected_norm_) / mag_expected_norm_;
  return relative_error <= mag_norm_tolerance_;
}

void MadgwickController::publish_orientation()
{
  if (!realtime_imu_publisher_ || !realtime_imu_publisher_->trylock()) {
    return;
  }

  auto & msg = realtime_imu_publisher_->msg_;

  // Stamp with the IMU sample time, consistent with the dt used by the filter.
  msg.header.stamp.sec = static_cast<int32_t>(imu_sample_time_sec_);
  msg.header.stamp.nanosec = static_cast<uint32_t>(imu_sample_time_nanosec_);

  // heading_offset rotates the world frame around its vertical axis: it only
  // changes the yaw (e.g. magnetic north -> tank axis).
  const MadgwickFilter::Quaternion orientation = heading_offset_ * filter_.orientation();
  msg.orientation.w = orientation.w();
  msg.orientation.x = orientation.x();
  msg.orientation.y = orientation.y();
  msg.orientation.z = orientation.z();

  msg.angular_velocity.x = gyro_x_;
  msg.angular_velocity.y = gyro_y_;
  msg.angular_velocity.z = gyro_z_;

  msg.linear_acceleration.x = acceleration_x_;
  msg.linear_acceleration.y = acceleration_y_;
  msg.linear_acceleration.z = acceleration_z_;

  realtime_imu_publisher_->unlockAndPublish();
}

bool MadgwickController::map_state_interfaces()
{
  const std::vector<std::string> expected_names{
    imu_sensor_name_ + "/angular_velocity.x",
    imu_sensor_name_ + "/angular_velocity.y",
    imu_sensor_name_ + "/angular_velocity.z",
    imu_sensor_name_ + "/linear_acceleration.x",
    imu_sensor_name_ + "/linear_acceleration.y",
    imu_sensor_name_ + "/linear_acceleration.z",
    imu_sensor_name_ + "/sample_time.sec",
    imu_sensor_name_ + "/sample_time.nanosec",
    magnetometer_sensor_name_ + "/magnetic_field.x",
    magnetometer_sensor_name_ + "/magnetic_field.y",
    magnetometer_sensor_name_ + "/magnetic_field.z",
    magnetometer_sensor_name_ + "/sample_time.sec",
    magnetometer_sensor_name_ + "/sample_time.nanosec",
  };

  if (state_interfaces_.size() != expected_names.size()) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected %zu state interfaces, but received %zu",
      expected_names.size(), state_interfaces_.size());
    return false;
  }

  std::vector<std::size_t> indices(expected_names.size());
  for (std::size_t expected_index = 0; expected_index < expected_names.size(); ++expected_index) {
    bool found = false;
    for (std::size_t actual_index = 0; actual_index < state_interfaces_.size(); ++actual_index) {
      if (state_interfaces_[actual_index].get_name() == expected_names[expected_index]) {
        indices[expected_index] = actual_index;
        found = true;
        break;
      }
    }

    if (!found) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Required state interface '%s' was not assigned",
        expected_names[expected_index].c_str());
      return false;
    }
  }

  state_interface_indices_.gyro_x = indices[0];
  state_interface_indices_.gyro_y = indices[1];
  state_interface_indices_.gyro_z = indices[2];
  state_interface_indices_.acceleration_x = indices[3];
  state_interface_indices_.acceleration_y = indices[4];
  state_interface_indices_.acceleration_z = indices[5];
  state_interface_indices_.imu_sample_time_sec = indices[6];
  state_interface_indices_.imu_sample_time_nanosec = indices[7];
  state_interface_indices_.magnetic_field_x = indices[8];
  state_interface_indices_.magnetic_field_y = indices[9];
  state_interface_indices_.magnetic_field_z = indices[10];
  state_interface_indices_.magnetometer_sample_time_sec = indices[11];
  state_interface_indices_.magnetometer_sample_time_nanosec = indices[12];
  state_interfaces_mapped_ = true;

  RCLCPP_INFO(
    get_node()->get_logger(),
    "MadgwickController mapped IMU and magnetometer state interfaces");
  return true;
}

}  // namespace sura_localization::controllers

PLUGINLIB_EXPORT_CLASS(
  sura_localization::controllers::MadgwickController,
  controller_interface::ControllerInterface)
