#pragma once

#include <cstddef>
#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sura_localization/controllers/gyro_bias_estimator.hpp"
#include "sura_localization/controllers/madgwick_filter.hpp"

namespace sura_localization::controllers
{

class MadgwickController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  struct StateInterfaceIndices
  {
    std::size_t gyro_x{};
    std::size_t gyro_y{};
    std::size_t gyro_z{};
    std::size_t acceleration_x{};
    std::size_t acceleration_y{};
    std::size_t acceleration_z{};
    std::size_t imu_sample_time_sec{};
    std::size_t imu_sample_time_nanosec{};
    std::size_t magnetic_field_x{};
    std::size_t magnetic_field_y{};
    std::size_t magnetic_field_z{};
    std::size_t magnetometer_sample_time_sec{};
    std::size_t magnetometer_sample_time_nanosec{};
  };

  using ImuMsg = sensor_msgs::msg::Imu;
  using ImuPublisher = realtime_tools::RealtimePublisher<ImuMsg>;

  // CALIBRATING: estimating the gyroscope bias, nothing is published.
  // RUNNING: bias is removed from the gyroscope and the filter runs.
  enum class State
  {
    CALIBRATING,
    RUNNING,
  };

  bool map_state_interfaces();

  // Feeds the bias estimator. Switches to RUNNING when the bias is known or
  // when the timeout expires (falls back to the gyro_bias parameter).
  // magnetic_field_valid tells whether magnetic_field (already calibrated) can
  // be used to initialize the yaw.
  void update_calibration(
    const MadgwickFilter::Vector3 & gyroscope,
    const MadgwickFilter::Vector3 & acceleration,
    const MadgwickFilter::Vector3 & magnetic_field,
    bool magnetic_field_valid,
    double dt);

  // Hard/soft-iron correction: soft_iron * (raw - offset).
  MadgwickFilter::Vector3 correct_magnetic_field(const MadgwickFilter::Vector3 & raw) const;

  // True when the disturbance check is disabled (expected_norm = 0) or the
  // norm of the corrected field is within norm_tolerance of expected_norm.
  bool is_magnetic_field_norm_valid(const MadgwickFilter::Vector3 & corrected) const;

  void publish_orientation();

  std::string imu_sensor_name_;
  std::string magnetometer_sensor_name_;
  StateInterfaceIndices state_interface_indices_;
  bool state_interfaces_mapped_{false};

  double gyro_x_{0.0};
  double gyro_y_{0.0};
  double gyro_z_{0.0};
  double acceleration_x_{0.0};
  double acceleration_y_{0.0};
  double acceleration_z_{0.0};
  double imu_sample_time_sec_{0.0};
  double imu_sample_time_nanosec_{0.0};
  double magnetic_field_x_{0.0};
  double magnetic_field_y_{0.0};
  double magnetic_field_z_{0.0};
  double magnetometer_sample_time_sec_{0.0};
  double magnetometer_sample_time_nanosec_{0.0};

  MadgwickFilter filter_;
  double max_imu_dt_{0.5};
  double last_imu_sample_time_{0.0};
  bool has_last_imu_sample_time_{false};

  // Gyroscope calibration.
  State state_{State::RUNNING};
  GyroBiasEstimator gyro_bias_estimator_;
  MadgwickFilter::Vector3 parameter_gyro_bias_{MadgwickFilter::Vector3::Zero()};
  MadgwickFilter::Vector3 gyro_bias_{MadgwickFilter::Vector3::Zero()};
  // Applied after bias removal; 1.0 = no correction (gyro_bias stays in raw units).
  double gyro_scale_{1.0};
  bool startup_calibration_enabled_{true};
  double startup_calibration_timeout_{30.0};
  bool initialize_orientation_{true};
  double calibration_elapsed_{0.0};

  // Magnetometer calibration (values from the magnetometer_calibration tool).
  // Defaults (zero offset, identity matrix) leave the field unchanged.
  MadgwickFilter::Vector3 mag_offset_{MadgwickFilter::Vector3::Zero()};
  Eigen::Matrix3d mag_soft_iron_{Eigen::Matrix3d::Identity()};
  double mag_expected_norm_{0.0};   // 0 -> disturbance check disabled
  double mag_norm_tolerance_{0.2};  // relative, 0.2 = +-20 %

  // Yaw reference.
  MadgwickFilter::Quaternion heading_offset_{MadgwickFilter::Quaternion::Identity()};

  bool use_magnetometer_{true};
  double max_magnetometer_age_{0.1};

  std::string frame_id_;
  double orientation_stddev_{0.02};
  rclcpp::Publisher<ImuMsg>::SharedPtr imu_publisher_;
  std::unique_ptr<ImuPublisher> realtime_imu_publisher_;
};

}  // namespace sura_localization::controllers
