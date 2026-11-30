// Interactive magnetometer calibration for the MadgwickController.
//
// Captures raw magnetometer samples from the magnetometer broadcaster while the
// operator rotates the vehicle, fits the hard-iron offset and soft-iron matrix
// (sura_localization/calibration/magnetometer_fit) and writes them as a
// ros__parameters YAML block for the controller.
//
// imu_mounting_rpy: rotation of the sensor relative to the vehicle (roll,
// pitch, yaw in rad, applied as Rz*Ry*Rx). The samples are rotated to the
// vehicle frame so that "level" and "yaw turn" refer to the vehicle; the
// result is rotated back to the sensor frame before writing the YAML, so the
// controller (which works in the sensor frame) uses it unchanged.
// After the rotation the vehicle z axis must point down (accel z ~ -9.8 when level).
//
// Usage:
//   ros2 run sura_localization magnetometer_calibration
//   ros2 run sura_localization magnetometer_calibration --ros-args -p imu_mounting_rpy:="[1.5708, 0.0, 0.0]"
//   ros2 run sura_localization magnetometer_calibration --ros-args -p mode:=3d -p duration:=90.0

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sura_localization/calibration/magnetometer_fit.hpp"

namespace sura_localization
{

using calibration::FitMode;
using calibration::Matrix3;
using calibration::Vector3;

class MagnetometerCalibrationNode : public rclcpp::Node
{
public:
  MagnetometerCalibrationNode()
  : Node("magnetometer_calibration")
  {
    mag_topic_ = declare_parameter<std::string>(
      "mag_topic", "/bluerov/controller/magnetometer_broadcaster/mag");
    imu_topic_ = declare_parameter<std::string>(
      "imu_topic", "/bluerov/controller/imu_broadcaster/imu");
    const auto mode = declare_parameter<std::string>("mode", "2d");
    duration_ = declare_parameter<double>("duration", 60.0);
    max_tilt_deg_ = declare_parameter<double>("max_tilt_deg", 10.0);
    // Local magnetic inclination (dip). Used in 2D mode to estimate the z
    // offset. ~54 deg in eastern Spain; check yours at the NOAA magnetic field
    // calculator. 0 disables it.
    inclination_deg_ = declare_parameter<double>("magnetic_inclination_deg", 54.0);
    output_file_ = declare_parameter<std::string>(
      "output_file", "madgwick_magnetometer_calibration.yaml");
    controller_name_ = declare_parameter<std::string>(
      "controller_name", "/bluerov/controller/madgwick_controller");
    const auto mounting_rpy = declare_parameter<std::vector<double>>(
      "imu_mounting_rpy", {0.0, 0.0, 0.0});

    if (mounting_rpy.size() != 3 ||
      !std::all_of(mounting_rpy.begin(), mounting_rpy.end(), [](double v) {return std::isfinite(v);}))
    {
      throw std::invalid_argument("imu_mounting_rpy needs 3 finite values [roll, pitch, yaw] in rad");
    }
    mounting_rpy_ = {mounting_rpy[0], mounting_rpy[1], mounting_rpy[2]};
    sensor_to_vehicle_ =
      (Eigen::AngleAxisd(mounting_rpy[2], Vector3::UnitZ()) *
      Eigen::AngleAxisd(mounting_rpy[1], Vector3::UnitY()) *
      Eigen::AngleAxisd(mounting_rpy[0], Vector3::UnitX())).toRotationMatrix();

    if (mode != "2d" && mode != "3d") {
      throw std::invalid_argument("mode must be '2d' or '3d'");
    }
    mode_ = mode == "2d" ? FitMode::PLANAR_2D : FitMode::FULL_3D;

    mag_sub_ = create_subscription<sensor_msgs::msg::MagneticField>(
      mag_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::MagneticField::ConstSharedPtr msg) {on_mag(*msg);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg) {on_imu(*msg);});
  }

  int run()
  {
    const bool is_2d = mode_ == FitMode::PLANAR_2D;

    std::cout << "\n=== Magnetometer calibration (" << (is_2d ? "2D" : "3D") << ") ===\n"
              << "Magnetometer topic: " << mag_topic_ << "\n"
              << "IMU topic:          " << imu_topic_ << "\n"
              << std::setprecision(4) << "IMU mounting rpy:   [" << mounting_rpy_.x() << ", "
              << mounting_rpy_.y() << ", " << mounting_rpy_.z() << "] rad\n\n";

    if (!wait_for_data(10.0)) {
      std::cerr << "No data received. Is the robot running and are the broadcasters active?\n";
      return 1;
    }

    if (is_2d) {
      // The 2D fit assumes the vehicle z axis points down (accel z ~ -g when level).
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      Vector3 acceleration;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        acceleration = acceleration_;
      }
      std::cout << std::setprecision(2) << "Acceleration in vehicle frame: ["
                << acceleration.x() << ", " << acceleration.y() << ", " << acceleration.z()
                << "] (level vehicle: ~[0, 0, -9.8])\n";
      if (acceleration.z() > 0.0 && acceleration.z() > 0.5 * acceleration.norm()) {
        std::cout << "WARNING: z points up. With the vehicle level, check imu_mounting_rpy "
                  << "(roll probably has the wrong sign).\n";
      }
      std::cout << "\n";
    }

    if (is_2d) {
      std::cout
        << "Instructions:\n"
        << "  1. Keep the vehicle LEVEL (tilt > " << max_tilt_deg_ << " deg is discarded).\n"
        << "  2. Stay away from big metal objects. Thrusters at the usual power if possible.\n"
        << "  3. Rotate the vehicle slowly in yaw: 2-3 full turns in " << duration_ << " s.\n";
    } else {
      std::cout
        << "Instructions:\n"
        << "  1. Stay away from big metal objects.\n"
        << "  2. Rotate the vehicle slowly through EVERY orientation (nose up/down,\n"
        << "     both sides, upside down) during " << duration_ << " s.\n";
    }
    std::cout << "\nPress Enter to start the capture..." << std::flush;
    std::string dummy;
    std::getline(std::cin, dummy);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      samples_.clear();
      tilt_rejected_ = 0;
    }
    collecting_ = true;

    const auto start = std::chrono::steady_clock::now();
    while (rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

      std::vector<Vector3> snapshot;
      int rejected = 0;
      Vector3 acceleration;
      double tilt_deg = 0.0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = samples_;
        rejected = tilt_rejected_;
        acceleration = acceleration_;
        tilt_deg = last_tilt_deg_;
      }

      std::cout << "[" << std::fixed << std::setprecision(0) << elapsed << "/" << duration_
                << " s] samples=" << snapshot.size()
                << " coverage=" << calibration::estimate_coverage(snapshot, mode_) << "/"
                << calibration::coverage_total(mode_);
      if (is_2d) {
        std::cout << " discarded_by_tilt=" << rejected
                  << std::setprecision(2) << " | accel=[" << acceleration.x() << ", "
                  << acceleration.y() << ", " << acceleration.z() << "]"
                  << std::setprecision(1) << " tilt=" << tilt_deg << " deg";
      }
      std::cout << "\n";

      if (elapsed >= duration_) {
        break;
      }
    }
    collecting_ = false;

    std::vector<Vector3> samples;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      samples = samples_;
    }

    // Fit in the vehicle frame, then express the result in the sensor frame:
    //   m_vehicle = R * m_sensor
    //   corrected_vehicle = S * (R * m_sensor - o)
    //   corrected_sensor  = R^T * corrected_vehicle = (R^T S R) * (m_sensor - R^T o)
    // The norm is the same in both frames, so expected_norm does not change.
    auto result = calibration::fit_magnetometer(samples, mode_, inclination_deg_);
    if (result.success) {
      const Matrix3 & R = sensor_to_vehicle_;
      result.offset = R.transpose() * result.offset;
      result.soft_iron = R.transpose() * result.soft_iron * R;
    }
    if (!result.success) {
      std::cerr << "\nCalibration FAILED: " << result.message << "\n";
      return 1;
    }

    print_result(result);

    const std::string yaml = make_yaml(result, samples.size());
    std::ofstream file(output_file_);
    if (file) {
      file << yaml;
      std::cout << "\nSaved to: " << output_file_ << "\n";
    } else {
      std::cerr << "\nCould not write " << output_file_ << "\n";
    }

    std::cout << "\nCopy these values into the madgwick_controller section of "
              << "ros2_control_params.yaml:\n\n" << yaml << "\n";
    return 0;
  }

private:
  bool wait_for_data(const double timeout_sec)
  {
    const bool need_imu = mode_ == FitMode::PLANAR_2D;
    const auto end = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      if (has_mag_ && (has_imu_ || !need_imu)) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
  }

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Rotated to the vehicle frame.
    acceleration_ = sensor_to_vehicle_ * Vector3{
      msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z};

    // Tilt = angle between the measured gravity and the vehicle z axis. The sign
    // of z is ignored: only "is it level?" matters, not the z convention.
    const double norm = acceleration_.norm();
    if (std::isfinite(norm) && norm > 1.0e-6) {
      const double cos_tilt = std::clamp(std::abs(acceleration_.z()) / norm, 0.0, 1.0);
      last_tilt_deg_ = std::acos(cos_tilt) * 180.0 / M_PI;
    } else {
      last_tilt_deg_ = 180.0;
    }
    has_imu_ = true;
  }

  void on_mag(const sensor_msgs::msg::MagneticField & msg)
  {
    has_mag_ = true;
    if (!collecting_) {
      return;
    }

    // Rotated to the vehicle frame (the fit works in the vehicle frame).
    const Vector3 mag = sensor_to_vehicle_ * Vector3{
      msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z};
    std::lock_guard<std::mutex> lock(mutex_);

    if (mode_ == FitMode::PLANAR_2D) {
      if (last_tilt_deg_ > max_tilt_deg_) {
        ++tilt_rejected_;
        return;
      }
    }

    samples_.push_back(mag);
  }

  void print_result(const calibration::MagnetometerFitResult & r) const
  {
    std::cout << std::setprecision(5) << std::defaultfloat
              << "\n=== Result ===\n"
              << "Samples used:      " << r.samples_used
              << " (outliers removed: " << r.outliers_removed << ")\n"
              << "Offset (hard-iron): [" << r.offset.x() << ", " << r.offset.y() << ", "
              << r.offset.z() << "]\n"
              << "Soft-iron matrix:\n" << r.soft_iron << "\n"
              << "Expected norm:     " << r.expected_norm
              << (r.expected_norm > 0.0 ? "" : " (disturbance check disabled)") << "\n"
              << "Coverage:          " << r.coverage << "/" << r.coverage_total
              << (mode_ == FitMode::PLANAR_2D ? " sectors of 30 deg" : " octants") << "\n"
              << "Residual:          " << std::fixed << std::setprecision(2)
              << r.residual_percent << " % (good < 5 %)\n"
              << "QUALITY:           " << r.quality << "\n";

    if (r.quality == "poor") {
      std::cout << "\nThe quality is poor: repeat the capture rotating the vehicle more "
                << "slowly and completely, away from metal.\n";
    }
  }

  std::string make_yaml(const calibration::MagnetometerFitResult & r, std::size_t captured) const
  {
    const std::time_t now = std::time(nullptr);
    char date[32];
    std::strftime(date, sizeof(date), "%Y-%m-%d %H:%M:%S", std::localtime(&now));

    std::ostringstream out;
    out << std::setprecision(8);
    out << "# Magnetometer calibration for the MadgwickController\n"
        << "# date: " << date
        << " | mode: " << (mode_ == FitMode::PLANAR_2D ? "2d" : "3d")
        << " | samples: " << r.samples_used << "/" << captured
        << " | coverage: " << r.coverage << "/" << r.coverage_total
        << " | residual: " << std::fixed << std::setprecision(2) << r.residual_percent << " %"
        << " | quality: " << r.quality
        << " | imu_mounting_rpy: [" << std::setprecision(4) << mounting_rpy_.x() << ", "
        << mounting_rpy_.y() << ", " << mounting_rpy_.z() << "]";
    if (mode_ == FitMode::PLANAR_2D) {
      out << " | inclination: " << std::setprecision(1) << inclination_deg_ << " deg";
    }
    out << "\n";
    out << std::defaultfloat << std::setprecision(8);
    out << controller_name_ << ":\n"
        << "  ros__parameters:\n"
        << "    magnetometer_calibration:\n"
        << "      offset: [" << r.offset.x() << ", " << r.offset.y() << ", " << r.offset.z()
        << "]\n"
        << "      soft_iron: [";
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        out << r.soft_iron(row, col) << ((row == 2 && col == 2) ? "" : ", ");
      }
    }
    out << "]\n"
        << "      expected_norm: " << r.expected_norm << "\n";
    return out.str();
  }

  std::string mag_topic_;
  std::string imu_topic_;
  FitMode mode_{FitMode::PLANAR_2D};
  double duration_{60.0};
  double max_tilt_deg_{10.0};
  double inclination_deg_{54.0};
  std::string output_file_;
  std::string controller_name_;
  Vector3 mounting_rpy_{Vector3::Zero()};
  Matrix3 sensor_to_vehicle_{Matrix3::Identity()};  // m_vehicle = R * m_sensor

  rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mag_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  std::mutex mutex_;
  std::vector<Vector3> samples_;
  Vector3 acceleration_{Vector3::Zero()};
  double last_tilt_deg_{180.0};
  int tilt_rejected_{0};
  std::atomic<bool> has_mag_{false};
  std::atomic<bool> has_imu_{false};
  std::atomic<bool> collecting_{false};
};

}  // namespace sura_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  int exit_code = 1;
  try {
    auto node = std::make_shared<sura_localization::MagnetometerCalibrationNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() {executor.spin();});

    exit_code = node->run();

    executor.cancel();
    spinner.join();
  } catch (const std::exception & exception) {
    std::cerr << "Error: " << exception.what() << "\n";
  }

  rclcpp::shutdown();
  return exit_code;
}
