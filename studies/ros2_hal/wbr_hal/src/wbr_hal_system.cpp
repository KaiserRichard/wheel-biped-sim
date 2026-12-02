#include "wbr_hal/wbr_hal_system.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <locale>
#include <stdexcept>

namespace wbr_hal
{
namespace
{

const auto kLogger = rclcpp::get_logger("wbr_hal");
constexpr std::array<const char *, 4> kOrientationNames{
  "orientation.x", "orientation.y", "orientation.z", "orientation.w"};
constexpr std::array<const char *, 3> kRateNames{
  "angular_velocity.x", "angular_velocity.y", "angular_velocity.z"};

double number(const std::string & text)
{
  std::size_t parsed = 0;
  const double value = std::stod(text, &parsed);
  if (!std::isfinite(value) || parsed != text.size() || value < 0.0) {
    throw std::invalid_argument("Invalid nonnegative number: " + text);
  }
  return value;
}

}

hardware_interface::CallbackReturn WbrHalSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  using Return = hardware_interface::CallbackReturn;
  if (hardware_interface::SystemInterface::on_init(info) != Return::SUCCESS) {
    return Return::ERROR;
  }
  try {
    if (info.hardware_parameters.at("backend") != "mujoco") {
      throw std::invalid_argument("Only the mujoco simulation backend is implemented");
    }
    model_path_ = info.hardware_parameters.at("model_path");
    if (info.joints.size() != kJoints.size()) {
      throw std::invalid_argument("Expected six actuated joints");
    }
    std::vector<DelayConfig> delays;
    for (std::size_t index = 0; index < kJoints.size(); ++index) {
      const auto & joint = info.joints[index];
      if (joint.name != kJoints[index] || joint.command_interfaces.size() != 1 ||
        joint.command_interfaces.front().name != hardware_interface::HW_IF_EFFORT)
      {
        throw std::invalid_argument("Unexpected effort interface for " + joint.name);
      }
      const auto key = std::string("delay_") + kJoints[index] + "_ms";
      const auto delay_ms = number(info.hardware_parameters.at(key));
      if (delay_ms > 10'000.0) {
        throw std::invalid_argument("Delay may not exceed 10 seconds: " + key);
      }
      delays.push_back({kJoints[index], std::llround(delay_ms * 1'000'000.0)});
    }
    const auto cycles = number(info.hardware_parameters.at("demo_cycles"));
    if (cycles > 1'000'000 || std::floor(cycles) != cycles) {
      throw std::invalid_argument("demo_cycles must be an integer in [0, 1000000]");
    }
    demo_cycles_ = static_cast<std::size_t>(cycles);
    log_path_ = info.hardware_parameters.at("command_age_csv");
    if (log_path_.empty()) {
      throw std::invalid_argument("command_age_csv must not be empty");
    }
    partial_log_path_ = log_path_ + ".partial";
    delay_layer_ = std::make_unique<DelayLayer>(delays);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(kLogger, "%s", error.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}

hardware_interface::CallbackReturn WbrHalSystem::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    backend_ = make_mujoco_backend(model_path_);
    state_ = backend_->state();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(kLogger, "%s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> WbrHalSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (std::size_t index = 0; index < kJoints.size(); ++index) {
    interfaces.emplace_back(kJoints[index], hardware_interface::HW_IF_POSITION, &state_.position[index]);
    interfaces.emplace_back(kJoints[index], hardware_interface::HW_IF_VELOCITY, &state_.velocity[index]);
    interfaces.emplace_back(kJoints[index], hardware_interface::HW_IF_EFFORT, &state_.effort[index]);
  }
  for (std::size_t index = 0; index < kOrientationNames.size(); ++index) {
    interfaces.emplace_back("imu", kOrientationNames[index], &state_.orientation[index]);
  }
  for (std::size_t index = 0; index < kRateNames.size(); ++index) {
    interfaces.emplace_back("imu", kRateNames[index], &state_.angular_rate[index]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> WbrHalSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t index = 0; index < kJoints.size(); ++index) {
    interfaces.emplace_back(kJoints[index], hardware_interface::HW_IF_EFFORT, &effort_command_[index]);
  }
  return interfaces;
}

hardware_interface::CallbackReturn WbrHalSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!backend_) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  log_.clear();
  log_.imbue(std::locale::classic());
  log_.open(partial_log_path_, std::ios::out | std::ios::trunc);
  log_ << "sequence,joint,value,source_time_ns,apply_time_ns,age_ns\n"
       << std::setprecision(std::numeric_limits<double>::max_digits10);
  if (!log_) {
    log_.close();
    RCLCPP_ERROR(kLogger, "Cannot open %s", partial_log_path_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  delay_layer_->reset();
  backend_->reset();
  state_ = backend_->state();
  effort_command_.fill(0.0);
  epoch_ = std::chrono::steady_clock::now();
  submissions_ = 0;
  started_ = demo_cycles_ == 0;
  finished_ = false;
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool WbrHalSystem::finish_log()
{
  log_.close();
  if (!log_) {
    RCLCPP_ERROR(kLogger, "Cannot close %s", partial_log_path_.c_str());
    return false;
  }
  std::error_code error;
  std::filesystem::rename(partial_log_path_, log_path_, error);
  if (error) {
    RCLCPP_ERROR(kLogger, "Cannot finalize command log: %s", error.message().c_str());
    return false;
  }
  finished_ = true;
  return true;
}

hardware_interface::CallbackReturn WbrHalSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (log_.is_open()) {
    if (demo_cycles_ == 0 && delay_layer_->empty()) {
      if (!finish_log()) {
        return hardware_interface::CallbackReturn::ERROR;
      }
    } else {
      log_.close();
    }
  }
  delay_layer_->reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type WbrHalSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type WbrHalSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  using Return = hardware_interface::return_type;
  if (!active_ || finished_) {
    return Return::OK;
  }
  if (!started_) {
    started_ = std::any_of(effort_command_.begin(), effort_command_.end(), [](double value) {
      return std::isfinite(value) && value != 0.0;
    });
    if (!started_) {
      return Return::OK;
    }
  }
  try {
    const auto tick = std::chrono::steady_clock::now() - epoch_;
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(tick).count();
    if (demo_cycles_ == 0 || submissions_ < demo_cycles_) {
      for (std::size_t index = 0; index < kJoints.size(); ++index) {
        const double sample = effort_command_[index];
        if (std::isinf(sample)) {
          throw std::invalid_argument("Infinite effort command");
        }
        delay_layer_->submit(kJoints[index], std::isnan(sample) ? 0.0 : sample, now_ns);
      }
      ++submissions_;
    }
    for (const auto & applied : delay_layer_->apply(now_ns)) {
      const auto joint = std::find(kJoints.begin(), kJoints.end(), applied.joint);
      backend_->set_effort(static_cast<std::size_t>(joint - kJoints.begin()), applied.value);
      log_ << applied.sequence << ',' << applied.joint << ',' << applied.value << ','
           << applied.source_time_ns << ',' << applied.apply_time_ns << ',' << applied.age_ns << '\n';
    }
    if (!log_) {
      throw std::runtime_error("Cannot write command log");
    }
    backend_->step();
    state_ = backend_->state();
    if (demo_cycles_ != 0 && submissions_ == demo_cycles_ && delay_layer_->empty()) {
      if (!finish_log()) {
        return Return::ERROR;
      }
      RCLCPP_INFO(kLogger, "Completed %zu command cycles; saved %s", submissions_, log_path_.c_str());
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(kLogger, "%s", error.what());
    return Return::ERROR;
  }
  return Return::OK;
}

}

PLUGINLIB_EXPORT_CLASS(wbr_hal::WbrHalSystem, hardware_interface::SystemInterface)
