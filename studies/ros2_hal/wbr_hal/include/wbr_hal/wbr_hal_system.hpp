#ifndef WBR_HAL__WBR_HAL_SYSTEM_HPP_
#define WBR_HAL__WBR_HAL_SYSTEM_HPP_

#include "wbr_hal/backend.hpp"
#include "wbr_hal/delay_layer.hpp"

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/time.hpp>

#include <chrono>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace wbr_hal
{

class WbrHalSystem final : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(WbrHalSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool finish_log();

  PlantState state_;
  JointValues effort_command_{};
  std::unique_ptr<Backend> backend_;
  std::unique_ptr<DelayLayer> delay_layer_;
  std::chrono::steady_clock::time_point epoch_;
  std::ofstream log_;
  std::string model_path_;
  std::string log_path_;
  std::string partial_log_path_;
  std::size_t demo_cycles_{0};
  std::size_t submissions_{0};
  bool started_{false};
  bool finished_{false};
  bool active_{false};
};

}  // namespace wbr_hal

#endif  // WBR_HAL__WBR_HAL_SYSTEM_HPP_
