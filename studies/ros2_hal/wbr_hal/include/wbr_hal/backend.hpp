#ifndef WBR_HAL__BACKEND_HPP_
#define WBR_HAL__BACKEND_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>

namespace wbr_hal
{

inline constexpr std::array<const char *, 6> kJoints{
  "hip_front_left", "hip_front_right", "hip_rear_left", "hip_rear_right",
  "wheel_left", "wheel_right"};
using JointValues = std::array<double, kJoints.size()>;

struct PlantState
{
  JointValues position{};
  JointValues velocity{};
  JointValues effort{};
  std::array<double, 4> orientation{0.0, 0.0, 0.0, 1.0};
  std::array<double, 3> angular_rate{};
};

class Backend
{
public:
  virtual ~Backend() = default;
  virtual void reset() = 0;
  virtual void set_effort(std::size_t index, double effort) = 0;
  virtual void step() = 0;
  virtual PlantState state() const = 0;
};

std::unique_ptr<Backend> make_mujoco_backend(const std::string & model_path);

}

#endif
