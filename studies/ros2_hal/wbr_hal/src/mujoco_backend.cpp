#include "wbr_hal/backend.hpp"

#include <stdexcept>

#ifdef WBR_HAL_HAS_MUJOCO
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#endif

namespace wbr_hal
{

#ifdef WBR_HAL_HAS_MUJOCO
namespace
{

constexpr int kSubsteps = 3;
constexpr double kStepSeconds = 1.0 / 333.0;

constexpr std::array<const char *, kJoints.size()> kModelJoints{
  "left_front_motor", "right_front_motor", "left_rear_motor", "right_rear_motor",
  "left_wheel", "right_wheel"};

int require_id(const mjModel * model, int type, const std::string & name)
{
  const int id = mj_name2id(model, type, name.c_str());
  if (id < 0) {
    throw std::runtime_error("MuJoCo object not found: " + name);
  }
  return id;
}

class MujocoBackend final : public Backend
{
public:
  explicit MujocoBackend(const std::string & model_path)
  {
    if (mj_version() != mjVERSION_HEADER || mj_version() < 233) {
      throw std::runtime_error("The CAD model requires matching MuJoCo headers/library >= 2.3.3");
    }
    std::array<char, 1024> error{};
    model_.reset(
      mj_loadXML(model_path.c_str(), nullptr, error.data(), static_cast<int>(error.size())));
    if (!model_) {
      throw std::runtime_error("Cannot load MuJoCo model: " + std::string(error.data()));
    }
    const auto * model = model_.get();
    for (std::size_t index = 0; index < kJoints.size(); ++index) {
      const std::string name = kModelJoints[index];
      const int joint = require_id(model, mjOBJ_JOINT, name);
      const int actuator = require_id(model, mjOBJ_ACTUATOR, name + "_torque");
      if (model->jnt_type[joint] != mjJNT_HINGE ||
        model->actuator_trntype[actuator] != mjTRN_JOINT ||
        model->actuator_trnid[2 * actuator] != joint ||
        model->actuator_gear[6 * actuator] != 1.0)
      {
        throw std::runtime_error("Expected unit-gear hinge torque actuator: " + name);
      }
      qpos_[index] = model->jnt_qposadr[joint];
      dof_[index] = model->jnt_dofadr[joint];
      actuator_[index] = actuator;
    }
    orientation_ = sensor_address("model_base_orientation", mjSENS_FRAMEQUAT, 4);
    gyro_ = sensor_address("torso_gyro", mjSENS_GYRO, 3);
    model_->opt.timestep = kStepSeconds / kSubsteps;
    data_.reset(mj_makeData(model));
    if (!data_) {
      throw std::runtime_error("Cannot allocate MuJoCo state");
    }
    reset();
  }

  void reset() override
  {
    mj_resetData(model_.get(), data_.get());
    mj_forward(model_.get(), data_.get());
  }

  void set_effort(std::size_t index, double effort) override
  {
    data_->ctrl[actuator_.at(index)] = effort;
  }

  void step() override
  {
    const double expected_time = data_->time + kStepSeconds;
    for (int substep = 0; substep < kSubsteps; ++substep) {
      mj_step(model_.get(), data_.get());
    }
    if (std::abs(data_->time - expected_time) > 1e-9) {
      throw std::runtime_error("MuJoCo time reset during step");
    }
    mj_forward(model_.get(), data_.get());
  }

  PlantState state() const override
  {
    PlantState output;
    for (std::size_t index = 0; index < kJoints.size(); ++index) {
      output.position[index] = data_->qpos[qpos_[index]];
      output.velocity[index] = data_->qvel[dof_[index]];
      output.effort[index] = data_->qfrc_actuator[dof_[index]];
    }
    const auto * quaternion = data_->sensordata + orientation_;
    output.orientation = {quaternion[1], quaternion[2], quaternion[3], quaternion[0]};
    std::copy_n(data_->sensordata + gyro_, output.angular_rate.size(), output.angular_rate.begin());
    return output;
  }

private:
  int sensor_address(const char * name, int type, int dimension)
  {
    const int id = require_id(model_.get(), mjOBJ_SENSOR, name);
    if (model_->sensor_type[id] != type || model_->sensor_dim[id] != dimension) {
      throw std::runtime_error("Unexpected MuJoCo sensor: " + std::string(name));
    }
    return model_->sensor_adr[id];
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  std::array<int, kJoints.size()> qpos_{};
  std::array<int, kJoints.size()> dof_{};
  std::array<int, kJoints.size()> actuator_{};
  int orientation_{0};
  int gyro_{0};
};

}
#endif

std::unique_ptr<Backend> make_mujoco_backend(const std::string & model_path)
{
#ifdef WBR_HAL_HAS_MUJOCO
  return std::make_unique<MujocoBackend>(model_path);
#else
  (void)model_path;
  throw std::runtime_error("wbr_hal was built without the MuJoCo C library and headers");
#endif
}

}
