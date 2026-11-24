#pragma once

#include <mujoco/mujoco.h>
#include <cstdlib>
#include <type_traits>
#include "simulation_delay.h"

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/dds_wrapper/robots/go2/go2.h>
#include <unitree/dds_wrapper/robots/g1/g1.h>

#include "param.h"
#include "physics_joystick.h"

#define MOTOR_SENSOR_NUM 3

class UnitreeSDK2BridgeBase {
public:
  virtual ~UnitreeSDK2BridgeBase() = default;
  virtual void applyControl() = 0;
  virtual void publishState() = 0;
  static bool synchronizedPd() {
    const char* value = std::getenv("UNITREE_MUJOCO_SYNC_PD");
    return value && std::string(value) == "1";
  }
  UnitreeSDK2BridgeBase(mjModel* model, mjData* data)
    : mj_model_(model), mj_data_(data) {
    _check_sensor();
    if (param::config.print_scene_information == 1) {
      printSceneInformation();
    }
    if (param::config.use_joystick == 1) {
      if (param::config.joystick_type == "xbox") {
        joystick = std::make_shared<XBoxJoystick>(
            param::config.joystick_device, param::config.joystick_bits);
      } else if (param::config.joystick_type == "switch") {
        joystick = std::make_shared<SwitchJoystick>(
            param::config.joystick_device, param::config.joystick_bits);
      } else {
        std::cerr << "Unsupported joystick type: " << param::config.
            joystick_type << std::endl;
        exit(EXIT_FAILURE);
      }
    }

  }

  void printSceneInformation() {
    auto printObjects = [this](const char* title, int count, int type,
                               auto getIndex) {
      std::cout << "<<------------- " << title << " ------------->> " <<
          std::endl;
      for (int i = 0; i < count; i++) {
        const char* name = mj_id2name(mj_model_, type, i);
        if (name) {
          std::cout << title << "_index: " << getIndex(i) << ", " << "name: " <<
              name;
          if (type == mjOBJ_SENSOR) {
            std::cout << ", dim: " << mj_model_->sensor_dim[i];
          }
          std::cout << std::endl;
        }
      }
      std::cout << std::endl;
    };

    printObjects("Link", mj_model_->nbody, mjOBJ_BODY, [](int i) { return i; });
    printObjects("Joint", mj_model_->njnt, mjOBJ_JOINT,
                 [](int i) { return i; });
    printObjects("Actuator", mj_model_->nu, mjOBJ_ACTUATOR,
                 [](int i) { return i; });

    int sensorIndex = 0;
    printObjects("Sensor", mj_model_->nsensor, mjOBJ_SENSOR, [&](int i) {
      int currentIndex = sensorIndex;
      sensorIndex += mj_model_->sensor_dim[i];
      return currentIndex;
    });
  }

protected:
  int num_motor_ = 0;
  int dim_motor_sensor_ = 0;

  mjData* mj_data_;
  mjModel* mj_model_;

  int have_imu_ = false;
  int have_frame_sensor_ = false;
  bool have_touch_sensor_ = false;

  std::shared_ptr<unitree::common::UnitreeJoystick> joystick = nullptr;

  void _check_sensor() {
    num_motor_ = mj_model_->nu;
    dim_motor_sensor_ = MOTOR_SENSOR_NUM * num_motor_;

    for (int i = dim_motor_sensor_; i < mj_model_->nsensor; i++) {
      const char* name = mj_id2name(mj_model_, mjOBJ_SENSOR, i);
      if (strcmp(name, "imu_quat") == 0) {
        have_imu_ = true;
      }
      if (strcmp(name, "frame_pos") == 0) {
        have_frame_sensor_ = true;
      }
      if (strstr(name, "touch") != nullptr) {
        have_touch_sensor_ = true;
      }
    }
  }
};

template <typename LowCmd_t, typename LowState_t>
class RobotBridge : public UnitreeSDK2BridgeBase {
  using HighState_t = unitree::robot::go2::publisher::SportModeState;
  using WirelessController_t =
  unitree::robot::go2::publisher::WirelessController;
  using CommandMessage = typename LowCmd_t::MsgType;
  using StateMessage = typename LowState_t::MsgType;
  using HighMessage = typename HighState_t::MsgType;

protected:
  // 触摸传感器处理的虚函数，子类可以重写
  virtual void processTouchSensors() {
    // 默认实现为空，适用于没有触摸传感器的机器人
  }

public:
  RobotBridge(mjModel* model, mjData* data) : UnitreeSDK2BridgeBase(
      model, data),
      command_delay_ms_(simulation_delay::milliseconds("UNITREE_MUJOCO_COMMAND_DELAY_MS")),
      state_delay_ms_(simulation_delay::milliseconds("UNITREE_MUJOCO_STATE_DELAY_MS")),
      command_queue_(command_delay_ms_/1000), state_queue_(state_delay_ms_/1000),
      high_queue_(state_delay_ms_/1000) {
    if ((command_delay_ms_ > 0 || state_delay_ms_ > 0) && !synchronizedPd())
      throw std::invalid_argument("Simulation delay requires UNITREE_MUJOCO_SYNC_PD=1");
    std::cout << "SIM_DELAY: command_ms=" << command_delay_ms_
              << " state_ms=" << state_delay_ms_
              << " clock=simulation step_ms=" << model->opt.timestep*1000
              << "; command sampled before physics; state captured after physics; local PD uses current q/v"
              << std::endl;
    simulation_delay::installStateDropoutSignal();
    if (simulation_delay::stateDropoutSignalEnabled())
      std::cout << "STATE_DROPOUT_SIGNAL: enabled (SIGUSR1 toggles LowState publication)" << std::endl;
    lowcmd = std::make_shared<LowCmd_t>("rt/lowcmd");
    lowstate = std::make_unique<LowState_t>();
    lowstate->joystick = joystick;
    highstate = std::make_unique<HighState_t>();
    wireless_controller = std::make_unique<WirelessController_t>();
    wireless_controller->joystick = joystick;
    if (!synchronizedPd()) thread_ = std::make_shared<unitree::common::RecurrentThread>(
        "unitree_bridge", UT_CPU_ID_NONE, 1000,
        std::bind(&RobotBridge::run, this));
  }

  void run() {
    if (!mj_data_) return;
    applyControl();
    publishState();
  }

  void applyControl() override {
    if (!mj_data_) return;
    CommandMessage incoming{};
    {
      std::lock_guard<std::mutex> lock(lowcmd->mutex_);
      incoming = lowcmd->msg_;
    }
    // Delay the full host command. PD still runs on current motor-local state.
    // This is delay from bridge sampling, not from the DDS callback timestamp.
    if (!command_queue_.update(mj_data_->time, incoming, active_command_)) {
      for (int i=0; i<num_motor_; ++i) mj_data_->ctrl[i]=0;
      return;
    }
    for (int i = 0; i < num_motor_; ++i) {
      const auto& command = active_command_.motor_cmd()[i];
      const int joint = mj_model_->actuator_trnid[2 * i];
      const double q = synchronizedPd()
          ? mj_data_->qpos[mj_model_->jnt_qposadr[joint]] : mj_data_->sensordata[i];
      const double dq = synchronizedPd()
          ? mj_data_->qvel[mj_model_->jnt_dofadr[joint]] : mj_data_->sensordata[i + num_motor_];
      mj_data_->ctrl[i] = command.tau() + command.kp() * (command.q() - q)
                         + command.kd() * (command.dq() - dq);
    }
  }

  void publishState() override {
    if (!mj_data_) return;
    if (lowstate->joystick) lowstate->joystick->update();
    // lowstate
    if (lowstate->trylock()) {
      for (int i(0); i < num_motor_; i++) {
        lowstate->msg_.motor_state()[i].q() = mj_data_->sensordata[i];
        lowstate->msg_.motor_state()[i].dq() = mj_data_->sensordata[
          i + num_motor_];
        lowstate->msg_.motor_state()[i].tau_est() = mj_data_->sensordata[
          i + 2 * num_motor_];
      }
      if (have_frame_sensor_) {
        lowstate->msg_.imu_state().quaternion()[0] = mj_data_->sensordata[
          dim_motor_sensor_ + 0];
        lowstate->msg_.imu_state().quaternion()[1] = mj_data_->sensordata[
          dim_motor_sensor_ + 1];
        lowstate->msg_.imu_state().quaternion()[2] = mj_data_->sensordata[
          dim_motor_sensor_ + 2];
        lowstate->msg_.imu_state().quaternion()[3] = mj_data_->sensordata[
          dim_motor_sensor_ + 3];

        double w = lowstate->msg_.imu_state().quaternion()[0];
        double x = lowstate->msg_.imu_state().quaternion()[1];
        double y = lowstate->msg_.imu_state().quaternion()[2];
        double z = lowstate->msg_.imu_state().quaternion()[3];

        lowstate->msg_.imu_state().rpy()[0] = atan2(
            2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
        lowstate->msg_.imu_state().rpy()[1] = asin(2 * (w * y - z * x));
        lowstate->msg_.imu_state().rpy()[2] = atan2(
            2 * (w * z + x * y), 1 - 2 * (y * y + z * z));

        lowstate->msg_.imu_state().gyroscope()[0] = mj_data_->sensordata[
          dim_motor_sensor_ + 4];
        lowstate->msg_.imu_state().gyroscope()[1] = mj_data_->sensordata[
          dim_motor_sensor_ + 5];
        lowstate->msg_.imu_state().gyroscope()[2] = mj_data_->sensordata[
          dim_motor_sensor_ + 6];

        lowstate->msg_.imu_state().accelerometer()[0] = mj_data_->sensordata[
          dim_motor_sensor_ + 7];
        lowstate->msg_.imu_state().accelerometer()[1] = mj_data_->sensordata[
          dim_motor_sensor_ + 8];
        lowstate->msg_.imu_state().accelerometer()[2] = mj_data_->sensordata[
          dim_motor_sensor_ + 9];
      }

      if (have_touch_sensor_) {
        processTouchSensors();
      }

      if (synchronizedPd()) lowstate->msg_.tick() = static_cast<uint32_t>(std::llround(mj_data_->time*1000));
      StateMessage outgoing{};
      const bool dropout = simulation_delay::stateDropoutActive();
      if (dropout != dropout_reported_) {
        dropout_reported_ = dropout;
        std::cout << "STATE_DROPOUT: " << (dropout ? "begin" : "end")
                  << " sim_time=" << mj_data_->time << std::endl;
      }
      if (state_queue_.update(mj_data_->time, lowstate->msg_, outgoing) && !dropout) {
        lowstate->msg_ = outgoing;
        lowstate->unlockAndPublish();
      } else {
        lowstate->unlock();
      }
    }
    // highstate
    if (have_frame_sensor_ && highstate->trylock()) {
      highstate->msg_.position()[0] = mj_data_->sensordata[
        dim_motor_sensor_ + 10];
      highstate->msg_.position()[1] = mj_data_->sensordata[
        dim_motor_sensor_ + 11];
      highstate->msg_.position()[2] = mj_data_->sensordata[
        dim_motor_sensor_ + 12];
      highstate->msg_.velocity()[0] = mj_data_->sensordata[
        dim_motor_sensor_ + 13];
      highstate->msg_.velocity()[1] = mj_data_->sensordata[
        dim_motor_sensor_ + 14];
      highstate->msg_.velocity()[2] = mj_data_->sensordata[
        dim_motor_sensor_ + 15];
      HighMessage outgoing{};
      if (high_queue_.update(mj_data_->time, highstate->msg_, outgoing)) {
        highstate->msg_ = outgoing;
        highstate->unlockAndPublish();
      } else {
        highstate->unlock();
      }
    }
    // wireless_controller
    if (wireless_controller->joystick) {
      wireless_controller->unlockAndPublish();
    }
  }

  std::unique_ptr<HighState_t> highstate;
  std::unique_ptr<WirelessController_t> wireless_controller;
  std::shared_ptr<LowCmd_t> lowcmd;
  std::unique_ptr<LowState_t> lowstate;

private:
  double command_delay_ms_, state_delay_ms_;
  bool dropout_reported_ = false;
  simulation_delay::Queue<CommandMessage> command_queue_;
  simulation_delay::Queue<StateMessage> state_queue_;
  simulation_delay::Queue<HighMessage> high_queue_;
  CommandMessage active_command_{};
  unitree::common::RecurrentThreadPtr thread_;
};

class Go2Bridge : public RobotBridge<
      unitree::robot::go2::subscription::LowCmd,
      unitree::robot::go2::publisher::LowState> {
public:
  Go2Bridge(mjModel* model, mjData* data)
    : RobotBridge(model, data) {}

protected:
  void processTouchSensors() override {
    if (have_touch_sensor_) {
      lowstate->msg_.foot_force()[0] = mj_data_->sensordata[
        dim_motor_sensor_ + 16];
      lowstate->msg_.foot_force()[1] = mj_data_->sensordata[
        dim_motor_sensor_ + 17];
      lowstate->msg_.foot_force()[2] = mj_data_->sensordata[
        dim_motor_sensor_ + 18];
      lowstate->msg_.foot_force()[3] = mj_data_->sensordata[
        dim_motor_sensor_ + 19];
    }
  }
};

using G1Bridge = RobotBridge<unitree::robot::g1::subscription::LowCmd,
                             unitree::robot::g1::publisher::LowState>;
