// 按 MJCF 的 hardware.<设备名> 执行器元组注册控制接口。所有向量的元素顺序
// 与元组一致。铰链使用 rad 和 N·m，滑动关节使用 m 和 N。
#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <functional>
#include <string>
#include <vector>

#include "p10_sim/joint_trajectory.hpp"

namespace p10 {

inline constexpr char kArmDevice[] = "p10_arm";

struct JointState {
  gtsam::Vector position, velocity, effort;
};

// 一个设备的一组单位传动比力矩电机。构造时解析地址，控制周期内按地址读写。
class MjHWInterface {
 public:
  MjHWInterface(const mjModel& model, mjData& data, int tuple, std::string name);
  const std::string& name() const { return name_; }
  const std::vector<std::string>& joints() const { return joints_; }
  const gtsam::Matrix& limits() const { return limits_; }
  const JointState& state() const { return state_; }
  const JointState& read();
  // 将本周期管理器算出的轴侧力矩提交给本设备的 MuJoCo 电机。
  void write();

 private:
  friend class ControllerManager;
  friend class MjControlSystem;
  struct Axis { int qpos, dof, motor; };
  mjData& data_;
  std::string name_;
  std::vector<Axis> axes_;
  std::vector<std::string> joints_;
  gtsam::Matrix limits_;
  JointState state_;
  gtsam::Vector effort_command_;
};

// 每个设备有独立的活动命令。设置新命令会替换上一模式。轨迹模式接收 GPMP2
// 的位置、速度和加速度，速度模式在每个物理步积分目标位置，力矩模式直接驱动电机。
class ControllerManager {
 public:
  explicit ControllerManager(MjHWInterface& hardware);
  MjHWInterface& hardware() { return hardware_; }
  const MjHWInterface& hardware() const { return hardware_; }
  void SetReference(const JointReference& ref);
  void SetVelocity(const gtsam::Vector& velocity);
  void SetEffort(const gtsam::Vector& effort);
  void Hold();
  void CheckPosition(const gtsam::Vector& position) const;

 private:
  friend class MjControlSystem;
  enum class Mode { kReference, kVelocity, kEffort };
  void update(double period, gtsam::Vector& acceleration);
  void StageEffort(const gtsam::Vector& model_torque);
  void CheckVector(const gtsam::Vector& v) const;
  MjHWInterface& hardware_;
  JointReference reference_;
  gtsam::Vector effort_;
  Mode mode_ = Mode::kReference;
};

// 全站共用一个物理时钟。一次 Step 依次读取所有设备、更新所有控制器、
// 计算耦合惯量项、写入所有电机，最后只积分一次 MuJoCo。
class MjControlSystem {
 public:
  MjControlSystem(const mjModel& model, mjData& data);
  ControllerManager& controller(const std::string& name);
  const std::vector<ControllerManager>& controllers() const { return controllers_; }
  void Step();
  void SetStepCheck(std::function<void()> check);
  // 在 mj_resetData / 外部重定位后调用，清除旧命令并锁存新姿态。
  void Reset();

 private:
  const mjModel& model_;
  mjData& data_;
  std::vector<std::unique_ptr<MjHWInterface>> hardware_;
  std::vector<ControllerManager> controllers_;
  gtsam::Vector acceleration_, torque_;
  std::function<void()> check_;
  std::vector<mjtNum> backup_;
};

}  // namespace p10
