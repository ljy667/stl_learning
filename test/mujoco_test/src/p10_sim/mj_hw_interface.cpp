#include "p10_sim/mj_hw_interface.hpp"

#include <algorithm>
#include <limits>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace p10 {

MjHWInterface::MjHWInterface(const mjModel& m, mjData& data, int tuple, std::string name)
    : data_(data), name_(std::move(name)) {
  const int n = m.tuple_size[tuple];
  if (n == 0) throw std::invalid_argument("Empty hardware group: " + name_);
  limits_.resize(n, 2);
  effort_command_.setZero(n);
  state_ = {gtsam::Vector::Zero(n), gtsam::Vector::Zero(n), gtsam::Vector::Zero(n)};
  for (int i = 0; i < n; ++i) {
    const int elem = m.tuple_adr[tuple] + i;
    if (m.tuple_objtype[elem] != mjOBJ_ACTUATOR) {
      throw std::invalid_argument(name_ + " must list actuators");
    }
    const int motor = m.tuple_objid[elem];
    if (m.actuator_trntype[motor] != mjTRN_JOINT || m.actuator_gear[6 * motor] != 1.0 ||
        m.actuator_dyntype[motor] != mjDYN_NONE || m.actuator_biastype[motor] != mjBIAS_NONE ||
        m.actuator_gaintype[motor] != mjGAIN_FIXED || m.actuator_gainprm[mjNGAIN * motor] != 1.0) {
      throw std::invalid_argument(name_ + " requires direct unit-gain joint motors");
    }
    const int joint = m.actuator_trnid[2 * motor];
    const char* joint_name = mj_id2name(&m, mjOBJ_JOINT, joint);
    if (!joint_name || (m.jnt_type[joint] != mjJNT_HINGE && m.jnt_type[joint] != mjJNT_SLIDE)) {
      throw std::invalid_argument(name_ + " requires named hinge or slide joints");
    }
    joints_.emplace_back(joint_name);
    axes_.push_back({m.jnt_qposadr[joint], m.jnt_dofadr[joint], motor});
    const double inf = std::numeric_limits<double>::infinity();
    limits_(i, 0) = m.jnt_limited[joint] ? m.jnt_range[2 * joint] : -inf;
    limits_(i, 1) = m.jnt_limited[joint] ? m.jnt_range[2 * joint + 1] : inf;
  }
  read();
}

const JointState& MjHWInterface::read() {
  for (size_t i = 0; i < axes_.size(); ++i) {
    const Axis& a = axes_[i];
    state_.position[i] = data_.qpos[a.qpos];
    state_.velocity[i] = data_.qvel[a.dof];
    state_.effort[i] = data_.qfrc_actuator[a.dof];  // 上一次动力学求值的轴侧驱动力。
  }
  return state_;
}

void MjHWInterface::write() {
  for (size_t i = 0; i < axes_.size(); ++i) {
    data_.ctrl[axes_[i].motor] = effort_command_[i];
  }
}

ControllerManager::ControllerManager(MjHWInterface& hardware) : hardware_(hardware) { Hold(); }

void ControllerManager::CheckVector(const gtsam::Vector& v) const {
  if (v.size() != hardware_.limits().rows() || !v.allFinite()) {
    throw std::invalid_argument(hardware_.name() + ": wrong command dimension or non-finite value");
  }
}

void ControllerManager::CheckPosition(const gtsam::Vector& q) const {
  CheckVector(q);
  const auto& lim = hardware_.limits();
  if ((q.array() < lim.col(0).array()).any() || (q.array() > lim.col(1).array()).any()) {
    throw std::invalid_argument(hardware_.name() + ": joint position outside model range");
  }
}

void ControllerManager::Hold() {
  reference_.position = hardware_.read().position;
  reference_.velocity.setZero(reference_.position.size());
  reference_.acceleration.setZero(reference_.position.size());
  hardware_.effort_command_.setZero();
  mode_ = Mode::kReference;
}

void ControllerManager::SetReference(const JointReference& ref) {
  CheckPosition(ref.position);
  CheckVector(ref.velocity);
  CheckVector(ref.acceleration);
  reference_ = ref;
  mode_ = Mode::kReference;
}

void ControllerManager::SetVelocity(const gtsam::Vector& velocity) {
  CheckVector(velocity);
  if (mode_ != Mode::kVelocity) Hold();
  reference_.velocity = velocity;
  mode_ = Mode::kVelocity;
}

void ControllerManager::SetEffort(const gtsam::Vector& effort) {
  CheckVector(effort);
  effort_ = effort;
  mode_ = Mode::kEffort;
}

void ControllerManager::update(double period, gtsam::Vector& acceleration) {
  if (mode_ == Mode::kEffort) return;
  const auto& state = hardware_.state();
  constexpr double omega = 12.0;  // 仿真误差反馈自然频率，阻尼比为 1。
  for (size_t i = 0; i < hardware_.axes_.size(); ++i) {
    double velocity = reference_.velocity[i];
    if (mode_ == Mode::kVelocity) {
      const auto& lim = hardware_.limits();
      const double next = reference_.position[i] + velocity * period;
      reference_.position[i] = std::clamp(next, lim(i, 0), lim(i, 1));
      if (next != reference_.position[i]) velocity = 0;
    }
    acceleration[hardware_.axes_[i].dof] = reference_.acceleration[i] +
        2 * omega * (velocity - state.velocity[i]) +
        omega * omega * (reference_.position[i] - state.position[i]);
  }
}

void ControllerManager::StageEffort(const gtsam::Vector& model_torque) {
  for (size_t i = 0; i < hardware_.axes_.size(); ++i) {
    hardware_.effort_command_[i] =
        mode_ == Mode::kEffort ? effort_[i] : model_torque[hardware_.axes_[i].dof];
  }
}

MjControlSystem::MjControlSystem(const mjModel& model, mjData& data)
    : model_(model), data_(data), acceleration_(model.nv), torque_(model.nv) {
  constexpr std::string_view prefix = "hardware.";
  std::set<int> claimed;
  for (int i = 0; i < model.ntuple; ++i) {
    const char* raw = mj_id2name(&model, mjOBJ_TUPLE, i);
    if (!raw || std::string_view(raw).substr(0, prefix.size()) != prefix) continue;
    std::string name(raw + prefix.size());
    if (name.empty()) throw std::invalid_argument("Missing hardware device name");
    auto hw = std::make_unique<MjHWInterface>(model, data, i, name);
    for (const auto& axis : hw->axes_) {
      if (!claimed.insert(axis.dof).second) throw std::invalid_argument("Joint claimed twice by " + name);
    }
    controllers_.emplace_back(*hw);
    hardware_.push_back(std::move(hw));
  }
}

ControllerManager& MjControlSystem::controller(const std::string& name) {
  for (auto& c : controllers_) if (c.hardware().name() == name) return c;
  throw std::out_of_range("Unknown hardware device: " + name);
}

void MjControlSystem::Reset() {
  for (auto& c : controllers_) c.Hold();
}

void MjControlSystem::SetStepCheck(std::function<void()> check) {
  backup_.resize(mj_stateSize(&model_, mjSTATE_INTEGRATION));
  check_ = std::move(check);
}

void MjControlSystem::Step() {
  if (check_) mj_getState(&model_, &data_, backup_.data(), mjSTATE_INTEGRATION);
  mj_step1(&model_, &data_);
  for (auto& hw : hardware_) hw->read();
  acceleration_.setZero();
  for (auto& c : controllers_) c.update(model_.opt.timestep, acceleration_);
  // 全部设备共享一个质量矩阵，跨组耦合项也参与力矩计算。
  mj_mulM(&model_, &data_, torque_.data(), acceleration_.data());
  for (int i = 0; i < model_.nv; ++i) torque_[i] += data_.qfrc_bias[i] - data_.qfrc_passive[i];
  for (auto& c : controllers_) c.StageEffort(torque_);
  for (auto& hw : hardware_) hw->write();
  mj_step2(&model_, &data_);
  // 碰撞候选步不提交给观察者。恢复全部积分状态（包括货箱），丢弃旧命令。
  if (check_) {
    try {
      check_();
    } catch (...) {
      mj_setState(&model_, &data_, backup_.data(), mjSTATE_INTEGRATION);
      mj_forward(&model_, &data_);
      Reset();
      throw;
    }
  }
  for (auto& hw : hardware_) hw->read();
}

}  // namespace p10
