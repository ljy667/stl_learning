// P1.0 仿真接口。模型加载、关节反馈与力矩执行均可在无窗口环境使用。

#pragma once

#include <mujoco/mujoco.h>

#include <memory>

#include "p10_model.hpp"
#include "p10_sim/collision_scene.hpp"
#include "p10_sim/box_scene.hpp"
#include "p10_sim/joint_trajectory.hpp"
#include "p10_sim/mj_hw_interface.hpp"

namespace p10 {

// 直接读取构建时生成的 MJB。加载失败时抛出含模型路径的 std::runtime_error。
// 模型由返回值持有，可单独用于 CAD 验证或查看器。
ModelPtr LoadStationModel(bool full_detail);

// 持有模型和仿真状态。读写接口按 J1–J6 排列，MuJoCo 下标只在构造时解析。
// 模型使用六个单位传动比的理想力矩电机，Step() 每次推进一个模型时间步。
class Station {
 public:
  explicit Station(bool full_detail = false);
  // 接管按当前作业的箱子清单编译的场景。
  explicit Station(ModelPtr model);
  Station(Station&&) = delete;
  CollisionScene& collision() { return collision_; }
  gtsam::Pose3 ReadBoxPose(const std::string& id) const;
  MjControlSystem& controls() { return controls_; }
  // 恢复 MJCF 初始状态，并将所有控制器切回当前位置保持。
  void Reset();

  gtsam::Vector ReadPosition() const;  // rad
  gtsam::Vector ReadVelocity() const;  // rad/s

  // 根据积分后的 q 刷新运动学，读取 MJCF 法兰 site 在世界系中的实际位姿。
  gtsam::Pose3 ReadFlangePose() const;

  // 同上，读取吸盘接触面（p10_sucker_tip site）而不是法兰中心。拖拽/规划的
  // 参考点改用这个。
  gtsam::Pose3 ReadTipPose() const;

  // 读出 J1–J6 的位置限位（rad）。每行是下界、上界，无限位的轴返回 ±∞。
  gtsam::Matrix PositionLimits() const;

  // 检查目标角是否落在 MJCF 声明的行程内。非法值抛出 std::invalid_argument。
  // 对单调点到点轨迹，两端均在行程内即可保证参考轨迹全程在行程内。
  void CheckPosition(const gtsam::Vector& position) const;

  // reference 是当前仿真时刻的参考值，各分量须有限且角度须在行程内。
  // 非法参考抛出 std::invalid_argument。有效参考通过力矩控制和动力学积分更新反馈。
  // 积分后的关节读数立即有效。读取该时刻的世界位姿前需调用 mj_forward()。
  void Step(const JointReference& reference);

  // 借用指针供 MuJoCo 查看器读取和刷新场景，有效期与本实例相同。
  mjModel* model() const { return model_.get(); }
  mjData* data() const { return data_.get(); }

 private:
  ModelPtr model_;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_;
  MjControlSystem controls_;
  ControllerManager& arm_;
  CollisionScene collision_;
  int flange_site_;
  int tip_site_;
};

}  // namespace p10
