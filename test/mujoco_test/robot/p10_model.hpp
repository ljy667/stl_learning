// P1.0 的 GPMP2 运动学模型。输入是 MJCF 中 J1–J6 的关节角（rad），
// 最后一帧表示世界坐标系中的 p10_flange_center，平移单位为 m。
#pragma once

#include <gpmp2/kinematics/ArmModel.h>

#include <array>
#include <stdexcept>
#include <vector>

namespace p10 {

inline constexpr int kAxes = 6;
inline constexpr std::array<const char*, kAxes> kJointNames = {
    "J1", "J2", "J3", "J4", "J5", "J6"};

// 从 p10_station.xml 零位的六条轴线取相邻轴的公法线。a 是公法线的有符号
// 长度，d 是沿本轴的偏移，alpha 与 bias 分别是轴间扭角和 CAD 零位转角。
// J2/J3 平行，此处选 J3 原点作公法线的垂足。首帧落在 J1，末帧对齐法兰 site。
// 当前配置用于自由空间规划，碰撞球集合为空。
inline gpmp2::ArmModel MakeArmModel() {
  constexpr double tilt = 0.0000239933999954;
  gtsam::Vector a(kAxes), d(kAxes), alpha(kAxes), bias(kAxes);
  a << 0.075, 0.839999995018, 0.215000005122, -4.99439e-9, 3e-10, 0;
  d << 0.278000004079, -0.072500000271, 0.072500017829, 0.890039998364,
      -0.001200000345, -0.091338004180;
  alpha << -1.570796326795, 0, -1.570796326818, 1.570796326818, 1.570796326795, -tilt;
  bias << 0, -1.777847377663, 0.507831546056, 0, 1.270015831608, 0;
  const gtsam::Pose3 base(gtsam::Rot3::Rx(tilt),
                          gtsam::Point3(-0.560284305, -0.0184619367, 1.001978716));
  return gpmp2::ArmModel(gpmp2::Arm(kAxes, a, alpha, d, base, bias), {});
}

// 返回给定关节角对应的世界系法兰位姿，可用于从规划参考预测法兰运动。
inline gtsam::Pose3 FlangePose(const gpmp2::ArmModel& arm, const gtsam::Vector& q) {
  if (q.size() != kAxes || arm.dof() != kAxes || !q.allFinite()) {
    throw std::invalid_argument("P1.0 FK requires six finite joint angles");
  }
  std::vector<gtsam::Pose3> links;
  arm.fk_model().forwardKinematics(q, nullptr, links, nullptr);
  return links.back();
}

// 法兰中心 -> 吸盘接触面（nozzle tip）的固定偏移，与 p10_station.xml 里
// p10_sucker_tip site 的 z 分量一致（临时诊断程序扫描 part_042 吸嘴网格顶点的
// 局部 z 极值量出，和法兰中心同一局部系，两者差值是这个常量）。
inline constexpr double kFlangeToTipZ = -0.226939;

// 返回给定关节角对应的世界系吸盘接触面位姿。拖拽/规划的参考点改用这个，而不是
// FlangePose() 的法兰中心。
inline gtsam::Pose3 TipPose(const gpmp2::ArmModel& arm, const gtsam::Vector& q) {
  return FlangePose(arm, q) * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, kFlangeToTipZ));
}

}  // namespace p10
