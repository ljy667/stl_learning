// P1.0 六轴关节空间 GPMP2 轨迹。规划与采样均可在 MuJoCo 之外使用。
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include <vector>

#include "p10_model.hpp"

namespace gptraj { struct Trajectory; }

namespace p10 {

struct JointReference {
  gtsam::Vector position = gtsam::Vector::Zero(kAxes);      // J1–J6，rad
  gtsam::Vector velocity = gtsam::Vector::Zero(kAxes);      // rad/s
  gtsam::Vector acceleration = gtsam::Vector::Zero(kAxes);  // rad/s²
};

// 在起止速度为零的边界条件下，用 GTSAM 优化 GPMP2 的关节角和速度支撑点。
// 优化完成后统一缩放段时长，使连续参考满足每个轴各自的速度和加速度上限。
class JointTrajectory {
 public:
  // 所有输入向量按 J1–J6 排列。可选的 6×2 行程矩阵以 rad 表示上下界，
  // 缺少标定的轴可用 ±∞。输入非法抛出 invalid_argument，规划失败抛出
  // runtime_error。完全相同的起点和终点对应时长为零的保持指令。
  JointTrajectory(const gtsam::Vector& start, const gtsam::Vector& goal,
                  const gtsam::Vector& max_velocity, const gtsam::Vector& max_acceleration,
                  const gtsam::Matrix& position_limits = {});

  // 用世界系法兰目标建立 GPMP2 位姿因子。保留整条优化轨迹的内部支撑点，
  // 再按轴限值定时。目标未达到规划器的位姿精度时抛出 runtime_error。
  static JointTrajectory ToPose(const gpmp2::ArmModel& arm, const gtsam::Vector& start,
                                const gtsam::Pose3& target, const gtsam::Vector& max_velocity,
                                const gtsam::Vector& max_acceleration, const gtsam::Matrix& limits);

  // time 使用秒。t=0 取第一段的右侧加速度，t>=duration() 时保持目标。
  // GP 先验保证位置与速度连续，加速度在段边界取右侧值。
  JointReference Sample(double time) const;
  double duration() const { return duration_; }
  std::size_t intervals() const { return segments_.size(); }

 private:
  explicit JointTrajectory(const gtsam::Vector& start) : start_(start), goal_(start) {}
  void BuildSegments(gptraj::Trajectory& gp, const gtsam::Vector& max_velocity,
                     const gtsam::Vector& max_acceleration, const gtsam::Matrix& limits);
  // 线性 GP 条件均值的三次 Hermite 系数，以段内归一化时间 u∈[0,1] 表示。
  // 缓存后，2 ms 控制循环只求多项式及其导数。
  struct Segment {
    gtsam::Vector q, b, c, d;
  };
  gtsam::Vector start_, goal_;
  std::vector<Segment> segments_;
  double duration_ = 0.0;
};

}  // namespace p10
