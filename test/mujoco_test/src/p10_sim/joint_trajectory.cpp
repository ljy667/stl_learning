#include "p10_sim/joint_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "gp_traj_planner.hpp"
#include "p10_model.hpp"

namespace p10 {
namespace {

// ±∞ 表示 MJCF 未声明这一侧的行程。显式比较可同时拒绝 NaN。
bool WithinLimits(const gtsam::Vector& q, const gtsam::Matrix& limits) {
  return (q.array() >= limits.col(0).array()).all() &&
         (q.array() <= limits.col(1).array()).all();
}

gtsam::Matrix CheckedLimits(const gtsam::Vector& start, const gtsam::Vector& max_velocity,
                            const gtsam::Vector& max_acceleration, gtsam::Matrix limits) {
  for (const auto* input : {&start, &max_velocity, &max_acceleration}) {
    if (input->size() != kAxes || !input->allFinite()) {
      throw std::invalid_argument("P1.0 requires six finite entries per joint vector");
    }
  }
  if (max_velocity.minCoeff() <= 0 || max_acceleration.minCoeff() <= 0) {
    throw std::invalid_argument("Motion limits must be positive");
  }
  if (limits.rows() == 0 && limits.cols() == 0) {
    limits.resize(kAxes, 2);
    limits.col(0).setConstant(-std::numeric_limits<double>::infinity());
    limits.col(1).setConstant(std::numeric_limits<double>::infinity());
  }
  if (limits.rows() != kAxes || limits.cols() != 2 || !WithinLimits(start, limits)) {
    throw std::invalid_argument("Expected a 6x2 joint range containing start");
  }
  return limits;
}

gptraj::Options PlannerOptions(const gtsam::Matrix& limits) {
  // 固定优化时间尺度，避免短行程造成 GP 协方差病态。优化变量是各支撑点
  // 的关节角与角速度。物理执行时间在取得优化结果后，按各段实际峰值计算。
  gptraj::Options options;
  options.enforce_pos_limits = limits.array().isFinite().any();
  options.pos_limit_thresh = 0.0;
  options.conf_prior_sigma = 1e-6;
  options.vel_prior_sigma = 1e-6;
  return options;
}

}  // namespace

JointTrajectory::JointTrajectory(const gtsam::Vector& start, const gtsam::Vector& goal,
                                 const gtsam::Vector& max_velocity,
                                 const gtsam::Vector& max_acceleration,
                                 const gtsam::Matrix& position_limits)
    : start_(start), goal_(goal) {
  const auto limits = CheckedLimits(start, max_velocity, max_acceleration, position_limits);
  if (goal.size() != kAxes || !goal.allFinite() || !WithinLimits(goal, limits)) {
    throw std::invalid_argument("Expected six finite goal angles within the joint range");
  }
  if (start == goal) return;
  const auto options = PlannerOptions(limits);
  auto gp = gptraj::plan(start, goal, limits, options);
  if (!gp.ok || (gp.q.front() - start).norm() > 1e-7 || (gp.q.back() - goal).norm() > 1e-7) {
    throw std::runtime_error("GPMP2 joint planning failed: " + gp.info);
  }
  BuildSegments(gp, max_velocity, max_acceleration, limits);
}

JointTrajectory JointTrajectory::ToPose(const gpmp2::ArmModel& arm, const gtsam::Vector& start,
                                        const gtsam::Pose3& target, const gtsam::Vector& max_velocity,
                                        const gtsam::Vector& max_acceleration,
                                        const gtsam::Matrix& position_limits) {
  const auto limits = CheckedLimits(start, max_velocity, max_acceleration, position_limits);
  if (arm.dof() != kAxes || !target.matrix().allFinite()) {
    throw std::invalid_argument("Expected a P1.0 arm and a finite world-frame target");
  }
  JointTrajectory result(start);
  if (FlangePose(arm, start).equals(target, 1e-10)) return result;

  std::cout << "start from cur joints " <<start.transpose() << "\n"
      <<"target from gp" <<target << "\n";
  
  auto gp = gptraj::planToPose(start, target, limits, arm, PlannerOptions(limits));
  if (!gp.ok || (gp.q.front() - start).norm() > 1e-7) {
    throw std::runtime_error("GPMP2 pose goal not reached: " + gp.info);
  }
  result.goal_ = gp.q.back();
  if (result.goal_ != start) result.BuildSegments(gp, max_velocity, max_acceleration, limits);
  return result;
}

void JointTrajectory::BuildSegments(gptraj::Trajectory& gp, const gtsam::Vector& max_velocity,
                                    const gtsam::Vector& max_acceleration,
                                    const gtsam::Matrix& limits) {
  // 公用优化器的首末节点是高权重先验。执行接口在这两个节点使用精确指令，
  // 保留全部内部优化节点，再用同一组端点构造 GP 插值及其导数。
  gp.q.front() = start_;
  gp.q.back() = goal_;
  gp.v.front().setZero();
  gp.v.back().setZero();
  double segment_time = 0.0;
  for (int i = 0; i < gp.N; ++i) {
    const gtsam::Vector delta = gp.q[i + 1] - gp.q[i];
    const gtsam::Vector left = gp.dt * gp.v[i], right = gp.dt * gp.v[i + 1];
    Segment s{gp.q[i], left, 3 * delta - 2 * left - right, -2 * delta + left + right};
    // 三次曲线位于四个 Bézier 控制点的凸包中。一次检查即可覆盖两节点间
    // 的整个位置区间，避免把软限位因子当作硬保证。
    if (!WithinLimits(s.q, limits) || !WithinLimits(gp.q[i + 1], limits) ||
        !WithinLimits(s.q + left / 3, limits) || !WithinLimits(gp.q[i + 1] - right / 3, limits) ||
        !s.c.allFinite() || !s.d.allFinite()) {
      throw std::runtime_error("GP segment exceeds its joint range or is non-finite");
    }
    for (int j = 0; j < kAxes; ++j) {
      // 速度对 u 为二次，绝对峰值在两端或加速度零点。加速度对 u 为一次。
      double peak_v = std::max(std::abs(left[j]), std::abs(right[j]));
      if (s.d[j] != 0.0) {
        const double u = -s.c[j] / (3 * s.d[j]);
        if (u > 0.0 && u < 1.0) {
          peak_v = std::max(peak_v, std::abs(s.b[j] + u * (2 * s.c[j] + 3 * u * s.d[j])));
        }
      }
      const double peak_a = std::max(std::abs(2 * s.c[j]), std::abs(2 * s.c[j] + 6 * s.d[j]));
      segment_time = std::max({segment_time, peak_v / max_velocity[j],
                               std::sqrt(peak_a) / std::sqrt(max_acceleration[j])});
    }
    segments_.push_back(std::move(s));
  }
  duration_ = gp.N * segment_time;
  if (!(duration_ > 0.0) || !std::isfinite(duration_)) {
    throw std::runtime_error("Unrepresentable GP trajectory duration");
  }
}

JointReference JointTrajectory::Sample(double time) const {
  if (!std::isfinite(time)) throw std::invalid_argument("Sample time must be finite");
  if (time < 0 || time >= duration_) {
    return {time < 0 ? start_ : goal_, gtsam::Vector::Zero(kAxes), gtsam::Vector::Zero(kAxes)};
  }
  const double dt = duration_ / segments_.size();
  const double t = time / dt;
  const auto i = std::min(static_cast<std::size_t>(t), segments_.size() - 1);
  const double u = std::min(t - i, 1.0);
  const Segment& s = segments_[i];
  return {s.q + u * (s.b + u * (s.c + u * s.d)),
          (s.b + u * (2 * s.c + 3 * u * s.d)) / dt,
          ((2 * s.c + 6 * u * s.d) / dt) / dt};
}

}  // namespace p10
