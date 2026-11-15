/**
 *  @file  gp_traj_planner.hpp
 *  @brief GP 轨迹规划器：给定起点/终点构型，用 GPMP2 的 GP 先验解出整条轨迹
 *
 *  ── 这是干什么的 ────────────────────────────────────────────────────
 *  把「从 A 点走到 B 点」这件事，变成一个因子图优化问题：
 *
 *      未知量：  x_0..x_N（位姿，N+1 个）  v_0..v_N（速度，N+1 个）
 *      因子：    ① 端点 PriorFactor    —— 钉死起止位姿 + 起止速度
 *                ② GP 先验因子          —— 相邻状态必须满足匀速+白噪声模型
 *                ③ 关节限位因子         —— 别跑出关节范围
 *      求解：    Levenberg-Marquardt
 *
 *  解出来的不是「一串离散点」，而是一个**连续的高斯过程**：
 *  任意时刻 t 的状态都可以用 GP 插值器算出来（见 Trajectory::poseAt）。
 *  这就是 GPMP2 比普通样条插值强的地方 —— 速度和加速度天然连续。
 *
 *  ── 为什么不用余弦插值 ──────────────────────────────────────────────
 *  basic.cpp 的 P2P 用的是 s = 0.5(1-cos(πt))，它只保证起止速度为零，
 *  加速度在端点处有跳变（cos 的二阶导在 t=0 处不为零）。
 *  GP 的解等价于「最小化加速度平方积分」，是变分意义下最平滑的曲线，
 *  加速度也连续。加避障因子后也不会失去这个性质。
 *
 *  ── 与上游 gpmp2 的对应 ────────────────────────────────────────────
 *  本文件 ≈ BatchTrajOptimize3DArm 的「去掉避障」版本：
 *      gpmp2/planner/TrajUtils.cpp        initArmTrajStraightLine（初值）
 *      gpmp2/planner/BatchTrajOptimizer-inl.h  因子图组装
 *      gpmp2/planner/TrajOptimizerSetting.h    参数
 *  唯一差异：初值速度用 (q_goal-q_start)/T（正确量纲），
 *  上游用 /total_step（少除一个 dt），只是初值，不影响解。
 **/

#pragma once

#include <gpmp2/gp/GaussianProcessPriorLinear.h>
#include <gpmp2/gp/GaussianProcessInterpolatorLinear.h>
#include <gpmp2/kinematics/JointLimitFactorVector.h>

#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace gptraj {

// ============================================================
// 参数
// ============================================================
struct Options {
  /// 整条轨迹的总时长（秒）
  double total_time = 4.0;

  /// 支撑点间隔数 N —— 未知量是 N+1 个位姿 + N+1 个速度
  /// N 越大越能贴合障碍物，但优化越慢；没有障碍物时 N=20~30 足够
  int total_step = 24;

  /// Qc 的标准差。Qc = qc_sigma^2 * I 就是「加速度白噪声的功率谱密度」。
  /// 它只影响代价尺度，不改变固定端点下的轨迹形状（test5 已验证）。
  double qc_sigma = 1.0;

  /// 端点先验的 σ。越小 = 端点钉得越死。上游用 1e-4。
  double conf_prior_sigma = 1e-4;
  double vel_prior_sigma  = 1e-4;

  /// 关节限位：σ 越小限位越硬；thresh 是软边界宽度 ε
  double pos_limit_sigma  = 1e-3;
  double pos_limit_thresh = 0.02;
  bool   enforce_pos_limits = true;

  /// LM 优化器设置
  int    max_iter   = 200;
  double rel_thresh = 1e-8;
};

// ============================================================
// 结果
// ============================================================
struct Trajectory {
  bool   ok = false;
  int    dof = 0;
  int    N = 0;          ///< 间隔数，支撑点 = N+1
  double T = 0.0;        ///< 总时长
  double dt = 0.0;       ///< 支撑点间隔

  std::vector<gtsam::Vector> q;   ///< 支撑点位姿（N+1）
  std::vector<gtsam::Vector> v;   ///< 支撑点速度（N+1）

  /// Qc 噪声模型 —— 插值器要用它，必须一起存下来
  gtsam::SharedNoiseModel Qc;
  double qc_sigma = 0.0;   ///< Qc = qc_sigma^2 * I，方便显示

  double err_before = 0.0;
  double err_after  = 0.0;
  int    iterations = 0;
  std::string info;

  // ----------------------------------------------------------
  /// 连续时间查询：位姿 q(t)
  ///
  /// 用 GP 条件期望插值：
  ///     x(τ) = Λ(τ)·x_i + Ψ(τ)·x_{i+1}
  /// 端点性质保证 t 落在支撑点上时严格等于优化结果。
  gtsam::Vector poseAt(double t) const {
    gtsam::Vector out;
    poseVelAt(t, &out, nullptr);
    return out;
  }

  /// 连续时间查询：速度 v(t)
  gtsam::Vector velAt(double t) const {
    gtsam::Vector out;
    poseVelAt(t, nullptr, &out);
    return out;
  }

  /// 同时取位姿和速度（省一次插值器构造）
  void poseVelAt(double t, gtsam::Vector* qout, gtsam::Vector* vout) const {
    if (!ok || q.empty()) return;

    // 夹到 [0, T]
    if (t <= 0.0) {
      if (qout) *qout = q.front();
      if (vout) *vout = v.front();
      return;
    }
    if (t >= T) {
      if (qout) *qout = q.back();
      if (vout) *vout = v.back();
      return;
    }

    // 定位区间 i 与区间内相对时间 τ
    int i = static_cast<int>(t / dt);
    if (i >= N) i = N - 1;
    const double tau = t - static_cast<double>(i) * dt;

    // 正好在支撑点上，直接返回，避免插值引入 1e-15 级误差
    if (tau <= 1e-12) {
      if (qout) *qout = q[i];
      if (vout) *vout = v[i];
      return;
    }

    gpmp2::GaussianProcessInterpolatorLinear interp(Qc, dt, tau);
    if (qout) *qout = interp.interpolatePose(q[i], v[i], q[i + 1], v[i + 1]);
    if (vout) *vout = interp.interpolateVelocity(q[i], v[i], q[i + 1], v[i + 1]);
  }

  /// 采样成等间隔的离散轨迹（给回放/导出用）
  std::vector<gtsam::Vector> sample(double hz) const {
    std::vector<gtsam::Vector> out;
    if (!ok || hz <= 0.0) return out;
    const int n = static_cast<int>(T * hz) + 1;
    out.reserve(n);
    for (int k = 0; k < n; ++k) {
      double t = static_cast<double>(k) / hz;
      if (t > T) t = T;
      out.push_back(poseAt(t));
    }
    return out;
  }
};

// ============================================================
// 规划
// ============================================================
/**
 * @brief 用 GP 先验解一条从 q_start 到 q_goal 的轨迹
 * @param q_start    起点位姿（弧度），起止速度都强制为 0
 * @param q_goal     终点位姿（弧度）
 * @param pos_limits dof×2 矩阵，第0列下限、第1列上限（弧度）
 * @param opt        参数
 */
inline Trajectory plan(const gtsam::Vector& q_start,
                       const gtsam::Vector& q_goal,
                       const gtsam::Matrix& pos_limits,
                       const Options& opt = Options()) {
  using namespace gtsam;

  Trajectory traj;
  const int    dof = static_cast<int>(q_start.size());
  const int    N   = opt.total_step;
  const double T   = opt.total_time;
  const double dt  = T / static_cast<double>(N);

  traj.dof = dof;
  traj.N   = N;
  traj.T   = T;
  traj.dt  = dt;
  traj.qc_sigma = opt.qc_sigma;

  // ---- Qc：加速度白噪声的功率谱密度 ----
  // noiseModel::Gaussian::Covariance(M) 的 getQc 会原样返回 M，
  // 所以这里传什么矩阵，Qc 就是什么。
  traj.Qc = noiseModel::Gaussian::Covariance(
      opt.qc_sigma * opt.qc_sigma * Matrix::Identity(dof, dof));

  // ----------------------------------------------------------
  // ① 初值：直线插值 + 匀速速度（上游 initArmTrajStraightLine）
  // ----------------------------------------------------------
  Values init;
  const Vector zero = Vector::Zero(dof);
  const Vector avg_vel = (q_goal - q_start) / T;   // 正确量纲：位移/总时长

  for (int i = 0; i <= N; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(N);
    init.insert(Symbol('x', i), Vector(q_start + u * (q_goal - q_start)));
    init.insert(Symbol('v', i), Vector(avg_vel));
  }

  // ----------------------------------------------------------
  // ② 因子图
  // ----------------------------------------------------------
  NonlinearFactorGraph graph;

  const SharedNoiseModel conf_prior =
      noiseModel::Isotropic::Sigma(dof, opt.conf_prior_sigma);
  const SharedNoiseModel vel_prior =
      noiseModel::Isotropic::Sigma(dof, opt.vel_prior_sigma);
  const SharedNoiseModel pos_limit_model =
      noiseModel::Isotropic::Sigma(dof, opt.pos_limit_sigma);

  const Vector down   = pos_limits.col(0);
  const Vector up     = pos_limits.col(1);
  const Vector thresh = Vector::Constant(dof, opt.pos_limit_thresh);

  for (int i = 0; i <= N; ++i) {
    const Key kx = Symbol('x', i);
    const Key kv = Symbol('v', i);

    // --- 端点：钉死位姿和速度 ---
    if (i == 0) {
      graph.add(PriorFactor<Vector>(kx, Vector(q_start), conf_prior));
      graph.add(PriorFactor<Vector>(kv, zero, vel_prior));
    } else if (i == N) {
      graph.add(PriorFactor<Vector>(kx, Vector(q_goal), conf_prior));
      graph.add(PriorFactor<Vector>(kv, zero, vel_prior));
    }

    // --- 关节限位：每个支撑点一个一元因子 ---
    if (opt.enforce_pos_limits) {
      graph.add(gpmp2::JointLimitFactorVector(kx, pos_limit_model, down, up, thresh));
    }

    // --- GP 先验：连接 i-1 与 i（四元因子）---
    if (i > 0) {
      graph.add(gpmp2::GaussianProcessPriorLinear(
          Symbol('x', i - 1), Symbol('v', i - 1), kx, kv, dt, traj.Qc));
    }
  }

  // ----------------------------------------------------------
  // ③ 优化
  // ----------------------------------------------------------
  LevenbergMarquardtParams params;
  params.setMaxIterations(static_cast<size_t>(opt.max_iter));
  params.setRelativeErrorTol(opt.rel_thresh);
  params.setlambdaInitial(1e-2);   // 上游用 100（很保守），这里折中

  LevenbergMarquardtOptimizer optimizer(graph, init, params);

  traj.err_before = optimizer.error();
  Values result   = optimizer.optimize();
  traj.err_after  = optimizer.error();
  traj.iterations = static_cast<int>(optimizer.iterations());

  // ----------------------------------------------------------
  // ④ 取结果
  // ----------------------------------------------------------
  traj.q.resize(N + 1);
  traj.v.resize(N + 1);
  for (int i = 0; i <= N; ++i) {
    traj.q[i] = result.at<Vector>(Symbol('x', i));
    traj.v[i] = result.at<Vector>(Symbol('v', i));
  }

  // 基本自检
  const double end_err_start = (traj.q.front() - q_start).norm();
  const double end_err_goal  = (traj.q.back()  - q_goal).norm();

  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "endpoint err: start %.2e, goal %.2e", end_err_start, end_err_goal);
  traj.info = buf;
  traj.ok = std::isfinite(traj.err_after) && end_err_goal < 1e-3;

  return traj;
}

// ============================================================
// 轨迹质量自检（打印用，不影响规划）
// ============================================================
struct TrajectoryStats {
  double max_abs_vel = 0.0;       ///< 所有支撑点的最大关节速度
  int    max_vel_joint = -1;      ///< 哪个关节最快
  double max_abs_acc = 0.0;       ///< 用相邻速度差/dt 估的加速度
  double max_joint_gap = 0.0;     ///< 相邻支撑点速度差的最大值（平滑度）
  double endpoint_pos_err = 0.0;
  bool   pos_limit_ok = true;     ///< 是否所有点都在限位内
  int    worst_limit_joint = -1;
  double worst_limit_violation = 0.0;  ///< 越界量（弧度）
};

inline TrajectoryStats analyze(const Trajectory& traj, const gtsam::Matrix& pos_limits) {
  TrajectoryStats st;
  if (!traj.ok || traj.q.empty()) return st;

  for (int i = 0; i <= traj.N; ++i) {
    for (int j = 0; j < traj.dof; ++j) {
      const double av = std::fabs(traj.v[i](j));
      if (av > st.max_abs_vel) { st.max_abs_vel = av; st.max_vel_joint = j; }

      // 限位检查（不含 thresh 余量，纯几何越界）
      const double lo = pos_limits(j, 0), hi = pos_limits(j, 1);
      double viol = 0.0;
      if (traj.q[i](j) < lo) viol = lo - traj.q[i](j);
      else if (traj.q[i](j) > hi) viol = traj.q[i](j) - hi;
      if (viol > st.worst_limit_violation) {
        st.worst_limit_violation = viol;
        st.worst_limit_joint = j;
      }
    }
    if (i > 0) {
      const gtsam::Vector dv = traj.v[i] - traj.v[i - 1];
      st.max_abs_acc = std::max(st.max_abs_acc, dv.norm() / traj.dt);
      st.max_joint_gap = std::max(st.max_joint_gap, dv.cwiseAbs().maxCoeff());
    }
  }
  st.pos_limit_ok = (st.worst_limit_violation < 1e-9);
  return st;
}

}  // namespace gptraj
