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
#include <gpmp2/kinematics/GaussianPriorWorkspacePoseArm.h>

#include <collision/sdf_field.hpp>
#include <collision/obstacle_factor.hpp>

#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

#include <algorithm>
#include <cstdio>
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

  // ----------------------------------------------------------
  // 笛卡尔目标（只有 planToPose 用得上）
  // ----------------------------------------------------------

  /// 末端位姿因子里**平移分量**的 σ。越小越硬。
  /// 太大 → 到不了目标；太小 → 和 GP 先验打架，可能震荡。
  double goal_pose_sigma = 1e-2;

  /// 末端位姿因子里**旋转分量**的 σ（残差向量前 3 维，见
  /// GaussianPriorWorkspacePose.h 的 des_pose_.logmap 和 Pose3::ChartAtOrigin::Local，
  /// 旋转在前、平移在后）。默认与 goal_pose_sigma 相同，即保持现在的硬约束。
  /// 调大能让姿态变"软"：末端只需到位置，朝向可以被 GP 平滑先验 / 避障因子
  /// 推着偏离目标姿态——拖拽场景用它换取绕开障碍物的自由度。
  double goal_rot_sigma = 1e-2;

  /// 终点关节角先验的 σ（IK 给的初值只是兜底，允许优化器微调）
  double goal_q_prior_sigma = 0.1;

  /**
   * 笛卡尔模式（planToPose）专用的 Qc 标准差。
   *
   * ── 为什么必须和 qc_sigma 分开 ──────────────────────────────────────
   * 关节空间规划（plan）的终点是**硬先验** σ=1e-4，GP 先验再硬也只能迁就端点，
   * 所以 qc_sigma=1.0 完全够用（gp_traj_test 验证过解 == 三次 Hermite）。
   *
   * 但笛卡尔模式的终点同时挂着三个因子：
   *
   *     PriorFactor(q_goal, σ=0.1)          松关节先验（IK 兜底）
   *     GaussianPriorWorkspacePose(σ=0.01)  位姿因子（真正的目标）
   *     GaussianProcessPriorLinear(Qc)      平滑先验
   *
   * 三者是**竞争**关系，谁白化后更硬谁说了算。Qc=1.0 在 dt≈0.025 s 时
   * Q 的元素只有 ~5e-6，白化因子 √Q ≈ 2.3e-3，GP 残差被放大 400 倍 ——
   * 结果 GP 先验压过了位姿因子，末端被从目标上拉偏。
   *
   * 实测（tests/drag_param_sweep.cpp，+y 15 cm 拖拽）：
   *
   *     qc_sigma    IK 误差      GP 优化后末端误差
   *     --------    --------     ------------------
   *        1.0      1.73e-04 m      2.14e-02 m     ← 差两个数量级
   *       10.0      1.73e-04 m      1.33e-03 m
   *      100.0      1.73e-04 m      3.63e-05 m     ← 与 IK 一致
   *
   * 注意 Qc 变大不代表轨迹变"抖"：Qc 只是允许的加速度强度，
   * 起点/终点仍然固定，最小加速度能量的解依然存在。
   */
  double cart_qc_sigma = 100.0;

  /**
   * 笛卡尔模式下允许的最大关节速度（rad/s）。
   *
   * ── 为什么需要它 ────────────────────────────────────────────────────
   * 某些位形下 IK 会给出「腕部绕圈」解：J5≈0 时球腕的 J4 与 J6 轴平行，
   * 两者反向等量转动对末端几乎无影响，于是解空间里存在一条冗余方向。
   * 实测从 Home 拖 +y 15 cm，IK 解是 J4 +90°/J6 -90°：
   * 末端精度 9.1e-7 m 完全正确，但腕部白转 180°。
   *
   * 这个解在运动学上**合法**（末端轨迹是对的），不该被当成错误拒绝。
   * 但如果仍按 0.6 s 走完，J4 峰值速度会达到 3.9 rad/s，超过 170°/s 的限位。
   *
   * 所以这里按「关节需要走多远」反推最短时长：
   *
   *     Hermite 峰值速度 = 1.5 · max|Δq| / T   ⇒   T ≥ 1.5·max|Δq| / v_max
   *
   * 关节要走得远，就给它更多时间 —— 比超速冲过去安全。
   */
  double max_joint_vel = 1.5;

  /// 笛卡尔模式下总时长的硬上限（秒），防止极端绕圈解把轨迹拉得过长
  double cart_max_time = 5.0;

  // ----------------------------------------------------------
  // 避障（默认关闭，关闭时行为与之前完全一致）
  // ----------------------------------------------------------

  /// 总开关。打开后每个支撑点挂一个 ObstacleSdfFactorArm
  bool enable_obstacle = false;

  /// 距离场。**非拥有指针**，调用者保证它活得比这次规划久
  const coll::SdfField* sdf = nullptr;

  /// 避障因子的 σ。太小会压过 GP 先验让轨迹扭曲，太大躲不开。
  /// 参考值 1e-2（与位姿因子同级）
  double obs_sigma = 1e-2;

  /// 安全裕度（米）。实际阈值 = 球半径 + 这个值。
  /// 论文里 PR2 级机械臂用 ε = 0.08 m，这里取 0.05：验收要求 5 mm 硬间隙，
  /// ε 太小时安全带只有 1.5 cm，而 SDF 是 5 cm 体素、插值误差本身就在厘米量级，
  /// 梯度信号会很嘈杂，规划器几乎收不到"提前躲开"的推力。
  double obs_eps = 0.05;

  /// 是否在相邻支撑点之间再加四元插值因子。
  /// 能防住「两点都安全、中间穿过去」，代价是 linearize 时间约翻倍
  bool use_interp_obstacle = false;

  /// 每个支撑点区间内插入几个插值碰撞点。论文用 nip = 5~9（11 个支撑点覆盖
  /// 整条轨迹），我们支撑点本来就更密（24~31 个），取 2 个（τ = dt/3、2dt/3）
  /// 把有效碰撞分辨率提高约 3 倍，已经是论文量级的一半左右，开销可控。
  /// 只在 use_interp_obstacle 为真时有效。
  int obs_interp_count = 2;

  /// 判定「到达目标」的阈值
  double goal_accept_pos = 1e-3;    ///< 位置误差（米）
  double goal_accept_rot = 0.02;    ///< 姿态误差（弧度，约 1.15°）

  /// IK 求解器参数
  double ik_prior_sigma = 0.4;      ///< 正则项，处理 6 自由度解 6 维任务的冗余
  double ik_goal_sigma  = 1e-3;     ///< IK 目标位姿的 σ
  int    ik_max_iter    = 300;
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

  // ---- 笛卡尔目标相关（planToPose 时才有意义）----
  bool          has_goal_pose = false;
  gtsam::Pose3  goal_pose;
  gtsam::Vector q_goal;            ///< IK 求出的终点关节角（也是 GP 图的终点先验）
  double        goal_pos_err = 0.0;///< 优化后末端位置误差（米）
  double        goal_rot_err = 0.0;///< 优化后末端姿态误差（弧度）
  double        ik_pos_err  = 0.0; ///< 仅 IK 阶段的末端位置误差（米）
  double        ik_rot_err  = 0.0; ///< 仅 IK 阶段的末端姿态误差（弧度）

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
    if (!ok || q.empty()) {
      // ⚠ 规划失败时也必须给出**维度正确**的值。
      //   早期版本直接 return，调用方拿到默认构造的 0 维 Vector，
      //   后面 q(i) 一访问就触发 Eigen 断言（index >= 0 && index < size）。
      const int n = (dof > 0) ? dof : 6;
      if (qout) *qout = gtsam::Vector::Zero(n);
      if (vout) *vout = gtsam::Vector::Zero(n);
      return;
    }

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
// IK：给定末端位姿，解关节角
// ============================================================
/**
 * @brief 用「正则先验 + 位姿因子 + LM」解逆运动学
 *
 * 不是解析 IK，而是把 IK 当成一个小的因子图优化：
 *   · 正则项  PriorFactor(q_seed, σ)         —— 处理冗余，挑「离初值最近」的解
 *   · 位姿项  GaussianPriorWorkspacePoseArm  —— 真正的目标
 *
 * 好处：目标不可达时不会抛异常，而是给出最近可达解。
 *
 * @param q_seed  初值（一般用当前构型，得到最近的解）
 * @param pos_err 可选输出：位置误差（米）
 * @param rot_err 可选输出：姿态误差（弧度）
 */
inline gtsam::Vector solveIK(const gpmp2::ArmModel& arm_model,
                             const gtsam::Pose3& goal_pose,
                             const gtsam::Vector& q_seed,
                             const Options& opt,
                             double* pos_err = nullptr,
                             double* rot_err = nullptr,
                             const gtsam::Matrix* pos_limits = nullptr) {
  using namespace gtsam;

  const int dof = static_cast<int>(arm_model.dof());
  const Key k = Symbol('q', 0);  //Key 是变量节点的唯一 ID；因子图由【变量节点 + 因子（约束）】构成

  NonlinearFactorGraph graph;
  gtsam::Values init;
  init.insert(k, Vector(q_seed));

  graph.add(PriorFactor<Vector>(
      k, Vector(q_seed), noiseModel::Isotropic::Sigma(dof, opt.ik_prior_sigma)));

  // ⚠ 关节限位必须加。只靠「先验 + 位姿」的话，目标离种子较远时优化器
  //   会沿冗余方向绕圈：实测 J2 解出 2072°、J5 解出 1783°（11 圈），
  //   末端精度看着还行，但关节角完全不可用，后续规划会被限位因子拉回，
  //   终点误差 0.44 rad 直接判失败。
  if (pos_limits) {
    const Vector down = pos_limits->col(0);
    const Vector up   = pos_limits->col(1);
    const Vector thresh = Vector::Constant(dof, opt.pos_limit_thresh);
    graph.add(gpmp2::JointLimitFactorVector(
        k, noiseModel::Isotropic::Sigma(dof, opt.pos_limit_sigma),
        down, up, thresh));
  }
  // arm_model 是调用者的局部变量，活得比 graph 久，满足因子的引用成员要求
  graph.add(gpmp2::GaussianPriorWorkspacePoseArm(
      k, arm_model, dof - 1, goal_pose,
      noiseModel::Isotropic::Sigma(6, opt.ik_goal_sigma)));

  LevenbergMarquardtParams params;
  params.setMaxIterations(static_cast<size_t>(opt.ik_max_iter));
  params.setRelativeErrorTol(1e-12);
  params.setlambdaInitial(1e-2);
  LevenbergMarquardtOptimizer optimizer(graph, init, params);
  const Vector q = optimizer.optimize().at<Vector>(k);

  if (pos_err || rot_err) {
    std::vector<Pose3> jpx;
    arm_model.fk_model().forwardKinematics(q, nullptr, jpx, nullptr);
    const Pose3 actual = jpx[static_cast<size_t>(dof - 1)];
    if (pos_err) *pos_err = (actual.translation() - goal_pose.translation()).norm();
    if (rot_err)
      *rot_err = Rot3::Logmap(actual.rotation().between(goal_pose.rotation())).norm();
  }

  return q;
}

/**
 * @brief 分步 IK：把大位移拆成若干小步，每步以上一步的解做种子
 *
 * ── 为什么需要这个 ──────────────────────────────────────────────────
 * 从 Home（J5=0）直接对远处目标做 IK 会踩**腕部奇异**：
 * J5=0 时 J4 与 J6 轴平行，雅可比里这两列近乎线性相关，
 * 正规方程 A^T A 接近奇异，Cholesky 解出的步长会沿冗余方向乱冲。
 *
 * 实测（tests/drag_param_sweep.cpp，目标 = Home 末端 +y 15 cm）：
 *
 *     ik_prior_sigma   IK 位置误差     J4 / J6 变化量
 *     --------------   -----------     --------------
 *          0.40        1.73e-04 m      -89.8° / +89.8°
 *          0.10        2.67e-03 m      -86.7° / +86.7°
 *          0.05        9.62e-03 m      -78.0° / +78.0°
 *          0.02        4.50e-02 m        0.0° /   0.0°   ← 不绕了，但到不了
 *
 * 收紧正则只是把「绕圈」换成「够不着」，因为病根是奇异性而不是权重。
 * 真正有效的办法是把位移切小：每步只走 step_m，解始终留在种子附近，
 * 没有机会滑到 90° 以外的冗余分支上。
 *
 * @param step_m 每步的笛卡尔位移（米）。太小则迭代次数多，太大则退化为单步
 */
inline gtsam::Vector solveIKStepped(const gpmp2::ArmModel& arm_model,
                                    const gtsam::Pose3& goal_pose,
                                    const gtsam::Vector& q_seed,
                                    const Options& opt,
                                    double* pos_err = nullptr,
                                    double* rot_err = nullptr,
                                    double step_m = 0.05,
                                    const gtsam::Matrix* pos_limits = nullptr) {
  using namespace gtsam;

  const int dof = static_cast<int>(arm_model.dof());

  // 起点位姿（种子构型对应的末端位姿）
  std::vector<Pose3> jpx;
  arm_model.fk_model().forwardKinematics(q_seed, nullptr, jpx, nullptr);
  const Pose3 start = jpx[static_cast<size_t>(dof - 1)];

  const double travel = (goal_pose.translation() - start.translation()).norm();
  int steps = static_cast<int>(std::ceil(travel / std::max(step_m, 1e-3)));
  if (steps < 1)  steps = 1;
  if (steps > 20) steps = 20;   // 上限，避免一次拖太远时反复求解

  Vector q = q_seed;
  for (int s = 1; s <= steps; ++s) {
    const double u = static_cast<double>(s) / static_cast<double>(steps);
    const Pose3 mid(start.rotation().slerp(u, goal_pose.rotation()),
                    Point3(start.translation() +
                           u * (goal_pose.translation() - start.translation())));
    const bool last = (s == steps);
    q = solveIK(arm_model, mid, q, opt,
                last ? pos_err : nullptr,
                last ? rot_err : nullptr,
                pos_limits);
  }
  return q;
}

// ============================================================
// 规划（内部通用实现）
// ============================================================
/**
 * @brief 因子图组装 + 求解
 *
 * @param arm_model 非空时才启用「末端位姿因子」（需要 FK）
 * @param goal_pose 非空时才启用「末端位姿因子」
 * @param init_bias   非空时叠加到直线初值上，用来打破障碍物正好卡在起止点
 *                    连线中间时的左右/上下对称——纯直线初值对称障碍物时，
 *                    LM 没有任何「该往哪边绕」的下降方向，容易卡在一个仍
 *                    穿透的局部解上（见 planToPose 调用处的重试逻辑）。
 * @param warm_start  非空时直接用它的 q/v 做初值（支撑点数需匹配），忽略
 *                    上面的直线插值和 init_bias——用于避障代价松紧迭代：
 *                    先用很软的 obs_eps/obs_sigma 求一次粗解，再拿这个粗解
 *                    当种子，换回正常代价收紧成贴着安全边界的精确解。
 *
 * 两者都为空 = 纯关节空间规划（原来的 plan 行为）。
 */
inline Trajectory planImpl(const gtsam::Vector& q_start,
                           const gtsam::Vector& q_goal,
                           const gtsam::Matrix& pos_limits,
                           const gpmp2::ArmModel* arm_model,
                           const gtsam::Pose3* goal_pose,
                           const Options& opt,
                           const gtsam::Vector* init_bias = nullptr,
                           const Trajectory* warm_start = nullptr) {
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
  traj.q_goal = q_goal;
  if (goal_pose) {
    traj.has_goal_pose = true;
    traj.goal_pose = *goal_pose;
  }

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

  const bool use_warm_start = warm_start && static_cast<int>(warm_start->q.size()) == N + 1 &&
                             static_cast<int>(warm_start->v.size()) == N + 1;
  for (int i = 0; i <= N; ++i) {
    if (use_warm_start) {
      init.insert(Symbol('x', i), Vector(warm_start->q[i]));
      init.insert(Symbol('v', i), Vector(warm_start->v[i]));
      continue;
    }
    const double u = static_cast<double>(i) / static_cast<double>(N);
    Vector qi = q_start + u * (q_goal - q_start);
    // sin(pi*u)：两端为零（不冲击端点硬先验），中点最大——人为把直线
    // 掰弯一点，让优化器从一个已经不对称的构型出发。
    if (init_bias) qi += std::sin(M_PI * u) * (*init_bias);
    init.insert(Symbol('x', i), Vector(qi));
    init.insert(Symbol('v', i), Vector(avg_vel));
  }

  // ----------------------------------------------------------
  // ② 因子图
  // ----------------------------------------------------------
  NonlinearFactorGraph graph;

  const SharedNoiseModel conf_prior =
      noiseModel::Isotropic::Sigma(dof, opt.conf_prior_sigma);
  // 笛卡尔模式下，终点关节角只作为「兜底先验」（IK 给的值），σ 放得很松，
  // 让末端位姿因子去主导终点位置。否则两者会互相打架。
  const SharedNoiseModel conf_prior_loose =
      noiseModel::Isotropic::Sigma(dof, opt.goal_q_prior_sigma);
  const SharedNoiseModel vel_prior =
      noiseModel::Isotropic::Sigma(dof, opt.vel_prior_sigma);
  const SharedNoiseModel pos_limit_model =
      noiseModel::Isotropic::Sigma(dof, opt.pos_limit_sigma);

  // 避障因子的噪声模型：维度 = 球数（每个球一维标量残差）
  const bool use_obs = opt.enable_obstacle && (opt.sdf != nullptr) && (arm_model != nullptr);
  const int  n_sph = use_obs ? static_cast<int>(arm_model->nr_body_spheres()) : 0;
  const SharedNoiseModel obs_model =
      use_obs ? noiseModel::Isotropic::Sigma(n_sph, opt.obs_sigma) : nullptr;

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
      if (arm_model && goal_pose) {
        // 笛卡尔模式：终点关节角用松先验兜底 + 末端位姿因子作为真正目标。
        // 这一步就是「方案 B」的核心 —— 不需要先精确 IK 再规划，
        // 位姿误差直接作为因子进入同一个优化问题。
        //
        // 这个关节角先验只在**不避障**时才加。P10 是刚好 6 轴、非冗余臂，
        // 末端位姿因子本身已经把终点唯一钉死（直到 goal_pose_sigma 允许的
        // 那点误差裕量），这个先验的作用只是在数值上「选中」IK 给出的那个
        // 分支、防止病态。一旦避障因子介入，它就变成「拉着终点往 IK 没考虑
        // 障碍物时选的那个构型跑」，和避障因子对着干——有多少裕量就有多少
        // 被这个先验占掉，等于白白削弱避障。所以 use_obs 时直接不加这条。
        if (!use_obs) graph.add(PriorFactor<Vector>(kx, Vector(q_goal), conf_prior_loose));
        // 残差顺序是 [旋转(3), 平移(3)]（Pose3::ChartAtOrigin::Local），
        // 两个分量分开配 σ，才能让姿态单独变软而不影响位置精度。
        Vector6 goal_pose_sigmas;
        goal_pose_sigmas.head<3>().setConstant(opt.goal_rot_sigma);
        goal_pose_sigmas.tail<3>().setConstant(opt.goal_pose_sigma);
        graph.add(gpmp2::GaussianPriorWorkspacePoseArm(
            kx, *arm_model, dof - 1, *goal_pose,
            noiseModel::Diagonal::Sigmas(goal_pose_sigmas)));
      } else {
        graph.add(PriorFactor<Vector>(kx, Vector(q_goal), conf_prior));
      }
      graph.add(PriorFactor<Vector>(kv, zero, vel_prior));
    }                                   

    // --- 关节限位：每个支撑点一个一元因子 ---
    if (opt.enforce_pos_limits) {
      graph.add(gpmp2::JointLimitFactorVector(kx, pos_limit_model, down, up, thresh));
    }

    // --- 避障：每个支撑点一个一元因子（残差维度 = 球数）---
    if (use_obs) {
      graph.add(coll::ObstacleSdfFactorArm(
          kx, *arm_model, *opt.sdf, opt.obs_eps, obs_model));
    }

    // --- GP 先验：连接 i-1 与 i（四元因子）---
    if (i > 0) {
      graph.add(gpmp2::GaussianProcessPriorLinear(
          Symbol('x', i - 1), Symbol('v', i - 1), kx, kv, dt, traj.Qc));

      // --- 避障：相邻支撑点之间插值检查 ---
      // 支撑点都安全不代表中间安全（细柱子可以从两点之间穿过去）。
      // 按 obs_interp_count 在区间内均匀插点（论文 nip），每个点一个四元因子。
      if (use_obs && opt.use_interp_obstacle) {
        const int nip = std::max(1, opt.obs_interp_count);
        for (int k = 1; k <= nip; ++k) {
          graph.add(coll::ObstacleSdfFactorGPArm(
              Symbol('x', i - 1), Symbol('v', i - 1), kx, kv,
              *arm_model, *opt.sdf, opt.obs_eps, obs_model, traj.Qc, dt,
              dt * static_cast<double>(k) / static_cast<double>(nip + 1)));
        }
      }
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

  // ----------------------------------------------------------
  // ④ 自检
  // ----------------------------------------------------------
  const double end_err_start = (traj.q.front() - q_start).norm();

  char buf[320];
  if (arm_model && goal_pose) {
    // 用 FK 独立复核末端是否真的到了目标（不依赖因子内部残差）
    std::vector<Pose3> jpx;
    arm_model->fk_model().forwardKinematics(traj.q.back(), nullptr, jpx, nullptr);
    const Pose3 actual = jpx[static_cast<size_t>(dof - 1)];
    traj.goal_pos_err = (actual.translation() - goal_pose->translation()).norm();
    traj.goal_rot_err =
        Rot3::Logmap(actual.rotation().between(goal_pose->rotation())).norm();

    std::snprintf(buf, sizeof(buf),
                  "endpoint err: start %.2e, goal pos %.2e m / rot %.4f deg",
                  end_err_start, traj.goal_pos_err, traj.goal_rot_err * 180.0 / M_PI);
    traj.ok = std::isfinite(traj.err_after) &&
              traj.goal_pos_err < opt.goal_accept_pos &&
              traj.goal_rot_err < opt.goal_accept_rot;
  } else {
    const double end_err_goal = (traj.q.back() - q_goal).norm();
    std::snprintf(buf, sizeof(buf),
                  "endpoint err: start %.2e, goal %.2e", end_err_start, end_err_goal);
    traj.ok = std::isfinite(traj.err_after) && end_err_goal < 1e-3;
  }
  traj.info = buf;

  return traj;
}

// ============================================================
// 对外入口 1：关节空间规划（原来的行为，签名不变）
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
  return planImpl(q_start, q_goal, pos_limits, nullptr, nullptr, opt);
}

/**
 * @brief 关节空间规划 + 避障（需要传入机器人模型来算球心）
 *
 * 和 plan() 的区别只有一点：这里能挂避障因子，因为避障需要
 * `ArmModel::sphereCenters()`，而 plan() 的签名里没有机器人模型。
 *
 * 使用前必须设：
 *      opt.enable_obstacle = true;
 *      opt.sdf = &field;            // 生命周期要覆盖整次规划
 *
 * @param arm_model 机器人模型（提供碰撞球），必须活得比因子图久
 */
inline Trajectory planWithObstacle(const gtsam::Vector& q_start,
                                   const gtsam::Vector& q_goal,
                                   const gtsam::Matrix& pos_limits,
                                   const gpmp2::ArmModel& arm_model,
                                   const Options& opt = Options()) {
  return planImpl(q_start, q_goal, pos_limits, &arm_model, nullptr, opt);
}

// ============================================================
// 对外入口 2：笛卡尔目标规划（方案 B）
// ============================================================
/**
 * @brief 给末端一个 Pose3 目标，直接解出整条轨迹（不需要先手动 IK）
 *
 * 流程：
 *   ① solveIK 求出终点关节角 q_goal（用 q_start 做种子 → 最近的解）
 *   ② 组装因子图：
 *        起点 PriorFactor(q_start, 硬)
 *        终点 PriorFactor(q_goal, 松) + GaussianPriorWorkspacePoseArm(goal_pose, 紧)
 *        每个支撑点 JointLimitFactorVector
 *        相邻支撑点 GaussianProcessPriorLinear
 *   ③ LM 求解
 *
 * 和「先 IK 再关节规划」的区别：
 *   IK 出的 q_goal 只是初值/兜底，末端位姿才是优化目标。
 *   所以即使 IK 有残余误差，最终轨迹仍会被位姿因子拉到位姿上；
 *   而且整条轨迹的平滑性由 GP 先验保证，不会因为 IK 跳解而突变。
 *
 * @param q_start    起点关节角（弧度）
 * @param goal_pose  末端目标位姿（相对 base_link）
 * @param pos_limits dof×2 位置限位
 * @param arm_model  机器人模型（提供 FK），必须活得比返回的轨迹久
 * @param opt        参数
 * @param init_bias  见 planImpl 同名参数：非空时打破直线初值的对称性，
 *                  用于避障重试（调用方发现障碍物正好卡在直线路径中间时传入）
 * @param warm_start 见 planImpl 同名参数：非空时忽略 init_bias，直接用这条
 *                  轨迹的 q/v 做初值——用于避障代价松紧迭代的「紧」阶段，
 *                  拿「松」阶段的粗解当种子
 * @param ik_seed    非空时只影响 IK 从哪个构型出发解（不影响轨迹起点仍是
 *                  q_start）——同一个目标位姿，IK 分步行走的种子不同，可能
 *                  收敛到不同的肘部/腕部分支。终点构型本身被障碍物卡住时，
 *                  换分支比在同一分支里调初值更有效。缺省（nullptr）等价于
 *                  用 q_start 当种子，和原来行为一致。
 */
inline Trajectory planToPose(const gtsam::Vector& q_start,
                             const gtsam::Pose3& goal_pose,
                             const gtsam::Matrix& pos_limits,
                             const gpmp2::ArmModel& arm_model,
                             const Options& opt = Options(),
                             const gtsam::Vector* init_bias = nullptr,
                             const Trajectory* warm_start = nullptr,
                             const gtsam::Vector* ik_seed = nullptr);

/**
 * @brief planToPose 的「已算好 IK」版本：q_goal 由调用方提供，跳过 IK 求解
 *
 * 动机：同一次拖拽规划里，ToPose 的重试梯级会拿同一个目标位姿反复调用
 * planToPose（空旷试一次、避障图试一次、几何偏置、续算、盲猜兜底……），
 * 而 IK 每调用一次都要重跑 solveIKStepped（最多 20 个子步 × 300 次 LM），
 * 结果是同一个 q_goal 被算了 6~8 遍，实测把规划时间拖到接近一分钟。
 * 调用方先算一次 IK，把结果喂进来，其余尝试直接复用。
 *
 * ik_pos_err / ik_rot_err 只是回填到返回的 Trajectory 里供诊断，不参与优化。
 */
inline Trajectory planToPoseFromGoal(const gtsam::Vector& q_start,
                                     const gtsam::Vector& q_goal,
                                     const gtsam::Pose3& goal_pose,
                                     const gtsam::Matrix& pos_limits,
                                     const gpmp2::ArmModel& arm_model,
                                     const Options& opt,
                                     const gtsam::Vector* init_bias,
                                     const Trajectory* warm_start,
                                     double ik_pos_err,
                                     double ik_rot_err) {
  // ② + ③ GP 图优化（末端位姿因子叠加在终点上）
  //
  // Qc 换成笛卡尔专用值：见 Options::cart_qc_sigma 的注释。
  // 用 qc_sigma 会让 GP 先验压过位姿因子，末端到不了目标。
  Options cart_opt = opt;
  cart_opt.qc_sigma = opt.cart_qc_sigma;

  // 按关节行程反推最短时长，避免腕部绕圈解在短时间内超速
  // （Hermite 峰值速度 = 1.5·max|Δq|/T，见 Options::max_joint_vel）
  const double max_dq = (q_goal - q_start).cwiseAbs().maxCoeff();
  if (opt.max_joint_vel > 1e-9) {
    const double t_need = 1.5 * max_dq / opt.max_joint_vel;
    if (cart_opt.total_time < t_need)
      cart_opt.total_time = std::min(t_need, opt.cart_max_time);
  }

  Trajectory traj =
      planImpl(q_start, q_goal, pos_limits, &arm_model, &goal_pose, cart_opt, init_bias, warm_start);

  // 把 IK 阶段的结果也记下来，方便对比「IK 单独做」和「GP 一起做」
  traj.ik_pos_err = ik_pos_err;
  traj.ik_rot_err = ik_rot_err;
  return traj;
}

inline Trajectory planToPose(const gtsam::Vector& q_start,
                             const gtsam::Pose3& goal_pose,
                             const gtsam::Matrix& pos_limits,
                             const gpmp2::ArmModel& arm_model,
                             const Options& opt,
                             const gtsam::Vector* init_bias,
                             const Trajectory* warm_start,
                             const gtsam::Vector* ik_seed) {
  // ① IK 求终点关节角（分步，避开腕部奇异导致的冗余漂移）
  double ik_pos = 0.0, ik_rot = 0.0;
  gtsam::Vector q_goal =
      solveIKStepped(arm_model, goal_pose, ik_seed ? *ik_seed : q_start, opt, &ik_pos, &ik_rot,
                     0.05, &pos_limits);
  return planToPoseFromGoal(q_start, q_goal, goal_pose, pos_limits, arm_model, opt,
                            init_bias, warm_start, ik_pos, ik_rot);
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
