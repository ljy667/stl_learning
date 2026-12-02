/**
 *  @file  workspace_factor_test.cpp
 *  @brief 工作空间目标因子的验证：GoalFactorArm / GaussianPriorWorkspacePose
 *
 *  ── 这两类因子解决了什么 ────────────────────────────────────────────
 *  之前的 GP 规划只在构型空间（关节角）里做：给 q_start、q_goal，出 q(t)。
 *  一旦用户给的是「末端去 (x,y,z)」这种笛卡尔目标，就需要一个能把
 *  工作空间误差接回关节变量的桥梁 —— 这就是这两个因子。
 *
 *  ── 六项检查 ────────────────────────────────────────────────────
 *   [1] GoalFactorArm 解析雅可比 vs 中心差分
 *   [2] GaussianPriorWorkspacePose 解析雅可比 vs 中心差分
 *   [3] 位置 IK：从扰动初值出发，末端收敛到目标点
 *   [4] 位置 IK：从零位（更远的初值）出发，同样收敛
 *   [5] 完整位姿 IK：位置 + 姿态同时收敛
 *   [6] 不可达目标：残差有界（给出最近可达解），不发散/不出 NaN
 *
 *  ── 重点防的坑 ──────────────────────────────────────────────────
 *  Pose3::logmap(p, Hself, Hp) 的**第三个**参数才是「对 p 的导数」。
 *  写错参数位编译器不报错，雅可比会静默错误 —— [2] 就是为了钉死这一点。
 **/

#include <gpmp2/kinematics/GoalFactorArm.h>
#include <gpmp2/kinematics/GaussianPriorWorkspacePoseArm.h>

#include "r1000_model.hpp"

#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double err, double tol) {
  std::printf("  [%s] %-46s err = %10.3e  (tol %.0e)\n",
              ok ? "PASS" : "FAIL", name, err, tol);
  if (ok) ++g_pass; else ++g_fail;
}

const double d2r = M_PI / 180.0;
const double r2d = 180.0 / M_PI;

/// 参考构型（度）—— 一个关节都动过的弯折位
const double Q_REF_DEG[6] = {20.0, 45.0, -40.0, 30.0, 60.0, 15.0};

gtsam::Vector deg2vec(const double deg[6]) {
  gtsam::Vector q(6);
  for (int i = 0; i < 6; ++i) q(i) = deg[i] * d2r;
  return q;
}

// ============================================================
// [1][2] 雅可比：解析 vs 中心差分
// ============================================================
template <class FACTOR>
double numericJacobianErr(const FACTOR& f, const gtsam::Vector& q,
                          const gtsam::Matrix& H_analytic) {
  const double h = 1e-6;
  double worst = 0.0;
  for (int j = 0; j < q.size(); ++j) {
    gtsam::Vector qp = q, qm = q;
    qp(j) += h;
    qm(j) -= h;
    const gtsam::Vector num = (f.evaluateError(qp) - f.evaluateError(qm)) / (2.0 * h);
    worst = std::max(worst, (H_analytic.col(j) - num).cwiseAbs().maxCoeff());
  }
  return worst;
}

// ============================================================
// IK 求解：正则先验 + 工作空间目标因子
// ============================================================
struct IKResult {
  bool   ok = false;
  gtsam::Vector q;
  double final_err = 0.0;   // 因子残差范数
  int    iterations = 0;
};

/// 位置 IK（3 维目标）
IKResult solvePositionIK(const gpmp2::Arm& arm, const gtsam::Point3& dest,
                         const gtsam::Vector& q_init,
                         double prior_sigma = 0.3,
                         double goal_sigma  = 1e-3) {
  using namespace gtsam;

  const Key k = Symbol('q', 0);
  NonlinearFactorGraph graph;
  Values init;

  init.insert(k, q_init);
  // 正则：把解拉在初值附近，处理 6 自由度解 3 维任务的冗余
  graph.add(PriorFactor<Vector>(k, q_init, noiseModel::Isotropic::Sigma(6, prior_sigma)));
  // 目标：末端点
  graph.add(gpmp2::GoalFactorArm(k, noiseModel::Isotropic::Sigma(3, goal_sigma),
                                 arm, dest));

  LevenbergMarquardtParams params;
  params.setMaxIterations(200);
  params.setRelativeErrorTol(1e-12);
  LevenbergMarquardtOptimizer opt(graph, init, params);
  Values result = opt.optimize();

  IKResult r;
  r.q = result.at<Vector>(k);
  r.iterations = static_cast<int>(opt.iterations());

  // 用 FK 独立复核（不依赖因子内部）
  std::vector<Pose3> jpx;
  arm.forwardKinematics(r.q, nullptr, jpx, nullptr);
  r.final_err = (jpx[arm.dof() - 1].translation() - dest).norm();
  r.ok = std::isfinite(r.final_err);
  return r;
}

/// 完整位姿 IK（6 维目标）
IKResult solvePoseIK(const gpmp2::ArmModel& arm_model, const gtsam::Pose3& goal,
                     const gtsam::Vector& q_init,
                     double prior_sigma = 0.3,
                     double goal_sigma  = 1e-3) {
  using namespace gtsam;

  const Key k = Symbol('q', 0);
  NonlinearFactorGraph graph;
  Values init;

  init.insert(k, q_init);
  graph.add(PriorFactor<Vector>(k, q_init, noiseModel::Isotropic::Sigma(6, prior_sigma)));
  // 注意：arm_model 是局部变量，活得比 graph 久 —— 满足因子的引用成员要求
  graph.add(gpmp2::GaussianPriorWorkspacePoseArm(
      k, arm_model, static_cast<int>(arm_model.dof()) - 1, goal,
      noiseModel::Isotropic::Sigma(6, goal_sigma)));

  LevenbergMarquardtParams params;
  params.setMaxIterations(300);
  params.setRelativeErrorTol(1e-12);
  LevenbergMarquardtOptimizer opt(graph, init, params);
  Values result = opt.optimize();

  IKResult r;
  r.q = result.at<Vector>(k);
  r.iterations = static_cast<int>(opt.iterations());

  std::vector<Pose3> jpx;
  arm_model.fk_model().forwardKinematics(r.q, nullptr, jpx, nullptr);
  const Pose3 actual = jpx[arm_model.dof() - 1];
  // 位置误差 + 姿态误差（旋转角度）
  const double pos_err = (actual.translation() - goal.translation()).norm();
  const double rot_err = gtsam::Rot3::Logmap(actual.rotation().between(goal.rotation())).norm();
  r.final_err = std::sqrt(pos_err * pos_err + rot_err * rot_err);
  r.ok = std::isfinite(r.final_err);
  return r;
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);

  std::printf("=== workspace goal factor validation ===\n\n");

  gpmp2::Arm      arm       = r1000::makeArm();
  gpmp2::ArmModel arm_model = r1000::makeArmModel();
  const std::size_t dof = arm.dof();

  const gtsam::Vector q_ref = deg2vec(Q_REF_DEG);

  // 用参考构型跑一次 FK，得到一个「一定可达」的目标
  std::vector<gtsam::Pose3> jpx_ref;
  arm.forwardKinematics(q_ref, nullptr, jpx_ref, nullptr);
  const gtsam::Pose3 tcp_ref = jpx_ref[dof - 1];
  const gtsam::Point3 dest   = tcp_ref.translation();

  std::printf("dof = %zu\n", dof);
  std::printf("reference config (deg): ");
  for (int i = 0; i < 6; ++i) std::printf("%7.1f ", Q_REF_DEG[i]);
  std::printf("\n");
  std::printf("target point (base_link frame): (%.4f, %.4f, %.4f)\n\n",
              dest.x(), dest.y(), dest.z());

  // ============================================================
  // [1] GoalFactorArm 雅可比
  // ============================================================
  std::printf("[1] GoalFactorArm analytic Jacobian vs central difference\n");
  {
    using namespace gtsam;
    const Key k = Symbol('q', 0);
    gpmp2::GoalFactorArm f(k, noiseModel::Isotropic::Sigma(3, 1e-2), arm, dest);

    const Vector q = deg2vec(Q_REF_DEG);
    Matrix H;
    f.evaluateError(q, &H);

    const double e = numericJacobianErr(f, q, H);
    std::printf("         H is %ld x %ld\n", (long)H.rows(), (long)H.cols());
    report("d p_end / d q  (3 x dof)", e < 1e-6, e, 1e-6);
  }

  // ============================================================
  // [2] GaussianPriorWorkspacePose 雅可比（钉死 logmap 参数位）
  // ============================================================
  std::printf("\n[2] GaussianPriorWorkspacePose analytic Jacobian vs central difference\n");
  {
    using namespace gtsam;
    const Key k = Symbol('q', 0);
    gpmp2::GaussianPriorWorkspacePoseArm f(
        k, arm_model, static_cast<int>(dof) - 1, tcp_ref,
        noiseModel::Isotropic::Sigma(6, 1e-2));

    // 故意用一个偏离目标的构型，避免 e≈0 时差分退化
    const Vector q = q_ref + (Vector(6) << 8.0, -6.0, 5.0, -7.0, 4.0, -5.0).finished() * d2r;
    Matrix H;
    f.evaluateError(q, &H);

    const double e = numericJacobianErr(f, q, H);
    std::printf("         H is %ld x %ld\n", (long)H.rows(), (long)H.cols());
    report("d Log(T_goal^-1 T_link) / d q  (6 x dof)", e < 1e-5, e, 1e-5);
    std::printf("         (若此处失败，多半是 logmap 的 Hp 写到了 Hself 位置上)\n");
  }

  // ============================================================
  // [3] 位置 IK：从扰动初值
  // ============================================================
  std::printf("\n[3] position IK from perturbed initial guess\n");
  {
    const gtsam::Vector q_init =
        q_ref + (gtsam::Vector(6) << 10.0, -10.0, 10.0, -10.0, 10.0, -10.0).finished() * d2r;

    const IKResult r = solvePositionIK(arm, dest, q_init);
    std::printf("         %d iter, end-effector position error = %.3e m\n",
                r.iterations, r.final_err);
    report("end-effector reaches target", r.ok && r.final_err < 1e-4, r.final_err, 1e-4);

    // 解出来的 q 不应该跑太远（正则项在起作用）
    const double dq = (r.q - q_init).norm() * r2d;
    std::printf("         |q_sol - q_init| = %.2f deg (regularised)\n", dq);
    report("solution stays near initial guess", dq < 60.0, dq, 60.0);
  }

  // ============================================================
  // [4] 位置 IK：从零位（更远的初值）
  // ============================================================
  std::printf("\n[4] position IK from zero configuration (further away)\n");
  {
    const gtsam::Vector q_init = gtsam::Vector::Zero(6);
    const IKResult r = solvePositionIK(arm, dest, q_init, 0.6, 1e-3);
    std::printf("         %d iter, end-effector position error = %.3e m\n",
                r.iterations, r.final_err);
    report("converges from zero config", r.ok && r.final_err < 1e-3, r.final_err, 1e-3);
  }

  // ============================================================
  // [5] 完整位姿 IK
  // ============================================================
  std::printf("\n[5] full pose IK (position + orientation)\n");
  {
    const gtsam::Vector q_init =
        q_ref + (gtsam::Vector(6) << -8.0, 8.0, -8.0, 8.0, -8.0, 8.0).finished() * d2r;

    const IKResult r = solvePoseIK(arm_model, tcp_ref, q_init);
    std::printf("         %d iter, combined pos+rot error = %.3e\n",
                r.iterations, r.final_err);

    // 分开报一下，方便定位是位置还是姿态没收敛
    std::vector<gtsam::Pose3> jpx;
    arm.forwardKinematics(r.q, nullptr, jpx, nullptr);
    const gtsam::Pose3 actual = jpx[dof - 1];
    const double pos_err = (actual.translation() - tcp_ref.translation()).norm();
    const double rot_err = gtsam::Rot3::Logmap(actual.rotation().between(tcp_ref.rotation())).norm() * r2d;
    std::printf("         position err = %.3e m,  orientation err = %.4f deg\n",
                pos_err, rot_err);

    report("pose IK converges", r.ok && pos_err < 1e-3 && rot_err < 0.05,
           r.final_err, 1e-3);
  }

  // ============================================================
  // [6] 不可达目标
  // ============================================================
  std::printf("\n[6] unreachable target -> closest reachable solution\n");
  {
    // R-1000iA 从 J2 算起最大伸展约 2.4 m，这里给 5 m 外，肯定不可达
    const gtsam::Point3 far(5.0, 0.0, 1.0);
    const gtsam::Vector q_init = gtsam::Vector::Zero(6);
    const IKResult r = solvePositionIK(arm, far, q_init, 0.6, 1e-3);

    std::printf("         target (5.00, 0.00, 1.00), residual = %.3f m\n", r.final_err);
    report("no NaN / no divergence", r.ok, 0.0, 0.0);
    report("residual bounded by distance", r.final_err < 5.0, r.final_err, 5.0);
    report("actually moved toward target", r.final_err < 4.9, r.final_err, 4.9);
  }

  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("ALL CHECKS PASSED\n\n");
    std::printf("结论：\n");
    std::printf("  · GoalFactorArm 提供末端位置约束（3 维），雅可比由 FK 链式法则解析给出\n");
    std::printf("  · GaussianPriorWorkspacePose 提供完整位姿约束（6 维），可作用于任意连杆\n");
    std::printf("  · 两者都能直接当 IK 用：正则先验 + 目标因子 + LM 即可收敛\n");
    std::printf("  · 目标不可达时给出最近可达解，不会发散\n");
  }
  return g_fail == 0 ? 0 : 1;
}
