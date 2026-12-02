/**
 *  @file  drag_param_sweep.cpp
 *  @brief 调参证据工具：IK 正则强度 vs 关节绕圈 / 速度超限
 *
 *  ⚠ 这不是回归测试，是**诊断工具**。它打印的表格是下面两处默认值的依据：
 *
 *     include/gp_traj_planner.hpp :: Options::cart_qc_sigma  = 100
 *     include/gp_traj_planner.hpp :: Options::max_joint_vel  = 1.5
 *
 *  ── 现象 ────────────────────────────────────────────────────────────
 *  从 Home（全零，J5=0）拖 +y 15 cm，IK 给出的解是
 *
 *      dq = (+6.4, +0.6, +0.5, ±89.8, ∓6.4, ∓89.8) deg
 *
 *  末端精度 1e-6 m 完全正确，但 J4/J6 反向白转 180°。
 *
 *  ── 原因 ────────────────────────────────────────────────────────────
 *  J5=0 时球腕的 J4 与 J6 轴平行，两者反向等量转动对末端几乎无影响，
 *  解空间里存在一条冗余方向。优化器沿它滑出去，与正则强度无关 ——
 *  下表 σ_ik 从 0.40 收到 0.05，绕圈角度只从 89.8° 减到 78.0°，
 *  收到 0.02 才不绕，但那时 IK 误差涨到 4.5 cm（够不着）。
 *
 *  所以这不是「调权重」能解决的问题，而是该位形的**固有运动学冗余**。
 *  对应处理：接受这个解（它合法），但按关节行程延长轨迹时长，
 *  让速度不超限 —— 见 Options::max_joint_vel 的注释。
 **/

#include "gp_traj_planner.hpp"
#include "r1000_model.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== IK regularization sweep ===\n\n");

  const gtsam::Vector q_home = gtsam::Vector::Zero(6);
  const gtsam::Matrix pos_lim = r1000::tightPosLimits();
  const gtsam::Matrix vel_lim = r1000::jointVelLimits();
  const double r2d = 180.0 / M_PI;

  const gpmp2::Arm arm_fk = r1000::makeArm();
  std::vector<gtsam::Pose3> jpx;
  arm_fk.forwardKinematics(q_home, nullptr, jpx, nullptr);
  const gtsam::Pose3 start = jpx[5];

  struct Case { const char* name; gtsam::Point3 d; };
  const Case cases[] = {
      {"+y 15cm", gtsam::Point3(0.0, 0.15, 0.0)},
      {"+z 18cm", gtsam::Point3(0.0, 0.0, 0.18)},
      {"-x 12cm", gtsam::Point3(-0.12, 0.0, 0.0)},
      {"+x 20cm", gtsam::Point3(0.20, 0.0, 0.0)},
  };

  const gpmp2::ArmModel arm_model = r1000::makeArmModel();
  const double sig_priors[] = {0.40, 0.20, 0.10, 0.05, 0.02, 0.01};

  for (const auto& c : cases) {
    const gtsam::Pose3 target(start.rotation(),
                              gtsam::Point3(start.translation() + c.d));
    std::printf("--- %s ---\n", c.name);
    std::printf("%-8s | %-10s | %-34s | %-9s %-6s\n",
                "sig_ik", "ik_err(m)", "dq(deg) J1..J6", "maxdq", "vel");

    for (double sp : sig_priors) {
      gptraj::Options o;
      o.ik_prior_sigma = sp;

      double pe = 0.0, re = 0.0;
      const gtsam::Vector q_ik =
          gptraj::solveIK(arm_model, target, q_home, o, &pe, &re);

      double maxdq = 0.0;
      for (int j = 0; j < 6; ++j)
        maxdq = std::max(maxdq, std::fabs(q_ik(j) - q_home(j)));

      // 用这个 IK 解跑完整规划，看速度是否超限
      o.total_time = 0.6;
      o.total_step = 24;
      o.qc_sigma  = o.cart_qc_sigma;
      const gptraj::Trajectory t =
          gptraj::planImpl(q_home, q_ik, pos_lim, &arm_model, &target, o);

      bool vel_ok = true;
      for (int i = 0; i <= t.N; ++i)
        for (int j = 0; j < 6; ++j)
          if (std::fabs(t.v[i](j)) > vel_lim(j, 1) + 1e-9) vel_ok = false;

      std::printf("%-8.2f | %-10.2e |", sp, pe);
      for (int j = 0; j < 6; ++j)
        std::printf(" %+6.1f", (q_ik(j) - q_home(j)) * r2d);
      std::printf(" | %7.1f  %s\n", maxdq * r2d, vel_ok ? "OK" : "OVER");
    }
    std::printf("\n");
  }
  return 0;
}
