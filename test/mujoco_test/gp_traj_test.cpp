/**
 *  @file  gp_traj_test.cpp
 *  @brief GP 轨迹规划层的无 GUI 验证（真值可独立算出，不需要肉眼看）
 *
 *  ── 八项检查 ────────────────────────────────────────────────────
 *   [1] 端点精确        q(0)=q_start, q(T)=q_goal, v(0)=v(T)=0
 *   [2] 解 = 三次 Hermite  起止速度为零时，GP 的 MAP 解必须逐点等于
 *                          q(u) = q_start + (3u^2-2u^3)(q_goal-q_start)
 *   [3] 支撑点自洽       poseAt(t_i) == q[i]（插值器端点性质）
 *   [4] 速度连续         velAt(t_i) 从左右两侧算出来一致（GP 的核心优势）
 *   [5] 位置限位         所有采样点都在 joint limits 内
 *   [6] 速度限位         所有采样点都在 velocity limits 内
 *   [7] 加速度能量最优   ∫|q''|^2 dt 比余弦插值更小（论文的核心结论）
 *   [8] 6 轴独立        每个关节各自走自己的 Hermite（无避障时关节解耦）
 *
 *  编译：cmake --build build --target gp_traj_test
 *  运行：./bin/gp_traj_test.exe
 **/

#include "gp_traj_planner.hpp"
#include "r1000_model.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double err, double tol) {
  std::printf("  [%s] %-44s max_err = %10.3e  (tol %.0e)\n",
              ok ? "PASS" : "FAIL", name, err, tol);
  if (!ok) ++g_fail;
  else ++g_pass;
}

const double d2r = M_PI / 180.0;
const double r2d = 180.0 / M_PI;

/// 三次 Hermite（起止速度为零）：q(u) = 3u^2 - 2u^3
double hermiteS(double u) { return 3.0 * u * u - 2.0 * u * u * u; }

/// 余弦插值（basic.cpp 里 P2P 用的）：s(u) = 0.5(1-cos(pi u))
double cosineS(double u) { return 0.5 * (1.0 - std::cos(M_PI * u)); }

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);

  std::printf("=== GP trajectory planner validation ===\n\n");

  // 规划模型参数
  const gtsam::Vector q_start = gtsam::Vector::Zero(6);
  gtsam::Vector q_goal(6);
  q_goal << 30.0 * d2r, 25.0 * d2r, -15.0 * d2r,
            40.0 * d2r, 30.0 * d2r, -50.0 * d2r;

  const gtsam::Matrix pos_lim = r1000::tightPosLimits();
  const gtsam::Matrix vel_lim = r1000::jointVelLimits();

  gptraj::Options o;
  o.total_time = 4.0;
  o.total_step = 24;
  o.qc_sigma   = 1.0;

  const gptraj::Trajectory traj = gptraj::plan(q_start, q_goal, pos_lim, o);
  if (!traj.ok) {
    std::printf("PLAN FAILED: %s\n", traj.info.c_str());
    return 1;
  }

  std::printf("plan: dof=%d N=%d dt=%.4fs T=%.2fs\n", traj.dof, traj.N, traj.dt, traj.T);
  std::printf("      LM %d iter, error %.4e -> %.4e\n",
              traj.iterations, traj.err_before, traj.err_after);
  std::printf("      %s\n\n", traj.info.c_str());

  // ============================================================
  // [1] 端点精确
  // ============================================================
  std::printf("[1] endpoints\n");
  {
    double e_start = (traj.poseAt(0.0) - q_start).norm();
    double e_goal  = (traj.poseAt(traj.T) - q_goal).norm();
    double ev0 = traj.velAt(0.0).norm();
    double evT = traj.velAt(traj.T).norm();
    report("q(0) == q_start", e_start < 1e-6, e_start, 1e-6);
    report("q(T) == q_goal ", e_goal  < 1e-6, e_goal,  1e-6);
    report("v(0) == 0      ", ev0 < 1e-6, ev0, 1e-6);
    report("v(T) == 0      ", evT < 1e-6, evT, 1e-6);
  }

  // ============================================================
  // [2] 解 == 三次 Hermite（起止速度为零时的理论解）
  // ============================================================
  std::printf("\n[2] MAP solution == cubic Hermite\n");
  {
    double worst = 0.0;
    for (int i = 0; i <= traj.N; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(traj.N);
      for (int j = 0; j < 6; ++j) {
        const double theory = q_start(j) + hermiteS(u) * (q_goal(j) - q_start(j));
        worst = std::max(worst, std::fabs(traj.q[i](j) - theory));
      }
    }
    report("q_i == 3u^2-2u^3 (all 6 joints)", worst < 1e-5, worst, 1e-5);

    // 速度也应等于 Hermite 的导数：v(u) = (6u-6u^2)/T * dq
    double worst_v = 0.0;
    for (int i = 0; i <= traj.N; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(traj.N);
      const double ds = (6.0 * u - 6.0 * u * u) / traj.T;
      for (int j = 0; j < 6; ++j) {
        const double theory = ds * (q_goal(j) - q_start(j));
        worst_v = std::max(worst_v, std::fabs(traj.v[i](j) - theory));
      }
    }
    report("v_i == (6u-6u^2)/T * dq", worst_v < 1e-4, worst_v, 1e-4);
  }

  // ============================================================
  // [3] 支撑点自洽：poseAt(t_i) 必须严格等于 q[i]
  // ============================================================
  std::printf("\n[3] interpolator consistency at support points\n");
  {
    double worst_q = 0.0, worst_v = 0.0;
    for (int i = 0; i <= traj.N; ++i) {
      const double t = static_cast<double>(i) * traj.dt;
      worst_q = std::max(worst_q, (traj.poseAt(t) - traj.q[i]).norm());
      worst_v = std::max(worst_v, (traj.velAt(t)  - traj.v[i]).norm());
    }
    report("poseAt(t_i) == q[i]", worst_q < 1e-9, worst_q, 1e-9);
    report("velAt(t_i)  == v[i]", worst_v < 1e-9, worst_v, 1e-9);
  }

  // ============================================================
  // [4] 速度连续：从左右两侧逼近同一个支撑点，速度必须一致
  //     这是 GP 相对于「分段多项式拼接」的关键优势
  // ============================================================
  std::printf("\n[4] velocity continuity across interval boundaries\n");
  {
    const double eps = 1e-7;
    double worst = 0.0;
    for (int i = 1; i < traj.N; ++i) {
      const double t = static_cast<double>(i) * traj.dt;
      const gtsam::Vector vl = traj.velAt(t - eps);   // 从左区间来
      const gtsam::Vector vr = traj.velAt(t + eps);   // 从右区间来
      worst = std::max(worst, (vl - vr).norm());
    }
    report("v(t_i^-) == v(t_i^+)", worst < 1e-3, worst, 1e-3);
  }

  // ============================================================
  // [5][6] 限位
  // ============================================================
  std::printf("\n[5][6] joint limits over the whole trajectory\n");
  {
    const int n_samp = 2000;
    double worst_pos = 0.0, worst_vel = 0.0;
    int pos_j = -1, vel_j = -1;
    for (int k = 0; k <= n_samp; ++k) {
      const double t = traj.T * static_cast<double>(k) / n_samp;
      const gtsam::Vector q = traj.poseAt(t);
      const gtsam::Vector v = traj.velAt(t);
      for (int j = 0; j < 6; ++j) {
        double vp = 0.0;
        if (q(j) < pos_lim(j, 0)) vp = pos_lim(j, 0) - q(j);
        else if (q(j) > pos_lim(j, 1)) vp = q(j) - pos_lim(j, 1);
        if (vp > worst_pos) { worst_pos = vp; pos_j = j; }

        const double vv = std::fabs(v(j));
        if (vv > vel_lim(j, 1)) {
          const double over = vv - vel_lim(j, 1);
          if (over > worst_vel) { worst_vel = over; vel_j = j; }
        }
      }
    }
    report("position limits satisfied", worst_pos < 1e-6, worst_pos, 1e-6);
    if (pos_j >= 0 && worst_pos >= 1e-6)
      std::printf("         -> worst on J%d\n", pos_j + 1);

    report("velocity limits satisfied", worst_vel < 1e-9, worst_vel, 1e-9);
    if (vel_j >= 0 && worst_vel >= 1e-9)
      std::printf("         -> worst on J%d\n", vel_j + 1);

    // 顺便报一下峰值速度
    double peak = 0.0; int pj = -1;
    for (int k = 0; k <= n_samp; ++k) {
      const gtsam::Vector v = traj.velAt(traj.T * k / n_samp);
      for (int j = 0; j < 6; ++j)
        if (std::fabs(v(j)) > peak) { peak = std::fabs(v(j)); pj = j; }
    }
    std::printf("         peak |v| = %.4f rad/s = %.1f deg/s (J%d), limit %.1f deg/s\n",
                peak, peak * r2d, pj + 1, vel_lim(pj, 1) * r2d);
  }

  // ============================================================
  // [7] 加速度能量最优：∫|q''|^2 dt 应小于余弦插值
  //     这正是论文里「GP 的 MAP 解 = 最小加速度能量曲线」的数值体现
  // ============================================================
  std::printf("\n[7] acceleration energy vs cosine interpolation\n");
  {
    const int n_samp = 4000;
    const double h = traj.T / n_samp;

    // GP 轨迹：对 v(t) 做中心差分得到 a(t)
    double e_gp = 0.0;
    for (int k = 1; k < n_samp; ++k) {
      const double t = k * h;
      const gtsam::Vector a = (traj.velAt(t + 1e-6) - traj.velAt(t - 1e-6)) / 2e-6;
      e_gp += a.squaredNorm() * h;
    }

    // 余弦轨迹：q(u) = q0 + 0.5(1-cos(pi u)) * dq
    // 其加速度解析式 a(t) = 0.5*(pi/T)^2*cos(pi*t/T)*dq
    double e_cos = 0.0;
    for (int k = 1; k < n_samp; ++k) {
      const double t = k * h;
      const double u = t / traj.T;
      const double a_scalar = 0.5 * std::pow(M_PI / traj.T, 2) * std::cos(M_PI * u);
      const gtsam::Vector a = a_scalar * (q_goal - q_start);
      e_cos += a.squaredNorm() * h;
    }

    std::printf("         GP     integral |a|^2 dt = %.6f\n", e_gp);
    std::printf("         cosine integral |a|^2 dt = %.6f\n", e_cos);
    std::printf("         ratio = %.4f  (GP should be smaller)\n", e_gp / e_cos);

    // 理论上 Hermite 是 12*dq^2/T^3，余弦是 pi^4/8*dq^2/T^3 = 12.18*dq^2/T^3
    // 比值应为 12 / (pi^4/8) = 0.9856
    report("GP acceleration energy < cosine", e_gp < e_cos, e_gp - e_cos, 0.0);
  }

  // ============================================================
  // [8] 6 轴解耦：无避障因子时，各关节独立走自己的 Hermite
  // ============================================================
  std::printf("\n[8] joint decoupling (no obstacle factors)\n");
  {
    // 换一个只有 J1 动的目标，其余关节应保持不动
    gtsam::Vector q_g1 = gtsam::Vector::Zero(6);
    q_g1(0) = 60.0 * d2r;

    const gptraj::Trajectory t1 = gptraj::plan(q_start, q_g1, pos_lim, o);
    double worst_other = 0.0;
    for (int i = 0; i <= t1.N; ++i)
      for (int j = 1; j < 6; ++j)
        worst_other = std::max(worst_other, std::fabs(t1.q[i](j)));

    std::printf("         J1 goal = 60 deg, other joints max |q| = %.3e rad\n", worst_other);
    report("only J1 moves when only J1 targeted", worst_other < 1e-6, worst_other, 1e-6);

    // J1 应该走满 60 度的 Hermite
    double worst_j1 = 0.0;
    for (int i = 0; i <= t1.N; ++i) {
      const double u = static_cast<double>(i) / t1.N;
      worst_j1 = std::max(worst_j1, std::fabs(t1.q[i](0) - hermiteS(u) * 60.0 * d2r));
    }
    report("J1 follows its own Hermite", worst_j1 < 1e-5, worst_j1, 1e-5);
  }

  // ============================================================
  // [9] MuJoCo 回放一致性：把 q(t) 写进 qpos，看真实仿真里的法兰位姿
  //     这一项是「GP 真的能驱动 MuJoCo」的直接证据
  // ============================================================
  std::printf("\n[9] MuJoCo replay consistency\n");
  {
    char err[1000];
    const std::string xml = std::string(MUJOCO_TEST_SOURCE_DIR) + "/R1000iaBox.xml";
    mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
    if (!m) {
      std::printf("  [FAIL] cannot load %s: %s\n", xml.c_str(), err);
      ++g_fail;
    } else {
      mjData* d = mj_makeData(m);

      // 找 6 个 hinge 关节的 qpos 地址
      int qadr[6]; int nj = 0;
      for (int i = 0; i < m->nu && nj < 6; ++i) {
        const int jid = m->actuator_trnid[2 * i];
        if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
        qadr[nj++] = m->jnt_qposadr[jid];
      }
      const int flange = mj_name2id(m, mjOBJ_BODY, "flange");
      const int base   = mj_name2id(m, mjOBJ_BODY, "base_link");

      if (nj != 6 || flange < 0 || base < 0) {
        std::printf("  [FAIL] model bodies/joints not found\n");
        ++g_fail;
      } else {
        // 规划侧的 Arm，用来算参考法兰位置
        gpmp2::Arm arm = r1000::makeArm();

        double worst_fk = 0.0;      // 法兰位置：Arm FK vs MuJoCo
        double worst_step = 0.0;    // 60fps 下每帧最大关节增量（弧度）
        double worst_cart = 0.0;    // 60fps 下每帧最大笛卡尔位移（米）
        double prev_p[3] = {0, 0, 0};
        bool have_prev = false;

        const double fps = 60.0;
        const int n_frame = static_cast<int>(traj.T * fps);

        for (int k = 0; k <= n_frame; ++k) {
          const double t = traj.T * static_cast<double>(k) / n_frame;
          const gtsam::Vector q = traj.poseAt(t);

          // --- 写进 MuJoCo ---
          mj_resetData(m, d);
          for (int i = 0; i < 6; ++i) d->qpos[qadr[i]] = q(i);
          mj_forward(m, d);

          // --- 法兰相对 base_link 的位置 ---
          const double* bp = d->xpos + 3 * base;
          const double* bm = d->xmat + 9 * base;
          const double* fp = d->xpos + 3 * flange;
          const double dp[3] = {fp[0] - bp[0], fp[1] - bp[1], fp[2] - bp[2]};
          gtsam::Point3 p_mj;
          for (int r = 0; r < 3; ++r)
            p_mj(r) = bm[0 * 3 + r] * dp[0] + bm[1 * 3 + r] * dp[1] + bm[2 * 3 + r] * dp[2];

          // --- Arm FK 参考 ---
          std::vector<gtsam::Pose3> jpx;
          arm.forwardKinematics(q, nullptr, jpx, nullptr);
          worst_fk = std::max(worst_fk, (jpx[5].translation() - p_mj).norm());

          // --- 逐帧平滑性 ---
          if (have_prev) {
            for (int j = 0; j < 6; ++j) {
              const double prev_q = traj.poseAt(traj.T * (k - 1) / n_frame)(j);
              worst_step = std::max(worst_step, std::fabs(q(j) - prev_q));
            }
            const double dx = p_mj(0) - prev_p[0];
            const double dy = p_mj(1) - prev_p[1];
            const double dz = p_mj(2) - prev_p[2];
            worst_cart = std::max(worst_cart, std::sqrt(dx*dx + dy*dy + dz*dz));
          }
          prev_p[0] = p_mj(0); prev_p[1] = p_mj(1); prev_p[2] = p_mj(2);
          have_prev = true;
        }

        std::printf("         flange pos: Arm FK vs MuJoCo  max err = %.3e m\n", worst_fk);
        std::printf("         60fps: max joint step = %.4f deg, max cart step = %.4f mm\n",
                    worst_step * r2d, worst_cart * 1000.0);

        report("MuJoCo flange == Arm FK", worst_fk < 1e-6, worst_fk, 1e-6);
        // 60fps 下每帧关节增量应远小于 1 度，否则回放会看到跳变
        report("no jump at 60fps (joint step < 1 deg)",
               worst_step * r2d < 1.0, worst_step * r2d, 1.0);
      }

      mj_deleteData(d);
      mj_deleteModel(m);
    }
  }

  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("ALL CHECKS PASSED\n\n");
    std::printf("结论：\n");
    std::printf("  · GP 先验 + 端点约束 + 限位约束的因子图能解出合法轨迹\n");
    std::printf("  · 起止速度为零时，解精确等于三次 Hermite（最小加速度能量）\n");
    std::printf("  · 插值器在支撑点上严格自洽，速度跨区间连续\n");
    std::printf("  · 轨迹全程满足关节位置/速度限位，可直接下发给 MuJoCo 回放\n");
  }
  return g_fail == 0 ? 0 : 1;
}
