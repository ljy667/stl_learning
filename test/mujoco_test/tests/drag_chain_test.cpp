/**
 *  @file  drag_chain_test.cpp
 *  @brief 拖拽 → 规划 全链路无 GUI 验证
 *
 *  ── 为什么要单独测这个 ──────────────────────────────────────────────
 *  gp_drag_demo 是 GUI 程序，拖拽手感只能靠肉眼。但「拖拽」这件事里
 *  真正可能出错的是**数学**，那部分完全可以脱离鼠标验证：
 *
 *    · 像素位移换算成世界位移后，是否真的落在相机平面内？
 *    · 定标系数随深度变化是否符合透视投影？
 *    · 合成出来的目标位姿，姿态有没有被意外改动？
 *    · 目标可达时，规划器是不是真能把它解出来？
 *    · 目标不可达时，是不是老老实实返回失败，而不是给一条会撞的轨迹？
 *
 *  这七项都不需要窗口，跑一次几秒钟，改了拖拽逻辑就能立刻回归。
 *
 *  ── 编译 / 运行 ────────────────────────────────────────────────────
 *   cmake --build build --target drag_chain_test
 *   ./bin/drag_chain_test.exe
 **/

#include "demo_presets.hpp"
#include "end_effector_drag.hpp"
#include "gp_traj_planner.hpp"
#include "r1000_model.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double err, double tol) {
  std::printf("  [%s] %-46s err = %10.3e  (tol %.0e)\n",
              ok ? "PASS" : "FAIL", name, err, tol);
  if (!ok) ++g_fail;
  else ++g_pass;
}

const double r2d = 180.0 / M_PI;

/// 相机基：与 gp_drag_demo 的默认视角一致（azimuth 135, elevation -25）
void cameraBasis(double fwd[3], double up[3], double right[3]) {
  const double az = 135.0 * M_PI / 180.0;
  const double el = -25.0 * M_PI / 180.0;
  fwd[0] = std::cos(el) * std::cos(az);
  fwd[1] = std::cos(el) * std::sin(az);
  fwd[2] = std::sin(el);

  // up = normalize(z - (z·fwd)·fwd)
  const double d = fwd[2];
  up[0] = -d * fwd[0];
  up[1] = -d * fwd[1];
  up[2] = 1.0 - d * fwd[2];
  const double n = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
  for (int i = 0; i < 3; ++i) up[i] /= n;

  // right = fwd × up
  right[0] = fwd[1] * up[2] - fwd[2] * up[1];
  right[1] = fwd[2] * up[0] - fwd[0] * up[2];
  right[2] = fwd[0] * up[1] - fwd[1] * up[0];
}

/// 拖拽目标 = 起始姿态锁存 + 位置加偏移（与 EndEffectorDrag::update 一致）
gtsam::Pose3 makeDragTarget(const gtsam::Pose3& start, const gtsam::Point3& delta) {
  return gtsam::Pose3(start.rotation(),
                      gtsam::Point3(start.translation() + delta));
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== drag -> plan chain validation ===\n\n");

  // ============================================================
  // [1] 像素位移落在相机平面内
  // ============================================================
  std::printf("[1] pixel delta stays in the camera plane\n");
  {
    double fwd[3], up[3], right[3];
    cameraBasis(fwd, up, right);

    const double s = drag::pixelScaleFromDepth(3.0, 45.0, 960);
    const gtsam::Point3 d = drag::pixelDeltaToWorld(right, up, s, 120.0, -80.0);

    // 与视线正交 ⇒ 不改变深度
    const double along = d.x() * fwd[0] + d.y() * fwd[1] + d.z() * fwd[2];
    report("delta perpendicular to view direction",
           std::fabs(along) < 1e-12, std::fabs(along), 1e-12);

    // 量级：sqrt(120^2 + 80^2) 像素 × s
    const double expect = std::sqrt(120.0 * 120.0 + 80.0 * 80.0) * s;
    report("delta magnitude == pixels * scale",
           std::fabs(d.norm() - expect) < 1e-12,
           std::fabs(d.norm() - expect), 1e-12);

    // 方向：向右拖 120px 应沿 +right；向上拖（dy<0）应沿 +up
    const double dr = d.x() * right[0] + d.y() * right[1] + d.z() * right[2];
    const double du = d.x() * up[0] + d.y() * up[1] + d.z() * up[2];
    report("drag right  -> +right", std::fabs(dr - 120.0 * s) < 1e-12,
           std::fabs(dr - 120.0 * s), 1e-12);
    report("drag up     -> +up   ", std::fabs(du - 80.0 * s) < 1e-12,
           std::fabs(du - 80.0 * s), 1e-12);
  }

  // ============================================================
  // [2] 定标随深度线性变化（透视投影的基本性质）
  // ============================================================
  std::printf("\n[2] pixel scale scales with depth\n");
  {
    const double s1 = drag::pixelScaleFromDepth(2.0, 45.0, 960);
    const double s2 = drag::pixelScaleFromDepth(4.0, 45.0, 960);
    report("depth x2 -> scale x2", std::fabs(s2 / s1 - 2.0) < 1e-12,
           std::fabs(s2 / s1 - 2.0), 1e-12);

    // 960px 高、45° fovy、深度 4m ⇒ 视野高度 2*4*tan(22.5°) = 3.3137 m
    const double expect = 2.0 * 4.0 * std::tan(22.5 * M_PI / 180.0) / 960.0;
    report("scale matches 2*d*tan(fovy/2)/H",
           std::fabs(s2 - expect) < 1e-12, std::fabs(s2 - expect), 1e-12);
  }

  // ============================================================
  // [3] 姿态锁存：拖拽只改位置，不动姿态
  // ============================================================
  std::printf("\n[3] drag locks orientation\n");
  const gtsam::Vector q_home = gtsam::Vector::Zero(6);
  const gpmp2::Arm arm_fk = r1000::makeArm();
  std::vector<gtsam::Pose3> jpx;
  arm_fk.forwardKinematics(q_home, nullptr, jpx, nullptr);
  const gtsam::Pose3 start = jpx[5];

  std::printf("      start flange pos = (%.4f, %.4f, %.4f)\n",
              start.translation().x(), start.translation().y(),
              start.translation().z());
  {
    const gtsam::Pose3 t = makeDragTarget(start, gtsam::Point3(0.10, 0.05, -0.08));
    const double rot_err =
        gtsam::Rot3::Logmap(t.rotation().between(start.rotation())).norm();
    report("target rotation == start rotation", rot_err < 1e-15, rot_err, 1e-15);

    const double pos_err =
        (t.translation() - start.translation() - gtsam::Point3(0.10, 0.05, -0.08)).norm();
    report("target position == start + delta", pos_err < 1e-15, pos_err, 1e-15);
  }

  // ============================================================
  // [4] 时长自适应
  // ============================================================
  std::printf("\n[4] duration heuristic\n");
  {
    const double t_small = drag::suggestDuration(0.02);
    const double t_mid   = drag::suggestDuration(0.35);
    const double t_big   = drag::suggestDuration(5.00);

    std::printf("      travel 2cm -> %.2fs, 35cm -> %.2fs, 5m -> %.2fs\n",
                t_small, t_mid, t_big);
    report("small travel clamps to t_min", std::fabs(t_small - 0.6) < 1e-12,
           std::fabs(t_small - 0.6), 1e-12);
    report("large travel clamps to t_max", std::fabs(t_big - 2.5) < 1e-12,
           std::fabs(t_big - 2.5), 1e-12);
    report("duration monotonic in travel", t_small <= t_mid && t_mid <= t_big,
           0.0, 0.0);
  }

  // ============================================================
  // [5] 可达目标：小位移拖拽能解出轨迹，末端确实到位
  // ============================================================
  std::printf("\n[5] reachable drag -> trajectory reaches target\n");
  const gtsam::Matrix pos_lim = r1000::tightPosLimits();
  {
    const gtsam::Point3 delta(0.08, 0.0, -0.05);
    const gtsam::Pose3 target = makeDragTarget(start, delta);

    gptraj::Options o;
    o.qc_sigma = 1.0;
    o.goal_pose_sigma = 1e-2;
    o.total_time = drag::suggestDuration(delta.norm());
    o.total_step = 24;

    const gpmp2::ArmModel arm_model = r1000::makeArmModel();
    const gptraj::Trajectory t =
        gptraj::planToPose(q_home, target, pos_lim, arm_model, o);

    std::printf("      travel %.1f cm, T=%.2fs, %d iter, %.1f ms-equivalent\n",
                delta.norm() * 100.0, t.T, t.iterations);
    std::printf("      endpoint: start err %.2e, goal pos %.2e m, rot %.4f deg\n",
                (t.q.front() - q_home).norm(), t.goal_pos_err,
                t.goal_rot_err * r2d);
    report("plan ok", t.ok, 0.0, 0.0);
    report("start point == q_start", (t.q.front() - q_home).norm() < 1e-6,
           (t.q.front() - q_home).norm(), 1e-6);
    report("end effector reaches target", t.goal_pos_err < 1e-3,
           t.goal_pos_err, 1e-3);

    // 独立复核：用 FK 直接算终点，不依赖因子内部残差
    std::vector<gtsam::Pose3> e;
    arm_fk.forwardKinematics(t.q.back(), nullptr, e, nullptr);
    const double indep = (e[5].translation() - target.translation()).norm();
    report("independent FK check", indep < 1e-3, indep, 1e-3);

    // 轨迹必须整体在限位内
    double worst = 0.0;
    for (int i = 0; i <= t.N; ++i)
      for (int j = 0; j < 6; ++j) {
        if (t.q[i](j) < pos_lim(j, 0)) worst = std::max(worst, pos_lim(j, 0) - t.q[i](j));
        if (t.q[i](j) > pos_lim(j, 1)) worst = std::max(worst, t.q[i](j) - pos_lim(j, 1));
      }
    report("joint limits satisfied", worst < 1e-6, worst, 1e-6);
  }

  // ============================================================
  // [6] 中等位移 + 三个方向都能解
  // ============================================================
  std::printf("\n[6] multiple drag directions\n");
  {
    const gtsam::Point3 dirs[3] = {
        gtsam::Point3(0.0,  0.15, 0.0),
        gtsam::Point3(0.0,  0.0,  0.18),
        gtsam::Point3(-0.12, 0.0, 0.0),
    };
    const char* names[3] = {"+y 15cm", "+z 18cm", "-x 12cm"};

    for (int k = 0; k < 3; ++k) {
      const gtsam::Pose3 target = makeDragTarget(start, dirs[k]);

      gptraj::Options o;
      o.total_time = drag::suggestDuration(dirs[k].norm());
      o.total_step = 24;

      const gpmp2::ArmModel arm_model = r1000::makeArmModel();
      const gptraj::Trajectory t =
          gptraj::planToPose(q_home, target, pos_lim, arm_model, o);

      char label[64];
      std::snprintf(label, sizeof(label), "%s reachable", names[k]);
      std::printf("      %-10s ok=%d  ik %.2e m  gp %.2e m  T=%.2f\n",
                  names[k], t.ok ? 1 : 0, t.ik_pos_err, t.goal_pos_err, t.T);

      // IK 解相对种子的关节变化量 —— 哪根轴在"绕远路"一眼就能看出来
      std::printf("                 dq(deg) =");
      for (int j = 0; j < 6; ++j)
        std::printf(" %+6.1f", (t.q_goal(j) - q_home(j)) * r2d);
      std::printf("\n");

      report(label, t.ok && t.goal_pos_err < 1e-3, t.goal_pos_err, 1e-3);

      // 回放平滑性：按 60 fps 的实际帧间隔算每帧关节增量。
      // 支撑点之间的增量会被 GP 插值抹开，所以不该直接拿支撑点间距当判据。
      double max_dq = 0.0;
      for (int i = 1; i <= t.N; ++i)
        max_dq = std::max(max_dq, (t.q[i] - t.q[i - 1]).cwiseAbs().maxCoeff());
      const double per_frame_deg = max_dq / (t.dt * 60.0) * r2d;
      char lab2[64];
      std::snprintf(lab2, sizeof(lab2), "%s < 2deg/frame@60fps", names[k]);
      report(lab2, per_frame_deg < 2.0, per_frame_deg, 2.0);

      // 速度限位（比"相邻速度差"更实际：关节真会被这个卡住）
      const gtsam::Matrix vlim = r1000::jointVelLimits();
      double worst_v = 0.0;
      for (int i = 0; i <= t.N; ++i)
        for (int j = 0; j < 6; ++j)
          if (std::fabs(t.v[i](j)) > vlim(j, 1))
            worst_v = std::max(worst_v, std::fabs(t.v[i](j)) - vlim(j, 1));
      char lab3[64];
      std::snprintf(lab3, sizeof(lab3), "%s vel limits", names[k]);
      report(lab3, worst_v < 1e-9, worst_v, 1e-9);
    }
  }

  // ============================================================
  // [7] 不可达目标必须失败，而不是给一条假轨迹
  //     （这是"若可以规划出轨迹才动"这条需求的关键保证）
  // ============================================================
  std::printf("\n[7] unreachable target is rejected\n");
  {
    const gtsam::Point3 delta(3.0, 0.0, 0.0);   // 远超 R-1000iA 臂展
    const gtsam::Pose3 target = makeDragTarget(start, delta);

    gptraj::Options o;
    o.total_time = drag::suggestDuration(delta.norm());
    o.total_step = 24;

    const gpmp2::ArmModel arm_model = r1000::makeArmModel();
    const gptraj::Trajectory t =
        gptraj::planToPose(q_home, target, pos_lim, arm_model, o);

    std::printf("      target 3m away -> ok=%d, pos err %.3f m\n",
                t.ok ? 1 : 0, t.goal_pos_err);
    report("unreachable returns ok = false", !t.ok, 0.0, 0.0);
    report("position error is large (not silently accepted)",
           t.goal_pos_err > o.goal_accept_pos, t.goal_pos_err, o.goal_accept_pos);
  }

  // ============================================================
  // [8] MuJoCo 实际算出的相机基向量，与拖拽用的公式一致
  //     这一项直接决定「往右拖末端是不是往右走」
  // ============================================================
  std::printf("\n[8] camera basis from mjv_updateScene\n");
  {
    char err[1000];
    const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
    mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
    if (!m) {
      std::printf("  [FAIL] cannot load model: %s\n", err);
      ++g_fail;
    } else {
      mjData* d = mj_makeData(m);
      mjvScene scn;
      mjvOption vopt;
      mjv_defaultScene(&scn);
      mjv_defaultOption(&vopt);
      mjv_makeScene(m, &scn, 1000);

      mjvCamera cam;
      mjv_defaultCamera(&cam);
      cam.lookat[0] = 0.8; cam.lookat[1] = 0.0; cam.lookat[2] = 1.5;
      cam.distance = 4.5; cam.azimuth = 135; cam.elevation = -25;

      mj_forward(m, d);
      mjv_updateScene(m, d, &vopt, nullptr, &cam, mjCAT_ALL, &scn);

      // 与 gp_drag_demo 完全相同的视角参数
      double fwd[3], up[3], right[3];
      cameraBasis(fwd, up, right);

      const mjvGLCamera& c = scn.camera[0];
      double worst_f = 0.0, worst_u = 0.0;
      for (int i = 0; i < 3; ++i) {
        worst_f = std::max(worst_f, std::fabs(c.forward[i] - fwd[i]));
        worst_u = std::max(worst_u, std::fabs(c.up[i] - up[i]));
      }
      std::printf("      scn.forward = (%+.4f, %+.4f, %+.4f)\n",
                  c.forward[0], c.forward[1], c.forward[2]);
      std::printf("      scn.up      = (%+.4f, %+.4f, %+.4f)\n",
                  c.up[0], c.up[1], c.up[2]);
      report("forward matches analytic formula", worst_f < 1e-3, worst_f, 1e-3);
      report("up matches analytic formula", worst_u < 1e-3, worst_u, 1e-3);

      // right = forward × up 必须与两者都正交（右手系）
      const double df = right[0] * fwd[0] + right[1] * fwd[1] + right[2] * fwd[2];
      const double du = right[0] * up[0] + right[1] * up[1] + right[2] * up[2];
      report("right perpendicular to forward", std::fabs(df) < 1e-12,
             std::fabs(df), 1e-12);
      report("right perpendicular to up", std::fabs(du) < 1e-12,
             std::fabs(du), 1e-12);

      // 相机应在 lookat 的反方向（distance 之外）
      const double dist_to_lookat =
          std::sqrt((c.pos[0] - 0.8) * (c.pos[0] - 0.8) +
                    (c.pos[1] - 0.0) * (c.pos[1] - 0.0) +
                    (c.pos[2] - 1.5) * (c.pos[2] - 1.5));
      report("camera distance == cam.distance",
             std::fabs(dist_to_lookat - 4.5) < 1e-3,
             std::fabs(dist_to_lookat - 4.5), 1e-3);

      mjv_freeScene(&scn);
      mj_deleteData(d);
      mj_deleteModel(m);
    }
  }

  // ============================================================
  // [9] 拾取：把法兰投影到屏幕再反查，必须能抓住
  //     这是「左键点法兰没反应」的直接回归项
  // ============================================================
  std::printf("\n[9] grab picking via ray-sphere intersection\n");
  {
    char err[1000];
    const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
    mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
    if (!m) {
      std::printf("  [FAIL] cannot load model: %s\n", err);
      ++g_fail;
    } else {
      mjData* d = mj_makeData(m);
      const int base_body   = mj_name2id(m, mjOBJ_BODY, "base_link");
      const int flange_body = mj_name2id(m, mjOBJ_BODY, "flange");

      // 全零构型
      int qadr[6]; int n = 0;
      for (int i = 0; i < m->nu && n < 6; ++i) {
        const int jid = m->actuator_trnid[2 * i];
        if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
        qadr[n++] = m->jnt_qposadr[jid];
      }
      for (int i = 0; i < 6; ++i) d->qpos[qadr[i]] = 0.0;
      mj_forward(m, d);

      mjvScene scn;
      mjvOption vopt;
      mjv_defaultScene(&scn);
      mjv_defaultOption(&vopt);
      mjv_makeScene(m, &scn, 10000);

      const int W = 1280, H = 960;

      // 三个视角：默认、正面、俯视
      const double azis[3] = {135.0, 180.0, 90.0};
      const double elevs[3] = {-25.0, 0.0, -60.0};

      drag::EndEffectorDrag gizmo;
      gizmo.init(m, d, base_body, flange_body);

      // ---- 先验证包围球确实覆盖了整个执行器 ----
      {
        const gtsam::Pose3 Tf = drag::bodyPose(d, flange_body);
        const gtsam::Point3 c = Tf * gizmo.grabCenterLocal();
        const double R = gizmo.grabRadius();

        std::printf("      grab sphere: local center = (%.3f, %.3f, %.3f), R = %.3f m\n",
                    gizmo.grabCenterLocal().x(), gizmo.grabCenterLocal().y(),
                    gizmo.grabCenterLocal().z(), R);

        // flange body 上所有 mesh 顶点到球心的最大距离必须 <= R
        double worst = 0.0;
        int nv_total = 0;
        for (int g = 0; g < m->ngeom; ++g) {
          if (m->geom_bodyid[g] != flange_body) continue;
          if (m->geom_type[g] != mjGEOM_MESH) continue;
          const int mid = m->geom_dataid[g];
          if (mid < 0) continue;

          double q[4] = {m->geom_quat[4*g+0], m->geom_quat[4*g+1],
                         m->geom_quat[4*g+2], m->geom_quat[4*g+3]};
          double Rg[9];
          mju_quat2Mat(Rg, q);

          const int v0 = m->mesh_vertadr[mid];
          const int nv = m->mesh_vertnum[mid];
          for (int v = 0; v < nv; ++v) {
            const float* pv = m->mesh_vert + 3 * (v0 + v);
            gtsam::Point3 p;
            for (int r = 0; r < 3; ++r)
              p(r) = m->geom_pos[3*g+r] + Rg[r*3+0]*pv[0] + Rg[r*3+1]*pv[1] +
                     Rg[r*3+2]*pv[2];
            const gtsam::Point3 pw = Tf * p;
            worst = std::max(worst, (pw - c).norm());
            ++nv_total;
          }
        }
        std::printf("      %d mesh vertices, max dist to center = %.3f m\n",
                    nv_total, worst);
        report("grab sphere covers whole end effector", worst <= R + 1e-6,
               worst - R, 0.0);
      }

      for (int k = 0; k < 3; ++k) {
        mjvCamera cam;
        mjv_defaultCamera(&cam);
        cam.lookat[0] = 0.8; cam.lookat[1] = 0.0; cam.lookat[2] = 1.5;
        cam.distance = 4.5; cam.azimuth = azis[k]; cam.elevation = elevs[k];
        mjv_updateScene(m, d, &vopt, nullptr, &cam, mjCAT_ALL, &scn);

        // 抓取球心（世界坐标）—— 投影它，因为拾取用的是它
        std::vector<gtsam::Pose3> jpx;
        arm_fk.forwardKinematics(q_home, nullptr, jpx, nullptr);
        const gtsam::Pose3 flange_base = jpx[5];

        const gtsam::Pose3 Tf = drag::bodyPose(d, flange_body);
        const gtsam::Point3 pw = Tf * gizmo.grabCenterLocal();

        // ---- 投影到屏幕像素（与 begin 里的反投影互为逆运算）----
        const mjvGLCamera& c = scn.camera[0];
        const double fwd[3] = {c.forward[0], c.forward[1], c.forward[2]};
        const double upv[3] = {c.up[0], c.up[1], c.up[2]};
        const double rt[3] = {
            fwd[1] * upv[2] - fwd[2] * upv[1],
            fwd[2] * upv[0] - fwd[0] * upv[2],
            fwd[0] * upv[1] - fwd[1] * upv[0]};
        const double rel[3] = {pw.x() - c.pos[0], pw.y() - c.pos[1],
                               pw.z() - c.pos[2]};
        const double depth = rel[0] * fwd[0] + rel[1] * fwd[1] + rel[2] * fwd[2];
        const double xc = rel[0] * rt[0] + rel[1] * rt[1] + rel[2] * rt[2];
        const double yc = rel[0] * upv[0] + rel[1] * upv[1] + rel[2] * upv[2];

        const double fovy = (m->vis.global.fovy > 1.0) ? m->vis.global.fovy : 45.0;
        const double th = std::tan(0.5 * fovy * M_PI / 180.0);
        const double aspect = static_cast<double>(W) / static_cast<double>(H);
        const double ndc_x = xc / (depth * th * aspect);
        const double ndc_y = yc / (depth * th);
        const double mx = 0.5 * (1.0 + ndc_x) * W;
        const double my = (1.0 - 0.5 * (1.0 + ndc_y)) * H;

        char lab[80];

        // 点在球心投影处 → 必须抓住
        const bool grabbed = gizmo.begin(scn, flange_base, mx, my, W, H);
        std::snprintf(lab, sizeof(lab), "view%d(az%.0f) grab at effector",
                      k, azis[k]);
        report(lab, grabbed, 0.0, 0.0);
        if (grabbed) gizmo.end();

        // 点远处（偏移 400 px）→ 必须不抓，让相机旋转接管
        const bool far_miss =
            gizmo.begin(scn, flange_base, mx + 400.0, my + 250.0, W, H);
        std::snprintf(lab, sizeof(lab), "view%d(az%.0f) miss far away",
                      k, azis[k]);
        report(lab, !far_miss, 0.0, 0.0);
        if (far_miss) gizmo.end();
      }

      mjv_freeScene(&scn);
      mj_deleteData(d);
      mj_deleteModel(m);
    }
  }

  // ============================================================
  // [10] 预置目标（按键 1-6）全部可规划
  //      用的数据和 gp_drag_demo 是同一份（include/demo_presets.hpp）
  // ============================================================
  std::printf("\n[10] preset goals (keys 1-6)\n");
  {
    const double d2r = M_PI / 180.0;
    const gpmp2::ArmModel arm_model = r1000::makeArmModel();

    // ---- 1/2/3：关节空间 ----
    for (int k = 0; k < presets::kNJoint; ++k) {
      gtsam::Vector q_goal(6);
      for (int i = 0; i < 6; ++i) q_goal(i) = presets::kJointDeg[k][i] * d2r;

      gptraj::Options o;
      o.total_time = 4.0;
      o.total_step = 24;

      const gptraj::Trajectory t = gptraj::plan(q_home, q_goal, pos_lim, o);

      char lab[80];
      std::snprintf(lab, sizeof(lab), "key %d joint goal", k + 1);
      const double end_err = t.q.empty() ? 1e9 : (t.q.back() - q_goal).norm();
      std::printf("      key %d: ok=%d  T=%.2fs  end err %.2e rad\n",
                  k + 1, t.ok ? 1 : 0, t.T, end_err);
      report(lab, t.ok && end_err < 1e-3, end_err, 1e-3);
    }

    // ---- 4/5/6：笛卡尔（只给 Pose3）----
    for (int k = 0; k < presets::kNCart; ++k) {
      gtsam::Vector q_ref(6);
      for (int i = 0; i < 6; ++i) q_ref(i) = presets::kCartRefDeg[k][i] * d2r;

      std::vector<gtsam::Pose3> jpx;
      arm_fk.forwardKinematics(q_ref, nullptr, jpx, nullptr);
      const gtsam::Pose3 goal = jpx[5];

      gptraj::Options o;
      o.total_time = 2.0;
      o.total_step = 24;

      const gptraj::Trajectory t =
          gptraj::planToPose(q_home, goal, pos_lim, arm_model, o);

      char lab[80];
      std::snprintf(lab, sizeof(lab), "key %d cart goal", k + 4);
      std::printf("      key %d: ok=%d  T=%.2fs  pos err %.2e m  rot %.4f deg\n",
                  k + 4, t.ok ? 1 : 0, t.T, t.goal_pos_err,
                  t.goal_rot_err * r2d);
      report(lab, t.ok && t.goal_pos_err < 1e-3, t.goal_pos_err, 1e-3);
    }
  }

  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("\n结论：\n");
    std::printf("  · 像素位移映射到相机平面，不改变深度，抓取点跟手\n");
    std::printf("  · 拖拽只改位置、锁存姿态，目标位姿合成正确\n");
    std::printf("  · 可达目标能解出满足限位的轨迹，末端误差 < 1mm\n");
    std::printf("  · 不可达目标被明确拒绝 → 机械臂不会乱动\n");
  }
  return g_fail == 0 ? 0 : 1;
}
