/**
 *  @file  gp_drag_demo.cpp
 *  @brief 鼠标拖拽机械臂末端 → GP 规划 → 沿轨迹运动
 *
 *  ── 和 gp_traj_demo.cpp 的区别 ────────────────────────────────────────
 *  gp_traj_demo 的目标是**写死的**（按键 1-3 是关节目标，4-6 是预置位姿目标），
 *  用来验证「GP 框架能驱动机械臂」。
 *  本程序把目标交给人：鼠标在三维视图里拖拽末端法兰，松手就尝试规划。
 *
 *  ── 交互闭环 ────────────────────────────────────────────────────────
 *
 *      鼠标按下（点在法兰附近）
 *            │
 *            ▼
 *      mjv_select 射线求交 → 拾取点世界坐标
 *            │
 *            ▼
 *      拖动 → 像素位移 × 深度定标 → 世界位移
 *            │                              ┌─ 绿球 = 可达
 *            ▼                              │
 *      目标位姿 = 起始姿态 + 累计位移   ─────┤
 *            │                              └─ 红球 = 超出工作空间
 *            ▼
 *      松开鼠标 ──→ gptraj::planToPose()
 *                        │
 *              ┌─────────┴─────────┐
 *              ▼                   ▼
 *          ok = true           ok = false
 *              │                   │
 *              ▼                   ▼
 *        回放轨迹            机械臂不动 + HUD 提示
 *
 *  ── 为什么起点取「当前 qpos」而不是 Home ──────────────────────────────
 *  拖拽随时可能发生：机械臂可能停在轨迹中间、可能刚回完 Home。
 *  只有用当前实际构型做起点，规划出的轨迹才和眼前姿态接得上，
 *  否则第一帧就会跳。
 *
 *  ── 两种触发模式（L 键切换）──────────────────────────────────────────
 *   RELEASE（默认）  松手才规划一次。稳定、可预测，适合"指哪去哪"。
 *   LIVE            拖动过程中每 80ms 节流重规划，机械臂实时追赶鼠标。
 *                   响应快，但规划失败时会有停顿感。
 *
 *  ── 编译 ────────────────────────────────────────────────────────────
 *   cmake --build build --target gp_drag_demo
 *   ./bin/gp_drag_demo.exe
 **/

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "gp_traj_planner.hpp"
#include "r1000_model.hpp"
#include "collision_spheres_viz.hpp"
#include "end_effector_drag.hpp"
#include "demo_presets.hpp"

#include <collision/sdf_builder.hpp>
#include <collision/sphere_fitter.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// ============================================================
// MuJoCo 全局
// ============================================================
static mjModel* m = nullptr;
static mjData*  d = nullptr;
static mjvCamera cam;
static mjvOption opt;
static mjvScene  scn;
static mjrContext con;

// ============================================================
// 关节 / body 映射
// ============================================================
struct ArmJoint {
  int actuator_id = -1;
  int joint_id    = -1;
  int qpos_adr    = -1;
  const char* name = "";
};

static ArmJoint arm[6];
static int n_arm = 0;
static int base_body = -1;
static int flange_body = -1;

static const char* kTitle = "FANUC R-1000iA/100F  ::  DRAG TO PLAN";

// ============================================================
// 规划状态
// ============================================================
static gtsam::Matrix pos_limits;
static gptraj::Trajectory traj;
static gptraj::TrajectoryStats stats;

static double play_t  = 0.0;
static bool   playing = false;
static bool   paused  = false;
static double speed   = 1.0;

// 最近一次规划结果（HUD 用）
static double last_plan_ms = 0.0;
static int    last_plan_iter = 0;
static bool   last_plan_ok = false;
static std::string last_msg = "drag the flange to plan";

// ============================================================
// 拖拽状态
// ============================================================
static drag::EndEffectorDrag gizmo;
static bool   live_mode     = false;   ///< false = 松手才规划
static double live_min_step = 0.012;   ///< LIVE 模式：目标移动多少才值得重规划（米）
static gtsam::Point3 last_planned_target;  ///< 上一次规划用的目标点（世界系）
static bool   has_planned   = false;

// 可达性预判（拖动过程中节流调用 solveIK）
static int    reach = -1;          ///< -1 未知 / 0 不可达 / 1 可达
static double reach_pos_err = 0.0;
static double reach_rot_err = 0.0;
static double last_ik_time = 0.0;

static collviz::CollisionSpheresViz sph_viz;

// ============================================================
// 避障
// ============================================================
// 碰撞球用**从 mesh 拟合**的那套，不是 r1000::makeArmModel() 的手工 15 球。
// 手工球覆盖率不足（link2 漏 0.696 m），规划器会「以为」没撞。
static gpmp2::ArmModel g_arm_model;
static coll::SdfField  g_sdf;
static bool   g_obs_on   = true;    ///< O 键切换
static double g_obs_eps  = 0.03;    ///< 安全裕度（米）
static double g_obs_sigma = 5e-2;   ///< 避障因子权重

// ============================================================
// 工具
// ============================================================
static double rad2deg(double x) { return x * 180.0 / M_PI; }
static double deg2rad(double x) { return x * M_PI / 180.0; }

/// 当前 qpos 里的机械臂构型
static gtsam::Vector currentQ() {
  gtsam::Vector q(6);
  for (int i = 0; i < n_arm; ++i) q(i) = d->qpos[arm[i].qpos_adr];
  return q;
}

/// 用规划侧的 Arm 做 FK 拿末端位姿（相对 base_link）
/// 与规划器完全同一套 DH，避免 MuJoCo 世界系转换引入误差
static gtsam::Pose3 flangePoseFK(const gtsam::Vector& q) {
  static const gpmp2::Arm arm_fk = r1000::makeArm();
  std::vector<gtsam::Pose3> jpx;
  arm_fk.forwardKinematics(q, nullptr, jpx, nullptr);
  return jpx[5];
}

static void applyQ(const gtsam::Vector& q) {
  for (int i = 0; i < n_arm; ++i) d->qpos[arm[i].qpos_adr] = q(i);
  mj_forward(m, d);
}

// ============================================================
// 初始化
// ============================================================
static bool initModel() {
  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
  printf("Loading: %s\n", xml.c_str());
  m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) {
    printf("Load failed: %s\n", err);
    return false;
  }
  d = mj_makeData(m);

  n_arm = 0;
  for (int i = 0; i < m->nu && n_arm < 6; ++i) {
    const int jid = m->actuator_trnid[2 * i];
    if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
    ArmJoint& aj = arm[n_arm];
    aj.actuator_id = i;
    aj.joint_id    = jid;
    aj.qpos_adr    = m->jnt_qposadr[jid];
    aj.name        = mj_id2name(m, mjOBJ_JOINT, jid);
    n_arm++;
  }
  if (n_arm != 6) {
    printf("Expected 6 arm joints, found %d\n", n_arm);
    return false;
  }

  base_body   = mj_name2id(m, mjOBJ_BODY, "base_link");
  flange_body = mj_name2id(m, mjOBJ_BODY, "flange");
  if (base_body < 0 || flange_body < 0) {
    printf("base_link / flange body not found\n");
    return false;
  }

  pos_limits = r1000::tightPosLimits();

  int qadr[6];
  for (int i = 0; i < n_arm; ++i) qadr[i] = arm[i].qpos_adr;

  mj_forward(m, d);

  // ---- 碰撞球：从 mesh 顶点拟合 ----
  {
    coll::SphereFitter fitter(m, d, r1000::makeArm(), base_body,
                              gtsam::Vector::Zero(6));
    coll::FitOptions fo;
    fo.max_gap = 0.02;
    const gpmp2::BodySphereVector fitted =
        fitter.fitAll(coll::r1000BodyIds(m), fo);
    g_arm_model = gpmp2::ArmModel(r1000::makeArm(), fitted);
    printf("Collision spheres: %zu fitted (hand-placed model has %zu)\n",
           fitted.size(), r1000::makeBodySpheres().size());
  }
  sph_viz.init(g_arm_model, m, qadr, n_arm);

  // ---- 距离场：启动时建一次，之后只查询 ----
  {
    coll::SdfBuildOptions bo;
    bo.cell_size = 0.05;
    bo.bbox_min  = gtsam::Point3(-2.6, -2.6, -0.3);
    bo.bbox_max  = gtsam::Point3( 3.2,  2.6,  3.0);
    bo.robot_body_start = base_body;
    const auto t0 = std::chrono::high_resolution_clock::now();
    g_sdf = coll::buildSdfFromMujoco(m, d, bo);
    const auto t1 = std::chrono::high_resolution_clock::now();
    printf("SDF: %dx%dx%d @ %.0f mm, built in %.0f ms\n",
           g_sdf.nx(), g_sdf.ny(), g_sdf.nz(),
           g_sdf.cellSize() * 1000.0,
           std::chrono::duration<double, std::milli>(t1 - t0).count());
  }

  gizmo.init(m, d, base_body, flange_body);

  printf("Model: nq=%d nv=%d nu=%d  arm joints=%d  base=%d flange=%d\n",
         m->nq, m->nv, m->nu, n_arm, base_body, flange_body);
  printf("Grab sphere: center=(%.3f, %.3f, %.3f) local, R=%.3f m\n",
         gizmo.grabCenterLocal().x(), gizmo.grabCenterLocal().y(),
         gizmo.grabCenterLocal().z(), gizmo.grabRadius());
  return true;
}

// ============================================================
// 可达性预判（拖动时给幽灵球上色）
// ============================================================
static void updateReachability() {
  if (!gizmo.active()) return;
  const double now = glfwGetTime();
  if (now - last_ik_time < 0.12) return;
  last_ik_time = now;

  gptraj::Options o;
  double pe = 0.0, re = 0.0;
  gptraj::solveIK(g_arm_model, gizmo.targetInBase(), currentQ(), o, &pe, &re,
                  &pos_limits);

  reach_pos_err = pe;
  reach_rot_err = re;
  reach = (pe < o.goal_accept_pos && re < o.goal_accept_rot) ? 1 : 0;
}

// ============================================================
// 规划
// ============================================================
/**
 * 从当前构型规划到拖拽目标。
 *
 * @param live true = LIVE 模式（短时长、少支撑点，追求响应速度）
 * @return 是否规划成功并已开始回放
 */
static bool planToDragTarget(bool live) {
  if (!gizmo.hasTarget()) {
    last_msg = "no drag target";
    return false;
  }

  const gtsam::Pose3 target = gizmo.targetInBase();
  const double travel = gizmo.travel();

  // 位移太小就别规划了：解出来的会是一条几乎不动的轨迹，白花时间
  if (travel < 0.005) {
    last_msg = "target too close to start (<5mm)";
    return false;
  }

  gptraj::Options o;
  // Qc 走 Options::cart_qc_sigma（planToPose 内部替换），这里不用设 qc_sigma
  o.goal_pose_sigma = 1e-2;
  o.enable_obstacle = g_obs_on;
  o.sdf             = &g_sdf;
  o.obs_eps         = g_obs_eps;
  o.obs_sigma       = g_obs_sigma;

  if (live) {
    // 短轨迹：0.4 s，16 段。够平滑又能快速跟上鼠标
    o.total_time = 0.4;
    o.total_step = 16;
  } else {
    // 时长随位移自适应（按末端平均 0.35 m/s 估，夹在 [0.6, 2.5] s）
    o.total_time = drag::suggestDuration(travel);
    o.total_step = 24;
  }

  const auto t0 = std::chrono::high_resolution_clock::now();
  gptraj::Trajectory t = gptraj::planToPose(currentQ(), target, pos_limits, g_arm_model, o);
  const auto t1 = std::chrono::high_resolution_clock::now();

  last_plan_ms   = std::chrono::duration<double, std::milli>(t1 - t0).count();
  last_plan_iter = t.iterations;
  last_plan_ok   = t.ok;

  if (!t.ok) {
    // 失败时保留上一条轨迹，不要把它清掉（否则 HUD 和回放都会失效）
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "UNREACHABLE: pos err %.1f mm (need < %.1f mm)",
                  t.goal_pos_err * 1000.0, o.goal_accept_pos * 1000.0);
    last_msg = buf;
    if (!live) playing = false;
    return false;
  }

  traj = t;
  stats = gptraj::analyze(traj, pos_limits);

  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "OK: %d iter, %.1f ms, end err %.2f mm",
                traj.iterations, last_plan_ms, traj.goal_pos_err * 1000.0);
  last_msg = buf;

  play_t  = 0.0;
  playing = true;
  paused  = false;
  applyQ(traj.poseAt(0.0));
  return true;
}

// ============================================================
// 预置目标：1/2/3 关节空间，4/5/6 笛卡尔
// ============================================================
// 目标数据放在 include/demo_presets.hpp，headless 测试用的是同一份
static constexpr int N_GOALS      = presets::kNJoint;
static constexpr int N_CART_GOALS = presets::kNCart;

/// 用隐藏的参考角 FK 出目标位姿（规划器只看到结果 Pose3）
static gtsam::Pose3 cartGoalPose(int idx) {
  static const gpmp2::Arm arm_ref = r1000::makeArm();
  gtsam::Vector q(6);
  for (int i = 0; i < 6; ++i) q(i) = deg2rad(presets::kCartRefDeg[idx][i]);
  std::vector<gtsam::Pose3> jpx;
  arm_ref.forwardKinematics(q, nullptr, jpx, nullptr);
  return jpx[5];
}

/**
 * 关节空间目标（1/2/3）。
 *
 * 起点取**当前构型**而不是 Home：拖拽可能停在任意位置，
 * 只有接得上眼前姿态，回放第一帧才不会跳。
 */
static void planJointAndPlay(int idx) {
  if (gizmo.active()) gizmo.end();
  playing = false;

  const gtsam::Vector q_start = currentQ();
  gtsam::Vector q_goal(6);
  for (int i = 0; i < 6; ++i) q_goal(i) = deg2rad(presets::kJointDeg[idx][i]);

  printf("\n=== Joint goal #%d ===\n  from:", idx + 1);
  for (int i = 0; i < 6; ++i) printf(" %7.1f", rad2deg(q_start(i)));
  printf("\n  to  :");
  for (int i = 0; i < 6; ++i) printf(" %7.1f", presets::kJointDeg[idx][i]);
  printf("  (deg)\n");

  gptraj::Options o;
  o.total_time = 4.0;
  o.total_step = 24;
  o.enable_obstacle = g_obs_on;
  o.sdf             = &g_sdf;
  o.obs_eps         = g_obs_eps;
  o.obs_sigma       = g_obs_sigma;

  const auto t0 = std::chrono::high_resolution_clock::now();
  gptraj::Trajectory t =
      gptraj::planWithObstacle(q_start, q_goal, pos_limits, g_arm_model, o);
  const auto t1 = std::chrono::high_resolution_clock::now();

  last_plan_ms   = std::chrono::duration<double, std::milli>(t1 - t0).count();
  last_plan_iter = t.iterations;
  last_plan_ok   = t.ok;

  if (!t.ok) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "JOINT #%d FAILED: %s", idx + 1, t.info.c_str());
    last_msg = buf;
    printf("  [FAIL] %s\n", t.info.c_str());
    return;
  }

  traj  = t;
  stats = gptraj::analyze(traj, pos_limits);
  {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "JOINT #%d OK: %d iter, %.1f ms",
                  idx + 1, traj.iterations, last_plan_ms);
    last_msg = buf;
  }
  printf("  %s\n", traj.info.c_str());
  printf("  T=%.2fs, max|v|=%.2f rad/s, %.1f ms\n",
         traj.T, stats.max_abs_vel, last_plan_ms);

  play_t = 0.0;
  playing = true;
  paused = false;
  applyQ(traj.poseAt(0.0));
}

/**
 * 笛卡尔目标（4/5/6）：只给末端 Pose3，内部 IK + GP 联合优化。
 */
static void planCartAndPlay(int idx) {
  if (gizmo.active()) gizmo.end();
  playing = false;

  const gtsam::Vector q_start = currentQ();
  const gtsam::Pose3 goal = cartGoalPose(idx);

  printf("\n=== Cartesian goal #%d ===\n", idx + 1);
  printf("  target pose (base_link): pos (%.4f, %.4f, %.4f)\n",
         goal.translation().x(), goal.translation().y(), goal.translation().z());
  printf("  (planner only gets this Pose3 -- no joint angles)\n");

  gptraj::Options o;
  o.total_time = 2.0;
  o.total_step = 24;
  o.enable_obstacle = g_obs_on;
  o.sdf             = &g_sdf;
  o.obs_eps         = g_obs_eps;
  o.obs_sigma       = g_obs_sigma;

  const auto t0 = std::chrono::high_resolution_clock::now();
  gptraj::Trajectory t = gptraj::planToPose(q_start, goal, pos_limits, g_arm_model, o);
  const auto t1 = std::chrono::high_resolution_clock::now();

  last_plan_ms   = std::chrono::duration<double, std::milli>(t1 - t0).count();
  last_plan_iter = t.iterations;
  last_plan_ok   = t.ok;

  if (!t.ok) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "CART #%d UNREACHABLE: %.1f mm off",
                  idx + 1, t.goal_pos_err * 1000.0);
    last_msg = buf;
    printf("  [FAIL] %s\n", t.info.c_str());
    return;
  }

  traj  = t;
  stats = gptraj::analyze(traj, pos_limits);
  {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "CART #%d OK: %d iter, %.1f ms, err %.2f mm",
                  idx + 1, traj.iterations, last_plan_ms,
                  traj.goal_pos_err * 1000.0);
    last_msg = buf;
  }
  printf("  %s\n", traj.info.c_str());
  printf("  IK alone : pos %.3e m / rot %.5f deg\n",
         traj.ik_pos_err, rad2deg(traj.ik_rot_err));
  printf("  GP joint : pos %.3e m / rot %.5f deg\n",
         traj.goal_pos_err, rad2deg(traj.goal_rot_err));
  printf("  T=%.2fs, max|v|=%.2f rad/s\n", traj.T, stats.max_abs_vel);

  play_t = 0.0;
  playing = true;
  paused = false;
  applyQ(traj.poseAt(0.0));
}

// ============================================================
// 键盘
// ============================================================
static void printHelp() {
  printf("\n=== GP Drag Demo (%s) ===\n", kTitle);
  printf("  [Left drag on yellow sphere]  drag end effector, release to plan\n");
  printf("  [Left drag elsewhere]         rotate camera (as usual)\n");
  printf("  [1][2][3]  Joint-space goal #1..#%d\n", N_GOALS);
  printf("  [4][5][6]  Cartesian goal #1..#%d  (Pose3 only, no joint angles)\n",
         N_CART_GOALS);
  printf("  [L]      RELEASE (plan on release) <-> LIVE (plan while dragging)\n");
  printf("  [R]      Back to Home (clear trajectory)\n");
  printf("  [Space]  Pause / Resume playback\n");
  printf("  [+][-]   Time scale (0.1x ~ 3.0x)\n");
  printf("  [O]      Obstacle avoidance ON / OFF\n");
  printf("  [V]      Show/hide collision spheres\n");
  printf("  [B]      Sphere color: per-link <-> single\n");
  printf("  [H]      Help\n");
  printf("  [ESC]    Exit\n\n");
}

static void keyboard(GLFWwindow* w, int key, int, int act, int) {
  if (act != GLFW_PRESS) return;
  switch (key) {
    case GLFW_KEY_ESCAPE:
      glfwSetWindowShouldClose(w, GLFW_TRUE);
      break;
    case GLFW_KEY_H:
      printHelp();
      break;
    case GLFW_KEY_1: planJointAndPlay(0); break;
    case GLFW_KEY_2: planJointAndPlay(1); break;
    case GLFW_KEY_3: planJointAndPlay(2); break;
    case GLFW_KEY_4: planCartAndPlay(0); break;
    case GLFW_KEY_5: planCartAndPlay(1); break;
    case GLFW_KEY_6: planCartAndPlay(2); break;
    case GLFW_KEY_L:
      live_mode = !live_mode;
      printf("[Mode] %s\n", live_mode ? "LIVE (re-plan while dragging)"
                                      : "RELEASE (plan on mouse release)");
      break;
    case GLFW_KEY_R:
      traj = gptraj::Trajectory();
      stats = gptraj::TrajectoryStats();
      play_t = 0.0;
      playing = false;
      reach = -1;
      last_msg = "drag the flange to plan";
      applyQ(gtsam::Vector::Zero(6));
      printf("[Reset] Home\n");
      break;
    case GLFW_KEY_O:
      g_obs_on = !g_obs_on;
      printf("[Obstacle] %s (eps=%.0f mm, sigma=%.0e)\n",
             g_obs_on ? "ON" : "OFF", g_obs_eps * 1000.0, g_obs_sigma);
      break;
    case GLFW_KEY_V:
      sph_viz.toggle();
      printf("[Spheres] %s (%zu)\n", sph_viz.visible() ? "ON" : "OFF",
             sph_viz.numSpheres());
      break;
    case GLFW_KEY_B:
      sph_viz.toggleColorMode();
      printf("[Spheres] color = %s\n", sph_viz.perLinkColor() ? "per-link" : "single");
      break;
    case GLFW_KEY_SPACE:
      if (traj.ok) {
        paused = !paused;
        printf("[%s]\n", paused ? "PAUSED" : "RESUMED");
      }
      break;
    case GLFW_KEY_EQUAL:
    case GLFW_KEY_KP_ADD:
      speed = std::min(3.0, speed + 0.1);
      printf("[Speed] x%.1f\n", speed);
      break;
    case GLFW_KEY_MINUS:
    case GLFW_KEY_KP_SUBTRACT:
      speed = std::max(0.1, speed - 0.1);
      printf("[Speed] x%.1f\n", speed);
      break;
  }
}

// ============================================================
// 鼠标
// ============================================================
static bool btn_left = false, btn_mid = false, btn_right = false;
static double lastx = 0, lasty = 0;

static void mouseButton(GLFWwindow* w, int button, int act, int) {
  double mx, my;
  glfwGetCursorPos(w, &mx, &my);
  int width, height;
  glfwGetWindowSize(w, &width, &height);

  if (button == GLFW_MOUSE_BUTTON_LEFT) {
    if (act == GLFW_PRESS) {
      // 先试着抓末端；抓不到才轮到相机旋转
      const gtsam::Pose3 flange = flangePoseFK(currentQ());
      if (gizmo.begin(scn, flange, mx, my, width, height)) {
        // 抓住末端：停止回放，把起点锁在当前姿态
        playing = false;
        reach = -1;
        last_ik_time = 0.0;
        has_planned = false;
        last_msg = "dragging...";
        printf("[Drag] grabbed flange at (%.3f, %.3f, %.3f)\n",
               flange.translation().x(), flange.translation().y(),
               flange.translation().z());
        btn_left = false;
        glfwGetCursorPos(w, &lastx, &lasty);
        return;
      }
    } else if (act == GLFW_RELEASE && gizmo.active()) {
      // 松手：RELEASE 模式下在这里规划
      const bool was_live = live_mode;
      const double travel = gizmo.travel();
      printf("[Drag] released, travel = %.1f mm\n", travel * 1000.0);
      if (!was_live && travel >= 0.005) {
        planToDragTarget(false);
      }
      gizmo.end();
      reach = -1;
      btn_left = false;
      // 拖拽期间没有更新过 lastx/lasty，这里必须补上，
      // 否则下一次相机旋转会从拖拽起点算位移，画面会跳一下
      glfwGetCursorPos(w, &lastx, &lasty);
      return;
    }
  }

  btn_left  = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT)   == GLFW_PRESS;
  btn_mid   = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
  btn_right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT)  == GLFW_PRESS;
  glfwGetCursorPos(w, &lastx, &lasty);
}

static void mouseMove(GLFWwindow* w, double x, double y) {
  // 拖拽优先：一旦抓住末端，鼠标移动只作用于目标位姿
  if (gizmo.active()) {
    gizmo.update(x, y);
    return;
  }

  if (!btn_left && !btn_mid && !btn_right) return;
  const double dx = x - lastx, dy = y - lasty;
  lastx = x; lasty = y;
  int width, height;
  glfwGetWindowSize(w, &width, &height);
  const bool shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                     glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
  mjtMouse action;
  if (btn_right)     action = shift ? mjMOUSE_MOVE_H   : mjMOUSE_MOVE_V;
  else if (btn_left) action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  else               action = mjMOUSE_ZOOM;
  mjv_moveCamera(m, action, dx / height, dy / height, &cam);
}

static void scroll(GLFWwindow*, double, double yo) {
  mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * yo, &cam);
}

// ============================================================
// HUD
// ============================================================
static void renderHud(mjrRect viewport) {
  char buf[2048];
  std::string hud;

  snprintf(buf, sizeof(buf), "%s   [%s]\n", kTitle,
           live_mode ? "LIVE" : "RELEASE");
  hud += buf;
  hud += "==========================================\n";

  // ---- 拖拽状态 ----
  if (gizmo.active()) {
    const gtsam::Pose3& tp = gizmo.targetInBase();
    snprintf(buf, sizeof(buf),
             "DRAGGING   travel %6.1f mm   target (%.3f, %.3f, %.3f)\n",
             gizmo.travel() * 1000.0,
             tp.translation().x(), tp.translation().y(), tp.translation().z());
    hud += buf;

    if (reach < 0) {
      hud += "Reach:  checking...\n";
    } else if (reach == 1) {
      snprintf(buf, sizeof(buf), "Reach:  REACHABLE  (IK err %.2f mm)\n",
               reach_pos_err * 1000.0);
      hud += buf;
    } else {
      snprintf(buf, sizeof(buf),
               "Reach:  OUT OF WORKSPACE  (IK err %.1f mm, rot %.2f deg)\n",
               reach_pos_err * 1000.0, rad2deg(reach_rot_err));
      hud += buf;
    }
    hud += "       release to plan\n\n";
  } else {
    hud += "Drag the yellow sphere, or press 1-3 (joint) / 4-6 (cart)\n\n";
  }

  // ---- 避障状态 ----
  snprintf(buf, sizeof(buf),
           "Obstacle: %s   eps=%.0f mm   sigma=%.0e   %zu spheres\n",
           g_obs_on ? "ON " : "OFF", g_obs_eps * 1000.0, g_obs_sigma,
           g_arm_model.nr_body_spheres());
  hud += buf;

  // ---- 最近一次规划 ----
  snprintf(buf, sizeof(buf), "Last:  %s\n", last_msg.c_str());
  hud += buf;

  // ---- 轨迹 ----
  if (traj.ok) {
    snprintf(buf, sizeof(buf),
             "Traj:  N=%d  T=%.2fs  play %.2f/%.2fs  x%.1f  %s\n",
             traj.N, traj.T, play_t, traj.T, speed,
             playing ? (paused ? "PAUSED" : "PLAYING") : "DONE");
    hud += buf;

    snprintf(buf, sizeof(buf),
             "Goal:  pos err %.2e m   rot err %.4f deg\n",
             traj.goal_pos_err, rad2deg(traj.goal_rot_err));
    hud += buf;

    snprintf(buf, sizeof(buf),
             "max|v|=%.2f rad/s (J%d)   max|dv/dt|=%.1f rad/s^2   limits %s\n",
             stats.max_abs_vel, stats.max_vel_joint + 1, stats.max_abs_acc,
             stats.pos_limit_ok ? "OK" : "BAD");
    hud += buf;
  } else {
    hud += "Traj:  (none)\n";
  }

  // ---- 关节表 ----
  hud += "\n   Joint      q(rad)    q(deg)    v(rad/s)\n";
  hud += "   ----------------------------------------\n";
  gtsam::Vector qc, vc;
  if (traj.ok) {
    traj.poseVelAt(play_t, &qc, &vc);
  } else {
    qc = currentQ();
    vc = gtsam::Vector::Zero(6);
  }
  for (int i = 0; i < n_arm; ++i) {
    snprintf(buf, sizeof(buf), "   J%d %-7s  %8.4f  %8.2f  %9.4f\n",
             i + 1, arm[i].name, qc(i), rad2deg(qc(i)), vc(i));
    hud += buf;
  }

  if (sph_viz.ready() && sph_viz.visible()) {
    snprintf(buf, sizeof(buf), "\n   spheres: %zu (%s)\n",
             sph_viz.numSpheres(), sph_viz.perLinkColor() ? "link" : "one");
    hud += buf;
  }

  hud += "\n";
  hud += "1-3:JointGoal  4-6:CartGoal  L:DragMode  R:Home\n";
  hud += "O:Obstacle  Space:Pause  +/-:Speed  V:Spheres  ESC:Exit";

  mjr_overlay(mjFONTSCALE_200, mjGRID_TOPLEFT, viewport, "", hud.c_str(), &con);
}

// ============================================================
// 抓取提示球（法兰位置）
// ============================================================
static void renderGrabHint(mjvScene* s) {
  // 球心用 MuJoCo flange body 的位姿变换（不是 Arm 的 DH 帧，两者朝向差一个偏置）
  const gtsam::Pose3 Tf = drag::bodyPose(d, flange_body);
  const gtsam::Point3 c = Tf * gizmo.grabCenterLocal();
  const double R = gizmo.grabRadius();

  mjtNum pos[3] = {c.x(), c.y(), c.z()};

  // ---- 外圈：可抓范围（很淡，只做提示）----
  if (s->ngeom < s->maxgeom) {
    mjtNum rsize[3] = {R, R, R};
    const float r_rgba[4] = {0.98f, 0.85f, 0.20f, 0.06f};
    mjvGeom* g = &s->geoms[s->ngeom];
    mjv_initGeom(g, mjGEOM_SPHERE, rsize, pos, nullptr, r_rgba);
    g->transparent = 1;
    g->category = mjCAT_DECOR;
    s->ngeom++;
  }

  // ---- 中心：执行器位置标记 ----
  if (s->ngeom < s->maxgeom) {
    mjtNum csize[3] = {0.05, 0.05, 0.05};
    const float c_rgba[4] = {0.98f, 0.85f, 0.20f, 0.65f};
    mjvGeom* g = &s->geoms[s->ngeom];
    mjv_initGeom(g, mjGEOM_SPHERE, csize, pos, nullptr, c_rgba);
    g->transparent = 1;
    g->category = mjCAT_DECOR;
    s->ngeom++;
  }
}

// ============================================================
// main
// ============================================================
int main(int argc, const char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);

  bool auto_run = false;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--live") == 0 || strcmp(argv[i], "-l") == 0) {
      live_mode = true;
    } else if (strcmp(argv[i], "--auto") == 0 || strcmp(argv[i], "-a") == 0) {
      auto_run = true;
    } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
      printf("Usage: gp_drag_demo [--live] [--auto]\n");
      printf("  --live  start in LIVE mode (re-plan while dragging)\n");
      printf("  --auto  plan joint goal #1 immediately (timing check)\n");
      return 0;
    }
  }

  if (!initModel()) return 1;

  if (!glfwInit()) mju_error("GLFW init failed");
  GLFWwindow* window = glfwCreateWindow(1280, 960, "GP Drag Demo", nullptr, nullptr);
  if (!window) mju_error("Could not create window");
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  glfwShowWindow(window);

  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);
  opt.flags[mjVIS_TEXTURE] = 1;
  mjv_makeScene(m, &scn, 10000);
  mjr_makeContext(m, &con, mjFONTSCALE_200);

  cam.lookat[0] = 0.8; cam.lookat[1] = 0.0; cam.lookat[2] = 1.5;
  cam.distance = 4.5; cam.azimuth = 135; cam.elevation = -25;

  glfwSetKeyCallback(window, keyboard);
  glfwSetCursorPosCallback(window, mouseMove);
  glfwSetMouseButtonCallback(window, mouseButton);
  glfwSetScrollCallback(window, scroll);

  printHelp();

  applyQ(gtsam::Vector::Zero(6));
  if (auto_run) planJointAndPlay(0);

  double last_time = glfwGetTime();

  while (!glfwWindowShouldClose(window)) {
    const double now = glfwGetTime();
    double frame_dt = now - last_time;
    last_time = now;
    if (frame_dt > 0.1) frame_dt = 0.1;

    // ---- LIVE 模式：上一条播完、且目标确实移动了，才规划下一条 ----
    //
    // 不能按固定时间间隔强行重规划：那样每 80ms 就把 play_t 归零，
    // 机械臂永远只走完轨迹的前 10%，看起来像卡住不动。
    // 正确节奏是「走完一小段 → 看目标变没变 → 变了再规划」。
    if (gizmo.active() && live_mode && !playing) {
      const gtsam::Point3 cur = gizmo.targetWorld().translation();
      if (!has_planned ||
          (cur - last_planned_target).norm() > live_min_step) {
        last_planned_target = cur;
        has_planned = true;
        planToDragTarget(true);
      }
    }

    // ---- 拖动时刷新可达性提示 ----
    if (gizmo.active()) updateReachability();

    // ---- 推进回放时间 ----
    if (traj.ok && playing && !paused) {
      play_t += frame_dt * speed;
      if (play_t >= traj.T) {
        play_t = traj.T;
        playing = false;
        printf("[Play] done (t=%.2fs)\n", play_t);
      }
    }

    // ---- 把轨迹写进 qpos ----
    if (traj.ok) applyQ(traj.poseAt(play_t));

    // ---- 渲染 ----
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
    mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);

    // 以下三个必须插在 updateScene 之后：它会重置 scn.ngeom
    sph_viz.render(m, d, &scn);
    renderGrabHint(&scn);
    if (gizmo.active()) {
      // 绿 = 可达 / 红 = 不可达 / 黄 = 未知
      float rgba[4];
      if (reach == 1)      { rgba[0] = 0.20f; rgba[1] = 0.90f; rgba[2] = 0.45f; }
      else if (reach == 0) { rgba[0] = 0.95f; rgba[1] = 0.28f; rgba[2] = 0.25f; }
      else                 { rgba[0] = 0.98f; rgba[1] = 0.85f; rgba[2] = 0.20f; }
      rgba[3] = 0.75f;
      gizmo.render(&scn, rgba);
    }

    mjr_render(viewport, &scn, &con);
    renderHud(viewport);
    glfwSwapBuffers(window);
    glfwPollEvents();
  }

  mjv_freeScene(&scn);
  mjr_freeContext(&con);
  mj_deleteData(d);
  mj_deleteModel(m);
  glfwTerminate();
  return 0;
}
