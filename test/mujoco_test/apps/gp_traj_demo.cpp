/**
 *  @file  gp_traj_demo.cpp
 *  @brief GP 轨迹规划 + MuJoCo 回放（验证 GP 框架已集成进仿真）
 *
 *  ── 这个程序做了什么 ────────────────────────────────────────────────
 *   1. 用 GPMP2 的 GP 先验解一条从 Home 到目标构型的轨迹（因子图 + LM 优化）
 *   2. 用 GP 插值器在任意时刻 t 算出连续状态 (q(t), v(t))
 *   3. 把 q(t) 写进 MuJoCo 的 qpos，让机械臂沿这条轨迹动起来
 *   4. HUD 上同时显示位姿和速度，可以直观看出速度是连续的
 *
 *  ── 按键 ────────────────────────────────────────────────────────────
 *   G      重新规划并回放（当前目标点）
 *   1/2/3  切换目标构型，并立即重新规划
 *   R      回到 Home（清空轨迹）
 *   Space  暂停 / 继续
 *   + / -  时间缩放（0.1x ~ 3.0x）
 *   H      打印帮助
 *   ESC    退出
 *
 *  ── 编译 ────────────────────────────────────────────────────────────
 *   cmake --build build --target gp_traj_demo
 *   ./bin/gp_traj_demo.exe
 **/

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "gp_traj_planner.hpp"
#include "r1000_model.hpp"
#include "collision_spheres_viz.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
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
// 机械臂关节映射
// ============================================================
struct ArmJoint {
  int actuator_id = -1;
  int joint_id    = -1;
  int qpos_adr    = -1;
  int dof_adr     = -1;
  const char* name = "";
};

static ArmJoint arm[6];
static int n_arm = 0;

static const char* kTitle = "FANUC R-1000iA/100F";

// ============================================================
// 目标构型（示教器角度，度）—— 都落在紧限位内
// ============================================================
static const double GOALS_DEG[][6] = {
    { 30.0,  25.0, -15.0,  40.0,  30.0, -50.0},
    {-45.0,  40.0,  10.0, -60.0, -40.0,  70.0},
    { 60.0,  10.0,  35.0,   0.0,  60.0,   0.0},
};
static const int N_GOALS = sizeof(GOALS_DEG) / sizeof(GOALS_DEG[0]);

// ============================================================
// 笛卡尔目标（方案 B）
// ============================================================
// 这里的关节角只用来 FK 出目标 Pose3，规划器**拿不到**它们，
// 只能从 Pose3 反解 —— 这样才能证明真的是笛卡尔目标规划。
static const double CART_REF_DEG[][6] = {
    { 25.0,  40.0, -35.0,  50.0,  55.0, -40.0},
    {-50.0,  30.0,  20.0, -70.0,  35.0,  60.0},
    { 10.0,  55.0, -20.0,  20.0,  75.0, -25.0},
};
static const int N_CART_GOALS = sizeof(CART_REF_DEG) / sizeof(CART_REF_DEG[0]);

// ============================================================
// GP 规划状态
// ============================================================
static gtsam::Vector  q_home;        // Home 构型（弧度）
static gtsam::Matrix  pos_limits;    // dof×2 位置限位
static gtsam::Matrix  vel_limits;    // dof×2 速度限位
static gptraj::Trajectory traj;
static gptraj::TrajectoryStats stats;

static int    goal_idx = 0;
static bool   cart_mode = false;     // true = 当前轨迹来自笛卡尔目标
static double play_t   = 0.0;
static bool   playing  = false;
static bool   paused   = false;
static double speed    = 1.0;

// 碰撞球可视化（用的是规划器同一套球，不是另画的近似）
static collviz::CollisionSpheresViz sph_viz;

// ============================================================
// 工具
// ============================================================
static double deg2rad(double x) { return x * M_PI / 180.0; }
static double rad2deg(double x) { return x * 180.0 / M_PI; }

static gtsam::Vector goalVec(int idx) {
  gtsam::Vector q(6);
  for (int i = 0; i < 6; ++i) q(i) = deg2rad(GOALS_DEG[idx][i]);
  return q;
}

/// 用「隐藏的参考构型」FK 出目标位姿（规划器只看到结果 Pose3）
static gtsam::Pose3 cartGoalPose(int idx) {
  static const gpmp2::Arm arm = r1000::makeArm();
  gtsam::Vector q(6);
  for (int i = 0; i < 6; ++i) q(i) = deg2rad(CART_REF_DEG[idx][i]);
  std::vector<gtsam::Pose3> jpx;
  arm.forwardKinematics(q, nullptr, jpx, nullptr);
  return jpx[5];
}

// ============================================================
// 初始化：加载模型、找关节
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
    aj.dof_adr     = m->jnt_dofadr[jid];
    aj.name        = mj_id2name(m, mjOBJ_JOINT, jid);
    n_arm++;
  }
  if (n_arm != 6) {
    printf("Expected 6 arm joints, found %d\n", n_arm);
    return false;
  }

  // Home = 全零（R-1000iA 的零位是竖直朝上）
  q_home = gtsam::Vector::Zero(6);

  // 规划用紧限位（J4/J6 的 ±2π 收到 ±π，避免优化器给绕圈解）
  pos_limits = r1000::tightPosLimits();
  vel_limits = r1000::jointVelLimits();

  printf("Model: nq=%d nv=%d nu=%d, arm joints=%d\n", m->nq, m->nv, m->nu, n_arm);
  for (int i = 0; i < n_arm; ++i)
    printf("  J%d %-8s qpos_adr=%d  range=[%+.3f, %+.3f] rad\n",
           i + 1, arm[i].name, arm[i].qpos_adr,
           pos_limits(i, 0), pos_limits(i, 1));

  // 碰撞球可视化：用 r1000::makeArmModel()，与规划器完全同一套球
  int qadr[6];
  for (int i = 0; i < n_arm; ++i) qadr[i] = arm[i].qpos_adr;
  sph_viz.init(r1000::makeArmModel(), m, qadr, n_arm);
  printf("Collision spheres: %zu (press V to show)\n", sph_viz.numSpheres());

  return true;
}

/// 把构型写进 MuJoCo 并刷新（不跑物理）
static void applyQ(const gtsam::Vector& q) {
  for (int i = 0; i < n_arm; ++i) d->qpos[arm[i].qpos_adr] = q(i);
  mj_forward(m, d);
}

static void goHome() {
  traj = gptraj::Trajectory();
  stats = gptraj::TrajectoryStats();
  play_t = 0.0;
  playing = false;
  applyQ(q_home);
  printf("[Reset] Home\n");
}

// ============================================================
// 规划 + 回放
// ============================================================

/// 打印规划结果（关节目标 / 笛卡尔目标共用）
static void reportPlan(const gptraj::Options& o, double ms) {
  stats = gptraj::analyze(traj, pos_limits);

  printf("  dof=%d  N=%d (支撑点 %d)  dt=%.4f s  T=%.2f s  Qc=%.3f\n",
         traj.dof, traj.N, traj.N + 1, traj.dt, traj.T, o.qc_sigma * o.qc_sigma);
  printf("  LM: %d iter,  error %.4e -> %.4e  (%.1f ms)\n",
         traj.iterations, traj.err_before, traj.err_after, ms);
  printf("  %s\n", traj.info.c_str());

  // 笛卡尔模式下，把「单独 IK」和「GP 联合」的精度都报出来，方便对比
  if (traj.has_goal_pose) {
    printf("  IK  alone : pos %.3e m / rot %.5f deg\n",
           traj.ik_pos_err, rad2deg(traj.ik_rot_err));
    printf("  GP  joint : pos %.3e m / rot %.5f deg\n",
           traj.goal_pos_err, rad2deg(traj.goal_rot_err));
  }

  printf("  max |v| = %.3f rad/s = %.1f deg/s  (J%d)\n",
         stats.max_abs_vel, rad2deg(stats.max_abs_vel), stats.max_vel_joint + 1);
  printf("  max |dv/dt| = %.3f rad/s^2\n", stats.max_abs_acc);
  if (stats.pos_limit_ok)
    printf("  joint limits: OK\n");
  else
    printf("  joint limits: VIOLATED by %.4f rad on J%d\n",
           stats.worst_limit_violation, stats.worst_limit_joint + 1);

  bool vel_ok = true;
  for (int i = 0; i <= traj.N; ++i)
    for (int j = 0; j < 6; ++j)
      if (std::fabs(traj.v[i](j)) > vel_limits(j, 1) + 1e-9) vel_ok = false;
  printf("  velocity limits: %s\n", vel_ok ? "OK" : "EXCEEDED");
}

/// 统一的回放起点
static void startPlayback() {
  play_t = 0.0;
  playing = true;
  paused = false;
  applyQ(traj.poseAt(0.0));
}

/// 关节空间目标（按键 1/2/3）
static void planAndPlay(int goal_index) {
  goal_idx = goal_index;
  cart_mode = false;
  const gtsam::Vector q_goal = goalVec(goal_idx);

  printf("\n=== GP plan: Home -> Joint Goal #%d ===\n", goal_idx + 1);
  printf("  goal(deg): ");
  for (int i = 0; i < 6; ++i) printf("%7.1f ", GOALS_DEG[goal_idx][i]);
  printf("\n");

  gptraj::Options o;
  o.total_time = 4.0;
  o.total_step = 24;
  o.qc_sigma   = 1.0;

  const auto t0 = std::chrono::high_resolution_clock::now();
  traj = gptraj::plan(q_home, q_goal, pos_limits, o);
  const auto t1 = std::chrono::high_resolution_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  if (!traj.ok) {
    printf("  [FAIL] plan did not converge. %s\n", traj.info.c_str());
    playing = false;
    return;
  }
  reportPlan(o, ms);
  startPlayback();
}

/// 笛卡尔目标（按键 4/5/6）：只给末端 Pose3，不给关节角
static void planCartAndPlay(int cart_index) {
  goal_idx = cart_index;
  cart_mode = true;
  const gtsam::Pose3 goal = cartGoalPose(cart_index);

  printf("\n=== GP plan: Home -> Cartesian Goal #%d ===\n", cart_index + 1);
  printf("  target pose (base_link): pos (%.4f, %.4f, %.4f)\n",
         goal.translation().x(), goal.translation().y(), goal.translation().z());
  printf("  (规划器只拿到这个 Pose3，内部自行 IK + GP 联合优化)\n");

  gptraj::Options o;
  o.total_time = 4.0;
  o.total_step = 24;
  o.qc_sigma   = 1.0;
  o.goal_pose_sigma = 1e-2;

  // arm_model 必须活得比 traj 久，所以用局部变量而不是临时对象
  const gpmp2::ArmModel arm_model = r1000::makeArmModel();

  const auto t0 = std::chrono::high_resolution_clock::now();
  traj = gptraj::planToPose(q_home, goal, pos_limits, arm_model, o);
  const auto t1 = std::chrono::high_resolution_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  if (!traj.ok) {
    printf("  [FAIL] cartesian goal not reached. %s\n", traj.info.c_str());
    playing = false;
    return;
  }
  reportPlan(o, ms);
  startPlayback();
}

// ============================================================
// 键盘
// ============================================================
static void printHelp() {
  printf("\n=== GP Trajectory Demo (%s) ===\n", kTitle);
  printf("  [G]      Re-plan & play (current goal)\n");
  printf("  [1][2][3] Joint-space goal #1..#%d\n", N_GOALS);
  printf("  [4][5][6] Cartesian goal #1..#%d  (Pose3 only, no joint angles)\n", N_CART_GOALS);
  printf("  [R]      Back to Home (clear trajectory)\n");
  printf("  [Space]  Pause / Resume\n");
  printf("  [+][-]   Time scale (0.1x ~ 3.0x)\n");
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
    case GLFW_KEY_G:
      if (cart_mode) planCartAndPlay(goal_idx);
      else           planAndPlay(goal_idx);
      break;
    case GLFW_KEY_1: planAndPlay(0); break;
    case GLFW_KEY_2: planAndPlay(1); break;
    case GLFW_KEY_3: planAndPlay(2); break;
    case GLFW_KEY_4: planCartAndPlay(0); break;
    case GLFW_KEY_5: planCartAndPlay(1); break;
    case GLFW_KEY_6: planCartAndPlay(2); break;
    case GLFW_KEY_R:
      goHome();
      break;
    case GLFW_KEY_V:
      sph_viz.toggle();
      printf("[Spheres] %s (%zu spheres)\n",
             sph_viz.visible() ? "ON" : "OFF", sph_viz.numSpheres());
      break;
    case GLFW_KEY_B:
      sph_viz.toggleColorMode();
      printf("[Spheres] color = %s\n",
             sph_viz.perLinkColor() ? "per-link" : "single");
      break;
    case GLFW_KEY_SPACE:
      paused = !paused;
      printf("[%s]\n", paused ? "PAUSED" : "RESUMED");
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
// 鼠标：只保留相机操作
// ============================================================
static bool btn_left = false, btn_mid = false, btn_right = false;
static double lastx = 0, lasty = 0;

static void mouseButton(GLFWwindow* w, int button, int act, int) {
  btn_left  = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT)   == GLFW_PRESS;
  btn_mid   = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
  btn_right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT)  == GLFW_PRESS;
  glfwGetCursorPos(w, &lastx, &lasty);
}

static void mouseMove(GLFWwindow* w, double x, double y) {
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

  // ---- 标题 ----
  snprintf(buf, sizeof(buf), "%s  ::  GP TRAJECTORY  %s\n",
           kTitle, paused ? "[PAUSED]" : "");
  hud += buf;
  hud += "========================================\n";

  // ---- 规划信息 ----
  if (!traj.ok) {
    hud += "Plan: (none)   [1-3] joint goal  [4-6] cartesian goal\n\n";
  } else {
    snprintf(buf, sizeof(buf),
             "Plan: %s  N=%d  dt=%.3fs  T=%.2fs  Qc=%.2f\n",
             cart_mode ? "CARTESIAN" : "JOINT",
             traj.N, traj.dt, traj.T, traj.qc_sigma * traj.qc_sigma);
    hud += buf;
    snprintf(buf, sizeof(buf),
             "LM:   %d iter   err %.2e -> %.2e\n",
             traj.iterations, traj.err_before, traj.err_after);
    hud += buf;
    if (traj.has_goal_pose) {
      snprintf(buf, sizeof(buf),
               "Goal: pos %.2e m   rot %.4f deg   (IK alone %.2e m)\n",
               traj.goal_pos_err, rad2deg(traj.goal_rot_err), traj.ik_pos_err);
      hud += buf;
    }
    snprintf(buf, sizeof(buf),
             "Play: t=%5.2fs / %.2fs   speed x%.1f   %s\n\n",
             play_t, traj.T, speed,
             playing ? (paused ? "PAUSED" : "PLAYING") : "DONE");
    hud += buf;
  }

  // ---- 关节表：q / v ----
  hud += "   Joint      q(rad)    q(deg)    v(rad/s)  v(deg/s)\n";
  hud += "   -----------------------------------------------------\n";

  gtsam::Vector qc, vc;
  if (traj.ok) {
    traj.poseVelAt(play_t, &qc, &vc);
  } else {
    qc = gtsam::Vector::Zero(6);
    vc = gtsam::Vector::Zero(6);
    for (int i = 0; i < n_arm; ++i) qc(i) = d->qpos[arm[i].qpos_adr];
  }
  for (int i = 0; i < n_arm; ++i) {
    snprintf(buf, sizeof(buf),
             "   J%d %-7s  %8.4f  %8.2f  %9.4f  %9.2f\n",
             i + 1, arm[i].name, qc(i), rad2deg(qc(i)),
             vc(i), rad2deg(vc(i)));
    hud += buf;
  }
  hud += "   -----------------------------------------------------\n";

  // ---- 轨迹质量 ----
  if (traj.ok) {
    snprintf(buf, sizeof(buf),
             "   max|v|=%.3f rad/s (J%d)   max|dv/dt|=%.2f rad/s^2\n",
             stats.max_abs_vel, stats.max_vel_joint + 1, stats.max_abs_acc);
    hud += buf;
    snprintf(buf, sizeof(buf), "   limits: pos %s   (viol %.4f rad)\n",
             stats.pos_limit_ok ? "OK" : "BAD", stats.worst_limit_violation);
    hud += buf;

    // 进度条
    const int bar_w = 32;
    int fill = (int)((play_t / traj.T) * bar_w);
    if (fill < 0) fill = 0;
    if (fill > bar_w) fill = bar_w;
    hud += "   [";
    for (int i = 0; i < bar_w; ++i) hud += (i < fill) ? '#' : '.';
    hud += "]\n";
  }

  // ---- 碰撞球状态 ----
  if (sph_viz.ready()) {
    snprintf(buf, sizeof(buf), "   spheres: %s  %zu balls  color=%s\n",
             sph_viz.visible() ? "ON " : "OFF",
             sph_viz.numSpheres(),
             sph_viz.perLinkColor() ? "link" : "one");
    hud += buf;
  }

  // ---- 按键 ----
  hud += "\n";
  hud += "G:Plan  1-3:JointGoal  4-6:CartGoal  R:Home\n";
  hud += "Space:Pause  +/-:Speed  V:Spheres  B:Color  ESC:Exit";

  mjr_overlay(mjFONTSCALE_200, mjGRID_TOPLEFT, viewport, "", hud.c_str(), &con);
}

// ============================================================
// main
// ============================================================
int main(int argc, const char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);

  bool auto_plan = false;
  bool auto_cart = false;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--auto") == 0 || strcmp(argv[i], "-a") == 0) auto_plan = true;
    else if (strcmp(argv[i], "--cart") == 0 || strcmp(argv[i], "-c") == 0) auto_cart = true;
    else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
      printf("Usage: gp_traj_demo [--auto|--cart]\n");
      printf("  --auto  plan joint goal #1 and start playing immediately\n");
      printf("  --cart  plan cartesian goal #1 (Pose3 only) and start playing\n");
      return 0;
    }
  }

  if (!initModel()) return 1;

  // GLFW + 可视化
  if (!glfwInit()) mju_error("GLFW init failed");
  GLFWwindow* window = glfwCreateWindow(1280, 960, "GP Trajectory Demo", nullptr, nullptr);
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

  applyQ(q_home);
  if (auto_cart)      planCartAndPlay(0);
  else if (auto_plan) planAndPlay(0);

  double last_time = glfwGetTime();

  while (!glfwWindowShouldClose(window)) {
    // ---- 用墙钟推进轨迹时间 ----
    const double now = glfwGetTime();
    double frame_dt = now - last_time;
    last_time = now;
    if (frame_dt > 0.1) frame_dt = 0.1;   // 拖窗口后防止跳变

    if (traj.ok && playing && !paused) {
      play_t += frame_dt * speed;
      if (play_t >= traj.T) {
        play_t = traj.T;
        playing = false;
        printf("[Play] finished (t=%.2fs)\n", play_t);
      }
    }

    // ---- 把 GP 轨迹的 q(t) 写进 MuJoCo ----
    if (traj.ok) applyQ(traj.poseAt(play_t));

    // ---- 渲染 ----
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
    mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);
    // 碰撞球必须插在 updateScene 之后：那一句会把 scn.ngeom 重置掉
    sph_viz.render(m, d, &scn);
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
