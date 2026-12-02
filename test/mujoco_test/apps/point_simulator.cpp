// ============================================================
// point_simulator.cpp
// 机械臂点位仿真器 —— pickin / pickout 路径仿真（x1 侧抓）
//
// 架构照搬 gp_drag_demo.cpp 的"模型初始化 + GP 规划 + 回放"流程，
// 只是把"鼠标拖拽给目标"换成"按名字走示教点位，分段规划、首尾相接"：
//
//   pickin:  P11 -> P3 -> P4 -> P5 -> P2 -> (贴近目标箱子的抓取位姿)
//   pickout: (抓取后构型) -> P7 -> P10 -> P9 -> P15
//
// 场景初始化（建模 + 碰撞球拟合 + SDF）、点位表/分段规划、GLFW 窗口样板
// 这三块分别聚类到 include/pickplace_scene.hpp、include/pickplace_motion.hpp、
// include/mj_gl_viewer.hpp 里，和 tests/pickin_pickout_test.cpp、
// tests/pickin_pickout_gui_test.cpp 共用同一份实现（点位数值、抓取算法只有
// 一份，不会出现"GUI 版和无 GUI 版各自改各自、结果悄悄分叉"）。
//
// 抓取目标：真实系统里抓取点来自外部视觉测出的箱子位姿（PR44/PR45 一整套
// 按箱子位置动态选偏移的规则），这次不做视觉输入，改用场景里已经摆好的
// box13（pos="2.5 -0.1 0.6"）作为固定目标，详见 pickplace_motion.hpp 文件
// 头注释（抓取段为什么要单独关掉避障，也写在那里）。
//
// suctionCup / suctionCupExtend 等动作在真实系统里是开关吸盘/伸缩托盘的
// 标记，这里只做状态显示（HUD 里的 SUCTION ON/OFF），MuJoCo 场景没有建模
// 物理吸附，不会真的把箱子"抓起来"。
//
// 按键操作:
//   1 = Pickin   2 = Pickout   3 = Gohome
//   Space = 暂停/继续   O = 避障开关   V = 碰撞球可视化开关
//   Backspace = 复位到 Home   ESC = 退出
// ============================================================

#include <mujoco/mujoco.h>

#include "collision_spheres_viz.hpp"
#include "mj_gl_viewer.hpp"
#include "pickplace_motion.hpp"
#include "pickplace_scene.hpp"

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace {

static const char* kTitle = "FANUC R-1000iA/100F  ::  POINT SIMULATOR (pickin/pickout, x1)";

pickplace::Scene     g_scene;
pickplace::MjGlViewer g_viewer;
collviz::CollisionSpheresViz g_sph_viz;

pickplace::MotionOptions g_mo;  // enable_obstacle / obs_eps / obs_sigma，O 键切换前者

// ============================================================
// 分段轨迹播放
// ============================================================
std::vector<pickplace::PlanSegment> g_plan;
size_t g_seg_idx = 0;
double g_play_t  = 0.0;
bool   g_playing = false;
bool   g_paused  = false;
double g_speed   = 1.0;
std::string g_phase    = "IDLE";
std::string g_last_msg = "1:Pickin  2:Pickout  3:Gohome  Space:Pause  O:Obstacle  V:Spheres";
bool   g_suction_on = false;

void startPlayback(const std::string& phase) {
  g_phase    = phase;
  g_seg_idx  = 0;
  g_play_t   = 0.0;
  g_playing  = !g_plan.empty();
  g_paused   = false;
}

void startPickin() {
  if (g_playing) return;
  std::printf("\n>>> Pickin <<<\n");
  g_plan.clear();
  gtsam::Vector q = pickplace::currentQ(g_scene);

  const bool ok = pickplace::buildPickinPlan(g_scene, q, g_plan, g_mo);

  g_suction_on = ok;
  g_last_msg = ok ? "PICKIN complete, suction ON" : "PICKIN FAILED (see console)";
  startPlayback("PICKIN");
}

void startPickout() {
  if (g_playing) return;
  std::printf("\n>>> Pickout <<<\n");
  g_plan.clear();
  gtsam::Vector q = pickplace::currentQ(g_scene);

  const bool ok = pickplace::buildPickoutPlan(g_scene, q, g_plan, g_mo);

  g_suction_on = false;
  g_last_msg = ok ? "PICKOUT complete, suction OFF" : "PICKOUT FAILED (see console)";
  startPlayback("PICKOUT");
}

void startGohome() {
  if (g_playing) return;
  std::printf("\n>>> Gohome <<<\n");
  g_plan.clear();
  gtsam::Vector q = pickplace::currentQ(g_scene);

  const bool ok = pickplace::buildGohomePlan(g_scene, q, g_plan, g_mo);

  g_last_msg = ok ? "GOHOME complete" : "GOHOME FAILED (see console)";
  startPlayback("GOHOME");
}

// ============================================================
// 键盘
// ============================================================
void printHelp() {
  std::printf("\n=== Point Simulator (%s) ===\n", kTitle);
  std::printf("  [1]      Pickin  (P11->P3->P4->P5->P2->grasp box13)\n");
  std::printf("  [2]      Pickout (P7->P10->P9->P15)\n");
  std::printf("  [3]      Gohome\n");
  std::printf("  [Space]  Pause / Resume playback\n");
  std::printf("  [O]      Obstacle avoidance ON / OFF\n");
  std::printf("  [V]      Show/hide collision spheres\n");
  std::printf("  [B]      Sphere color: per-link <-> single\n");
  std::printf("  [+][-]   Playback speed\n");
  std::printf("  [Backspace] Reset to Home (hard reset, clears plan)\n");
  std::printf("  [H]      Help\n");
  std::printf("  [ESC]    Exit\n\n");
}

void keyboard(GLFWwindow* w, int key, int, int act, int) {
  if (act != GLFW_PRESS) return;
  switch (key) {
    case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, GLFW_TRUE); break;
    case GLFW_KEY_H: printHelp(); break;
    case GLFW_KEY_1: startPickin(); break;
    case GLFW_KEY_2: startPickout(); break;
    case GLFW_KEY_3: startGohome(); break;
    case GLFW_KEY_SPACE:
      if (g_playing) { g_paused = !g_paused; std::printf("[%s]\n", g_paused ? "PAUSED" : "RESUMED"); }
      break;
    case GLFW_KEY_O:
      g_mo.enable_obstacle = !g_mo.enable_obstacle;
      std::printf("[Obstacle] %s\n", g_mo.enable_obstacle ? "ON" : "OFF");
      break;
    case GLFW_KEY_V:
      g_sph_viz.toggle();
      std::printf("[Spheres] %s\n", g_sph_viz.visible() ? "ON" : "OFF");
      break;
    case GLFW_KEY_B:
      g_sph_viz.toggleColorMode();
      break;
    case GLFW_KEY_EQUAL: case GLFW_KEY_KP_ADD:
      g_speed = std::min(3.0, g_speed + 0.1);
      break;
    case GLFW_KEY_MINUS: case GLFW_KEY_KP_SUBTRACT:
      g_speed = std::max(0.1, g_speed - 0.1);
      break;
    case GLFW_KEY_BACKSPACE:
      g_plan.clear();
      g_playing = false;
      g_phase = "IDLE";
      g_suction_on = false;
      g_last_msg = "Reset to Home";
      pickplace::applyQ(g_scene, r1000::homeConfig());
      std::printf("[Reset] Home\n");
      break;
  }
}

// ============================================================
// HUD
// ============================================================
void renderHud(const mjrRect& viewport) {
  char buf[2048];
  std::string hud;

  snprintf(buf, sizeof(buf), "%s\n", kTitle);
  hud += buf;
  hud += "==========================================\n";

  snprintf(buf, sizeof(buf), "Phase: %-8s  Suction: %s\n", g_phase.c_str(),
           g_suction_on ? "ON" : "OFF");
  hud += buf;

  snprintf(buf, sizeof(buf), "Obstacle: %s   eps=%.0f mm   sigma=%.0e   %zu spheres\n",
           g_mo.enable_obstacle ? "ON " : "OFF", g_mo.obs_eps * 1000.0, g_mo.obs_sigma,
           g_scene.arm_model.nr_body_spheres());
  hud += buf;

  snprintf(buf, sizeof(buf), "Last:  %s\n", g_last_msg.c_str());
  hud += buf;

  if (!g_plan.empty()) {
    snprintf(buf, sizeof(buf), "Segment: %zu/%zu  %s\n",
             g_seg_idx + 1, g_plan.size(),
             g_seg_idx < g_plan.size() ? g_plan[g_seg_idx].label.c_str() : "");
    hud += buf;
    if (g_seg_idx < g_plan.size()) {
      const auto& seg = g_plan[g_seg_idx];
      snprintf(buf, sizeof(buf), "  play %.2f/%.2fs  x%.1f  %s\n",
               g_play_t, seg.traj.T, g_speed,
               g_playing ? (g_paused ? "PAUSED" : "PLAYING") : "DONE");
      hud += buf;
    }
  }

  hud += "\n   Joint      q(deg)\n";
  hud += "   -----------------\n";
  const gtsam::Vector qc = pickplace::currentQ(g_scene);
  for (int i = 0; i < g_scene.n_arm; ++i) {
    snprintf(buf, sizeof(buf), "   J%d %-7s  %8.2f\n", i + 1,
             g_scene.joint_name[i].c_str(), pickplace::rad2deg(qc(i)));
    hud += buf;
  }

  hud += "\n1:Pickin  2:Pickout  3:Gohome  Space:Pause\n";
  hud += "O:Obstacle  V:Spheres  Backspace:Reset  ESC:Exit";

  g_viewer.overlay(viewport, hud);
}

}  // namespace

// ============================================================
// main
// ============================================================
int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);

  if (!pickplace::loadScene(g_scene, /*verbose=*/true)) return 1;
  g_sph_viz.init(g_scene.arm_model, g_scene.m, g_scene.qpos_adr, g_scene.n_arm);

  if (!g_viewer.open(1280, 960, "Point Simulator (pickin/pickout)")) {
    mju_error("Could not create window");
  }
  g_viewer.makeScene(g_scene.m);

  g_viewer.camera().lookat[0] = 0.8; g_viewer.camera().lookat[1] = 0.0; g_viewer.camera().lookat[2] = 1.5;
  g_viewer.camera().distance = 4.5; g_viewer.camera().azimuth = 135; g_viewer.camera().elevation = -25;

  g_viewer.setKeyCallback(keyboard);

  printHelp();
  pickplace::applyQ(g_scene, r1000::homeConfig());

  double last_time = glfwGetTime();

  while (!g_viewer.shouldClose()) {
    const double now = glfwGetTime();
    double frame_dt = now - last_time;
    last_time = now;
    if (frame_dt > 0.1) frame_dt = 0.1;

    // ---- 推进播放 ----
    if (g_playing && !g_paused && g_seg_idx < g_plan.size()) {
      g_play_t += frame_dt * g_speed;
      const double seg_T = g_plan[g_seg_idx].traj.T;
      if (g_play_t >= seg_T) {
        g_play_t = 0.0;
        g_seg_idx++;
        if (g_seg_idx >= g_plan.size()) {
          g_playing = false;
          g_seg_idx = g_plan.empty() ? 0 : g_plan.size() - 1;
          g_play_t  = g_plan.empty() ? 0.0 : g_plan.back().traj.T;
        }
      }
    }
    if (!g_plan.empty() && g_seg_idx < g_plan.size())
      pickplace::applyQ(g_scene, g_plan[g_seg_idx].traj.poseAt(g_play_t));

    // ---- 渲染 ----
    g_viewer.updateScene(g_scene.m, g_scene.d);
    g_sph_viz.render(g_scene.m, g_scene.d, &g_viewer.scene());  // 必须在 updateScene 之后

    const mjrRect viewport = g_viewer.render();
    renderHud(viewport);
    g_viewer.swapAndPoll();
  }

  g_viewer.close();
  pickplace::destroyScene(g_scene);
  return 0;
}
