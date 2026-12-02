/**
 *  @file  pickin_pickout_gui_test.cpp
 *  @brief pickin/pickout 分段规划的开窗回放验证：和 tests/pickin_pickout_test.cpp
 *         跑同一套点位数据、同一套规划逻辑（都来自 include/pickplace_scene.hpp、
 *         include/pickplace_motion.hpp），控制台打印一样的逐段 PASS/FAIL；
 *         额外开一个窗口把规划出的整条轨迹自动播放一遍，供肉眼确认机械臂
 *         走位是否符合预期 —— headless 版只能确认"规划是否成功"，这个窗口
 *         回放补上"走出来的轨迹看着对不对"这一层，两边共用同一份点位表/
 *         抓取算法实现，不会各自改各自导致结果分叉。
 *
 *  不是 point_simulator 那种交互式仿真器：这里播放的是固定的、已经在控制
 *  台打印过结果的同一个计划，没有 1/2/3 分支选择。
 *
 *  按键：Space 暂停/继续   +/- 调速   R 从头重播   ESC 退出
 **/

#include <mujoco/mujoco.h>

#include "mj_gl_viewer.hpp"
#include "pickplace_motion.hpp"
#include "pickplace_scene.hpp"

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace {

pickplace::Scene      g_scene;
pickplace::MjGlViewer g_viewer;
std::vector<pickplace::PlanSegment> g_plan;

int    g_n_fail  = 0;
size_t g_seg_idx = 0;
double g_play_t  = 0.0;
bool   g_paused  = false;
double g_speed   = 1.0;

void restartPlayback() {
  g_seg_idx = 0;
  g_play_t  = 0.0;
  g_paused  = false;
  if (!g_plan.empty()) pickplace::applyQ(g_scene, g_plan.front().traj.poseAt(0.0));
}

void keyboard(GLFWwindow* w, int key, int, int act, int) {
  if (act != GLFW_PRESS) return;
  switch (key) {
    case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, GLFW_TRUE); break;
    case GLFW_KEY_SPACE: g_paused = !g_paused; break;
    case GLFW_KEY_R: restartPlayback(); break;
    case GLFW_KEY_EQUAL: case GLFW_KEY_KP_ADD:
      g_speed = std::min(3.0, g_speed + 0.1);
      break;
    case GLFW_KEY_MINUS: case GLFW_KEY_KP_SUBTRACT:
      g_speed = std::max(0.1, g_speed - 0.1);
      break;
  }
}

void renderHud(const mjrRect& viewport) {
  char buf[2048];
  std::string hud = "PICKIN/PICKOUT GUI VERIFY (replay of console-verified plan)\n";
  hud += "==========================================\n";

  snprintf(buf, sizeof(buf), "Overall: %s  (%d/%zu segment(s) failed)\n",
           g_n_fail == 0 ? "PASS" : "FAIL", g_n_fail, g_plan.size());
  hud += buf;

  if (!g_plan.empty() && g_seg_idx < g_plan.size()) {
    const auto& seg = g_plan[g_seg_idx];
    snprintf(buf, sizeof(buf), "Segment %zu/%zu  [%s] %s\n", g_seg_idx + 1,
             g_plan.size(), seg.traj.ok ? "PASS" : "FAIL", seg.label.c_str());
    hud += buf;
    snprintf(buf, sizeof(buf), "  play %.2f/%.2fs  x%.1f  %s\n", g_play_t, seg.traj.T,
             g_speed, g_paused ? "PAUSED" : "PLAYING");
    hud += buf;
  } else if (!g_plan.empty()) {
    hud += "Replay finished.\n";
  }

  hud += "\n[Space] Pause/Resume  [R] Restart  [+/-] Speed  [ESC] Exit";
  g_viewer.overlay(viewport, hud);
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);

  if (!pickplace::loadScene(g_scene)) return 1;

  gtsam::Vector q = r1000::homeConfig();

  std::printf("\n=== PICKIN ===\n");
  bool all_ok = pickplace::buildPickinPlan(g_scene, q, g_plan,
                                            pickplace::MotionOptions(), &g_n_fail);

  std::printf("\n=== PICKOUT (from end of pickin) ===\n");
  if (all_ok) {
    all_ok = pickplace::buildPickoutPlan(g_scene, q, g_plan,
                                          pickplace::MotionOptions(), &g_n_fail);
  } else {
    std::printf("  skipped (pickin failed)\n");
  }

  std::printf("\n%s: %d segment(s) failed.\n", g_n_fail == 0 ? "PASS" : "FAIL", g_n_fail);

  if (!g_viewer.open(1280, 960, "Pickin/Pickout GUI Verify")) {
    mju_error("Could not create window");
  }
  g_viewer.makeScene(g_scene.m);
  g_viewer.camera().lookat[0] = 0.8; g_viewer.camera().lookat[1] = 0.0; g_viewer.camera().lookat[2] = 1.5;
  g_viewer.camera().distance = 4.5; g_viewer.camera().azimuth = 135; g_viewer.camera().elevation = -25;
  g_viewer.setKeyCallback(keyboard);

  restartPlayback();

  double last_time = glfwGetTime();
  while (!g_viewer.shouldClose()) {
    const double now = glfwGetTime();
    double frame_dt = now - last_time;
    last_time = now;
    if (frame_dt > 0.1) frame_dt = 0.1;

    if (!g_paused && !g_plan.empty() && g_seg_idx < g_plan.size()) {
      g_play_t += frame_dt * g_speed;
      const double seg_T = g_plan[g_seg_idx].traj.T;
      if (g_play_t >= seg_T) {
        g_play_t = 0.0;
        g_seg_idx++;
      }
    }
    if (!g_plan.empty() && g_seg_idx < g_plan.size())
      pickplace::applyQ(g_scene, g_plan[g_seg_idx].traj.poseAt(g_play_t));

    g_viewer.updateScene(g_scene.m, g_scene.d);
    const mjrRect viewport = g_viewer.render();
    renderHud(viewport);
    g_viewer.swapAndPoll();
  }

  g_viewer.close();
  pickplace::destroyScene(g_scene);
  return g_n_fail;
}
