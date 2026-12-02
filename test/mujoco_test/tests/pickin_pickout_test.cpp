/**
 *  @file  pickin_pickout_test.cpp
 *  @brief 无 GUI 跑一遍 apps/point_simulator.cpp 的 pickin/pickout 分段规划，
 *         确认每一段都能规划成功（ok=true），尤其是抓取目标箱子是否真的
 *         在工作空间内 —— 这个结论手动按键测试很难快速确认，这里直接复用
 *         同一组点位数据，脱离 GUI 交互跑一遍。
 *
 *  点位表、场景初始化（建模+碰撞球+SDF）、分段规划逻辑都来自
 *  include/pickplace_scene.hpp 和 include/pickplace_motion.hpp，和
 *  apps/point_simulator.cpp、tests/pickin_pickout_gui_test.cpp（开窗回放
 *  版）共用同一份实现，不会出现三边各自维护一份、结果悄悄分叉。
 *
 *  只读结果，不回放、不开窗口。退出码 = 失败段数。
 *  想要开窗口肉眼回放确认，跑 pickin_pickout_gui_test。
 **/

#include <mujoco/mujoco.h>

#include "pickplace_motion.hpp"
#include "pickplace_scene.hpp"

#include <cstdio>
#include <vector>

int main() {
  pickplace::Scene scene;
  if (!pickplace::loadScene(scene)) return 1;

  int n_fail = 0;
  std::vector<pickplace::PlanSegment> plan;  // 这里只要失败计数，不需要回放

  std::printf("\n=== PICKIN ===\n");
  gtsam::Vector q = r1000::homeConfig();
  bool all_ok = pickplace::buildPickinPlan(scene, q, plan, pickplace::MotionOptions(), &n_fail);

  if (all_ok) {
    // 用 MuJoCo 的实际法兰位姿独立验算，DH 轴或 TCP 偏置写错时，IK 仍可能报告成功。
    pickplace::applyQ(scene, q);
    const int flange = mj_name2id(scene.m, mjOBJ_BODY, "flange");
    const int box = scene.m->body_geomadr[scene.target_box_body];
    using Rotation = Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>;
    const Eigen::Map<const Rotation> flange_R(scene.d->xmat + 9 * flange);
    const Eigen::Map<const Rotation> box_R(scene.d->geom_xmat + 9 * box);
    const Eigen::Map<const gtsam::Point3> flange_p(scene.d->xpos + 3 * flange);
    const Eigen::Map<const gtsam::Point3> box_p(scene.d->geom_xpos + 3 * box);
    const gtsam::Point3 tcp = flange_p + flange_R * gtsam::Point3(0.40837, 0, -0.045);
    const gtsam::Point3 face_center = box_p - scene.m->geom_size[3 * box] * box_R.col(0);
    const double distance = (tcp - face_center).norm();
    const double angle = std::atan2(flange_R.col(0).cross(box_R.col(0)).norm(),
                                    flange_R.col(0).dot(box_R.col(0)));
    all_ok = distance < 1e-3 && angle < pickplace::deg2rad(0.1);
    std::printf("  [%s] suction TCP to -X face: %.4f mm, %.4f deg\n",
                all_ok ? "PASS" : "FAIL", distance * 1000, pickplace::rad2deg(angle));
    if (!all_ok) ++n_fail;
  }

  std::printf("\n=== PICKOUT (from end of pickin) ===\n");
  if (all_ok) {
    all_ok = pickplace::buildPickoutPlan(scene, q, plan, pickplace::MotionOptions(), &n_fail);
  } else {
    std::printf("  skipped (pickin failed)\n");
  }

  std::printf("\n%s: %d segment(s) failed.\n", n_fail == 0 ? "PASS" : "FAIL", n_fail);

  pickplace::destroyScene(scene);
  return n_fail;
}
