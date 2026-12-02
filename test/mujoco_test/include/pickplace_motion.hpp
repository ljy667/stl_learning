/**
 *  @file  pickplace_motion.hpp
 *  @brief pickin/pickout 示教点位 + 分段规划逻辑，供 apps/point_simulator.cpp、
 *         tests/pickin_pickout_test.cpp、tests/pickin_pickout_gui_test.cpp 共用。
 *
 *  点位数值来自 extend/motion_plan_robot/teachmotion_R1000_general/
 *  Rteach_motionx1.json（平地侧抓），是示教器角度（度），喂给规划器前要做
 *  J2-J3 耦合转换（qpos_J3 = teach_J3 + teach_J2，和 apps/basic.cpp 的
 *  user_to_actuator_rad 同一套换算）。
 *
 *  抓取时吸盘工作面中心对齐目标箱子的指定面中心，吸附方向沿该面内法线。
 *  P2 提供最后一段的起始关节构型。
 *
 *  抓取段关闭避障，因为当前 SDF 包含目标箱子，其安全裕度与接触目标冲突。
 *  过渡段的避障由 MotionOptions 控制。
 **/

#pragma once

#include "gp_traj_planner.hpp"
#include "pickplace_scene.hpp"
#include "r1000_model.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace pickplace {

/// 箱体 geom 局部坐标系中的六个面，按轴和负、正方向排列。
enum class BoxFace { NegativeX, PositiveX, NegativeY, PositiveY, NegativeZ, PositiveZ };

// ============================================================
// 示教点位（度，示教器角度）—— 来自 Rteach_motionx1.json（平地侧抓）
// ============================================================
constexpr double kP11[6] = {-179.997, -22.560, -13.114, -0.577,  13.382, 2.257};
constexpr double kP3[6]  = {-180.000, -48.840, -17.721, -0.268,  93.903, 0.857};
constexpr double kP4[6]  = { -95.000, -58.000, -13.000, -0.260, 102.970, 0.820};
constexpr double kP5[6]  = {   0.098, -48.840, -17.721, -0.268,  93.903, 0.857};
constexpr double kP2[6]  = { -22.876, -45.971, -24.974, -0.434,  68.330, 3.489};
constexpr double kP7[6]  = {  -3.200, -46.570, -30.131,  1.639, 101.929, 0.418};
constexpr double kP10[6] = { -90.100, -42.790, -31.630, -1.500, 115.620, 0.850};
constexpr double kP9[6]  = {-160.000, -54.000, -23.000, -0.100,  98.500, 0.460};
constexpr double kP15[6] = {-179.989, -35.090, -11.349, -0.467,  12.713, 0.562};

inline double deg2rad(double x) { return x * M_PI / 180.0; }
inline double rad2deg(double x) { return x * 180.0 / M_PI; }

/// 示教器角度(6, 度) -> qpos(弧度)，J3 需要加上 J2-J3 耦合
/// （actuator_J3 = user_J3 + user_J2，同 apps/basic.cpp 的 user_to_actuator_rad）
inline gtsam::Vector teachDegToQ(const double deg[6]) {
  gtsam::Vector q(6);
  for (int i = 0; i < 6; ++i) q(i) = deg2rad(deg[i]);
  q(2) = deg2rad(deg[2] + deg[1]);
  return q;
}

/// 返回 planToPose 所用的末端 DH 帧目标，表达在 base_link 系下。
inline gtsam::Pose3 graspPoseForBox(const Scene& scene, BoxFace face = BoxFace::NegativeX) {
  const int body = scene.target_box_body;
  const int geom = scene.m->body_geomadr[body];
  // R1000iaBox.xml 和运行时生成的货箱都用单个 box geom 表示。
  if (scene.m->body_geomnum[body] != 1 || scene.m->geom_type[geom] != mjGEOM_BOX)
    throw std::invalid_argument("Grasp target must have a single box geom");

  using MjRotation = Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>;
  using MjPosition = Eigen::Matrix<mjtNum, 3, 1>;
  const Eigen::Map<const MjRotation> base_R(scene.d->xmat + 9 * scene.base_body);
  const Eigen::Map<const MjPosition> base_p(scene.d->xpos + 3 * scene.base_body);
  const Eigen::Map<const MjRotation> box_R(scene.d->geom_xmat + 9 * geom);
  const Eigen::Map<const MjPosition> box_p(scene.d->geom_xpos + 3 * geom);
  const gtsam::Matrix3 box_in_base = base_R.transpose() * box_R;
  const gtsam::Point3 center = base_R.transpose() * (box_p - base_p);

  const int axis = static_cast<int>(face) / 2;
  const double sign = static_cast<int>(face) % 2 == 0 ? -1.0 : 1.0;
  const gtsam::Vector3 normal = sign * box_in_base.col(axis);
  const gtsam::Point3 contact = center + scene.m->geom_size[3 * geom + axis] * normal;

  // 吸附方向为 DH 的 -Z；侧抓时以箱体 +Z 为吸盘上方，顶/底抓以 +X 为上方。
  const gtsam::Vector3 dh_x = -box_in_base.col(axis == 2 ? 0 : 2);
  const gtsam::Rot3 dh_rot(dh_x, normal.cross(dh_x), normal);

  // cups.STL 经 MJCF 缩放和安装旋转后，工作面中心在 flange 系
  // (+408.37, 0, -45) mm。DH 的 (+X, +Y, +Z) 对应 flange 的 (-Z, -Y, -X)。
  const gtsam::Point3 cup_center_in_dh(0.045, 0.0, -0.40837);
  return gtsam::Pose3(dh_rot, contact - dh_rot.rotate(cup_center_in_dh));
}

/// 一段已规划轨迹，连同它的名字——给回放/HUD 用
struct PlanSegment {
  gptraj::Trajectory traj;
  std::string label;
};

/// 打印 "[PASS/FAIL] label  info"，失败时 n_fail（若非空）自增。返回 t.ok。
inline bool logSegment(const gptraj::Trajectory& t, const std::string& label,
                        int* n_fail = nullptr) {
  const bool ok = t.ok;
  std::printf("  [%s] %s  %s\n", ok ? "PASS" : "FAIL", label.c_str(), t.info.c_str());
  if (!ok && n_fail) ++(*n_fail);
  return ok;
}

/// 分段规划使用的避障参数和目标箱面。
struct MotionOptions {
  bool   enable_obstacle = true;
  double obs_eps   = 0.03;
  double obs_sigma = 5e-2;
  BoxFace grasp_face = BoxFace::NegativeX;
};

/// pickin：P11 -> P3 -> P4 -> P5 -> P2 -> 贴近目标箱子的抓取位姿
/// 任一段失败即停止（后续段不规划），返回 false；q 停在最后一个成功段的终点。
inline bool buildPickinPlan(Scene& scene, gtsam::Vector& q,
                             std::vector<PlanSegment>& out,
                             const MotionOptions& mo = MotionOptions(),
                             int* n_fail = nullptr) {
  static const char* names[] = {"P11", "P3", "P4", "P5", "P2"};
  static const double* const degs[] = {kP11, kP3, kP4, kP5, kP2};

  gptraj::Options o;
  o.total_time = 2.5;
  o.total_step = 20;
  o.enable_obstacle = mo.enable_obstacle;
  o.sdf       = &scene.sdf;
  o.obs_eps   = mo.obs_eps;
  o.obs_sigma = mo.obs_sigma;

  bool ok = true;
  for (int i = 0; i < 5 && ok; ++i) {
    gptraj::Trajectory t =
        gptraj::planWithObstacle(q, teachDegToQ(degs[i]), scene.pos_limits,
                                  scene.arm_model, o);
    ok = logSegment(t, names[i], n_fail);
    out.push_back({t, names[i]});
    if (ok) q = t.q.back();
  }
  if (!ok) return false;

  const gtsam::Pose3 grasp = graspPoseForBox(scene, mo.grasp_face);
  gptraj::Options grasp_o = o;
  grasp_o.enable_obstacle = false;  // 去抓的东西本身不能当障碍物，见文件头注释
  grasp_o.total_time = 2.0;
  grasp_o.total_step = 20;

  gptraj::Trajectory t =
      gptraj::planToPose(q, grasp, scene.pos_limits, scene.arm_model, grasp_o);
  std::printf("  IK-only pos err %.2f mm, rot err %.3f deg\n",
              t.ik_pos_err * 1000.0, t.ik_rot_err * 180.0 / M_PI);
  std::printf("  GP-opt  pos err %.2f mm, rot err %.3f deg\n",
              t.goal_pos_err * 1000.0, t.goal_rot_err * 180.0 / M_PI);

  const std::string label = "grasp(" + std::string(targetBoxName()) + ")";
  ok = logSegment(t, label, n_fail);
  out.push_back({t, label});
  if (ok) q = t.q.back();
  return ok;
}

/// pickout：从 pickin 结束的构型出发，P7 -> P10 -> P9 -> P15
inline bool buildPickoutPlan(Scene& scene, gtsam::Vector& q,
                              std::vector<PlanSegment>& out,
                              const MotionOptions& mo = MotionOptions(),
                              int* n_fail = nullptr) {
  static const char* names[] = {"P7", "P10", "P9", "P15"};
  static const double* const degs[] = {kP7, kP10, kP9, kP15};

  gptraj::Options o;
  o.total_time = 2.5;
  o.total_step = 20;
  o.enable_obstacle = mo.enable_obstacle;
  o.sdf       = &scene.sdf;
  o.obs_eps   = mo.obs_eps;
  o.obs_sigma = mo.obs_sigma;

  bool ok = true;
  for (int i = 0; i < 4 && ok; ++i) {
    gptraj::Trajectory t =
        gptraj::planWithObstacle(q, teachDegToQ(degs[i]), scene.pos_limits,
                                  scene.arm_model, o);
    ok = logSegment(t, names[i], n_fail);
    out.push_back({t, names[i]});
    if (ok) q = t.q.back();
  }
  return ok;
}

/// 回 Home 构型（单段）
inline bool buildGohomePlan(Scene& scene, gtsam::Vector& q,
                            std::vector<PlanSegment>& out,
                            const MotionOptions& mo = MotionOptions(),
                            int* n_fail = nullptr) {
  gptraj::Options o;
  o.total_time = 2.5;
  o.total_step = 20;
  o.enable_obstacle = mo.enable_obstacle;
  o.sdf       = &scene.sdf;
  o.obs_eps   = mo.obs_eps;
  o.obs_sigma = mo.obs_sigma;

  gptraj::Trajectory t =
      gptraj::planWithObstacle(q, r1000::homeConfig(), scene.pos_limits,
                                scene.arm_model, o);
  const bool ok = logSegment(t, "Home", n_fail);
  out.push_back({t, "Home"});
  if (ok) q = t.q.back();
  return ok;
}

}  // namespace pickplace
