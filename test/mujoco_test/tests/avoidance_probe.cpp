/**
 *  @file  avoidance_probe.cpp
 *  @brief 诊断：真实场景里，从 Home 到箱子附近的目标会不会撞？
 *
 *  用来回答「GUI 里拖拽能不能看到避障效果」。用 MuJoCo 真实几何距离
 *  检测，与规划器的球模型无关。
 **/

#include "collision/sdf_builder.hpp"
#include "collision/sphere_fitter.hpp"
#include "gp_traj_planner.hpp"
#include "r1000_model.hpp"

#include <mujoco/mujoco.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== avoidance probe: can the arm hit the boxes? ===\n\n");

  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
  mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) { std::printf("load failed: %s\n", err); return 1; }
  mjData* d = mj_makeData(m);

  const int base_body = mj_name2id(m, mjOBJ_BODY, "base_link");
  int qadr[6]; int nq = 0;
  for (int i = 0; i < m->nu && nq < 6; ++i) {
    const int jid = m->actuator_trnid[2 * i];
    if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
    qadr[nq++] = m->jnt_qposadr[jid];
  }
  mj_forward(m, d);

  std::vector<int> robot_geoms, obs_geoms;
  for (int g = 0; g < m->ngeom; ++g) {
    const int t = m->geom_type[g];
    if (m->geom_bodyid[g] >= base_body) robot_geoms.push_back(g);
    else if (t == mjGEOM_PLANE || t == mjGEOM_BOX || t == mjGEOM_SPHERE) obs_geoms.push_back(g);
  }

  auto clearanceAt = [&](const gtsam::Vector& q) {
    for (int i = 0; i < nq; ++i) d->qpos[qadr[i]] = q(i);
    mj_forward(m, d);
    double best = 1.0;
    for (int g1 : robot_geoms)
      for (int g2 : obs_geoms) {
        const double dist = mj_geomDistance(m, d, g1, g2, 1.0, nullptr);
        if (dist < best) best = dist;
      }
    return best;
  };

  auto clearanceAlong = [&](const gptraj::Trajectory& tr, int n = 100) {
    double worst = 1e9;
    for (int k = 0; k <= n; ++k)
      worst = std::min(worst, clearanceAt(tr.poseAt(tr.T * k / n)));
    return worst;
  };

  coll::SdfBuildOptions bo;
  bo.cell_size = 0.05;
  bo.bbox_min = gtsam::Point3(-2.6, -2.6, -0.3);
  bo.bbox_max = gtsam::Point3( 3.2,  2.6,  3.0);
  bo.robot_body_start = base_body;
  bo.verbose = false;
  const coll::SdfField sdf = coll::buildSdfFromMujoco(m, d, bo);

  coll::SphereFitter fitter(m, d, r1000::makeArm(), base_body, gtsam::Vector::Zero(6));
  coll::FitOptions fo;
  fo.max_gap = 0.02;
  const gpmp2::BodySphereVector fitted = fitter.fitAll(coll::r1000BodyIds(m), fo);
  const gpmp2::ArmModel arm_model(r1000::makeArm(), fitted);

  const gtsam::Matrix pos_lim = r1000::tightPosLimits();
  const gtsam::Vector q_home = gtsam::Vector::Zero(6);

  std::vector<gtsam::Pose3> jpx;
  r1000::makeArm().forwardKinematics(q_home, nullptr, jpx, nullptr);
  const gtsam::Rot3 home_rot = jpx[5].rotation();

  struct Case { const char* name; gtsam::Point3 p; };
  const Case cases[] = {
      {"row1 front  (2.35, 0.30, 0.15)", gtsam::Point3(2.35,  0.30, 0.15)},
      {"row3 front  (2.35, 0.30, 0.95)", gtsam::Point3(2.35,  0.30, 0.95)},
      {"row1 left   (2.35,-0.50, 0.15)", gtsam::Point3(2.35, -0.50, 0.15)},
      {"between     (2.35, 0.50, 0.40)", gtsam::Point3(2.35,  0.50, 0.40)},
  };

  std::printf("%-32s %-9s %-9s %-9s %-9s\n",
              "target flange", "IK err", "clear(off)", "clear(on)", "verdict");
  std::printf("--------------------------------------------------------------------------------\n");

  for (const auto& c : cases) {
    const gtsam::Pose3 goal(home_rot, c.p);
    gptraj::Options io;
    double pe = 0.0, re = 0.0;
    const gtsam::Vector q_goal =
        gptraj::solveIK(arm_model, goal, q_home, io, &pe, &re, &pos_lim);

    if (pe > 1e-3) {
      std::printf("%-32s %.1e   (unreachable)\n", c.name, pe);
      continue;
    }

    gptraj::Options o;
    o.total_time = 3.5;
    o.total_step = 30;

    o.enable_obstacle = false;
    const gptraj::Trajectory t_off =
        gptraj::planWithObstacle(q_home, q_goal, pos_lim, arm_model, o);
    const double c_off = clearanceAlong(t_off);

    o.enable_obstacle = true;
    o.sdf = &sdf;
    o.obs_eps = 0.03;
    o.obs_sigma = 5e-2;
    o.max_iter = 300;
    const gptraj::Trajectory t_on =
        gptraj::planWithObstacle(q_home, q_goal, pos_lim, arm_model, o);
    const double c_on = clearanceAlong(t_on);

    const char* verdict = (c_off < 0.0 && c_on > c_off) ? "AVOIDED"
                        : (c_off < 0.0) ? "still hits"
                        : "no collision anyway";
    std::printf("%-32s %.1e   %+9.4f %+9.4f  %s\n",
                c.name, pe, c_off, c_on, verdict);
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
