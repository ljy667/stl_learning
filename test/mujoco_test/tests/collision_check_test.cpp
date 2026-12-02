/**
 *  @file  collision_check_test.cpp
 *  @brief 避障端到端验证：轨迹真的绕开了吗？
 *
 *  ── 检测必须真正独立 ────────────────────────────────────────────────
 *  不能用规划器自己的球模型验证规划结果 —— 球漏包的地方，规划器和检测器
 *  会一起漏。这里做两件事保证独立：
 *
 *    ① 把障碍球**写进临时 XML**，让 MuJoCo 自己编译进场景
 *    ② 用 mj_geomDistance() 算机器人 mesh 与障碍球的**真实几何距离**
 *       （负值 = 穿透），与规划器的球近似毫无关系
 *
 *  早期版本用「geom 包围球 + 手工算距离」，结果对细长连杆一直报 -0.67 m
 *  的假碰撞 —— geom_rbound 是整个 mesh 的包围球半径，远大于实际截面。
 *
 *  ── 为什么用合成障碍 ────────────────────────────────────────────────
 *  真实场景里箱子排在 x=2.5，而臂展约 2.4 m，机械臂很难碰到。手工放一个
 *  球在起终点连线中点，才能保证「基线必然碰撞」，验证才有意义。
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
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double val, double tol) {
  std::printf("  [%s] %-46s val = %+10.4f  (tol %.4f)\n",
              ok ? "PASS" : "FAIL", name, val, tol);
  if (!ok) ++g_fail;
  else ++g_pass;
}

std::string readFile(const std::string& p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

bool writeFile(const std::string& p, const std::string& s) {
  std::ofstream out(p, std::ios::binary);
  if (!out) return false;
  out << s;
  return true;
}

coll::SdfField makeSphereSdf(const gtsam::Point3& c, double r, double cell,
                             const gtsam::Point3& bmin,
                             const gtsam::Point3& bmax) {
  const int nx = static_cast<int>(std::ceil((bmax.x() - bmin.x()) / cell)) + 1;
  const int ny = static_cast<int>(std::ceil((bmax.y() - bmin.y()) / cell)) + 1;
  const int nz = static_cast<int>(std::ceil((bmax.z() - bmin.z()) / cell)) + 1;
  coll::SdfField f(bmin, cell, nx, ny, nz);
  for (int iz = 0; iz < nz; ++iz)
    for (int iy = 0; iy < ny; ++iy)
      for (int ix = 0; ix < nx; ++ix)
        f.at(ix, iy, iz) = (f.cellCenter(ix, iy, iz) - c).norm() - r;
  return f;
}

double clearanceAt(mjModel* m, mjData* d, const int* qadr, int nq,
                   const gtsam::Vector& q,
                   const std::vector<int>& robot_geoms, int obs_geom,
                   double distmax = 0.60) {
  for (int i = 0; i < nq; ++i) d->qpos[qadr[i]] = q(i);
  mj_forward(m, d);

  double best = distmax;
  for (int g : robot_geoms) {
    const double dist = mj_geomDistance(m, d, g, obs_geom, distmax, nullptr);
    if (dist < best) best = dist;
  }
  return best;
}

double clearanceAlong(mjModel* m, mjData* d, const int* qadr, int nq,
                      const gptraj::Trajectory& traj,
                      const std::vector<int>& robot_geoms, int obs_geom,
                      int n_samp = 120) {
  double worst = 1e9;
  for (int k = 0; k <= n_samp; ++k) {
    const double t = traj.T * static_cast<double>(k) / n_samp;
    worst = std::min(worst, clearanceAt(m, d, qadr, nq, traj.poseAt(t),
                                       robot_geoms, obs_geom));
  }
  return worst;
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== collision check (end-to-end) ===\n\n");

  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";

  char err[1000];
  mjModel* m0 = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m0) { std::printf("load failed: %s\n", err); return 1; }
  mjData* d0 = mj_makeData(m0);

  const int base_body = mj_name2id(m0, mjOBJ_BODY, "base_link");
  int qadr[6]; int nq = 0;
  for (int i = 0; i < m0->nu && nq < 6; ++i) {
    const int jid = m0->actuator_trnid[2 * i];
    if (jid < 0 || m0->jnt_type[jid] != mjJNT_HINGE) continue;
    qadr[nq++] = m0->jnt_qposadr[jid];
  }
  mj_forward(m0, d0);

  const gtsam::Vector q_home = gtsam::Vector::Zero(6);
  std::vector<gtsam::Pose3> jpx;
  r1000::makeArm().forwardKinematics(q_home, nullptr, jpx, nullptr);
  const gtsam::Pose3 home_pose = jpx[5];

  const gtsam::Pose3 goal(home_pose.rotation(), gtsam::Point3(0.55, 0.0, 1.00));

  const gtsam::Matrix pos_lim = r1000::tightPosLimits();
  gptraj::Options ik_opt;
  double ik_pe = 0.0, ik_re = 0.0;

  coll::SphereFitter fitter(m0, d0, r1000::makeArm(), base_body, q_home);
  coll::FitOptions fit_opt;
  fit_opt.max_gap = 0.02;
  const gpmp2::BodySphereVector fitted = fitter.fitAll(coll::r1000BodyIds(m0), fit_opt);
  const gpmp2::ArmModel arm_model(r1000::makeArm(), fitted);
  std::printf("arm model: %zu fitted spheres (hand-placed has 15)\n", fitted.size());

  const gtsam::Vector q_goal = gptraj::solveIK(
      arm_model, goal, q_home, ik_opt, &ik_pe, &ik_re, &pos_lim);
  std::printf("start flange = (%.3f, %.3f, %.3f)\n",
              home_pose.translation().x(), home_pose.translation().y(),
              home_pose.translation().z());
  std::printf("goal  flange = (%.3f, %.3f, %.3f), IK err %.2e m\n",
              goal.translation().x(), goal.translation().y(),
              goal.translation().z(), ik_pe);
  if (ik_pe > 1e-3) { std::printf("goal unreachable\n"); return 1; }

  const gtsam::Point3 p0 = home_pose.translation();
  const gtsam::Point3 p1 = goal.translation();
  // 障碍球放在路径前段（t=0.3）而不是中点：中点附近终点构型的手臂
  // 也会扫过，导致「终点本身就在障碍里」，避障再怎么优化也没用
  // （端点被硬先验钉死）。放前段才能做到「端点安全 + 中段碰撞」。
  const double t_obs_pos = 0.30;
  const gtsam::Point3 c(p0.x() + t_obs_pos * (p1.x() - p0.x()),
                        p0.y() + t_obs_pos * (p1.y() - p0.y()),
                        p0.z() + t_obs_pos * (p1.z() - p0.z()));
  const double r_obs = 0.26;
  std::printf("obstacle sphere: (%.3f, %.3f, %.3f) R = %.2f m\n",
              c.x(), c.y(), c.z(), r_obs);

  mj_deleteData(d0);
  mj_deleteModel(m0);

  std::string src = readFile(xml);
  const std::string tag = "<worldbody>";
  const std::size_t pos = src.find(tag);
  if (pos == std::string::npos) { std::printf("worldbody not found\n"); return 1; }

  char geom_def[512];
  std::snprintf(geom_def, sizeof(geom_def),
                "\n    <geom name=\"test_obs\" type=\"sphere\" size=\"%.4f\" "
                "pos=\"%.4f %.4f %.4f\" contype=\"0\" conaffinity=\"0\" "
                "rgba=\"1 0.2 0.2 1\"/>",
                r_obs, c.x(), c.y(), c.z());
  src.insert(pos + tag.size(), geom_def);

  const std::string tmp_xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/_tmp_collision_test.xml";
  if (!writeFile(tmp_xml, src)) { std::printf("cannot write temp xml\n"); return 1; }

  mjModel* m = mj_loadXML(tmp_xml.c_str(), nullptr, err, sizeof(err));
  if (!m) { std::printf("reload failed: %s\n", err); std::remove(tmp_xml.c_str()); return 1; }
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  const int base2 = mj_name2id(m, mjOBJ_BODY, "base_link");
  std::vector<int> robot_geoms;
  for (int g = 0; g < m->ngeom; ++g)
    if (m->geom_bodyid[g] >= base2) robot_geoms.push_back(g);

  const int obs_geom = mj_name2id(m, mjOBJ_GEOM, "test_obs");
  if (obs_geom < 0) { std::printf("test_obs geom not compiled\n"); return 1; }
  std::printf("robot geoms = %zu, obstacle geom id = %d\n", robot_geoms.size(), obs_geom);

  const coll::SdfField sdf = makeSphereSdf(
      c, r_obs, 0.04,
      gtsam::Point3(-1.5, -1.5, -0.3), gtsam::Point3(2.8, 1.5, 2.8));

  gptraj::Options base_opt;
  base_opt.total_time = 3.0;
  base_opt.total_step = 30;

  const gptraj::Trajectory t_base = gptraj::plan(q_home, q_goal, pos_lim, base_opt);
  const double c_base = clearanceAlong(m, d, qadr, nq, t_base, robot_geoms, obs_geom);

  // 先看端点本身是否安全 —— 如果端点就撞，避障在端点无能为力
  // （端点被硬先验钉死），整个场景设计就不合理
  std::printf("      clearance at start = %+.4f m, at goal = %+.4f m\n",
              clearanceAt(m, d, qadr, nq, q_home, robot_geoms, obs_geom),
              clearanceAt(m, d, qadr, nq, q_goal, robot_geoms, obs_geom));

  std::printf("\n[baseline] no obstacle factor\n");
  std::printf("      ok = %d, min clearance = %+.4f m\n", t_base.ok ? 1 : 0, c_base);

  gptraj::Options obs_opt = base_opt;
  obs_opt.enable_obstacle = true;
  obs_opt.sdf = &sdf;
  obs_opt.obs_eps = 0.05;
  obs_opt.obs_sigma = 5e-2;
  obs_opt.max_iter = 300;

  const gptraj::Trajectory t_obs =
      gptraj::planWithObstacle(q_home, q_goal, pos_lim, arm_model, obs_opt);
  const double c_obs = clearanceAlong(m, d, qadr, nq, t_obs, robot_geoms, obs_geom);

  std::printf("\n[with obstacle factor]  eps = %.2f m, sigma = %.0e\n",
              obs_opt.obs_eps, obs_opt.obs_sigma);
  std::printf("      ok = %d, %d iter, min clearance = %+.4f m\n",
              t_obs.ok ? 1 : 0, t_obs.iterations, c_obs);

  std::printf("\n[1] baseline intrudes\n");
  report("baseline clearance < 0", c_base < 0.0, c_base, 0.0);

  std::printf("\n[2] obstacle factor improves clearance\n");
  std::printf("      %+.4f m -> %+.4f m (delta %+.4f)\n", c_base, c_obs, c_obs - c_base);
  report("clearance improved", c_obs > c_base + 1e-3, c_obs - c_base, 0.0);

  std::printf("\n[3] no penetration after avoidance\n");
  report("min clearance > 0", c_obs > 0.0, c_obs, 0.0);

  std::printf("\n[4] endpoints preserved\n");
  {
    const double e_start = (t_obs.q.front() - q_home).norm();
    const double e_goal  = (t_obs.q.back() - q_goal).norm();
    std::printf("      start err %.2e, goal err %.2e rad\n", e_start, e_goal);
    report("start preserved", e_start < 1e-3, e_start, 1e-3);
    report("goal preserved",  e_goal  < 1e-3, e_goal,  1e-3);
  }

  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("\n结论：避障因子把轨迹从穿透区推开，MuJoCo 真实几何距离复核通过\n");
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  std::remove(tmp_xml.c_str());
  return g_fail == 0 ? 0 : 1;
}
