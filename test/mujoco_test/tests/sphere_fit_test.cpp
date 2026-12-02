/**
 *  @file  sphere_fit_test.cpp
 *  @brief 碰撞球拟合验证
 *
 *  ── 四项检查 ────────────────────────────────────────────────────────
 *   [1] 覆盖率       每根连杆的 worst gap 必须 < max_gap
 *   [2] 球数合理     不能为了达标无限加球（因子规模会爆）
 *   [3] 坐标系正确   换一个参考构型重新拟合，球心必须一模一样
 *                    —— 这条最能抓「DH 帧 ↔ body 帧」变换写错的 bug
 *   [4] 球心在几何内 球心到顶点云的距离不能太离谱（防止球跑到连杆外面）
 *
 *  编译：cmake --build build --target sphere_fit_test
 *  运行：./bin/sphere_fit_test.exe
 **/

#include "collision/sphere_fitter.hpp"
#include "r1000_model.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double val, double tol) {
  std::printf("  [%s] %-46s val = %10.4f  (tol %.4f)\n",
              ok ? "PASS" : "FAIL", name, val, tol);
  if (!ok) ++g_fail;
  else ++g_pass;
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== collision sphere fitting ===\n\n");

  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
  mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) {
    std::printf("load failed: %s\n", err);
    return 1;
  }
  mjData* d = mj_makeData(m);

  const int base_body = mj_name2id(m, mjOBJ_BODY, "base_link");
  const std::vector<int> bodies = coll::r1000BodyIds(m);
  std::printf("base_link = %d, link bodies = %zu\n", base_body, bodies.size());
  if (bodies.size() != 6 || base_body < 0) {
    std::printf("body mapping incomplete\n");
    return 1;
  }

  const gpmp2::Arm arm = r1000::makeArm();

  // ---- 手工布球的现状（对照用）----
  std::printf("\n[current hand-placed spheres]\n");
  {
    coll::SphereFitter fitter(m, d, arm, base_body, gtsam::Vector::Zero(6));
    const gpmp2::BodySphereVector hand = r1000::makeBodySpheres();
    for (int i = 0; i < 6; ++i) {
      const coll::CoverageReport r = fitter.check(i, bodies[i], hand);
      std::printf("  link %d  %2d spheres  %5d verts  worst gap = %+.4f m %s\n",
                  i, r.n_spheres, r.n_vertices, r.worst_gap,
                  r.covered() ? "" : "<-- uncovered");
    }
  }

  // ---- 拟合 ----
  coll::FitOptions opt;
  opt.max_gap     = 0.02;
  opt.min_radius  = 0.04;
  opt.max_radius  = 0.40;
  opt.min_spheres = 2;
  opt.max_spheres = 10;

  std::printf("\n[fitted spheres]  max_gap = %.3f m, radius [%.2f, %.2f]\n",
              opt.max_gap, opt.min_radius, opt.max_radius);

  coll::SphereFitter fitter(m, d, arm, base_body, gtsam::Vector::Zero(6));
  const gpmp2::BodySphereVector fitted = fitter.fitAll(bodies, opt);

  int total_spheres = 0;
  double worst_all = -1e9;
  for (int i = 0; i < 6; ++i) {
    const coll::CoverageReport r = fitter.check(i, bodies[i], fitted);
    std::printf("  link %d  %2d spheres  %5d verts  worst gap = %+.4f m  %s\n",
                i, r.n_spheres, r.n_vertices, r.worst_gap,
                r.covered() ? "OK" : "<-- still uncovered");
    total_spheres += r.n_spheres;
    worst_all = std::max(worst_all, r.worst_gap);
  }
  std::printf("  total %d spheres\n", total_spheres);

  // ============================================================
  std::printf("\n[1] coverage\n");
  for (int i = 0; i < 6; ++i) {
    const coll::CoverageReport r = fitter.check(i, bodies[i], fitted);
    char lab[80];
    std::snprintf(lab, sizeof(lab), "link %d covered (gap < %.0f mm)", i,
                  opt.max_gap * 1000.0);
    report(lab, r.worst_gap <= opt.max_gap + 1e-6, r.worst_gap, opt.max_gap);
  }

  // ============================================================
  std::printf("\n[2] sphere count stays bounded\n");
  {
    char lab[80];
    std::snprintf(lab, sizeof(lab), "total spheres <= %d", 6 * opt.max_spheres);
    report(lab, total_spheres <= 6 * opt.max_spheres,
           static_cast<double>(total_spheres), 6.0 * opt.max_spheres);
  }

  // ============================================================
  std::printf("\n[3] frame invariance (different reference config)\n");
  {
    const double d2r = M_PI / 180.0;
    gtsam::Vector q2(6);
    q2 << 20.0 * d2r, 30.0 * d2r, -20.0 * d2r, 45.0 * d2r, 50.0 * d2r, -30.0 * d2r;

    coll::SphereFitter fitter2(m, d, arm, base_body, q2);
    const gpmp2::BodySphereVector fitted2 = fitter2.fitAll(bodies, opt);

    double worst_c = 0.0, worst_r = 0.0;
    const std::size_t n = std::min(fitted.size(), fitted2.size());
    for (std::size_t i = 0; i < n; ++i) {
      worst_c = std::max(worst_c, (fitted[i].center - fitted2[i].center).norm());
      worst_r = std::max(worst_r, std::fabs(fitted[i].radius - fitted2[i].radius));
    }
    std::printf("      %zu spheres compared, max center diff = %.3e, radius diff = %.3e\n",
                n, worst_c, worst_r);
    report("sphere centers independent of config", worst_c < 1e-6, worst_c, 1e-6);
    report("sphere radii independent of config", worst_r < 1e-6, worst_r, 1e-6);
  }

  // ============================================================
  std::printf("\n[4] sphere centers lie inside the point cloud\n");
  {
    // 球心到「最近顶点」的距离不应超过该球半径（否则球心跑到几何外面了）
    double worst_excess = -1e9;
    for (int i = 0; i < 6; ++i) {
      const auto& verts = fitter.linkVertices(i, bodies[i]);
      for (const auto& s : fitted) {
        if (static_cast<int>(s.link_id) != i) continue;
        double nearest = 1e30;
        for (const auto& v : verts) nearest = std::min(nearest, (v - s.center).norm());
        worst_excess = std::max(worst_excess, nearest - s.radius);
      }
    }
    std::printf("      worst (nearest vertex dist - radius) = %+.4f m\n", worst_excess);
    report("centers not floating outside geometry", worst_excess < 0.0,
           worst_excess, 0.0);
  }

  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("\n结论：拟合出的球从真实 mesh 长出来，覆盖率达标的球数可控\n");
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  return g_fail == 0 ? 0 : 1;
}
