/**
 *  @file  sdf_test.cpp
 *  @brief SDF 正确性验证
 *
 *  ── 五项检查 ────────────────────────────────────────────────────────
 *   [1] 体素中心精确     构建时直接写入的值，查询回来必须一模一样
 *   [2] 随机点插值       三线性插值 vs 解析距离，误差应在 cell 量级内
 *   [3] 梯度正确         ∇d 必须与中心差分一致（避障因子的雅可比全靠它）
 *   [4] 符号正确         地面以下为负、以上为正；box 内部为负
 *   [5] 越界语义         query 返回 false，queryOrFar 给保守大值
 *
 *  编译：cmake --build build --target sdf_test
 *  运行：./bin/sdf_test.exe
 **/

#include "collision/sdf_builder.hpp"
#include "collision/sdf_field.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double val, double tol) {
  std::printf("  [%s] %-46s val = %10.3e  (tol %.0e)\n",
              ok ? "PASS" : "FAIL", name, val, tol);
  if (!ok) ++g_fail;
  else ++g_pass;
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== signed distance field ===\n\n");

  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
  mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) { std::printf("load failed: %s\n", err); return 1; }
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  const int base_body = mj_name2id(m, mjOBJ_BODY, "base_link");

  // 用 10 cm 网格，构建快、测试也快
  coll::SdfBuildOptions opt;
  opt.cell_size = 0.10;
  opt.bbox_min = gtsam::Point3(-1.0, -1.0, -0.3);
  opt.bbox_max = gtsam::Point3( 4.0,  2.5,  2.5);
  opt.robot_body_start = base_body;
  opt.verbose = true;

  const coll::SdfField f = coll::buildSdfFromMujoco(m, d, opt);
  std::printf("      field: %dx%dx%d, cell %.3f m, origin (%.2f, %.2f, %.2f)\n\n",
              f.nx(), f.ny(), f.nz(), f.cellSize(),
              f.origin().x(), f.origin().y(), f.origin().z());

  // 收集障碍 geom（和 builder 同一套筛选逻辑），用于独立复核
  std::vector<int> obs;
  for (int g = 0; g < m->ngeom; ++g) {
    const int t = m->geom_type[g];
    if (t != mjGEOM_PLANE && t != mjGEOM_BOX && t != mjGEOM_SPHERE) continue;
    if (t == mjGEOM_PLANE && !opt.include_ground) continue;
    if (m->geom_bodyid[g] >= opt.robot_body_start) continue;
    obs.push_back(g);
  }

  auto analytic = [&](const gtsam::Point3& p) {
    double best = opt.far_value;
    for (int g : obs) best = std::min(best, coll::signedDistanceToGeom(m, d, g, p, opt.far_value));
    return best;
  };

  // ============================================================
  std::printf("[1] voxel centers are exact\n");
  {
    std::mt19937 rng(42);
    std::uniform_int_distribution<int> dx(0, f.nx() - 1), dy(0, f.ny() - 1), dz(0, f.nz() - 1);
    double worst = 0.0;
    for (int k = 0; k < 200; ++k) {
      const int ix = dx(rng), iy = dy(rng), iz = dz(rng);
      const gtsam::Point3 p = f.cellCenter(ix, iy, iz);
      double v = 0.0;
      if (f.query(p, &v)) worst = std::max(worst, std::fabs(v - f.at(ix, iy, iz)));
    }
    report("query at voxel center == stored value", worst < 1e-9, worst, 1e-9);
  }

  // ============================================================
  std::printf("\n[2] trilinear interpolation accuracy\n");
  {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> ux(opt.bbox_min.x() + 0.2, opt.bbox_max.x() - 0.2);
    std::uniform_real_distribution<double> uy(opt.bbox_min.y() + 0.2, opt.bbox_max.y() - 0.2);
    std::uniform_real_distribution<double> uz(opt.bbox_min.z() + 0.2, opt.bbox_max.z() - 0.2);

    double worst = 0.0;
    int n = 0;
    for (int k = 0; k < 500; ++k) {
      const gtsam::Point3 p(ux(rng), uy(rng), uz(rng));
      double v = 0.0;
      if (!f.query(p, &v)) continue;
      worst = std::max(worst, std::fabs(v - analytic(p)));
      ++n;
    }
    std::printf("      %d points sampled, worst |interp - analytic| = %.4f m\n", n, worst);
    // 三线性插值对线性函数是精确的，对 box 的角点附近会有 O(cell) 误差
    report("interpolation error within one cell", worst < f.cellSize(), worst, f.cellSize());
  }

  // ============================================================
  std::printf("\n[3] gradient matches central difference\n");
  {
    // ⚠ 三线性插值的梯度是**分段常数**（每个 cell 内恒定），在 cell 边界
    //   处不连续。所以采样点必须落在 cell 内部（tx ∈ [0.2, 0.8]），
    //   否则 p±h 会跨到相邻 cell，差分与解析梯度天然不符 —— 那是测试
    //   方法的问题，不是代码错。
    std::mt19937 rng(11);
    std::uniform_int_distribution<int> ix_d(1, f.nx() - 3);
    std::uniform_int_distribution<int> iy_d(1, f.ny() - 3);
    std::uniform_int_distribution<int> iz_d(1, f.nz() - 3);
    std::uniform_real_distribution<double> t_d(0.2, 0.8);

    const double h = f.cellSize() * 0.01;
    const gtsam::Point3 o = f.origin();
    const double c = f.cellSize();

    double worst = 0.0;
    int n = 0;
    for (int k = 0; k < 300; ++k) {
      const int ix = ix_d(rng), iy = iy_d(rng), iz = iz_d(rng);
      const gtsam::Point3 p(o.x() + (ix + t_d(rng)) * c,
                            o.y() + (iy + t_d(rng)) * c,
                            o.z() + (iz + t_d(rng)) * c);

      gtsam::Vector3 g;
      double v = 0.0;
      if (!f.query(p, &v, &g)) continue;

      gtsam::Vector3 fd;
      for (int i = 0; i < 3; ++i) {
        gtsam::Point3 pp = p, pm = p;
        pp(i) += h;
        pm(i) -= h;
        double vp = 0.0, vm = 0.0;
        if (!f.query(pp, &vp) || !f.query(pm, &vm)) { fd(i) = 0.0; continue; }
        fd(i) = (vp - vm) / (2.0 * h);
      }
      worst = std::max(worst, (g - fd).norm());
      ++n;
    }
    std::printf("      %d points (inside cells), worst |grad - FD| = %.3e\n", n, worst);
    report("gradient == central difference", worst < 1e-6, worst, 1e-6);
  }

  // ============================================================
  std::printf("\n[4] sign convention\n");
  {
    // 地面 z=0：z=-0.15 应该为负，z=+0.15 应该为正（远离 box 的地方）
    double below = 0.0, above = 0.0;
    const bool ok1 = f.query(gtsam::Point3(-0.5, -0.5, -0.15), &below);
    const bool ok2 = f.query(gtsam::Point3(-0.5, -0.5, 0.15), &above);
    std::printf("      z=-0.15 -> %.4f (expect <0),  z=+0.15 -> %.4f (expect >0)\n",
                below, above);
    report("below ground is negative", ok1 && below < 0.0, below, 0.0);
    report("above ground is positive", ok2 && above > 0.0, above, 0.0);

    // box 内部：box1 在 (2.5, 1.5, 0.2)，半尺寸 0.2
    double inside = 0.0;
    const bool ok3 = f.query(gtsam::Point3(2.5, 1.5, 0.2), &inside);
    std::printf("      box1 center -> %.4f (expect <0)\n", inside);
    report("inside box is negative", ok3 && inside < 0.0, inside, 0.0);
  }

  // ============================================================
  std::printf("\n[5] out-of-range semantics\n");
  {
    const gtsam::Point3 far_pt(50.0, 50.0, 50.0);
    double v = 0.0;
    const bool in = f.query(far_pt, &v);
    report("query returns false out of range", !in, 0.0, 0.0);

    gtsam::Vector3 g;
    const double vf = f.queryOrFar(far_pt, &g);
    report("queryOrFar returns far value", std::fabs(vf - opt.far_value) < 1e-12, vf, opt.far_value);
    report("queryOrFar zeroes gradient", g.norm() < 1e-12, g.norm(), 1e-12);
  }

  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("\n结论：SDF 数值正确、梯度可用、符号约定符合避障因子要求\n");
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  return g_fail == 0 ? 0 : 1;
}
