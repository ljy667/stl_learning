/**
 *  @file  sdf_builder.hpp
 *  @brief 从 MuJoCo 场景构建 SDF（只支持解析几何：plane / box / sphere）
 *
 *  ── 为什么不采样 mesh ────────────────────────────────────────────────
 *  我们的场景里障碍物只有两类：
 *
 *      plane   地面、网格面          →  d = (p − p₀)·n
 *      box     20 个 cargo_box       →  d = OBB 有符号距离（闭式解）
 *
 *  这两类都有精确的解析距离，比「向 6 个方向打射线估距离」快且准得多。
 *  mesh 障碍物需要顶点距离场 + 空间加速结构，暂时不支持（遇到就跳过并报警）。
 *
 *  ── 构建是一次性的 ──────────────────────────────────────────────────
 *  体素数量按 7×6×3.5 m @ 5 cm 算是 141×121×71 ≈ 121 万格，每格遍历约 22 个
 *  geom，合计约 2700 万次距离计算。单线程几秒，**离线跑一次**就够了，
 *  不需要每帧重建。
 *
 *  ── 调用前提 ────────────────────────────────────────────────────────
 *  d 必须是 mj_forward 之后的状态（geom_xpos / geom_xmat 才是世界坐标）。
 **/

#pragma once

#include <mujoco/mujoco.h>

#include "collision/sdf_field.hpp"

#include <gtsam/geometry/Point3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace coll {

struct SdfBuildOptions {
  double cell_size = 0.05;                          ///< 体素边长（米）
  gtsam::Point3 bbox_min{-3.0, -3.0, -0.5};         ///< 场的最小角
  gtsam::Point3 bbox_max{ 4.0,  3.0,  3.0};         ///< 场的最大角
  double far_value = 10.0;                          ///< 初始填充值（远处）
  int robot_body_start = -1;   ///< 机器人 body id 闭区间下界，跳过（传 base_link 的 id）
  int robot_body_end   = -1;   ///< 机器人 body id 闭区间上界，-1=不设上界（向后兼容：等价于
                                ///< 原来的开区间 "body_id >= robot_body_start 就是机器人"）。
                                ///< 当障碍物 body 是运行时追加的、id 比机器人还大时
                                ///< （见 pickplace_scene.hpp 的 mjSpec 箱子生成）必须设置，
                                ///< 否则这些障碍物会被误判成机器人自身而被跳过。
  bool include_ground = true;  ///< 地面算不算障碍
  bool verbose = true;
};

/**
 * 单个 geom 的有符号距离（世界坐标）。
 * 不支持的类型返回 far_value。
 */
inline double signedDistanceToGeom(const mjModel* m, const mjData* d, int g,
                                   const gtsam::Point3& p,
                                   double far_value = 10.0) {
  const mjtNum* xp = d->geom_xpos + 3 * g;   // geom 原点（世界）
  const mjtNum* xm = d->geom_xmat + 9 * g;   // 行主序 3x3

  switch (m->geom_type[g]) {
    case mjGEOM_PLANE: {
      // 法向 = 旋转矩阵第 3 列
      const double nx = xm[2], ny = xm[5], nz = xm[8];
      return (p.x() - xp[0]) * nx + (p.y() - xp[1]) * ny + (p.z() - xp[2]) * nz;
    }
    case mjGEOM_SPHERE: {
      const double r = m->geom_size[3 * g];
      const double dx = p.x() - xp[0], dy = p.y() - xp[1], dz = p.z() - xp[2];
      return std::sqrt(dx * dx + dy * dy + dz * dz) - r;
    }
    case mjGEOM_BOX: {
      const double* sz = m->geom_size + 3 * g;   // 半尺寸
      const double dx = p.x() - xp[0];
      const double dy = p.y() - xp[1];
      const double dz = p.z() - xp[2];
      // local = Rᵀ·d（R 行主序，Rᵀ 的第 i 行 = R 的第 i 列）
      const double lx = xm[0] * dx + xm[3] * dy + xm[6] * dz;
      const double ly = xm[1] * dx + xm[4] * dy + xm[7] * dz;
      const double lz = xm[2] * dx + xm[5] * dy + xm[8] * dz;

      const double q0 = std::fabs(lx) - sz[0];
      const double q1 = std::fabs(ly) - sz[1];
      const double q2 = std::fabs(lz) - sz[2];

      const double ox = std::max(q0, 0.0);
      const double oy = std::max(q1, 0.0);
      const double oz = std::max(q2, 0.0);
      const double outside = std::sqrt(ox * ox + oy * oy + oz * oz);
      const double inside = std::min(std::max(q0, std::max(q1, q2)), 0.0);
      return outside + inside;
    }
    default:
      return far_value;
  }
}

/**
 * 从 MuJoCo 场景构建 SDF。
 *
 * @param m   模型
 * @param d   数据（必须已 mj_forward）
 * @param opt 构建参数
 */
inline SdfField buildSdfFromMujoco(const mjModel* m, const mjData* d,
                                   const SdfBuildOptions& opt = SdfBuildOptions()) {
  // ---- ① 收集障碍 geom ----
  std::vector<int> obs;
  int skipped_mesh = 0;
  for (int g = 0; g < m->ngeom; ++g) {
    const int t = m->geom_type[g];
    const bool supported = (t == mjGEOM_PLANE || t == mjGEOM_BOX || t == mjGEOM_SPHERE);
    if (!supported) {
      if (t == mjGEOM_MESH) ++skipped_mesh;
      continue;
    }
    if (t == mjGEOM_PLANE && !opt.include_ground) continue;
    const int body = m->geom_bodyid[g];
    if (opt.robot_body_start >= 0 && body >= opt.robot_body_start &&
        (opt.robot_body_end < 0 || body <= opt.robot_body_end)) continue;
    obs.push_back(g); 
  }

  // ---- ② 网格尺寸 ----  std::ceil向上取整， 计算包围盒 X 方向所占网格单元数量
  const double cell = std::max(opt.cell_size, 1e-3);
  const int nx = static_cast<int>(std::ceil((opt.bbox_max.x() - opt.bbox_min.x()) / cell)) + 1;
  const int ny = static_cast<int>(std::ceil((opt.bbox_max.y() - opt.bbox_min.y()) / cell)) + 1;
  const int nz = static_cast<int>(std::ceil((opt.bbox_max.z() - opt.bbox_min.z()) / cell)) + 1;

  SdfField field(opt.bbox_min, cell, nx, ny, nz);

  // ---- ③ 逐格求最小距离 ----  p为点，g为障碍物
  /*  在点位于所有障碍物外部时，这通常就是它到最近障碍物表面的距离；
      如果点落在某个障碍物内部，距离是负数，取最小值会选中最负的那个距离。
      因此更准确地说，这是所有障碍物有符号距离的最小值。 */
  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const gtsam::Point3 p = field.cellCenter(ix, iy, iz);
        double best = opt.far_value;
        for (int g : obs) {
          const double v = signedDistanceToGeom(m, d, g, p, opt.far_value);
          if (v < best) best = v;
        }
        field.at(ix, iy, iz) = best;
      }
    }
  }

  if (opt.verbose) {
    std::printf("[SdfField] %dx%dx%d = %zu cells @ %.3f m, %zu obstacle geoms",
                nx, ny, nz, field.size(), cell, obs.size());
    if (skipped_mesh > 0) std::printf(", %d mesh geoms skipped", skipped_mesh);
    std::printf("\n");
  }
  return field;
}

}  // namespace coll
