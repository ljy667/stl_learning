/**
 *  @file  collision_spheres_viz.hpp
 *  @brief 把 gpmp2 规划器真正使用的碰撞球画到 MuJoCo 场景里
 *
 *  ── 为什么值得画出来 ────────────────────────────────────────────────
 *  GPMP2 的避障因子只认识「球」，不认识 mesh。所以球包得准不准，
 *  直接决定避障结果靠不靠谱：
 *    · 球太小 → 连杆会穿模（规划器以为安全，实际撞了）
 *    · 球太大 → 过保守（明明能过的缝隙被判成不可行）
 *  r1000_model.hpp 里的 15 个球目前是**按连杆粗细手工估的**，
 *  还没有用 mesh 顶点做覆盖率验证。画出来用肉眼一看就能发现明显问题。
 *
 *  ── 实现要点 ────────────────────────────────────────────────────────
 *  1) 球心用 gpmp2::ArmModel::sphereCenters(q) 算，保证和规划器**同一套**球，
 *     不是另写一份近似（那样画出来的就没意义了）。
 *  2) 返回值是「相对 base_link」的坐标，需要转成世界坐标：
 *         p_world = p_base + R_base * p_local
 *  3) 必须插在 mjv_updateScene() 之后、mjr_render() 之前：
 *     mjv_updateScene 每帧都会把 scn.ngeom 重置成模型自带的 geom 数量，
 *     之前加的自定义 geom 会被丢掉。
 *
 *  ── 用法 ────────────────────────────────────────────────────────────
 *      collviz::CollisionSpheresViz viz;
 *      viz.init(r1000::makeArmModel(), m, qpos_adr, 6);
 *      ...
 *      mjv_updateScene(...);
 *      viz.render(m, d, &scn);          // ← 插在这里
 *      mjr_render(...);
 **/

#pragma once

#include <mujoco/mujoco.h>

#include <gpmp2/kinematics/ArmModel.h>

#include <cstddef>
#include <vector>

namespace collviz {

/**
 * 每个连杆一种颜色，方便区分「这个球挂在第几根连杆上」
 * 顺序与 r1000_model.hpp 的 link_id 一致（0 = J1 转座 ... 5 = 法兰）
 */
inline const float* linkColor(int link_id) {
  static const float kColors[6][4] = {
      {0.30f, 0.55f, 0.92f, 1.0f},   // link0 蓝
      {0.25f, 0.82f, 0.72f, 1.0f},   // link1 青
      {0.45f, 0.82f, 0.35f, 1.0f},   // link2 绿
      {0.96f, 0.82f, 0.25f, 1.0f},   // link3 黄
      {0.96f, 0.55f, 0.20f, 1.0f},   // link4 橙
      {0.92f, 0.30f, 0.32f, 1.0f},   // link5 红
  };
  return kColors[link_id % 6];
}

class CollisionSpheresViz {
 public:
  /**
   * @param model    规划用的 ArmModel（必须和规划器用的是同一个）
   * @param m        MuJoCo 模型，用来查 FK 参考系的 body id
   * @param qpos_adr 6 个机械臂关节在 qpos 里的下标
   * @param n        关节数
   * @param frame    FK 球心所在的参考系。P1.0 的 DH 已包含基座安装位姿，传 world。
   */
  void init(const gpmp2::ArmModel& model, const mjModel* m,
            const int* qpos_adr, int n, const char* frame = "base_link") {
    model_ = model;
    n_joint_ = (n > kMaxJoint) ? kMaxJoint : n;
    for (int i = 0; i < n_joint_; ++i) qpos_adr_[i] = qpos_adr[i];

    base_body_ = mj_name2id(m, mjOBJ_BODY, frame);
    centers_.assign(model_.nr_body_spheres(), gtsam::Point3(0, 0, 0));
    ready_ = (base_body_ >= 0 && n_joint_ > 0);
  }

  bool ready() const { return ready_; }
  bool visible() const { return visible_; }
  void setVisible(bool v) { visible_ = v; }
  void toggle() { visible_ = !visible_; }
  void toggleColorMode() { per_link_color_ = !per_link_color_; }

  bool perLinkColor() const { return per_link_color_; }
  std::size_t numSpheres() const { return model_.nr_body_spheres(); }

  /// 当前构型下第 s 个球的世界坐标球心（给 HUD / 调试用）
  gtsam::Point3 worldCenter(std::size_t s, const mjData* d) const {
    if (!ready_ || s >= centers_.size()) return gtsam::Point3(0, 0, 0);
    const mjtNum* bp = d->xpos + 3 * base_body_;
    const mjtNum* bm = d->xmat + 9 * base_body_;
    const gtsam::Point3& pl = centers_[s];
    gtsam::Point3 out;
    for (int r = 0; r < 3; ++r)
      out(r) = bp[r] + bm[r * 3 + 0] * pl(0) + bm[r * 3 + 1] * pl(1) +
               bm[r * 3 + 2] * pl(2);
    return out;
  }

  /**
   * 把球加进场景。必须在 mjv_updateScene() 之后调用。
   * @param alpha 透明度，1.0 = 不透明
   * @return 实际加入的球数（0 表示没显示或场景已满）
   */
  int render(const mjModel* m, const mjData* d, mjvScene* scn,
             float alpha = 0.35f) {
    (void)m;
    if (!ready_ || !visible_) return 0;

    // ---- 1) 从 qpos 取当前构型 ----
    gtsam::Vector q(n_joint_);
    for (int i = 0; i < n_joint_; ++i) q(i) = d->qpos[qpos_adr_[i]];

    // ---- 2) 球心（相对 base_link），与规划器同一套计算 ----
    model_.sphereCenters(q, centers_);

    // ---- 3) base_link 位姿，用于转到世界坐标 ----
    const mjtNum* bp = d->xpos + 3 * base_body_;
    const mjtNum* bm = d->xmat + 9 * base_body_;   // 行主序 3x3

    int added = 0;
    const std::size_t n = model_.nr_body_spheres();
    for (std::size_t s = 0; s < n; ++s) {
      if (scn->ngeom >= scn->maxgeom) break;

      const gtsam::Point3& pl = centers_[s];

      // p_world = p_base + R_base * p_local
      mjtNum pos[3];
      for (int r = 0; r < 3; ++r)
        pos[r] = bp[r] + bm[r * 3 + 0] * pl(0) + bm[r * 3 + 1] * pl(1) +
                 bm[r * 3 + 2] * pl(2);

      const double rad = model_.sphere_radius(s);
      mjtNum size[3] = {rad, rad, rad};

      const float* c = per_link_color_
                           ? linkColor(static_cast<int>(model_.sphere_link_id(s)))
                           : linkColor(0);
      float rgba[4] = {c[0], c[1], c[2], alpha};

      mjvGeom* g = &scn->geoms[scn->ngeom];
      mjv_initGeom(g, mjGEOM_SPHERE, size, pos, nullptr, rgba);
      g->transparent = (alpha < 0.999f) ? 1 : 0;
      g->category = mjCAT_DECOR;
      scn->ngeom++;
      ++added;
    }
    return added;
  }

 private:
  static constexpr int kMaxJoint = 8;

  gpmp2::ArmModel model_;
  int  base_body_ = -1;
  int  qpos_adr_[kMaxJoint] = {0};
  int  n_joint_ = 0;
  bool ready_ = false;
  bool visible_ = false;
  bool per_link_color_ = true;

  std::vector<gtsam::Point3> centers_;
};

}  // namespace collviz
