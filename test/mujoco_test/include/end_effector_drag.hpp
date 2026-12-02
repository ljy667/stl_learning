/**
 *  @file  end_effector_drag.hpp
 *  @brief 鼠标拖拽机械臂末端：拾取 → 相机平面映射 → 生成目标位姿
 *
 *  ── 为什么不能直接用 MuJoCo 自带的扰动（mjvPerturb）────────────────────
 *  MuJoCo 的鼠标扰动是**物理层面**的：它往 body 上施加一个弹簧力，
 *  然后靠 mj_step 的动力学把机械臂"拉"过去。而本项目的回放方式是
 *  「把 q(t) 直接写进 qpos 再 mj_forward」，根本不跑动力学 ——
 *  施加的力没有任何效果。
 *
 *  所以这里走另一条路：鼠标只用来**产生一个目标位姿**，
 *  真正的运动由 GP 规划器算出的轨迹驱动。这也正好符合需求：
 *  「拖到某处 → 能规划就规划 → 机械臂沿规划轨迹过去」。
 *
 *  ── 三个阶段 ────────────────────────────────────────────────────────
 *   ① 拾取   鼠标按下时用 mjv_select 做射线求交，拿到拾取点的**世界坐标**
 *   ② 映射   鼠标像素位移 → 世界位移（在垂直于视线的平面内，按拾取深度定标）
 *   ③ 合成   目标位姿 = 起始姿态（锁存）+ 起始位置 + 累计位移
 *
 *  ── 为什么位移要在相机平面内算 ────────────────────────────────────────
 *  屏幕是二维的，世界是三维的，必须选一个平面把 2D 映射到 3D。
 *  选「垂直于视线的平面」是唯一符合直觉的选择：鼠标往右拖，末端就往
 *  屏幕右侧走；往上拖就往上走。深度方向（朝向/远离相机）由相机旋转控制，
 *  拖拽本身不改深度。
 *
 *  定标系数 s（世界米/像素）由拾取点的**深度**决定：
 *
 *      s = 2 · depth · tan(fovy/2) / 视口高度
 *
 *  透视投影下，离相机越远的点，同样的像素位移对应越大的世界位移。
 *  用拾取点自身的深度算，抓取点才会"跟手"。
 *
 *  ── 坐标系统一 ──────────────────────────────────────────────────────
 *  MuJoCo 的 xpos/xmat 是**世界系**；GP 规划器的 goal_pose 是**相对 base_link**。
 *  内部统一在世界系里做拖拽（因为 mjv_select 给的是世界坐标），
 *  最后用 T_base_world⁻¹ 转回 base_link 系再交给规划器。
 **/

#pragma once

#include <mujoco/mujoco.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/base/Matrix.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace drag {

/// 从 mjData 里取某个 body 的世界位姿
inline gtsam::Pose3 bodyPose(const mjData* d, int body) {
  const mjtNum* p = d->xpos + 3 * body;
  const mjtNum* m = d->xmat + 9 * body;   // 行主序 3x3
  gtsam::Matrix3 R;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) R(r, c) = m[r * 3 + c];
  return gtsam::Pose3(gtsam::Rot3(R), gtsam::Point3(p[0], p[1], p[2]));
}

/**
 * 像素位移 → 世界位移。
 *
 * 结果完全落在 (right, up) 张成的平面内，也就是**垂直于视线的平面**，
 * 所以拖拽不会改变目标点到相机的深度。
 *
 * 屏幕 y 向下为正、世界 up 向上为正，所以 dy 取负号。
 *
 * @param right,up     相机基向量（已归一化，正交）
 * @param px_to_world  米/像素（由拾取点深度和 fovy 定标）
 * @param dx_px,dy_px  鼠标像素位移（GLFW 坐标，y 向下）
 */
inline gtsam::Point3 pixelDeltaToWorld(const double right[3], const double up[3],
                                       double px_to_world,
                                       double dx_px, double dy_px) {
  const double dx = dx_px * px_to_world;
  const double dy = dy_px * px_to_world;
  return gtsam::Point3(right[0] * dx - up[0] * dy,
                       right[1] * dx - up[1] * dy,
                       right[2] * dx - up[2] * dy);
}

/// 米/像素：s = 2·depth·tan(fovy/2) / 视口高度
inline double pixelScaleFromDepth(double depth, double fovy_deg, int view_h) {
  const double world_h = 2.0 * std::max(depth, 0.05) *
                         std::tan(0.5 * fovy_deg * M_PI / 180.0);
  return world_h / static_cast<double>(view_h);
}

/**
 * 拖拽位移 → 建议轨迹时长。
 *
 * 按「末端平均线速度」反推：拖得越远，给的时间越长，这样峰值速度不会
 * 因为位移变大而失控。夹在 [t_min, t_max] 里，避免：
 *   · 太短 → 关节速度超限，GP 解出的曲线接近阶跃
 *   · 太长 → 小位移也要等好几秒，交互手感差
 *
 * @param travel_m  目标相对起点的直线距离（米）
 * @param avg_speed 期望的末端平均速度（米/秒）
 */
inline double suggestDuration(double travel_m, double avg_speed = 0.35,
                              double t_min = 0.6, double t_max = 2.5) {
  if (avg_speed <= 1e-9) return t_min;
  return std::clamp(travel_m / avg_speed, t_min, t_max);
}


/**
 * 末端拖拽手柄。
 *
 * 用法：
 *      drag::EndEffectorDrag gizmo;
 *      gizmo.init(m, d, base_body, flange_body);
 *
 *      // 鼠标左键按下
 *      if (gizmo.begin(scn, flange_pose_in_base, mx, my, w, h)) { ... }
 *
 *      // 鼠标移动（gizmo.active() 为真时）
 *      gizmo.update(mx, my);
 *
 *      // 鼠标松开
 *      gizmo.end();
 *
 *      // 渲染（必须在 mjv_updateScene 之后）
 *      gizmo.render(&scn, rgba);
 */
class EndEffectorDrag {
 public:
  void init(const mjModel* m, mjData* d, int base_body, int flange_body) {
    m_ = m;
    d_ = d;
    base_body_ = base_body;
    flange_body_ = flange_body;
    computeGrabSphere();
  }

  /**
   * 算末端执行器的包围球（在 flange body 局部坐标系里）。
   *
   * ── 为什么不能直接用 flange 原点 ──────────────────────────────────────
   * MJCF 里 flange body 的原点在**法兰面**，执行器（吸盘）是挂在上面的 mesh，
   * 几何从原点往外伸出去几十厘米：
   *
   *     <body name="flange" pos="0.19 0 0">
   *       <geom mesh="sucker_frame_visual" .../>
   *       <geom mesh="sucker_cups_visual" .../>   ← 一整排宽板
   *     </body>
   *
   * 用户视觉上的"末端"是吸盘，不是法兰面。球心留在原点、半径只给 0.15 m，
   * 点吸盘必然打不中 —— 这是"左键完全没反应"的真正原因。
   *
   * 所以这里遍历 flange body 上所有 mesh 的顶点，算出真实包围球：
   * 球心 = AABB 中心，半径 = AABB 对角线的一半。
   * 结果缓存在局部坐标系，每帧只需用 body 位姿变换一次。
   */
  void computeGrabSphere() {
    grab_local_center_ = gtsam::Point3(0, 0, 0);
    grab_radius_ = 0.15;
    if (!m_ || flange_body_ < 0) return;

    double lo[3] = {1e30, 1e30, 1e30};
    double hi[3] = {-1e30, -1e30, -1e30};
    bool any = false;

    for (int g = 0; g < m_->ngeom; ++g) {
      if (m_->geom_bodyid[g] != flange_body_) continue;

      // geom 相对 body 的旋转
      double q[4] = {m_->geom_quat[4 * g + 0], m_->geom_quat[4 * g + 1],
                     m_->geom_quat[4 * g + 2], m_->geom_quat[4 * g + 3]};
      double R[9];
      mju_quat2Mat(R, q);

      auto addPoint = [&](double x, double y, double z) {
        for (int r = 0; r < 3; ++r) {
          const double p = m_->geom_pos[3 * g + r] +
                           R[r * 3 + 0] * x + R[r * 3 + 1] * y + R[r * 3 + 2] * z;
          if (p < lo[r]) lo[r] = p;
          if (p > hi[r]) hi[r] = p;
        }
        any = true;
      };

      if (m_->geom_type[g] == mjGEOM_MESH) {
        const int mid = m_->geom_dataid[g];
        if (mid < 0) continue;
        const int v0 = m_->mesh_vertadr[mid];
        const int nv = m_->mesh_vertnum[mid];
        for (int v = 0; v < nv; ++v) {
          const float* pv = m_->mesh_vert + 3 * (v0 + v);
          addPoint(pv[0], pv[1], pv[2]);
        }
      } else if (m_->geom_type[g] != mjGEOM_PLANE) {
        const double* sz = m_->geom_size + 3 * g;
        for (int a = -1; a <= 1; a += 2)
          for (int b = -1; b <= 1; b += 2)
            for (int c2 = -1; c2 <= 1; c2 += 2)
              addPoint(a * sz[0], b * sz[1], c2 * sz[2]);
      }
    }

    if (!any) return;

    const double cx = 0.5 * (lo[0] + hi[0]);
    const double cy = 0.5 * (lo[1] + hi[1]);
    const double cz = 0.5 * (lo[2] + hi[2]);
    const double dx = hi[0] - lo[0];
    const double dy = hi[1] - lo[1];
    const double dz = hi[2] - lo[2];

    grab_local_center_ = gtsam::Point3(cx, cy, cz);
    grab_radius_ = std::max(0.5 * std::sqrt(dx * dx + dy * dy + dz * dz), 0.10);
  }

  /// 抓取球的球心（flange body 局部坐标）
  const gtsam::Point3& grabCenterLocal() const { return grab_local_center_; }
  /// 抓取球半径（米）
  double grabRadius() const { return grab_radius_; }

  /**
   * 尝试抓住末端。
   *
   * ── 为什么不用 mjv_select ────────────────────────────────────────────
   * mjv_select 做的是「射线与场景里所有 geom 求交，返回最近的那个」。
   * 它不认识"我想抓末端"这个语义，所以场景里任何挡在前面的东西
   * （墙、地面、桌面）都会抢走命中。
   *
   * 实测（tests/pick_probe.cpp）：默认视角下相机在墙外，
   * 射线穿过 right_wall 才到机械臂，mjv_select 稳定返回
   *   geomid = right_wall, selpnt 距法兰 3.2 m
   * 于是抓取判定永远失败，左键拖拽完全没反应。
   *
   * 所以这里直接做**射线-球求交**：把"末端"抽象成一个以法兰为球心、
   * 半径 grab_radius 的球，射线打中球就算抓住。完全不受场景遮挡影响，
   * 语义也更准确（用户想抓的就是末端，不是某个 mesh 三角形）。
   *
   * @param scn             当前场景（只用来取相机参数，不参与求交）
   * @param flange_in_base  当前末端位姿（相对 base_link），用于锁存起始姿态
   * @param mx,my           鼠标位置（GLFW 坐标，左上角原点，y 向下）
   * @param win_w,win_h     窗口尺寸（像素）
   * @param grab_radius     抓取球半径（米）。传 <= 0 表示用 init 时按执行器
   *                        包围盒自动算出来的 grabRadius()
   * @return true = 抓住，开始拖拽
   */
  bool begin(const mjvScene& scn, const gtsam::Pose3& flange_in_base,
             double mx, double my, int win_w, int win_h,
             double grab_radius = -1.0) {
    if (!m_ || !d_ || base_body_ < 0 || flange_body_ < 0) return false;
    if (win_w <= 0 || win_h <= 0) return false;
    if (mx < 0 || my < 0 || mx >= win_w || my >= win_h) return false;

    // ---- base_link 世界位姿（拖拽期间不变，锁存一次）----
    const gtsam::Pose3 T_base_world = bodyPose(d_, base_body_);

    // ---- 末端世界位姿 ----
    start_base_  = flange_in_base;
    start_world_ = T_base_world * flange_in_base;

    // ---- 相机基向量（scn.camera[0] 在 mjv_updateScene 之后才有效）----
    const mjvGLCamera& c = scn.camera[0];
    double fwd[3]  = {c.forward[0], c.forward[1], c.forward[2]};
    double upv[3]  = {c.up[0],      c.up[1],      c.up[2]};
    double cpos[3] = {c.pos[0],     c.pos[1],     c.pos[2]};

    // right = forward × up（右手系，指向屏幕右方）
    right_[0] = fwd[1] * upv[2] - fwd[2] * upv[1];
    right_[1] = fwd[2] * upv[0] - fwd[0] * upv[2];
    right_[2] = fwd[0] * upv[1] - fwd[1] * upv[0];
    const double rn = std::sqrt(right_[0] * right_[0] + right_[1] * right_[1] +
                                right_[2] * right_[2]);
    if (rn < 1e-9) return false;
    for (int i = 0; i < 3; ++i) { right_[i] /= rn; up_[i] = upv[i]; }

    // ---- 鼠标像素 → 世界射线方向 ----
    const double fovy = (m_->vis.global.fovy > 1.0) ? m_->vis.global.fovy : 45.0;
    const double th = std::tan(0.5 * fovy * M_PI / 180.0);
    const double aspect = static_cast<double>(win_w) / static_cast<double>(win_h);

    // GLFW 的 y 向下，NDC 的 y 向上，所以这里取负
    const double ndc_x = 2.0 * (mx / static_cast<double>(win_w)) - 1.0;
    const double ndc_y = 1.0 - 2.0 * (my / static_cast<double>(win_h));

    double dir[3];
    for (int i = 0; i < 3; ++i)
      dir[i] = fwd[i] + right_[i] * (ndc_x * th * aspect) + up_[i] * (ndc_y * th);
    const double dn = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
    if (dn < 1e-12) return false;
    for (int i = 0; i < 3; ++i) dir[i] /= dn;

    // ---- 射线与执行器包围球求交 ----
    //   |O + t·D − C|² = R²   ⇒   t² + 2t(D·oc) + |oc|² − R² = 0,  oc = O − C
    //
    // ⚠ 球心必须用 **MuJoCo flange body 的世界位姿** 变换，不能用 start_world_：
    //   start_world_ 是 Arm 的 DH 帧 jpx[5]，位置和 flange body 一致，
    //   但**朝向**差一个固定偏置（见 r1000_model.hpp 的坐标系约定）。
    //   用错旋转会让球心偏离执行器，拾取又打不中。
    const gtsam::Pose3 T_flange_world = bodyPose(d_, flange_body_);
    const gtsam::Point3 pc = T_flange_world * grab_local_center_;
    const double R = (grab_radius > 0.0) ? grab_radius : grab_radius_;

    const double oc[3] = {cpos[0] - pc.x(), cpos[1] - pc.y(), cpos[2] - pc.z()};
    const double b = dir[0] * oc[0] + dir[1] * oc[1] + dir[2] * oc[2];
    const double cc = oc[0] * oc[0] + oc[1] * oc[1] + oc[2] * oc[2];
    const double disc = b * b - (cc - R * R);
    if (disc < 0.0) {
      // 打不中时打印差多少。只在"意图明显是抓末端"时才输出，
      // 免得用户点远处转相机时刷屏。
      const double miss = std::sqrt(std::max(cc - b * b, 0.0));
      if (miss < 3.0 * R) {
        std::printf("[pick] miss: ray passes %.3f m from center (R = %.3f m)\n",
                    miss, R);
        std::printf("       center world = (%.3f, %.3f, %.3f), mouse = (%.0f, %.0f)\n",
                    pc.x(), pc.y(), pc.z(), mx, my);
      }
      return false;
    }

    double t = -b - std::sqrt(disc);       // 近交点
    if (t < 0.0) t = -b + std::sqrt(disc); // 相机在球内时取远交点
    if (t < 0.0) return false;             // 球在相机背后

    // ---- 像素 → 米 的定标（按命中点深度）----
    // 命中点 = O + t·D，沿视线的垂直深度用它和 forward 点乘得到
    const double hit[3] = {cpos[0] + t * dir[0],
                           cpos[1] + t * dir[1],
                           cpos[2] + t * dir[2]};
    const double depth = (hit[0] - cpos[0]) * fwd[0] +
                         (hit[1] - cpos[1]) * fwd[1] +
                         (hit[2] - cpos[2]) * fwd[2];
    px_to_world_ = pixelScaleFromDepth(depth, fovy, win_h);

    // ---- 状态 ----
    T_base_world_ = T_base_world;
    delta_        = gtsam::Point3(0, 0, 0);
    target_world_ = start_world_;
    target_base_  = start_base_;
    mx0_ = mx; my0_ = my;
    grab_pnt_[0] = hit[0];
    grab_pnt_[1] = hit[1];
    grab_pnt_[2] = hit[2];
    grab_dist_   = t;
    active_      = true;
    return true;
  }

  /// 鼠标移动：把像素位移换算成世界位移，刷新目标位姿
  void update(double mx, double my) {
    if (!active_) return;
    delta_ = pixelDeltaToWorld(right_, up_, px_to_world_,
                               mx - mx0_, my - my0_);

    target_world_ = gtsam::Pose3(
        start_world_.rotation(),
        gtsam::Point3(start_world_.translation() + delta_));
    target_base_ = T_base_world_.inverse() * target_world_;
  }

  void end() { active_ = false; }

  // ---- 查询 ----
  bool active() const { return active_; }
  bool hasTarget() const { return active_ && delta_.norm() > 1e-9; }
  const gtsam::Pose3& targetInBase()  const { return target_base_; }
  const gtsam::Pose3& startInBase()   const { return start_base_; }
  const gtsam::Point3& delta()        const { return delta_; }
  const gtsam::Pose3& targetWorld()   const { return target_world_; }
  double pixelScale()                 const { return px_to_world_; }
  double grabDist()                   const { return grab_dist_; }

  /// 拖动距离（米）
  double travel() const { return delta_.norm(); }

  /**
   * 画幽灵目标：一个球（位置）+ 一根箭头（工具 z 轴方向）。
   * 必须在 mjv_updateScene 之后调用。
   * @return 加入的 geom 数
   */
  int render(mjvScene* scn, const float rgba[4], double ball_r = 0.035) const {
    if (!active_ || !scn || scn->ngeom >= scn->maxgeom) return 0;

    mjtNum pos[3] = {target_world_.translation().x(),
                     target_world_.translation().y(),
                     target_world_.translation().z()};

    int added = 0;

    // ---- 球 ----
    mjtNum ssize[3] = {ball_r, ball_r, ball_r};
    mjvGeom* g = &scn->geoms[scn->ngeom];
    mjv_initGeom(g, mjGEOM_SPHERE, ssize, pos, nullptr, rgba);
    g->transparent = (rgba[3] < 0.999f) ? 1 : 0;
    g->category = mjCAT_DECOR;
    scn->ngeom++; ++added;

    // ---- 工具轴箭头（沿目标姿态的 z 轴）----
    if (scn->ngeom < scn->maxgeom) {
      const gtsam::Matrix3 R = target_world_.rotation().matrix();
      mjtNum mat[9];
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) mat[r * 3 + c] = R(r, c);

      const double half = 0.075;
      mjtNum apos[3];
      for (int r = 0; r < 3; ++r) apos[r] = pos[r] + mat[r * 3 + 2] * half;

      mjtNum asize[3] = {0.009, half, 0.0};
      mjvGeom* a = &scn->geoms[scn->ngeom];
      mjv_initGeom(a, mjGEOM_ARROW, asize, apos, mat, rgba);
      a->transparent = (rgba[3] < 0.999f) ? 1 : 0;
      a->category = mjCAT_DECOR;
      scn->ngeom++; ++added;
    }
    return added;
  }

 private:
  const mjModel* m_ = nullptr;
  mjData*        d_ = nullptr;
  int base_body_   = -1;
  int flange_body_ = -1;

  bool active_ = false;
  gtsam::Pose3 T_base_world_;
  gtsam::Pose3 start_base_;      ///< 起始位姿（base_link 系）
  gtsam::Pose3 start_world_;     ///< 起始位姿（世界系）
  gtsam::Pose3 target_base_;     ///< 目标位姿（base_link 系）← 交给规划器
  gtsam::Pose3 target_world_;    ///< 目标位姿（世界系）← 用于渲染
  gtsam::Point3 delta_;          ///< 累计世界位移

  double right_[3] = {1, 0, 0};
  double up_[3]    = {0, 0, 1};
  double px_to_world_ = 0.001;
  double mx0_ = 0, my0_ = 0;
  double grab_pnt_[3] = {0, 0, 0};   ///< 射线命中球面的世界坐标
  double grab_dist_ = 0;             ///< 相机到命中点的距离（米）
  gtsam::Point3 grab_local_center_{0, 0, 0};  ///< 执行器包围球心（flange 局部系）
  double grab_radius_ = 0.15;                 ///< 执行器包围球半径（米）
};

}  // namespace drag
