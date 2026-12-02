/**
 *  @file  sphere_fitter.hpp
 *  @brief 从 MuJoCo 的 mesh 顶点拟合碰撞球，替代「按 DH 长度手工布球」
 *
 *  ── 为什么必须换掉手工布球 ──────────────────────────────────────────
 *  r1000_model.hpp 现在的 15 个球是沿 DH 连杆长度等分的，覆盖率实测：
 *
 *      link0 j1_link   gap +0.179 m
 *      link1 j2_link   gap +0.142 m
 *      link2 j3_link   gap +0.696 m   ← 漏掉 70 厘米
 *      link3 j4_link   gap +0.021 m
 *      link4 j5_link   gap +0.096 m
 *      link5 j6_link   gap +0.024 m
 *
 *  根因：视觉 mesh 的分块不是「一段连杆一个 body」。link2 对应的 body 在
 *  x 方向有 0.82 m 的网格，而 J3→J4 的 DH 长度只有 0.225 m —— 按 DH 长度
 *  布球必然漏包。
 *
 *  避障因子只认识球。球没包住的地方，规划器就认为「那里没有机器人」，
 *  于是给出会撞的轨迹。所以这是上避障之前必须解决的前置项。
 *
 *  ── 算法 ────────────────────────────────────────────────────────────
 *   ① 把某根连杆的 mesh 顶点变换到该连杆的 DH 帧（jpx[link_id]）里
 *   ② 用 PCA 求点云主轴
 *   ③ 沿主轴分 k 段，每段的球心 = 该段顶点均值，半径 = 该段最远点距离
 *   ④ 检查 worst gap（顶点到最近球面的最大距离），不够就加大 k 重试
 *
 *  和「按 DH 长度等分」的本质区别：球是从**真实几何**长出来的。
 *
 *  ── 坐标系为什么绕这一圈 ────────────────────────────────────────────
 *  BodySphere.center 的语义是「球心在 jpx[link_id] 坐标系里的位置」
 *  （见 RobotModel-inl.h 的 transformFrom 调用）。而 mesh 顶点在
 *  MuJoCo body 的局部系里。两者之间差一个刚体变换：
 *
 *      T_dh_from_body = (T_base_world · jpx[link])⁻¹ · T_body_world
 *
 *  这个变换与构型无关（DH 帧和 body 是刚性连接的），所以在任意参考
 *  构型下算一次即可 —— 换一个构型应该得到同样的球心，测试里会验证这点。
 **/

#pragma once

#include <mujoco/mujoco.h>

#include <gpmp2/kinematics/Arm.h>
#include <gpmp2/kinematics/RobotModel.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace coll {

/// 拟合参数
struct FitOptions {
  double max_gap     = 0.02;   ///< 允许的最大空隙（米）
  double min_radius  = 0.04;   ///< 球半径下限，太小会让因子数值病态
  double max_radius  = 0.40;   ///< 球半径上限，太大避障会过保守
  int    min_spheres = 2;      ///< 每根连杆至少几个球
  int    max_spheres = 10;     ///< 上限，控制因子规模（每个球一维残差）
};

/// 覆盖率报告
struct CoverageReport {
  double worst_gap   = -1e9;   ///< 顶点到最近球面的最大距离（>0 表示漏包）
  int    worst_vertex = -1;
  int    n_vertices  = 0;
  int    n_spheres   = 0;
  bool   covered() const { return worst_gap <= 1e-6; }
};

/**
 * 碰撞球拟合器。
 *
 * 用法：
 *      coll::SphereFitter fitter(m, d, r1000::makeArm(), base_body, q_ref);
 *      auto spheres = fitter.fitAll(bodies, opt);
 *      auto rep = fitter.check(0, bodies[0], spheres);
 */
class SphereFitter {
 public:
  /**
   * @param m          MuJoCo 模型
   * @param d          MuJoCo 数据（构造期间会临时改写 qpos，退出前恢复）
   * @param arm        规划侧的 Arm（提供 DH 帧）
   * @param base_body  base_link 的 body id
   * @param q_ref      参考构型（弧度）。任意非奇异构型都行
   */
  SphereFitter(const mjModel* m, mjData* d, const gpmp2::Arm& arm,
               int base_body, const gtsam::Vector& q_ref)
      : m_(m), d_(d), arm_(arm), base_body_(base_body), q_ref_(q_ref) {
    // 找 6 个 arm 关节在 qpos 里的位置
    int n = 0;
    for (int i = 0; i < m_->nu && n < 8; ++i) {
      const int jid = m_->actuator_trnid[2 * i];
      if (jid < 0 || m_->jnt_type[jid] != mjJNT_HINGE) continue;
      qadr_[n++] = m_->jnt_qposadr[jid];
    }
    n_joint_ = n;

    // 保存原状态，算完恢复
    std::vector<double> saved(static_cast<size_t>(m_->nq));
    for (int i = 0; i < m_->nq; ++i) saved[static_cast<size_t>(i)] = d_->qpos[i];

    for (int i = 0; i < n_joint_; ++i)
      d_->qpos[qadr_[i]] = q_ref_(i);
    mj_forward(m_, d_);

    T_base_world_ = bodyPose(d_, base_body_);
    arm_.forwardKinematics(q_ref_, nullptr, jpx_, nullptr);

    // ⚠ 必须在这里缓存所有 body 的位姿。
    //   构造函数结束前会把 d_ 的 qpos 恢复成原样，之后 linkVertices()
    //   若再去读 bodyPose(d_, ...)，拿到的是**另一个构型**的 body 位姿，
    //   而 jpx_ 是参考构型的 —— 两者不匹配，球心就会随构型漂移。
    body_pose_ref_.resize(static_cast<size_t>(m_->nbody));
    for (int b = 0; b < m_->nbody; ++b)
      body_pose_ref_[static_cast<size_t>(b)] = bodyPose(d_, b);

    for (int i = 0; i < m_->nq; ++i) d_->qpos[static_cast<size_t>(i)] = saved[static_cast<size_t>(i)];
    mj_forward(m_, d_);
  }

  /**
   * 取某根连杆的 mesh 顶点，已变换到 jpx[link_id] 坐标系。
   * 结果按 (link_id, body_id) 缓存，重复调用不重算。
   */
  const std::vector<gtsam::Point3>& linkVertices(int link_id, int body_id) {
    const int key = link_id * 100000 + body_id;
    auto it = cache_.find(key);
    if (it != cache_.end()) return it->second;

    std::vector<gtsam::Point3> out;

    // DH 帧的世界位姿（参考构型）
    const gtsam::Pose3 T_dh_world =
        T_base_world_ * jpx_[static_cast<size_t>(link_id)];
    // body 的世界位姿 —— 必须用参考构型下缓存的那份，不能现读 d_
    const gtsam::Pose3 T_body_world =
        body_pose_ref_[static_cast<size_t>(body_id)];
    // body 局部 → DH 帧局部
    const gtsam::Pose3 T_dh_from_body = T_dh_world.inverse() * T_body_world;

    for (int g = 0; g < m_->ngeom; ++g) {
      if (m_->geom_bodyid[g] != body_id) continue;
      if (m_->geom_type[g] != mjGEOM_MESH) continue;
      const int mid = m_->geom_dataid[g];
      if (mid < 0) continue;

      // geom 相对 body 的旋转
      double q[4] = {m_->geom_quat[4 * g + 0], m_->geom_quat[4 * g + 1],
                     m_->geom_quat[4 * g + 2], m_->geom_quat[4 * g + 3]};
      double Rg[9];
      mju_quat2Mat(Rg, q);

      const int v0 = m_->mesh_vertadr[mid];
      const int nv = m_->mesh_vertnum[mid];
      out.reserve(out.size() + static_cast<size_t>(nv));

      for (int v = 0; v < nv; ++v) {
        const float* pv = m_->mesh_vert + 3 * (v0 + v);
        // mesh → geom 局部 → body 局部
        gtsam::Point3 p_body;
        for (int r = 0; r < 3; ++r)
          p_body(r) = m_->geom_pos[3 * g + r] +
                      Rg[r * 3 + 0] * pv[0] + Rg[r * 3 + 1] * pv[1] +
                      Rg[r * 3 + 2] * pv[2];
        // body 局部 → DH 帧局部
        out.push_back(T_dh_from_body * p_body);
      }
    }

    auto ins = cache_.emplace(key, std::move(out));
    return ins.first->second;
  }

  /**
   * 拟合单根连杆的碰撞球。
   *
   * @return 球集合（link_id 已填好）。点云为空时返回空。
   */
  gpmp2::BodySphereVector fitLink(int link_id, int body_id,
                                  const FitOptions& opt = FitOptions()) {
    const std::vector<gtsam::Point3>& verts = linkVertices(link_id, body_id);
    gpmp2::BodySphereVector result;
    if (verts.empty()) return result;

    // ---- ① 质心 + 协方差 ----
    gtsam::Point3 mean(0, 0, 0);
    for (const auto& v : verts) mean += v;
    mean /= static_cast<double>(verts.size());

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& v : verts) {
      const Eigen::Vector3d dd = v - mean;
      cov += dd * dd.transpose();
    }

    // ---- ② 主轴 = 最大特征值对应方向 ----
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    Eigen::Vector3d axis = es.eigenvectors().col(2);
    if (axis.norm() < 1e-12) axis = Eigen::Vector3d(1, 0, 0);
    axis.normalize();

    // 固定符号：特征向量本身有 ±u 的二义性。不固定的话，
    // 同一根连杆在不同构型下可能得到相反的主轴，分段顺序翻转，
    // 球心顺序就错位了（测试 [3] 会报「换个构型球心跑掉 1.5 m」）。
    for (int k = 0; k < 3; ++k) {
      if (std::fabs(axis(k)) > 1e-9) {
        if (axis(k) < 0) axis = -axis;
        break;
      }
    }

    // ---- ③ 沿主轴投影范围 ----
    double tmin = 1e30, tmax = -1e30;
    for (const auto& v : verts) {
      const double t = (v - mean).dot(gtsam::Point3(axis(0), axis(1), axis(2)));
      tmin = std::min(tmin, t);
      tmax = std::max(tmax, t);
    }
    if (tmax - tmin < 1e-6) tmax = tmin + 1e-6;
    const double span = tmax - tmin;

    // ---- ④ 逐步增加球数，直到 gap 达标 ----
    double best_gap = 1e30;
    for (int k = std::max(1, opt.min_spheres); k <= opt.max_spheres; ++k) {
      gpmp2::BodySphereVector sph;
      sph.reserve(static_cast<size_t>(k));

      for (int s = 0; s < k; ++s) {
        const double lo = tmin + span * s / k;
        const double hi = tmin + span * (s + 1) / k;

        // 该段顶点：均值当球心
        gtsam::Point3 c(0, 0, 0);
        int cnt = 0;
        for (const auto& v : verts) {
          const double t = (v - mean).dot(gtsam::Point3(axis(0), axis(1), axis(2)));
          // 最后一段要把右端点包进来，否则边界点被漏掉
          const bool in = (t >= lo) && (t <= hi || (s == k - 1 && t <= tmax));
          if (!in) continue;
          c += v;
          ++cnt;
        }
        if (cnt == 0) continue;
        c /= static_cast<double>(cnt);

        // 半径 = 该段最远点
        double r = 0.0;
        for (const auto& v : verts) {
          const double t = (v - mean).dot(gtsam::Point3(axis(0), axis(1), axis(2)));
          const bool in = (t >= lo) && (t <= hi || (s == k - 1 && t <= tmax));
          if (!in) continue;
          r = std::max(r, (v - c).norm());
        }
        r = std::clamp(r, opt.min_radius, opt.max_radius);

        sph.emplace_back(static_cast<std::size_t>(link_id), r, c);
      }

      if (sph.empty()) continue;

      // 覆盖率：每个顶点到最近球面的距离
      double gap = -1e30;
      for (const auto& v : verts) {
        double nearest = 1e30;
        for (const auto& b : sph) nearest = std::min(nearest, (v - b.center).norm() - b.radius);
        gap = std::max(gap, nearest);
      }

      if (gap < best_gap) {
        best_gap = gap;
        result = sph;
      }
      if (gap <= opt.max_gap) break;
    }
    return result;
  }

  /// 一次拟合多根连杆
  gpmp2::BodySphereVector fitAll(const std::vector<int>& body_ids,
                                 const FitOptions& opt = FitOptions()) {
    gpmp2::BodySphereVector all;
    for (std::size_t i = 0; i < body_ids.size(); ++i) {
      const auto one = fitLink(static_cast<int>(i), body_ids[i], opt);
      all.insert(all.end(), one.begin(), one.end());
    }
    return all;
  }

  /// 覆盖率检查（只查属于该连杆的球）
  CoverageReport check(int link_id, int body_id,
                       const gpmp2::BodySphereVector& spheres) {
    CoverageReport rep;
    const std::vector<gtsam::Point3>& verts = linkVertices(link_id, body_id);
    rep.n_vertices = static_cast<int>(verts.size());

    std::vector<const gpmp2::BodySphere*> mine;
    for (const auto& s : spheres)
      if (static_cast<int>(s.link_id) == link_id) mine.push_back(&s);
    rep.n_spheres = static_cast<int>(mine.size());
    if (mine.empty() || verts.empty()) return rep;

    for (std::size_t vi = 0; vi < verts.size(); ++vi) {
      double nearest = 1e30;
      for (const auto* b : mine) nearest = std::min(nearest, (verts[vi] - b->center).norm() - b->radius);
      if (nearest > rep.worst_gap) {
        rep.worst_gap = nearest;
        rep.worst_vertex = static_cast<int>(vi);
      }
    }
    return rep;
  }

  /// 参考构型下 DH 帧的位姿（相对 base_link），调试用
  const std::vector<gtsam::Pose3>& dhFrames() const { return jpx_; }

 private:
  static gtsam::Pose3 bodyPose(const mjData* d, int body) {
    const mjtNum* p = d->xpos + 3 * body;
    const mjtNum* m = d->xmat + 9 * body;
    gtsam::Matrix3 R;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) R(r, c) = m[r * 3 + c];
    return gtsam::Pose3(gtsam::Rot3(R), gtsam::Point3(p[0], p[1], p[2]));
  }

  const mjModel* m_ = nullptr;
  mjData*        d_ = nullptr;
  gpmp2::Arm     arm_;
  int            base_body_ = -1;
  gtsam::Vector  q_ref_;
  int            qadr_[8] = {0};
  int            n_joint_ = 0;

  gtsam::Pose3              T_base_world_;
  std::vector<gtsam::Pose3> jpx_;
  std::vector<gtsam::Pose3> body_pose_ref_;   ///< 参考构型下各 body 的世界位姿
  std::map<int, std::vector<gtsam::Point3>> cache_;
};

/**
 * r1000 的连杆 body 顺序：**link i ↔ body(i+1)**。
 *
 * ⚠ 这里和 r1000_model.hpp 注释里写的「位置 ↔ body(i+2)」不同。
 *   那条注释描述的是「jpx[i] 的位置落在哪个 body 附近」，但**刚性对应**
 *   是 body(i+1) —— 实测（tests/frame_probe.cpp）：
 *
 *       link 0 -> j1_link   位置差 5.6e-17   旋转差 1.0e-28
 *       link 1 -> j2_link   位置差 1.4e-17   旋转差 2.6e-12
 *       link 2 -> j3_link   位置差 1.7e-12   旋转差 4.8e-12
 *       link 3 -> j4_link   位置差 2.8e-12   旋转差 8.5e-12
 *       link 4 -> j5_link   位置差 1.2e-11   旋转差 4.5e-12
 *       link 5 -> flange    位置差 8.7e-12   旋转差 5.3e-12
 *
 *   用错一个 body（比如 j2_link 配 link 0）会让变换依赖关节角，
 *   症状是「换个构型球心跑掉 1.5 m」。
 */
inline std::vector<int> r1000BodyIds(const mjModel* m) {
  static const char* kNames[6] = {"j1_link", "j2_link", "j3_link",
                                  "j4_link", "j5_link", "flange"};
  std::vector<int> ids;
  for (const char* n : kNames) {
    const int id = mj_name2id(m, mjOBJ_BODY, n);
    if (id >= 0) ids.push_back(id);
  }
  return ids;
}

}  // namespace coll
