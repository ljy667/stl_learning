/**
 *  @file  RobotModel.h
 *  @brief 用一串「碰撞球」近似机器人外形的模型，提供球心正运动学与雅可比
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/RobotModel.h
 *  移植改动：
 *    1) boost::optional<T&> → OptionalRef<T>，boost::none → nullptr；
 *    2) 单球接口恢复上游命名 sphereCenter（单数）。gtsam_test 里写成了
 *       sphereCenters 重载，与全量版同名，容易在调用点产生歧义；
 *    3) 补回上游的 sphereCentersMat。
 *
 *  ── 为什么用球 ──────────────────────────────────────────────────
 *  避障需要「机器人表面到障碍物的距离」。用网格做距离查询代价高且不可微，
 *  而用一串球去包住连杆，距离就是「球心到障碍的距离 − 半径」，对关节角的
 *  导数有解析式（见下），正好接上 GPMP2 的铰链损失因子。
 *
 *  ── 球心雅可比的链式法则（ObstacleSDFFactor 靠它回传梯度）────────────
 *
 *      p_j(q) = T_link(q) · c_j          （c_j 是球心在连杆坐标系里的固定位置）
 *
 *      dp_j/dq = (dp_j/dT) · (dT/dq)
 *              = J_transform_from (3×6)  ·  J_pose_jp[link] (6×dof)
 *
 *  所以每步避障的梯度能一路传回关节角，不需要数值差分。
 **/

#pragma once

#include <gpmp2/config.h>
#include <gpmp2/base/OptionalRef.h>
#include <gpmp2/kinematics/ForwardKinematics.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include <cstddef>
#include <vector>

namespace gpmp2 {

/// 一个碰撞球：挂在哪个连杆上、多大、球心在该连杆坐标系里的位置
struct BodySphere {
  std::size_t link_id;    ///< 所属连杆 id，0 .. nr_links-1
  double radius;          ///< 半径（米）
  gtsam::Point3 center;   ///< 球心在连杆坐标系中的位置（米）

  BodySphere(std::size_t id, double r, const gtsam::Point3& c)
      : link_id(id), radius(r), center(c) {}
  ~BodySphere() {}
};

typedef std::vector<BodySphere> BodySphereVector;

/**
 * 带物理外形的机器人模型：FK 模型 + 碰撞球集合。
 * 模板参数 FK 通常是 Arm（见 ArmModel.h 的 typedef）。
 */
template <class FK>
class RobotModel {
 public:
  typedef FK FKModel;
  typedef typename FKModel::Pose Pose;
  typedef typename FKModel::Velocity Velocity;

 private:
  FKModel fk_model_;
  BodySphereVector body_spheres_;

 public:
  RobotModel() : fk_model_(), body_spheres_() {}

  RobotModel(const FKModel& fk_model, const BodySphereVector& body_spheres)
      : fk_model_(fk_model), body_spheres_(body_spheres) {}

  virtual ~RobotModel() {}

  /**
   *  给定配置，求全部碰撞球的工作空间球心
   *
   *  @param jp            配置空间位姿
   *  @param sph_centers   输出：各球心（世界/基座系）
   *  @param J_point_conf  输出：d(球心)/dq，每个 3×dof（可选）
   **/
  void sphereCenters(const Pose& jp, std::vector<gtsam::Point3>& sph_centers,
                     OptionalRef<std::vector<gtsam::Matrix>> J_point_conf = nullptr) const;

  /**
   *  只求单个球的球心，用于快速调用
   *  （上游命名是 sphereCenter 单数，与全量版区分）
   **/
  gtsam::Point3 sphereCenter(std::size_t sph_idx, const Pose& jp,
                             OptionalRef<gtsam::Matrix> J_point_conf = nullptr) const;

  /// 矩阵包装版，输出 3 × nr_spheres，不带雅可比
  gtsam::Matrix sphereCentersMat(const Pose& jp) const;

  /// 从 fk_model 透传
  const FKModel& fk_model() const { return fk_model_; }
  std::size_t dof() const { return fk_model_.dof(); }

  /// accesses
  std::size_t nr_body_spheres() const { return body_spheres_.size(); }
  std::size_t sphere_link_id(std::size_t i) const { return body_spheres_[i].link_id; }
  double sphere_radius(std::size_t i) const { return body_spheres_[i].radius; }
  const gtsam::Point3& sphere_center_wrt_link(std::size_t i) const {
    return body_spheres_[i].center;
  }

  /// 便于外部整体替换球集合（换末端执行器时用）
  const BodySphereVector& body_spheres() const { return body_spheres_; }
  void setBodySpheres(const BodySphereVector& spheres) { body_spheres_ = spheres; }
};

}  // namespace gpmp2

#include <gpmp2/kinematics/RobotModel-inl.h>
