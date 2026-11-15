/**
 *  @file  ForwardKinematics-inl.h
 *  @brief ForwardKinematics 的非纯虚成员实现（矩阵包装接口）
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/ForwardKinematics-inl.h
 *  移植改动：
 *    1) boost::none → nullptr，去掉 std::ref / std::cref 包装（OptionalRef 直接吃裸引用）；
 *    2) 输出矩阵宽度用 jpx.size() 而不是 nr_links()，避免派生类
 *       nr_links ≠ dof 时越界（Arm 里两者相等，但基类不该假设）。
 *
 *  这三个函数只是把 vector<Pose3> 拍平成矩阵，不参与优化，GPMP2 主流程不调用，
 *  留着是为了与上游接口一致、以及手工检查 FK 结果时方便。
 **/

#pragma once

#include <gpmp2/kinematics/ForwardKinematics.h>

#include <cassert>

namespace gpmp2 {

template <class POSE, class VELOCITY>
gtsam::Matrix ForwardKinematics<POSE, VELOCITY>::forwardKinematicsPose(
    const Pose& jp) const {
  std::vector<gtsam::Pose3> jpx;
  forwardKinematics(jp, nullptr, jpx, nullptr);

  // 每列 = 该连杆的 [yaw, pitch, roll, x, y, z]
  gtsam::Matrix jpx_mat(6, static_cast<Eigen::Index>(jpx.size()));
  for (std::size_t i = 0; i < jpx.size(); i++) {
    jpx_mat.col(static_cast<Eigen::Index>(i)) =
        (gtsam::Vector6() << gtsam::Vector3(jpx[i].rotation().yaw(),
                                            jpx[i].rotation().pitch(),
                                            jpx[i].rotation().roll()),
         jpx[i].translation())
            .finished();
  }
  return jpx_mat;
}

template <class POSE, class VELOCITY>
gtsam::Matrix ForwardKinematics<POSE, VELOCITY>::forwardKinematicsPosition(
    const Pose& jp) const {
  std::vector<gtsam::Pose3> jpx;
  forwardKinematics(jp, nullptr, jpx, nullptr);

  gtsam::Matrix jpx_mat(3, static_cast<Eigen::Index>(jpx.size()));
  for (std::size_t i = 0; i < jpx.size(); i++)
    jpx_mat.col(static_cast<Eigen::Index>(i)) = jpx[i].translation();
  return jpx_mat;
}

template <class POSE, class VELOCITY>
gtsam::Matrix ForwardKinematics<POSE, VELOCITY>::forwardKinematicsVel(
    const Pose& jp, const Velocity& jv) const {
  std::vector<gtsam::Pose3> jpx;
  std::vector<gtsam::Vector3> jvx;
  forwardKinematics(jp, jv, jpx, jvx);

  gtsam::Matrix jpv_mat(3, static_cast<Eigen::Index>(jvx.size()));
  for (std::size_t i = 0; i < jvx.size(); i++)
    jpv_mat.col(static_cast<Eigen::Index>(i)) = jvx[i];
  return jpv_mat;
}

}  // namespace gpmp2
