/**
 *  @file  RobotModel-inl.h
 *  @brief RobotModel 的实现（模板，只能放头文件）
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/RobotModel-inl.h
 *  移植改动：boost::none → nullptr；boost::optional<std::vector<Matrix>&> →
 *            OptionalRef<std::vector<Matrix>>；补 sphereCentersMat。
 *
 *  ── 雅可比链的关键一步 ────────────────────────────────────────────
 *      sph_centers[s] = link_poses[link].transformFrom(center, J_point_pose);
 *
 *  transform_from 给出 d(球心)/d(连杆位姿)，是 3×6；
 *  J_pose_jp[link] 给出 d(连杆位姿)/dq，是 6×dof；
 *  相乘即 d(球心)/dq，3×dof。**这一步没有任何数值近似**，
 *  所以后面 GPMP2 的避障梯度可以放心用。
 **/

#pragma once

#include <gpmp2/kinematics/RobotModel.h>

namespace gpmp2 {

template <class FK>
void RobotModel<FK>::sphereCenters(
    const Pose& jp, std::vector<gtsam::Point3>& sph_centers,
    OptionalRef<std::vector<gtsam::Matrix>> J_point_conf) const {
  std::vector<gtsam::Pose3> link_poses;
  std::vector<gtsam::Matrix> J_pose_jp;

  // 只有需要球心雅可比时，才额外算连杆位姿雅可比（这一步最贵）
  if (J_point_conf)
    fk_model_.forwardKinematics(jp, nullptr, link_poses, nullptr, J_pose_jp);
  else
    fk_model_.forwardKinematics(jp, nullptr, link_poses, nullptr);

  const std::size_t n = nr_body_spheres();
  sph_centers.resize(n);
  if (J_point_conf) J_point_conf->resize(n);

  for (std::size_t s = 0; s < n; s++) {
    const std::size_t link = body_spheres_[s].link_id;
    if (J_point_conf) {
      // 3×6：球心对连杆位姿（SE3 切空间）的雅可比
      gtsam::Matrix36 J_point_pose;
      sph_centers[s] =
          link_poses[link].transformFrom(body_spheres_[s].center, J_point_pose);
      // 链式相乘 → 3×dof
      J_point_conf.get()[s] = J_point_pose * J_pose_jp[link];
    } else {
      sph_centers[s] = link_poses[link].transformFrom(body_spheres_[s].center);
    }
  }
}

template <class FK>
gtsam::Point3 RobotModel<FK>::sphereCenter(
    std::size_t sph_idx, const Pose& jp,
    OptionalRef<gtsam::Matrix> J_point_conf) const {
  std::vector<gtsam::Pose3> link_poses;
  std::vector<gtsam::Matrix> J_pose_jp;

  if (J_point_conf)
    fk_model_.forwardKinematics(jp, nullptr, link_poses, nullptr, J_pose_jp);
  else
    fk_model_.forwardKinematics(jp, nullptr, link_poses, nullptr);

  const std::size_t link = body_spheres_[sph_idx].link_id;
  if (J_point_conf) {
    gtsam::Matrix36 J_point_pose;
    const gtsam::Point3 p =
        link_poses[link].transformFrom(body_spheres_[sph_idx].center, J_point_pose);
    J_point_conf.get() = J_point_pose * J_pose_jp[link];
    return p;
  }
  return link_poses[link].transformFrom(body_spheres_[sph_idx].center);
}

template <class FK>
gtsam::Matrix RobotModel<FK>::sphereCentersMat(const Pose& jp) const {
  std::vector<gtsam::Point3> sph_centers;
  sphereCenters(jp, sph_centers);

  gtsam::Matrix mat(3, static_cast<Eigen::Index>(sph_centers.size()));
  for (std::size_t i = 0; i < sph_centers.size(); i++)
    mat.col(static_cast<Eigen::Index>(i)) = sph_centers[i];
  return mat;
}

}  // namespace gpmp2
