/**
 *  @file  GaussianPriorWorkspacePoseArm.h
 *  @brief 把 GaussianPriorWorkspacePose 绑定到 ArmModel 上的 typedef
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/GaussianPriorWorkspacePoseArm.h
 *  移植改动：无（上游就只有一个 typedef）。
 *
 *  GPMP2 的模板参数是 RobotModel<Arm>，写 typedef 后调用处短很多：
 *      GaussianPriorWorkspacePoseArm f(key, arm_model, dof-1, goal_pose, model);
 **/

#pragma once

#include <gpmp2/kinematics/ArmModel.h>
#include <gpmp2/kinematics/GaussianPriorWorkspacePose.h>

namespace gpmp2 {

// template use ArmModel as robot type
typedef GaussianPriorWorkspacePose<ArmModel> GaussianPriorWorkspacePoseArm;

}  // namespace gpmp2
