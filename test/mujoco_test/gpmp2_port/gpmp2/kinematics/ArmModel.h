/**
 *  @file  ArmModel.h
 *  @brief ArmModel = 带碰撞球外形的机械臂
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/ArmModel.h
 *  上游就只有一个 typedef，照搬。
 *
 *  GPMP2 的避障因子 ObstacleSDFFactor / ObstacleSDFFactorGP 的模板参数
 *  就是 RobotModel<Arm>，所以实际写代码时用 ArmModel 更短。
 **/

#pragma once

#include <gpmp2/config.h>
#include <gpmp2/kinematics/Arm.h>
#include <gpmp2/kinematics/RobotModel.h>

namespace gpmp2 {

/// 用碰撞球近似的机械臂
typedef RobotModel<Arm> ArmModel;

}  // namespace gpmp2
