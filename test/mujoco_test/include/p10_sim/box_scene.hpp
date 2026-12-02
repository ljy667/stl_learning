#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>
#include <vector>

#include "perception/box_types.hpp"

namespace p10 {

using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;

// 手工布局沿用感知坐标约定。每行给出唯一 ID、箱体全尺寸、世界系中心
// （均为 mm）、绕世界 Z 的偏航角（度）和质量（kg）。仅含表头表示空托盘。
std::vector<perception::PerceptionBox> ReadBoxLayout(const std::string& path);

// 在一次任务开始时，根据完整观测创建工作站。每箱是一个名为 pbox_<id>
// 的自由刚体。感知端直接传世界系旋转矩阵，可表达滚转和俯仰。
// 该操作编译 CAD，不能放进控制循环。常用布局由构建程序提前缓存为 MJB。
ModelPtr CompileBoxScene(const std::string& xml, bool full_detail,
                         const std::vector<perception::PerceptionBox>& boxes);

}  // namespace p10
