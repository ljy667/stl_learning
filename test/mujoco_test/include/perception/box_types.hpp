/**
 *  @file  box_types.hpp
 *  @brief 感知模块"箱子接口输出"的 C++ 数据结构，逐字段对照
 *         《感知模块箱子接口输出说明》文档：dims / R / faces_info /
 *         faces_value / weight / confidence / position / is_pressed /
 *         pressed_face / mean_pressed_distance / press_box /
 *         intrusion_points。
 *
 *  这是机械臂这一侧和感知模块之间的"契约"：这次只实现一个合成随机生成器
 *  （见 box_generator.hpp）来产出 PerceptionBox，但下游（box_scene_builder.hpp
 *  及以后的抓取逻辑）只认这个结构体本身，不关心数据是合成的还是真实感知
 *  模块传过来的——以后接真实数据时，只需要新写一个"从感知模块输出填出
 *  PerceptionBox"的函数，不用动这个文件和下游任何东西。
 *
 *  所以这里特意不 include 任何 MuJoCo / gpmp2 头文件，只用
 *  gtsam::Point3 / gtsam::Matrix3 这类纯数值类型。
 **/

#pragma once

#include <gtsam/geometry/Point3.h>
#include <gtsam/base/Matrix.h>

#include <optional>
#include <string>
#include <vector>

namespace perception {

/// faces_info 列表项：构成面信息（检测面片编号 / 法向轴 / front-top-side）
struct FaceInfo {
  int id = -1;          ///< 检测面片编号
  char axis = 'z';       ///< 面法向轴：'x' / 'y' / 'z'
  std::string position;  ///< "front" / "top" / "side"
};

/// faces_value["front"] 或 faces_value["top"]
struct FaceValue {
  char direction = 'x';          ///< 'x'（正面）或 'z'（顶面）
  std::optional<int> face_id;    ///< 检测面编号；推算时为 std::nullopt
  gtsam::Point3 center_mm = gtsam::Point3(0, 0, 0);  ///< 面中心，世界系坐标 (mm)
  gtsam::Point3 size_mm = gtsam::Point3(0, 0, 0);    ///< 世界轴序 [X, Y, Z] 尺寸 (mm)
  std::string source;             ///< "detection"（实测）/ "computed"（按箱体推算）
};

/// 感知模块给出的一个箱子的完整信息
struct PerceptionBox {
  std::string id;

  gtsam::Point3 dims_mm = gtsam::Point3(0, 0, 0);    ///< [L, W, H]：箱深/横向/高度 (mm)
  gtsam::Point3 center_mm = gtsam::Point3(0, 0, 0);  ///< [Cx, Cy, Cz]：箱体坐标 (mm)，已含水平干涉调整

  /// 箱体旋转矩阵：列为箱体系 x/y/z 轴在世界系下的方向。
  /// 局部点转世界：p_world = R * p_local + center（center 用米时两边都用米）。
  gtsam::Matrix3 R = gtsam::Matrix3::Identity();

  std::vector<FaceInfo> faces_info;  ///< 构成面信息列表（可能因遮挡而少于完整 6 面）
  FaceValue front;                   ///< faces_value["front"]，direction='x'
  FaceValue top;                     ///< faces_value["top"]，direction='z'

  std::optional<double> weight;      ///< 箱规重量 (kg)；无箱规依据时为 std::nullopt（保底值由生成器决定）
  std::string confidence = "low";    ///< "high" / "medium" / "low"

  /// 位置属性子集："highest" / "lowest" / "leftmost" / "rightmost"，可多选可为空
  std::vector<std::string> position;

  bool is_pressed = false;                         ///< 是否被压箱
  std::optional<std::string> pressed_face;         ///< top/bottom/front/back/left/right/unknown；未压箱为 std::nullopt
  std::optional<double> mean_pressed_distance;      ///< 平均压箱深度 (m)，仅压箱时有值
  std::vector<std::string> press_box;               ///< 压箱源箱子 ID 列表，未压箱为空
  std::vector<gtsam::Point3> intrusion_points_mm;   ///< 入侵点世界坐标采样（最多 10 个），未压箱为空
};

}  // namespace perception
