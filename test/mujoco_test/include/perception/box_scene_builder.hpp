/**
 *  @file  box_scene_builder.hpp
 *  @brief 把 perception::PerceptionBox 列表写进 mjSpec，编译前的最后一步。
 *         这是整个感知箱子流水线里唯一碰 mjSpec/MuJoCo 类型的文件——
 *         box_types.hpp / box_generator.hpp 完全不知道 MuJoCo 的存在。
 **/

#pragma once

#include "perception/box_types.hpp"

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

namespace perception {

/// 把 boxes 逐个加成 world 的子 body + 一个 box geom。
///
/// @param spec     目标 mjSpec（调用方负责之后 mj_compile）
/// @param world    mjs_findBody(spec, "world") 的结果
/// @param geom_def 新 geom 继承的默认类（一般传 mjs_findDefault(spec, "cargo_box")，
///                 沿用它的 contype/conaffinity/friction 等碰撞属性），可为 nullptr
/// @param boxes    要写入的箱子列表（毫米单位，见 box_types.hpp）
/// @param materials 按 box.id 哈希循环选用的材质名（必须是 spec 里已经定义好的 material）
/// @return 新增 body 的名字列表，和 boxes 一一对应
inline std::vector<std::string> spawnBoxesIntoSpec(
    mjSpec* spec, mjsBody* world, const mjsDefault* geom_def,
    const std::vector<PerceptionBox>& boxes,
    const std::vector<std::string>& materials = {"cargo_red", "cargo_blue", "cargo_green",
                                                   "cargo_yellow", "cargo_cardboard"}) {
  std::vector<std::string> body_names;
  body_names.reserve(boxes.size());

  std::hash<std::string> hasher;
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    const PerceptionBox& box = boxes[i];
    const std::string body_name = "pbox_" + box.id;

    mjsBody* body = mjs_addBody(world, nullptr);
    mjs_setName(body->element, body_name.c_str());
    body->pos[0] = box.center_mm.x() / 1000.0;
    body->pos[1] = box.center_mm.y() / 1000.0;
    body->pos[2] = box.center_mm.z() / 1000.0;

    // R（gtsam 列主序 Eigen 矩阵，但 operator() 按数学下标取值，和存储顺序
    // 无关）-> 行主序 mjtNum[9]（和 d->xmat 同一约定）-> 四元数
    mjtNum mat9[9];
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) mat9[3 * r + c] = box.R(r, c);
    mjtNum quat[4];
    mju_mat2Quat(quat, mat9);
    body->quat[0] = quat[0];
    body->quat[1] = quat[1];
    body->quat[2] = quat[2];
    body->quat[3] = quat[3];

    mjsGeom* geom = mjs_addGeom(body, geom_def);
    geom->type = mjGEOM_BOX;
    geom->size[0] = box.dims_mm.x() / 2000.0;  // 半边长，mm -> m
    geom->size[1] = box.dims_mm.y() / 2000.0;
    geom->size[2] = box.dims_mm.z() / 2000.0;
    if (box.weight.has_value()) geom->mass = *box.weight;

    const std::string& material = materials[hasher(box.id) % materials.size()];
    mjs_setString(geom->material, material.c_str());

    body_names.push_back(body_name);
  }
  return body_names;
}

}  // namespace perception
