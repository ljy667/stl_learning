/**
 *  @file  pickplace_box_layout.hpp
 *  @brief 这个场景自己的箱子布局策略：原 XML 网格 cell 表、哪些箱子这次钉死
 *         不能动、以及"原地小幅扰动"生成剩下那些箱子。
 *
 *  是唯一知道"box13 在哪、box1 为什么不能动"这类场景特定知识的文件——
 *  perception::box_generator.hpp 本身是通用的随机采样算法，不认识这些。
 **/

#pragma once

#include "perception/box_generator.hpp"
#include "perception/box_types.hpp"

#include <gtsam/geometry/Point3.h>

#include <random>
#include <string>
#include <vector>

namespace pickplace {

struct GridCell {
  std::string name;
  gtsam::Point3 center_m;
};

/// 原 models/R1000iaBox.xml 里 24 个箱子的标称网格中心（原样搬来，单位 m）。
inline const std::vector<GridCell>& originalGridCells() {
  static const std::vector<GridCell> cells = {
      {"box1",  gtsam::Point3(2.5,  1.5, 0.2)}, {"box2",  gtsam::Point3(2.5,  1.1, 0.2)},
      {"box3",  gtsam::Point3(2.5,  0.7, 0.2)}, {"box4",  gtsam::Point3(2.5,  0.3, 0.2)},
      {"box5",  gtsam::Point3(2.5, -0.1, 0.2)}, {"box6",  gtsam::Point3(2.5, -0.5, 0.2)},
      {"box7",  gtsam::Point3(2.5, -0.9, 0.2)}, {"box8",  gtsam::Point3(2.5, -1.3, 0.2)},
      {"box9",  gtsam::Point3(2.5,  1.5, 0.6)}, {"box10", gtsam::Point3(2.5,  1.1, 0.6)},
      {"box11", gtsam::Point3(2.5,  0.7, 0.6)}, {"box12", gtsam::Point3(2.5,  0.3, 0.6)},
      {"box13", gtsam::Point3(2.5, -0.1, 0.6)}, {"box14", gtsam::Point3(2.5, -0.5, 0.6)},
      {"box15", gtsam::Point3(2.5, -0.9, 0.6)}, {"box16", gtsam::Point3(2.5, -1.3, 0.6)},
      {"box17", gtsam::Point3(2.5,  1.5, 1.0)}, {"box18", gtsam::Point3(2.5,  1.1, 1.0)},
      {"box19", gtsam::Point3(2.5,  0.7, 1.0)}, {"box20", gtsam::Point3(2.5,  0.3, 1.0)},
      {"box21", gtsam::Point3(2.5, -0.1, 1.0)}, {"box22", gtsam::Point3(2.5, -0.5, 1.0)},
      {"box23", gtsam::Point3(2.5, -0.9, 1.0)}, {"box24", gtsam::Point3(2.5, -1.3, 1.0)},
  };
  return cells;
}

/// box1（tests/sdf_test.cpp 硬编码断言它的中心+半尺寸）、box13（抓取目标，
/// pickplace_scene.hpp 按名字定位）、以及 box13 同行同列的邻居
/// box5/box12/box14/box21（离抓取通道最近）——这些这次不随机化，继续用
/// XML 里手写的那份，不从 spec 里删、也不生成替代品。
inline bool isPinnedOrNearGrasp(const std::string& box_name) {
  static const std::vector<std::string> kPinned = {"box1", "box5",  "box12",
                                                     "box13", "box14", "box21"};
  for (const auto& p : kPinned)
    if (p == box_name) return true;
  return false;
}

/// 对所有非钉死的网格 cell，生成一个"像真的"箱子：在原 cell 中心基础上做
/// 有界扰动（位置 ±4cm XY / ±2cm Z），尺寸/旋转用
/// perception::GenerateOptions 默认范围——而不是整盘重新摆放，避免糊到
/// box13 的抓取通道或别的格子里。
inline std::vector<perception::PerceptionBox> buildMessyBoxLayout(unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> jitter_xy(-0.04, 0.04);
  std::uniform_real_distribution<double> jitter_z(-0.02, 0.02);

  const perception::GenerateOptions opt;
  std::vector<perception::PerceptionBox> boxes;
  for (const auto& cell : originalGridCells()) {
    if (isPinnedOrNearGrasp(cell.name)) continue;

    const gtsam::Point3 center_m(cell.center_m.x() + jitter_xy(rng),
                                 cell.center_m.y() + jitter_xy(rng),
                                 cell.center_m.z() + jitter_z(rng));
    const gtsam::Point3 center_mm = gtsam::Point3(center_m * 1000.0);
    boxes.push_back(perception::generateRandomBox(cell.name, center_mm, opt, rng));
  }
  return boxes;
}

}  // namespace pickplace
