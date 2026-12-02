/**
 *  @file  box_generator.hpp
 *  @brief 合成随机箱子生成器：产出符合 perception::PerceptionBox 结构的数据，
 *         用于在没有真实感知输入时把 GUI 场景摆得像真实货箱——大小不一、
 *         参差不齐、多方向旋转。
 *
 *  这是纯算法：不认识 MuJoCo，也不认识"网格 cell"这类具体场景布局概念
 *  （那是 pickplace_box_layout.hpp 的事）。以后要接真实感知模块的输出时，
 *  只需要另写一个同样产出 std::vector<PerceptionBox> 的函数替换掉这里的
 *  调用点，不用动其他任何文件。
 **/

#pragma once

#include "perception/box_types.hpp"

#include <gtsam/geometry/Rot3.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <vector>

namespace perception {

struct GenerateOptions {
  gtsam::Point3 dims_min_mm = gtsam::Point3(150, 150, 120);
  gtsam::Point3 dims_max_mm = gtsam::Point3(420, 380, 320);
  double yaw_range_rad  = M_PI;   ///< 绕世界 Z 轴任意偏航
  double tilt_range_rad = 0.12;   ///< 小幅倾倒（弧度），不做整箱翻滚
  double density_kg_m3  = 80.0;   ///< 纸箱+货物的粗略密度，算 weight 用
  double pressed_prob   = 0.15;   ///< 判定为"被压箱"的概率
};

namespace detail {

/// 旋转一个局部半尺寸盒子后，在世界系下的轴对齐包围盒半尺寸（经典公式）：
/// he_world[i] = sum_j |R(i,j)| * half[j]
inline gtsam::Point3 rotatedAabbHalfExtent(const gtsam::Matrix3& R, const gtsam::Point3& half) {
  const gtsam::Vector3 h(half.x(), half.y(), half.z());
  const gtsam::Vector3 out = R.cwiseAbs() * h;
  return gtsam::Point3(out(0), out(1), out(2));
}

}  // namespace detail

/// 以给定世界系中心 (mm) 为基准，采样一个符合感知接口形状的箱子。
inline PerceptionBox generateRandomBox(const std::string& id,
                                        const gtsam::Point3& center_mm,
                                        const GenerateOptions& opt,
                                        std::mt19937& rng) {
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * u01(rng); };

  PerceptionBox box;
  box.id = id;
  box.center_mm = center_mm;

  box.dims_mm = gtsam::Point3(uniform(opt.dims_min_mm.x(), opt.dims_max_mm.x()),
                              uniform(opt.dims_min_mm.y(), opt.dims_max_mm.y()),
                              uniform(opt.dims_min_mm.z(), opt.dims_max_mm.z()));

  // 旋转：yaw（绕世界 Z）+ 一个小幅随机倾角——仓库箱子通常是"立着/躺着但朝向
  // 随意"，不做完全自由的 SO(3) 翻滚。
  const double yaw = uniform(-opt.yaw_range_rad, opt.yaw_range_rad);
  const double tilt = uniform(0.0, opt.tilt_range_rad);
  const double tilt_dir = uniform(0.0, 2.0 * M_PI);
  const gtsam::Rot3 r_yaw = gtsam::Rot3::Rz(yaw);
  const gtsam::Rot3 r_tilt = gtsam::Rot3::Rodrigues(tilt * std::cos(tilt_dir),
                                                      tilt * std::sin(tilt_dir), 0.0);
  box.R = r_yaw.compose(r_tilt).matrix();

  const double L = box.dims_mm.x(), W = box.dims_mm.y(), H = box.dims_mm.z();
  constexpr double kSheetMm = 2.0;  ///< faces_value.size 的"薄片方向≈1片厚度"

  box.front.direction = 'x';
  box.front.center_mm = center_mm + gtsam::Point3(box.R.col(0) * (L / 2.0));
  box.front.size_mm = gtsam::Point3(
      detail::rotatedAabbHalfExtent(box.R, gtsam::Point3(kSheetMm, W, H)) * 2.0);
  box.front.source = "detection";

  box.top.direction = 'z';
  box.top.center_mm = center_mm + gtsam::Point3(box.R.col(2) * (H / 2.0));
  box.top.size_mm = gtsam::Point3(
      detail::rotatedAabbHalfExtent(box.R, gtsam::Point3(L, W, kSheetMm)) * 2.0);
  box.top.source = "detection";

  // faces_info：模拟"部分面被遮挡未检出"——6 个候选面随机留 3~5 个
  struct Candidate { char axis; const char* position; };
  static const Candidate kCandidates[6] = {
      {'x', "front"}, {'x', "front"}, {'y', "side"},
      {'y', "side"},  {'z', "top"},   {'z', "top"},
  };
  std::vector<int> idx = {0, 1, 2, 3, 4, 5};
  std::shuffle(idx.begin(), idx.end(), rng);
  const int n_detected = 3 + static_cast<int>(uniform(0.0, 3.0));  // 3~5
  for (int k = 0; k < std::min(n_detected, 6); ++k) {
    FaceInfo fi;
    fi.id = k;
    fi.axis = kCandidates[idx[k]].axis;
    fi.position = kCandidates[idx[k]].position;
    box.faces_info.push_back(fi);
  }

  // confidence / weight：合成数据不接箱规，不产生 "high"；medium=侧面实测，
  // low=顶面/保底推算。weight 按文档行为始终给一个数（保底 5.0，不是 None）。
  box.confidence = (u01(rng) < 0.5) ? "medium" : "low";
  const double volume_m3 = (L / 1000.0) * (W / 1000.0) * (H / 1000.0);
  box.weight = (box.confidence == "medium") ? (opt.density_kg_m3 * volume_m3) : 5.0;

  // position 属性：低概率随机挂标签（合成数据不做跨箱几何比较）
  if (u01(rng) < 0.12) box.position.push_back("highest");
  if (u01(rng) < 0.12) box.position.push_back("lowest");
  if (u01(rng) < 0.10) box.position.push_back(u01(rng) < 0.5 ? "leftmost" : "rightmost");

  // 压箱
  box.is_pressed = u01(rng) < opt.pressed_prob;
  if (box.is_pressed) {
    static const char* kFaces[] = {"top", "bottom", "front", "back", "left", "right"};
    box.pressed_face = kFaces[static_cast<int>(uniform(0.0, 6.0)) % 6];
    box.mean_pressed_distance = uniform(0.005, 0.03);
    box.press_box.push_back(id + "_neighbor");
    const int n_pts = 3 + static_cast<int>(uniform(0.0, 5.0));  // 3~7, 最多 10
    for (int i = 0; i < n_pts; ++i) {
      box.intrusion_points_mm.push_back(
          center_mm + gtsam::Point3(uniform(-L / 2.0, L / 2.0), uniform(-W / 2.0, W / 2.0),
                                     H / 2.0));
    }
  }

  return box;
}

/// 批量版本：center_mms.size() 个箱子，id 为 "<id_prefix><index>"。
inline std::vector<PerceptionBox> generateRandomBoxes(const std::string& id_prefix,
                                                       const std::vector<gtsam::Point3>& center_mms,
                                                       const GenerateOptions& opt, unsigned seed) {
  std::mt19937 rng(seed);
  std::vector<PerceptionBox> out;
  out.reserve(center_mms.size());
  for (std::size_t i = 0; i < center_mms.size(); ++i) {
    out.push_back(generateRandomBox(id_prefix + std::to_string(i), center_mms[i], opt, rng));
  }
  return out;
}

}  // namespace perception
