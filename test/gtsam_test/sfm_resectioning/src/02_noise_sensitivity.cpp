// ============================================================================
// 02_noise_sensitivity.cpp
// ----------------------------------------------------------------------------
// 目的：做一个「实验」，量化回答一个问题：
//       PnP 的精度到底有多依赖像素噪声？点数越多能救回来吗？
//
// 做法：
//   固定一个真值位姿，随机撒 20 个三维点（保证在相机前方）。
//   对每个噪声水平 sigma ∈ {0, 0.5, 1, 2, 4} 像素：
//       重复 30 次试验，每次重新采样噪声，
//       用「真值 + 扰动」当初值，跑 LM，统计平均位姿误差。
//
// 你会看到：
//   - sigma = 0 时误差接近 0（无噪声可完美恢复）
//   - 误差随 sigma 近似线性增长（最小二乘的经典结论）
//   - 即使 sigma = 4px，平移误差仍在厘米级 → PnP 很稳
// ============================================================================

#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/SimpleCamera.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include "pnp_factors.h"

using namespace gtsam;
using symbol_shorthand::X;
using sfm_demo::PoseOnlyProjectionFactor;

int main() {
  std::cout << "============================================================\n";
  std::cout << "  Demo 02: Noise sensitivity of PnP (Monte-Carlo experiment)\n";
  std::cout << "============================================================\n\n";

  // --------------------------------------------------------------------------
  // 相机内参：模拟一台 640x480、焦距 500 像素的普通相机
  // --------------------------------------------------------------------------
  const Cal3_S2 K(500.0, 500.0, 0.0, 320.0, 240.0);

  // --------------------------------------------------------------------------
  // 真值位姿：绕三个轴分别转一点，再平移
  // --------------------------------------------------------------------------
  const Pose3 truth(Rot3::RzRyRx(0.10, -0.05, 0.30),
                    Point3(0.5, -0.2, 2.0));
  const PinholeCameraCal3_S2 truthCamera(truth, K);

  std::cout << "Ground-truth pose:\n";
  truth.print("  ");
  std::cout << "\n";

  // --------------------------------------------------------------------------
  // 生成 20 个三维点
  // --------------------------------------------------------------------------
  // 关键技巧：先在「相机坐标系」里撒点（z 在 2~6 米，保证在相机正前方），
  //          再用真值位姿变换到世界系。
  //          如果直接在世界系里撒点，可能会有点落到相机背后，投影就失效了。
  // --------------------------------------------------------------------------
  constexpr int kNumPoints = 20;
  std::mt19937 rng(2024);  // 固定种子，保证结果可复现
  std::uniform_real_distribution<double> lateral(-1.5, 1.5);  // x, y
  std::uniform_real_distribution<double> depth(2.0, 6.0);     // z

  std::vector<Point3> worldPoints;
  std::vector<Point2> perfectPixels;
  worldPoints.reserve(kNumPoints);
  perfectPixels.reserve(kNumPoints);

  for (int i = 0; i < kNumPoints; ++i) {
    const Point3 inCamera(lateral(rng), lateral(rng), depth(rng));
    const Point3 inWorld = truth.transformFrom(inCamera);  // world = R*p + t
    worldPoints.push_back(inWorld);
    perfectPixels.push_back(truthCamera.project(inWorld));
  }

  std::cout << "Generated " << kNumPoints << " 3D points, all in front of camera.\n";
  std::cout << "Example projection: X = (" << worldPoints[0].x() << ", "
            << worldPoints[0].y() << ", " << worldPoints[0].z()
            << ")  ->  pixel (" << perfectPixels[0].x() << ", "
            << perfectPixels[0].y() << ")\n\n";

  // --------------------------------------------------------------------------
  // 初值：在真值上叠加一个明显的扰动
  // --------------------------------------------------------------------------
  // 目的是让优化器「真的要走一段路」，而不是一上来就在最优点。
  // --------------------------------------------------------------------------
  const Pose3 perturbation(Rot3::RzRyRx(0.15, -0.10, 0.20),
                           Point3(0.30, -0.25, 0.40));
  const Pose3 initialGuess = truth.compose(perturbation);

  std::cout << "Initial guess is perturbed by:\n";
  perturbation.print("  ");
  std::cout << "\n";

  // --------------------------------------------------------------------------
  // 主循环：扫不同噪声水平
  // --------------------------------------------------------------------------
  const std::vector<double> sigmas = {0.0, 0.5, 1.0, 2.0, 4.0};
  constexpr int kTrials = 30;

  std::cout << std::fixed << std::setprecision(4);
  std::cout << "-------------------------------------------------------------------\n";
  std::cout << " sigma(px) | trans err (m) | rot err (deg) | reproj RMS (px)\n";
  std::cout << "-------------------------------------------------------------------\n";

  for (double sigma : sigmas) {
    double sumTransErr = 0.0;
    double sumRotErr = 0.0;
    double sumRms = 0.0;

    for (int trial = 0; trial < kTrials; ++trial) {
      // ---- 给完美像素加高斯噪声 ----
      // 注意：std::normal_distribution 要求 sigma > 0，
      //       所以 sigma = 0 时直接用完美像素（对应"理想无噪"对照组）。
      std::vector<Point2> noisyPixels;
      noisyPixels.reserve(kNumPoints);
      if (sigma > 0.0) {
        std::normal_distribution<double> noise(0.0, sigma);
        for (const Point2& p : perfectPixels) {
          noisyPixels.emplace_back(p.x() + noise(rng), p.y() + noise(rng));
        }
      } else {
        noisyPixels = perfectPixels;
      }

      // ---- 建图：每个 3D-2D 对应一个因子 ----
      // 噪声模型用 sigma 本身，告诉优化器「观测有多不可靠」。
      // 如果 sigma = 0，用一个极小的值避免奇异。
      const double modelSigma = (sigma > 0.0) ? sigma : 1e-6;
      auto pixelNoise = noiseModel::Isotropic::Sigma(2, modelSigma);

      NonlinearFactorGraph graph;
      for (int i = 0; i < kNumPoints; ++i) {
        graph.add(PoseOnlyProjectionFactor(pixelNoise, X(1), K,
                                           noisyPixels[i], worldPoints[i]));
      }

      // ---- 优化 ----
      Values init;
      init.insert(X(1), initialGuess);
      Values result = LevenbergMarquardtOptimizer(graph, init).optimize();

      const Pose3 est = result.at<Pose3>(X(1));

      // ---- 统计误差 ----
      const Pose3 delta = truth.between(est);  // 真值 -> 估计
      sumTransErr += delta.translation().norm();
      sumRotErr += Rot3::Logmap(delta.rotation()).norm() * 180.0 / M_PI;

      // 重投影 RMS（用估计位姿投影，和无噪真值像素比）
      const PinholeCameraCal3_S2 estCamera(est, K);
      double sq = 0.0;
      for (int i = 0; i < kNumPoints; ++i) {
        const Point2 diff = estCamera.project(worldPoints[i]) - perfectPixels[i];
        sq += diff.squaredNorm();
      }
      sumRms += std::sqrt(sq / kNumPoints);
    }

    std::cout << std::setw(9) << sigma << " | " << std::setw(13)
              << sumTransErr / kTrials << " | " << std::setw(13)
              << sumRotErr / kTrials << " | " << std::setw(16)
              << sumRms / kTrials << "\n";
  }

  std::cout << "-------------------------------------------------------------------\n\n";

  std::cout << "How to read this table:\n";
  std::cout << "  - sigma = 0 : error is ~1e-9, PnP recovers the pose exactly.\n";
  std::cout << "  - error grows roughly LINEARLY with sigma (least-squares property).\n";
  std::cout << "  - even at sigma = 4px, translation error stays at cm level.\n";
  std::cout << "  - more points -> lower variance; here 20 points is already plenty.\n\n";

  std::cout << "Rule of thumb: translation error ~ sigma * Z / (f * sqrt(N))\n";
  std::cout << "  where Z is the average depth and f the focal length in pixels.\n";

  return 0;
}
