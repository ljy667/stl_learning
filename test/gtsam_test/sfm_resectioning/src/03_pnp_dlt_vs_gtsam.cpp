// ============================================================================
// 03_pnp_dlt_vs_gtsam.cpp
// ----------------------------------------------------------------------------
// 目的：把「闭式解法」和「迭代优化」放在一起对比，验证一个结论：
//
//       DLT（线性闭式）  →  给出一个还不错的初值
//       GTSAM（LM 迭代） →  把这个初值精化到接近真值
//
// 为什么需要这个对比？
//   很多教程直接讲 PnP 的公式，但工程上单靠闭式解精度不够，
//   单靠迭代解又需要初值 —— 所以真实管线是「两者接力」。
//
// DLT（Direct Linear Transform）回顾：
//   已知 N ≥ 6 对 3D-2D 对应，把投影方程 λx = M[X;1] 用叉乘消掉 λ，
//   得到关于 M 的 12 个元素的线性齐次方程组，SVD 求最小奇异向量即可。
//   详见 README.md 的「闭式解法」一节。
// ============================================================================

#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

#include <Eigen/Dense>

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

// ============================================================================
// 闭式解法：6 点 DLT（线性）
// ----------------------------------------------------------------------------
// 输入：N 个世界系三维点 P、对应的 N 个像素 p、内参 K
// 输出：位姿 (R, t)
//
// 推导要点（对应 README 的公式）：
//   1. 用 K^{-1} 把像素归一化：u' = (u-cx)/fx,  v' = (v-cy)/fy
//   2. 对每对点写两行方程（λ 已被消掉）
//   3. 堆成 2N x 12 的矩阵 D，求 D 的最小右奇异向量 → M 的 12 个元素
//   4. M = s[R|t]，用 det(R)=1 反解尺度 s = cbrt(det(A))
// ============================================================================
Pose3 solvePoseDLT(const std::vector<Point3>& P,
                   const std::vector<Point2>& p,
                   const Cal3_S2& K) {
  const int n = static_cast<int>(P.size());

  // ---- 第 1、2 步：填 D 矩阵（2N 行 x 12 列）----
  Eigen::MatrixXd D = Eigen::MatrixXd::Zero(2 * n, 12);

  for (int i = 0; i < n; ++i) {
    // 归一化像点（这一步把内参 K 消掉了，剩下纯 [R|t]）
    const double u = (p[i].x() - K.px()) / K.fx();
    const double v = (p[i].y() - K.py()) / K.fy();

    const double X = P[i].x(), Y = P[i].y(), Z = P[i].z();

    // 第 1 行： X*m11 + Y*m12 + Z*m13 + m14 - u*(X*m31 + Y*m32 + Z*m33 + m34) = 0
    D(2 * i, 0) = X;   D(2 * i, 1) = Y;   D(2 * i, 2) = Z;   D(2 * i, 3) = 1.0;
    D(2 * i, 8) = -u * X; D(2 * i, 9) = -u * Y;
    D(2 * i, 10) = -u * Z; D(2 * i, 11) = -u;

    // 第 2 行： X*m21 + Y*m22 + Z*m23 + m24 - v*(...) = 0
    D(2 * i + 1, 4) = X;   D(2 * i + 1, 5) = Y;
    D(2 * i + 1, 6) = Z;   D(2 * i + 1, 7) = 1.0;
    D(2 * i + 1, 8) = -v * X; D(2 * i + 1, 9) = -v * Y;
    D(2 * i + 1, 10) = -v * Z; D(2 * i + 1, 11) = -v;
  }

  // ---- 第 3 步：SVD，取最小右奇异向量 ----
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(D, Eigen::ComputeThinV);
  const Eigen::VectorXd m = svd.matrixV().col(11);  // 12 维

  // 还原成 3x4 的 M（行优先，对应 m 的排列 m1|m2|m3）
  Eigen::Matrix<double, 3, 4> M;
  M << m(0), m(1),  m(2),  m(3),
       m(4), m(5),  m(6),  m(7),
       m(8), m(9), m(10), m(11);

  // ---- 第 4 步：从 M 里拆出 R 和 t ----
  //
  // 【重要：坐标系约定】
  //   GTSAM 的 Pose3 表示「相机 -> 世界」的变换，所以投影用的是逆变换：
  //       相机坐标 = R^T (Xw - t)
  //   因此 DLT 解出来的 M 其实是
  //       M = s * [ R^T | -R^T t ]
  //   而不是教科书里常见的 [R | t]。
  //   很多开源实现就是在这里踩坑 —— 忘记转置，结果 R 和 t 全错。
  // --------------------------------------------------------------------------
  Eigen::Matrix3d A = M.leftCols<3>();
  double detA = A.determinant();

  // 若 det < 0，说明整体符号反了，翻转一下
  if (detA < 0.0) {
    M = -M;
    A = M.leftCols<3>();
    detA = -detA;
  }

  const double s = std::cbrt(detA);  // det(sR^T) = s^3 * det(R^T) = s^3

  // A/s ≈ R^T（世界 -> 相机的旋转）
  const Eigen::Matrix3d RtRaw = A / s;
  Eigen::JacobiSVD<Eigen::Matrix3d> svdR(RtRaw,
                                         Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d U = svdR.matrixU();
  const Eigen::Matrix3d V = svdR.matrixV();
  Eigen::Matrix3d Rt = U * V.transpose();

  if (Rt.determinant() < 0.0) {  // 防止出现镜像解
    U.col(2) *= -1.0;
    Rt = U * V.transpose();
  }

  // GTSAM 的 Pose3 需要「相机 -> 世界」的旋转，所以再转置回去
  const Eigen::Matrix3d R = Rt.transpose();

  // 由 b = -s * R^T * t 反解 t：  t = -R * b / s
  const Eigen::Vector3d t = -R * M.col(3) / s;

  return Pose3(Rot3(R), Point3(t));
}

// ============================================================================
int main() {
  std::cout << "============================================================\n";
  std::cout << "  Demo 03: Closed-form DLT  vs  iterative GTSAM (LM)\n";
  std::cout << "============================================================\n\n";

  const Cal3_S2 K(800.0, 800.0, 0.0, 640.0, 480.0);
  const Pose3 truth(Rot3::RzRyRx(0.08, -0.12, 0.25), Point3(0.4, 0.3, 1.8));
  const PinholeCameraCal3_S2 truthCamera(truth, K);

  std::cout << "Ground truth:\n";
  truth.print("  ");
  std::cout << "\n";

  // --------------------------------------------------------------------------
  // 生成 12 个点（DLT 只要 6 个就够，多给一些让结果更稳）
  // --------------------------------------------------------------------------
  constexpr int kNumPoints = 12;
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> lateral(-1.2, 1.2);
  std::uniform_real_distribution<double> depth(2.0, 5.0);
  std::normal_distribution<double> pixelNoise(0.0, 1.0);  // 1 像素噪声

  std::vector<Point3> worldPoints;
  std::vector<Point2> pixels;
  for (int i = 0; i < kNumPoints; ++i) {
    const Point3 inCamera(lateral(rng), lateral(rng), depth(rng));
    const Point3 inWorld = truth.transformFrom(inCamera);
    worldPoints.push_back(inWorld);

    const Point2 perfect = truthCamera.project(inWorld);
    pixels.emplace_back(perfect.x() + pixelNoise(rng),
                        perfect.y() + pixelNoise(rng));
  }

  std::cout << "Using " << kNumPoints << " correspondences with 1.0 px noise.\n\n";

  // ==========================================================================
  // 路线 A：纯闭式 DLT
  // ==========================================================================
  const Pose3 dltPose = solvePoseDLT(worldPoints, pixels, K);

  // ==========================================================================
  // 路线 B：DLT 初值 + GTSAM LM 精化
  // ==========================================================================
  auto pixelNoiseModel = noiseModel::Isotropic::Sigma(2, 1.0);
  NonlinearFactorGraph graph;
  for (int i = 0; i < kNumPoints; ++i) {
    graph.add(PoseOnlyProjectionFactor(pixelNoiseModel, X(1), K,
                                       pixels[i], worldPoints[i]));
  }

  Values initial;
  initial.insert(X(1), dltPose);  // ← 关键：用闭式解当初值

  const Values refined = LevenbergMarquardtOptimizer(graph, initial).optimize();
  const Pose3 refinedPose = refined.at<Pose3>(X(1));

  // ==========================================================================
  // 对比
  // ==========================================================================
  auto report = [&](const std::string& name, const Pose3& est) {
    const Pose3 delta = truth.between(est);
    const double tErr = delta.translation().norm();
    const double rErr = Rot3::Logmap(delta.rotation()).norm() * 180.0 / M_PI;

    // 重投影 RMS（与无噪真值像素比）
    const PinholeCameraCal3_S2 cam(est, K);
    double sq = 0.0;
    for (int i = 0; i < kNumPoints; ++i) {
      const Point2 d = cam.project(worldPoints[i]) - truthCamera.project(worldPoints[i]);
      sq += d.squaredNorm();
    }
    const double rms = std::sqrt(sq / kNumPoints);

    // 为了打印该位姿下的图误差，单独构造一个只含 X(1) 的 Values
    Values single;
    single.insert(X(1), est);

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "[" << name << "]\n";
    std::cout << "  translation error : " << tErr << " m\n";
    std::cout << "  rotation error    : " << rErr << " deg\n";
    std::cout << "  reprojection RMS  : " << rms << " px\n";
    std::cout << "  final graph error : " << graph.error(single) << "\n\n";
  };

  report("A. Pure DLT (closed-form, linear)", dltPose);
  report("B. DLT + GTSAM LM (refined)", refinedPose);

  std::cout << "------------------------------------------------------------\n";
  std::cout << "Conclusion:\n";
  std::cout << "  DLT alone minimises an ALGEBRAIC error (||D*m||), which is not the\n";
  std::cout << "  quantity we actually care about. GTSAM LM minimises the GEOMETRIC\n";
  std::cout << "  reprojection error, so the reprojection RMS drops sharply and the\n";
  std::cout << "  translation error improves as well.\n\n";
  std::cout << "  (Rotation may drift slightly either way: the objective is pixel\n";
  std::cout << "   error, not rotation error, so it is not guaranteed to improve.)\n\n";
  std::cout << "  This is why real pipelines do:  DLT/P3P  ->  LM (Ceres/GTSAM)\n";
  std::cout << "------------------------------------------------------------\n";

  return 0;
}
