// ============================================================================
// 04_two_view_ba.cpp
// ----------------------------------------------------------------------------
// 目的：把 PnP 放回 SfM 的完整链条里，看「三角化 + BA」是怎么做的。
//
// 同时演示一个重要的统一视角：
//
//   在因子图里，resectioning / triangulation / BA 是同一张图，只是
//   「哪些变量自由、哪些被钉死」不同：
//
//     任务                    自由变量        固定的量
//     ----------------------  --------------  --------------
//     Resectioning (PnP)      相机位姿        三维点
//     Triangulation           三维点          相机位姿
//     Bundle Adjustment       位姿 + 三维点   无
//
//   GTSAM 里「钉死某个变量」的标准做法不是删掉它，而是给它加一个
//   极紧的先验因子（sigma -> 0）。变量还在，但被死死按住不动。
//
// 本 demo 的流程：
//   1. 合成一个场景：2 台相机 + 40 个三维点，加 0.5px 噪声
//   2. 用「闭式三角化」求出三维点初值（用真值位姿 + 噪声观测）
//   3. 建立完整的 BA 图（位姿和点都是变量），只对 X(1) 加紧先验固定基准
//   4. LM 优化
//   5. 对比优化前后的位姿误差和点云误差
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
#include <gtsam/geometry/SimpleCamera.h>   // PinholeCameraCal3_S2
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/ProjectionFactor.h>  // GenericProjectionFactor

using namespace gtsam;
using symbol_shorthand::L;  // L(i) = 第 i 个三维点
using symbol_shorthand::X;  // X(j) = 第 j 台相机位姿

// ============================================================================
// 闭式三角化（线性 DLT 版）
// ----------------------------------------------------------------------------
// 原理：每个观测给出两条方程，把两条视线交出来。
//   投影矩阵 P = K[R|t]
//   对观测 (u,v)：  u * P3 - P1 = 0
//                   v * P3 - P2 = 0
//   两台相机共 4 行 → 4x4 齐次方程组 → SVD 最小奇异向量 = 齐次三维点
// ============================================================================
Point3 triangulate(const Pose3& T1, const Pose3& T2,
                   const Point2& x1, const Point2& x2,
                   const Cal3_S2& K) {
  const Eigen::Matrix3d KR = K.K();

  // 【坐标系约定】GTSAM 的 Pose3 是「相机 -> 世界」，投影用逆变换：
  //     相机坐标 = R^T (Xw - t)   =>   P = K [R^T | -R^T t]
  // 如果直接写 K[R|t]，三角化出来的点会整体跑到错误的位置。
  const Eigen::Matrix3d Rt1 = T1.rotation().matrix().transpose();
  const Eigen::Matrix3d Rt2 = T2.rotation().matrix().transpose();

  std::cout <<"rt1 = \n" <<Rt1<< "\n";
  std::cout <<"rt2 = \n" <<Rt2<< "\n";
  
  Eigen::Matrix<double, 3, 4> P1, P2;
  P1.leftCols<3>() = KR * Rt1;
  P1.col(3) = -KR * Rt1 * T1.translation();
  P2.leftCols<3>() = KR * Rt2;
  P2.col(3) = -KR * Rt2 * T2.translation();

  Eigen::Matrix4d A;
  A.row(0) = x1.x() * P1.row(2) - P1.row(0);
  A.row(1) = x1.y() * P1.row(2) - P1.row(1);
  A.row(2) = x2.x() * P2.row(2) - P2.row(0);
  A.row(3) = x2.y() * P2.row(2) - P2.row(1);

  Eigen::JacobiSVD<Eigen::Matrix4d> svd(A, Eigen::ComputeFullV);
  const Eigen::Vector4d h = svd.matrixV().col(3);  // 齐次坐标 (X,Y,Z,W)
  std::cout << "h: \n" << h.transpose()<< "\n\n";
  return Point3(h.head<3>() / h(3));
}

// ============================================================================
int main() {
  std::cout << "============================================================\n";
  std::cout << "  Demo 04: Two-view SfM  ->  Triangulation  ->  Bundle Adjustment\n";
  std::cout << "============================================================\n\n";

  const Cal3_S2 K(600.0, 600.0, 0.0, 320.0, 240.0);

  // --------------------------------------------------------------------------
  // 第 1 步：合成场景
  // --------------------------------------------------------------------------
  // 约定：世界系 = 第 1 台相机的坐标系（这也是 SfM 的标准做法）
  // --------------------------------------------------------------------------
  const Pose3 pose1Truth = Pose3();  // 单位位姿
  const Pose3 pose2Truth(Rot3::RzRyRx(0.05, -0.08, 0.15),
                         Point3(1.0, 0.10, 0.20));

  std::cout << "Camera 1 truth: identity\n";
  std::cout << "Camera 2 truth:\n";
  pose2Truth.print("  ");
  std::cout << "\n";

  constexpr int kNumPoints = 40;
  std::mt19937 rng(99);
  std::uniform_real_distribution<double> lateral(-1.5, 1.5);   // lateral：double 均匀分布，取值区间 [-1.5, 1.5)                                                     
  std::uniform_real_distribution<double> depth(3.0, 8.0);    // depth：double 均匀分布，取值区间 [3.0, 8.0)
  std::normal_distribution<double> pixelNoise(0.0, 0.5);  // 0.5 px

  std::vector<Point3> pointsTruth;
  std::vector<Point2> obs1, obs2;

  const PinholeCameraCal3_S2 cam1Truth(pose1Truth, K);
  const PinholeCameraCal3_S2 cam2Truth(pose2Truth, K);

  for (int i = 0; i < kNumPoints; ++i) {
    // 在相机 1 坐标系里撒点，保证在相机 1 正前方
    const Point3 inCam1(lateral(rng), lateral(rng), depth(rng));
    const Point3 inWorld = pose1Truth.transformFrom(inCam1);
    pointsTruth.push_back(inWorld);

    const Point2 p1 = cam1Truth.project(inWorld);
    const Point2 p2 = cam2Truth.project(inWorld);
    obs1.emplace_back(p1.x() + pixelNoise(rng), p1.y() + pixelNoise(rng));  //加入噪声
    obs2.emplace_back(p2.x() + pixelNoise(rng), p2.y() + pixelNoise(rng));
  }

  std::cout << "Generated " << kNumPoints << " points, 2 views each, 0.5 px noise.\n\n";

  // --------------------------------------------------------------------------
  // 第 2 步：三角化 —— 用「真值位姿」看三角化本身能有多准
  // --------------------------------------------------------------------------
  // 这一步是为了说明：只要位姿是对的，三角化出来的点就很准（毫米级）。
  // 三角化对位姿误差极其敏感 —— 位姿差一点，点就会差很多。
  // --------------------------------------------------------------------------
  std::vector<Point3> pointsTriangulated;
  pointsTriangulated.reserve(kNumPoints);
  for (int i = 0; i < kNumPoints; ++i) {
    pointsTriangulated.push_back(
        triangulate(pose1Truth, pose2Truth, obs1[i], obs2[i], K));
  }

  auto pointRmsOf = [&](const std::vector<Point3>& pts) {
    double sq = 0.0;
    for (int i = 0; i < kNumPoints; ++i) {            //RMS标准定义
      sq += (pts[i] - pointsTruth[i]).squaredNorm();  //每个点误差平方，对平方求和，除以点数为均方，再开方
    }
    return std::sqrt(sq / kNumPoints);
  };

  std::cout << std::fixed << std::setprecision(4);
  std::cout << "Triangulation with TRUE poses -> point RMS = "
            << pointRmsOf(pointsTriangulated) << " m\n\n";

  // --------------------------------------------------------------------------
  // 第 3 步：构造「不完美」的初值 —— 模拟真实 SfM 的现状   
  // --------------------------------------------------------------------------
  // 真实管线里，位姿和点都是估出来的，都带误差：
  //   位姿：来自两视图分解 / PnP，通常有几十厘米、几度的误差
  //   点  ：来自三角化，误差会更大
  // 这里直接在真值上叠加扰动来模拟。
  // --------------------------------------------------------------------------
  const Pose3 pose2Init =             //右乘一套变换矩阵
      pose2Truth.compose(Pose3(Rot3::RzRyRx(0.03, 0.02, -0.04),
                               Point3(0.10, -0.06, 0.08)));  
  std::normal_distribution<double> pointNoise(0.0, 0.15);  // 15 cm
  std::vector<Point3> pointsInit;
  pointsInit.reserve(kNumPoints);  
  for (int i = 0; i < kNumPoints; ++i) {
    pointsInit.emplace_back(pointsTruth[i].x() + pointNoise(rng),
                            pointsTruth[i].y() + pointNoise(rng),
                            pointsTruth[i].z() + pointNoise(rng));
  }

  std::cout << "Initial (perturbed) state:\n";
  std::cout << "  camera-2 pose  : offset by 0.10 m / 0.03 rad\n";
  std::cout << "  point cloud    : RMS = " << pointRmsOf(pointsInit)
            << " m\n\n";

  // --------------------------------------------------------------------------
  // 第 3 步：建 BA 图
  // --------------------------------------------------------------------------
  // 注意这里用的是 GTSAM 自带的 GenericProjectionFactor，
  // 它同时连接「位姿」和「三维点」两个变量 —— 这才是 BA 需要的因子。
  // --------------------------------------------------------------------------
  NonlinearFactorGraph graph;
  auto pixelNoiseModel = noiseModel::Isotropic::Sigma(2, 0.5);
  auto Kptr = std::make_shared<Cal3_S2>(K);

  for (int i = 0; i < kNumPoints; ++i) {
    // 相机 1 的观测
    graph.add(GenericProjectionFactor<Pose3, Point3, Cal3_S2>(
        obs1[i], pixelNoiseModel, X(1), L(i), Kptr));
    // 相机 2 的观测
    graph.add(GenericProjectionFactor<Pose3, Point3, Cal3_S2>(
        obs2[i], pixelNoiseModel, X(2), L(i), Kptr));
  }

  // --------------------------------------------------------------------------
  // Gauge freedom（规范自由度）
  // --------------------------------------------------------------------------
  // 如果所有位姿和点都自由，整个重建可以整体平移/旋转而不改变任何观测，
  // 也就是说解不唯一（Hessian 奇异）。必须钉住一个基准。
  // 做法：给 X(1) 加一个极紧的先验（sigma = 1e-6），强制它 = 单位位姿。
  // --------------------------------------------------------------------------
  graph.add(PriorFactor<Pose3>(X(1), Pose3(),
                               noiseModel::Isotropic::Sigma(6, 1e-6)));

  std::cout << "BA graph: " << graph.size() << " factors, "
            << (2 + kNumPoints) << " variables (2 poses + "
            << kNumPoints << " points).\n\n";

  // --------------------------------------------------------------------------
  // 第 5 步：给初值
  // --------------------------------------------------------------------------
  // 相机 1 = 基准（单位位姿）
  // 相机 2 = 上面那个粗估位姿
  // 三维点 = 用粗估位姿三角化出来的结果
  // --------------------------------------------------------------------------
  Values initial;
  initial.insert(X(1), pose1Truth);
  initial.insert(X(2), pose2Init);
  for (int i = 0; i < kNumPoints; ++i) {
    initial.insert(L(i), pointsInit[i]);
  }

  std::cout << std::fixed << std::setprecision(6);
  std::cout << "Initial graph error = " << graph.error(initial) << "\n\n";

  // --------------------------------------------------------------------------
  // 第 6 步：优化
  // --------------------------------------------------------------------------
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();

  std::cout << "Final graph error   = " << graph.error(result) << "\n\n";

  // --------------------------------------------------------------------------
  // 第 7 步：对比优化前后
  // --------------------------------------------------------------------------
  auto poseError = [](const Pose3& truth, const Pose3& est) {
    const Pose3 d = truth.between(est);  //真值到估计的相对变换

    std::cout <<  "真值到估计的相对变换\n" << est << "\n" ;
    std::cout <<"变换位置度量\n" << d.translation().norm() << "\n" ;
    return std::make_pair(d.translation().norm(),
                          Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI);
  };

  auto pointRms = [&](const Values& v) {
    double sq = 0.0;
    for (int i = 0; i < kNumPoints; ++i) {
      sq += (v.at<Point3>(L(i)) - pointsTruth[i]).squaredNorm();
    }
    return std::sqrt(sq / kNumPoints);
  };

  const auto before = poseError(pose2Truth, pose2Init);
  const auto after = poseError(pose2Truth, result.at<Pose3>(X(2)));
  //std::setw(12)  作用：设置下一次输出的字段宽度为 12 个字符
  std::cout << "-------------------------------------------------------------------\n";
  std::cout << "                       before BA        after BA\n";
  std::cout << "-------------------------------------------------------------------\n";
  std::cout << " Camera-2 trans err   " << std::setw(12) << before.first
            << " m   " << std::setw(12) << after.first << " m\n";
  std::cout << " Camera-2 rot err     " << std::setw(12) << before.second
            << " deg " << std::setw(12) << after.second << " deg\n";
  std::cout << " Point cloud RMS      " << std::setw(12) << pointRms(initial)
            << " m   " << std::setw(12) << pointRms(result) << " m\n";
  std::cout << "-------------------------------------------------------------------\n\n";

  std::cout << "Note: BOTH the camera pose and the point cloud improve.\n";
  std::cout << "  BA does not treat them separately -- it moves the pose and the\n";
  std::cout << "  points together so that ALL reprojection errors shrink at once.\n";
  std::cout << "  That joint adjustment is what makes BA better than\n";
  std::cout << "  'alternate between PnP and triangulation'.\n\n";

  std::cout << "------------------------------------------------------------\n";
  std::cout << "Unified view (the key idea):\n";
  std::cout << "  Same graph, different free sets:\n";
  std::cout << "    fix poses  + free points -> triangulation\n";
  std::cout << "    fix points + free pose   -> resectioning (PnP)\n";
  std::cout << "    free both                -> bundle adjustment\n";
  std::cout << "  'Fixing' = adding a tight prior, not deleting the variable.\n";
  std::cout << "------------------------------------------------------------\n";

  return 0;
}
