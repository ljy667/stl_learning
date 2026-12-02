// ============================================================================
// 01_resectioning_basic.cpp
// ----------------------------------------------------------------------------
// 目的：1:1 复刻 GTSAM 官方 "Camera Resectioning Example"
//       https://borglab.github.io/gtsam/cameraresectioning/
//
// 这个例子做的事，就是 SfM 里的 PnP（Perspective-n-Point）：
//   已知：4 个三维点（世界系）+ 它们在照片上的 4 个像素坐标
//   未知：相机的位姿 (R, t)，6 个自由度
//
// 本文件刻意使用「自定义因子」，目的是让你看清一个因子内部到底做了什么：
//   evaluateError() 返回的就是「重投影误差」，H 就是「雅可比」。
//
// 编译后运行，输出应与官网一致：t = (0, 0, 2)，R = diag(1, -1, -1)
// ============================================================================

#include <iostream>
#include <iomanip>

// --- GTSAM 几何模块 ---
#include <gtsam/geometry/Cal3_S2.h>        // 内参：fx, fy, skew, cx, cy
#include <gtsam/geometry/Point2.h>         // 二维像素
#include <gtsam/geometry/Point3.h>         // 三维点
#include <gtsam/geometry/Pose3.h>          // 位姿 (R, t)
#include <gtsam/geometry/Rot3.h>           // 旋转
#include <gtsam/geometry/SimpleCamera.h>   // PinholeCameraCal3_S2 别名在此

// --- GTSAM 非线性优化模块 ---
#include <gtsam/nonlinear/NonlinearFactorGraph.h>        // 因子图
#include <gtsam/nonlinear/NoiseModelFactorN.h>           // 自定义因子基类
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h> // LM 优化器
#include <gtsam/nonlinear/Values.h>                      // 变量容器

// --- 其他 ---
#include <gtsam/inference/Symbol.h>   // symbol_shorthand::X
#include <gtsam/linear/NoiseModel.h>  // 噪声模型
#include <gtsam/base/Matrix.h>        // Matrix26 等固定尺寸矩阵别名

using namespace gtsam;
using symbol_shorthand::X;  // X(1) 表示"第 1 号相机位姿"这个变量

// ============================================================================
// 自定义因子：一个三维点 + 一个像素观测 = 一个因子
// ----------------------------------------------------------------------------
// 继承 NoiseModelFactorN<Pose3> 表示：这个因子只连接 1 个 Pose3 变量。
// 如果连接「位姿 + 三维点」，就写 NoiseModelFactorN<Pose3, Point3>。
// ============================================================================
class ResectioningFactor : public NoiseModelFactorN<Pose3> {
 public:
  ResectioningFactor(const SharedNoiseModel& model,  // 噪声模型
                     Key poseKey,                    // 位姿变量的 key
                     const Cal3_S2& calib,           // 相机内参
                     const Point2& measured,         // 观测到的像素坐标
                     const Point3& worldPoint)       // 该像素对应的三维点
      : NoiseModelFactorN<Pose3>(model, poseKey),
        calib_(calib),
        measured_(measured),
        worldPoint_(worldPoint) {}

  // --------------------------------------------------------------------------
  // 核心：误差函数
  // --------------------------------------------------------------------------
  // 输入：pose —— 优化器当前猜测的位姿
  // 输出：2 维残差向量 = 「投影出来的像素」 - 「实际观测到的像素」
  //      这就是重投影误差（reprojection error）
  //
  // H（可选）：如果优化器需要雅可比，就把 ∂误差/∂位姿 写进去（2x6 矩阵）
  // --------------------------------------------------------------------------
  Vector evaluateError(const Pose3& pose, Matrix* H = nullptr) const override {
    // 用当前位姿 + 内参，构造一个针孔相机
    PinholeCameraCal3_S2 camera(pose, calib_);

    if (H) {
      // 优化器需要雅可比。
      // 注意：PinholeCamera 的 project2 给出的雅可比是 2x11
      //   —— 前 6 列对位姿求导，后 5 列对内参求导（fx,fy,s,cx,cy）。
      // 我们的因子只把位姿当变量，内参是常量，所以只取前 6 列。
      Matrix Dcamera(2, 11);
      Point2 predicted = camera.project2(worldPoint_, Dcamera, nullptr);
      *H = Dcamera.leftCols(6);  // 2x6：∂(像素)/∂(位姿)
      return Vector(predicted - measured_);
    }

    // 优化器只要误差值：不算雅可比，省时间
    Point2 predicted = camera.project2(worldPoint_, nullptr, nullptr);
    return Vector(predicted - measured_);
  }

 private:
  Cal3_S2 calib_;       // 内参副本
  Point2 measured_;     // 观测值 z
  Point3 worldPoint_;   // 三维点 X
};

// ============================================================================
// 辅助函数：把「位姿 + 内参」折成一个 3x4 投影矩阵 M
// ----------------------------------------------------------------------------
// 这就是本文件里 M 的全部来历 —— 它只有四步：
//
//   ① GTSAM 的 Pose3 表示「相机 -> 世界」：
//          Xw = R * Xc + t
//
//   ② 投影需要的是反方向「世界 -> 相机」，所以要求逆：
//          Xc = R^T * (Xw - t) = R^T * Xw - R^T * t
//
//   ③ 写成齐次矩阵，这就是 T.inverse()：
//          T^-1 = [ R^T   -R^T*t ]
//                 [  0       1   ]
//      取前三行，得到 3x4 的 [ R^T | -R^T*t ]
//
//   ④ 左乘内参 K，把归一化坐标变成像素坐标：
//          M = K * [ R^T | -R^T*t ]
//
//   于是投影关系就变成最简形式：   λ * x = M * X~
//
// 【最重要的一点】
//   M 在这里是「算出来的」，不是「解出来的」。
//   它不是一个待优化的变量，而是一个由 pose 决定的 3x4 常量矩阵；
//   每次 evaluateError() 被调用时，GTSAM 内部用当前 pose 现算一遍，
//   算完就丢，从不保存。这就是为什么本文件里看不到 D 矩阵和 SVD ——
//   真正「解 M」的代码在 03_pnp_dlt_vs_gtsam.cpp 里。
// ============================================================================
Matrix34 projectionMatrix(const Pose3& T, const Cal3_S2& K) {
  // T.inverse().matrix() 是 4x4： [ R^T | -R^T*t ; 0 0 0 1 ]
  const Matrix4 T_inv = T.inverse().matrix();
  // 取前 3 行 -> 3x4 的 [ R^T | -R^T*t ]
  const Matrix34 Rt = T_inv.topRows<3>();
  // 左乘内参 -> 像素空间的 M
  return K.K() * Rt;
}

// ============================================================================
int main() {
  std::cout << "============================================================\n";
  std::cout << "  Demo 01: Camera Resectioning (PnP) - GTSAM official example\n";
  std::cout << "============================================================\n\n";

  // --------------------------------------------------------------------------
  // 第 0 步：相机内参
  // --------------------------------------------------------------------------
  // Cal3_S2(fx, fy, skew, cx, cy)
  //   fx = fy = 1    → 焦距归一化（等价于用归一化像平面）
  //   cx = cy = 50   → 主点在图像中心（图像 100x100）
  // --------------------------------------------------------------------------
  Cal3_S2 calibration(1.0, 1.0, 0.0, 50.0, 50.0);
  std::cout << "Intrinsics: fx=" << calibration.fx() << " fy=" << calibration.fy()
            << " cx=" << calibration.px() << " cy=" << calibration.py() << "\n\n";

  // --------------------------------------------------------------------------
  // 第 1 步：创建空的因子图
  // --------------------------------------------------------------------------
  NonlinearFactorGraph graph;

  // 噪声模型：像素观测的标准差设为 0.5 像素
  // Diagonal 表示 x、y 两个方向的噪声独立且可以不同
  auto measurementNoise = noiseModel::Diagonal::Sigmas(Vector2(0.5, 0.5));

  // --------------------------------------------------------------------------
  // 第 2 步：往图里加因子（每个 3D-2D 对应 = 一个因子）
  // --------------------------------------------------------------------------
  // 4 个已知三维点（都在 z=0 平面上，构成一个 20x20 的正方形）
  const Point3 P1(10.0, 10.0, 0.0);
  const Point3 P2(-10.0, 10.0, 0.0);
  const Point3 P3(-10.0, -10.0, 0.0);
  const Point3 P4(10.0, -10.0, 0.0);

  // ✳为了优化变量X(1) , 构造了这个因子图，相当于状态X(1)连接了4个ResectioningFactor类型因子 

  // 对应的 4 个像素观测（由真值位姿投影得到，无噪声）
  graph.add(ResectioningFactor(measurementNoise, X(1), calibration,
                               Point2(55.0, 45.0), P1));
  graph.add(ResectioningFactor(measurementNoise, X(1), calibration,
                               Point2(45.0, 45.0), P2));
  graph.add(ResectioningFactor(measurementNoise, X(1), calibration,
                               Point2(45.0, 55.0), P3));
  graph.add(ResectioningFactor(measurementNoise, X(1), calibration,
                               Point2(55.0, 55.0), P4));

  std::cout << "Graph has " << graph.size() << " factors.\n";
  std::cout << "Each factor gives 2 equations -> total "
            << 2 * graph.size() << " equations for 6 unknowns.\n";
  std::cout << "2N >= 6  =>  N >= 3, so 4 points is enough.\n\n";

  // --------------------------------------------------------------------------
  // 第 3 步：给初值
  // --------------------------------------------------------------------------
  // 注意：LM 是「局部」优化，必须有初值，而且不能离真值太远。
  // 这里旋转已经给对了（绕 x 轴 180 度），只是平移猜成 (0,0,1)，
  // 真值是 (0,0,2) —— 优化器只需把平移往后退 1 个单位。
  // --------------------------------------------------------------------------
  Values initial;
  Matrix3 Rinit;
  Rinit << 1, 0, 0,
           0, -1, 0,
           0, 0, -1;  // 等价于 Rot3::Rx(M_PI)
  initial.insert(X(1), Pose3(Rot3(Rinit), Point3(0.0, 0.0, 1.0)));

  std::cout << "Initial guess:\n";
  initial.at<Pose3>(X(1)).print("  ");
  std::cout << "  initial graph error = " << std::setprecision(6)
            << graph.error(initial) << "\n\n";

  // --------------------------------------------------------------------------
  // 第 4 步：用 Levenberg-Marquardt 优化
  // --------------------------------------------------------------------------
  // LM = 高斯牛顿 + 阻尼。残差大时像梯度下降，残差小时像高斯牛顿。
  // --------------------------------------------------------------------------
  LevenbergMarquardtOptimizer optimizer(graph, initial);
  Values result = optimizer.optimize();

  // --------------------------------------------------------------------------
  // 第 5 步：输出结果
  // --------------------------------------------------------------------------
  std::cout << "Optimized result:\n";
  result.at<Pose3>(X(1)).print("  ");
  std::cout << "  final graph error = " << graph.error(result) << "\n\n";

  // 与真值比较
  const Pose3 truth(Rot3(Rinit), Point3(0.0, 0.0, 2.0));
  std::cout << " truth: \n"  << "\n" ;

  const Pose3 est = result.at<Pose3>(X(1));
  std::cout <<" est: \n" <<est<<"\n" ;

  const Pose3 delta = truth.between(est);  // 真值 -> 估计 的相对变换

  std::cout << "Ground truth: R = diag(1,-1,-1), t = (0, 0, 2)\n";
  std::cout << "Translation error = " << delta.translation().norm() << "\n";
  std::cout << "Rotation error    = " << Rot3::Logmap(delta.rotation()).norm()
            << " rad\n\n";

  // --------------------------------------------------------------------------
  // 第 6 步：M 到底是怎么来的？（M 不是变量，是现算的）
  // --------------------------------------------------------------------------
  // 本文件从头到尾没有 M 这个变量。M 在每次 evaluateError() 里被临时算出来：
  //
  //     M = K * (T^-1).topRows(3) = K * [ R^T | -R^T*t ]
  //
  // 下面把三个位姿（初值 / 优化后 / 真值）各自的 M 打出来对比，
  // 你会看到：位姿一变，M 就变；M 一变，投影点就动 —— 残差就是这么产生的。
  // --------------------------------------------------------------------------
  std::cout << "------------------------------------------------------------\n";
  std::cout << "Step 6: where does M come from?\n";
  std::cout << "------------------------------------------------------------\n";
  std::cout << "M is NOT a variable here. It is rebuilt from the current pose\n";
  std::cout << "inside every evaluateError() call:\n\n";
  std::cout << "    M = K * (T^-1).topRows(3) = K * [ R^T | -R^T*t ]\n\n";

  const Pose3 poseInit = initial.at<Pose3>(X(1));
  const Matrix34 M_init = projectionMatrix(poseInit, calibration);
  const Matrix34 M_opt = projectionMatrix(est, calibration);
  const Matrix34 M_true = projectionMatrix(truth, calibration);

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "M at the INITIAL pose  (t = 0,0,1):\n" << M_init << "\n\n";
  std::cout << "M at the OPTIMIZED pose(t = 0,0,2):\n" << M_opt << "\n\n";
  std::cout << "M at the GROUND TRUTH  (t = 0,0,2):\n" << M_true << "\n\n";

  // ---- 验证：用 M 投一个点，看看是不是等于代码里写死的那个观测 ----
  // 齐次坐标 X~ = (X, Y, Z, 1)，投影 = M * X~，再除以第三分量
  const Vector4 P1h(10.0, 10.0, 0.0, 1.0);

  auto projectWithM = [](const Matrix34& M, const Vector4& Xh) {
    const Vector3 h = M * Xh;  // 齐次像素坐标 (λu, λv, λ)
    return Point2(h(0) / h(2), h(1) / h(2));
  };

  const Point2 uvInit = projectWithM(M_init, P1h);
  const Point2 uvTrue = projectWithM(M_true, P1h);

  std::cout << "Project P1 = (10,10,0) through each M:\n";
  std::cout << "  with M(initial) -> (" << uvInit.x() << ", " << uvInit.y()
            << ")   residual vs (55,45) = (" << uvInit.x() - 55.0 << ", "
            << uvInit.y() - 45.0 << ")\n";
  std::cout << "  with M(truth)   -> (" << uvTrue.x() << ", " << uvTrue.y()
            << ")   residual = (0, 0)\n\n";

  // ---- 再拆一层：把 K 去掉，剩下的就是 [R^T | -R^T*t] ----
  // 这正是 DLT 解出来的那个 M（差一个尺度 s）。
  // 03 号 demo 里 M = s*[R^T | -R^T*t]，所以 M/s 应该等于下面这个矩阵。
  const Matrix34 M_trueNorm = calibration.K().inverse() * M_true;
  std::cout << "Strip K away:  K^-1 * M(truth) = [ R^T | -R^T*t ]\n";
  std::cout << M_trueNorm << "\n\n";
  std::cout << "This is exactly what DLT recovers (up to a scale s) in demo 03.\n";
  std::cout << "Note the two conventions:\n";
  std::cout << "  demo 01 M = K * [R^T | -R^T*t]   (pixel space, contains K)\n";
  std::cout << "  demo 03 M = s * [R^T | -R^T*t]   (normalised, K removed)\n\n";

  std::cout << "------------------------------------------------------------\n";
  std::cout << "Key takeaway:\n";
  std::cout << "  A factor's evaluateError() returns the REPROJECTION ERROR,\n";
  std::cout << "  and its H is the JACOBIAN of that error w.r.t. the pose.\n";
  std::cout << "  LM iteratively drives the total error to ~0.\n";
  std::cout << "------------------------------------------------------------\n";

  return 0;
}
