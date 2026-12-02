#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Symbol.h>

#include <iostream>
#include <iomanip>

using namespace gtsam;
using symbol_shorthand::X;

int main() {
  Values initial;
  Matrix3 Rinit;
  Rinit << 1,  0,  0,
           0, -1,  0,
           0,  0, -1;                 // = Rot3::Rx(M_PI)

  initial.insert(X(1), Pose3(Rot3(Rinit), Point3(0.0, 0.0, 1.0)));

  // ---- 1. Eigen 矩阵：直接 << ----
  std::cout << "Rinit =\n" << Rinit << "\n\n";
  // ---- 2. 从 Values 取出 Pose3 ----
  const Pose3& T = initial.at<Pose3>(X(1));
  std::cout << "T =\n" << T << "\n";          // GTSAM 格式化输出
  // ---- 3. 取出里面的 Eigen 量 ----
  Matrix3 R = T.rotation().matrix();          // Rot3 -> Matrix3

  Vector3 t = T.translation();                // Point3 -> Vector3
  Matrix4 H = T.matrix();                     // 4x4 齐次矩阵

  std::cout << "R =\n" << R << "\n";
  std::cout << "t = " << t.transpose() << "\n";   // 行向量才好读
  std::cout << "H =\n" << H << "\n";

  // ---- 4. 打印整个 Values ----
  initial.print("initial");
}