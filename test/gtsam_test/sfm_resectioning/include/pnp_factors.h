// ============================================================================
// pnp_factors.h
// ----------------------------------------------------------------------------
// 共享的自定义因子：只把「相机位姿」当作变量，三维点作为常量存在因子内部。
//
// 这就是 PnP / Camera Resectioning 最朴素的因子形式。
// （如果三维点也要被优化 —— 比如 BA —— 就应该用 GTSAM 自带的
//   GenericProjectionFactor<Pose3, Point3, Cal3_S2>，见 04 号 demo。）
// ============================================================================
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/SimpleCamera.h>   // PinholeCameraCal3_S2
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

namespace sfm_demo {

class PoseOnlyProjectionFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
 public:
  PoseOnlyProjectionFactor(const gtsam::SharedNoiseModel& model,
                           gtsam::Key poseKey,
                           const gtsam::Cal3_S2& calib,
                           const gtsam::Point2& measured,
                           const gtsam::Point3& worldPoint)
      : gtsam::NoiseModelFactorN<gtsam::Pose3>(model, poseKey),
        calib_(calib),
        measured_(measured),
        worldPoint_(worldPoint) {}

  // 返回 2 维重投影误差；H 是它对该位姿的 2x6 雅可比
  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              gtsam::Matrix* H = nullptr) const override {
    gtsam::PinholeCameraCal3_S2 camera(pose, calib_);

    if (H) {
      // project2 给出 2x11 雅可比：前 6 列对位姿，后 5 列对内参
      gtsam::Matrix Dcamera(2, 11);
      const gtsam::Point2 predicted =
          camera.project2(worldPoint_, Dcamera, nullptr);
      *H = Dcamera.leftCols(6);
      return gtsam::Vector(predicted - measured_);
    }

    const gtsam::Point2 predicted =
        camera.project2(worldPoint_, nullptr, nullptr);
    return gtsam::Vector(predicted - measured_);
  }

 private:
  gtsam::Cal3_S2 calib_;
  gtsam::Point2 measured_;
  gtsam::Point3 worldPoint_;
};

}  // namespace sfm_demo
