// P1.0 查看器的法兰拖拽。窗口线程处理选取、绘制和力矩执行，
// 后台任务只接收 GTSAM 状态快照，避免求解期间阻塞窗口或读写 mjData。
#pragma once

#include <chrono>
#include <future>
#include <optional>
#include <string>
#include <vector>

#include "p10_sim/station.hpp"

namespace p10 {

class FlangeDrag {
 public:
  explicit FlangeDrag(Station& station);

  // 坐标为帧缓冲像素，原点在左上角。点中黄色法兰标记或可见的 J6 工具
  // 几何才接管左键。拖动在按下时的相机平面内平移目标；按下时的朝向只作为
  // 软参考——只要不碰撞，规划器可以让末端姿态偏离这个朝向去绕开障碍物。
  bool Begin(const mjvScene& scene, const mjvOption& options, int width, int height,
             double x, double y);
  void Move(double x, double y, bool release);
  void Cancel();

  // 在窗口线程中推进经过的 wall_seconds。后台求解或轨迹执行期间，
  // busy() 返回 true，调用方需继续调度 Tick()。
  void Tick(double wall_seconds);
  bool busy() const { return planning_.valid() || path_.has_value() || (target_ && !submitted_); }
  const std::string& status() const { return status_; }
  const std::optional<RejectedSphere>& rejectedSphere() const { return rejected_sphere_; }
  // 规划失败时，优化器实际解出来的候选轨迹（世界系吸盘末端点位），没有则为空。
  const std::optional<std::vector<gtsam::Point3>>& failedPath() const { return failed_path_; }
  // 规划成功、正在执行时的完整路径（世界系吸盘末端点位），没有则为空。
  const std::optional<std::vector<gtsam::Point3>>& plannedPath() const { return planned_path_; }

  // 在主场景渲染之后绘制实际法兰和目标，标记在 CAD 遮挡下依然可见。
  void Draw(const mjvScene& scene, mjrRect viewport) const;

 private:
  Station& station_;
  std::shared_ptr<const coll::SdfField> planned_field_;
  int tool_body_;
  bool dragging_ = false;
  bool moved_ = false;
  bool discard_plan_ = false;
  bool failed_ = false;
  std::optional<RejectedSphere> rejected_sphere_;
  std::optional<std::vector<gtsam::Point3>> failed_path_;
  std::optional<std::vector<gtsam::Point3>> planned_path_;
  double mouse_x_ = 0, mouse_y_ = 0, meters_per_pixel_ = 0;
  // 拖拽去抖：鼠标停稳后累计的秒数。每次 Move 更新目标时清零；只有停稳
  // 超过 kDragSettleSeconds 才发起规划，避免连续拖动时把每帧位移都排进
  // 一轮几秒的求解（绕行实验时尤其明显）。
  double settle_ = 0;
  gtsam::Vector3 right_, up_;
  gtsam::Pose3 origin_;
  std::optional<gtsam::Pose3> target_, submitted_;
  std::optional<JointTrajectory> path_;
  double path_start_ = 0, elapsed_ = 0;
  // 规划发起时刻，用于在控制台报告单次规划耗时（诊断拖拽卡顿用）。
  std::chrono::steady_clock::time_point plan_started_;
  std::string status_ = "GPMP2 ready";
  std::future<JointTrajectory> planning_;
};

}  // namespace p10
