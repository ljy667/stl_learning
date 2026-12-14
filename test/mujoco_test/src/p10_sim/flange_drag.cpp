#include "p10_sim/flange_drag.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "end_effector_drag.hpp"

namespace p10 {
namespace {

struct Projection {
  double x, y, meters_per_pixel;
  gtsam::Vector3 right, up;
};

// 用实际绘制的单目视锥投影世界点。拾取和屏幕标记共用这套变换。
std::optional<Projection> Project(const mjvScene& scene, int w, int h, const gtsam::Point3& p) {
  if (w <= 0 || h <= 0) return {};
  const auto cam = mjv_averageCamera(scene.camera, scene.camera + 1);
  const gtsam::Vector3 eye(cam.pos[0], cam.pos[1], cam.pos[2]);
  const gtsam::Vector3 forward(cam.forward[0], cam.forward[1], cam.forward[2]);
  const gtsam::Vector3 up(cam.up[0], cam.up[1], cam.up[2]);
  const gtsam::Vector3 right = forward.cross(up).normalized();
  const auto rel = p - eye;
  const double depth = rel.dot(forward);
  if (depth <= cam.frustum_near || depth >= cam.frustum_far || cam.frustum_near <= 0) return {};
  const double scale = cam.orthographic ? 1.0 : depth / cam.frustum_near;
  const double mpp = scale * (cam.frustum_top - cam.frustum_bottom) / h;
  if (!(mpp > 0)) return {};
  return Projection{0.5 * w + (rel.dot(right) - scale * cam.frustum_center) / mpp,
                    (scale * cam.frustum_top - rel.dot(up)) / mpp, mpp, right, up};
}

constexpr int kHandleRadius = 12;  // 帧缓冲像素。

}  // namespace

FlangeDrag::FlangeDrag(Station& station) : station_(station) {
  const auto* m = station_.model();
  const int site = mj_name2id(m, mjOBJ_SITE, "p10_flange_center");
  tool_body_ = m->site_bodyid[site];  // Station 构造时已验证此 site。
}

bool FlangeDrag::Begin(const mjvScene& scene, const mjvOption& options, int w, int h,
                       double x, double y) {
  if (x < 0 || y < 0 || x >= w || y >= h) return false;
  const auto tip = station_.ReadTipPose();
  auto plane = Project(scene, w, h, tip.translation());
  if (!plane) return false;
  if (std::hypot(x - plane->x, y - plane->y) > kHandleRadius + 2) {
    mjtNum hit[3];
    // 工作区的 MuJoCo 4.0 DLL 在未命中时也会写入这些输出 ID。
    int geom, flex, skin;
    const int body = mjv_select(station_.model(), station_.data(), &options,
        static_cast<double>(w) / h, x / w, 1.0 - y / h, &scene, hit, &geom, &flex, &skin);
    if (body != tool_body_) return false;
    plane = Project(scene, w, h, gtsam::Point3(hit[0], hit[1], hit[2]));
    if (!plane) return false;
  }
  // 切换手势时忽略上次尚未返回的解。已开始执行的短段继续至静止端点，
  // 下一次规划会从该时刻的实际关节反馈启动。
  discard_plan_ = planning_.valid();
  target_.reset();
  submitted_.reset();
  failed_ = moved_ = false;
  rejected_sphere_.reset();
  failed_path_.reset();
  planned_path_.reset();
  dragging_ = true;
  origin_ = tip;
  mouse_x_ = x;
  mouse_y_ = y;
  meters_per_pixel_ = plane->meters_per_pixel;
  right_ = plane->right;
  up_ = plane->up;
  status_ = "Drag to move the tool tip";
  return true;
}

void FlangeDrag::Move(double x, double y, bool release) {
  if (!dragging_) return;
  const double dx = x - mouse_x_, dy = y - mouse_y_;
  if (moved_ || std::hypot(dx, dy) >= 1.0) {
    moved_ = true;
    const auto delta = drag::pixelDeltaToWorld(right_.data(), up_.data(), meters_per_pixel_, dx, dy);
    // origin_.rotation() 只是朝向的软参考（ToPose 的 free_orientation=true），
    // 规划器可以为了避障让末端实际姿态偏离它。
    target_.emplace(origin_.rotation(), origin_.translation() + delta);
    settle_ = 0;  // 目标变了，去抖计时重新开始
  }
  if (release) {
    dragging_ = false;
    if (!moved_) status_ = "GPMP2 ready";
  }
}

void FlangeDrag::Cancel() {
  dragging_ = false;
  target_.reset();
  submitted_.reset();
  // 路径失效后空闲物理步仍可能为货箱推进，先撤销上个轨迹采样的速度指令。
  if (path_) station_.controls().controller(kArmDevice).Hold();
  path_.reset();
  discard_plan_ = planning_.valid();
  failed_ = false;
  rejected_sphere_.reset();
  failed_path_.reset();
  planned_path_.reset();
  status_ = "GPMP2 ready";
}

/* 这是机器人法兰拖拽的Tick 周期回调，基于 GPMP2 做实时位姿运动规划 + MuJoCo 仿真跟踪：
  先判断是否有新目标点（鼠标拖拽目标，1e-6 阈值判等）；
  非阻塞检查异步规划任务planning_是否完成：
  成功：满足条件则存入轨迹path_，进入跟踪；
  异常：标记规划失败，打印报错；
  存在有效轨迹path_时，按 2ms 控制周期步进 MuJoCo 仿真，采样轨迹驱动机械臂；仿真走完轨迹后清空路径，计算法兰末端定位误差并更新状态；
  空闲且收到新目标时，启动异步 GPMP2 规划：用当前关节位置作为起点求解到目标位姿的关节轨迹，限制关节速度 / 加速度，不阻塞主线程、不积压鼠标目标。
  关键点：规划后台异步跑，主线程负责仿真步进；新目标会直接发起新一轮规划，丢弃旧任务；松手场景做特殊处理，防止跟踪过时目标。
*/
//模板参数 JointTrajectory：关节轨迹，是这个异步任务最终输出的数据类型
void FlangeDrag::Tick(double wall_seconds) {
  const bool new_target = target_ && (!submitted_ || !submitted_->equals(*target_, 1e-6));
  if (planning_.valid() && planning_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    if (!discard_plan_ && station_.collision().Snapshot().field != planned_field_) {
      // future 已就绪，可以直接丢弃旧地图的结果。optional::reset() 清空
      // “已提交目标”，鼠标目标仍保留，下一帧会重新规划，松手后也有效。
      planning_ = {};
      submitted_.reset();
      status_ = "Collision map changed; replanning";
      return;
    }
    try {
      auto result = planning_.get();
      // 已经松手时直接处理最后的指针位置，避免先追一个过时的目标。
      if (!discard_plan_ && (dragging_ || !new_target)) {
        path_.emplace(std::move(result));  //emplace 移动构造
        path_start_ = station_.data()->time;
        elapsed_ = 0;
        status_ = "GPMP2 tracking";
        failed_path_.reset();
        // 规划成功也要能看到完整路径，不是只有失败时才画——按吸盘末端点位
        // 均匀采样整条轨迹。
        planned_path_ = path_->TipPath(*station_.collision().Snapshot().arm);
      }
      std::fprintf(stderr, "plan: %.0f ms OK\n", std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - plan_started_).count());
    } catch (const std::exception& e) {
      std::fprintf(stderr, "plan: %.0f ms FAIL\n", std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - plan_started_).count());
      if (!discard_plan_) {
        failed_ = true;
        status_ = e.what();
        rejected_sphere_.reset();
        failed_path_.reset();
        planned_path_.reset();
        if (const auto* collision = dynamic_cast<const CollisionError*>(&e)) {
          rejected_sphere_ = collision->sphere;
          if (collision->attempted_path) failed_path_ = *collision->attempted_path;
        }
        std::fprintf(stderr, "%s\n", e.what());
      }
    }
  }
  if (path_) {
    if (station_.collision().Snapshot().field != planned_field_) {
      station_.controls().controller(kArmDevice).Hold();
      path_.reset();
      submitted_.reset();
      status_ = "Collision map changed; replanning";
      return;
    }
    // 使用模型的 2 ms 控制周期。绘制帧率只决定一次补算多少步。
    const double finish = path_->duration() + 0.25;
    elapsed_ = std::min(finish, elapsed_ + std::clamp(wall_seconds, 0.0, 0.1));
    auto* data = station_.data();
    while (data->time < path_start_ + elapsed_) {
      const double before = data->time;
      station_.Step(path_->Sample(before - path_start_));
      if (!(data->time > before)) throw std::runtime_error("P1.0 simulation time stopped advancing");
    }
    mj_forward(station_.model(), data);
    if (elapsed_ >= finish) {
      path_.reset();
      planned_path_.reset();
      if (submitted_) {
        const double error = (station_.ReadTipPose().translation() - submitted_->translation()).norm();
        char message[96];
        std::snprintf(message, sizeof(message), "GPMP2 complete | tool tip error %.3f mm", error * 1000);
        status_ = message;
      }
    }
  }
  if (planning_.valid() || path_ || !new_target) return;
  // 拖拽去抖：鼠标还在移动时不发起规划——一轮求解 1~3 秒，连续拖动时如果
  // 每帧位移都排队求解，用户看到的就是不断刷新的长时间规划（做绕行实验时
  // 尤其明显）。等目标停稳 kDragSettleSeconds 再求解；松手后立即求解。
  constexpr double kDragSettleSeconds = 0.35;
  if (dragging_) {
    settle_ += std::clamp(wall_seconds, 0.0, 0.1);
    if (settle_ < kDragSettleSeconds) return;
  }
  // 只保留最新鼠标目标。每次求解起点取自上一段停止后的实测 q；
  // 后台不访问窗口、MuJoCo 状态，也不积压鼠标移动事件。
  submitted_ = target_;
  discard_plan_ = failed_ = false;
  rejected_sphere_.reset();
  status_ = "GPMP2 planning...";  
  // 感知场与本地场共用同一份只读快照。后台只访问自己的运动学数据。
  auto scene = station_.collision().Snapshot();
  planned_field_ = scene.field;
  // target_ 是吸盘末端目标；规划核心（ToPose/GaussianPriorWorkspacePoseArm）只认
  // 法兰帧，这里转换一次，规划内部完全不需要知道吸盘这件事。kFlangeToTipZ 是
  // 法兰中心 -> 吸盘接触面的局部 z 偏移（见 p10_model.hpp），反过来复合就是法兰帧。
  const gtsam::Pose3 goal_flange =
      *target_ * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, -kFlangeToTipZ));
  plan_started_ = std::chrono::steady_clock::now();
  planning_ = std::async(std::launch::async, [scene, q = station_.ReadPosition(),
      goal = goal_flange, limits = station_.PositionLimits()] {
    // free_orientation=true：姿态只是软参考，优先保证位置跟手且不碰撞。
    return JointTrajectory::ToPose(*scene.arm, q, goal, gtsam::Vector::Constant(kAxes, mjPI / 6),
                                  gtsam::Vector::Constant(kAxes, mjPI / 3), limits, &scene,
                                  /*free_orientation=*/true);
  });
}

void FlangeDrag::Draw(const mjvScene& scene, mjrRect viewport) const {
  auto cross = [&](const gtsam::Point3& point, int radius, float r, float g, float b) {
    const auto p = Project(scene, viewport.width, viewport.height, point);
    if (!p || p->x < 0 || p->x >= viewport.width || p->y < 0 || p->y >= viewport.height) return;
    const int x = viewport.left + static_cast<int>(p->x);
    const int y = viewport.bottom + viewport.height - 1 - static_cast<int>(p->y);
    mjr_rectangle({x - radius - 1, y - 2, 2 * radius + 3, 5}, 0.1f, 0.1f, 0.1f, 1);
    mjr_rectangle({x - 2, y - radius - 1, 5, 2 * radius + 3}, 0.1f, 0.1f, 0.1f, 1);
    mjr_rectangle({x - radius, y - 1, 2 * radius + 1, 3}, r, g, b, 1);
    mjr_rectangle({x - 1, y - radius, 3, 2 * radius + 1}, r, g, b, 1);
  };
  cross(station_.ReadTipPose().translation(), kHandleRadius, 1.0f, 0.80f, 0.08f);
  if (target_ && (dragging_ || busy() || failed_)) {
    cross(target_->translation(), 7, failed_ ? 1.0f : 0.15f, failed_ ? 0.20f : 0.95f, 0.35f);
  }
}

}  // namespace p10
