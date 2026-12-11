#pragma once

#include <array>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <mujoco/mujoco.h>
#include "collision/sdf_field.hpp"
#include "p10_model.hpp"

namespace p10 {

class JointTrajectory;
// J6 局部坐标系下的占用范围。先检查整组，靠近障碍后才检查组内的小格。
struct ToolRegion {
  Eigen::AlignedBox3d bounds;
  std::vector<Eigen::AlignedBox3d> cells;
};
struct StationObstacle;
// 保存被拒绝候选中的球，而不是回滚后的当前球，坐标为世界系、单位为米。
struct RejectedSphere {
  gtsam::Point3 center;
  double radius;
};
class CollisionError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
  CollisionError(const std::string& message, std::optional<RejectedSphere> sphere)
      : std::runtime_error(message), sphere(std::move(sphere)) {}
  CollisionError(const std::string& message, std::optional<RejectedSphere> sphere,
                 std::shared_ptr<const std::vector<gtsam::Point3>> attempted_path)
      : std::runtime_error(message), sphere(std::move(sphere)),
        attempted_path(std::move(attempted_path)) {}
  std::optional<RejectedSphere> sphere;
  // 规划失败时优化器实际解出来的候选支撑点轨迹（世界系吸盘末端点位），
  // 哪怕没通过验收也保留下来，供 GUI 画出「它想怎么走」。可能为空。
  std::shared_ptr<const std::vector<gtsam::Point3>> attempted_path;
};

// 所有来源统一为世界系、米、外正内负。外部场是完整环境的替代输入。
// 文件顺序为 nx ny nz、origin_x origin_y origin_z、cell、随后 x 最快的距离值。
coll::SdfField ReadExternalSdf(const std::string& file);
void ValidateSdf(const coll::SdfField& field);

// 不可变规划快照。调用者在 Station 生命周期内持有；每次异步验证独占 mjData。
struct CollisionSnapshot {
  const mjModel* model;
  std::shared_ptr<const gpmp2::ArmModel> arm;
  std::shared_ptr<const coll::SdfField> field;
  std::array<int, kAxes> bodies;
  std::shared_ptr<const std::vector<ToolRegion>> tool;
  std::shared_ptr<const std::vector<StationObstacle>> obstacles;
  void CheckPath(const JointTrajectory& path) const;
};

class CollisionScene {
 public:
  CollisionScene(const mjModel& model, mjData& data);
  const gpmp2::ArmModel& arm() const { return *arm_; }
  // 由仿真线程发布整幅感知地图；按值取得所有权，旧规划继续使用原快照。
  void SetExternalSdf(coll::SdfField field);
  void UseStationSdf();
  CollisionSnapshot Snapshot();
  // 对刚积分出的实际状态校验。点动、轨迹和空闲物理步共用此入口。
  void CheckActual();

 private:
  const mjModel& model_;
  mjData& data_;
  std::array<int, kAxes> bodies_{};
  std::vector<int> cargo_;   //货物几何体ID列表
  struct FixedPart { int geom; gtsam::Point3 center, half; };
  std::vector<FixedPart> fixed_parts_;
  std::shared_ptr<const gpmp2::ArmModel> arm_;
  std::shared_ptr<const std::vector<ToolRegion>> tool_;
  std::shared_ptr<const std::vector<StationObstacle>> obstacles_;
  std::shared_ptr<const coll::SdfField> external_, local_, fixed_field_; //感知场 / 本地场 / 静态场缓存
  std::vector<gtsam::Pose3> mapped_cargo_;  //上次建场时的货箱位姿，位移+转角 >1 mm 才触发重建
};

}  // namespace p10
