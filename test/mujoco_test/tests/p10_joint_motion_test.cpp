// 回归六轴点到点规划和仿真执行。全程比较参考与反馈，以检出只在终点对齐、
// 中途超出轴速限值或混用关节位置与速度下标等问题。

#include "p10_sim/station.hpp"
#include "gp_traj_planner.hpp"

#include <gpmp2/gp/GaussianProcessInterpolatorLinear.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

// 速度最紧和加速度最紧的是不同的轴。两组约束分别验证时长与逐轴采样值，
// 再用中心差分独立校核返回的角速度、角加速度是否确实对应同一条位置曲线。
void CheckPlanner() {
  const gtsam::Vector start = (gtsam::Vector(6) << 0.2, -0.3, 0.1, 0.0, 0.3, 0.2).finished();
  const gtsam::Vector goal = (gtsam::Vector(6) << -0.8, 0.2, 0.1, -0.6, 0.0, 0.25).finished();
  gtsam::Vector speed(6), acceleration(6);
  for (bool limit_speed : {true, false}) {
    speed.fill(5.0);
    acceleration.fill(8.0);
    if (limit_speed) speed[0] = 0.5;
    else acceleration[1] = 0.25;
    const p10::JointTrajectory path(start, goal, speed, acceleration);
    const double duration = path.duration();
    // 静止端点、无障碍项时，白噪声加速度 GP 的条件均值为三次曲线。
    // 其归一化峰值速度为 1.5|Δq|，峰值加速度为 6|Δq|。
    const double expected = limit_speed ? 3.0 : std::sqrt(12.0);
    Require(std::abs(duration - expected) < 1e-5, "Wrong limiting axis or duration");
    Require(path.intervals() > 1, "Missing GP support states");
    const auto before = path.Sample(-1.0);
    const auto after = path.Sample(duration + 1.0);
    const gtsam::Vector zero = gtsam::Vector::Zero(6);
    Require(before.position == start && after.position == goal &&
            before.velocity == zero && after.velocity == zero &&
            before.acceleration == zero && after.acceleration == zero, "Wrong endpoint state");
    const double h = duration * 1e-5;
    for (int k = 1; k < 300; ++k) {
      const double t = duration * k / 300.0;
      const auto ref = path.Sample(t);
      const auto left = path.Sample(t - h);
      const auto right = path.Sample(t + h);
      for (int i = 0; i < p10::kAxes; ++i) {
        Require(ref.position[i] >= std::min(start[i], goal[i]) &&
                ref.position[i] <= std::max(start[i], goal[i]), "Position overshoot");
        Require(std::abs(ref.velocity[i]) <= speed[i] + 1e-12 &&
                std::abs(ref.acceleration[i]) <= acceleration[i] + 1e-12,
                "Reference exceeds joint limits");
        Require(std::abs((right.position[i] - left.position[i]) / (2 * h) -
                         ref.velocity[i]) < 1e-7, "Inconsistent reference velocity");
        Require(std::abs((right.velocity[i] - left.velocity[i]) / (2 * h) -
                         ref.acceleration[i]) < 1e-7, "Inconsistent reference acceleration");
      }
    }
    // 将控制循环的缓存多项式与移植库的 GP 条件插值独立对照。
    const double dt = duration / path.intervals();
    const auto left = path.Sample(2 * dt), right = path.Sample(3 * dt);
    const auto cached = path.Sample(2.4 * dt);
    gpmp2::GaussianProcessInterpolatorLinear interp(gtsam::noiseModel::Unit::Create(6), dt, 0.4 * dt);
    Require((interp.interpolatePose(left.position, left.velocity, right.position, right.velocity) -
             cached.position).norm() < 1e-10, "GP interpolated position mismatch");
    Require((interp.interpolateVelocity(left.position, left.velocity, right.position, right.velocity) -
             cached.velocity).norm() < 1e-9, "GP interpolated velocity mismatch");
  }
  const p10::JointTrajectory hold(start, start, speed, acceleration);
  Require(hold.duration() == 0 && hold.Sample(1.0).position == start, "Invalid zero move");
  gtsam::Matrix limits(6, 2);
  limits.col(0).setConstant(-0.9);
  limits.col(1).setConstant(0.9);
  const p10::JointTrajectory bounded(start, goal, speed, acceleration, limits);
  Require(bounded.Sample(bounded.duration()).position == goal, "Bounded GP missed target");
  limits(0, 0) = -0.7;
  try {
    p10::JointTrajectory invalid(start, goal, speed, acceleration, limits);
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("Accepted an out-of-range goal");
}

// 用 MuJoCo site 的位姿与空间雅可比独立验证 DH 配置。GPMP2 将雅可比表达在
// 法兰局部系，行序为角速度、线速度。MuJoCo 输出的两者均在世界系。
void CheckKinematics() {
  p10::Station station;
  const auto arm = p10::MakeArmModel();
  const auto* m = station.model();
  auto* data = station.data();
  const int flange = mj_name2id(m, mjOBJ_SITE, "p10_flange_center");
  const gtsam::Vector configs[] = {gtsam::Vector::Zero(6),
      (gtsam::Vector(6) << 0.3, -0.5, 0.1, 0.9, -0.6, 1.2).finished(),
      (gtsam::Vector(6) << -1.4, 0.8, -0.7, -1.1, 0.45, -0.3).finished()};
  double max_pos = 0, max_rot = 0, max_jac = 0;
  for (const auto& q : configs) {
    for (int j = 0; j < p10::kAxes; ++j) {
      const int id = mj_name2id(m, mjOBJ_JOINT, p10::kJointNames[j]);
      data->qpos[m->jnt_qposadr[id]] = q[j];
    }
    mj_forward(m, data);
    const gtsam::Pose3 site = station.ReadFlangePose();
    const gtsam::Pose3 predicted = p10::FlangePose(arm, q);
    max_pos = std::max(max_pos, (predicted.translation() - site.translation()).norm());
    max_rot = std::max(max_rot, predicted.rotation().localCoordinates(site.rotation()).norm());
    std::vector<gtsam::Pose3> links;
    std::vector<gtsam::Matrix> jac;
    arm.fk_model().forwardKinematics(q, nullptr, links, nullptr, jac);
    // MuJoCo 输出覆盖全站自由度（含自由货箱）；按机械臂 dof 取六列比较。
    using WorldJacobian = Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor>;
    WorldJacobian jp(3, m->nv), jr(3, m->nv);
    mj_jacSite(m, data, jp.data(), jr.data(), flange);
    const gtsam::Matrix3 to_local = site.rotation().matrix().transpose();
    for (int j = 0; j < p10::kAxes; ++j) {
      const int id = mj_name2id(m, mjOBJ_JOINT, p10::kJointNames[j]);
      const int dof = m->jnt_dofadr[id];
      max_jac = std::max({max_jac, (jac.back().col(j).head<3>() - to_local * jr.col(dof)).norm(),
                          (jac.back().col(j).tail<3>() - to_local * jp.col(dof)).norm()});
    }
  }
  std::printf("GPMP2/MuJoCo flange FK: %.3e m, %.3e rad; Jacobian %.3e\n",
              max_pos, max_rot, max_jac);
  Require(max_pos < 1e-8 && max_rot < 1e-8 && max_jac < 1e-8, "P1.0 DH/site mismatch");

  // 实际 site 作为世界系 Pose3 目标，使 P1.0 的 ArmModel 直接进入已有的
  // GPMP2 工作空间位姿因子。求得关节解后，回写 MuJoCo 独立复核终点。
  const gtsam::Pose3 goal_pose = station.ReadFlangePose();
  const gtsam::Vector seed = 0.8 * configs[2];
  const gptraj::Options options;
  const auto path = gptraj::planToPose(seed, goal_pose, station.PositionLimits(), arm, options);
  Require(path.ok && path.has_goal_pose, "GPMP2 failed to reach the P1.0 flange target");
  for (int j = 0; j < p10::kAxes; ++j) {
    const int id = mj_name2id(m, mjOBJ_JOINT, p10::kJointNames[j]);
    data->qpos[m->jnt_qposadr[id]] = path.q.back()[j];
  }
  const gtsam::Pose3 reached = station.ReadFlangePose();
  const double pos_err = (reached.translation() - goal_pose.translation()).norm();
  const double rot_err = reached.rotation().localCoordinates(goal_pose.rotation()).norm();
  std::printf("Pose3 goal checked in MuJoCo: %.6f mm, %.3e rad\n", pos_err * 1000, rot_err);
  Require(pos_err < options.goal_accept_pos && rot_err < options.goal_accept_rot,
          "MuJoCo disagrees with the GPMP2 workspace goal");
}

// 每个积分步结束后，用新时刻的参考值比较传回的 q 和 dq。末端再保持 0.25 s，
// 以区分运动过程中的跟踪误差与最终停稳误差。
void CheckTracking() {
  constexpr double deg = mjPI / 180.0;
  p10::Station station;
  // Vector 的长度由调用方决定。错误维度必须在写电机或推进仿真之前被拒绝。
  p10::JointReference invalid_ref;
  invalid_ref.velocity.resize(5);
  bool rejected = false;
  try {
    station.Step(invalid_ref);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Require(rejected && station.data()->time == 0.0, "Malformed reference changed simulation state");
  const gtsam::Vector goal = (gtsam::Vector(6) << 15, -10, 20, 0, 10, 30).finished() * deg;
  const gtsam::Vector speed = gtsam::Vector::Constant(6, 30 * deg);
  const gtsam::Vector acceleration = gtsam::Vector::Constant(6, 60 * deg);
  const p10::JointTrajectory path(station.ReadPosition(), goal, speed, acceleration, station.PositionLimits());
  double peak_position = 0, peak_velocity = 0;
  const int steps = static_cast<int>(std::ceil((path.duration() + 0.25) /
                                               station.model()->opt.timestep));
  for (int step = 0; step < steps; ++step) {
    station.Step(path.Sample(station.data()->time));
    const auto ref = path.Sample(station.data()->time);
    const auto q = station.ReadPosition();
    const auto dq = station.ReadVelocity();
    for (int i = 0; i < p10::kAxes; ++i) {
      Require(std::isfinite(q[i]) && std::isfinite(dq[i]), "Invalid feedback");
      peak_position = std::max(peak_position, std::abs(ref.position[i] - q[i]));
      peak_velocity = std::max(peak_velocity, std::abs(ref.velocity[i] - dq[i]));
    }
  }
  std::printf("Peak tracking error: %.6f deg, %.6f deg/s\n",
              peak_position / deg, peak_velocity / deg);
  Require(peak_position < 0.1 * deg && peak_velocity < 0.5 * deg, "Tracking tolerance exceeded");
  const auto final = station.ReadPosition();
  for (int i = 0; i < p10::kAxes; ++i) {
    Require(std::abs(final[i] - goal[i]) < 0.01 * deg, "Final position tolerance exceeded");
  }
}

// 两台单轴设备共用仿真时间。故意反转电机顺序，检出将关节或设备序号误作
// ctrl 下标的错误。速度闭环与直接力命令在同一个物理周期生效。
void CheckHardwareGroups() {
  constexpr char xml[] = R"(<mujoco>
    <option timestep="0.002" gravity="0 0 0"/>
    <worldbody>
      <body><joint name="a" type="slide"/><geom size=".05" mass="1"/></body>
      <body pos="1 0 0"><joint name="b" type="slide"/><geom size=".05" mass="1"/></body>
    </worldbody>
    <actuator><motor name="mb" joint="b"/><motor name="ma" joint="a"/></actuator>
    <custom>
      <tuple name="hardware.left"><element objtype="actuator" objname="ma"/></tuple>
      <tuple name="hardware.right"><element objtype="actuator" objname="mb"/></tuple>
    </custom>
  </mujoco>)";
  char error[512] = {};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml, nullptr, error, sizeof(error)), mj_deleteSpec);
  Require(spec != nullptr, error);
  p10::ModelPtr model(mj_compile(spec.get(), nullptr), mj_deleteModel);
  Require(model != nullptr, mjs_getError(spec.get()));
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  Require(data != nullptr, "Failed to allocate two-device simulation");
  mj_forward(model.get(), data.get());
  p10::MjControlSystem controls(*model, *data);
  auto& left = controls.controller("left");
  auto& right = controls.controller("right");
  Require(controls.controllers().size() == 2 && left.hardware().joints().at(0) == "a" &&
          right.hardware().joints().at(0) == "b", "Incorrect device registration");
  left.SetVelocity(gtsam::Vector::Constant(1, 0.15));
  right.SetEffort(gtsam::Vector::Constant(1, 0.4));
  controls.Step();
  const auto& feedback = right.hardware().state();
  const double dt = model->opt.timestep;
  Require(data->time == dt && data->ctrl[0] == 0.4 && data->ctrl[1] > 1.0 &&
          std::abs(feedback.effort[0] - 0.4) < 1e-12 &&
          std::abs(feedback.velocity[0] - 0.4 * dt) < 1e-12 &&
          std::abs(feedback.position[0] - 0.4 * dt * dt) < 1e-12,
          "Incorrect device command, feedback, or shared clock");
  mj_resetData(model.get(), data.get());
  mj_forward(model.get(), data.get());
  controls.Reset();
  controls.Step();
  Require(left.hardware().state().position.isZero() && right.hardware().state().position.isZero(),
          "Previous commands survived reset");
}

// 同一组关节角分别用本地场、全自由感知场、占据场验证；全自由场下仍须拦住自碰撞。
void CheckCollisionSources() {
  p10::Station station;
  const auto local = station.collision().Snapshot();
  double d;
  Require(local.field->query(station.ReadBoxPose("A01").translation(), &d) && d < 0,
          "Default box missing from local SDF");
  coll::SdfField free_field(gtsam::Point3(-5,-5,-5), 10.0, 2,2,2);
  station.collision().SetExternalSdf(free_field);
  const auto free = station.collision().Snapshot();
  const auto q = station.ReadPosition();
  const auto limits = station.PositionLimits();
  const gtsam::Vector speed = gtsam::Vector::Ones(6);
  p10::JointTrajectory hold(q,q,speed,speed,limits,&free);
  // 外部墙面只截断 J1 摆动的中段。起终点均合法，用同一条基线和
  // 相同终点对比是否真的将距离梯度接到了 GPMP2，而非仅在终点检查。
  std::vector<gtsam::Point3> centers;
  free.arm->sphereCenters(q, centers);
  // 在一只吸嘴的表面放置一个小障碍。挑选所有球和边缘点都留有余量的
  // CAD 顶点，验证仅靠工具占用格也能拦住擦碰，规划与仿真均要拒绝。
  const auto& model = *station.model();
  const int nozzle = mj_name2id(&model, mjOBJ_MESH, "part_042");
  Require(nozzle >= 0, "Missing suction nozzle mesh");
  bool edge_tested = false;
  for (int g = 0; g < model.ngeom && !edge_tested; ++g) {
    if (model.geom_type[g] != mjGEOM_MESH || model.geom_dataid[g] != nozzle) continue;
    for (int i = 0; i < model.mesh_vertnum[nozzle] && !edge_tested; i += 11) {
      const float* v = model.mesh_vert + 3 * (model.mesh_vertadr[nozzle] + i);
      const mjtNum local_vertex[] = {v[0], v[1], v[2]};
      gtsam::Point3 p;
      const auto* data = station.data();
      mju_mulMatVec3(p.data(), data->geom_xmat + 9*g, local_vertex);
      mju_addTo3(p.data(), data->geom_xpos + 3*g);
      // 此距离在障碍中心两侧各自线性。中心放在格点上，三线性插值可精确还原。
      auto distance = [&](const gtsam::Point3& x) {
        return (x - p).cwiseAbs().sum() / std::sqrt(3.0) - 0.002;
      };
      bool spheres_clear = true;
      for (size_t s = 0; s < centers.size(); ++s)
        if (distance(centers[s]) < free.arm->sphere_radius(s) + 0.0051) spheres_clear = false;
      if (!spheres_clear) continue;
      coll::SdfField obstacle(p - gtsam::Point3::Constant(5), 1, 11,11,11);
      for (int z = 0; z < 11; ++z) for (int y = 0; y < 11; ++y) for (int x = 0; x < 11; ++x)
        obstacle.at(x,y,z) = distance(obstacle.cellCenter(x,y,z));
      station.collision().SetExternalSdf(std::move(obstacle));
      auto rejects_edge = [](auto check) {
        try { check(); } catch (const p10::CollisionError& e) {
          return std::string(e.what()).find("J6 tool CAD cell") != std::string::npos;
        }
        return false;
      };
      Require(rejects_edge([&] { station.collision().Snapshot().CheckPath(hold); }) &&
              rejects_edge([&] { station.collision().CheckActual(); }), "Missed nozzle rim");
      edge_tested = true;
    }
  }
  Require(edge_tested, "No independent nozzle rim sample");
  double wall_x = -10;
  for (size_t i = 0; i < centers.size(); ++i)
    wall_x = std::max(wall_x, centers[i].x() + free.arm->sphere_radius(i));
  wall_x -= 0.025;
  coll::SdfField wall(gtsam::Point3(-5,-5,-5), 10, 2,2,2);
  for (int z=0; z<2; ++z) for (int y=0; y<2; ++y) for (int x=0; x<2; ++x)
    wall.at(x,y,z) = wall_x - wall.cellCenter(x,y,z).x();
  station.collision().SetExternalSdf(std::move(wall));
  const auto corridor = station.collision().Snapshot();
  gtsam::Vector left = q, right = q;
  left[0] = -1.3;
  right[0] = 1.3;
  const p10::JointTrajectory baseline(left,right,speed,speed,limits);
  bool intercepted = false;
  try { corridor.CheckPath(baseline); } catch (const p10::CollisionError&) { intercepted = true; }
  Require(intercepted, "Missed mid-path external wall");
  const p10::JointTrajectory detour(left,right,speed,speed,limits,&corridor);
  Require(detour.Sample(detour.duration()).position.isApprox(right), "Detour missed joint goal");
  auto rejects = [&](const gtsam::Vector& pose, const p10::CollisionSnapshot& scene,
                     const std::string& reason) {
    try {
      p10::JointTrajectory candidate(pose,pose,speed,speed,limits,&scene);
    } catch (const p10::CollisionError& e) {
      return std::string(e.what()).find(reason) != std::string::npos;
    }
    return false;
  };
  const gtsam::Vector folded =
      (gtsam::Vector(6) << 2.310618,-2.610123,.637832,1.889614,-2.772380,1.242125).finished();
  Require(rejects(folded,free,"Self collision"), "Folded arm accepted in free external SDF");
  for (int z=0; z<2; ++z) for (int y=0; y<2; ++y) for (int x=0; x<2; ++x)
    free_field.at(x,y,z) = -1;
  station.collision().SetExternalSdf(std::move(free_field));
  Require(rejects(q,station.collision().Snapshot(),"clearance"), "Occupied perception field ignored");
  free.CheckPath(hold);  // 发布新场后，正在使用的旧场仍然有效。
  bool rolled_back = false;
  try { station.controls().Step(); } catch (const p10::CollisionError&) {
    rolled_back = station.data()->time == 0 && station.ReadPosition() == q;
  }
  Require(rolled_back,"Colliding physical step was committed");
  station.collision().SetExternalSdf(coll::SdfField(gtsam::Point3(8,8,8),1,2,2,2));
  Require(rejects(q,station.collision().Snapshot(),"outside"), "Out-of-grid arm accepted");
  station.collision().UseStationSdf();
  Require(station.collision().Snapshot().field == local.field, "Local SDF switch failed");
  std::puts("PASS local/external SDF, map bounds, self collision, rollback");
}

// 保持 GUI 拖拽使用的零位法兰朝向，从 Home 向货垛上方移动。第一组检验
// 吸嘴靠近箱顶时的包络，第二组检验高处运动时第三连杆对支架的包络。
void CheckCargoApproach() {
  p10::Station station;
  const auto orientation = station.ReadFlangePose().rotation();
  const gtsam::Vector speed = gtsam::Vector::Constant(6, mjPI / 6);
  const gtsam::Vector acceleration = 2 * speed;
  for (const auto& target : {gtsam::Point3(-0.545, 0.80, 0.70),
                             gtsam::Point3(-0.985, 1.16, 1.75)}) {
    station.Reset();
    const auto scene = station.collision().Snapshot();
    const auto path = p10::JointTrajectory::ToPose(*scene.arm, station.ReadPosition(),
        gtsam::Pose3(orientation, target), speed, acceleration, station.PositionLimits(), &scene);
    while (station.data()->time < path.duration() + 0.25)
      station.Step(path.Sample(station.data()->time));
    const double error = (station.ReadFlangePose().translation() - target).norm();
    std::printf("Cargo approach z=%.2f m: %.3f mm tracking error\n", target.z(), 1000 * error);
    Require(error < 0.001, "Box-top approach tracking error");
  }
  // 在同一箱上继续下降到吸嘴穿过箱顶，仍须由规划阶段拒绝。
  station.Reset();
  const auto scene = station.collision().Snapshot();
  const gtsam::Pose3 inside(orientation, gtsam::Point3(-0.545, 0.80, 0.60));
  try {
    p10::JointTrajectory::ToPose(*scene.arm, station.ReadPosition(), inside, speed,
                                 acceleration, station.PositionLimits(), &scene);
  } catch (const p10::CollisionError& error) {
    Require(error.sphere && error.sphere->center.allFinite() && error.sphere->radius > 0,
            "Missing rejected suction sphere for the viewer");
    return;
  }
  throw std::runtime_error("Accepted penetrating suction tool");
}

}  // namespace

int main() {
  try {
    CheckPlanner();
    CheckCollisionSources();
    CheckCargoApproach();
    CheckHardwareGroups();
    CheckKinematics();
    CheckTracking();
    std::puts("PASS");
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "FAIL: %s\n", error.what());
    return 1;
  }
}
