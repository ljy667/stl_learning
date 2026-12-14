// P1.0 拆码垛工作站的独立查看器和几何回归测试。关节零位对应 IGES 装配姿态。
//
// 默认打开轻量整站。左键拖法兰十字或吸盘，用 GPMP2 规划六轴运动。
// 按 1–6 选轴，左右方向键点动，Home 恢复 CAD 姿态，B 显示/隐藏规划碰撞球。
// --boxes layout.csv 装入手工箱单。--inspect-base 从肩部近景启动，
// --check 无窗口检验箱体、几何、运动学和拖拽跟踪。
// 两种入口都支持 --full-detail，以同一套装配和关节定义加载全精度网格。

#include "mj_gl_viewer.hpp"
#include "collision_spheres_viz.hpp"
#include "p10_sim/flange_drag.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace {

using p10::kAxes;
using p10::kJointNames;
constexpr double kDeg = mjPI / 180.0;

// 在 CAD 零位检查整站的网格实例数、独立网格数和世界包围盒。
// data 须已对该姿态执行 mj_forward()。顶点坐标非有限或装配与基准不符时返回 false。
bool checkAssembly(const mjModel* model, const mjData* data) {
  std::array<double, 3> lo, hi;
  lo.fill(std::numeric_limits<double>::infinity());
  hi.fill(-std::numeric_limits<double>::infinity());
  int instances = 0;
  for (int g = 0; g < model->ngeom; ++g) {
    if (model->geom_type[g] != mjGEOM_MESH) continue;
    ++instances;
    const int mesh = model->geom_dataid[g];
    const int first = model->mesh_vertadr[mesh];
    // 同一网格可以放置多次。用当前 geom 的世界位姿变换顶点，
    // 才能把每个实例的安装位置和方向都计入整站包围盒。
    for (int j = first; j < first + model->mesh_vertnum[mesh]; ++j) {
      const float* v = model->mesh_vert + 3 * j;
      const mjtNum local[] = {v[0], v[1], v[2]};
      mjtNum world[3];
      mju_mulMatVec3(world, data->geom_xmat + 9 * g, local);
      mju_addTo3(world, data->geom_xpos + 3 * g);
      for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(world[axis])) return false;
        lo[axis] = std::min(lo[axis], world[axis]);
        hi[axis] = std::max(hi[axis], world[axis]);
      }
    }
  }
  std::printf("%d CAD instances, %d unique meshes\n", instances, int(model->nmesh));
  std::printf("World bounds (m): [%.3f, %.3f, %.3f] to [%.3f, %.3f, %.3f]\n",
              lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
  // 基准来自去除辅助视域和安全范围后的 IGES 装配，单位为米。
  // 对整站六个边界坐标各留 20 mm 容差，局部曲面精度由独立采样检查。
  constexpr double cadMin[] = {-2.468, -1.518, -0.421};
  constexpr double cadMax[] = { 2.406,  1.849,  2.956};
  for (int axis = 0; axis < 3; ++axis)
    if (std::abs(lo[axis] - cadMin[axis]) > 0.02 ||
        std::abs(hi[axis] - cadMax[axis]) > 0.02) return false;
  return instances == 466 && model->nmesh == 134;
}

// 检验 J1 护罩的边配对和裁剪范围。原件的 59 个 CAD 曲面构成闭壳。
// 两项检查都通过才返回 true，可分别发现裂边和伸出设计范围的带状面。
bool checkBaseCover(const mjModel* m) {
  const int mesh = mj_name2id(m, mjOBJ_MESH, "part_005");
  if (mesh < 0) return false;
  std::map<std::pair<int, int>, std::array<int, 2>> edges;
  const int first = m->mesh_faceadr[mesh], count = m->mesh_facenum[mesh];
  for (int f = first; f < first + count; ++f) {
    const int* tri = m->mesh_face + 3 * f;
    for (int i = 0; i < 3; ++i) {
      const int a = tri[i], b = tri[(i + 1) % 3];
      if (a == b) return false;
      // 排序后的端点标识同一条边，两个计数槽分别记录正向和反向经过的次数。
      // 绕序一致的闭壳在这两个槽里应各有一次，相邻三角形沿共边反向行走。
      ++edges[std::minmax(a, b)][a < b ? 0 : 1];
    }
  }
  for (const auto& edge : edges) {
    if (edge.second != std::array<int, 2>{1, 1}) {
      std::fprintf(stderr, "J1 cover has an open, non-manifold or reversed edge\n");
      return false;
    }
  }
  // 编译器会重新定心并旋转网格。用 mesh_quat 和 mesh_pos 恢复零件坐标，
  // 再比较包围盒的两个对角点，使判定独立于护罩在整机中的安装位姿。
  mjtNum lo[3] = {mjMAXVAL, mjMAXVAL, mjMAXVAL}, hi[3] = {-mjMAXVAL, -mjMAXVAL, -mjMAXVAL};
  for (int i = 0; i < m->mesh_vertnum[mesh]; ++i) {
    const float* v = m->mesh_vert + 3 * (m->mesh_vertadr[mesh] + i);
    const mjtNum local[] = {v[0], v[1], v[2]};
    mjtNum cad[3];
    mju_rotVecQuat(cad, local, m->mesh_quat + 4 * mesh);
    mju_addTo3(cad, m->mesh_pos + 3 * mesh);
    for (int a = 0; a < 3; ++a) {
      lo[a] = std::min(lo[a], cad[a]);
      hi[a] = std::max(hi[a], cad[a]);
    }
  }
  constexpr mjtNum cadMin[] = {-.190, -.074, .315}, cadMax[] = {.1985, .230, .575};
  if (mju_dist3(lo, cadMin) > 0.0005 || mju_dist3(hi, cadMax) > 0.0005) {
    std::fprintf(stderr, "J1 cover exceeds CAD trim tolerance (0.5 mm)\n");
    return false;
  }
  std::printf("J1 cover: %zu paired edges, CAD bounds verified\n", edges.size());
  return true;
}

// 检查 CAD 基准点附近是否仍有网格覆盖。CSV 为每个独立零件提供三个曲面
// 内部点，包含 IGES 目录号、零件坐标（毫米）和单位法向。目录号可回查原面。
// d 须已更新实例的世界位姿。各网格的三个样点全部命中才通过此项抽检。
bool checkCadSamples(const mjModel* m, const mjData* d) {
  std::ifstream file(MUJOCO_TEST_SOURCE_DIR "/tests/data/p10_cad_surface_samples.csv");
  std::string line;
  if (!std::getline(file, line)) {
    std::fprintf(stderr, "Cannot read P1.0 CAD surface samples\n");
    return false;
  }
  // 样点属于零件自身，mj_rayMesh() 查询的却是场景实例。每种网格选一个
  // 实例用于坐标变换，-1 表示装配中找不到该网格。
  std::vector<int> geom(m->nmesh, -1);
  for (int g = 0; g < m->ngeom; ++g)
    if (m->geom_type[g] == mjGEOM_MESH) geom[m->geom_dataid[g]] = g;
  std::vector<int> samples(m->nmesh, 0);
  constexpr mjtNum tolerance = 0.0005;  // m
  int total = 0, missed = 0;
  while (std::getline(file, line)) {
    char name[32];
    int entry;
    double p[3], n[3];
    if (std::sscanf(line.c_str(), "%31[^,],%d,%lf,%lf,%lf,%lf,%lf,%lf", name, &entry,
                    &p[0], &p[1], &p[2], &n[0], &n[1], &n[2]) != 8) return false;
    const int mesh = mj_name2id(m, mjOBJ_MESH, name);
    if (mesh < 0 || geom[mesh] < 0) return false;
    const int g = geom[mesh];
    // 点先从毫米换算为米，再逆用网格的定心变换，最后应用实例的世界位姿。
    // 法向只随两个坐标系旋转，平移分量仅作用于点。
    mjtNum inv[4], offset[3], local[3], point[3], direction[3], start[3];
    mju_negQuat(inv, m->mesh_quat + 4 * mesh);
    mju_scl3(offset, p, 0.001);
    mju_subFrom3(offset, m->mesh_pos + 3 * mesh);
    mju_rotVecQuat(local, offset, inv);
    mju_mulMatVec3(point, d->geom_xmat + 9 * g, local);
    mju_addTo3(point, d->geom_xpos + 3 * g);
    mju_rotVecQuat(local, n, inv);
    mju_mulMatVec3(direction, d->geom_xmat + 9 * g, local);
    // 从样点法向负侧 0.5 mm 处发射射线。只接受前方 1 mm 内的交点，
    // 避免曲面丢失时误把同一零件更远处的内壁算作命中。
    mju_addScl3(start, point, direction, -tolerance);
    const mjtNum distance = mj_rayMesh(m, d, g, start, direction, nullptr);
    if (distance < 0 || distance > 2 * tolerance) {
      std::fprintf(stderr, "%s: missing CAD surface near IGES entry %d\n", name, entry);
      ++missed;
    }
    ++samples[mesh];
    ++total;
  }
  std::printf("%d/%d CAD surface samples within 0.5 mm\n", total - missed, total);
  return !file.bad() && !missed && std::all_of(samples.begin(), samples.end(),
                                               [](int count) { return count == 3; });
}

// 从每种网格包围盒的六侧抽检外表面绕序。d 须含 mj_forward() 更新后的位姿。
// 每种网格都要有有效命中，且至少 99% 的命中朝向观察者。射线穿过轴孔可能
// 完全没有交点，因此此处只统计实际命中的面，曲面覆盖由 checkCadSamples() 检查。
bool checkMeshWinding(const mjModel* m, const mjData* d) {
  std::vector<bool> checked(m->nmesh, false);
  int total_hits = 0, total_front = 0;
  bool ok = true;
  constexpr int grid = 11;
  for (int g = 0; g < m->ngeom; ++g) {
    if (m->geom_type[g] != mjGEOM_MESH) continue;
    const int mesh = m->geom_dataid[g];
    if (checked[mesh]) continue;
    checked[mesh] = true;
    const mjtNum* box = m->geom_aabb + 6 * g;  // 局部中心、半尺寸
    const mjtNum* rot = d->geom_xmat + 9 * g;
    int front = 0, hits = 0;
    for (int axis = 0; axis < 3; ++axis) {
      const int u = (axis + 1) % 3, v = (axis + 2) % 3;
      for (int side : {-1, 1}) {
        mjtNum inward[3] = {}, ray[3];
        inward[axis] = -side;
        mju_mulMatVec3(ray, rot, inward);
        // 在 geom 的局部包围盒上铺设 11 × 11 个采样格，再把起点和方向
        // 变换到世界系。起点沿外侧留 1 cm 间隙，使首个交点来自盒外观察。
        for (int row = 0; row < grid; ++row) {
          for (int col = 0; col < grid; ++col) {
            mjtNum local[3], start[3], normal[3];
            mju_copy3(local, box);
            local[axis] += side * (box[3 + axis] + 0.01);
            // 交错各格内的采样位置，避免整排射线沿着托盘槽边或螺栓棱边擦过。
            const double du = ((col * 7) % grid + 0.5) / grid;
            const double dv = ((row * 5) % grid + 0.5) / grid;
            local[u] += box[3 + u] * (2 * (row + du) / grid - 1);
            local[v] += box[3 + v] * (2 * (col + dv) / grid - 1);
            mju_mulMatVec3(start, rot, local);
            mju_addTo3(start, d->geom_xpos + 3 * g);
            if (mj_rayMesh(m, d, g, start, ray, normal) < 0) continue;
            const mjtNum dot = mju_dot3(normal, ray);
            if (std::abs(dot) < 1e-6) continue;  // 擦过轮廓时无法判断正反面。
            ++hits;
            if (dot < 0) ++front;  // 外法向与射入方向相反，首个交点位于正面。
          }
        }
      }
    }
    total_hits += hits;
    total_front += front;
    if (!hits || front < 0.99 * hits) {
      std::fprintf(stderr, "%s: %d/%d exterior hits front-facing\n",
                   mj_id2name(m, mjOBJ_MESH, mesh), front, hits);
      ok = false;
    }
  }
  const int tested = static_cast<int>(std::count(checked.begin(), checked.end(), true));
  std::printf("%d meshes: %d/%d exterior hits front-facing\n", tested, total_front, total_hits);
  return ok && tested == m->nmesh;
}

// 以 CAD 零位的法兰位姿为基准，验证 J1–J6 的父子关系、转轴及末端挂载。
// 调用前 d 应处于零位且已执行 mj_forward()。函数会反复重置及修改 d，
// 成功返回时 J6 位于 +15°，其余关节在零位。
bool checkJoints(const mjModel* m, mjData* d) {
  const int flange = mj_name2id(m, mjOBJ_SITE, "p10_flange_center");
  if (flange < 0 || m->nu != kAxes) return false;
  // CAD 中各对轴孔的公共轴线：轴上一点（m）和单位方向，以原装配坐标表示。
  const mjtNum centers[kAxes][3] = {
      {-.560284, -.018462, 1.001979}, {-.485284, -.121964, 1.279976},
      {-.657967, -.090988, 2.102036}, {-.317767, -.018491, 2.221616},
      {.255812, -.072187, 2.043696}, {.255812, -.019686, 2.008197}};
  const mjtNum axes[kAxes][3] = {
      {0, -.0000239934, 1}, {0, 1, .0000239934}, {0, 1, .0000239934},
      {.955105546, .0000071084, -.296265752}, {0, 1, .0000239934}, {0, -.0000239934, 1}};
  mjtNum home_pos[3], home_rot[9];
  mju_copy3(home_pos, d->site_xpos + 3 * flange);
  mju_copy(home_rot, d->site_xmat + 9 * flange, 9);
  const mjtNum cad_flange[3] = {.255812111, -.0196847223, 1.95235878};
  if (mju_dist3(home_pos, cad_flange) > 1e-6) return false;
  int parent = 0;
  for (int j = 0; j < kAxes; ++j) {
    const int id = mj_name2id(m, mjOBJ_JOINT, kJointNames[j]);
    if (id < 0 || m->jnt_type[id] != mjJNT_HINGE) return false;
    const int body = m->jnt_bodyid[id];
    if (m->body_parentid[body] != parent) return false;
    parent = body;
    // 每次只转一个轴，使法兰残差能定位到当前关节。jnt_qposadr 将关节 ID
    // 映射到广义坐标数组的下标，铰链角以弧度写入。
    mj_resetData(m, d);
    d->qpos[m->jnt_qposadr[id]] = 15 * kDeg;
    mj_forward(m, d);
    mjtNum quat[4], rot[9], delta[3], expected_pos[3], expected_rot[9];
    mju_axisAngle2Quat(quat, axes[j], 15 * kDeg);
    mju_quat2Mat(rot, quat);
    // 在零位世界系绕 CAD 轴线旋转。设轴上一点为 c，旋转矩阵为 R，
    // 则预期法兰位置为 c + R * (home_pos - c)，预期朝向为 R * home_rot。
    // 用独立的 CAD 轴线算预期值，可检出 MJCF 中写错的转轴方向或轴心。
    mju_sub3(delta, home_pos, centers[j]);
    mju_mulMatVec3(expected_pos, rot, delta);
    mju_addTo3(expected_pos, centers[j]);
    mju_mulMatMat(expected_rot, rot, home_rot, 3, 3, 3);
    const double error = mju_dist3(expected_pos, d->site_xpos + 3 * flange);
    for (int k = 0; k < 9; ++k)
      if (std::abs(expected_rot[k] - d->site_xmat[9 * flange + k]) > 1e-6) return false;
    std::printf("%s +15 deg: flange position residual %.6f mm\n", kJointNames[j], error * 1000);
    if (error > 1e-6) return false;
  }
  if (m->site_bodyid[flange] != parent) return false;
  // 即使法兰位姿正确，几何件仍可能挂错刚体。检查每个吸嘴随 J6 运动，
  // 并检查输送机固定于世界刚体（body ID 为 0）。
  const int cup_mesh = mj_name2id(m, mjOBJ_MESH, "part_042");
  const int conveyor_mesh = mj_name2id(m, mjOBJ_MESH, "part_046");
  int cups = 0, conveyors = 0;
  for (int g = 0; g < m->ngeom; ++g) {
    if (m->geom_type[g] != mjGEOM_MESH) continue;
    if (m->geom_dataid[g] == cup_mesh) {
      if (m->geom_bodyid[g] != parent) return false;
      ++cups;
    } else if (m->geom_dataid[g] == conveyor_mesh) {
      if (m->geom_bodyid[g] != 0) return false;
      ++conveyors;
    }
  }
  return cups > 0 && conveyors > 0;
}

// GLFW 光标使用窗口坐标。先换算为渲染视口像素，保证高 DPI 下拾取与标记对齐。
struct Pointer {
  int width, height;
  double x, y;
};

Pointer FramebufferPointer(GLFWwindow* window, double x, double y) {
  int ww, wh, fw, fh;
  glfwGetWindowSize(window, &ww, &wh);
  glfwGetFramebufferSize(window, &fw, &fh);
  if (ww <= 0 || wh <= 0) return {0, 0, 0, 0};
  return {fw, fh, x * fw / ww, y * fh / wh};
}

// 键盘只给设备发送速度命令。按实际经过的时间累计物理步，松键后把速度
// 目标置零，继续闭环跟踪最后的点动位置，再交还给拖拽或空闲事件循环。
class ArmJog {
 public:
  explicit ArmJog(p10::Station& station)
      : station_(station), arm_(station.controls().controller(p10::kArmDevice)) {}

  void Reset() { moving_ = false; settling_ = 0; }
  bool active() const { return moving_ || settling_ > 0; }
  bool Tick(int axis, int direction, double dt) {
    if (!active() && !direction) return false;
    if (!active()) deadline_ = station_.data()->time;
    if (direction || moving_) {
      gtsam::Vector velocity = gtsam::Vector::Zero(kAxes);
      velocity[axis] = direction * 20 * kDeg;
      arm_.SetVelocity(velocity);
      settling_ = direction ? 0.0 : 0.5;
    }
    moving_ = direction != 0;
    const double elapsed = moving_ ? dt : std::min(dt, settling_);
    deadline_ += elapsed;
    while (station_.data()->time < deadline_) station_.controls().Step();
    settling_ -= moving_ ? 0.0 : elapsed;
    mj_forward(station_.model(), station_.data());
    return true;
  }

 private:
  p10::Station& station_;
  p10::ControllerManager& arm_;
  bool moving_ = false;
  double deadline_ = 0, settling_ = 0;
};

// 通过 GUI 使用的点动入口驱动 J2 半秒，再松键等候闭环停稳。
bool CheckArmJog(p10::Station& station) {
  station.Reset();
  ArmJog jog(station);
  for (int i = 0; i < 50; ++i) jog.Tick(1, 1, 0.01);
  for (int i = 0; i < 60; ++i) jog.Tick(1, 0, 0.01);
  gtsam::Vector target = gtsam::Vector::Zero(kAxes);
  target[1] = 10 * kDeg;
  const double error = (station.ReadPosition() - target).lpNorm<Eigen::Infinity>();
  std::printf("J2 jog and release: %.4f deg peak-axis final error\n", error / kDeg);
  return !jog.active() && error < 0.1 * kDeg &&
         station.ReadVelocity().lpNorm<Eigen::Infinity>() < 0.5 * kDeg &&
         std::abs(station.data()->time - 1.0) <= station.model()->opt.timestep + 1e-12;
}

// 核对装入模型的箱子与任务清单，再将其中一箱移到空中，验证自由落体和复位。
bool CheckBoxes(p10::Station& station, const std::string& layout) {
  const auto boxes = p10::ReadBoxLayout(layout);
  const auto* m = station.model();
  if (m->njnt != kAxes + static_cast<int>(boxes.size())) return false;
  for (const auto& box : boxes) {
    const int b = mj_name2id(m, mjOBJ_BODY, ("pbox_" + box.id).c_str());
    if (b < 0 || m->body_jntnum[b] != 1 || m->jnt_type[m->body_jntadr[b]] != mjJNT_FREE ||
        m->body_geomnum[b] != 1 || std::abs(m->body_mass[b] - *box.weight) > 1e-8) return false;
    const int g = m->body_geomadr[b];
    const Eigen::Map<const gtsam::Vector3> half_size(m->geom_size + 3 * g);
    const auto pose = station.ReadBoxPose(box.id);
    if (m->geom_type[g] != mjGEOM_BOX || !half_size.isApprox(box.dims_mm / 2000.0) ||
        !pose.translation().isApprox(box.center_mm / 1000.0) ||
        !pose.rotation().matrix().isApprox(box.R)) return false;
  }
  std::printf("%zu cargo boxes matched IDs, dimensions, mass and world poses\n", boxes.size());
  if (boxes.empty()) return true;
  for (int i = 0; i < 500; ++i) station.controls().Step();
  double displacement = 0;
  for (const auto& box : boxes) {
    displacement = std::max(displacement, (station.ReadBoxPose(box.id).translation() -
                                           box.center_mm / 1000.0).norm());
  }
  std::printf("Cargo after 1 s: max center displacement %.2f mm, %d contacts\n",
              displacement * 1000.0, station.data()->ncon);
  station.Reset();
  const auto& id = boxes.front().id;
  const auto initial = station.ReadBoxPose(id);
  const int body = mj_name2id(m, mjOBJ_BODY, ("pbox_" + id).c_str());
  auto* q = station.data()->qpos + m->jnt_qposadr[m->body_jntadr[body]];
  q[0] = 8;  // 离开工作站，在地面上方自由释放。
  q[1] = 0;
  q[2] = 2;
  for (int i = 0; i < 50; ++i) station.controls().Step();
  const bool fell = station.ReadBoxPose(id).translation().z() < 1.99;
  station.Reset();
  return fell && station.ReadBoxPose(id).equals(initial, 1e-10);
}

// 机械臂空闲时仍需推进悬空或尚未停稳的货箱。装载/复位后先运行一小段，
// 使零初速的悬空箱也能开始下落。稳定后恢复 GLFW 的阻塞等待。
bool CargoNeedsSteps(const mjModel* model, const mjData* data) {
  for (int j = 0; j < model->njnt; ++j) {
    if (model->jnt_type[j] == mjJNT_FREE &&
        (data->time < 0.2 || mju_norm(data->qvel + model->jnt_dofadr[j], 6) > 1e-4)) return true;
  }
  return false;
}

// 用真实 P1.0 相机和同一事件处理器验证拾取、目标合并和控制反馈。
// 让相机对准零位法兰，使窗口中心对应已知的拖拽起点，无需 OpenGL 上下文。
bool CheckFlangeDrag(p10::Station& station) {
  const auto* model = station.model();
  auto* data = station.data();
  station.Reset();
  const auto home = station.ReadTipPose();
  mjvCamera camera;
  mjv_defaultFreeCamera(model, &camera);
  mju_copy3(camera.lookat, home.translation().data());
  camera.distance = 4.0;
  camera.azimuth = 145;
  camera.elevation = -23;
  mjvOption opt;
  mjv_defaultOption(&opt);
  mjvScene scene;
  mjv_defaultScene(&scene);
  mjv_makeScene(model, &scene, 2000);
  const std::unique_ptr<mjvScene, decltype(&mjv_freeScene)> cleanup(&scene, mjv_freeScene);
  mjv_updateScene(model, data, &opt, nullptr, &camera, mjCAT_ALL, &scene);
  constexpr int w = 1280, h = 900;
  p10::FlangeDrag drag(station);
  if (drag.Begin(scene, opt, w, h, 1, 1) ||
      !drag.Begin(scene, opt, w, h, w / 2, h / 2)) return false;
  drag.Move(w / 2, h / 2, true);
  drag.Tick(0);
  if (drag.busy() || data->time != 0) return false;

  // 在十字外逐一投影工具零件的中心，至少一个可见零件须能由真实网格拾取。
  const auto cam = mjv_averageCamera(scene.camera, scene.camera + 1);
  const gtsam::Vector3 eye(cam.pos[0], cam.pos[1], cam.pos[2]);
  const gtsam::Vector3 up(cam.up[0], cam.up[1], cam.up[2]);
  const gtsam::Vector3 fwd(cam.forward[0], cam.forward[1], cam.forward[2]);
  const auto right = fwd.cross(up);
  const double pixel_angle = 2 * std::tan(model->vis.global.fovy * kDeg / 2) / h;
  const int tool = model->site_bodyid[mj_name2id(model, mjOBJ_SITE, "p10_flange_center")];
  bool tool_selected = false;
  for (int g = 0; g < model->ngeom && !tool_selected; ++g) {
    if (model->geom_bodyid[g] != tool) continue;
    const gtsam::Vector3 rel = Eigen::Map<const gtsam::Vector3>(data->geom_xpos + 3 * g) - eye;
    const double scale = pixel_angle * rel.dot(fwd);
    if (scale <= 0) continue;
    const double x = w / 2 + rel.dot(right) / scale, y = h / 2 - rel.dot(up) / scale;
    if (std::hypot(x - w / 2, y - h / 2) > 20 && drag.Begin(scene, opt, w, h, x, y)) {
      drag.Move(x, y, true);
      tool_selected = true;
    }
  }
  if (!tool_selected) return false;

  // 在第一个请求正在后台求解时移动并松手。最后应跟踪第二个目标。
  if (!drag.Begin(scene, opt, w, h, w / 2, h / 2)) return false;
  drag.Move(w / 2 - 5, h / 2, false);
  drag.Tick(0);
  constexpr double dx = 8, dy = -3;
  drag.Move(w / 2 + dx, h / 2 + dy, true);
  auto finish = [&] {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    do {
      drag.Tick(0.025);
      if (std::chrono::steady_clock::now() > deadline) return false;
      if (drag.busy()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (drag.busy());
    return true;
  };
  if (!finish()) return false;
  const double mpp = camera.distance * pixel_angle;
  const gtsam::Point3 expected = home.translation() + mpp * (dx * right - dy * up);
  const auto actual = station.ReadTipPose();
  const double ep = (actual.translation() - expected).norm();
  const double er = home.rotation().localCoordinates(actual.rotation()).norm();
  std::printf("Tool tip drag from CAD home: %.3f mm, %.4f deg\n", ep * 1000, er / kDeg);
  if (data->time <= 0 || ep > 0.001 || er > 0.002) return false;

  // 按住左键时也要有实际运动。随后拖到工作空间外，拒绝目标并保持关节角。
  station.Reset();
  if (!drag.Begin(scene, opt, w, h, w / 2, h / 2)) return false;
  drag.Move(w / 2 + dx, h / 2 + dy, false);
  if (!finish() || (station.ReadTipPose().translation() - expected).norm() > 0.001) return false;
  const gtsam::Vector before_rejection = station.ReadPosition();
  drag.Move(w * 2, h / 2, true);
  if (!finish() || station.ReadPosition() != before_rejection) return false;

  // 用户已松手，感知在求解期间发布相同内容的新快照。旧解必须丢弃，
  // 拖拽控制器随后从实测位置重新求解并走到刚才的目标。
  station.Reset();
  if (!drag.Begin(scene, opt, w, h, w / 2, h / 2)) return false;
  drag.Move(w / 2 + dx, h / 2 + dy, true);
  drag.Tick(0);
  station.collision().SetExternalSdf(*station.collision().Snapshot().field);
  if (!finish() || (station.ReadTipPose().translation() - expected).norm() > 0.001) return false;
  station.collision().UseStationSdf();

  // Home / 点动取消后，即使后台任务稍后成功，也不能覆盖当前关节状态。
  station.Reset();
  if (!drag.Begin(scene, opt, w, h, w / 2, h / 2)) return false;
  drag.Move(w / 2 + dx, h / 2, true);
  drag.Tick(0);
  drag.Cancel();
  return finish() && data->time == 0.0 && station.ReadPosition().isZero();
}

// 直接读取规划快照的同一网格。只在 mjvScene 添加装饰几何，不改变动力学。
// 红色为切片内已占据位置，黄色为距表面一个体素以内的位置。
void DrawSdfSlice(mjvScene& scene, const coll::SdfField& f, int z) {
  const int stride = std::max(1, (std::max(f.nx(), f.ny()) + 63) / 64);
  const mjtNum half[] = {0.45 * stride * f.cellSize(), 0.45 * stride * f.cellSize(),
                         0.04 * f.cellSize()};
  for (int y = 0; y < f.ny(); y += stride)
    for (int x = 0; x < f.nx(); x += stride) {
      const double d = f.at(x,y,z);
      if (d > f.cellSize() || scene.ngeom >= scene.maxgeom) continue;
      const float rgba[] = {1.f, d <= 0 ? .16f : .78f, .1f, .55f};
      const auto p = f.cellCenter(x,y,z);
      mjv_initGeom(&scene.geoms[scene.ngeom++], mjGEOM_BOX, half, p.data(), nullptr, rgba);
    }
}

// B 开启时淡化吸具外壳，使内部的球可见。scene 是本帧的绘制副本，
// 引用（&）让这里直接改这帧的颜色；下一帧 updateScene 会恢复 CAD 材质。
int DrawStationSpheres(const mjModel& model, const mjData& data, int tool_body,
                       const gpmp2::ArmModel& arm, collviz::CollisionSpheresViz& spheres,
                       mjvScene& scene) {
  if (!spheres.visible()) return 0;
  const int first_sphere = scene.ngeom;
  for (int i = 0; i < first_sphere; ++i) {
    auto& geom = scene.geoms[i];
    if (geom.objtype == mjOBJ_GEOM && model.geom_bodyid[geom.objid] == tool_body) {
      geom.rgba[3] = 0.05f;
      geom.transparent = 1;
    }
  }
  const int drawn = spheres.render(&model, &data, &scene, 0.18f);
  for (int i = 0; i < drawn; ++i) {
    if (arm.sphere_link_id(i) == kAxes - 1 && arm.sphere_radius(i) > 0) {
      auto& ball = scene.geoms[first_sphere + i];
      ball.rgba[3] = 1.0f;
      ball.transparent = 0;
    }
  }
  return drawn;
}

// 高亮发生环境碰撞的候选球。规划失败时手臂可能还在起点，因此球心使用
// 检测时保存的世界坐标；与当前姿态的连杆球一起显示。
void DrawRejectedSphere(mjvScene& scene, const p10::RejectedSphere& sphere) {
  if (scene.ngeom >= scene.maxgeom) return;
  // 边缘查询点的数学半径为零，失败时用一个 2 mm 标记显示它的位置。
  const double radius = std::max(0.002, sphere.radius);
  const mjtNum size[3] = {radius, radius, radius};
  const float color[4] = {1.f, .02f, .80f, .85f};
  auto& geom = scene.geoms[scene.ngeom++];
  mjv_initGeom(&geom, mjGEOM_SPHERE, size, sphere.center.data(), nullptr, color);
  geom.category = mjCAT_DECOR;
  geom.transparent = 1;
}

// 规划的吸盘末端轨迹，不管成功还是失败都能画出来直观看出「它想怎么走」。
// 相邻支撑点间用细线段连起来，颜色由调用方指定（成功/失败用不同色区分，
// 也和上面的洋红拒绝球区分开）。
void DrawPath(mjvScene& scene, const std::vector<gtsam::Point3>& path, const float color[4]) {
  constexpr double kWidth = 0.004;
  for (size_t i = 1; i < path.size() && scene.ngeom < scene.maxgeom; ++i) {
    auto& geom = scene.geoms[scene.ngeom++];
    mjv_connector(&geom, mjGEOM_CAPSULE, kWidth, path[i - 1].data(), path[i].data());
    std::copy(color, color + 4, geom.rgba);
    geom.category = mjCAT_DECOR;
    geom.transparent = 1;
  }
}

// 对每个运动 CAD 零件分别抽取三角面的顶点、边中点和面内点；
// 只允许所属连杆的球覆盖该点，避免相邻连杆在零位偶然重叠掩盖漏包。
bool CheckSphereFit(const p10::CollisionSnapshot& snapshot, const mjData& data,
                    const std::vector<gtsam::Point3>& centers) {
  const auto& model = *snapshot.model;
  const auto& arm = *snapshot.arm;
  int samples = 0;
  size_t body_spheres = 0;
  for (size_t link = 0; link < snapshot.bodies.size(); ++link) {
    std::vector<size_t> spheres;
    const double max_radius = link == kAxes - 1 ? 0.060 : 0.125;
    for (size_t i = 0; i < centers.size(); ++i) {
      if (arm.sphere_link_id(i) != link) continue;
      const double r = arm.sphere_radius(i);
      if (!std::isfinite(r) || r < 0 || r > max_radius || (r == 0 && link != kAxes - 1)) return false;
      spheres.push_back(i);
    }
    const int b = snapshot.bodies[link];
    if (spheres.empty()) return false;
    Eigen::AlignedBox3d tool_extent;
    const Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> rotation(data.xmat + 9*b);
    const Eigen::Map<const gtsam::Point3> origin(data.xpos + 3*b);
    if (link == kAxes - 1) {
      // 独立从底板、吸嘴的 CAD 顶点读尺寸，在工具坐标系检验真实绘制的球。
      const int plate_mesh = mj_name2id(&model, mjOBJ_MESH, "part_026");
      const int nozzle_mesh = mj_name2id(&model, mjOBJ_MESH, "part_042");
      Eigen::AlignedBox3d plate;
      double tip = std::numeric_limits<double>::infinity();
      for (int g = model.body_geomadr[b]; g < model.body_geomadr[b] + model.body_geomnum[b]; ++g) {
        const int mesh = model.geom_dataid[g];
        if (mesh != plate_mesh && mesh != nozzle_mesh) continue;
        for (int j = 0; j < model.mesh_vertnum[mesh]; ++j) {
          const float* v = model.mesh_vert + 3 * (model.mesh_vertadr[mesh] + j);
          const mjtNum vertex[] = {v[0], v[1], v[2]};
          gtsam::Point3 world;
          mju_mulMatVec3(world.data(), data.geom_xmat + 9*g, vertex);
          mju_addTo3(world.data(), data.geom_xpos + 3*g);
          const gtsam::Point3 local = rotation.transpose() * (world - origin);
          if (mesh == plate_mesh) plate.extend(local);
          else tip = std::min(tip, local.z());
        }
      }
      if (plate.isEmpty() || !std::isfinite(tip)) return false;
      int pad_balls = 0;
      double side_gap = std::numeric_limits<double>::infinity();
      for (const auto& group : *snapshot.tool) tool_extent.extend(group.bounds);
      for (size_t i : spheres) {
        const gtsam::Point3 p = rotation.transpose() * (centers[i] - origin);
        const double r = arm.sphere_radius(i);
        if ((p.array() - r < tool_extent.min().array() - 1e-7).any() ||
            (p.array() + r > tool_extent.max().array() + 1e-7).any()) return false;
        if (r == 0) continue;
        for (int axis : {0, 1})
          side_gap = std::min({side_gap, p[axis] - r - plate.min()[axis],
                               plate.max()[axis] - p[axis] - r});
        const double face_gap = p.z() - r - tip;
        if (face_gap < 0.0019) return false;
        if (face_gap < 0.003 && r >= 0.05) ++pad_balls;
      }
      if (pad_balls != 14 || side_gap < 0.0019) return false;
      const auto points = std::count_if(spheres.begin(), spheres.end(),
          [&](size_t i) { return arm.sphere_radius(i) == 0; });
      if (points == 0 || points == static_cast<int>(spheres.size())) return false;
      std::printf("J6: %d pad spheres, %zu neck spheres, %d rim points, side gap %.2f mm\n",
                  pad_balls, spheres.size() - points - pad_balls, static_cast<int>(points), side_gap * 1000);
    } else {
      std::printf("J%zu: %zu link spheres\n", link + 1, spheres.size());
      body_spheres += spheres.size();
    }
    for (int g = model.body_geomadr[b]; g < model.body_geomadr[b] + model.body_geomnum[b]; ++g) {
      const int mesh = model.geom_dataid[g];
      const int count = model.mesh_facenum[mesh];
      for (int f = 0; f < count; f += std::max(1, count / 24)) {
        const int* face = model.mesh_face + 3 * (model.mesh_faceadr[mesh] + f);
        std::array<gtsam::Point3, 3> v;
        for (int j = 0; j < 3; ++j) {
          const float* vertex = model.mesh_vert + 3 * (model.mesh_vertadr[mesh] + face[j]);
          const mjtNum local[] = {vertex[0], vertex[1], vertex[2]};
          mju_mulMatVec3(v[j].data(), data.geom_xmat + 9 * g, local);
          mju_addTo3(v[j].data(), data.geom_xpos + 3 * g);
        }
        const std::array<gtsam::Point3, 3> points = {
            v[0], (v[0] + v[1]) / 2, (v[0] + v[1] + v[2]) / 3};
        for (const auto& p : points) {
          bool covered = false;
          if (link == kAxes - 1) {
            // 吸具大球之间的间隙及底板锐边由占用小格保护。
            const gtsam::Point3 local = rotation.transpose() * (p - origin);
            for (const auto& group : *snapshot.tool) {
              if (group.bounds.exteriorDistance(local) > 1e-7) continue;
              for (const auto& cell : group.cells)
                if (cell.exteriorDistance(local) <= 1e-7) { covered = true; break; }
              if (covered) break;
            }
          } else {
            covered = std::any_of(spheres.begin(), spheres.end(), [&](size_t i) {
              return mju_dist3(centers[i].data(), p.data()) <= arm.sphere_radius(i) + 1e-7;
            });
          }
          if (!covered) {
            std::fprintf(stderr, "Uncovered CAD sample: J%zu, geom %d, face %d\n", link + 1, g, f);
            return false;
          }
          ++samples;
        }
      }
    }
  }
  std::printf("Link spheres and tool cells cover %d CAD vertex, edge and face samples\n", samples);
  // 兼顾覆盖率和球数，避免恢复成一个占用格对应一个球的密集布局。
  return samples > 0 && body_spheres <= 400;
}

// 无窗口复测拖拽。加载模型和构建场景不计时，计入轨迹预览点生成。
void BenchmarkDetour(p10::Station& station, const gtsam::Vector& start) {
  const auto scene = station.collision().Snapshot();
  const auto& arm = *scene.arm;
  const auto limits = station.PositionLimits();
  const gtsam::Vector speed = gtsam::Vector::Constant(kAxes, mjPI / 6);
  const gtsam::Pose3 target(p10::FlangePose(arm, start).rotation(),
                            gtsam::Point3(-0.0511872, 0.918228, 0.410305));
  for (int run = 1; run <= 3; ++run) {
    const auto begin = std::chrono::steady_clock::now();
    const auto path = p10::JointTrajectory::ToPose(
        arm, start, target, speed, 2 * speed, limits, &scene, true);
    const auto points = path.TipPath(arm);
    const auto elapsed = std::chrono::steady_clock::now() - begin;
    std::printf("detour %d: %.2f ms, motion %.5f s, tip %.6f %.6f %.6f m\n",
                run, std::chrono::duration<double, std::milli>(elapsed).count(),
                path.duration(), points.back().x(), points.back().y(), points.back().z());
    std::fflush(stdout);
  }
}

}  // namespace

int main(int argc, char** argv) try {
  bool check = false, check_collision = false, inspect_base = false, full_detail = false;
  std::string layout;
  std::string sdf_file;
  bool show_sdf = false, show_spheres = false;
  bool benchmark = false;
  gtsam::Vector start_q(kAxes);
  start_q << 2.2569200832, 1.69163582464, -0.754366926584,
      1.35249474324e-06, -0.937269899207, -2.25691865471;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--full-detail") full_detail = true;
    else if (arg == "--inspect-base") inspect_base = true;
    else if (arg == "--check") check = true;
    else if (arg == "--check-collision") check_collision = true;
    else if (arg == "--benchmark-detour") benchmark = true;
    else if (arg == "--start-q" && i + kAxes < argc) {
      for (int j = 0; j < kAxes; ++j) start_q[j] = std::stod(argv[++i]);
    }
    else if (arg == "--boxes" && i + 1 < argc) layout = argv[++i];
    else if (arg == "--sdf" && i + 1 < argc) sdf_file = argv[++i];
    else if (arg == "--show-sdf") show_sdf = true;
    else if (arg == "--show-spheres") show_spheres = true;
    else {
      std::fprintf(stderr, "Usage: p10_station_test [--check | --check-collision | --inspect-base | "
                           "--benchmark-detour [--start-q q1 q2 q3 q4 q5 q6]] [--full-detail] "
                           "[--boxes layout.csv] [--sdf world.txt] [--show-sdf] [--show-spheres]\n");
      return 2;
    }
  }
  if (check && inspect_base) {
    std::fprintf(stderr, "--check and --inspect-base select different modes\n");
    return 2;
  }
  p10::Station station(layout.empty() ? p10::LoadStationModel(full_detail) :
      p10::CompileBoxScene(MUJOCO_TEST_MODEL_DIR "/p10_station.xml", full_detail,
                           p10::ReadBoxLayout(layout)));
  auto* model = station.model();
  if (!sdf_file.empty()) station.collision().SetExternalSdf(p10::ReadExternalSdf(sdf_file));
  if (benchmark) {
    BenchmarkDetour(station, start_q);
    return 0;
  }
  auto* data = station.data();
  // 用规划器的球模型和六轴实际反馈绘制，箱体自由关节不参与球心计算。
  collviz::CollisionSpheresViz spheres;
  std::array<int, kAxes> joint_addresses;
  for (int i = 0; i < kAxes; ++i) {
    const int joint = mj_name2id(model, mjOBJ_JOINT, kJointNames[i]);
    joint_addresses[i] = model->jnt_qposadr[joint];
  }
  spheres.init(station.collision().arm(), model, joint_addresses.data(), kAxes, "world");
  spheres.setVisible(show_spheres);
  const int tool_body = mj_name2id(model, mjOBJ_BODY, "p10_link6");
  // 按摆放实例累计三角形。同一吸嘴网格在磁盘上只存一份，
  // 多次摆放仍会增加绘制负荷，这个数用于比较两种精度的场景规模。
  long long triangles = 0;
  for (int g = 0; g < model->ngeom; ++g) {
    if (model->geom_type[g] == mjGEOM_MESH)
      triangles += model->mesh_facenum[model->geom_dataid[g]];
  }
  std::printf("%lld mesh triangles across placed instances\n", triangles);
  if (check_collision) {
    // 独立运行控制链回归，允许用户改变托盘/输送机布局后继续验证碰撞逻辑。
    const auto snapshot = station.collision().Snapshot();
    mjvScene overlay;
    mjv_defaultScene(&overlay);
    mjv_makeScene(model, &overlay, 8192);
    mjvCamera test_camera;
    mjv_defaultFreeCamera(model, &test_camera);
    mjvOption test_options;
    mjv_defaultOption(&test_options);
    mjv_updateScene(model, data, &test_options, nullptr, &test_camera, mjCAT_ALL, &overlay);
    const int cad_count = overlay.ngeom;
    DrawSdfSlice(overlay, *snapshot.field, 0);
    const int first_sphere = overlay.ngeom;
    const int slice_count = first_sphere - cad_count;
    spheres.setVisible(false);
    const bool hidden = DrawStationSpheres(*model, *data, tool_body, *snapshot.arm, spheres, overlay) == 0;
    spheres.toggle();
    const int drawn = DrawStationSpheres(*model, *data, tool_body, *snapshot.arm, spheres, overlay);
    std::vector<gtsam::Point3> expected;
    snapshot.arm->sphereCenters(station.ReadPosition(), expected);
    bool spheres_ok = hidden && drawn == static_cast<int>(expected.size());
    int faded = 0;
    for (int i = 0; i < cad_count; ++i) {
      const auto& g = overlay.geoms[i];
      if (g.objtype != mjOBJ_GEOM || model->geom_bodyid[g.objid] != tool_body) continue;
      spheres_ok = spheres_ok && g.rgba[3] <= 0.05f && g.transparent;
      ++faded;
    }
    spheres_ok = spheres_ok && faded > 0;
    for (int i = 0; spheres_ok && i < drawn; ++i) {
      const auto& g = overlay.geoms[first_sphere + i];
      spheres_ok = g.type == mjGEOM_SPHERE &&
          (Eigen::Map<const Eigen::Vector3f>(g.pos).cast<double>() - expected[i]).norm() < 1e-6 &&
          std::abs(g.size[0] - snapshot.arm->sphere_radius(i)) < 1e-6;
      if (snapshot.arm->sphere_link_id(i) == kAxes - 1 && snapshot.arm->sphere_radius(i) > 0)
        spheres_ok = spheres_ok && g.rgba[3] == 1.0f && !g.transparent;
    }
    std::printf("Collision spheres: %zu, SDF: %d x %d x %d, slice markers: %d\n",
                snapshot.arm->nr_body_spheres(),snapshot.field->nx(),snapshot.field->ny(),
                snapshot.field->nz(),slice_count);
    mjv_freeScene(&overlay);
    const bool ok = spheres_ok && CheckSphereFit(snapshot, *data, expected) &&
                    CheckArmJog(station) && CheckFlangeDrag(station);
    std::puts(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
  }
  if (check) {
    // CAD 抽检使用初始装配位姿。逐轴与拖拽检查随后各自修改仿真状态。
    const bool ok = CheckBoxes(station, layout.empty() ? MUJOCO_TEST_MODEL_DIR "/p10_boxes.csv" : layout) &&
                    checkAssembly(model, data) && checkBaseCover(model) &&
                    checkCadSamples(model, data) && checkMeshWinding(model, data) &&
                    checkJoints(model, data) && CheckArmJog(station) && CheckFlangeDrag(station);
    std::puts(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
  }

  pickplace::MjGlViewer viewer;
  if (!viewer.open(1280, 900, "P1.0 | Depalletizing station")) {
    std::fprintf(stderr, "Could not open GLFW viewer\n");
    return 1;
  }
  viewer.makeScene(model);
  std::printf("OpenGL renderer: %s\n", reinterpret_cast<const char*>(glGetString(GL_RENDERER)));
  // 开放薄片需要双面显示。轻量模式省去阴影绘制，肩部近景关闭阴影
  // 也便于看清灰色支架下的蓝色护罩。
  viewer.scene().flags[mjRND_CULL_FACE] = 0;
  if (!full_detail || inspect_base) viewer.scene().flags[mjRND_SHADOW] = 0;
  auto& camera = viewer.camera();
  mjv_defaultFreeCamera(model, &camera);
  camera.distance = inspect_base ? 2.0 : 8.2;
  camera.azimuth = inspect_base ? 236 : 145;
  camera.elevation = -23;
  if (inspect_base) {
    const mjtNum shoulder_view[3] = {-0.23, 0.04, 1.67};
    mju_copy3(camera.lookat, shoulder_view);
  }
  for (const auto& controller : station.controls().controllers()) {
    std::printf("Hardware %s:", controller.hardware().name().c_str());
    for (const auto& joint : controller.hardware().joints()) std::printf(" %s", joint.c_str());
    std::puts("");
  }
  const auto& arm = station.controls().controller(p10::kArmDevice).hardware();
  ArmJog jog(station);
  p10::FlangeDrag drag(station);  //实例化 drag 
  viewer.setLeftDragHandlers(
      [&](double x, double y) {
        const auto p = FramebufferPointer(viewer.window(), x, y);
        return drag.Begin(viewer.scene(), viewer.options(), p.width, p.height, p.x, p.y);
      },
      [&](double x, double y, bool release) {
        const auto p = FramebufferPointer(viewer.window(), x, y);
        if (p.width > 0 && p.height > 0) drag.Move(p.x, p.y, release);
        else drag.Cancel();
      });
  int selected = 0;
  double last_time = glfwGetTime();
  double cargo_elapsed = 0.0;
  double slice_height = 0.3;
  bool s_down = false, b_down = false, page_down = false;
  std::string blocked;
  std::optional<p10::RejectedSphere> blocked_sphere;
  while (!viewer.shouldClose() && glfwGetKey(viewer.window(), GLFW_KEY_ESCAPE) != GLFW_PRESS) {
    GLFWwindow* window = viewer.window();
    const double now = glfwGetTime();
    // 按实际经过的秒数积分 20°/s。单帧最多计入 0.25 s，避免窗口
    // 短暂停顿后一次按键产生超过 5° 的角度跳变。
    const double dt = std::min(now - last_time, 0.25);
    last_time = now;
    for (int j = 0; j < kAxes; ++j)
      if (glfwGetKey(window, GLFW_KEY_1 + j) == GLFW_PRESS) selected = j;
    const int direction = (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS) -
                          (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS);
    const bool s = glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS;
    if (s && !s_down) show_sdf = !show_sdf;
    s_down = s;
    const bool b = glfwGetKey(window, GLFW_KEY_B) == GLFW_PRESS;
    if (b && !b_down) spheres.toggle();
    b_down = b;
    try {
      if (glfwGetKey(window, GLFW_KEY_HOME) == GLFW_PRESS) {
        drag.Cancel();
        jog.Reset();
        station.Reset();
        cargo_elapsed = 0.0;
        blocked.clear();
      } else {
        if (direction) drag.Cancel();
        const bool jogged = jog.Tick(selected, direction, dt);
        const bool was_busy = drag.busy();
        if (!jog.active()) drag.Tick(jogged ? 0.0 : dt);
        if (jogged || drag.busy()) blocked.clear();
        if (blocked.empty() && !jogged && !was_busy && !drag.busy() && CargoNeedsSteps(model, data)) {
          cargo_elapsed += dt;
          while (cargo_elapsed >= model->opt.timestep) {
            station.controls().Step();
            cargo_elapsed -= model->opt.timestep;
          }
          mj_forward(model, data);
        } else {
          cargo_elapsed = 0.0;
        }
      }
    } catch (const p10::CollisionError& e) {
      // 候选物理步已回滚。取消拖拽与点动，保留画面供检查或反向点动。
      drag.Cancel();
      jog.Reset();
      blocked = e.what();
      blocked_sphere = e.sphere;
    }
    viewer.updateScene(model, data);
    const auto& rejected = blocked.empty() ? drag.rejectedSphere() : blocked_sphere;
    if (spheres.visible()) {
      DrawStationSpheres(*model, *data, tool_body, station.collision().arm(), spheres, viewer.scene());
      if (rejected) DrawRejectedSphere(viewer.scene(), *rejected);
    }
    // 规划的候选/执行路径，不依赖 B 键的球体可视化开关，拖拽就直接看得到。
    // 青色＝失败时的候选路径，绿色＝正在执行的成功路径。
    if (blocked.empty() && drag.failedPath()) {
      const float kFailColor[4] = {.15f, .85f, .95f, .55f};
      DrawPath(viewer.scene(), *drag.failedPath(), kFailColor);
    }
    if (blocked.empty() && drag.plannedPath()) {
      const float kPlanColor[4] = {.25f, .95f, .35f, .55f};
      DrawPath(viewer.scene(), *drag.plannedPath(), kPlanColor);
    }
    std::string slice_info;
    if (show_sdf) {
      const auto f = station.collision().Snapshot().field;
      int z = std::clamp(static_cast<int>(std::round((slice_height - f->origin().z()) /
                                                     f->cellSize())), 0, f->nz()-1);
      const int page = (glfwGetKey(window, GLFW_KEY_PAGE_UP) == GLFW_PRESS) -
                       (glfwGetKey(window, GLFW_KEY_PAGE_DOWN) == GLFW_PRESS);
      if (page && !page_down) z = std::clamp(z + page, 0, f->nz()-1);
      page_down = page != 0;
      slice_height = f->cellCenter(0,0,z).z();
      DrawSdfSlice(viewer.scene(), *f, z);
      slice_info = "\nSDF slice z=" + std::to_string(slice_height) + " m | PgUp/PgDn";
    }
    const mjrRect viewport = viewer.render();
    drag.Draw(viewer.scene(), viewport);
    char hud[640];
    std::snprintf(hud, sizeof(hud),
        "%s  %+.1f deg   |   %s\nLeft-drag yellow + or suction tool   |   Green + target\n"
        "1-6: select | Left/Right: jog | Home: reset | S: SDF | B: spheres %s%s%s",
        arm.joints()[selected].c_str(), arm.state().position[selected] / kDeg,
        blocked.empty() ? drag.status().c_str() : blocked.c_str(), spheres.visible() ? "ON" : "OFF",
        spheres.visible() && rejected ? "\nMagenta: rejected candidate sphere" : "", slice_info.c_str());
    viewer.overlay(viewport, hud);
    glfwSwapBuffers(window);
    if (jog.active() || drag.busy() || (blocked.empty() && CargoNeedsSteps(model, data))) {
      glfwPollEvents();
    } else if (!viewer.shouldClose()) {
      // 空闲时阻塞等待键盘、鼠标或窗口事件。唤醒后重设计时基准，
      // 避免用户在静止画面上停留的时间被累加到下一次点动。
      glfwWaitEvents();
      last_time = glfwGetTime();
    }
  }
  viewer.close();
  return 0;
} catch (const std::exception& error) {
  std::fprintf(stderr, "%s\n", error.what());
  return 1;
}
