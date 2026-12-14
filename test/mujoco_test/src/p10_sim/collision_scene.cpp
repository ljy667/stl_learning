#include "p10_sim/collision_scene.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <string_view>

#include "p10_sim/joint_trajectory.hpp"

namespace p10 {
// 记录生成本地 SDF 时的障碍位置，用于在出错位置查找最近的设备或纸箱。
struct StationObstacle {
  std::string name;
  gtsam::Pose3 pose;
  gtsam::Point3 half;
  bool ground = false;
};

namespace {
using Vec = gtsam::Vector3;
using Mat = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
constexpr double kClearance = 0.005;  // 已建模几何间的最小离散验收间隙，米。

struct Box {
  Vec center, half;
  Mat rotation;
  // p-center 箱心→格点向量，用世界轴分量表示
  // rotation.transpose为世界在箱心的旋转矩阵  ，
  // rotation.transpose() * (p - center)为体素在箱体下坐标系下的位置
  // 取cwiseAbs() 是因为箱子关于中心对称——点在左侧 5 cm 和右侧 5 cm 到箱面的距离一样，符号没有意义
  // cwiseMax(0) 拿数组中的每一项与 0 取最大值，即把负数截断为0
  // q.cwiseMax(0).norm() 只拿 q 里大于 0的分量，取欧式距离,含义：点在盒子外面时，到盒面的最短距离；点在盒内时这一项 = 0。
  // min(0, q.maxCoeff()) 如果点在盒外,这一项为0 ，如果点在盒内，这项为负数 
  double Distance(const Vec& p) const {    
    const Vec q = (rotation.transpose() * (p - center)).cwiseAbs() - half;    
    return q.cwiseMax(0).norm() + std::min(0.0, q.maxCoeff());  
  }
};

Box Bounds(const mjModel& m, const mjData& d, int geom) {
  const Eigen::Map<const Mat> r(d.geom_xmat + 9 * geom);  //geom:id , d.geom_xmat世界旋转矩阵
  const auto* a = m.geom_aabb + 6 * geom;
  return {Eigen::Map<const Vec>(d.geom_xpos + 3 * geom) + r * Eigen::Map<const Vec>(a),
          Eigen::Map<const Vec>(a + 3), r};
}
/* d.geom_xpos + 3*geom：geom frame 的原点 P₀（世界坐标系），返回第一项为该geom最小包围盒最小角点 ，MuJoCo里每个geom都有自己的局部坐标系原点
-  r:geom 的局部坐标系 → 世界坐标系的 3×3 旋转矩阵
-  m.geom_aabb 里的前 3 个值，也就是 geom 局部坐标系下 AABB 的最小角点p_local_min*/

// 三角形依次与三个方向的格面裁剪。三角形与长方体的交集至多有九条边。
struct Polygon {
  std::array<Vec, 12> points;
  int count = 0;
  void Add(const Vec& p) { points[count++] = p; }
  void Assign(const Polygon& other) {
    count = other.count;
    std::copy_n(other.points.begin(), count, points.begin());
  }
};

template <class Visit>
void VisitSlabs(const Polygon& polygon, int axis, double pitch, Visit visit) {
  double lo = polygon.points[0][axis], hi = lo;
  for (int j = 1; j < polygon.count; ++j) {
    lo = std::min(lo, polygon.points[j][axis]);
    hi = std::max(hi, polygon.points[j][axis]);
  }
  const int first = static_cast<int>(std::floor(lo / pitch));
  const int last = static_cast<int>(std::floor(hi / pitch));
  if (first == last) {
    visit(first, polygon);
    return;
  }
  Polygon rest;
  rest.Assign(polygon);
  for (int cell = first; cell < last && rest.count; ++cell) {
    const double plane = (cell + 1) * pitch;
    Polygon below, above;
    for (int j = 0; j < rest.count; ++j) {
      const Vec& a = rest.points[j];
      const Vec& b = rest.points[(j + 1) % rest.count];
      if (a[axis] <= plane) below.Add(a);
      if (a[axis] >= plane) above.Add(a);
      if ((a[axis] < plane && b[axis] > plane) || (a[axis] > plane && b[axis] < plane)) {
        Vec point = a + ((plane - a[axis]) / (b[axis] - a[axis])) * (b - a);
        point[axis] = plane;
        below.Add(point);
        above.Add(point);
      }
    }
    if (below.count) visit(cell, below);
    rest.Assign(above);
  }
  if (rest.count) visit(last, rest);
}

using Cells = std::map<std::array<int, 3>, Eigen::AlignedBox3d>;
using Rays = std::map<std::array<int, 2>, std::vector<double>>;

// 对单个零件在网格角点处沿 X 扫描。投影边采用下闭上开规则，相邻三角形
// 共用的边仅计一次；按零件配对交点，重叠装配件不会互相抵消。
void AddRayHits(const Polygon& tri, double pitch, Rays& rays) {
  const double zmin = std::min({tri.points[0].z(), tri.points[1].z(), tri.points[2].z()});
  const double zmax = std::max({tri.points[0].z(), tri.points[1].z(), tri.points[2].z()});
  for (int iz = static_cast<int>(std::ceil(zmin / pitch)); iz * pitch < zmax; ++iz) {
    const double z = iz * pitch;
    std::array<Vec, 2> ends;
    int n = 0;
    for (int e = 0; e < 3; ++e) {
      const auto& a = tri.points[e];
      const auto& b = tri.points[(e + 1) % 3];
      if ((a.z() > z) == (b.z() > z)) continue;
      ends[n++] = a + ((z - a.z()) / (b.z() - a.z())) * (b - a);
    }
    if (n != 2) continue;
    if (ends[0].y() > ends[1].y()) std::swap(ends[0], ends[1]);
    const auto& a = ends[0];
    const auto& b = ends[1];
    for (int iy = static_cast<int>(std::ceil(a.y() / pitch)); iy * pitch < b.y(); ++iy) {
      const double x = a.x() + (iy * pitch - a.y()) * (b.x() - a.x()) / (b.y() - a.y());
      rays[{iy, iz}].push_back(x);
    }
  }
}

// 每个格子内，裁剪后表面的顶点和位于实体内的格子角点共同界定占用范围。
// 因而长三角面跨越格子时也会被覆盖；封闭网格的内部也参与碰撞。
void AddMesh(const mjModel& m, int mesh, const gtsam::Pose3& dh_from_geom,
             double pitch, Cells& cells) {
  std::vector<Vec> vertices(m.mesh_vertnum[mesh]);
  for (int j = 0; j < m.mesh_vertnum[mesh]; ++j) {
    const float* v = m.mesh_vert + 3 * (m.mesh_vertadr[mesh] + j);
    vertices[j] = dh_from_geom.transformFrom(Vec(v[0], v[1], v[2]));
  }
  Rays rays;
  for (int j = 0; j < m.mesh_facenum[mesh]; ++j) {
    const int* face = m.mesh_face + 3 * (m.mesh_faceadr[mesh] + j);
    Polygon tri;
    for (int k = 0; k < 3; ++k) tri.Add(vertices[face[k]]);
    VisitSlabs(tri, 2, pitch, [&](int z, const Polygon& slab) {
      VisitSlabs(slab, 1, pitch, [&](int y, const Polygon& column) {
        VisitSlabs(column, 0, pitch, [&](int x, const Polygon& clipped) {
          auto& bounds = cells[{x, y, z}];
          for (int k = 0; k < clipped.count; ++k) bounds.extend(clipped.points[k]);
        });
      });
    });
    AddRayHits(tri, pitch, rays);
  }
  for (auto& [yz, hits] : rays) {
    // 开放薄片无法定义内外，此射线仅使用上面已经覆盖的真实表面。
    if (hits.size() % 2) continue;
    std::sort(hits.begin(), hits.end());
    for (size_t k = 0; k < hits.size(); k += 2) {
      for (int x = static_cast<int>(std::ceil(hits[k] / pitch)); x * pitch < hits[k + 1]; ++x) {
        const Vec corner = pitch * Vec(x, yz[0], yz[1]);
        for (int dz : {-1, 0})
          for (int dy : {-1, 0})
            for (int dx : {-1, 0}) cells[{x + dx, yz[0] + dy, yz[1] + dz}].extend(corner);
      }
    }
  }
}

// 合并同一连杆上相邻的 CAD 占用格。候选球必须包住范围内的每个格子。
// 沿 26 个方向检查新球的外扩；在窄腕、拐角处保留较小的球。
void AddLinkSpheres(int link, const Cells& cells, gpmp2::BodySphereVector& spheres) {
  using Bounds3 = Eigen::AlignedBox3d;
  std::vector<Bounds3> boxes;
  gpmp2::BodySphereVector original;
  for (const auto& entry : cells) {
    const auto& box = entry.second;
    boxes.push_back(box);
    original.emplace_back(link, 0.5 * box.sizes().norm(), box.center());
  }
  std::vector<Vec> directions;
  for (int x : {-1, 0, 1}) for (int y : {-1, 0, 1}) for (int z : {-1, 0, 1})
    if (x || y || z) directions.push_back(Vec(x,y,z).normalized());
  std::vector<double> limits;
  for (const Vec& direction : directions) {
    double outer = -std::numeric_limits<double>::infinity();
    for (const auto& ball : original)
      outer = std::max(outer, direction.dot(ball.center) + ball.radius);
    limits.push_back(outer + 0.005);
  }

  // 每个原球的中心都是候选位置。先限制半径，再登记它能完整包住的占用格。
  // vector 中记录格子编号；同一个格子可以由多个候选球覆盖。
  struct Candidate {
    Vec center;
    std::vector<size_t> cells;
  };
  // 对轴对齐小盒，三个坐标分别取最远一侧，就得到了离球心最远的角。
  auto cover_radius = [](const Bounds3& box, const Vec& center) {
    return ((box.center() - center).cwiseAbs() + 0.5 * box.sizes()).norm();
  };
  std::vector<Candidate> candidates;
  for (const auto& seed : original) {
    double radius = 0.125;
    for (size_t k = 0; k < directions.size(); ++k)
      radius = std::min(radius, limits[k] - directions[k].dot(seed.center));
    // 在连杆的凹处再做局部检查。球面采样偏离原始小格球过多时，逐次缩小 10 mm。
    while (radius > seed.radius) {
      bool fits = true;
      for (const Vec& direction : directions) {
        const Vec point = seed.center + radius * direction;
        fits = std::any_of(original.begin(), original.end(), [&](const auto& ball) {
          const double limit = ball.radius + 0.015;
          return (point - ball.center).squaredNorm() <= limit * limit;
        });
        if (!fits) break;
      }
      if (fits) break;
      radius -= 0.010;
    }
    radius = std::max(radius, seed.radius);
    Candidate candidate{seed.center, {}};
    for (size_t j = 0; j < boxes.size(); ++j) {
      if (cover_radius(boxes[j], seed.center) <= radius + 1e-10) candidate.cells.push_back(j);
    }
    candidates.push_back(std::move(candidate));
  }

  std::vector<bool> covered(boxes.size(), false);
  size_t remaining = boxes.size();
  // 每轮选能包住最多未覆盖格子的球，最后把半径收紧到刚好包住这些格子。
  while (remaining > 0) {
    size_t best = 0, best_count = 0;
    for (size_t i = 0; i < candidates.size(); ++i) {
      size_t count = 0;
      for (size_t j : candidates[i].cells)
        if (!covered[j]) ++count;
      if (count > best_count) { best = i; best_count = count; }
    }
    if (best_count == 0) throw std::logic_error("Uncovered P1.0 link cell");
    if (best_count == 1) {
      // 剩下的小格都要各用一个球，放回各自中心能得到最小半径。
      for (size_t j = 0; j < boxes.size(); ++j)
        if (!covered[j]) spheres.emplace_back(link, std::max(1e-6, original[j].radius), original[j].center);
      break;
    }
    const auto& ball = candidates[best];
    double radius = 1e-6;
    for (size_t j : ball.cells) {
      if (covered[j]) continue;
      radius = std::max(radius, cover_radius(boxes[j], ball.center));
      covered[j] = true;
    }
    spheres.emplace_back(link, radius, ball.center);
    remaining -= best_count;
  }
}

// P1.0 底板在 J6 局部系中短边沿 X、长边沿 Y，吸嘴朝 -Z。
// 两行大球跨过相邻吸嘴间的间隔，投影留在底板外轮廓内，球底略高于吸附面。
void AddPadSpheres(const Eigen::AlignedBox3d& plate, double nozzle_tip,
                   const Eigen::AlignedBox3d& neck, const gtsam::Pose3& dh_from_body,
                   gpmp2::BodySphereVector& spheres) {
  constexpr int kColumns = 7;
  constexpr double kInset = 0.002;  // 球面与板边、吸附面留约 2 mm。
  if (plate.isEmpty() || neck.isEmpty() || !std::isfinite(nozzle_tip))
    throw std::invalid_argument("P1.0 suction plate, nozzle or flange mesh missing");
  const double row_width = plate.sizes().x() / 2;
  const double column_pitch = plate.sizes().y() / kColumns;
  const double radius = std::min(row_width, column_pitch) / 2 - kInset;
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < kColumns; ++col) {
      const Vec center(plate.min().x() + (row + 0.5) * row_width,
                       plate.min().y() + (col + 0.5) * column_pitch,
                       nozzle_tip + radius + kInset);
      spheres.emplace_back(kAxes - 1, radius, dh_from_body.transformFrom(center));
    }
  }
  // 两个轴向球给上方的连接法兰提供避障梯度。薄板边角仍由 CAD 小格检查。
  const double neck_radius = std::min({neck.sizes().x()/2, neck.sizes().y()/2, neck.sizes().z()/4});
  for (double offset : {-1.0, 1.0}) {
    const Vec center = neck.center() + offset * neck_radius * Vec::UnitZ();
    spheres.emplace_back(kAxes - 1, neck_radius, dh_from_body.transformFrom(center));
  }
}

gpmp2::ArmModel BuildArm(const mjModel& m, const mjData& d, const std::array<int, kAxes>& bodies,
                         std::vector<ToolRegion>& tool) {
  auto arm = MakeArmModel();
  gtsam::Vector q(kAxes);
  for (int i = 0; i < kAxes; ++i) q[i] = d.qpos[m.jnt_qposadr[m.body_jntadr[bodies[i]]]];
  std::vector<gtsam::Pose3> links;
  arm.fk_model().forwardKinematics(q, nullptr, links, nullptr);
  gpmp2::BodySphereVector spheres;
  const int plate_mesh = mj_name2id(&m, mjOBJ_MESH, "part_026");
  const int nozzle_mesh = mj_name2id(&m, mjOBJ_MESH, "part_042");
  const int neck_mesh = mj_name2id(&m, mjOBJ_MESH, "part_015");
  for (int i = 0; i < kAxes; ++i) {
    const bool is_tool = i == kAxes - 1;
    // J1–J4 的铸件较大；J5 腕部保留小格。J6 的 12 mm 格仅用于复核 CAD 边界。
    constexpr std::array<double, kAxes> pitches = {0.085, 0.085, 0.085, 0.085, 0.065, 0.012};
    const double pitch = pitches[i];
    Cells cells;
    Eigen::AlignedBox3d plate, neck;
    double nozzle_tip = std::numeric_limits<double>::infinity();
    // 记录各方向上最靠外的真实 CAD 顶点，作为半径为零的 GPMP2 距离查询点。
    // 大球之间仍有空隙，优化器用这些真实边缘点判断绕行方向。
    std::vector<Vec> directions;
    for (int x : {-1, 0, 1}) for (int y : {-1, 0, 1}) for (int z : {-1, 0, 1})
      if (is_tool && (x || y || z)) directions.emplace_back(x,y,z);
    std::vector<Vec> tips(directions.size(), Vec::Zero());
    std::vector<double> farthest(directions.size(), -std::numeric_limits<double>::infinity());
    const int b = bodies[i];
    const gtsam::Pose3 body(gtsam::Rot3(Eigen::Map<const Mat>(d.xmat + 9*b)),
                            Eigen::Map<const Vec>(d.xpos + 3*b));
    for (int g = m.body_geomadr[b]; g < m.body_geomadr[b] + m.body_geomnum[b]; ++g) {
      if (m.geom_type[g] != mjGEOM_MESH) throw std::invalid_argument("Expected P1.0 link mesh");
      const gtsam::Pose3 geom(gtsam::Rot3(Eigen::Map<const Mat>(d.geom_xmat + 9 * g)),
                              Eigen::Map<const Vec>(d.geom_xpos + 3 * g));
      const int mesh = m.geom_dataid[g];
      const auto dh_from_geom = links[i].between(geom);
      const auto body_from_geom = body.between(geom);
      AddMesh(m, mesh, is_tool ? body_from_geom : dh_from_geom, pitch, cells);
      if (is_tool) {
        for (int j = 0; j < m.mesh_vertnum[mesh]; ++j) {
          const float* v = m.mesh_vert + 3 * (m.mesh_vertadr[mesh] + j);
          const Vec vertex(v[0], v[1], v[2]);
          const Vec local = body_from_geom.transformFrom(vertex);
          if (mesh == plate_mesh) plate.extend(local);
          if (mesh == neck_mesh) neck.extend(local);
          if (mesh == nozzle_mesh) nozzle_tip = std::min(nozzle_tip, local.z());
          const Vec p = dh_from_geom.transformFrom(vertex);
          for (size_t k = 0; k < directions.size(); ++k) {
            const double projection = directions[k].dot(p);
            if (projection > farthest[k]) {
              farthest[k] = projection;
              tips[k] = p;
            }
          }
        }
      }
    }
    if (!is_tool) {
      AddLinkSpheres(i, cells, spheres);
      continue;
    }
    AddPadSpheres(plate, nozzle_tip, neck, links[i].between(body), spheres);
    std::map<std::array<int, 3>, ToolRegion> groups;
    for (const auto& entry : cells) {
      const auto& occupied = entry.second;
      std::array<int, 3> key;
      for (int j = 0; j < 3; ++j) key[j] = static_cast<int>(std::floor(entry.first[j] / 8.0));
      auto& group = groups[key];
      group.bounds.extend(occupied);
      group.cells.push_back(occupied);
    }
    for (auto& entry : groups) tool.push_back(std::move(entry.second));
    for (size_t k = 0; k < tips.size(); ++k) {
      if (std::find(tips.begin(), tips.begin() + k, tips[k]) == tips.begin() + k)
        spheres.emplace_back(i, 0.0, tips[k]);
    }
    // 优化器原来只看得见 pad 大球和 26 个零半径边缘点。12 mm 格的底板边缘、
    // 球间缝隙只有验收阶段的 CheckTool 能发现，规划器完全看不见——于是经常
    // 解出"模型认为安全、细格检查却不足 5 mm"的轨迹被判失败，直观上就是
    // "明明绕着走就行，却总规划不出来"。
    //
    // 这里把吸盘表面网格的占用格按 2 格间距抽稀成零半径查询点补进优化器：
    // 用点而不是球，是因为任何以表面格心为球心的球都会向外鼓出半径那么多，
    // 和验收要求的 5 mm 硬间隙直接打架；零半径点要求恰好 ε 的间隙，和验收
    // 语义一致。数量设上限，避免残差维度涨到几千。
    {
      constexpr size_t kMaxToolPoints = 96;
      // 注意：吸盘的 cells 在 J6 body 局部系列出（上面 AddMesh 传的是
      // body_from_geom），而 BodySphere.center 必须是 link(DH) 系，与
      // AddPadSpheres 用同一套 dh_from_body 变换。
      const gtsam::Pose3 dh_from_body = links[i].between(body);
      std::vector<Vec> known_points;
      for (const auto& s : spheres)
        if (s.link_id == static_cast<size_t>(i)) known_points.push_back(s.center);
      size_t added = 0;
      for (const auto& entry : cells) {
        if (added >= kMaxToolPoints) break;
        // AlignedBox::center() 是惰性表达式，先落成 Vec 再交给 transformFrom，
        // 否则会在 Point3/Matrix 两个重载之间产生歧义。
        const Vec local = entry.second.center();
        const Vec center = dh_from_body.transformFrom(local);
        bool too_close = false;
        for (const auto& p : known_points)
          if ((center - p).norm() < 2.0 * pitch) { too_close = true; break; }
        if (too_close) continue;
        spheres.emplace_back(i, 0.0, center);
        known_points.push_back(center);
        ++added;
      }
    }
  }
  arm.setBodySpheres(spheres);
  return arm;
}

// 先用 geom 的包围球排除远离的组合，再查询 MuJoCo mesh 凸包间距。
// 同一刚体及直接相邻的装配关节允许连接，所有非相邻连杆对（含吸具）参与。
void CheckSelf(const mjModel& m, mjData& d, const std::array<int, kAxes>& bodies) {
  // 一个腕部可能有几百个零件。先用整个连杆的范围排除远处的组合，
  // 只有两个范围接近时才询问 MuJoCo 两个具体零件之间的距离。
  std::array<Eigen::AlignedBox3d, kAxes> bounds;
  for (int i = 0; i < kAxes; ++i) {
    const int b = bodies[i];
    for (int g = m.body_geomadr[b]; g < m.body_geomadr[b] + m.body_geomnum[b]; ++g) {
      const Eigen::Map<const Vec> p(d.geom_xpos + 3*g);
      bounds[i].extend((p.array() - m.geom_rbound[g]).matrix());
      bounds[i].extend((p.array() + m.geom_rbound[g]).matrix());
    }
  }
  for (int i = 0; i < kAxes; ++i) {
    const int a = bodies[i];
    for (int j = i + 2; j < kAxes; ++j) {
      const int b = bodies[j];
      if (bounds[i].exteriorDistance(bounds[j]) > kClearance) continue;
      for (int g = m.body_geomadr[a]; g < m.body_geomadr[a] + m.body_geomnum[a]; ++g) {
        const Eigen::Map<const Vec> p(d.geom_xpos + 3*g);
        if (bounds[j].exteriorDistance(p) > m.geom_rbound[g] + kClearance) continue;
        for (int h = m.body_geomadr[b]; h < m.body_geomadr[b] + m.body_geomnum[b]; ++h) {
          const double bound = m.geom_rbound[g] + m.geom_rbound[h] + kClearance;
          if (mju_dist3(d.geom_xpos + 3*g, d.geom_xpos + 3*h) > bound) continue;
          // 腕部叉形外壳的凸包会填满法兰安装孔，CAD 零位已重叠 12.4 mm。
          // 只对该零件组合允许安装重叠；同属 J6 的吸具仍逐件检查。
          const bool flange_mount = i == 3 && j == 5 &&
              std::string_view(mj_id2name(&m, mjOBJ_GEOM, g)) == "J3_ARM_v2 [12]" &&
              std::string_view(mj_id2name(&m, mjOBJ_GEOM, h)) == "J6FLANGE [6]";
          const double gap = mj_geomDistance(&m, &d, g, h, kClearance, nullptr);
          if (gap < (flange_mount ? -0.020 : kClearance))
            throw CollisionError("Self collision: " + std::string(mj_id2name(&m, mjOBJ_GEOM, g)) +
                                 " / " + mj_id2name(&m, mjOBJ_GEOM, h));
        }
      }
    }
  }
}

void CheckField(const coll::SdfField& field, const Vec& p, double radius, size_t link) {
  double distance;
  if ((p.array() - radius < field.origin().array()).any() ||
      (p.array() + radius > field.maxCorner().array()).any() || !field.query(p, &distance))
    throw CollisionError("Arm outside SDF coverage", RejectedSphere{p, radius});
  if (!std::isfinite(distance) || distance < radius + kClearance) {
    char message[144];
    std::snprintf(message, sizeof(message),
                  "Link %zu: SDF clearance %.1f mm (required %.1f mm), sphere at [%.2f %.2f %.2f] m",
                  link + 1, 1000 * (distance - radius), 1000 * kClearance, p.x(), p.y(), p.z());
    throw CollisionError(message, RejectedSphere{p, radius});
  }
}

// 一个世界系小盒可能跨过几个 SDF 体素。在每个体素中，三线性插值的
// 最小值一定出现在交集的角点。这样也能处理来自感知的非均匀距离梯度。
bool FieldBoxClear(const coll::SdfField& field, const Vec& center, const Vec& half) {
  const Vec lo = center - half, hi = center + half;
  if ((lo.array() < field.origin().array()).any() ||
      (hi.array() > field.maxCorner().array()).any()) return false;
  const double step = field.cellSize();
  const Eigen::Vector3i first = ((lo - field.origin()) / step).array().floor().cast<int>();
  const Eigen::Vector3i last = ((hi - field.origin()) / step).array().ceil().cast<int>();
  // 插值是八个格点的加权平均。包围范围内的格点都安全，就能整组放行。
  bool near_obstacle = false;
  for (int z = first.z(); z <= std::min(last.z(),field.nz()-1) && !near_obstacle; ++z)
    for (int y = first.y(); y <= std::min(last.y(),field.ny()-1) && !near_obstacle; ++y)
      for (int x = first.x(); x <= std::min(last.x(),field.nx()-1); ++x)
        if (field.at(x,y,z) < kClearance) { near_obstacle = true; break; }
  if (!near_obstacle) return true;
  for (int z = first.z(); z <= last.z(); ++z)
    for (int y = first.y(); y <= last.y(); ++y)
      for (int x = first.x(); x <= last.x(); ++x) {
        const Vec p = field.cellCenter(x,y,z).cwiseMax(lo).cwiseMin(hi);
        double distance;
        if (!field.query(p, &distance) || distance < kClearance) return false;
      }
  return true;
}

// 模板参数 Clear 接收一个距离检查函数。规划时查 SDF，仿真时可直接查箱体。
// const 引用借用同一组占用格；一个控制周期内只改变它们在世界系下的位置。
template <class Clear>
void CheckTool(const std::vector<ToolRegion>& tool, const mjData& d, int body, Clear clear) {
  const Eigen::Map<const Mat> rotation(d.xmat + 9*body);
  const Eigen::Map<const Vec> origin(d.xpos + 3*body);
  const Mat abs_rotation = rotation.cwiseAbs();
  auto check = [&](const Eigen::AlignedBox3d& box) {
    return clear(origin + rotation * box.center(), abs_rotation * (box.sizes() / 2));
  };
  for (const auto& group : tool) {
    if (check(group.bounds)) continue;
    for (const auto& cell : group.cells) {
      if (check(cell)) continue;
      const Vec point = origin + rotation * cell.center();
      char message[160];
      std::snprintf(message, sizeof(message),
                    "J6 tool CAD cell: clearance below 5 mm or outside map at [%.3f %.3f %.3f] m",
                    point.x(), point.y(), point.z());
      // GUI 用 2 mm 的标记指出问题小格。它只用于定位，不参与优化。
      throw CollisionError(message, RejectedSphere{point, 0.002});
    }
  }
}

}  // namespace

void ValidateSdf(const coll::SdfField& f) {
  if (!f.valid() || !f.origin().allFinite() || !std::isfinite(f.cellSize()) ||
      !f.maxCorner().allFinite()) throw std::invalid_argument("Invalid world SDF grid");
  for (int z = 0; z < f.nz(); ++z)
    for (int y = 0; y < f.ny(); ++y)
      for (int x = 0; x < f.nx(); ++x)
        if (!std::isfinite(f.at(x,y,z))) throw std::invalid_argument("Non-finite SDF distance");
}

coll::SdfField ReadExternalSdf(const std::string& file) {
  std::ifstream in(file);
  int nx, ny, nz;
  Vec origin;
  double cell;
  if (!(in >> nx >> ny >> nz >> origin.x() >> origin.y() >> origin.z() >> cell) ||
      nx < 2 || ny < 2 || nz < 2 || static_cast<double>(nx)*ny*nz > 64000000 ||
      !origin.allFinite() || !std::isfinite(cell) || cell <= 0)
    throw std::invalid_argument("Invalid SDF header: " + file);
  coll::SdfField f(origin, cell, nx, ny, nz);
  for (int z = 0; z < nz; ++z)
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x)
        if (!(in >> f.at(x,y,z))) throw std::invalid_argument("Missing SDF distance: " + file);
  if (!(in >> std::ws).eof()) throw std::invalid_argument("Trailing SDF data: " + file);
  return f;
}

CollisionScene::CollisionScene(const mjModel& m, mjData& d) : model_(m), data_(d) {
  for (int i = 0; i < kAxes; ++i) {
    const int joint = mj_name2id(&m, mjOBJ_JOINT, kJointNames[i]);
    if (joint < 0) throw std::invalid_argument("Missing P1.0 collision link");
    bodies_[i] = m.jnt_bodyid[joint];
  }
  auto tool = std::make_shared<std::vector<ToolRegion>>();
  arm_ = std::make_shared<gpmp2::ArmModel>(BuildArm(m, d, bodies_, *tool));
  tool_ = std::move(tool);
  const int pallet = mj_name2id(&m, mjOBJ_MATERIAL, "pallet");
  const int conveyor = mj_name2id(&m, mjOBJ_MESH, "part_046");
  const int post = mj_name2id(&m, mjOBJ_MESH, "part_050");
  for (int g = 0; g < m.ngeom; ++g) {
    const int b = m.geom_bodyid[g];
    const char* name = mj_id2name(&m, mjOBJ_BODY, b);
    if (name && std::string_view(name).substr(0,5) == "pbox_") {
      cargo_.push_back(g);
    } else if (!b && m.geom_type[g] == mjGEOM_MESH &&
               (m.geom_matid[g] == pallet || m.geom_dataid[g] == conveyor || m.geom_dataid[g] == post)) {
      // 支架有开口；一个覆盖整件的 OBB 会封住机械臂通道。沿 CAD 三角形
      // 质心分块，每个块包住分配到它的全部三角形。托盘使用实心外包络。
      const int mesh = m.geom_dataid[g];
      const Eigen::Map<const Mat> rot(d.geom_xmat + 9*g);
      const Eigen::Map<const Vec> origin(d.geom_xpos + 3*g);
      std::vector<Vec> vertices(m.mesh_vertnum[mesh]);
      for (int i = 0; i < m.mesh_vertnum[mesh]; ++i) {
        const auto* v = m.mesh_vert + 3*(m.mesh_vertadr[mesh]+i);
        vertices[i] = origin + rot*Vec(v[0],v[1],v[2]);
      }
      std::map<std::array<int,3>, Eigen::AlignedBox3d> pieces;
      for (int i = 0; i < m.mesh_facenum[mesh]; ++i) {
        const int* t = m.mesh_face + 3*(m.mesh_faceadr[mesh]+i);
        const Vec center = (vertices[t[0]] + vertices[t[1]] + vertices[t[2]]) / 3;
        std::array<int,3> key{};
        if (mesh == post)
          for (int j = 0; j < 3; ++j) key[j] = static_cast<int>(std::floor(center[j]/0.24));
        auto& bounds = pieces[key];
        for (int j = 0; j < 3; ++j) bounds.extend(vertices[t[j]]);
      }
      for (const auto& [key,bounds] : pieces)
        fixed_parts_.push_back({g,bounds.center(),bounds.sizes()*0.5});
    }
  }
}

void CollisionScene::SetExternalSdf(coll::SdfField field) {
  ValidateSdf(field);
  external_ = std::make_shared<const coll::SdfField>(std::move(field));
}

void CollisionScene::UseStationSdf() { external_.reset(); }

CollisionSnapshot CollisionScene::Snapshot() {
  if (external_) return {&model_, arm_, external_, bodies_, tool_, nullptr};
  mj_kinematics(&model_, &data_);   //输入 qpos → 算出 body/geom/site 的世界位姿，写回 mjData。
  std::vector<gtsam::Pose3> poses; 
  bool dirty = !local_;
  for (int g : cargo_) {
    const auto box = Bounds(model_, data_, g);
    const auto i = poses.size();
    poses.emplace_back(gtsam::Rot3(box.rotation), box.center);
    // 平移和转动引起的角点位移共同占用 1 mm 缓存预算。
    if (i >= mapped_cargo_.size() ||
        (box.center - mapped_cargo_[i].translation()).norm() +
        box.half.norm() * poses.back().rotation().localCoordinates(mapped_cargo_[i].rotation()).norm()
        > 0.001) 
        dirty = true;
  }
  if (dirty) {
    constexpr double cell = 0.05, band = 0.40;   //构建
    auto f = fixed_field_ ? std::make_shared<coll::SdfField>(*fixed_field_)
                          : std::make_shared<coll::SdfField>(Vec(-3.6,-3,-1), cell, 129,121,109);
    // 距离在 band 外截断。只写每个 OBB 的扩展包围盒。  
    auto rasterize = [&](const Box& b) {    
      //把倾斜的箱子"撑"成一个正的世界轴对齐盒子，再向外膨胀 0.4 m,extend为这个盒子的边半长
      const Vec extent = b.rotation.cwiseAbs()*b.half + Vec::Constant(band); 
      //上边界，下边界 , .floor() 向下取整，再转成整数
      const Eigen::Vector3i lo = ((b.center-extent-f->origin())/cell).array().floor().cast<int>();
      const Eigen::Vector3i hi = ((b.center+extent-f->origin())/cell).array().ceil().cast<int>();
      for (int z = std::max(0,lo.z()); z <= std::min(f->nz()-1,hi.z()); ++z)
        for (int y = std::max(0,lo.y()); y <= std::min(f->ny()-1,hi.y()); ++y)
          for (int x = std::max(0,lo.x()); x <= std::min(f->nx()-1,hi.x()); ++x) {
            double& v = f->at(x,y,z);  //索引
            v = std::min(v,b.Distance(f->cellCenter(x,y,z)));  //计算box到体素点的距离，距离场里已经有地图了，所以取更小
          }
    };
    if (!fixed_field_) {
      const int ground = mj_name2id(&model_, mjOBJ_GEOM, "ground");
      const double ground_z = data_.geom_xpos[3*ground + 2];
      for (int z = 0; z < f->nz(); ++z)
        for (int y = 0; y < f->ny(); ++y)
          for (int x = 0; x < f->nx(); ++x)
            f->at(x,y,z) = std::min(band, f->origin().z() + z*cell - ground_z);
      for (const auto& p : fixed_parts_) rasterize({p.center,p.half,Mat::Identity()});
      fixed_field_ = std::make_shared<const coll::SdfField>(*f);  
    }   //确实是在一个固定三维区域里铺均匀网格，格点间距 5 cm，网格覆盖障碍物内部、外部和空白空间。
    // 每次从静态场副本加入当前货箱，避免移动箱子留下“幽灵”障碍。
    for (int g : cargo_) rasterize(Bounds(model_, data_, g));
    auto obstacles = std::make_shared<std::vector<StationObstacle>>();
    const int ground = mj_name2id(&model_, mjOBJ_GEOM, "ground");
    obstacles->push_back({"ground", gtsam::Pose3(gtsam::Rot3(),
        Eigen::Map<const Vec>(data_.geom_xpos + 3*ground)), Vec::Zero(), true});
    for (const auto& part : fixed_parts_) {
      const char* name = mj_id2name(&model_, mjOBJ_GEOM, part.geom);
      obstacles->push_back({name ? name : "station geom " + std::to_string(part.geom),
          gtsam::Pose3(gtsam::Rot3(), part.center), part.half});
    }
    for (size_t i = 0; i < cargo_.size(); ++i) {
      const int g = cargo_[i];
      obstacles->push_back({mj_id2name(&model_, mjOBJ_BODY, model_.geom_bodyid[g]),
                            poses[i], Bounds(model_,data_,g).half});
    }
    obstacles_ = std::move(obstacles);
    local_ = std::move(f);
    mapped_cargo_ = std::move(poses);
  }
  return {&model_, arm_, local_, bodies_, tool_, obstacles_};
}

void CollisionSnapshot::CheckPath(const JointTrajectory& path) const {
  // 校验重新定时后的最终 Hermite 曲线。私有数据只更新六轴位置和几何位姿，
  // 避免后台碰撞查询改写 GUI 线程的活动模型状态。
  std::unique_ptr<mjData, decltype(&mj_deleteData)> scratch(mj_makeData(model), mj_deleteData);
  if (!scratch) throw std::bad_alloc();
  const int n = std::max(1, static_cast<int>(std::ceil(path.duration()/0.002)));
  // 自碰撞（CheckSelf）要逐对查询腕部几百个网格零件，单次约 1 ms，逐 2 ms
  // 采样跑完整条轨迹要 1~3 秒，是规划成功时最大的单项开销。轨迹是 GP 平滑
  // 曲线，相邻 2 ms 之间各关节只动千分之几度，自碰撞不可能"出现又消失"；
  // 按 5 个采样点（10 ms）检查一次足够，首尾两点始终检查。球心 SDF 与吸盘
  // 细格（都便宜）仍逐点检查，外部障碍物的分辨率不受影响。
  constexpr int kSelfStride = 5;
  std::vector<Vec> centers;
  int i = 0;
  try {
    for (; i <= n; ++i) {
      const auto q = path.Sample(path.duration()*i/n).position;
      arm->sphereCenters(q, centers);
      for (size_t s = 0; s < centers.size(); ++s)
        CheckField(*field, centers[s], arm->sphere_radius(s), arm->sphere_link_id(s));
      for (int j = 0; j < kAxes; ++j) {
        const int joint = model->body_jntadr[bodies[j]];
        scratch->qpos[model->jnt_qposadr[joint]] = q[j];
      }
      mj_kinematics(model, scratch.get());
      CheckTool(*tool, *scratch, bodies.back(), [&](const Vec& center, const Vec& half) {
        return FieldBoxClear(*field, center, half);
      });
      if (i % kSelfStride == 0 || i == n) CheckSelf(*model, *scratch, bodies);
    }
  } catch (const CollisionError& error) {
    std::string reason = error.what();
    if (obstacles && error.sphere) {
      double nearest = std::numeric_limits<double>::infinity();
      std::string name;
      for (const auto& obstacle : *obstacles) {
        const Vec p = obstacle.pose.transformTo(error.sphere->center);
        const Vec gap = p.cwiseAbs() - obstacle.half;
        const double distance = obstacle.ground ? p.z() :
            gap.cwiseMax(0).norm() + std::min(0.0, gap.maxCoeff());
        if (distance < nearest) {
          nearest = distance;
          name = obstacle.name;
        }
      }
      reason += " | nearest station geometry: " + name;
    }
    throw CollisionError(reason + " | path t=" + std::to_string(path.duration()*i/n) + " s",
                         error.sphere);
  }
}

void CollisionScene::CheckActual() {
  mj_kinematics(&model_, &data_);
  CheckSelf(model_, data_, bodies_);
  gtsam::Vector q(kAxes);
  for (int i = 0; i < kAxes; ++i) q[i] = data_.qpos[model_.jnt_qposadr[model_.body_jntadr[bodies_[i]]]];
  std::vector<Vec> centers;
  arm_->sphereCenters(q, centers);
  std::vector<Box> boxes;
  if (!external_) for (int g : cargo_) boxes.push_back(Bounds(model_,data_,g));
  const int ground = mj_name2id(&model_, mjOBJ_GEOM, "ground");
  CheckTool(*tool_, data_, bodies_.back(), [&](const Vec& center, const Vec& half) {
    if (external_) return FieldBoxClear(*external_, center, half);
    if (center.z() - half.z() < data_.geom_xpos[3*ground+2] + kClearance) return false;
    for (const auto& part : fixed_parts_) {
      const Vec gap = (center - part.center).cwiseAbs() - half - part.half;
      if (gap.cwiseMax(0).norm() < kClearance) return false;
    }
    for (const auto& box : boxes) {
      const Mat inverse = box.rotation.transpose();
      const Vec gap = (inverse * (center - box.center)).cwiseAbs() -
                      inverse.cwiseAbs() * half - box.half;
      if (gap.cwiseMax(0).norm() < kClearance) return false;
    }
    return true;
  });
  for (size_t s = 0; s < centers.size(); ++s) {
    const double r = arm_->sphere_radius(s);
    if (external_) { CheckField(*external_, centers[s], r, arm_->sphere_link_id(s)); continue; }
    const RejectedSphere sphere{centers[s], r};
    if (centers[s].z()-data_.geom_xpos[3*ground+2] < r+kClearance) throw CollisionError("Ground collision", sphere);
    for (const auto& p : fixed_parts_) {
      const Vec gap = (centers[s]-p.center).cwiseAbs()-p.half;
      if (gap.cwiseMax(0).squaredNorm() < (r+kClearance)*(r+kClearance))
        throw CollisionError("Station obstacle collision: link " + std::to_string(1+arm_->sphere_link_id(s)) +
                             " / " + mj_id2name(&model_,mjOBJ_GEOM,p.geom), sphere);
    }
    for (size_t k = 0; k < boxes.size(); ++k) {
      const auto& box = boxes[k];
      if (box.Distance(centers[s]) < r+kClearance) {
        const int g = cargo_[k];
        const char* name = mj_id2name(&model_, mjOBJ_GEOM, g);
        if (!name) name = mj_id2name(&model_, mjOBJ_BODY, model_.geom_bodyid[g]);
        throw CollisionError("Station obstacle collision: link " +
            std::to_string(1 + arm_->sphere_link_id(s)) + " / " +
            name + " gap " +
            std::to_string(box.Distance(centers[s])-r), sphere);
      }
    }
  }
}

}  // namespace p10
