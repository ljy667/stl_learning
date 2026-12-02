# 避障集成设计方案

> 目标：在现有 GP 轨迹规划器上接入 GPMP2 的 SDF 避障，保持模块化、可独立验证。
> 状态：**已实施**（2026-11-18）。实施中发现的 5 个坑见 §9。

---

## 1. 上游机制

GPMP2 的避障由三个部件组成，缺一不可。

### 1.1 SDF（有符号距离场）

`gpmp2/obstacle/SignedDistanceField.h`

3D 体素网格，每个格子存「到最近障碍物表面的距离」：

- 障碍物外部 → 正值
- 障碍物内部 → 负值
- 表面 → 0

查询时用**三线性插值**（8 个邻居加权），同时给出梯度：

```cpp
double dist = sdf.getSignedDistance(point);
double dist = sdf.getSignedDistance(point, gradient);   // gradient 是 3 维
```

存储是 `vector<Matrix>`：每个 z 层一个 Matrix，行是 y、列是 x。越界时抛 `SDFQueryOutOfRange`。

### 1.2 hinge loss

`gpmp2/obstacle/ObstacleCost.h`

```cpp
double hingeLossObstacleCost(Point3 p, const SDF& sdf, double eps,
                             OptionalJacobian<1,3> H = none) {
  double d = sdf.getSignedDistance(p, grad);   // 越界 → 0，梯度为 0
  if (d > eps) { H = 0;      return 0.0; }     // 安全，不产生残差
  else         { H = -grad^T; return eps - d; } // 危险，残差 = 缺口
}
```

三个要点：

1. **`eps` 是「安全距离」**，不是球半径。调用方传的是 `sphere_radius + 裕度`。
2. **残差是标量**。3 维位置被压成 1 维——只关心「离障碍物还有多远」，不关心在哪个方向。
3. **梯度 `-∇d` 指向远离障碍物的方向**。这就是优化器「知道往哪躲」的原因。

### 1.3 两个因子

`ObstacleSDFFactor`（一元）与 `ObstacleSDFFactorGP`（四元）。

```cpp
Vector ObstacleSDFFactor::evaluateError(const Pose& q, OptionalMatrix H) {
  robot_.sphereCenters(q, centers, J_px_jp);      // N 个球心 + 各自 3×dof 雅可比
  Vector err(N);
  for (int s = 0; s < N; ++s) {
    double eps = robot_.sphere_radius(s) + epsilon_;
    Matrix13 Jerr;
    err(s) = hingeLoss(centers[s], sdf_, eps, Jerr);
    H->row(s) = Jerr * J_px_jp[s];                // (1×3)·(3×dof) = 1×dof
  }
  return err;
}
```

**残差维度 = 球数 N，不是 3N**。雅可比是 N×dof。

`ObstacleSDFFactorGP` 结构相同，区别是先用 GP 插值算出中间位姿，再用 `updatePoseJacobians` 把 N×dof 的雅可比链式传回 4 个变量（两个位姿 + 两个速度）。

---

## 2. 模块划分

新增五个文件，分三层。**几何层不认识因子层，因子层不认识规划层**——单向依赖。

```
include/collision/
├── sdf_field.hpp        几何层：距离场数据结构 + 查询
├── sdf_builder.hpp      几何层：从 MuJoCo 模型构建
├── sphere_fitter.hpp    几何层：从 mesh 顶点拟合碰撞球
├── obstacle_cost.hpp    代价层：hinge loss
└── obstacle_factor.hpp  因子层：一元 + 四元因子
```

### 2.1 `sdf_field.hpp` — 距离场

```cpp
namespace coll {

class SdfField {
 public:
  SdfField() = default;
  SdfField(const gtsam::Point3& origin, double cell, int nx, int ny, int nz);

  /// 三线性插值。越界返回 false，out 参数不动。
  bool query(const gtsam::Point3& p, double* dist,
             gtsam::Vector3* grad = nullptr) const;

  /// 越界时返回一个**保守的大正值**（默认 10 m），不抛异常。
  /// 上游抛异常 + hinge 里 catch 后返回 0，等于把"不知道"当成"安全"，
  /// 这是个隐患 —— 见 §5.2。
  double queryOrFar(const gtsam::Point3& p,
                    gtsam::Vector3* grad = nullptr) const;

  void save(const std::string& path) const;
  static SdfField load(const std::string& path);

  const gtsam::Point3& origin() const;
  double cellSize() const;
  int nx() const; int ny() const; int nz() const;

 private:
  gtsam::Point3 origin_{0, 0, 0};
  double cell_ = 0.05;
  int nx_ = 0, ny_ = 0, nz_ = 0;
  std::vector<double> data_;   // 连续内存，按 z 主序
};

}  // namespace coll
```

**和上游的差异**：用 `vector<double>` 而不是 `vector<Matrix>`。上游那样按 z 分层是为了 matlab 接口，连续存储在 C++ 里缓存更友好，查询代码也更短。

### 2.2 `sdf_builder.hpp` — 构建

```cpp
namespace coll {

struct SdfBuildOptions {
  double cell_size = 0.05;                       // 5 cm
  gtsam::Point3 bbox_min{-3.0, -3.0, -0.5};
  gtsam::Point3 bbox_max{ 4.0,  3.0,  3.0};
  double far_value = 10.0;                       // 远处填这个
  bool   include_ground = true;                  // 地面要不要算障碍
};

/// 从 MuJoCo 模型构建 SDF。只取 worldbody 的静态 geom。
SdfField buildSdfFromMujoco(const mjModel* m, const SdfBuildOptions& opt);

/// 单个 geom 的解析有符号距离（世界坐标）
double signedDistanceToGeom(const mjModel* m, int geom_id,
                            const gtsam::Point3& p_world);

}  // namespace coll
```

**为什么可以走解析路线**：我们的场景里障碍物全是 `plane` 和 `box`（地面、四面墙、20 个 cargo_box），没有复杂 mesh。这两种几何的有符号距离都有闭式解：

- **plane**：`d = dot(n, p - p0)`，n 是法向
- **box**：先把点转到 box 局部系，再按 `|p| - half_size` 逐轴取 max，最后取模长（外部）/ 最大分量（内部）

mesh 的解析距离很难，但可以用「顶点距离场 + 空间哈希」近似，或者干脆不把 mesh 当障碍物。

体素数量估算：`7m × 6m × 3.5m @ 5cm` ≈ 140×120×70 ≈ 118 万格。每格遍历约 25 个 geom，约 3000 万次距离计算，单线程大概几秒。**离线跑一次、存盘复用**。

### 2.3 `sphere_fitter.hpp` — 碰撞球拟合

```cpp
namespace coll {

struct FitOptions {
  double max_gap    = 0.02;   // 允许的最大空隙（米）
  double min_radius = 0.05;
  double max_radius = 0.30;
  int    max_spheres = 8;     // 每根连杆上限，控制因子规模
};

/// 从某根连杆的 mesh 顶点拟合一串球
gpmp2::BodySphereVector fitSpheresForLink(const mjModel* m, int body_id,
                                          int link_id, const FitOptions& opt);

/// 一次拟合所有连杆
gpmp2::BodySphereVector fitAllSpheres(const mjModel* m,
                                      const std::vector<int>& body_ids,
                                      const FitOptions& opt);

/// 覆盖率报告：每个顶点到最近球面的最大距离
struct CoverageReport {
  double worst_gap = 0.0;
  int    worst_link = -1;
  int    n_vertices = 0;
};
CoverageReport checkCoverage(const mjModel* m, int body_id,
                             const gpmp2::BodySphereVector& spheres);

}  // namespace coll
```

**算法**（沿 DH 轴布球 + 半径自适应）：

1. 把 mesh 顶点投影到连杆的主轴（PCA 或直接用 DH 的 z 轴）
2. 沿主轴切成 k 段，每段的球心 = 该段顶点的投影中心
3. 半径 = 该段内顶点到球心的最大距离
4. 若 `worst_gap > max_gap`，增加 k 重试，直到满足或达到 `max_spheres`

比「按 DH 长度等分」强的地方：球是从**真实几何**长出来的，不会出现 link2 那种「DH 只有 0.225 m，mesh 却有 0.82 m」的漏包。

### 2.4 `obstacle_cost.hpp` — hinge

```cpp
namespace coll {

/// gpmp2::hingeLossObstacleCost 的去 Boost 版
inline double hingeLoss(const gtsam::Point3& p, const SdfField& sdf,
                        double eps, gtsam::Matrix13* H = nullptr) {
  gtsam::Vector3 grad;
  const double d = sdf.queryOrFar(p, &grad);
  if (d > eps) {
    if (H) *H = gtsam::Matrix13::Zero();
    return 0.0;
  }
  if (H) *H = -grad.transpose();
  return eps - d;
}

}  // namespace coll
```

### 2.5 `obstacle_factor.hpp` — 因子

```cpp
namespace coll {

/// 一元：每个支撑点一个
class ObstacleSdfFactorArm : public gtsam::NoiseModelFactor1<gtsam::Vector> {
 public:
  ObstacleSdfFactorArm(gtsam::Key key, const gpmp2::ArmModel& robot,
                       const SdfField& sdf, double eps,
                       const gtsam::SharedNoiseModel& model);
  gtsam::Vector evaluateError(const gtsam::Vector& q,
                              gtsam::OptionalMatrixType H = nullptr) const override;
  gtsam::NonlinearFactor::shared_ptr clone() const override;
 private:
  const gpmp2::ArmModel& robot_;   // 引用：生命周期必须长于因子图
  const SdfField& sdf_;
  double eps_;
};

/// 四元：连接 (x_i, v_i, x_{i+1}, v_{i+1})，在中间插值检查
class ObstacleSdfFactorGPArm
    : public gtsam::NoiseModelFactor4<Vector, Vector, Vector, Vector> {
 public:
  ObstacleSdfFactorGPArm(gtsam::Key k1, gtsam::Key k2, gtsam::Key k3,
                         gtsam::Key k4, const gpmp2::ArmModel& robot,
                         const SdfField& sdf, double eps, double dt,
                         const gtsam::SharedNoiseModel& Qc,
                         const gtsam::SharedNoiseModel& model);
  gtsam::Vector evaluateError(const Vector& x1, const Vector& v1,
                              const Vector& x2, const Vector& v2,
                              OptionalMatrixType H1, OptionalMatrixType H2,
                              OptionalMatrixType H3,
                              OptionalMatrixType H4) const override;
};

}  // namespace coll
```

### 2.6 规划器接口扩展

`gp_traj_planner.hpp` 的 `Options` 加四个字段：

```cpp
struct Options {
  // ... 现有字段 ...

  bool   enable_obstacle       = false;
  const coll::SdfField* sdf    = nullptr;   // 非拥有指针
  double obs_sigma             = 1e-2;      // 避障因子权重
  double obs_eps               = 0.02;      // 安全裕度（米）
  bool   use_interp_obstacle   = false;     // 是否加 GP 插值因子
};
```

`planImpl` 的因子循环里插两行：

```cpp
for (int i = 0; i <= N; ++i) {
  // ... 现有：端点先验、限位、GP ...

  if (opt.enable_obstacle && opt.sdf && arm_model) {
    graph.add(coll::ObstacleSdfFactorArm(
        kx, *arm_model, *opt.sdf, opt.obs_eps,
        noiseModel::Isotropic::Sigma(n_spheres, opt.obs_sigma)));
  }
  if (opt.use_interp_obstacle && opt.sdf && arm_model && i > 0) {
    graph.add(coll::ObstacleSdfFactorGPArm(
        Symbol('x', i-1), Symbol('v', i-1), kx, kv,
        *arm_model, *opt.sdf, opt.obs_eps, dt, traj.Qc,
        noiseModel::Isotropic::Sigma(n_spheres, opt.obs_sigma)));
  }
}
```

---

## 3. 数据流

```
q ──FK──▶ 球心 N×3 ──SDF 查询──▶ dist N, grad N×3 ──hinge──▶ err N
              │                                                  │
              └──── J_px_jp N×3×dof ────────────────────────────▶ J = −gradᵀ·J_px_jp  (N×dof)
```

优化器拿到的就是 `err`（N 维）和 `J`（N×dof），与现有因子完全同构，不需要改求解器。

---

## 4. 参数取值

| 参数 | 建议值 | 说明 |
|---|---|---|
| `cell_size` | 0.05 m | 5 cm。太大漏检，太小建场慢 |
| `obs_eps` | 0.02 m | 2 cm 安全裕度。球半径已经算进去了，这是额外的 |
| `obs_sigma` | 1e-2 | 与位姿因子同级。太小会压过 GP 先验导致轨迹抖动 |
| `use_interp_obstacle` | false | 默认关。窄通道再开，开销约翻倍 |

**关于 `obs_sigma` 的权衡**：避障因子和 GP 先验是竞争关系。σ 太小 → 轨迹被挤得扭曲、加速度超限；σ 太大 → 该躲的时候躲不开。建议从 1e-2 起，用「轨迹峰值加速度」和「最小间隙」两条曲线一起看。

---

## 5. 已知坑

### 5.1 球模型不准（前置条件，必须先做）

当前 `r1000::makeBodySpheres()` 的 15 个球覆盖率不足：

| 连杆 | worst gap |
|---|---|
| link0 j1_link | 0.179 m |
| link1 j2_link | 0.142 m |
| **link2 j3_link** | **0.696 m** |
| link3 j4_link | 0.021 m |
| link4 j5_link | 0.096 m |
| link5 j6_link | 0.024 m |

原因：视觉 mesh 的分块不是「一段连杆一个 body」，某些 body 的网格明显超出 DH 连杆段（link2 对应 body 的 AABB 在 x 方向 0.82 m，而 J3→J4 只有 0.225 m）。

**不修就上避障，规划器会认为安全而实际撞上**。必须先做 §2.3 的 `SphereFitter`。

另一个问题：末端吸盘是 1.4 m 宽的板，球近似会过保守，可能把可行解挤没。建议吸盘单独用一排小球，或者暂时排除在避障之外。

### 5.2 SDF 越界不能当成安全

上游在越界时抛异常，`hingeLossObstacleCost` catch 后返回 0 —— 也就是「不知道距离 = 没有碰撞代价」。如果 bbox 画小了，机械臂跑到场外就完全不受约束。

**对策**：`queryOrFar` 返回一个保守的大正值（10 m），语义是「很远、很安全」；但更稳妥的是**让 bbox 覆盖整个可达工作空间**，并加一项「查询越界次数」的统计，越界就报警。

### 5.3 hinge 在 dist = ε 处不可导

一阶导数从 `-∇d` 跳到 0，LM 在边界附近可能来回震荡。表现是轨迹贴着 ε 等值面抖动。

**对策**（可选）：换成 softplus 或二次 hinge：
```
err = (max(0, ε - d))²  / (2·σ²)     // 二次，导数连续
```
代价是「远处仍有微小残差」，但数值上更稳。

### 5.4 插值因子的开销

`ObstacleSDFFactorGP` 每次求值要做一次 GP 插值 + 一次 FK + N 次 SDF 查询。因子数量 = N_step × 1，和一元因子同量级，但**每个因子的成本更高**（FK 是 O(dof²)）。

实测预估：24 个支撑点 + 24 个插值因子，单次 linearize 从 ~8 ms 涨到 ~15 ms。拖拽场景（LIVE 模式 400 ms 一条轨迹）还能接受。

### 5.5 自碰撞要排除相邻连杆

`SelfCollision.h` 的做法是两两连杆算球间距，但**相邻连杆本来就贴着**，必须排除 `|i - j| <= 1` 的组合，否则永远报碰撞。

### 5.6 Qc 与 obs_sigma 的耦合

避障因子会「拽」轨迹，而 GP 先验要求平滑。这两者的权重比决定了轨迹是「绕过去」还是「贴着障碍物擦过去」。

参考 §4，但**不要只看终点误差**——避障问题的判据是「全程最小间隙」，终点误差在两种情况下都是小的。

---

## 6. 验证策略

四层，每层独立可跑。

| 测试 | 验证什么 | 判据 |
|---|---|---|
| `sdf_test` | SDF 数值正确性 | 随机 1000 点，与解析距离对比，误差 < 1e-6 |
| `sphere_fit_test` | 球模型覆盖率 | 所有 mesh 顶点到最近球面距离 < `max_gap` |
| `obstacle_factor_test` | 因子残差与雅可比 | 雅可比 vs 数值差分，相对误差 < 1e-6 |
| `collision_check_test` | 轨迹真的不撞 | 用**独立于规划器**的几何检查，全程零穿透 |

**最后一项最关键**：不能用规划器自己的球模型去验证规划结果，那是自证。应该直接用 MuJoCo 的 `mj_collision` 或者独立的几何求交，对轨迹采样后逐帧检查。

---

## 7. 实施顺序

1. **修球模型**（前置，`SphereFitter` + 覆盖率报告）
2. **建 SDF**（`SdfField` + `SdfBuilder`，可与 1 并行）
3. **移植因子**（`hingeLoss` + 两个因子，依赖 1、2 的接口）
4. **调参验证**（`obs_eps` / `obs_sigma`，用独立碰撞检测复核）

第 1、2 步之间没有依赖，可以并行；第 3 步依赖前两步的接口定型；第 4 步必须等前面都完成。

---

## 8. 与现有代码的兼容性

- `plan()` 和 `planToPose()` 签名不变，新增参数全部有默认值，`enable_obstacle = false` 时行为与现在完全一致。
- 现有 6 个测试不需要改动。
- `Options::cart_qc_sigma` 和 `max_joint_vel` 的逻辑不受影响。
- 避障因子只依赖 `ArmModel::sphereCenters()`，这是已有接口，不需要改 `ArmModel`。

---

## 9. 实施记录

### 9.1 实际文件

| 文件 | 行数 | 说明 |
|---|---|---|
| `include/collision/sdf_field.hpp` | ~230 | 距离场，连续 `vector<double>` |
| `include/collision/sdf_builder.hpp` | ~180 | 从 MuJoCo 解析几何构建 |
| `include/collision/sphere_fitter.hpp` | ~380 | 从 mesh 顶点拟合球 |
| `include/collision/obstacle_cost.hpp` | ~80 | hinge loss |
| `include/collision/obstacle_factor.hpp` | ~240 | 一元 + 四元因子 |

`gp_traj_planner.hpp` 新增 `Options::enable_obstacle / sdf / obs_sigma / obs_eps /
use_interp_obstacle`，以及 `planWithObstacle()` 入口（关节空间 + 避障）。

### 9.2 实测数据

**球拟合**（`sphere_fit_test`，39 项 → 10 项检查全过）

| 连杆 | 手工 15 球 gap | 拟合 21 球 gap |
|---|---|---|
| link0 j1_link | +0.179 m | +0.0045 m |
| link1 j2_link | +0.142 m | 0.0000 |
| link2 j3_link | **+0.696 m** | 0.0000 |
| link3 j4_link | +0.021 m | 0.0000 |
| link4 j5_link | +0.096 m | 0.0000 |
| link5 flange | +0.756 m | -0.030 m |

球心跨构型一致性 1.2e-11（浮点噪声级）。

**SDF**（`sdf_test`，9 项全过）：体素中心精确 7e-16，三线性误差 3.7 cm（@10cm 网格），
梯度 vs 中心差分 5.9e-13。

**因子**（`obstacle_factor_test`，11 项全过）：一元雅可比 3.8e-9，
GP 四元对 4 个变量的雅可比 3.3e-9。

**端到端**（`collision_check_test`，5 项全过）：
基线最小间隙 -0.0248 m → 避障后 +0.0141 m，端点误差 < 1e-5 rad。

### 9.3 实施中发现的 5 个坑

**① `link i ↔ body(i+1)`，不是 `body(i+2)`**

`r1000_model.hpp` 注释写的「位置 ↔ body(i+2)」只是位置近似，刚性对应是
`body(i+1)`。用错会让球心随构型漂移 1.5 m。实测残差 1e-12 级确认。

**② `SphereFitter` 必须缓存 body 位姿**

构造函数结束时会恢复 `d_` 的 qpos，之后 `linkVertices()` 再读 `bodyPose(d_, ...)`
拿到的是**别的构型**，与缓存的 `jpx_` 不匹配。

**③ PCA 主轴符号不稳定**

特征向量有 ±u 二义性。不固定符号时，同一连杆在不同构型下主轴可能反向，
分段顺序翻转，球心顺序错位。要按「第一个非零分量为正」固定。

**④ 三线性梯度的符号模式每个变量不同**

对 `tx` 求导时「含 ux 的项取负、含 tx 的项取正」，但 `gy`/`gz` 的符号模式
和 `gx` 不一样，不能照抄。写错会让避障方向反掉（误差从 47 降到 0.4）。

**⑤ `solveIK` 没有关节限位，会绕圈**

只有先验 + 位姿因子时，目标离种子远会让优化器沿冗余方向漂：
实测 J2 解出 2072°、J5 解出 1783°（11 圈）。末端精度看着还行，但关节角
完全不可用，后续规划被限位拉回，终点误差 0.44 rad 判失败。

修法：`solveIK` 加 `pos_limits` 参数并挂 `JointLimitFactorVector`，
`solveIKStepped` 和 `planToPose` 透传。

### 9.4 另一个健壮性修复

`Trajectory::poseVelAt()` 在规划失败时原来直接 return，调用方拿到默认构造的
0 维 `Vector`，`q(i)` 一访问就触发 Eigen 断言。现在失败时返回维度正确的零向量。

### 9.5 测试场景设计要点

端到端验证用**合成球形障碍**（写进临时 XML，用 `mj_geomDistance` 检测真实
mesh 距离），因为真实箱子排在 x=2.5、臂展 2.4 m，机械臂根本碰不到。

障碍球必须放在**路径前段**（t≈0.3）而不是中点：中点附近终点构型的手臂也会
扫过，导致「终点本身就在障碍里」——端点被硬先验钉死，避障再怎么优化也没用。

---

## 10. GUI 集成（gp_drag_demo）

### 10.1 改动点

四处规划入口全部接上避障，外加两个开关：

| 位置 | 改动 |
|---|---|
| `initModel()` | 用 `SphereFitter` 拟合 21 球建 `ArmModel`；建 SDF（一次） |
| `planToDragTarget()` | `o.enable_obstacle / sdf / obs_eps / obs_sigma` |
| `planJointAndPlay()` | 改用 `planWithObstacle()` |
| `planCartAndPlay()` | 同上 |
| `updateReachability()` | `solveIK` 传 `pos_limits` |
| `sph_viz.init()` | 用拟合球而不是手工 15 球 |
| 键盘 `O` | 避障 ON/OFF |
| HUD | 显示 `Obstacle: ON/OFF eps=30mm sigma=5e-02 21 spheres` |

### 10.2 实测性能

| 项 | 数值 |
|---|---|
| SDF 构建（118×105×67 @ 5cm，83 万体素） | **1.5 s**（启动时一次） |
| 关节空间规划（24 支撑点，带避障） | **99.6 ms** |
| 同上，无避障 | ~8 ms |

避障让 linearize 慢了约 10 倍，主要开销是每个支撑点都要重算
`sphereCenters`（含 6×dof 的 FK 雅可比）。24 个支撑点 × 21 个球，
每轮 LM 迭代约 500 次 SDF 查询 + 24 次 FK。

**RELEASE 模式下 0.1 秒延迟可接受**（松手 → 等 0.1 s → 机械臂开始动）。
LIVE 模式（连续重规划）会明显掉帧，可以按 `O` 临时关掉避障。

### 10.3 启动参数

```bash
./bin/gp_drag_demo.exe            # 默认 RELEASE + 避障开
./bin/gp_drag_demo.exe --live     # LIVE 模式（拖拽中连续重规划）
./bin/gp_drag_demo.exe --auto     # 启动即规划 joint goal #1，用于测耗时
```
