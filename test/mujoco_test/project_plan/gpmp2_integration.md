## 现状盘点

我先说明三个决定方案走向的发现：

**① GPMP2 不能直接 `add_subdirectory` 进来。** 你的 GTSAM 是用 `GTSAM_USE_BOOST_FEATURES=OFF` 编译的，整机也没有 Boost 库；而 GPMP2 源码依赖 `boost::optional / shared_ptr / tuple / serialization`。所以只能**选择性移植 + 去 Boost 化**，好在你已经把 `Arm` / `ForwardKinematics` / `RobotModel` 改成了 `std::optional` 版本，路线已经对了。

**② 运动学基础比想象中完整。** `gtsam_test` 里 `gpmp2::Arm` 的 DH 参数、解析雅可比 `J_jpx_jp`、`RobotModel::sphereCenters` 的雅可比链式传递都已实现，而且与 MuJoCo `mj_forward` 交叉验证位置误差 ~1e-11。**GPMP2 最难的求导部分已经过关。**

**③ 缺口集中在"环境表示"和"优化器"。** 没有 3D SDF、没有避障因子、没有碰撞球模型、没有轨迹回放通道。


| 组件                                                           | 状态                             |
| -------------------------------------------------------------- | -------------------------------- |
| GTSAM（no-boost, MinGW）                                       | ✅ 已构建`libgtsam.a` / `.dll.a` |
| DH 参数 + 解析雅可比                                           | ✅ 已验证（1e-11）               |
| `RobotModel<Arm>` + BodySphere                                 | ✅ 已移植                        |
| `SignedDistanceField`                                          | ❌ 需移植 + 需从场景生成数据     |
| `GaussianProcessPriorLinear` / 避障因子 / `BatchTrajOptimizer` | ❌ 需移植                        |
| R-1000iA 碰撞球模型                                            | ❌ 无                            |
| 轨迹回放 + 避障可视化                                          | ❌ 无                            |

## 关键设计决策

**1. SDF 用解析法生成，不用光线投射。** 你的场景全是 `box`（32 个箱子 + 4 面墙）+ `plane` 地面，解析 SDF 是精确的：有向包围盒用 `q=|p|-halfsize, d=‖max(q,0)‖+min(max(q),0)`，多个图元取 `min` 即为并集的精确 SDF（外部距离精确，内部为到最近边界的负距离，正是铰链损失要的）。`mj_ray` 六向探测会慢两个数量级且有噪声。

**2. SDF 必须建在 `base_link` 系。** GPMP2 的 `Arm` 的 `base_pose=(0,0,0.45)` 是相对 `base_link` 定义的，FK 输出都在该系。而 `base_link` 现在嵌在带 `freejoint` 的底盘下 —— 规划时用 `mjData` 里当前底盘位姿把世界系障碍物变换过来，底盘动了就重建（0.05 m 分辨率下重建只要几十毫秒）。

**3. 碰撞球挂在 DH 帧上，不挂在 MJCF body 上。** 这里有个坑：`jpx[i]` 的原点对应 MJCF 的 `body(i+2)`，朝向对应 `body(i+1)`（你的交叉验证文档已经记录了这个偏移）。所以球心必须定义在 DH 帧坐标里，用 `F_i = jpx_i(0)⁻¹ · body_{i+2}(0)` 做一次固定变换。我建议先按 DH 的 `a/d` 几何手工布球（标准 GPMP2 做法），再用 mesh 顶点云做覆盖率验证。

**4. 规划空间用 MJCF 的 `qpos`，不是示教器角度。** 交叉验证已证明 gpmp2 的 `q` ≡ MJCF `qpos`。J2-J3 耦合只存在于"示教器角度 ↔ actuator 指令"这一层，规划器里不需要管，输出时再转换用于显示。

**5. 先做离线两段式，再做在线闭环。** 沿用你已有的 `fk_reference_gen` 文件交换模式（低风险、易调试），跑通后再把 `gpmp2_port` 源码直接编进 `mujoco_test` 做实时重规划。

## 分阶段计划


| 阶段                | 内容                                                                                                                                    | 产出                     |
| ------------------- | --------------------------------------------------------------------------------------------------------------------------------------- | ------------------------ |
| **P1** SDF 生成     | `sdf_builder.hpp/cpp`（纯数学，不依赖 MuJoCo）：图元列表 → `SignedDistanceField`；`mujoco_test/scene_export.cpp` 导出几何体 + 底盘位姿 | `scene.txt` → `sdf.bin` |
| **P2** 碰撞球模型   | `r1000_model.hpp/cpp`：DH + 关节限位 + 每连杆球集；`fit_body_spheres` 工具做覆盖率自检                                                  | `r1000_spheres.txt`      |
| **P3** 离线规划跑通 | `gpmp2_plan.cpp`：读场景/球模型/起终点 → `BatchTrajOptimize3DArm` → 写 `traj.txt`（含碰撞代价、迭代日志）                             | 第一条无碰轨迹           |
| **P4** 回放与校验   | `basic.cpp` 加 `--traj` 模式：加载轨迹、画轨迹点与球体、运动学/动力学双模式回放                                                         | 可视化 + 跟踪误差        |
| **P5** 在线重规划   | 把`gpmp2_port` 编进 `mujoco_test`，热启动（上次解作初值）+ 定周期重规划                                                                 | 动态避障闭环             |

## 验证方案（这是重点，别省）

1. **SDF 正确性**：随机采样点，解析 SDF 值 vs MuJoCo `mj_ray` 六向最近距离，误差应 < 1 个体素。
2. **球模型覆盖率**：随机 1000 个构型，检查每个球心到对应连杆 mesh 最近顶点的距离 < 半径（不漏），且已知无碰构型下不误报（不过保守）。
3. **轨迹独立碰撞校验**：把 GPMP2 轨迹喂回 MuJoCo，`mj_forward` + 接触检测（`d->ncon`），要求全程零接触。这是唯一不依赖 GPMP2 自身代价函数的真值检验。
4. **跟踪精度**：动力学模式回放，复用你已有的 `TrackingError` HUD 看 RMS。

## 主要风险

- **吸盘末端太宽**：`sucker_cups` 是一整排宽板（约 0.4 m），球近似会明显过保守，可能直接把可行解挤没。建议 P2 阶段先只覆盖到法兰，吸盘单独用少量小球或暂时排除。
- **J4/J6 限位是 ±2π**：数值上等于无限位，GPMP2 的关节限位因子对这两轴形同虚设，可能出现无意义的绕圈解。需要人工收紧到 ±π 或用 `theta_bias` 规范化。
- **去 Boost 改函数签名**：`evaluateError` 里 `boost::optional<Matrix&>` 改成 `gtsam::OptionalJacobian<M,N>` 后，要和 GTSAM 的 `NoiseModelFactor` 虚函数签名完全一致，否则编译期才报错。这是 P0 最耗时的一环。

## 需要你确认四件事

1. **"动态规划"具体指什么？** 是障碍物会动、需要周期性重规划（那我 P5 要做热启动 + 时间预算控制），还是只要轨迹本身平滑、满足速度/加速度约束（GPMP2 天然满足，P3 就够）？
2. **底盘能不能固定？** 规划时把 `freejoint` 锁死会简单很多；如果要保留底盘可动，SDF 就得跟着底盘重建。
3. **吸盘要不要纳入避障？** 纳入会显著提高求解难度。
4. **起点/终点从哪来？** 是接你现有的 `teachmotion_R1000_general` 示教点位，还是先用手工指定的关节角？

确认后我就从 P0 开始动手。如果你想让我先把这份方案落成 `PLAN.md` 存到工作区，也可以说一声。
