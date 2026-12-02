# 材料摘要（organize 模式）

本次为周报撰写，材料来自工作空间内的工作日志、代码注释与项目文档。周报为叙述性材料，无结构化统计口径，跳过 calc_log。以下逐份登记要点与可引用的关键数据（带出处）。

## 来源一：工作日志 `.workbuddy-ai/memory/2026-11-17.md`
主题：鼠标拖拽末端 → GP 规划（mujoco_test）
- 新增：`apps/gp_drag_demo.cpp`、`include/end_effector_drag.hpp`、`tests/drag_chain_test.cpp`、`tests/drag_param_sweep.cpp`；CMake 加三个 target。
- 交互：左键点法兰 0.25 m 内拖拽末端，垂直视线平面内位移，锁存起始姿态；幽灵球绿=可达/红=超界/黄=未知；RELEASE / LIVE 两模式。
- 关键修复 1：`Options::cart_qc_sigma=100`。qc=1 → 误差 2.14e-2，qc=10 → 1.33e-3，qc=100 → 3.63e-5。IK 误差 1.7e-4 m → GP 后 2.1e-2 m（Qc=1 时）。
- 关键修复 2：`solveIKStepped` 分步 IK（step 5cm），腕部奇异精度 1.7e-4 → 9.1e-7 m。
- 关键修复 3：`Options::max_joint_vel=1.5` rad/s，T 从 0.6 拉到 1.57 s。
- 拖拽拾取 bug：mjv_select 被 right_wall 拦截；改射线-球求交。球心自动包围球 R=0.712 m，中心 (0.192,0,-0.048) local。
- 预置 1/2/3 关节 + 4/5/6 笛卡尔目标，抽到 `demo_presets.hpp`。
- 验证：drag_chain_test 45 项全过；gp_pose_goal 15 项、gp_traj、kinematics、workspace_factor 无回归。

## 来源二：工作日志 `.workbuddy-ai/memory/2026-11-18.md`
主题：避障集成（已实施）+ GPMP2 论文对照
- 新增 `include/collision/` 五个模块：sdf_field / sdf_builder / sphere_fitter / obstacle_cost / obstacle_factor。
- 新增测试：sphere_fit(10) / sdf(9) / obstacle_factor(11) / collision_check(5)。
- `gp_traj_planner.hpp` 加 `Options::{enable_obstacle, sdf, obs_sigma, obs_eps, use_interp_obstacle}` + `planWithObstacle()`。
- 关键数据：球拟合手工 15 球 gap 0.696 m → 拟合 21 球全部 <5 mm；SDF 梯度 vs 中心差分 5.9e-13；因子雅可比 3.3e-9；端到端 -0.0248 m → +0.0141 m，端点误差 <1e-5 rad。
- 五个坑（设计文档 §9.3）：link i↔body(i+1)；SphereFitter 缓存 body 位姿；PCA 主轴符号；三线性梯度符号模式；solveIK 无关节限位会绕圈（J2 2072°）。
- 避障接入 GUI 四处规划入口；21 球；SDF 118×105×67@5cm = 83 万体素，1.5 s；规划带避障 99.6 ms，无避障 ~8 ms；O 键切换；`--auto` 参数。
- Debug "too many sections"：加 `add_compile_options(-Wa,-mbig-obj)`（MINGW）。
- 10 个测试程序全过。
- 另一事项：GPMP2 论文与实现的新手向对照（未改算法代码）；纠正论文 sigma_obs 与代码标准差数值对照（Sigma_obs = sigma_obs I vs Isotropic::Sigma → sigma^2 I）。

## 来源三：源码 `test/mujoco_test/apps/point_simulator.cpp`（头部注释）
主题：点位仿真器 pickin / pickout
- 机械臂点位仿真器 —— pickin / pickout 路径仿真（x1 侧抓）。
- 架构照搬 gp_drag_demo 的"模型初始化 + GP 规划 + 回放"，鼠标拖拽换成按名字走示教点位，分段规划首尾相接。
- pickin: P11→P3→P4→P5→P2→(贴近目标箱抓取位姿)；pickout: (抓取后构型)→P7→P10→P9→P15。
- 点位来自 `teachmotion_R1000_general/Rteach_motionx1.json`，示教角度（度），需 J2-J3 耦合转换（qpos_J3 = teach_J3 + teach_J2）。
- 抓取目标用场景里已摆好的 box13（pos="2.5 -0.1 0.6"），沿 X 留出箱子半边长 + x_catchOffset(40mm)；姿态沿用 P2 终点朝向。
- 抓取段单独关避障：SDF 把目标箱子当障碍，3cm 裕度会把末端推离抓取点（IK 单独解差 0.02mm，开避障被拉偏 3.8cm）。其余过渡段照常开避障。
- suctionCup 等动作只做状态显示（HUD SUCTION ON/OFF），MuJoCo 未建模物理吸附。
- 按键：1=Pickin 2=Pickout 3=Gohome，Space 暂停，O 避障，V 碰撞球可视化，Backspace 复位，ESC 退出。

## 来源四：Git 工作区状态（stl_learning，本周未提交）
- 目录重构：`test/mujoco_test/` 下文件归入 `apps/` `include/` `models/` `tests/` `cmake/`。
- 新增未跟踪：collision/、gpmp2_port 新因子（GaussianPriorWorkspacePose*、GoalFactorArm）、`src/perception/`、多个 tests（avoidance_probe / collision_check / drag_chain / drag_param_sweep / gp_pose_goal / pickin_pickout 等）、project_plan 多份设计文档。

## 来源五：工程 `D:\2026\规控\FANUC_StreamMotion_TestBench_V1.0`（README.md / docs/protocol_notes.md / docs/sop_stream_motion_ext.md）
主题：FANUC Stream Motion（J519）功能与性能测试系统；remote_motion → stream_motion 转向
- 目标：验证 J519 能否稳定连续执行关节轨迹，与现有 RMI（remote_motion）公平对照，评估运动效率改善潜力。默认 offline 模式，运动需显式 `--mode live` + 审批 + 轨迹哈希 + 口令。
- 架构：Python 3.8 TestManager →（subprocess + JSON + "@@EVT"）→ Python 3.11 StreamTestRunner →（CSV + SHA-256 + MotionGate）→ fanuc_ucl 2.0.2（Rust I/O 线程）→ R-30iB Plus J519 UDP 60015。
- 两代协议：旧协议 fanuc_ucl；新一代 = FANUC 官方 fanuc_driver 同款（Start 200 / 命令 201 / 能力查询 7 / 状态包 416 字节 / RMI 启动 TP 程序 STREAM_MOTN）。官方库 main 2026-10。
- 本周（11-19 16:50–16:54）修改/同步文件：`mock/j519_udp_sim.py`、`core/brake_ctrl.py`、`tests/test_stream_motion_ext.py`、`docs/protocol_notes.md`、`README.md`、`docs/sop_stream_motion_ext.md`、`Ubuntu/` 下 brake_ctrl / j519_udp_sim / MANIFEST.sha256。→ 这是本周"软件适配调试"的直接产物。
- 真机实测（前期，作为周报背景）：M-20iD/35 于 2026-11-03 J2 往返 5°（4.9999°，误差 0.0009°，T=3.34s）；R-1000iA/100F 于 2026-11-04 支持能力查询（sampling 8ms / version 4 / 416 字节状态包），关闭刹车控制后 J2 往返 5.0004°、终点误差 J2 0.0002°/J3 0.0017°，493 条命令无跳变。
- MOTN-615：加装 J519 后需关闭刹车控制 `$PARAM_GROUP[1].$SV_OFF_ENB[1..9]` 设 FALSE 并重新上电；R-1000iA 原值 [1..6]=1、[7..9]=0（6 轴机只 1–6 有刹车）。`brake_ctrl.py` 支持 status/disable/restore。
- 关节角表示：报文为 AbsDeg（J3_abs = J3_fanuc + J2），fanuc_ucl 把 RMI JointAngle 视为 FanucDeg；两通路起终点可直接比较，首次真机需同静止位姿比对差值 <0.001°。
- 新机器人 SOP（`sop_stream_motion_ext.md`）：适用范围、PC 只需要 Python≥3.8+numpy、不要拷 .venv（绝对路径问题）、本机自检 / 网络（多网卡同网段坑）/ 控制器前提 / 刹车控制 / 执行 / 收尾，全程约 1 小时两次重新上电。
- 测试：pytest 3.11 下 101 项；3.8 下 97 项（1 项需 fanuc_ucl 跳过）。

## 来源六：历史对话检索
- 检索 11-14~11-21 及全时段关于 stream_motion 适配的讨论：0 结果。硬件侧进展以工程文件时间戳与文档为准。
