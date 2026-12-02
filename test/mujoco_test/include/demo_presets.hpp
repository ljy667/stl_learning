/**
 *  @file  demo_presets.hpp
 *  @brief 演示用的预置目标：关节空间目标 + 笛卡尔参考构型
 *
 *  抽出来单独放，是为了让 GUI 程序和 headless 测试用**同一份数据**。
 *  否则测试验证的是"我复制过来的另一份表"，改了一处忘了另一处就白测了。
 *
 *  ── 两组数据的区别 ──────────────────────────────────────────────────
 *  kJointDeg   直接当关节目标用：plan(q_start, kJointDeg[i])
 *  kCartRefDeg 只用来 FK 出 Pose3，规划器**看不到**这些关节角：
 *              planToPose(q_start, FK(kCartRefDeg[i]))
 *              这样才算真的"只给末端位姿"。
 **/

#pragma once

namespace presets {

/// 关节空间目标（示教器角度，度）—— 都落在紧限位内
inline constexpr double kJointDeg[3][6] = {
    { 30.0,  25.0, -15.0,  40.0,  30.0, -50.0},
    {-45.0,  40.0,  10.0, -60.0, -40.0,  70.0},
    { 60.0,  10.0,  35.0,   0.0,  60.0,   0.0},
};
inline constexpr int kNJoint = 3;

/// 笛卡尔目标的参考构型（度）
inline constexpr double kCartRefDeg[3][6] = {
    { 25.0,  40.0, -35.0,  50.0,  55.0, -40.0},
    {-50.0,  30.0,  20.0, -70.0,  35.0,  60.0},
    { 10.0,  55.0, -20.0,  20.0,  75.0, -25.0},
};
inline constexpr int kNCart = 3;

}  // namespace presets
