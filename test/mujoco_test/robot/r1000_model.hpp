/**
 *  @file  r1000_model.hpp
 *  @brief FANUC R-1000iA/100F 的规划模型配置：DH 参数、关节限位、碰撞球
 *
 *  ── 这些数字从哪来 ────────────────────────────────────────────────
 *  | 内容        | 来源                                                     |
 *  |-------------|----------------------------------------------------------|
 *  | DH 参数     | gtsam_test/tools/derive_r1000_dh.py 由 URDF 关节链反解，   |
 *  |             | 已自检（重构零位链误差 ~2e-16），并与 MuJoCo mj_forward     |
 *  |             | 交叉验证位置误差 ~1e-11                                   |
 *  | 关节限位    | R1000iaBox.xml 各 <joint range>，与 URDF <limit> 一致      |
 *  | 速度限位    | URDF xacro <limit velocity>，度/秒换算为弧度/秒            |
 *  | 碰撞球      | 按 DH 连杆几何手工布球；位置已修正（见 linkExtent 的推导），|
 *  |             | 覆盖率已量化（sphere_viz_shot 会打印每根连杆的 worst gap）  |
 *
 *  ── 坐标系约定（非常容易搞错，务必读完）──────────────────────────────
 *  Arm 的 FK 输出 jpx[i] 是一个 DH 帧，它和 MJCF body 的对应关系是「错一位」的：
 *
 *      位置   ↔ body(i+2)   即 j2_link, j3_link, j4_link, j5_link, j6_link, flange
 *      朝向   ↔ body(i+1)   即 j1_link ... j6_link，再乘一个固定的 Rx(alpha) 偏置
 *
 *  原因：DH 把「本步的连杆偏置 a/d」和「本步的旋转」捆在一起算，
 *  于是它落在 MJCF 里晚一个 body 的位置上。这条结论已由交叉验证实证，
 *  不是猜测。**碰撞球挂在 link_id = i 上时，球心坐标就写在 jpx[i] 这个 DH 帧里。**
 *
 *  ── 与 qpos 的关系 ───────────────────────────────────────────────
 *  Arm 的 q **就是** MJCF 的 qpos（弧度）。示教器角度与 actuator 指令之间的
 *  J2-J3 四连杆耦合补偿**不在这里做**，只在把轨迹下发给执行层时做一次。
 **/

#pragma once

#include <gpmp2/kinematics/Arm.h>
#include <gpmp2/kinematics/ArmModel.h>

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

#include <cmath>
#include <cstddef>
#include <vector>

namespace r1000 {

/// 自由度
constexpr std::size_t kDof = 6;

// ============================================================
// DH 参数（标准 DH：A_i = Rz(θ+bias)·Tz(d)·Tx(a)·Rx(alpha)）
// ============================================================

/// 连杆长度 a（米），沿本帧 x 轴指向下一帧
inline gtsam::Vector dhA() {
  return (gtsam::Vector(6) << 0.3200000000, 0.8700000000, 0.2250000000,
          0.0000000000, 0.0000000000, 0.0000000000)
      .finished();
}

/// 连杆扭角 alpha（弧度）
inline gtsam::Vector dhAlpha() {
  return (gtsam::Vector(6) << -1.5707963268, 3.1415926536, -1.5707963268,
          1.5707963268, 1.5707963268, 0.0000000000)
      .finished();
}

/// 连杆偏置 d（米），沿本帧 z 轴
inline gtsam::Vector dhD() {
  return (gtsam::Vector(6) << 0.0000000000, 0.0000000000, 0.0000000000,
          -1.0150000000, 0.0000000000, -0.1900000000)
      .finished();
}

/**
 * 关节零位偏差（弧度）
 *
 * J2 = -90°、J5 = 180° 不是机械误差，而是 DH 坐标系 X 轴选取的结果：
 * DH 要求 x_i 垂直于 z_i 与 z_{i+1}，当两轴平行/相交时 x 轴方向有自由度，
 * 反解时选了与 MJCF body 帧对齐的那个方向，差额就记进 bias。
 */
inline gtsam::Vector thetaBias() {
  return (gtsam::Vector(6) << 0.0000000000, -1.5707963268, 0.0000000000,
          0.0000000000, 3.1415926536, 0.0000000000)
      .finished();
}

/**
 * 基座位姿：相对 base_link，平移 (0, 0, 0.45)
 * 即 J1 关节中心在 base_link 上方 0.45 m 处（与 R1000iaBox.xml 的 j1_link pos 一致）。
 */
inline gtsam::Pose3 basePose() {
  return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0.45));
}

/// 构造 R-1000iA 的 Arm（无碰撞球）
inline gpmp2::Arm makeArm() {
  return gpmp2::Arm(kDof, dhA(), dhAlpha(), dhD(), basePose(), thetaBias());
}

// ============================================================
// 关节限位
// ============================================================

/**
 * 位置限位，6×2 矩阵：第 0 列 = 下限，第 1 列 = 上限（弧度）
 *
 * 与 R1000iaBox.xml 的 <joint range> 逐项对应：
 *   J1 -180°~180°, J2 -90°~155°, J3 -82°~140°,
 *   J4 -360°~360°, J5 -125°~125°, J6 -360°~360°
 *
 * ⚠ 注意 J4/J6 是 ±2π，在优化里等于「无限位」，关节限位因子对这两轴形同虚设。
 *   可能出现无意义的绕圈解。建议规划时人工收紧到 ±π（见 tightPosLimits）。
 */
inline gtsam::Matrix jointPosLimits() {
  gtsam::Matrix lim(6, 2);
  lim << -3.1415926536, 3.1415926536,   // J1
         -1.5707963268, 2.7052603406,   // J2
         -1.4311699866, 2.4434609528,   // J3
         -6.2831853072, 6.2831853072,   // J4
         -2.1816615649, 2.1816615649,   // J5
         -6.2831853072, 6.2831853072;   // J6
  return lim;
}

/// 收紧版位置限位：把 J4/J6 的 ±2π 收到 ±π，避免优化器给出绕圈解
inline gtsam::Matrix tightPosLimits() {
  gtsam::Matrix lim = jointPosLimits();
  lim(3, 0) = -3.1415926536;
  lim(3, 1) = 3.1415926536;
  lim(5, 0) = -3.1415926536;
  lim(5, 1) = 3.1415926536;
  return lim;
}

/**
 * 速度限位，6×2 矩阵：第 0 列 = 下限，第 1 列 = 上限（弧度/秒）
 * 来自 URDF <limit velocity>：130, 110, 120, 170, 170, 250 度/秒
 */
inline gtsam::Matrix jointVelLimits() {
  const double d2r = M_PI / 180.0;
  gtsam::Matrix lim(6, 2);
  lim << -130.0 * d2r, 130.0 * d2r,   // J1
         -110.0 * d2r, 110.0 * d2r,   // J2
         -120.0 * d2r, 120.0 * d2r,   // J3
         -170.0 * d2r, 170.0 * d2r,   // J4
         -170.0 * d2r, 170.0 * d2r,   // J5
         -250.0 * d2r, 250.0 * d2r;   // J6
  return lim;
}

// ============================================================
// 碰撞球模型
// ============================================================

/**
 * 各连杆在 jpx[i] 坐标系里的「回指向量」：从 jpx[i]（关节 i+2）指回 jpx[i-1]（关节 i+1）
 *
 * ⚠ 这里曾经写错过，务必看清推导（可视化一画就露馅：球整段飘在空中）：
 *
 *     A_i    = Rz(θ_i+b_i)·Tz(d_i)·Tx(a_i)·Rx(α_i)
 *     jpx[i] = jpx[i-1]·A_i     ⇒     jpx[i-1] = jpx[i]·A_i⁻¹
 *
 *   A_i⁻¹ 的平移部分 = Rx(-α_i)·(-a_i, 0, -d_i)
 *                    = (-a_i, -d_i·sinα_i, -d_i·cosα_i)
 *
 *   注意这个向量**与 θ 无关**（Rz 被 Rx(-α) 抵消掉了），所以可以写死在连杆坐标系里，
 *   不需要每次 FK 重新算。
 *
 *   早期版本直接用了 (a_i, 0, d_i) —— 那是 A_i 的**正向**平移（表达在 jpx[i-1] 系里），
 *   把它挂在 jpx[i] 上就等于「从远端关节再往外伸一个连杆长度」，
 *   球会跑到下一根连杆外面去，一根连杆都没包住。
 *
 *   数值核对（构型 {20,45,-40,30,60,15}°）：
 *     link0 长度 0.320  →  v = (-0.32, 0, 0)
 *     link3 长度 1.015  →  v = (0, +1.015, 0)   （d=-1.015, α=π/2）
 */
inline gtsam::Point3 linkExtent(std::size_t i) {
  const double a  = dhA()(static_cast<Eigen::Index>(i));
  const double al = dhAlpha()(static_cast<Eigen::Index>(i));
  const double d  = dhD()(static_cast<Eigen::Index>(i));
  return gtsam::Point3(-a, -d * std::sin(al), -d * std::cos(al));
}

/// 每根连杆的布球数量（沿 linkExtent 均匀铺开）
inline int spheresPerLink(std::size_t i) {
  switch (i) {
    case 0: return 2;   // J1 转座 → J2
    case 1: return 4;   // J2 大臂（0.87 m，最长）
    case 2: return 2;   // J3 小臂
    case 3: return 5;   // J4 → J5（1.015 m）
    case 4: return 1;   // J5 腕部（无长度，球放在原点）
    case 5: return 1;   // J6 → 法兰（0.19 m）
    default: return 1;
  }
}

/// 每根连杆的近似截面半径（米），按 R-1000iA 的连杆粗细取
inline double linkRadius(std::size_t i) {
  switch (i) {
    case 0: return 0.200;   // 转座
    case 1: return 0.160;   // 大臂
    case 2: return 0.130;   // 小臂
    case 3: return 0.110;   // 前臂
    case 4: return 0.100;   // 腕
    case 5: return 0.090;   // 法兰
    default: return 0.100;
  }
}

/**
 * 生成 R-1000iA 的碰撞球集合
 *
 * 布球策略：对连杆 i，在其 DH 帧 jpx[i] 里沿 linkExtent(i)（回指向量）
 * 均匀取 spheresPerLink(i) 个点作为球心（含两端），半径取 linkRadius(i)。
 * 这样 t=0 的球在远端关节 jpx[i]，t=1 的球在近端关节 jpx[i-1]，
 * 相邻连杆的球首尾相接，整条手臂被连续包住。
 *
 * ⚠ 覆盖率已量化（`sphere_viz_shot` 打印每根连杆的 worst gap），目前**未完全覆盖**：
 *
 *   link0 j1_link  gap +0.179 m      link3 j4_link  gap +0.021 m
 *   link1 j2_link  gap +0.142 m      link4 j5_link  gap +0.096 m
 *   link2 j3_link  gap +0.696 m      link5 j6_link  gap +0.024 m
 *
 *   原因：视觉 mesh 的分块并不是「一段连杆一个 body」，某些 body 的网格
 *   明显超出 DH 连杆段（link2 对应 body 的 AABB 在 x 方向有 0.82 m，
 *   而 J3→J4 只有 0.225 m）。所以按 DH 长度布球必然有漏包。
 *
 *   要真正解决，得反过来做：从 mesh 顶点拟合球，而不是从 DH 长度推球。
 *   在那之前，这个模型适合「无避障的轨迹规划」（当前用法），
 *   上避障前必须先把球调准，否则会算出一条实际会撞的轨迹。
 *
 *   另一个已知问题：末端吸盘是一整排宽板（约 0.4 m），球近似会明显过保守，
 *   可能直接把可行解挤没。建议先把吸盘排除在避障之外，或单独用一排小球覆盖。
 */
inline gpmp2::BodySphereVector makeBodySpheres() {
  gpmp2::BodySphereVector spheres;
  for (std::size_t i = 0; i < kDof; i++) {
    const gtsam::Point3 e = linkExtent(i);
    const int k = spheresPerLink(i);
    const double r = linkRadius(i);

    if (k <= 0) continue;
    if (k == 1) {
      // 单球：放在连杆中点（若长度为 0 则放在原点）
      spheres.push_back(gpmp2::BodySphere(i, r, gtsam::Point3(e * 0.5)));
      continue;
    }
    // 多球：t = 0, 1/(k-1), ..., 1 —— 首球在关节原点，末球在下一关节原点
    for (int s = 0; s < k; s++) {
      const double t = static_cast<double>(s) / static_cast<double>(k - 1);
      spheres.push_back(gpmp2::BodySphere(i, r, gtsam::Point3(e * t)));
    }
  }
  return spheres;
}

/// 构造带碰撞球的完整规划模型（GPMP2 的 ObstacleSDFFactor 要的就是它）
inline gpmp2::ArmModel makeArmModel() {
  return gpmp2::ArmModel(makeArm(), makeBodySpheres());
}

// ============================================================
// 常用标称构型
// ============================================================

/**
 * 折刀/收纳构型（弧度）—— 用来做 SDF、球模型自检时的安全基准。
 * 注意这里是 **MJCF qpos**，不是示教器角度。
 */
inline gtsam::Vector homeConfig() {
  const double d2r = M_PI / 180.0;
  // 对应 basic.cpp 的 HOME_DEG = {-90, -36.176, 3.747, 0.404, -94.183, -0.059}
  // 但 J3 要去掉耦合补偿：MJCF 的 qpos 就是示教器角度本身。
  return (gtsam::Vector(6) << -90.000 * d2r, -36.176 * d2r, 3.747 * d2r,
          0.404 * d2r, -94.183 * d2r, -0.059 * d2r)
      .finished();
}

}  // namespace r1000
