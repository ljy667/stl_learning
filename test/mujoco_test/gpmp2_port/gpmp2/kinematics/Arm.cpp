/**
 *  @file  Arm.cpp
 *  @brief Arm 的构造与正运动学/雅可比实现
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/Arm.cpp
 *  移植改动：boost::optional → OptionalRef，boost::none → nullptr，其余逐行对应。
 *
 *  ── 递推结构（这是全部内容）───────────────────────────────────────
 *
 *    Ho[0]   = base_pose                       （基座位姿）
 *    Ho[i+1] = Ho[i] · A_i(q_i)                （前向递推，i = 0..dof-1）
 *    jpx[i]  = Pose3( Ho[i+1] )                （第 i 个 DH 帧的位姿）
 *
 *  A_i 对 q_j 的偏导只有一项非零（j == i 时才依赖 q_j）：
 *
 *    d(Ho[i+1])/dq_j = Ho[j] · dA_j/dq_j · A_j⁻¹ · Ho[i+1]      (j < i)
 *                    = Ho[j] · dA_j/dq_j                         (j == i)
 *
 *  代码里 dh[j] = dA_j/dq_j，Hoinv[j+1] = Ho[j+1]⁻¹ = (Ho[j]·A_j)⁻¹，
 *  于是 Ho[j]·dh[j]·Hoinv[j+1]·Ho[i+1] 恰好等于上式，**A_j⁻¹ 被隐式抵消掉了**。
 **/

#include <gpmp2/kinematics/Arm.h>

namespace gpmp2 {

Arm::Arm(std::size_t dof, const gtsam::Vector& a, const gtsam::Vector& alpha,
         const gtsam::Vector& d, const gtsam::Pose3& base_pose,
         const gtsam::Vector& theta_bias)
    : Base(dof, dof),
      a_(a),
      alpha_(alpha),
      d_(d),
      base_pose_(base_pose),
      theta_bias_(theta_bias) {
  // 预计算每个连杆「与关节角无关」的固定变换：Tz(d)·Tx(a)·Rx(alpha)
  // 顺序不能变：标准 DH 是 Rz·Tz·Tx·Rx，Rz 已在 getJointTrans 里单独乘。
  for (std::size_t i = 0; i < dof; i++) {
    const auto k = static_cast<Eigen::Index>(i);
    link_trans_notheta_.push_back(
        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, d_(k))) *
        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(a_(k), 0, 0)) *
        gtsam::Pose3(gtsam::Rot3::Rx(alpha_(k)), gtsam::Point3(0, 0, 0)));
  }
}

void Arm::forwardKinematics(
    const gtsam::Vector& jp, OptionalRef<const gtsam::Vector> jv,
    std::vector<gtsam::Pose3>& jpx, OptionalRef<std::vector<gtsam::Vector3>> jvx,
    OptionalRef<std::vector<gtsam::Matrix>> J_jpx_jp,
    OptionalRef<std::vector<gtsam::Matrix>> J_jvx_jp,
    OptionalRef<std::vector<gtsam::Matrix>> J_jvx_jv) const {
  const std::size_t n = dof();

  jpx.resize(n);
  if (jvx) jvx->resize(n);

  // 位姿雅可比 6×dof（旋转 3 + 平移 3），线速度雅可比 3×dof
  if (J_jpx_jp) J_jpx_jp->assign(n, gtsam::Matrix::Zero(6, static_cast<Eigen::Index>(n)));
  if (J_jvx_jp) J_jvx_jp->assign(n, gtsam::Matrix::Zero(3, static_cast<Eigen::Index>(n)));
  if (J_jvx_jv) J_jvx_jv->assign(n, gtsam::Matrix::Zero(3, static_cast<Eigen::Index>(n)));

  /// 各关节的单步变换 A_i（含 theta）
  std::vector<gtsam::Matrix4> H(n);
  /// Ho[0] = 基座；Ho[1..n] = 第 1..n 个 DH 帧的全局位姿
  std::vector<gtsam::Matrix4> Ho(n + 1);

  /// 各连杆的线速度雅可比 J[i]（3×dof），只在需要 jvx / J_jvx_jv 时算
  std::vector<gtsam::Matrix> J;
  const bool need_J = static_cast<bool>(jv) && static_cast<bool>(jvx);
  const bool need_J_for_jvx_jv = static_cast<bool>(J_jvx_jv);
  if (need_J || need_J_for_jvx_jv)
    J.assign(n, gtsam::Matrix::Zero(3, static_cast<Eigen::Index>(n)));

  /// dA_i/dq_i
  std::vector<gtsam::Matrix4> dh(n);
  /// Ho[i] 的逆
  std::vector<gtsam::Matrix4> Hoinv(n + 1);

  // ---- 前向递推 ----
  Ho[0] = base_pose_.matrix();
  Hoinv[0] = Ho[0].inverse();

  for (std::size_t i = 1; i <= n; i++) {
    const auto qi = static_cast<Eigen::Index>(i - 1);
    H[i - 1] = getH(i - 1, jp(qi));
    // 核心递推：用上一帧 Ho[i-1] 乘增量，绝不能用 Ho[i] 乘自己
    Ho[i] = Ho[i - 1] * H[i - 1];

    if (need_J || need_J_for_jvx_jv) {
      // 只有排在前面的关节才会影响后面连杆的线速度
      for (std::size_t j = 0; j < i; j++)
        J[i - 1].col(static_cast<Eigen::Index>(j)) = getJvj(Ho[i], Ho[j]);
    }

    // dh / Hoinv 是 J_jpx_jp 与 J_jvx_jp 共用的缓存，任一需要就必须算
    if (J_jpx_jp || J_jvx_jp) {
      dh[i - 1] = getdh(i - 1, jp(qi));
      Hoinv[i] = Ho[i].inverse();
    }
  }

  // ---- 位姿对关节角的偏导（供 J_jpx_jp / J_jvx_jp 共用）----
  std::vector<std::vector<gtsam::Matrix4>> dho_dq(
      n, std::vector<gtsam::Matrix4>(n, gtsam::Matrix4::Zero()));
  if (J_jpx_jp || J_jvx_jp) {
    for (std::size_t i = 0; i < n; i++)
      for (std::size_t j = 0; j <= i; j++) {
        if (i > j)
          dho_dq[i][j] = Ho[j] * dh[j] * Hoinv[j + 1] * Ho[i + 1];
        else
          dho_dq[i][j] = Ho[j] * dh[j];
      }
  }

  // ---- 逐连杆输出 ----
  for (std::size_t i = 0; i < n; i++) {
    const auto ii = static_cast<Eigen::Index>(i);

    // jpx[i] 对应 Ho[i+1]（Ho[0] 是基座，不是连杆）
    jpx[i] = gtsam::Pose3(gtsam::Rot3(Ho[i + 1].block<3, 3>(0, 0)),
                          gtsam::Point3(Ho[i + 1].col(3).head<3>()));

    // 线速度 = J_i · v（注意是整个速度向量，不是 jv[i]）
    if (need_J && jvx) jvx.get()[i] = J[i] * jv.get();

    // ---- J_jpx_jp：SE(3) 切空间提取 ----
    if (J_jpx_jp) {
      gtsam::Matrix& Jp = J_jpx_jp.get()[i];
      const gtsam::Matrix4 inv_jpx_i = jpx[i].inverse().matrix();
      for (std::size_t j = 0; j <= i; j++) {
        // dho_dq 是「输出位姿关于第 j 个位姿李代数增量」的微分（切空间元素）
        const gtsam::Matrix4 sym_se3 = inv_jpx_i * dho_dq[i][j];
        // 从反对称部分取角速度、从第 4 列取线速度，拼成 6 维
        Jp.col(static_cast<Eigen::Index>(j)) =
            (gtsam::Vector6() << gtsam::Vector3(sym_se3(2, 1), sym_se3(0, 2),
                                                sym_se3(1, 0)),
             sym_se3.col(3).head<3>())
                .finished();
      }
    }

    // ---- J_jvx_jp：线速度对关节角 ----
    if (J_jvx_jp) {
      gtsam::Matrix& Jv = J_jvx_jp.get()[i];
      for (std::size_t j = 0; j <= i; j++) {
        gtsam::Matrix d_Ji_qj = gtsam::Matrix::Zero(3, static_cast<Eigen::Index>(n));

        // 只有前 i 列有值：d_Ji_qj.col(k) = d(J[i] 的第 k 列)/dq_j
        // k = 0 时没有 H[-1]，用零矩阵代替 dH_{-1}
        d_Ji_qj.col(0) = getdJvj(Ho[i + 1], Ho[0], dho_dq[i][j], gtsam::Matrix4::Zero());
        for (std::size_t k = 1; k <= i; k++) {
          if (k - 1 >= j)
            d_Ji_qj.col(static_cast<Eigen::Index>(k)) =
                getdJvj(Ho[i + 1], Ho[k], dho_dq[i][j], dho_dq[k - 1][j]);
          else
            d_Ji_qj.col(static_cast<Eigen::Index>(k)) =
                getdJvj(Ho[i + 1], Ho[k], dho_dq[i][j], gtsam::Matrix4::Zero());
        }
        Jv.col(static_cast<Eigen::Index>(j)) = d_Ji_qj * jv.get();
      }
    }

    // ---- J_jvx_jv：线速度对关节速度，平凡地就是 J ----
    if (J_jvx_jv) J_jvx_jv.get()[i] = J[i];
  }
}

}  // namespace gpmp2
