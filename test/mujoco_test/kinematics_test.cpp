/**
 *  @file  kinematics_test.cpp
 *  @brief 运动学层移植验证：gpmp2::Arm / RobotModel  vs  MuJoCo mj_forward
 *
 *  ── 与 gtsam_test 旧验证方式的区别 ──────────────────────────────────
 *  旧流程是两段式文件交换：
 *      mujoco_test/fk_reference_gen.exe  →  testdata/r1000_fk_reference.txt
 *                        ↓
 *      gtsam_test/r1000_fk_crossvalidate.exe 读文件比对
 *
 *  缺点：两份 TEST_CONFIGS_DEG 必须手工保持同步，改了模型或参数就得重跑两步，
 *  而且没法验证「雅可比」——文件里只有位姿。
 *
 *  这里改成**在线单进程对比**：同一份 MuJoCo 模型、同一组构型，直接算直接比。
 *  额外把三个雅可比都用中心差分验一遍，并把 forwardKinematics 的
 *  第 6/7 参数顺序也钉死（那是移植时最容易静默错位的地方）。
 *
 *  ── 六项检查 ────────────────────────────────────────────────────
 *   [1] FK 位置：jpx[i].translation()      ==  body(i+2) 相对 base_link
 *   [2] FK 朝向：jpx[i].rotation()*offset  ==  body(i+1) 相对 base_link
 *   [3] J_jpx_jp ：解析 6×dof  ==  中心差分
 *   [4] J_jvx_jp ：解析 3×dof  ==  中心差分（固定一个 v 才能测）
 *   [5] J_jvx_jv ：必须满足 jvx[i] == J_jvx_jv[i] * v（锁死参数顺序）
 *   [6] 球心雅可比：解析 3×dof  ==  中心差分
 *   附加：关节限位与 XML 一致性
 **/

#include <mujoco/mujoco.h>

#include <gpmp2/kinematics/ArmModel.h>

#include "r1000_model.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

// 测试构型（度）。最后一组是实际使用的 home 位，倒数第二组是大范围构型。
const double TEST_DEG[][6] = {
    {0, 0, 0, 0, 0, 0},
    {30, 0, 0, 0, 0, 0},
    {0, 20, 0, 0, 0, 0},
    {0, 0, 15, 0, 0, 0},
    {0, 0, 0, 25, 0, 0},
    {0, 0, 0, 0, -20, 0},
    {0, 0, 0, 0, 0, 40},
    {10, 15, -20, 25, -30, 35},
    {45, -60, 30, -120, 60, 90},
    {-90, -36.176, 3.747, 0.404, -94.183, -0.059},
};
const int NUM_CONFIGS = sizeof(TEST_DEG) / sizeof(TEST_DEG[0]);

// jpx[i] 的位置参考 body(i+2)，朝向参考 body(i+1)
const char* POS_BODIES[6] = {"j2_link", "j3_link", "j4_link",
                             "j5_link", "j6_link", "flange"};
const char* ORI_BODIES[6] = {"j1_link", "j2_link", "j3_link",
                             "j4_link", "j5_link", "j6_link"};

// 数值差分步长（弧度）
const double kH = 1e-6;

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const char* what, double err, double tol) {
  if (ok) {
    g_pass++;
  } else {
    g_fail++;
    std::printf("    [FAIL] %-34s err=%.3e  tol=%.1e\n", what, err, tol);
  }
}

/// MuJoCo 侧：设置 qpos → mj_forward → 返回 body 相对 base_link 的位姿
struct MjRig {
  mjModel* m = nullptr;
  mjData* d = nullptr;
  int qpos_adr[6] = {0};
  int pos_body[6] = {0};
  int ori_body[6] = {0};
  int base_id = -1;

  bool load(const char* xml) {
    char err[1000];
    m = mj_loadXML(xml, nullptr, err, sizeof(err));
    if (!m) {
      std::printf("Load failed: %s\n", err);
      return false;
    }
    d = mj_makeData(m);

    int nj = 0;
    for (int i = 0; i < m->nu && nj < 6; i++) {
      const int jid = m->actuator_trnid[2 * i];
      if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
      qpos_adr[nj++] = m->jnt_qposadr[jid];
    }
    if (nj != 6) {
      std::printf("Expected 6 arm hinge joints, found %d\n", nj);
      return false;
    }
    for (int i = 0; i < 6; i++) {
      pos_body[i] = mj_name2id(m, mjOBJ_BODY, POS_BODIES[i]);
      ori_body[i] = mj_name2id(m, mjOBJ_BODY, ORI_BODIES[i]);
      if (pos_body[i] < 0 || ori_body[i] < 0) {
        std::printf("Body not found: %s / %s\n", POS_BODIES[i], ORI_BODIES[i]);
        return false;
      }
    }
    base_id = mj_name2id(m, mjOBJ_BODY, "base_link");
    if (base_id < 0) {
      std::printf("Body not found: base_link\n");
      return false;
    }
    return true;
  }

  /// 返回相对 base_link 的位置与朝向
  void pose(int bid, double pos[3], double R[9]) const {
    const double* bp = d->xpos + 3 * base_id;
    const double* bm = d->xmat + 9 * base_id;  // 行主序 3×3
    const double* xp = d->xpos + 3 * bid;
    const double* xm = d->xmat + 9 * bid;

    const double dp[3] = {xp[0] - bp[0], xp[1] - bp[1], xp[2] - bp[2]};
    for (int r = 0; r < 3; r++)
      pos[r] = bm[0 * 3 + r] * dp[0] + bm[1 * 3 + r] * dp[1] + bm[2 * 3 + r] * dp[2];

    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++) {
        double s = 0.0;
        for (int k = 0; k < 3; k++) s += bm[k * 3 + r] * xm[k * 3 + c];
        R[r * 3 + c] = s;
      }
  }

  void forward(const gtsam::Vector& q) {
    mj_resetData(m, d);  // 底盘 freejoint 也复位到默认位姿
    for (int i = 0; i < 6; i++) d->qpos[qpos_adr[i]] = q(i);
    mj_forward(m, d);
  }

  ~MjRig() {
    if (d) mj_deleteData(d);
    if (m) mj_deleteModel(m);
  }
};

double frob(const gtsam::Matrix& a, const gtsam::Matrix& b) {
  return (a - b).norm();
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);

  const std::string xml = std::string(MUJOCO_TEST_SOURCE_DIR) + "/R1000iaBox.xml";
  MjRig rig;
  if (!rig.load(xml.c_str())) return 1;

  gpmp2::Arm arm = r1000::makeArm();
  gpmp2::ArmModel arm_model = r1000::makeArmModel();

  std::printf("=== Kinematics port validation ===\n");
  std::printf("Model   : %s\n", xml.c_str());
  std::printf("dof     : %zu   spheres: %zu\n\n", arm.dof(), arm_model.nr_body_spheres());

  const double d2r = M_PI / 180.0;

  // ============================================================
  // [0] 先算固定朝向偏置：R_mjcf_body(i+1) = R_jpx(i) * offset(i)
  //     用零位构型标定一次，之后所有构型都用它（它是常数，与 q 无关）
  // ============================================================
  const gtsam::Vector q0 = gtsam::Vector::Zero(6);
  gtsam::Matrix3 fixed_offset[6];
  {
    std::vector<gtsam::Pose3> jpx0;
    arm.forwardKinematics(q0, nullptr, jpx0, nullptr);
    rig.forward(q0);
    for (int i = 0; i < 6; i++) {
      double p[3], R[9];
      rig.pose(rig.ori_body[i], p, R);
      gtsam::Matrix3 Rm;
      for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) Rm(r, c) = R[r * 3 + c];
      fixed_offset[i] = jpx0[i].rotation().matrix().transpose() * Rm;
    }
  }

  // ============================================================
  // [1][2] FK 位置 / 朝向
  // ============================================================
  std::printf("[1][2] FK vs MuJoCo mj_forward\n");
  double worst_pos = 0.0, worst_rot = 0.0;
  for (int c = 0; c < NUM_CONFIGS; c++) {
    gtsam::Vector q(6);
    for (int i = 0; i < 6; i++) q(i) = TEST_DEG[c][i] * d2r;

    std::vector<gtsam::Pose3> jpx;
    arm.forwardKinematics(q, nullptr, jpx, nullptr);
    rig.forward(q);

    for (int i = 0; i < 6; i++) {
      double p[3], R[9];
      rig.pose(rig.pos_body[i], p, R);
      const gtsam::Point3 mj_pos(p[0], p[1], p[2]);
      const double e_pos = (jpx[i].translation() - mj_pos).norm();

      rig.pose(rig.ori_body[i], p, R);
      gtsam::Matrix3 Rm;
      for (int r = 0; r < 3; r++)
        for (int cc = 0; cc < 3; cc++) Rm(r, cc) = R[r * 3 + cc];
      const gtsam::Matrix3 pred = jpx[i].rotation().matrix() * fixed_offset[i];
      const double e_rot = (pred - Rm).norm();

      worst_pos = std::max(worst_pos, e_pos);
      worst_rot = std::max(worst_rot, e_rot);
      check(e_pos < 1e-9, "FK position", e_pos, 1e-9);
      check(e_rot < 1e-9, "FK orientation", e_rot, 1e-9);
    }
  }
  std::printf("  worst pos_err=%.3e  worst rot_err=%.3e  (%d configs x 6 links)\n",
              worst_pos, worst_rot, NUM_CONFIGS);

  // ============================================================
  // [3] J_jpx_jp：解析 vs 中心差分
  //     GTSAM 的位姿切空间增量用 p1.localCoordinates(p2) 取，
  //     差分 = localCoordinates(p(q-h), p(q+h)) / (2h)
  // ============================================================
  std::printf("\n[3] J_jpx_jp (pose w.r.t. q), analytic vs central difference\n");
  double worst_jpx = 0.0;
  {
    gtsam::Vector q(6);
    for (int i = 0; i < 6; i++) q(i) = TEST_DEG[7][i] * d2r;  // 用全非零构型

    std::vector<gtsam::Pose3> jpx;
    std::vector<gtsam::Matrix> J_jpx_jp;
    arm.forwardKinematics(q, nullptr, jpx, nullptr, J_jpx_jp);

    for (int j = 0; j < 6; j++) {
      gtsam::Vector qp = q, qm = q;
      qp(j) += kH;
      qm(j) -= kH;
      std::vector<gtsam::Pose3> px_p, px_m;
      arm.forwardKinematics(qp, nullptr, px_p, nullptr);
      arm.forwardKinematics(qm, nullptr, px_m, nullptr);

      for (int i = 0; i < 6; i++) {
        const gtsam::Vector6 num = px_m[i].localCoordinates(px_p[i]) / (2.0 * kH);
        const double e = (J_jpx_jp[i].col(j) - num).norm();
        worst_jpx = std::max(worst_jpx, e);
        check(e < 1e-6, "J_jpx_jp column", e, 1e-6);
      }
    }
  }
  std::printf("  worst err=%.3e over 6x6 entries\n", worst_jpx);

  // ============================================================
  // [4][5] J_jvx_jp / J_jvx_jv
  //     J_jvx_jp 是 d(线速度)/dq，必须固定一个 v 才能测；
  //     J_jvx_jv 是 d(线速度)/dv，恒等于 J，所以 jvx == J_jvx_jv * v。
  //     这两项一起把 forwardKinematics 的第 6/7 参数顺序钉死：
  //     若顺序错位，[4] 会拿到 J 而非导数，[5] 会拿到导数而非 J，两边都挂。
  // ============================================================
  std::printf("\n[4][5] J_jvx_jp / J_jvx_jv (parameter-order lock)\n");
  double worst_jvx_jp = 0.0, worst_jvx_jv = 0.0;
  {
    gtsam::Vector q(6);
    for (int i = 0; i < 6; i++) q(i) = TEST_DEG[7][i] * d2r;

    // 任取一个非零关节速度，避免退化
    gtsam::Vector v(6);
    v << 0.7, -1.1, 0.4, 1.3, -0.6, 0.9;

    std::vector<gtsam::Pose3> jpx;
    std::vector<gtsam::Vector3> jvx;
    std::vector<gtsam::Matrix> J_jpx_jp, J_jvx_jp, J_jvx_jv;
    arm.forwardKinematics(q, v, jpx, jvx, J_jpx_jp, J_jvx_jp, J_jvx_jv);

    // [5] 自洽性：jvx[i] == J_jvx_jv[i] * v
    for (int i = 0; i < 6; i++) {
      const gtsam::Vector3 pred = J_jvx_jv[i] * v;
      const double e = (jvx[i] - pred).norm();
      worst_jvx_jv = std::max(worst_jvx_jv, e);
      check(e < 1e-9, "J_jvx_jv consistency", e, 1e-9);
    }

    // [4] 数值差分：固定 v，只扰动 q
    for (int j = 0; j < 6; j++) {
      gtsam::Vector qp = q, qm = q;
      qp(j) += kH;
      qm(j) -= kH;
      std::vector<gtsam::Pose3> p1, p2;
      std::vector<gtsam::Vector3> v1, v2;
      arm.forwardKinematics(qp, v, p1, v1);
      arm.forwardKinematics(qm, v, p2, v2);
      for (int i = 0; i < 6; i++) {
        const gtsam::Vector3 num = (v1[i] - v2[i]) / (2.0 * kH);
        const double e = (J_jvx_jp[i].col(j) - num).norm();
        worst_jvx_jp = std::max(worst_jvx_jp, e);
        check(e < 1e-5, "J_jvx_jp column", e, 1e-5);
      }
    }
  }
  std::printf("  worst J_jvx_jp err=%.3e   worst J_jvx_jv err=%.3e\n",
              worst_jvx_jp, worst_jvx_jv);

  // ============================================================
  // [6] 球心雅可比：RobotModel 的链式法则
  // ============================================================
  std::printf("\n[6] sphere center jacobian (RobotModel chain rule)\n");
  double worst_sph = 0.0;
  {
    gtsam::Vector q(6);
    for (int i = 0; i < 6; i++) q(i) = TEST_DEG[7][i] * d2r;

    std::vector<gtsam::Point3> centers;
    std::vector<gtsam::Matrix> J_center;
    arm_model.sphereCenters(q, centers, J_center);

    const std::size_t n = arm_model.nr_body_spheres();
    for (int j = 0; j < 6; j++) {
      gtsam::Vector qp = q, qm = q;
      qp(j) += kH;
      qm(j) -= kH;
      std::vector<gtsam::Point3> cp, cm;
      arm_model.sphereCenters(qp, cp);
      arm_model.sphereCenters(qm, cm);
      for (std::size_t s = 0; s < n; s++) {
        const gtsam::Vector3 num = (cp[s] - cm[s]) / (2.0 * kH);
        const double e = (J_center[s].col(j) - num).norm();
        worst_sph = std::max(worst_sph, e);
        check(e < 1e-6, "sphere J column", e, 1e-6);
      }
    }
    std::printf("  %zu spheres x 6 joints, worst err=%.3e\n", n, worst_sph);

    // 附带：单球接口与全量接口结果一致
    for (std::size_t s = 0; s < n; s++) {
      gtsam::Matrix J1;
      const gtsam::Point3 p = arm_model.sphereCenter(s, q, J1);
      check((p - centers[s]).norm() < 1e-12, "sphereCenter single == batch", 
            (p - centers[s]).norm(), 1e-12);
      check(frob(J1, J_center[s]) < 1e-12, "sphereCenter J == batch J",
            frob(J1, J_center[s]), 1e-12);
    }
  }

  // ============================================================
  // [7] 关节限位一致性：r1000_model 的表 vs XML
  // ============================================================
  std::printf("\n[7] joint limits vs XML\n");
  {
    const gtsam::Matrix lim = r1000::jointPosLimits();
    double worst = 0.0;
    for (int i = 0; i < 6; i++) {
      const int jid = rig.m->actuator_trnid[2 * i];
      const double lo = rig.m->jnt_range[2 * jid];
      const double hi = rig.m->jnt_range[2 * jid + 1];
      worst = std::max(worst, std::max(std::abs(lim(i, 0) - lo),
                                       std::abs(lim(i, 1) - hi)));
      check(std::abs(lim(i, 0) - lo) < 1e-4 && std::abs(lim(i, 1) - hi) < 1e-4,
            "joint limit", std::max(std::abs(lim(i, 0) - lo),
                                    std::abs(lim(i, 1) - hi)), 1e-4);
    }
    std::printf("  worst diff=%.3e rad\n", worst);
  }

  // ============================================================
  // 汇总
  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("ALL CHECKS PASSED\n");
    std::printf("\n结论：\n");
    std::printf("  · Arm 的 q 就是 MJCF qpos（无需 J2-J3 耦合补偿）\n");
    std::printf("  · 位置对应 body(i+2)、朝向对应 body(i+1) 的错位映射成立\n");
    std::printf("  · 三个雅可比与数值差分一致，第 6/7 参数顺序正确\n");
  }
  return g_fail == 0 ? 0 : 1;
}
