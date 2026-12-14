/**
 *  @file  obstacle_factor_test.cpp
 *  @brief 避障因子验证：残差维度、雅可比、激活条件
 *
 *  ── 检查项 ──────────────────────────────────────────────────────────
 *   [1] 残差维度 = 球数（不是 3×球数）
 *   [2] 安全区残差全 0、雅可比全 0（hinge 的关键性质）
 *   [3] 危险区残差 > 0，且等于 ε − d
 *   [4] 一元因子雅可比 vs 数值差分
 *   [5] 四元 GP 因子雅可比 vs 数值差分（对 4 个变量分别验证）
 *
 *  ── 雅可比测试为什么要用大 ε ────────────────────────────────────────
 *  hinge 在 d > ε 时残差恒为 0、梯度恒为 0，此时数值差分和解析雅可比
 *  都是 0，测不出任何东西。所以把 ε 设得很大（2 m），让所有球都落在
 *  「危险区」，雅可比才非零、才有验证意义。
 *
 *  编译：cmake --build build --target obstacle_factor_test
 *  运行：./bin/obstacle_factor_test.exe
 **/

#include "collision/obstacle_factor.hpp"
#include "collision/sdf_builder.hpp"
#include "r1000_model.hpp"

#include <mujoco/mujoco.h>

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void report(const char* name, bool ok, double val, double tol) {
  std::printf("  [%s] %-48s val = %10.3e  (tol %.0e)\n",
              ok ? "PASS" : "FAIL", name, val, tol);
  if (!ok) ++g_fail;
  else ++g_pass;
}

/// 数值差分雅可比（列 j 对应第 j 个变量）
template <class F>
gtsam::Matrix numericJacobian(F&& f, const gtsam::Vector& q, double h = 1e-6) {
  const gtsam::Vector e0 = f(q);
  gtsam::Matrix J(e0.size(), q.size());
  for (int j = 0; j < q.size(); ++j) {
    gtsam::Vector qp = q, qm = q;
    qp(j) += h;
    qm(j) -= h;
    J.col(j) = (f(qp) - f(qm)) / (2.0 * h);
  }
  return J;
}

}  // namespace

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("=== obstacle factors ===\n\n");

  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
  mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) { std::printf("load failed: %s\n", err); return 1; }
  mjData* d = mj_makeData(m);
  mj_forward(m, d);

  const int base_body = mj_name2id(m, mjOBJ_BODY, "base_link");

  coll::SdfBuildOptions bo;
  bo.cell_size = 0.08;
  bo.bbox_min = gtsam::Point3(-1.5, -1.5, -0.3);
  bo.bbox_max = gtsam::Point3( 4.0,  2.5,  2.8);
  bo.robot_body_start = base_body;
  bo.verbose = false;
  const coll::SdfField sdf = coll::buildSdfFromMujoco(m, d, bo);

  const gpmp2::ArmModel robot = r1000::makeArmModel();
  const int n = static_cast<int>(robot.nr_body_spheres());
  const int dof = static_cast<int>(robot.dof());
  std::printf("robot: %d spheres, dof = %d\n", n, dof);

  const gtsam::Vector q0 = gtsam::Vector::Zero(6);
  const gtsam::Key kx = gtsam::Symbol('x', 0);
  const gtsam::Key kv = gtsam::Symbol('v', 0);
  const gtsam::Key kx2 = gtsam::Symbol('x', 1);
  const gtsam::Key kv2 = gtsam::Symbol('v', 1);

  // ============================================================
  std::printf("\n[1] residual dimension\n");
  {
    coll::ObstacleSdfFactorArm f(kx, robot, sdf, 0.02,
                                 gtsam::noiseModel::Isotropic::Sigma(n, 1e-2));
    const gtsam::Vector e = f.evaluateError(q0);
    std::printf("      err.size() = %ld (expect %d)\n", (long)e.size(), n);
    report("residual dim == number of spheres", e.size() == n,
           static_cast<double>(e.size()), static_cast<double>(n));
  }

  // ============================================================
  std::printf("\n[2] safe region -> zero residual and zero jacobian\n");
  {
    // 全零构型竖直朝上，离地面和箱子都远；eps 取小值确保安全
    coll::ObstacleSdfFactorArm f(kx, robot, sdf, 0.0,
                                 gtsam::noiseModel::Isotropic::Sigma(n, 1e-2));
    gtsam::Matrix H;
    const gtsam::Vector e = f.evaluateError(q0, &H);
    std::printf("      max |err| = %.3e, max |H| = %.3e\n",
                e.cwiseAbs().maxCoeff(), H.cwiseAbs().maxCoeff());
    report("safe: residual all zero", e.cwiseAbs().maxCoeff() < 1e-12,
           e.cwiseAbs().maxCoeff(), 1e-12);
    report("safe: jacobian all zero", H.cwiseAbs().maxCoeff() < 1e-12,
           H.cwiseAbs().maxCoeff(), 1e-12);
  }

  // ============================================================
  std::printf("\n[3] danger region -> positive residual\n");
  {
    const double eps = 2.0;   // 大裕度，保证所有球都激活
    coll::ObstacleSdfFactorArm f(kx, robot, sdf, eps,
                                 gtsam::noiseModel::Isotropic::Sigma(n, 1e-2));
    const gtsam::Vector e = f.evaluateError(q0);

    // 独立复核：err(s) 应该等于 eps + radius - d
    std::vector<gtsam::Point3> centers;
    robot.sphereCenters(q0, centers);
    double worst = 0.0;
    int active = 0;
    for (int s = 0; s < n; ++s) {
      const double total = robot.sphere_radius(s) + eps;
      const double dist = sdf.queryOrFar(centers[s]);
      const double expect = (dist > total) ? 0.0 : (total - dist);
      worst = std::max(worst, std::fabs(e(s) - expect));
      if (e(s) > 0.0) ++active;
    }
    std::printf("      %d / %d spheres active, worst |err - expected| = %.3e\n",
                active, n, worst);
    report("residual matches eps - d", worst < 1e-9, worst, 1e-9);
    report("large eps activates all spheres", active == n,
           static_cast<double>(active), static_cast<double>(n));
  }

  // ============================================================
  std::printf("\n[4] unary factor jacobian vs numeric\n");
  {
    const double eps = 2.0;
    coll::ObstacleSdfFactorArm f(kx, robot, sdf, eps,
                                 gtsam::noiseModel::Isotropic::Sigma(n, 1e-2));

    gtsam::Matrix H;
    f.evaluateError(q0, &H);

    const gtsam::Matrix Hn = numericJacobian(
        [&](const gtsam::Vector& q) { return f.evaluateError(q); }, q0, 1e-7);

    const double worst = (H - Hn).cwiseAbs().maxCoeff();
    std::printf("      H is %ldx%ld, worst |analytic - numeric| = %.3e\n",
                (long)H.rows(), (long)H.cols(), worst);
    report("unary jacobian correct", worst < 1e-5, worst, 1e-5);
  }

  // ============================================================
  std::printf("\n[5] GP (4-way) factor jacobian vs numeric\n");
  {
    const double eps = 2.0;
    const double dt = 0.05;
    const gtsam::SharedNoiseModel Qc =
        gtsam::noiseModel::Gaussian::Covariance(
            gtsam::Matrix::Identity(dof, dof) * 100.0);

    coll::ObstacleSdfFactorGPArm f(kx, kv, kx2, kv2, robot, sdf, eps,
                                   gtsam::noiseModel::Isotropic::Sigma(n, 1e-2),
                                   Qc, dt);

    gtsam::Vector v0 = gtsam::Vector::Zero(dof);
    gtsam::Vector q1 = q0;
    q1(0) = 0.15;
    gtsam::Vector v1 = gtsam::Vector::Zero(dof);
    v1(1) = 0.05;

    gtsam::Matrix H1, H2, H3, H4;
    const gtsam::Vector e = f.evaluateError(q0, v0, q1, v1, &H1, &H2, &H3, &H4);

    // 对四个变量分别做数值差分
    const double h = 1e-7;
    auto diff = [&](int which) {
      gtsam::Matrix J(static_cast<Eigen::Index>(n), static_cast<Eigen::Index>(dof));
      for (int j = 0; j < dof; ++j) {
        gtsam::Vector a0 = q0, b0 = v0, a1 = q1, b1 = v1;
        gtsam::Vector a0m = q0, b0m = v0, a1m = q1, b1m = v1;
        if (which == 0) { a0(j) += h; a0m(j) -= h; }
        if (which == 1) { b0(j) += h; b0m(j) -= h; }
        if (which == 2) { a1(j) += h; a1m(j) -= h; }
        if (which == 3) { b1(j) += h; b1m(j) -= h; }
        const gtsam::Vector ep = f.evaluateError(a0, b0, a1, b1);
        const gtsam::Vector em = f.evaluateError(a0m, b0m, a1m, b1m);
        J.col(j) = (ep - em) / (2.0 * h);
      }
      return J;
    };

    const double w1 = (H1 - diff(0)).cwiseAbs().maxCoeff();
    const double w2 = (H2 - diff(1)).cwiseAbs().maxCoeff();
    const double w3 = (H3 - diff(2)).cwiseAbs().maxCoeff();
    const double w4 = (H4 - diff(3)).cwiseAbs().maxCoeff();

    std::printf("      err.size() = %ld, |H1..H4| = %ldx%ld\n",
                (long)e.size(), (long)H1.rows(), (long)H1.cols());
    std::printf("      worst: dH1 %.2e  dH2 %.2e  dH3 %.2e  dH4 %.2e\n",
                w1, w2, w3, w4);
    report("GP factor dim == spheres", e.size() == n,
           static_cast<double>(e.size()), static_cast<double>(n));
    report("GP jacobian wrt x1", w1 < 1e-5, w1, 1e-5);
    report("GP jacobian wrt v1", w2 < 1e-5, w2, 1e-5);
    report("GP jacobian wrt x2", w3 < 1e-5, w3, 1e-5);
    report("GP jacobian wrt v2", w4 < 1e-5, w4, 1e-5);

    // 显式调用基类版本作为对照。比较增广信息矩阵，同时核对梯度、
    // 二次项和常数项，覆盖全部安全、部分激活和全部激活三种距离范围。
    gtsam::Values values;
    values.insert(kx, q0);
    values.insert(kv, v0);
    values.insert(kx2, q1);
    values.insert(kv2, v1);
    const auto compare = [&](const char* name, const gtsam::NoiseModelFactor& factor) {
      const auto full = factor.NoiseModelFactor::linearize(values)->augmentedInformation();
      const auto compact = factor.linearize(values)->augmentedInformation();
      const double delta = (compact - full).norm() / std::max(1.0, full.norm());
      report(name, delta < 1e-12, delta, 1e-12);
    };
    for (double margin : {0.0, 0.6, 2.0}) {
      const auto noise = gtsam::noiseModel::Isotropic::Sigma(n, 0.03);
      compare("compact unary", coll::ObstacleSdfFactorArm(kx, robot, sdf, margin, noise));
      compare("compact GP", coll::ObstacleSdfFactorGPArm(
          kx, kv, kx2, kv2, robot, sdf, margin, noise, Qc, dt));
    }
  }

  // ============================================================
  std::printf("\n----------------------------------------\n");
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  if (g_fail == 0) {
    std::printf("\n结论：残差维度正确、hinge 激活条件正确、解析雅可比与数值差分一致\n");
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  return g_fail == 0 ? 0 : 1;
}
