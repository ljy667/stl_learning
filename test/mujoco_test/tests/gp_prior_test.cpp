/**
 *  @file  gp_prior_test.cpp
 *  @brief GP 先验层移植验证（无 GUI、无 MuJoCo 依赖）
 *
 *  六项检查，每项对应一条可独立推导的理论结论：
 *
 *   [1] 恒速运动残差为零        —— 对应上游 testGaussianProcessPriorLinear
 *   [2] Q / Q^-1 与解析式一致    —— 论文式 (26)，且 Q*Q^-1 = I
 *   [3] 插值器端点性质          —— Lambda(0)=I, Psi(0)=0, Lambda(dt)=0, Psi(dt)=I
 *   [4] 解析雅可比 vs 数值差分   —— 四个常数块的正确性
 *   [5] 端到端：MAP 解 = 三次 Hermite
 *   [6] 6 轴向量化路径同样成立
 *
 *  编译：见 CMakeLists.txt 中 gp_prior_test 目标
 **/

#include <gpmp2/gp/GaussianProcessPriorLinear.h>
#include <gpmp2/gp/GaussianProcessInterpolatorLinear.h>

#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

#include <cstdio>
#include <cmath>
#include <vector>

using namespace gtsam;
using namespace gpmp2;

// ------------------------------------------------------------------
static int g_fail = 0;

static void report(const char* name, bool ok, double err, double tol) {
    printf("  [%s] %-46s max_err = %10.3e  (tol %.0e)\n",
           ok ? "PASS" : "FAIL", name, err, tol);
    if (!ok) ++g_fail;
}

// 三次 Hermite：起止速度为 0 时 q(u) = 3u^2 - 2u^3
static double cubicHermite(double u) { return 3.0 * u * u - 2.0 * u * u * u; }
// 其导数（对时间，区间长度 T）：v(u) = (6u - 6u^2) / T
static double cubicHermiteVel(double u, double T) { return (6.0 * u - 6.0 * u * u) / T; }

// ------------------------------------------------------------------
// [1] 恒速运动时残差应为 0
//     p1=0, v1=1, dt=0.1  =>  p2 = 0.1, v2 = 1
// ------------------------------------------------------------------
static void test1_constant_velocity() {
    printf("\n[1] GP prior residual is zero for exact constant-velocity motion\n");

    const size_t dof = 1;
    const double dt = 0.1;
    SharedNoiseModel Qc = noiseModel::Unit::Create(dof);

    GaussianProcessPriorLinear f(Symbol('x', 0), Symbol('v', 0),
                                 Symbol('x', 1), Symbol('v', 1), dt, Qc);

    Vector p1(1), v1(1), p2(1), v2(1);
    p1 << 0.0; v1 << 1.0;
    p2 << dt * 1.0; v2 << 1.0;

    Vector e = f.evaluateError(p1, v1, p2, v2);
    report("constant velocity -> e = 0", e.norm() < 1e-12, e.norm(), 1e-12);

    // 反向验证：位置偏 0.01 rad，残差第一行应为 0.01
    Vector p2b = p2; p2b(0) += 0.01;
    Vector eb = f.evaluateError(p1, v1, p2b, v2);
    double expect = -0.01;   // e_q = q1 + dt*v1 - q2 = -0.01
    report("position offset 0.01 -> e_q = -0.01",
           fabs(eb(0) - expect) < 1e-12, fabs(eb(0) - expect), 1e-12);
}

// ------------------------------------------------------------------
// [2] Q 与解析式一致，且 Q * Q^-1 = I
// ------------------------------------------------------------------
static void test2_covariance_matrices() {
    printf("\n[2] Q / Q^-1 match the closed form of Eq.(26)\n");

    const double dt = 0.1;
    const double qc = 0.1;
    Matrix QcMat(1, 1); QcMat << qc;

    Matrix Q = calcQ(QcMat, dt);
    Matrix Qi = calcQ_inv(QcMat, dt);

    const double a = dt * dt * dt / 3.0 * qc;
    const double b = dt * dt / 2.0 * qc;
    const double c = dt * qc;

    double errQ = std::max(std::max(fabs(Q(0, 0) - a), fabs(Q(0, 1) - b)),
                           std::max(fabs(Q(1, 0) - b), fabs(Q(1, 1) - c)));
    report("Q == [dt^3/3, dt^2/2; dt^2/2, dt]*Qc", errQ < 1e-15, errQ, 1e-15);

    Matrix I = Q * Qi;
    double errI = (I - Matrix::Identity(2, 2)).norm();
    report("Q * Q^-1 == I", errI < 1e-9, errI, 1e-9);

    // Phi 的定义
    Matrix Phi = calcPhi(1, dt);
    double errPhi = std::max(fabs(Phi(0, 0) - 1.0), fabs(Phi(0, 1) - dt));
    errPhi = std::max(errPhi, std::max(fabs(Phi(1, 0)), fabs(Phi(1, 1) - 1.0)));
    report("Phi == [1, dt; 0, 1]", errPhi < 1e-15, errPhi, 1e-15);
}

// ------------------------------------------------------------------
// [3] 插值器：端点性质 + 中点等于三次 Hermite
// ------------------------------------------------------------------
static void test3_interpolator() {
    printf("\n[3] Interpolator endpoints and midpoint\n");

    const size_t dof = 1;
    const double dt = 1.0;
    SharedNoiseModel Qc = noiseModel::Unit::Create(dof);

    Vector p1(1), v1(1), p2(1), v2(1);
    p1 << 0.0; v1 << 0.0;
    p2 << 1.0; v2 << 0.0;

    // tau = 0  -> 应等于左端
    GaussianProcessInterpolatorLinear i0(Qc, dt, 0.0);
    Vector q0 = i0.interpolatePose(p1, v1, p2, v2);
    Vector vv0 = i0.interpolateVelocity(p1, v1, p2, v2);
    report("tau=0   -> pose == pose1", fabs(q0(0) - 0.0) < 1e-12, fabs(q0(0)), 1e-12);
    report("tau=0   -> vel  == vel1 ", fabs(vv0(0) - 0.0) < 1e-12, fabs(vv0(0)), 1e-12);

    // tau = dt -> 应等于右端
    GaussianProcessInterpolatorLinear i1(Qc, dt, dt);
    Vector q1 = i1.interpolatePose(p1, v1, p2, v2);
    Vector vv1 = i1.interpolateVelocity(p1, v1, p2, v2);
    report("tau=dt  -> pose == pose2", fabs(q1(0) - 1.0) < 1e-12, fabs(q1(0) - 1.0), 1e-12);
    report("tau=dt  -> vel  == vel2 ", fabs(vv1(0) - 0.0) < 1e-12, fabs(vv1(0)), 1e-12);

    // tau = dt/2 -> 三次 Hermite: q=0.5, v=1.5
    GaussianProcessInterpolatorLinear ih(Qc, dt, dt * 0.5);
    Vector qh = ih.interpolatePose(p1, v1, p2, v2);
    Vector vh = ih.interpolateVelocity(p1, v1, p2, v2);
    report("tau=dt/2 -> q == 0.5 (Hermite)", fabs(qh(0) - 0.5) < 1e-12, fabs(qh(0) - 0.5), 1e-12);
    report("tau=dt/2 -> v == 1.5 (Hermite)", fabs(vh(0) - 1.5) < 1e-12, fabs(vh(0) - 1.5), 1e-12);
}

// ------------------------------------------------------------------
// [4] 解析雅可比 vs 中心差分
// ------------------------------------------------------------------
static void test4_jacobians() {
    printf("\n[4] Analytic Jacobians vs central differences\n");

    const size_t dof = 1;
    const double dt = 0.1;
    SharedNoiseModel Qc = noiseModel::Unit::Create(dof);

    GaussianProcessPriorLinear f(Symbol('x', 0), Symbol('v', 0),
                                 Symbol('x', 1), Symbol('v', 1), dt, Qc);

    Vector p1(1), v1(1), p2(1), v2(1);
    p1 << 0.10; v1 << 0.90;
    p2 << 0.25; v2 << 1.30;

    Matrix H1, H2, H3, H4;
    f.evaluateError(p1, v1, p2, v2, &H1, &H2, &H3, &H4);

    const double h = 1e-6;
    auto numJac = [&](int which) {
        Matrix H(2, dof);
        for (size_t j = 0; j < dof; ++j) {
            Vector a1 = p1, av1 = v1, a2 = p2, av2 = v2;
            Vector b1 = p1, bv1 = v1, b2 = p2, bv2 = v2;
            switch (which) {
                case 1: a1(j) += h; b1(j) -= h; break;
                case 2: av1(j) += h; bv1(j) -= h; break;
                case 3: a2(j) += h; b2(j) -= h; break;
                case 4: av2(j) += h; bv2(j) -= h; break;
            }
            H.col(j) = (f.evaluateError(a1, av1, a2, av2) -
                        f.evaluateError(b1, bv1, b2, bv2)) / (2 * h);
        }
        return H;
    };

    double e1 = (H1 - numJac(1)).cwiseAbs().maxCoeff();
    double e2 = (H2 - numJac(2)).cwiseAbs().maxCoeff();
    double e3 = (H3 - numJac(3)).cwiseAbs().maxCoeff();
    double e4 = (H4 - numJac(4)).cwiseAbs().maxCoeff();

    report("d e / d pose1", e1 < 1e-8, e1, 1e-8);
    report("d e / d vel1 ", e2 < 1e-8, e2, 1e-8);
    report("d e / d pose2", e3 < 1e-8, e3, 1e-8);
    report("d e / d vel2 ", e4 < 1e-8, e4, 1e-8);
}

// ------------------------------------------------------------------
// [5] 端到端：只有 GP 先验 + 端点先验时，MAP 解 = 三次 Hermite
// ------------------------------------------------------------------
static void test5_map_is_hermite() {
    printf("\n[5] End-to-end: MAP with GP prior + fixed endpoints == cubic Hermite\n");

    const size_t dof = 1;
    const int    N   = 20;        // 支撑点间隔数
    const double T   = 2.0;       // 总时长
    const double dt  = T / N;
    const double QcVal = 0.1;

    Vector start(dof), end(dof), zero = Vector::Zero(dof);
    start << 0.0;
    end   << 1.0;

    SharedNoiseModel Qc = noiseModel::Gaussian::Covariance(
        QcVal * Matrix::Identity(dof, dof));
    // 端点用很小的 sigma 近似硬约束
    SharedNoiseModel pin = noiseModel::Isotropic::Sigma(dof, 1e-5);

    NonlinearFactorGraph graph;
    Values init;

    for (int i = 0; i <= N; ++i) {
        Key kx = Symbol('x', i);
        Key kv = Symbol('v', i);

        // 直线初值（速度用每步位移，和上游 initArmTrajStraightLine 一致）
        double u = static_cast<double>(i) / N;
        Vector q(dof), v(dof);
        q = start + u * (end - start);
        v = (end - start) / static_cast<double>(N);

        init.insert(kx, q);
        init.insert(kv, v);

        if (i == 0) {
            graph.add(PriorFactor<Vector>(kx, start, pin));
            graph.add(PriorFactor<Vector>(kv, zero,  pin));
        } else if (i == N) {
            graph.add(PriorFactor<Vector>(kx, end,  pin));
            graph.add(PriorFactor<Vector>(kv, zero, pin));
        }

        if (i > 0) {
            graph.add(GaussianProcessPriorLinear(
                Symbol('x', i - 1), Symbol('v', i - 1), kx, kv, dt, Qc));
        }
    }

    GaussNewtonParams params;
    params.setMaxIterations(20);
    params.setRelativeErrorTol(1e-14);
    GaussNewtonOptimizer opt(graph, init, params);

    double errBefore = opt.error();
    Values result = opt.optimize();
    double errAfter = opt.error();

    printf("  initial error = %.6e, final error = %.6e, iterations = %d\n",
           errBefore, errAfter, opt.iterations());

    // 与解析三次 Hermite 比较
    double maxErrQ = 0.0, maxErrV = 0.0;
    for (int i = 0; i <= N; ++i) {
        double u = static_cast<double>(i) / N;
        Vector q = result.at<Vector>(Symbol('x', i));
        Vector v = result.at<Vector>(Symbol('v', i));
        maxErrQ = std::max(maxErrQ, fabs(q(0) - cubicHermite(u)));
        maxErrV = std::max(maxErrV, fabs(v(0) - cubicHermiteVel(u, T)));
    }
    report("q_i == 3u^2-2u^3", maxErrQ < 1e-6, maxErrQ, 1e-6);
    report("v_i == (6u-6u^2)/T", maxErrV < 1e-6, maxErrV, 1e-6);

    // 打印前几个点，方便肉眼核对
    printf("     i     u        q_opt      q_theory     v_opt      v_theory\n");
    for (int i = 0; i <= N; i += 4) {
        double u = static_cast<double>(i) / N;
        Vector q = result.at<Vector>(Symbol('x', i));
        Vector v = result.at<Vector>(Symbol('v', i));
        printf("    %2d  %5.3f   %9.6f  %9.6f   %9.6f  %9.6f\n",
               i, u, q(0), cubicHermite(u), v(0), cubicHermiteVel(u, T));
    }

    // Qc 只改变代价尺度，不改变形状（固定端点时）
    {
        const double QcVal2 = 1.0;   // 10 倍
        SharedNoiseModel Qc2 = noiseModel::Gaussian::Covariance(
            QcVal2 * Matrix::Identity(dof, dof));
        NonlinearFactorGraph g2;
        for (int i = 0; i <= N; ++i) {
            Key kx = Symbol('x', i), kv = Symbol('v', i);
            if (i == 0) {
                g2.add(PriorFactor<Vector>(kx, start, pin));
                g2.add(PriorFactor<Vector>(kv, zero,  pin));
            } else if (i == N) {
                g2.add(PriorFactor<Vector>(kx, end,  pin));
                g2.add(PriorFactor<Vector>(kv, zero, pin));
            }
            if (i > 0)
                g2.add(GaussianProcessPriorLinear(
                    Symbol('x', i - 1), Symbol('v', i - 1), kx, kv, dt, Qc2));
        }
        GaussNewtonOptimizer opt2(g2, init, params);
        Values r2 = opt2.optimize();

        double diff = 0.0;
        for (int i = 0; i <= N; ++i)
            diff = std::max(diff, (r2.at<Vector>(Symbol('x', i)) -
                                   result.at<Vector>(Symbol('x', i))).norm());
        report("Qc x10 -> same trajectory shape", diff < 1e-6, diff, 1e-6);
    }
}

// ------------------------------------------------------------------
// [6] 6 轴向量化路径
// ------------------------------------------------------------------
static void test6_six_dof() {
    printf("\n[6] 6-DOF vectorised path\n");

    const size_t dof = 6;
    const int    N   = 20;
    const double T   = 2.0;
    const double dt  = T / N;

    Vector start(dof), end(dof), zero = Vector::Zero(dof);
    start << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    end   << 1.0, -0.5, 0.8, 0.3, -1.2, 0.6;

    SharedNoiseModel Qc = noiseModel::Unit::Create(dof);
    SharedNoiseModel pin = noiseModel::Isotropic::Sigma(dof, 1e-5);

    NonlinearFactorGraph graph;
    Values init;
    for (int i = 0; i <= N; ++i) {
        Key kx = Symbol('x', i), kv = Symbol('v', i);
        double u = static_cast<double>(i) / N;
        init.insert(kx, start + u * (end - start));
        init.insert(kv, (end - start) / static_cast<double>(N));
        if (i == 0) {
            graph.add(PriorFactor<Vector>(kx, start, pin));
            graph.add(PriorFactor<Vector>(kv, zero,  pin));
        } else if (i == N) {
            graph.add(PriorFactor<Vector>(kx, end,  pin));
            graph.add(PriorFactor<Vector>(kv, zero, pin));
        }
        if (i > 0)
            graph.add(GaussianProcessPriorLinear(
                Symbol('x', i - 1), Symbol('v', i - 1), kx, kv, dt, Qc));
    }

    GaussNewtonParams params;
    params.setMaxIterations(20);
    params.setRelativeErrorTol(1e-14);
    GaussNewtonOptimizer opt(graph, init, params);
    Values result = opt.optimize();

    double maxErrQ = 0.0;
    for (int i = 0; i <= N; ++i) {
        double u = static_cast<double>(i) / N;
        Vector q = result.at<Vector>(Symbol('x', i));
        for (size_t j = 0; j < dof; ++j) {
            double theory = start(j) + cubicHermite(u) * (end(j) - start(j));
            maxErrQ = std::max(maxErrQ, fabs(q(j) - theory));
        }
    }
    report("all 6 joints follow cubic Hermite", maxErrQ < 1e-6, maxErrQ, 1e-6);
}

// ------------------------------------------------------------------
// [7] 因子代价的物理意义：把 0.5 e^T Q^-1 e 拆成「加速度能量 + 位置残差」
//
//     定义（一维，区间 [0, dt]）：
//        a  = (v2 - v1) / dt                     区间平均加速度
//        r' = 0.5*dt*(v1 + v2) - (q2 - q1)       梯形法位置残差
//
//     则恒有：
//        0.5 * e^T Q^-1 e  ==  0.5 * Qc * ( a^2 * dt  +  12 * r'^2 / dt^3 )
//
//     这一条是「为什么 MAP 解 = 最小加速度能量」的全部依据：
//     每个因子的代价 = 加速度平方 × 时间 + 一个位置项，
//     对所有区间求和就是 ∫|q''|^2 dt 的离散版本。
//     完全不需要「dt -> 0 的连续极限」这种说法。
// ------------------------------------------------------------------
static void test7_cost_decomposition() {
    printf("\n[7] GP prior cost == acceleration energy + position residual\n");

    const double dt = 0.1;
    const double qc = 1.0;
    Matrix QcMat(1, 1); QcMat << qc;
    const Matrix Qi = calcQ_inv(QcMat, dt);

    double worst = 0.0;
    double worst_rel = 0.0;
    int n = 0;
    // 网格扫一遍，避免随机数带来的偶然性
    for (int iq1 = -2; iq1 <= 2; ++iq1)
    for (int iv1 = -2; iv1 <= 2; ++iv1)
    for (int iq2 = -2; iq2 <= 2; ++iq2)
    for (int iv2 = -2; iv2 <= 2; ++iv2) {
        const double q1 = iq1 * 0.3, v1 = iv1 * 0.7;
        const double q2 = iq2 * 0.3, v2 = iv2 * 0.7;

        // 残差 e = [q1 + dt*v1 - q2 ; v1 - v2]
        Vector e(2);
        e << q1 + dt * v1 - q2, v1 - v2;
        const double cost = 0.5 * (e.transpose() * Qi * e)(0, 0);

        const double a  = (v2 - v1) / dt;
        const double rp = 0.5 * dt * (v1 + v2) - (q2 - q1);
        const double theory = 0.5 * qc * (a * a * dt + 12.0 * rp * rp / (dt * dt * dt));

        worst = std::max(worst, fabs(cost - theory));
        // 12/dt^3 会放大绝对误差，所以同时看相对误差
        const double scale = std::max(1.0, std::max(fabs(cost), fabs(theory)));
        worst_rel = std::max(worst_rel, fabs(cost - theory) / scale);
        ++n;
    }
    printf("         checked %d state pairs, dt=%.2f, Qc=%.1f\n", n, dt, qc);
    printf("         abs err %.2e (被 12/dt^3=%.0f 放大), rel err %.2e\n",
           worst, 12.0 / (dt * dt * dt), worst_rel);
    report("cost == 0.5*Qc*(a^2*dt + 12*r'^2/dt^3)", worst_rel < 1e-13, worst_rel, 1e-13);

    // 顺带展示：匀加速运动时 r'=0，代价纯净地等于加速度能量
    {
        const double v1 = 0.0, a = 2.0;
        const double q1 = 0.0;
        const double q2 = q1 + v1 * dt + 0.5 * a * dt * dt;   // 匀加速
        const double v2 = v1 + a * dt;

        Vector e(2);
        e << q1 + dt * v1 - q2, v1 - v2;
        const double cost = 0.5 * (e.transpose() * Qi * e)(0, 0);
        const double rp = 0.5 * dt * (v1 + v2) - (q2 - q1);

        printf("         uniform acceleration: cost=%.6e, a^2*dt/2=%.6e, r'=%.2e\n",
               cost, 0.5 * a * a * dt, rp);
        report("uniform accel -> cost == 0.5*a^2*dt", fabs(cost - 0.5 * a * a * dt) < 1e-12,
               fabs(cost - 0.5 * a * a * dt), 1e-12);
    }
}

// ------------------------------------------------------------------
int main() {
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("=== GPMP2 GP prior layer: port validation ===\n");
    printf("Theory: x_{i+1} = Phi*x_i + noise(0,Q),  Q = [dt^3/3, dt^2/2; dt^2/2, dt]*Qc\n");

    test1_constant_velocity();
    test2_covariance_matrices();
    test3_interpolator();
    test4_jacobians();
    test5_map_is_hermite();
    test6_six_dof();
    test7_cost_decomposition();

    printf("\n=== %s (%d failed) ===\n", g_fail == 0 ? "ALL PASS" : "FAILURES", g_fail);
    return g_fail == 0 ? 0 : 1;
}
