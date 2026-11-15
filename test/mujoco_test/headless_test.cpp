// headless_test.cpp - 关节跟踪精度 + J2-J3 耦合 + 阶跃响应测试
#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <mujoco/mujoco.h>

struct JointInfo {
    int actuator_id;
    int qpos_adr;
    int dof_adr;
    const char* name;
    double range[2];
    double center;
};

int main(int argc, const char** argv) {
    setvbuf(stdout, NULL, _IONBF, 0);

    // Select model: default R-1000iA, --m20id35 for old model
    const char* xml_file = "R1000iaBox.xml";
    double home_deg[6] = {0, 0, 0, 0, 0, 0};
    const char* robot_name = "R-1000iA/100F";
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--m20id35") == 0) {
            xml_file = "FanucwithBox.xml";
            static const double m20_home[6] = {-90.000, -36.176, 3.747, 0.404, -94.183, -0.059};
            memcpy(home_deg, m20_home, sizeof(home_deg));
            robot_name = "M20iD/35";
        }
    }

    char error[1000];
    char xml_path[1024];
    snprintf(xml_path, sizeof(xml_path), "%s/%s", MUJOCO_TEST_SOURCE_DIR, xml_file);

    printf("Robot: %s\n", robot_name);
    printf("Loading: %s\n", xml_path);

    mjModel* m = mj_loadXML(xml_path, NULL, error, sizeof(error));
    if (!m) { printf("Failed: %s\n", error); return 1; }
    mjData* d = mj_makeData(m);

    printf("Model: nq=%d, nv=%d, nu=%d\n", m->nq, m->nv, m->nu);

    // 关节映射
    JointInfo J[6];
    int nj = 0;
    for (int i = 0; i < m->nu && nj < 6; i++) {
        int jid = m->actuator_trnid[2*i];
        if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
        J[nj].actuator_id = i;
        J[nj].qpos_adr = m->jnt_qposadr[jid];
        J[nj].dof_adr = m->jnt_dofadr[jid];
        J[nj].name = mj_id2name(m, mjOBJ_JOINT, jid);
        J[nj].range[0] = m->jnt_range[jid*2];
        J[nj].range[1] = m->jnt_range[jid*2+1];
        // J2/J3 耦合: actuator_J3 = user_J3 + user_J2
        if (nj == 2) {
            J[nj].center = (home_deg[2] + home_deg[1]) * M_PI / 180.0;
        } else {
            J[nj].center = home_deg[nj] * M_PI / 180.0;
        }
        printf("  J%d: %s, user=%.3f°, actuator=%.4f rad (%.3f°)\n",
               nj+1, J[nj].name, home_deg[nj],
               J[nj].center, J[nj].center * 180.0 / M_PI);
        nj++;
    }
    printf("Mapped %d joints\n\n", nj);

    double dt = m->opt.timestep;

    // ================================================================
    // 测试 1: J2 阶跃响应 (无耦合补偿)
    // ================================================================
    printf("=== 测试 1: J2 阶跃响应 (无耦合补偿) ===\n");
    mj_resetData(m, d);
    for (int i = 0; i < nj; i++) {
        d->qpos[J[i].qpos_adr] = J[i].center;
        d->ctrl[J[i].actuator_id] = J[i].center;
    }
    mj_forward(m, d);

    // J2 阶跃: +0.3 rad (~17度), 其他保持 Home
    double j2_step = 0.3;
    double j2_target = J[1].center + j2_step;
    double j3_target = J[2].center;  // 不补偿, J3 目标不变

    printf("  J2 Home=%.4f, target=%.4f (step=+%.4f rad = %.1f deg)\n",
           J[1].center, j2_target, j2_step, j2_step*180/M_PI);
    printf("  J3 Home=%.4f (目标不变, 观察耦合偏移)\n\n", J[2].center);

    printf("  Time    J2_Target  J2_Actual  J2_Err   J3_Actual  J3_Drift  J2_Vel\n");
    double sim_t = 0;
    int settle_step = -1;
    double settle_threshold = 0.005;  // 0.005 rad ~0.3度

    for (int step = 0; step < (int)(5.0/dt); step++) {
        // 设置目标
        d->ctrl[J[1].actuator_id] = j2_target;
        d->ctrl[J[2].actuator_id] = j3_target;
        // 其他关节保持 Home
        d->ctrl[J[0].actuator_id] = J[0].center;
        d->ctrl[J[3].actuator_id] = J[3].center;
        d->ctrl[J[4].actuator_id] = J[4].center;
        d->ctrl[J[5].actuator_id] = J[5].center;

        // 重力补偿
        mj_step1(m, d);
        for (int i = 0; i < nj; i++)
            d->qfrc_applied[J[i].dof_adr] = d->qfrc_bias[J[i].dof_adr];
        mj_step2(m, d);
        sim_t += dt;

        double j2_actual = d->qpos[J[1].qpos_adr];
        double j2_err = fabs(j2_target - j2_actual);
        double j3_actual = d->qpos[J[2].qpos_adr];
        double j3_drift = j3_actual - J[2].center;
        double j2_vel = d->qvel[J[1].dof_adr];

        // 检测稳定
        if (settle_step < 0 && j2_err < settle_threshold && fabs(j2_vel) < 0.01) {
            settle_step = step;
            printf("  >>> J2 在 %.3fs 达到稳定 (误差<%.3f rad)\n", sim_t, settle_threshold);
        }

        // 每 0.1s 打印
        if (step % (int)(0.1/dt) == 0) {
            printf("  %.2fs   %8.4f  %8.4f  %8.4f  %8.4f  %8.4f  %8.4f\n",
                   sim_t, j2_target, j2_actual, j2_err, j3_actual, j3_drift, j2_vel);
        }
    }
    if (settle_step < 0) printf("  >>> J2 在 5s 内未达到稳定\n");
    printf("\n");

    // ================================================================
    // 测试 2: J2 阶跃响应 + J3 耦合补偿
    // ================================================================
    printf("=== 测试 2: J2 阶跃响应 + J3 耦合补偿 ===\n");
    printf("  耦合关系: J2 移动 dJ2 时, J3 目标补偿 -dJ2\n\n");

    mj_resetData(m, d);
    for (int i = 0; i < nj; i++) {
        d->qpos[J[i].qpos_adr] = J[i].center;
        d->ctrl[J[i].actuator_id] = J[i].center;
    }
    mj_forward(m, d);

    printf("  Time    J2_Target  J2_Actual  J2_Err   J3_Target  J3_Actual  J3_Err   J2_Vel\n");
    sim_t = 0;
    settle_step = -1;

    for (int step = 0; step < (int)(5.0/dt); step++) {
        // J2 目标 = Home + step
        double cur_j2_target = J[1].center + j2_step;
        // J3 目标 = Home + (J2_target - J2_home)  [耦合补偿: J2 转 +x 时 J3 被动 +x, actuator 需要 +x 抵消]
        double cur_j3_target = J[2].center + (cur_j2_target - J[1].center);

        d->ctrl[J[0].actuator_id] = J[0].center;
        d->ctrl[J[1].actuator_id] = cur_j2_target;
        d->ctrl[J[2].actuator_id] = cur_j3_target;
        d->ctrl[J[3].actuator_id] = J[3].center;
        d->ctrl[J[4].actuator_id] = J[4].center;
        d->ctrl[J[5].actuator_id] = J[5].center;

        mj_step1(m, d);
        for (int i = 0; i < nj; i++)
            d->qfrc_applied[J[i].dof_adr] = d->qfrc_bias[J[i].dof_adr];
        mj_step2(m, d);
        sim_t += dt;

        double j2_actual = d->qpos[J[1].qpos_adr];
        double j2_err = fabs(cur_j2_target - j2_actual);
        double j3_actual = d->qpos[J[2].qpos_adr];
        double j3_err = fabs(cur_j3_target - j3_actual);
        double j2_vel = d->qvel[J[1].dof_adr];

        if (settle_step < 0 && j2_err < settle_threshold && fabs(j2_vel) < 0.01) {
            settle_step = step;
            printf("  >>> J2 在 %.3fs 达到稳定\n", sim_t);
        }

        if (step % (int)(0.1/dt) == 0) {
            printf("  %.2fs   %8.4f  %8.4f  %8.4f  %8.4f  %8.4f  %8.4f  %8.4f\n",
                   sim_t, cur_j2_target, j2_actual, j2_err,
                   cur_j3_target, j3_actual, j3_err, j2_vel);
        }
    }
    if (settle_step < 0) printf("  >>> J2 在 5s 内未达到稳定\n");
    printf("\n");

    // ================================================================
    // 测试 3: 稳态精度
    // ================================================================
    printf("=== 测试 3: 稳态精度 (Home 位置 + 耦合补偿) ===\n");
    mj_resetData(m, d);
    for (int i = 0; i < nj; i++) {
        d->qpos[J[i].qpos_adr] = J[i].center;
        d->ctrl[J[i].actuator_id] = J[i].center;
    }
    mj_forward(m, d);

    printf("  Home 重力矩: J2=%.1f Nm, J3=%.1f Nm\n",
           d->qfrc_bias[J[1].dof_adr], d->qfrc_bias[J[2].dof_adr]);

    double steady_max[6] = {0};
    for (int step = 0; step < (int)(3.0/dt); step++) {
        // 耦合补偿: J3 目标 = J3_home - (J2_current_target - J2_home) = J3_home (因为 J2 也保持 home)
        for (int i = 0; i < nj; i++)
            d->ctrl[J[i].actuator_id] = J[i].center;

        mj_step1(m, d);
        for (int i = 0; i < nj; i++)
            d->qfrc_applied[J[i].dof_adr] = d->qfrc_bias[J[i].dof_adr];
        mj_step2(m, d);

        for (int i = 0; i < nj; i++) {
            double err = fabs(d->qpos[J[i].qpos_adr] - J[i].center);
            if (err > steady_max[i]) steady_max[i] = err;
        }
    }
    printf("  Joint       Steady Error\n");
    for (int i = 0; i < nj; i++)
        printf("  %-12s  %.6f rad (%.4f deg)\n", J[i].name, steady_max[i], steady_max[i]*180/M_PI);

    mj_deleteData(d);
    mj_deleteModel(m);
    return 0;
}
