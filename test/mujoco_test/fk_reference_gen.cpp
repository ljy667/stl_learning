// fk_reference_gen.cpp - Generate reference forward-kinematics poses from
// MuJoCo's own mj_forward for a fixed set of joint-angle test configs, so
// gtsam_test's gpmp2::Arm (DH-parameter based) implementation can be cross-
// validated against them for the R-1000iA/100F model.
//
// IMPORTANT: the test configs below (TEST_CONFIGS_DEG) must stay IN SYNC
// with the identical array in
//   gtsam_test/r1000_fk_crossvalidate.cpp
// If you change one, change the other.
//
// Output format (plain text, one line per config+body):
//   <config_idx> <body_name> <x> <y> <z> <r00> <r01> <r02> <r10> <r11> <r12> <r20> <r21> <r22>
// Position in metres, rotation matrix row-major (matches mjData::xmat layout).
//
// Poses are expressed RELATIVE TO base_link, not world: base_link sits on
// the (freejoint-mounted, currently user-positioned) chassis cart, and we
// want to validate just the arm's own kinematics independent of wherever
// the cart happens to be parked.

#include <cstdio>
#include <cstring>
#include <mujoco/mujoco.h>

struct JointInfo {
    int qpos_adr;
    const char* name;
};

// Must match gtsam_test/r1000_fk_crossvalidate.cpp exactly.
static const double TEST_CONFIGS_DEG[][6] = {
    {0, 0, 0, 0, 0, 0},
    {30, 0, 0, 0, 0, 0},
    {0, 20, 0, 0, 0, 0},
    {0, 0, 15, 0, 0, 0},
    {0, 0, 0, 25, 0, 0},
    {0, 0, 0, 0, -20, 0},
    {0, 0, 0, 0, 0, 40},
    {10, 15, -20, 25, -30, 35},
};
static const int NUM_CONFIGS = sizeof(TEST_CONFIGS_DEG) / sizeof(TEST_CONFIGS_DEG[0]);

// gpmp2's jpx[i] (i=0..5) is a DH frame whose ORIGIN and ORIENTATION
// correspond to two DIFFERENT MJCF bodies (see the derivation notes in
// gtsam_test/tools/derive_r1000_dh.py and r1000_fk_crossvalidate.cpp):
//   - position  matches body (i+2) ("j2_link"..."flange")  [a/d offset is
//     folded together with THIS step's rotation, landing one body later]
//   - orientation matches body (i+1) ("j1_link"..."j6_link") composed with
//     a fixed per-step DH twist offset (since MJCF has no own-joint
//     rotation applied yet at that point, while gpmp2's frame does include
//     the fixed Rx(alpha) twist for the NEXT step's benefit)
// So we need all 7 bodies here, not just the 6 "position" ones.
static const char* OUTPUT_BODIES[7] = {
    "j1_link", "j2_link", "j3_link", "j4_link", "j5_link", "j6_link", "flange"
};

int main() {
    setvbuf(stdout, NULL, _IONBF, 0);

    char error[1000];
    const char* xml_path = MUJOCO_TEST_SOURCE_DIR "/R1000iaBox.xml";
    mjModel* m = mj_loadXML(xml_path, NULL, error, sizeof(error));
    if (!m) { printf("Load failed: %s\n", error); return 1; }
    mjData* d = mj_makeData(m);

    JointInfo J[6];
    int nj = 0;
    for (int i = 0; i < m->nu && nj < 6; i++) {
        int jid = m->actuator_trnid[2 * i];
        if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
        J[nj].qpos_adr = m->jnt_qposadr[jid];
        J[nj].name = mj_id2name(m, mjOBJ_JOINT, jid);
        nj++;
    }
    if (nj != 6) { printf("Expected 6 arm joints, found %d\n", nj); return 1; }

    int body_id[7];
    for (int b = 0; b < 7; b++) {
        body_id[b] = mj_name2id(m, mjOBJ_BODY, OUTPUT_BODIES[b]);
        if (body_id[b] < 0) {
            printf("Body not found: %s\n", OUTPUT_BODIES[b]);
            return 1;
        }
    }
    int base_id = mj_name2id(m, mjOBJ_BODY, "base_link");
    if (base_id < 0) { printf("Body not found: base_link\n"); return 1; }

    const char* out_path = MUJOCO_TEST_SOURCE_DIR "/../gtsam_test/testdata/r1000_fk_reference.txt";
    FILE* out = fopen(out_path, "w");
    if (!out) { printf("Could not open output file: %s\n", out_path); return 1; }

    for (int c = 0; c < NUM_CONFIGS; c++) {
        mj_resetData(m, d);  // also resets the chassis freejoint to its default pose
        for (int i = 0; i < 6; i++)
            d->qpos[J[i].qpos_adr] = TEST_CONFIGS_DEG[c][i] * M_PI / 180.0;
        mj_forward(m, d);

        const double* base_pos = d->xpos + 3 * base_id;
        const double* base_mat = d->xmat + 9 * base_id;  // row-major 3x3

        for (int b = 0; b < 7; b++) {
            int bid = body_id[b];
            const double* xpos = d->xpos + 3 * bid;
            const double* xmat = d->xmat + 9 * bid;

            // Relative position: base_mat^T * (xpos - base_pos)
            double dp[3] = {xpos[0] - base_pos[0], xpos[1] - base_pos[1], xpos[2] - base_pos[2]};
            double rel_pos[3];
            for (int r = 0; r < 3; r++)
                rel_pos[r] = base_mat[0*3+r]*dp[0] + base_mat[1*3+r]*dp[1] + base_mat[2*3+r]*dp[2];

            // Relative rotation: base_mat^T * xmat
            double rel_mat[9];
            for (int r = 0; r < 3; r++)
                for (int cc = 0; cc < 3; cc++) {
                    double sum = 0.0;
                    for (int k = 0; k < 3; k++)
                        sum += base_mat[k*3+r] * xmat[k*3+cc];
                    rel_mat[r*3+cc] = sum;
                }

            fprintf(out, "%d %s %.12f %.12f %.12f", c, OUTPUT_BODIES[b], rel_pos[0], rel_pos[1], rel_pos[2]);
            for (int k = 0; k < 9; k++) fprintf(out, " %.12f", rel_mat[k]);
            fprintf(out, "\n");
        }
    }

    fclose(out);
    printf("Wrote %d configs x %d bodies to %s\n", NUM_CONFIGS, 7, out_path);

    mj_deleteData(d);
    mj_deleteModel(m);
    return 0;
}
