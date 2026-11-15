// r1000_fk_crossvalidate.cpp - Cross-validate gpmp2::Arm's forward kinematics
// (instantiated with DH parameters derived in tools/derive_r1000_dh.py) for
// the FANUC R-1000iA/100F against reference poses computed independently by
// MuJoCo's own mj_forward (see ../mujoco_test/fk_reference_gen.cpp).
//
// IMPORTANT: TEST_CONFIGS_DEG below must stay IN SYNC with the identical
// array in ../mujoco_test/fk_reference_gen.cpp.
//
// Index mapping (see tools/derive_r1000_dh.py's derivation notes): gpmp2's
// jpx[i] (i=0..5) is a DH frame whose ORIGIN and ORIENTATION correspond to
// TWO DIFFERENT MJCF bodies:
//   - position: matches body (i+2) -- "j2_link".."flange" -- because the DH
//     a/d link offset is bundled together with THIS step's rotation, so it
//     lands one body later than in MJCF (where a body's own joint rotates
//     it about its OWN origin, not shifting that origin).
//   - orientation: matches body (i+1) -- "j1_link".."j6_link" -- composed
//     with a FIXED per-step rotation offset, since MJCF's body (i+1) does
//     NOT yet include its own joint's rotation at that point, whereas
//     gpmp2's frame already includes a fixed Rx(alpha_i) twist (added for
//     the *next* DH step's benefit, not tied to any joint angle).
// Both were confirmed empirically: position matches to ~1e-11 using the
// (i+2) mapping for every test config including all-joints-nonzero; using
// the (i+2) mapping for orientation too looked right only when the (i+1)-th
// joint itself was zero, and was off by exactly that joint's own rotation
// otherwise -- confirming the (i+1) mapping is the correct one for
// orientation.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtsam/geometry/Pose3.h>

#include "Arm.hpp"

namespace {

// Must match mujoco_test/fk_reference_gen.cpp exactly.
const double TEST_CONFIGS_DEG[][6] = {
    {0, 0, 0, 0, 0, 0},
    {30, 0, 0, 0, 0, 0},
    {0, 20, 0, 0, 0, 0},
    {0, 0, 15, 0, 0, 0},
    {0, 0, 0, 25, 0, 0},
    {0, 0, 0, 0, -20, 0},
    {0, 0, 0, 0, 0, 40},
    {10, 15, -20, 25, -30, 35},
};
const int NUM_CONFIGS = sizeof(TEST_CONFIGS_DEG) / sizeof(TEST_CONFIGS_DEG[0]);
// jpx[i]'s position reference (body i+2)
const char* POS_BODIES[6] = {
    "j2_link", "j3_link", "j4_link", "j5_link", "j6_link", "flange"
};
// jpx[i]'s orientation reference (body i+1)
const char* ORIENT_BODIES[6] = {
    "j1_link", "j2_link", "j3_link", "j4_link", "j5_link", "j6_link"
};

struct RefPose {
    gtsam::Point3 pos;
    gtsam::Matrix3 rot;
};

// key = "<config_idx> <body_name>"
std::map<std::string, RefPose> loadReference(const std::string& path) {
    std::map<std::string, RefPose> out;
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Could not open reference file: " + path);

    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);
        int cfg;
        std::string body;
        double x, y, z;
        gtsam::Matrix3 R;
        iss >> cfg >> body >> x >> y >> z;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                iss >> R(r, c);
        RefPose rp;
        rp.pos = gtsam::Point3(x, y, z);
        rp.rot = R;
        out[std::to_string(cfg) + " " + body] = rp;
    }
    return out;
}

gpmp2::Arm buildR1000Arm() {
    // From tools/derive_r1000_dh.py's validated output (self-check passed
    // with max error ~2e-16 reconstructing the known zero-config chain).
    gtsam::Vector a = (gtsam::Vector(6) << 0.3200000000, 0.8700000000, 0.2250000000,
                        0.0000000000, 0.0000000000, 0.0000000000).finished();
    gtsam::Vector alpha = (gtsam::Vector(6) << -1.5707963268, 3.1415926536, -1.5707963268,
                            1.5707963268, 1.5707963268, 0.0000000000).finished();
    gtsam::Vector d = (gtsam::Vector(6) << 0.0000000000, 0.0000000000, 0.0000000000,
                        -1.0150000000, 0.0000000000, -0.1900000000).finished();
    gtsam::Vector theta_bias = (gtsam::Vector(6) << 0.0000000000, -1.5707963268, 0.0000000000,
                                 0.0000000000, 3.1415926536, 0.0000000000).finished();
    // base_pose: identity rotation, translation (0,0,0.45) -- relative to base_link.
    gtsam::Pose3 base_pose(gtsam::Rot3(), gtsam::Point3(0, 0, 0.45));
    return gpmp2::Arm(6, a, alpha, d, base_pose, theta_bias);
}

}  // namespace

int main() {
    const std::string ref_path = std::string(GTSAM_TEST_SOURCE_DIR) + "/testdata/r1000_fk_reference.txt";
    std::map<std::string, RefPose> ref;
    try {
        ref = loadReference(ref_path);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[FAIL] %s\n", e.what());
        std::fprintf(stderr, "       Run mujoco_test's fk_reference_gen.exe first.\n");
        return 1;
    }

    gpmp2::Arm arm = buildR1000Arm();

    const double kPosTol = 1e-6;    // metres
    const double kRotTol = 1e-6;    // Frobenius norm of rotation-matrix difference

    // gpmp2's DH frames and MJCF's body frames use different (but each
    // internally consistent) local X/Y axis conventions, so their
    // orientations differ by a FIXED per-body rotation offset:
    //   R_mjco_body(i+1)(cfg) = R_gpmp2_jpx(i)(cfg) * FixedOffset(i)
    // Comparing raw or "relative-to-own-zero" rotations directly does NOT
    // cancel this offset in general (it's a similarity transform, not
    // equality) -- so compute FixedOffset(i) once from config 0 (where we
    // already know positions match exactly) and use it for every config.
    std::vector<gtsam::Matrix3> fixed_offset(6);
    {
        gtsam::Vector jp0 = gtsam::Vector::Zero(6);
        std::vector<gtsam::Pose3> jpx0;
        arm.forwardKinematics(jp0, std::nullopt, jpx0, std::nullopt);
        for (int i = 0; i < 6; i++) {
            gtsam::Matrix3 r0_ref = ref.at("0 " + std::string(ORIENT_BODIES[i])).rot;
            fixed_offset[i] = jpx0[i].rotation().matrix().transpose() * r0_ref;
        }
    }

    int n_checks = 0, n_fail = 0;

    for (int c = 0; c < NUM_CONFIGS; c++) {
        gtsam::Vector jp(6);
        for (int i = 0; i < 6; i++) jp(i) = TEST_CONFIGS_DEG[c][i] * M_PI / 180.0;

        std::vector<gtsam::Pose3> jpx;
        arm.forwardKinematics(jp, std::nullopt, jpx, std::nullopt);

        for (int i = 0; i < 6; i++) {
            const RefPose& rp_pos = ref.at(std::to_string(c) + " " + POS_BODIES[i]);
            const RefPose& rp_rot = ref.at(std::to_string(c) + " " + ORIENT_BODIES[i]);

            double pos_err = (jpx[i].translation() - rp_pos.pos).norm();

            gtsam::Matrix3 predicted = jpx[i].rotation().matrix() * fixed_offset[i];
            double rot_err = (predicted - rp_rot.rot).norm();

            bool ok = (pos_err < kPosTol) && (rot_err < kRotTol);
            n_checks++;
            if (!ok) n_fail++;

            std::printf("[%s] config=%d jpx[%d] (pos~%-7s rot~%-7s) pos_err=%.3e rot_err=%.3e\n",
                        ok ? "PASS" : "FAIL", c, i, POS_BODIES[i], ORIENT_BODIES[i], pos_err, rot_err);
        }
    }

    std::printf("\n%d/%d checks passed.\n", n_checks - n_fail, n_checks);
    return n_fail == 0 ? 0 : 1;
}
