
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <chrono>
#include <thread>
#include <algorithm>
#include <vector>
#include <numeric>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "collision_spheres_viz.hpp"
#include "r1000_model.hpp"

// MuJoCo data structures
mjModel *m = NULL;
mjData *d = NULL;
mjvCamera cam;
mjvOption opt;
mjvScene scn;
mjrContext con;
mjvPerturb pert;   // body selection + drag state

// mouse interaction
bool button_left = false;
bool button_middle = false;
bool button_right = false;
double lastx = 0;
double lasty = 0;

// Single-joint drag (KINEMATIC mode only): index into joint_map, or -1.
int drag_joint_idx = -1;

// ============================================================
// Control Mode
// ============================================================
enum ControlMode {
    MODE_KINEMATIC = 0,   // Direct qpos write, no physics
    MODE_DYNAMICS,        // mj_step + actuator + gravity comp
    MODE_COUNT
};

const char* mode_name[] = {"KINEMATIC", "DYNAMICS"};
const char* mode_desc[] = {"Direct qpos (no physics)", "Actuator + gravity comp"};
ControlMode current_mode = MODE_KINEMATIC;
bool paused = false;

// ============================================================
// Joint Mapping
// ============================================================
struct JointMap {
    int actuator_id;
    int joint_id;
    int qpos_adr;
    int dof_adr;
    const char* name;
    double range[2];
    double user_angle;   // Teach pendant angle (degrees)
    double center;       // Actuator command (radians, with coupling comp)
    double test_amp;     // Dynamics test amplitude (rad)
    double test_freq;    // Dynamics test frequency (Hz)
};

int num_robot_joints = 0;
JointMap joint_map[6];

// Robot model config (selected at startup)
struct RobotConfig {
    const char* xml_file;
    const char* title;
    double home_deg[6];
    double cam_lookat[3];
    double cam_distance;
    double cam_azimuth;
    double cam_elevation;
};

static const RobotConfig ROBOT_CONFIGS[] = {
    // R-1000iA/100F (default)
    {
        "R1000iaBox.xml",
        "FANUC R-1000iA/100F",
        {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},  // Home: all zeros (straight up)
        {0.8, 0, 1.5}, 4.5, 135, -25
    },
    // M20iD/35 (legacy)
    {
        "FanucwithBox.xml",
        "FANUC M20iD/35",
        {-90.000, -36.176, 3.747, 0.404, -94.183, -0.059},
        {0.8, 0, 1.2}, 4.0, 135, -25
    },
};

int robot_config_idx = 0;  // Default: R-1000iA/100F
const RobotConfig* robot_cfg = &ROBOT_CONFIGS[0];

// Home position (teach pendant degrees) - set from config
double HOME_DEG[6];

// User degrees -> actuator radians (with J3 coupling)
double user_to_actuator_rad(int idx, const double deg[6]) {
    if (idx == 2)
        return (deg[2] + deg[1]) * M_PI / 180.0;  // J3 = user_J3 + user_J2
    return deg[idx] * M_PI / 180.0;
}

// Actuator radians -> user degrees
double actuator_to_user_deg(int idx, const double rad[6]) {
    if (idx == 2)
        return rad[2] * 180.0 / M_PI - rad[1] * 180.0 / M_PI;  // user_J3 = actuator_J3 - J2
    return rad[idx] * 180.0 / M_PI;
}

void init_joint_map() {
    num_robot_joints = 0;
    for (int i = 0; i < m->nu && num_robot_joints < 6; i++) {
        int jid = m->actuator_trnid[2*i];
        if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;

        JointMap& jm = joint_map[num_robot_joints];
        jm.actuator_id = i;
        jm.joint_id = jid;
        jm.qpos_adr = m->jnt_qposadr[jid];
        jm.dof_adr = m->jnt_dofadr[jid];
        jm.name = mj_id2name(m, mjOBJ_JOINT, jid);
        jm.range[0] = m->jnt_range[jid*2];
        jm.range[1] = m->jnt_range[jid*2+1];
        jm.user_angle = HOME_DEG[num_robot_joints];
        jm.center = user_to_actuator_rad(num_robot_joints, HOME_DEG);

        double full_range = jm.range[1] - jm.range[0];
        jm.test_amp = std::min(full_range * 0.25, 0.8);
        jm.test_freq = 0.15 + num_robot_joints * 0.02;

        printf("  J%d: %s, user=%.3f deg, actuator=%.4f rad (%.3f deg)\n",
               num_robot_joints+1, jm.name, jm.user_angle,
               jm.center, jm.center * 180.0 / M_PI);
        num_robot_joints++;
    }
    printf("Mapped %d joints\n\n", num_robot_joints);
}

// ============================================================
// Tracking Error (Dynamics mode)
// ============================================================
struct TrackingError {
    double target[6];       // Current target (rad)
    double actual[6];       // Current actual qpos (rad)
    double error[6];        // target - actual (rad)
    double error_deg[6];    // error in degrees
    double abs_error_deg[6];// absolute error in degrees
    double max_error_deg[6];// Running max error (degrees)
    double rms_error_deg;   // Overall RMS error (degrees)
    double rms_per_joint[6];// Per-joint RMS (degrees)
    int    sample_count;    // For RMS averaging

    void reset() {
        memset(this, 0, sizeof(TrackingError));
    }

    void update(JointMap* jm, int n, mjData* d) {
        sample_count++;
        double sum_sq = 0.0;
        for (int i = 0; i < n; i++) {
            target[i] = d->ctrl[jm[i].actuator_id];
            actual[i] = d->qpos[jm[i].qpos_adr];
            // For J3, the "real" target after coupling comp is in ctrl,
            // but user-visible target needs inverse coupling
            error[i] = target[i] - actual[i];
            error_deg[i] = error[i] * 180.0 / M_PI;
            abs_error_deg[i] = fabs(error_deg[i]);
            if (abs_error_deg[i] > max_error_deg[i])
                max_error_deg[i] = abs_error_deg[i];
            // Running RMS: rms = sqrt(sum_sq / n)
            rms_per_joint[i] = sqrt(
                (rms_per_joint[i] * rms_per_joint[i] * (sample_count - 1) +
                 error_deg[i] * error_deg[i]) / sample_count);
            sum_sq += error_deg[i] * error_deg[i];
        }
        rms_error_deg = sqrt(sum_sq / n);
    }
};

TrackingError track_err;

// ============================================================
// J2-J3 Coupling Compensation (Dynamics mode)
// ============================================================
void apply_coupling_compensation() {
    if (num_robot_joints < 3) return;
    double j2_delta = d->ctrl[joint_map[1].actuator_id] - joint_map[1].center;
    double j3_target = d->ctrl[joint_map[2].actuator_id];
    d->ctrl[joint_map[2].actuator_id] = j3_target + j2_delta;
}

// ============================================================
// P2P Kinematic Controller
// ============================================================
struct MotionPoint {
    double angles[6];
    double duration;
};

struct P2PController {
    double current_pos[6];
    double start_pos[6];
    double target_pos[6];
    double move_time;
    double elapsed;
    bool   moving;
    std::vector<MotionPoint> queue;
    size_t queue_idx;

    void init(const double home[6]) {
        for (int i = 0; i < 6; i++) {
            current_pos[i] = home[i];
            start_pos[i] = home[i];
            target_pos[i] = home[i];
        }
        move_time = 0; elapsed = 0; moving = false;
        queue.clear(); queue_idx = 0;
    }

    void add_point(const double angles[6], double duration) {
        MotionPoint p;
        for (int i = 0; i < 6; i++) p.angles[i] = angles[i];
        p.duration = duration;
        queue.push_back(p);
    }

    void clear_queue() { queue.clear(); queue_idx = 0; moving = false; }

    bool start_next() {
        if (queue_idx >= queue.size()) { moving = false; return false; }
        for (int i = 0; i < 6; i++) {
            start_pos[i] = current_pos[i];
            target_pos[i] = queue[queue_idx].angles[i];
        }
        move_time = queue[queue_idx].duration;
        elapsed = 0; moving = true; queue_idx++;
        return true;
    }

    void update(double dt) {
        if (!moving) {
            if (queue_idx < queue.size()) start_next();
            return;
        }
        elapsed += dt;
        double t = elapsed / move_time;
        if (t >= 1.0) { t = 1.0; moving = false; }
        double s = 0.5 * (1.0 - cos(M_PI * t));
        for (int i = 0; i < 6; i++)
            current_pos[i] = start_pos[i] + s * (target_pos[i] - start_pos[i]);
    }

    void sync_from_qpos() {
        for (int i = 0; i < num_robot_joints; i++)
            current_pos[i] = d->qpos[joint_map[i].qpos_adr];
        moving = false;
        queue.clear();
        queue_idx = 0;
    }
};

P2PController p2p;

// ============================================================
// Collision Spheres (GPMP2 planning model)
// ============================================================
// 画的是 r1000::makeArmModel() 里那 15 个球，也就是 GPMP2 避障因子
// 将来要用的同一套球。只对 R-1000iA 有效（DH 参数与球模型都是它的）。
collviz::CollisionSpheresViz sph_viz;
bool spheres_supported = false;

// ============================================================
// Preset Motions (user degrees)
// ============================================================
void set_target_user_deg(const double deg[6], double duration) {
    double actuator_rad[6];
    for (int i = 0; i < 6; i++)
        actuator_rad[i] = user_to_actuator_rad(i, deg);
    p2p.add_point(actuator_rad, duration);
}

void go_home() {
    set_target_user_deg(HOME_DEG, 2.0);
    printf("[P2P] -> Home\n");
}

void motion_sweep() {
    p2p.clear_queue();
    double pt[6];
    for (int i = 0; i < 6; i++) pt[i] = HOME_DEG[i];

    pt[0] = 0.0; set_target_user_deg(pt, 2.0);
    pt[0] = HOME_DEG[0]; set_target_user_deg(pt, 2.0);
    pt[1] = 30.0; set_target_user_deg(pt, 2.0);
    pt[1] = HOME_DEG[1]; set_target_user_deg(pt, 2.0);
    pt[2] = 60.0; set_target_user_deg(pt, 2.0);
    pt[2] = HOME_DEG[2]; set_target_user_deg(pt, 2.0);
    pt[3] = 90.0; set_target_user_deg(pt, 2.0);
    pt[3] = HOME_DEG[3]; set_target_user_deg(pt, 2.0);
    pt[4] = 0.0; set_target_user_deg(pt, 2.0);
    pt[4] = HOME_DEG[4]; set_target_user_deg(pt, 2.0);
    pt[5] = 90.0; set_target_user_deg(pt, 2.0);
    pt[5] = HOME_DEG[5]; set_target_user_deg(pt, 2.0);

    printf("[P2P] Joint sweep\n");
}

void motion_all() {
    p2p.clear_queue();
    double pt1[6] = {0.0, 20.0, 40.0, 45.0, -45.0, 45.0};
    double pt2[6] = {-60.0, -10.0, -20.0, -45.0, 45.0, -45.0};
    set_target_user_deg(pt1, 2.0);
    set_target_user_deg(pt2, 2.0);
    set_target_user_deg(HOME_DEG, 2.0);
    printf("[P2P] All-joint motion\n");
}

// ============================================================
// Dynamics Mode: Sinusoidal / Step
// ============================================================
int dyn_selected_joint = 0;

enum DynMode {
    DYN_SIN_ALL = 0,
    DYN_SIN_SINGLE,
    DYN_STEP,
    DYN_HOLD,
    DYN_COUNT
};
const char* dyn_mode_name[] = {"SinAll", "SinSingle", "Step", "Hold"};
DynMode dyn_mode = DYN_SIN_ALL;
double dyn_sim_time = 0;

void dyn_compute_targets() {
    for (int i = 0; i < num_robot_joints; i++)
        d->ctrl[joint_map[i].actuator_id] = joint_map[i].center;

    switch (dyn_mode) {
        case DYN_SIN_ALL:
            for (int i = 0; i < num_robot_joints; i++)
                d->ctrl[joint_map[i].actuator_id] = joint_map[i].center +
                    joint_map[i].test_amp * sin(2.0 * M_PI * joint_map[i].test_freq * dyn_sim_time);
            break;
        case DYN_SIN_SINGLE:
            if (dyn_selected_joint < num_robot_joints) {
                int j = dyn_selected_joint;
                d->ctrl[joint_map[j].actuator_id] = joint_map[j].center +
                    joint_map[j].test_amp * sin(2.0 * M_PI * joint_map[j].test_freq * dyn_sim_time);
            }
            break;
        case DYN_STEP:
            if (dyn_selected_joint < num_robot_joints) {
                int j = dyn_selected_joint;
                double amp = joint_map[j].test_amp;
                double cycle = fmod(dyn_sim_time, 6.0);
                if (cycle < 2.0)      d->ctrl[joint_map[j].actuator_id] = joint_map[j].center + amp;
                else if (cycle < 4.0) d->ctrl[joint_map[j].actuator_id] = joint_map[j].center;
                else                  d->ctrl[joint_map[j].actuator_id] = joint_map[j].center - amp;
            }
            break;
        case DYN_HOLD:
            break;
    }
    apply_coupling_compensation();
}

// ============================================================
// Mode Switching
// ============================================================
void switch_mode(ControlMode new_mode) {
    if (new_mode == current_mode) return;

    pert.active = 0;

    if (new_mode == MODE_KINEMATIC) {
        p2p.sync_from_qpos();
        printf("[Switch] -> KINEMATIC (direct qpos)\n");
    } else {
        for (int i = 0; i < num_robot_joints; i++) {
            d->ctrl[joint_map[i].actuator_id] = d->qpos[joint_map[i].qpos_adr];
            d->qvel[joint_map[i].dof_adr] = 0;
        }
        apply_coupling_compensation();
        dyn_sim_time = 0;
        track_err.reset();
        printf("[Switch] -> DYNAMICS (actuator + gravity comp)\n");
    }
    current_mode = new_mode;
}

// ============================================================
// Keyboard
// ============================================================
void print_help() {
    printf("\n=== %s Joint Motion Test ===\n", robot_cfg->title);
    printf("Mode: %s\n\n", mode_name[current_mode]);
    printf("  [Tab]  Switch mode (KINEMATIC <-> DYNAMICS)\n");
    printf("  --- KINEMATIC ---\n");
    printf("  [1]   Joint sweep\n");
    printf("  [2]   All-joint motion\n");
    printf("  [3]   Go Home\n");
    printf("  [4]   Stop motion\n");
    printf("  --- DYNAMICS ---\n");
    printf("  [F1]  Sinusoidal all joints\n");
    printf("  [F2]  Sinusoidal single joint\n");
    printf("  [F3]  Step response\n");
    printf("  [F4]  Hold position\n");
    printf("  [1-6] Select joint (single joint mode)\n");
    printf("  [R]   Reset tracking error stats\n");
    printf("  --- General ---\n");
    printf("  [Space]     Pause/Resume\n");
    printf("  [Backspace] Reset to Home\n");
    if (spheres_supported)
        printf("  [V]   Show/hide GPMP2 collision spheres\n");
    if (spheres_supported)
        printf("  [B]   Sphere color: per-link <-> single\n");
    printf("  [H]   Help\n");
    printf("  [ESC] Exit\n");
    printf("  --- Drag (any model) ---\n");
    printf("  [Ctrl+LeftDrag]  Apply torque / rotate selected body\n");
    printf("  [Ctrl+RightDrag] Apply force / translate selected body\n");
    printf("  (KINEMATIC: dragging an arm link (J1-J6) instead rotates just\n");
    printf("   that link's own joint directly; dragging anything else\n");
    printf("   (e.g. the cart) is a direct pose drag; paused: same pose\n");
    printf("   drag; DYNAMICS + running: force drag via physics)\n\n");
}

void keyboard(GLFWwindow *window, int key, int scancode, int act, int mods) {
    if (act != GLFW_PRESS) return;
    switch (key) {
        case GLFW_KEY_ESCAPE:
            glfwSetWindowShouldClose(window, GLFW_TRUE);
            break;
        case GLFW_KEY_TAB:
            switch_mode(current_mode == MODE_KINEMATIC ? MODE_DYNAMICS : MODE_KINEMATIC);
            print_help();
            break;
        case GLFW_KEY_BACKSPACE:
            pert.active = 0;
            if (current_mode == MODE_KINEMATIC) {
                p2p.clear_queue();
                double home_rad[6];
                for (int i = 0; i < num_robot_joints; i++)
                    home_rad[i] = joint_map[i].center;
                p2p.init(home_rad);
                for (int i = 0; i < num_robot_joints; i++)
                    d->qpos[joint_map[i].qpos_adr] = joint_map[i].center;
            } else {
                mj_resetData(m, d);
                for (int i = 0; i < num_robot_joints; i++) {
                    d->qpos[joint_map[i].qpos_adr] = joint_map[i].center;
                    d->ctrl[joint_map[i].actuator_id] = joint_map[i].center;
                }
                dyn_sim_time = 0;
                track_err.reset();
            }
            mj_forward(m, d);
            printf("[Reset] Home\n");
            break;
        case GLFW_KEY_SPACE:
            paused = !paused;
            printf("[%s]\n", paused ? "PAUSED" : "RESUMED");
            break;
        case GLFW_KEY_H:
            print_help();
            break;
        case GLFW_KEY_V:
            if (spheres_supported) {
                sph_viz.toggle();
                printf("[Spheres] %s (%zu spheres)\n",
                       sph_viz.visible() ? "ON" : "OFF", sph_viz.numSpheres());
            }
            break;
        case GLFW_KEY_B:
            if (spheres_supported) {
                sph_viz.toggleColorMode();
                printf("[Spheres] color = %s\n",
                       sph_viz.perLinkColor() ? "per-link" : "single");
            }
            break;
        case GLFW_KEY_R:
            if (current_mode == MODE_DYNAMICS) {
                track_err.reset();
                printf("[Tracking] Error stats reset\n");
            }
            break;

        case GLFW_KEY_1:
            if (current_mode == MODE_KINEMATIC) { motion_sweep(); break; }
            if (current_mode == MODE_DYNAMICS) { dyn_selected_joint = 0; printf("[Select] J1\n"); }
            break;
        case GLFW_KEY_2:
            if (current_mode == MODE_KINEMATIC) { motion_all(); break; }
            if (current_mode == MODE_DYNAMICS) { dyn_selected_joint = 1; printf("[Select] J2\n"); }
            break;
        case GLFW_KEY_3:
            if (current_mode == MODE_KINEMATIC) { go_home(); break; }
            if (current_mode == MODE_DYNAMICS) { dyn_selected_joint = 2; printf("[Select] J3\n"); }
            break;
        case GLFW_KEY_4:
            if (current_mode == MODE_KINEMATIC) { p2p.clear_queue(); printf("[Stop]\n"); break; }
            if (current_mode == MODE_DYNAMICS) { dyn_selected_joint = 3; printf("[Select] J4\n"); }
            break;
        case GLFW_KEY_5:
            if (current_mode == MODE_DYNAMICS) { dyn_selected_joint = 4; printf("[Select] J5\n"); }
            break;
        case GLFW_KEY_6:
            if (current_mode == MODE_DYNAMICS) { dyn_selected_joint = 5; printf("[Select] J6\n"); }
            break;

        case GLFW_KEY_F1:
            if (current_mode == MODE_DYNAMICS) { dyn_mode = DYN_SIN_ALL; dyn_sim_time = 0; track_err.reset(); printf("[DYN] SinAll\n"); }
            break;
        case GLFW_KEY_F2:
            if (current_mode == MODE_DYNAMICS) { dyn_mode = DYN_SIN_SINGLE; dyn_sim_time = 0; track_err.reset(); printf("[DYN] SinSingle J%d\n", dyn_selected_joint+1); }
            break;
        case GLFW_KEY_F3:
            if (current_mode == MODE_DYNAMICS) { dyn_mode = DYN_STEP; dyn_sim_time = 0; track_err.reset(); printf("[DYN] Step J%d\n", dyn_selected_joint+1); }
            break;
        case GLFW_KEY_F4:
            if (current_mode == MODE_DYNAMICS) { dyn_mode = DYN_HOLD; printf("[DYN] Hold\n"); }
            break;
    }
}

// ============================================================
// Mouse
// ============================================================
void mouse_button(GLFWwindow *window, int button, int act, int mods) {
    button_left = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
    button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
    button_right = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
    glfwGetCursorPos(window, &lastx, &lasty);

    bool mod_ctrl = (mods & GLFW_MOD_CONTROL) != 0;

    // Ctrl + press (left or right) on a body: select it and start dragging.
    if (act == GLFW_PRESS && mod_ctrl &&
        (button == GLFW_MOUSE_BUTTON_LEFT || button == GLFW_MOUSE_BUTTON_RIGHT)) {
        int width, height;
        glfwGetWindowSize(window, &width, &height);
        if (width > 0 && height > 0) {
            mjtNum relx = lastx / width;
            mjtNum rely = (height - lasty) / height;
            mjtNum aspect = (mjtNum)width / (mjtNum)height;

            mjtNum selpnt[3];
            int selgeom, selflex, selskin;
            int selbody = mjv_select(m, d, &opt, aspect, relx, rely, &scn,
                                      selpnt, &selgeom, &selflex, &selskin);

            drag_joint_idx = -1;

            // In KINEMATIC mode, dragging one of the robot's own arm
            // links should rotate that link's own joint directly (no
            // physics, no IK) instead of perturbing the body pose, which
            // is a no-op for a hinge-jointed (non-free) body anyway.
            if (selbody >= 0 && current_mode == MODE_KINEMATIC) {
                for (int i = 0; i < num_robot_joints; i++) {
                    if (m->jnt_bodyid[joint_map[i].joint_id] == selbody) {
                        drag_joint_idx = i;
                        break;
                    }
                }
            }

            if (drag_joint_idx >= 0) {
                pert.active = 0;
                pert.select = 0;
                p2p.clear_queue();
            } else if (selbody >= 0) {
                pert.select = selbody;
                pert.skinselect = selskin;
                pert.flexselect = selflex;
                mjtNum tmp[3];
                mju_sub3(tmp, selpnt, d->xpos + 3*selbody);
                mju_mulMatTVec(pert.localpos, d->xmat + 9*selbody, tmp, 3, 3);
                pert.active = (button == GLFW_MOUSE_BUTTON_LEFT) ? mjPERT_ROTATE : mjPERT_TRANSLATE;
                mjv_initPerturb(m, d, &scn, &pert);
            } else {
                pert.active = 0;
                pert.select = 0;
            }
        }
    }

    // Release: end dragging, hand control back to the camera.
    if (act == GLFW_RELEASE &&
        (button == GLFW_MOUSE_BUTTON_LEFT || button == GLFW_MOUSE_BUTTON_RIGHT)) {
        pert.active = 0;
        drag_joint_idx = -1;
    }
}

void mouse_move(GLFWwindow *window, double xpos, double ypos) {
    if (!button_left && !button_middle && !button_right) return;
    double dx = xpos - lastx, dy = ypos - lasty;
    lastx = xpos; lasty = ypos;
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    bool mod_shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                      glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

    // Single-joint drag: rotate just the selected link's own joint,
    // proportional to vertical mouse movement (a full window-height drag
    // spans +/- 180deg). Keep p2p.current_pos in sync so the kinematic
    // controller doesn't snap the joint back to an old target next frame.
    if (drag_joint_idx >= 0) {
        JointMap& jm = joint_map[drag_joint_idx];
        double angle = d->qpos[jm.qpos_adr] - (dy / height) * M_PI;
        if (angle < jm.range[0]) angle = jm.range[0];
        if (angle > jm.range[1]) angle = jm.range[1];
        d->qpos[jm.qpos_adr] = angle;
        p2p.current_pos[drag_joint_idx] = angle;
        mj_forward(m, d);
        return;
    }

    // Dragging a selected body takes priority over camera control.
    if (pert.active && pert.select > 0) {
        mjtMouse action = (pert.active == mjPERT_ROTATE)
            ? (mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V)
            : (mod_shift ? mjMOUSE_MOVE_H   : mjMOUSE_MOVE_V);
        mjv_movePerturb(m, d, action, dx / height, dy / height, &scn, &pert);
        return;
    }

    mjtMouse action;
    if (button_right) action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    else if (button_left) action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    else action = mjMOUSE_ZOOM;
    mjv_moveCamera(m, action, dx / height, dy / height, &cam);
}

void scroll(GLFWwindow *window, double xoffset, double yoffset) {
    mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &cam);
}

// ============================================================
// HUD Rendering - Single overlay with structured layout
// ============================================================
// Layout:
//   Line 1: Title + mode + paused indicator
//   Line 2: Separator
//   Line 3: Status (motion/test info)
//   Line 4: blank
//   Lines 5+: Joint data table with headers
//   (blank)
//   Last: Keymap help

void render_hud(mjrRect viewport) {
    char buf[2048];
    std::string hud;

    // ---- Title ----
    snprintf(buf, sizeof(buf),
        "%s  ::  %s  %s\n",
        robot_cfg->title, mode_name[current_mode], paused ? "[PAUSED]" : "");
    hud += buf;

    // ---- Separator ----
    hud += "========================================\n";

    // ---- Status line ----
    if (current_mode == MODE_KINEMATIC) {
        if (p2p.moving) {
            double pct = p2p.elapsed / p2p.move_time * 100.0;
            snprintf(buf, sizeof(buf),
                "Motion: %5.1f%%  Queue: %zu/%zu\n\n",
                pct, p2p.queue_idx, p2p.queue.size());
        } else {
            snprintf(buf, sizeof(buf),
                "Motion: IDLE  Queue: %zu/%zu\n\n",
                p2p.queue_idx, p2p.queue.size());
        }
        hud += buf;
    } else {
        snprintf(buf, sizeof(buf),
            "Test: %-8s  Joint: J%d  t: %6.2fs  Samples: %d\n\n",
            dyn_mode_name[dyn_mode],
            dyn_selected_joint + 1,
            dyn_sim_time,
            track_err.sample_count);
        hud += buf;
    }

    // ---- Joint data table ----
    if (current_mode == MODE_KINEMATIC) {
        // Kinematic: User / Actual / Target
        hud += "   Joint      User(deg)   Actual(deg)   Target(deg)\n";
        hud += "   -----------------------------------------------\n";
        double rad[6];
        for (int i = 0; i < num_robot_joints; i++)
            rad[i] = d->qpos[joint_map[i].qpos_adr];
        for (int i = 0; i < num_robot_joints; i++) {
            double act_deg = rad[i] * 180.0 / M_PI;
            double usr_deg = actuator_to_user_deg(i, rad);
            double tgt_deg = p2p.moving ? p2p.target_pos[i] * 180.0 / M_PI : act_deg;
            snprintf(buf, sizeof(buf),
                "   J%d %-8s  %8.2f    %8.2f     %8.2f\n",
                i+1, joint_map[i].name, usr_deg, act_deg, tgt_deg);
            hud += buf;
        }
    } else {
        // Dynamics: Target / Actual / Error / Max / RMS
        hud += "   Joint       Target    Actual   Err(deg)  Max(deg)  RMS(deg)\n";
        hud += "   ----------------------------------------------------------\n";
        for (int i = 0; i < num_robot_joints; i++) {
            const char* sel = (i == dyn_selected_joint) ? ">" : " ";
            snprintf(buf, sizeof(buf),
                " %s J%d %-7s  %7.2f  %7.2f  %8.4f  %8.4f  %8.4f\n",
                sel, i+1, joint_map[i].name,
                track_err.target[i]   * 180.0 / M_PI,
                track_err.actual[i]   * 180.0 / M_PI,
                track_err.error_deg[i],
                track_err.max_error_deg[i],
                track_err.rms_per_joint[i]);
            hud += buf;
        }
        hud += "   ----------------------------------------------------------\n";
        snprintf(buf, sizeof(buf),
            "   OVERALL  RMS Error: %.4f deg   (N=%d)\n",
            track_err.rms_error_deg, track_err.sample_count);
        hud += buf;
    }

    // ---- Collision spheres status ----
    if (spheres_supported) {
        hud += "\n";
        snprintf(buf, sizeof(buf), "Spheres: %s  %zu balls  color=%s\n",
                 sph_viz.visible() ? "ON " : "OFF",
                 sph_viz.numSpheres(),
                 sph_viz.perLinkColor() ? "link" : "one");
        hud += buf;
    }

    // ---- Keymap ----
    hud += "\n";
    if (current_mode == MODE_KINEMATIC) {
        hud += "Tab:Switch  1:Sweep  2:All  3:Home  4:Stop\n";
        hud += "Space:Pause  BS:Reset  V:Spheres  H:Help  ESC:Exit";
    } else {
        hud += "Tab:Switch  F1:SinAll  F2:SinSingle  F3:Step  F4:Hold\n";
        hud += "1-6:Joint  R:ResetErr  Space:Pause  V:Spheres  ESC:Exit";
    }

    mjr_overlay(mjFONTSCALE_200, mjGRID_TOPLEFT, viewport,
                "", hud.c_str(), &con);
}

// ============================================================
// Main
// ============================================================
int main(int argc, const char **argv) {
    setvbuf(stdout, NULL, _IONBF, 0);

    // Parse command line: --m20id35 to use old model
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--m20id35") == 0 || strcmp(argv[i], "-m") == 0) {
            robot_config_idx = 1;
        } else if (strcmp(argv[i], "--r1000") == 0 || strcmp(argv[i], "-r") == 0) {
            robot_config_idx = 0;
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Usage: mujoco_test [--r1000|--m20id35]\n");
            printf("  --r1000   (default) Fanuc R-1000iA/100F\n");
            printf("  --m20id35 Fanuc M20iD/35\n");
            return 0;
        }
    }
    robot_cfg = &ROBOT_CONFIGS[robot_config_idx];
    memcpy(HOME_DEG, robot_cfg->home_deg, sizeof(HOME_DEG));

    printf("Robot: %s\n", robot_cfg->title);
    printf("Home (deg): %.1f %.1f %.1f %.1f %.1f %.1f\n",
           HOME_DEG[0], HOME_DEG[1], HOME_DEG[2],
           HOME_DEG[3], HOME_DEG[4], HOME_DEG[5]);

    char error[1000];
    const std::string xml_path = std::string(MUJOCO_TEST_SOURCE_DIR) + "/" + robot_cfg->xml_file;
    printf("Loading: %s\n", xml_path.c_str());
    m = mj_loadXML(xml_path.c_str(), NULL, error, sizeof(error));
    if (!m) { printf("Load failed: %s\n", error); return 1; }
    d = mj_makeData(m);

    printf("Model: nq=%d, nv=%d, nu=%d\n", m->nq, m->nv, m->nu);
    init_joint_map();

    // Collision spheres：只在 R-1000iA 下启用（球模型与 DH 都是它的）
    if (robot_config_idx == 0 && num_robot_joints == 6) {
        int qadr[6];
        for (int i = 0; i < 6; i++) qadr[i] = joint_map[i].qpos_adr;
        sph_viz.init(r1000::makeArmModel(), m, qadr, 6);
        spheres_supported = sph_viz.ready();
        if (spheres_supported)
            printf("Collision spheres: %zu (press V to show)\n", sph_viz.numSpheres());
    }

    // Initialize qpos to Home
    for (int i = 0; i < num_robot_joints; i++)
        d->qpos[joint_map[i].qpos_adr] = joint_map[i].center;
    mj_forward(m, d);

    // Initialize P2P controller
    double home_rad[6];
    for (int i = 0; i < num_robot_joints; i++) home_rad[i] = joint_map[i].center;
    p2p.init(home_rad);

    // Initialize tracking error
    track_err.reset();

    // GLFW
    if (!glfwInit()) mju_error("GLFW init failed");
    GLFWwindow *window = glfwCreateWindow(1280, 960,
        robot_cfg->title, NULL, NULL);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwShowWindow(window);

    // Visualization
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);
    mjv_defaultPerturb(&pert);
    opt.flags[mjVIS_TEXTURE] = 1;
    mjv_makeScene(m, &scn, 10000);
    mjr_makeContext(m, &con, mjFONTSCALE_200);

    cam.lookat[0] = robot_cfg->cam_lookat[0];
    cam.lookat[1] = robot_cfg->cam_lookat[1];
    cam.lookat[2] = robot_cfg->cam_lookat[2];
    cam.distance = robot_cfg->cam_distance;
    cam.azimuth = robot_cfg->cam_azimuth;
    cam.elevation = robot_cfg->cam_elevation;

    glfwSetKeyCallback(window, keyboard);
    glfwSetCursorPosCallback(window, mouse_move);
    glfwSetMouseButtonCallback(window, mouse_button);
    glfwSetScrollCallback(window, scroll);

    print_help();

    auto step_start = std::chrono::high_resolution_clock::now();
    double dt = m->opt.timestep;

    while (!glfwWindowShouldClose(window)) {
        if (!paused) {
            if (current_mode == MODE_KINEMATIC) {
                // === Kinematic mode ===
                // This mode never calls mj_step, so a force-based drag
                // (xfrc_applied) would never get integrated into motion.
                // Use the same direct pose-teleport as the paused case
                // instead, so free/mocap bodies (e.g. the chassis cart)
                // are still draggable while kinematic motion is running.
                mjv_applyPerturbPose(m, d, &pert, 1);

                p2p.update(dt);
                for (int i = 0; i < num_robot_joints; i++)
                    d->qpos[joint_map[i].qpos_adr] = p2p.current_pos[i];
                mj_forward(m, d);
            } else {
                // === Dynamics mode ===
                // Drag perturbation: clear old force, re-apply mocap pose + force for this frame.
                mju_zero(d->xfrc_applied, 6 * m->nbody);
                mjv_applyPerturbPose(m, d, &pert, 0);  // mocap bodies only
                mjv_applyPerturbForce(m, d, &pert);    // dynamic bodies: force via xfrc_applied

                dyn_compute_targets();
                // Gravity comp: step1 gets qfrc_bias, feedforward, step2 integrates
                mj_step1(m, d);
                for (int i = 0; i < num_robot_joints; i++)
                    d->qfrc_applied[joint_map[i].dof_adr] = d->qfrc_bias[joint_map[i].dof_adr];
                mj_step2(m, d);
                dyn_sim_time += dt;

                // Update tracking error
                track_err.update(joint_map, num_robot_joints, d);
            }
        } else {
            // Paused: direct pose drag, mocap and free-joint bodies teleport to the cursor.
            mjv_applyPerturbPose(m, d, &pert, 1);
            mj_forward(m, d);
        }

        // Render
        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjv_updateScene(m, d, &opt, &pert, &cam, mjCAT_ALL, &scn);
        // 碰撞球必须插在 updateScene 之后：那一句会把 scn.ngeom 重置掉
        sph_viz.render(m, d, &scn);
        mjr_render(viewport, &scn, &con);
        render_hud(viewport);
        glfwSwapBuffers(window);
        glfwPollEvents();

        // Frame rate sync
        auto now = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(now - step_start).count();
        double wait = dt - elapsed;
        if (wait > 0) std::this_thread::sleep_for(std::chrono::duration<double>(wait));
        step_start = now;
    }

    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    mj_deleteData(d);
    mj_deleteModel(m);
#if defined(__APPLE__) || defined(_WIN32)
    glfwTerminate();
#endif
    return 0;
}


/*  ./bin/mujoco_test.exe              # 默认 R-1000iA/100F
    ./bin/mujoco_test.exe --m20id35    # 旧模型 M20iD/35 */