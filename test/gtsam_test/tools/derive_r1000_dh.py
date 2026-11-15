#!/usr/bin/env python
"""
derive_r1000_dh.py - Derive standard-DH parameters (a, alpha, d, theta_bias)
plus the required base_pose, for the FANUC R-1000iA/100F so gpmp2::Arm
(which requires strict standard-DH form:
frame_i = frame_{i-1} * Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)) can be
instantiated for it, matching the exact kinematic chain baked into
mujoco_test/R1000iaBox.xml (which uses arbitrary body pos + joint axis, NOT
DH form).

Input: the zero-configuration joint origins/axes, read directly off the
R1000iaBox.xml comments (every body has identity orientation relative to its
parent at zero config, so these just accumulate by simple vector addition):

    J1 origin (0,0,0.45)      axis z1=( 0, 0, 1)
    J2 origin (0.32,0,0.45)   axis z2=( 0, 1, 0)
    J3 origin (0.32,0,1.32)   axis z3=( 0,-1, 0)
    J4 origin (0.32,0,1.545)  axis z4=(-1, 0, 0)
    J5 origin (1.335,0,1.545) axis z5=( 0,-1, 0)
    J6 origin (1.335,0,1.545) axis z6=(-1, 0, 0)
    flange    (1.525,0,1.545)

Algorithm (standard DH link-frame assignment): for each consecutive pair of
joint axes (lines in 3D), compute the common perpendicular: its length -> a_k,
the twist angle between the two axis directions -> alpha_k. Frame k's origin
is placed at the common-perpendicular foot ON axis k (pointing toward axis
k+1); d_k is the signed offset (along z_k) from frame k's origin to that
foot. theta_bias_k is the angle (about z_k) between frame k's X axis as
propagated by the recursive chain (with bias=0) and the X axis the NEXT
link's geometry actually needs.

Self-validation: rebuild the whole zero-config chain purely from the derived
(base_pose, a, alpha, d, theta_bias) via the exact same
Rz(theta+bias)*Tz(d)*Tx(a)*Rx(alpha) recursion Arm.cpp uses, and compare
every joint origin/axis and the flange point against the input table above.
Only trust the output if this reconstruction matches to within 1e-9.
"""
import numpy as np

def normalize(v):
    return np.array(v, dtype=float) / np.linalg.norm(v)

# ---- Input: zero-config joint origins (p) and axes (z), world/base frame ----
p = [
    np.array([0.0, 0.0, 0.45]),
    np.array([0.32, 0.0, 0.45]),
    np.array([0.32, 0.0, 1.32]),
    np.array([0.32, 0.0, 1.545]),
    np.array([1.335, 0.0, 1.545]),
    np.array([1.335, 0.0, 1.545]),
]
z = [
    normalize([0, 0, 1]),
    normalize([0, 1, 0]),
    normalize([0, -1, 0]),
    normalize([-1, 0, 0]),
    normalize([0, -1, 0]),
    normalize([-1, 0, 0]),
]
p_flange = np.array([1.525, 0.0, 1.545])

N = 6


def rotz(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rotx(alpha):
    c, s = np.cos(alpha), np.sin(alpha)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def common_perpendicular(p1, z1, p2, z2):
    """Common perpendicular between two 3D lines (point+direction each).
    Returns (a, alpha, foot1, foot2) where:
      a      = perpendicular distance between the lines
      alpha  = signed twist angle from z1 to z2 about (foot2-foot1) (right-hand rule)
      foot1  = point on line 1 closest to line 2
      foot2  = point on line 2 closest to line 1
    """
    z1 = normalize(z1)
    z2 = normalize(z2)
    cross = np.cross(z1, z2)
    cross_norm = np.linalg.norm(cross)

    w0 = p1 - p2
    if cross_norm < 1e-12:
        # Parallel (or anti-parallel) axes: z1 and z2 are collinear in
        # direction, but may point the same way (alpha=0) or opposite
        # (alpha=pi) -- Rx(0) can't flip a Z axis, only Rx(pi) can.
        alpha = 0.0 if np.dot(z1, z2) > 0 else np.pi
        perp = w0 - np.dot(w0, z1) * z1
        a = np.linalg.norm(perp)
        x_perp = normalize(perp) if a > 1e-12 else np.array([1.0, 0, 0])
        foot1 = p1
        foot2 = p1 - perp if a > 1e-12 else p2
        return a, alpha, foot1, foot2

    a_vec, b_vec = z1, z2
    aa, bb, ab = np.dot(a_vec, a_vec), np.dot(b_vec, b_vec), np.dot(a_vec, b_vec)
    aw, bw = np.dot(a_vec, w0), np.dot(b_vec, w0)
    denom = aa * bb - ab * ab
    s1 = (ab * bw - bb * aw) / denom
    s2 = (aa * bw - ab * aw) / denom
    foot1 = p1 + s1 * a_vec
    foot2 = p2 + s2 * b_vec
    a = np.linalg.norm(foot2 - foot1)
    x_perp = normalize(foot2 - foot1) if a > 1e-12 else normalize(cross)

    cos_a = np.clip(np.dot(z1, z2), -1.0, 1.0)
    sin_a = np.dot(np.cross(z1, z2), x_perp)
    alpha = np.arctan2(sin_a, cos_a)
    return a, alpha, foot1, foot2


# ---- Step 1: common perpendiculars between each consecutive axis pair ----
a_geom = [None] * N
alpha_geom = [None] * N
foot_on_this = [None] * N   # foot point ON axis k (toward axis k+1)
foot_on_next = [None] * N   # foot point ON axis k+1 (toward axis k) -> becomes frame k+1's origin

for k in range(N - 1):
    a_k, alpha_k, f1, f2 = common_perpendicular(p[k], z[k], p[k + 1], z[k + 1])
    a_geom[k] = a_k
    alpha_geom[k] = alpha_k
    foot_on_this[k] = f1
    foot_on_next[k] = f2

# ---- Step 2: last link (k=5) - no joint 7, just place the flange point ----
# frame 5's origin is foot_on_next[4] (set below); decompose (p_flange - origin5)
# into along-z[5] (d) and perpendicular (a) parts, alpha_5 = 0.
origin = [None] * N
origin[0] = foot_on_this[0]          # frame 0's origin: free choice, pick the perpendicular foot
for k in range(1, N):
    origin[k] = foot_on_next[k - 1]  # frame k's origin: foot of the PREVIOUS pair's perpendicular, on axis k

v = p_flange - origin[5]
d5_last = np.dot(v, z[5])
perp_vec = v - d5_last * z[5]
a5 = np.linalg.norm(perp_vec)
x_perp5 = normalize(perp_vec) if a5 > 1e-12 else np.array([1.0, 0, 0])
alpha_geom[5] = 0.0
a_geom[5] = a5

# ---- Step 3: d_k = signed distance from frame k's origin to the "this-axis" foot ----
d_dh = [None] * N
for k in range(N - 1):
    d_dh[k] = np.dot(foot_on_this[k] - origin[k], z[k])
d_dh[5] = d5_last

# x axis each frame NEEDS (for the geometry of the NEXT link to come out right)
# When two consecutive axes intersect (a ~ 0, e.g. J5/J6 share an origin here),
# foot_on_next == foot_on_this and the perpendicular direction is undefined by
# that difference -- fall back to the cross product of the two axis
# directions (still perpendicular to both, the standard convention for
# intersecting-axis DH frames).
x_needed = [None] * N
for k in range(N - 1):
    diff = foot_on_next[k] - foot_on_this[k]
    if np.linalg.norm(diff) > 1e-9:
        x_needed[k] = normalize(diff)
    else:
        x_needed[k] = normalize(np.cross(z[k], z[k + 1]))
x_needed[5] = x_perp5

# ---- Step 4: theta_bias_k = angle (about z_k) from frame k's recursively
# propagated ("natural", bias=0) X axis to the X axis that link k actually needs ----
theta_bias = [0.0] * N
x_natural = x_needed[0]  # frame 0's X axis is a free choice -> define it as what's needed (bias_0 = 0)
for k in range(1, N):
    cos_t = np.clip(np.dot(x_natural, x_needed[k]), -1.0, 1.0)
    sin_t = np.dot(np.cross(x_natural, x_needed[k]), z[k])
    theta_bias[k] = np.arctan2(sin_t, cos_t)
    x_natural = x_needed[k]  # after applying this bias, frame k's X axis IS x_needed[k]

print("Derived DH parameters (standard DH: Rz(theta+bias)*Tz(d)*Tx(a)*Rx(alpha)):")
for k in range(N):
    print(f"  joint {k}: a={a_geom[k]: .6f}  alpha={alpha_geom[k]: .6f} rad "
          f"({np.degrees(alpha_geom[k]): .2f} deg)  d={d_dh[k]: .6f}  "
          f"theta_bias={theta_bias[k]: .6f} rad ({np.degrees(theta_bias[k]): .2f} deg)")

# base_pose: frame 0's pose relative to base_link -- origin[0], with Z=z[0]
# and X = x_needed[0] (Y completes a right-handed frame).
y0 = np.cross(z[0], x_needed[0])
R0 = np.column_stack([x_needed[0], y0, z[0]])
print(f"\nbase_pose: rotation columns (x,y,z)=\n{R0}\ntranslation={origin[0]}")


# =====================================================================
# Self-validation: rebuild the zero-config chain from derived DH params
# (INCLUDING base_pose) using the EXACT Rz(theta+bias)*Tz(d)*Tx(a)*Rx(alpha)
# recursion, and compare every joint origin/axis + the flange point against
# the known input table.
# =====================================================================
def dh_transform(theta, d, a, alpha):
    T = np.eye(4)
    T[:3, :3] = rotz(theta)
    T[:3, 3] = [0, 0, d]
    Ta = np.eye(4)
    Ta[:3, 3] = [a, 0, 0]
    Rx = np.eye(4)
    Rx[:3, :3] = rotx(alpha)
    return T @ Ta @ Rx


base_pose = np.eye(4)
base_pose[:3, :3] = R0
base_pose[:3, 3] = origin[0]

Ho = [base_pose]
for k in range(N):
    H = dh_transform(0.0 + theta_bias[k], d_dh[k], a_geom[k], alpha_geom[k])
    Ho.append(Ho[-1] @ H)

print("\nSelf-validation (reconstructed vs. known zero-config chain):")
max_err = 0.0
for k in range(N):
    recon_origin = Ho[k][:3, 3]
    recon_axis = Ho[k][:3, 2]  # Z axis of frame k == axis of joint k
    err_o = np.linalg.norm(recon_origin - p[k])
    err_a = min(np.linalg.norm(recon_axis - z[k]), np.linalg.norm(recon_axis + z[k]))
    max_err = max(max_err, err_o, err_a)
    print(f"  joint {k}: origin_err={err_o:.3e}  axis_err={err_a:.3e}")

recon_flange = Ho[6][:3, 3]
err_flange = np.linalg.norm(recon_flange - p_flange)
max_err = max(max_err, err_flange)
print(f"  flange: pos_err={err_flange:.3e}")

print(f"\nmax error = {max_err:.3e}  ->  {'PASS' if max_err < 1e-9 else 'FAIL'}")

print("\n--- C++ literals ---")
def vec_literal(name, values):
    body = ", ".join(f"{v:.10f}" for v in values)
    print(f"gtsam::Vector {name} = (gtsam::Vector(6) << {body}).finished();")

vec_literal("a", a_geom)
vec_literal("alpha", alpha_geom)
vec_literal("d", d_dh)
vec_literal("theta_bias", theta_bias)
print(f"base_pose rotation matrix (row-major):\n{R0.flatten().tolist()}")
print(f"base_pose translation: {origin[0].tolist()}")
