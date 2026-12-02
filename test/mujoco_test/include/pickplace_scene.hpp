/**
 *  @file  pickplace_scene.hpp
 *  @brief pickin/pickout 场景共用的初始化模块：加载 R1000iaBox.xml、定位
 *         base_link/目标箱子 body、拟合碰撞球、建 SDF。
 *
 *  这一块原本在 apps/point_simulator.cpp::initModel() 和
 *  tests/pickin_pickout_test.cpp::main() 里各写了一遍（SDF 参数、碰撞球拟
 *  合选项完全一致），现在合并成单一实现，point_simulator /
 *  pickin_pickout_test / pickin_pickout_gui_test 共用，避免三份只能手动
 *  保持同步的拷贝。
 *
 *  箱子部分不是直接 mj_loadXML：XML 里写死的 24 个箱子摆成整齐网格、同一
 *  尺寸，不像真实货箱。这里改用 mjSpec 运行时建模——解析 XML 得到 mjSpec，
 *  删掉"非钉死"的箱子 body，用 perception:: 那一套（合成感知数据 ->
 *  mjSpec 箱子）重新生成大小不一、参差不齐、多方向旋转的箱子，再编译成
 *  mjModel。只有这一份编译结果会变花哨；R1000iaBox.xml 文件本身不动，其
 *  他 13 个直接 mj_loadXML 这份 XML 的可执行文件不受影响。哪些箱子钉死、
 *  为什么钉死，见 pickplace_box_layout.hpp。
 **/

#pragma once

#include <mujoco/mujoco.h>

#include "pickplace_box_layout.hpp"
#include "perception/box_scene_builder.hpp"
#include "r1000_model.hpp"
#include <collision/sdf_builder.hpp>
#include <collision/sphere_fitter.hpp>

#include <chrono>
#include <cstdio>
#include <string>

namespace pickplace {

/// 固定抓取目标：场景里已经摆好的箱子 body 名字（见 point_simulator.cpp 文件头注释）
inline const char* targetBoxName() { return "box13"; }

struct Scene {
  mjModel* m = nullptr;
  mjData*  d = nullptr;

  int base_body = -1;
  int target_box_body = -1;

  /// 6 个臂关节在 qpos 里的下标，按 actuator 顺序排列
  int qpos_adr[6] = {-1, -1, -1, -1, -1, -1};
  std::string joint_name[6];
  int n_arm = 0;

  gtsam::Matrix   pos_limits;
  gpmp2::ArmModel arm_model;
  coll::SdfField  sdf;

  /// "像真的"箱子生成器的随机种子——固定默认值保证
  /// pickin_pickout_test 的控制台输出/通过与否可复现；想看不同货堆布局
  /// （比如 point_simulator 每次运行换一摆）可以在调用 loadScene 前改它。
  unsigned box_seed = 1;
};

/// 加载模型、定位 body、拟合碰撞球、建 SDF。失败时打印原因并返回 false。
/// verbose=true 额外打印加载路径/SDF 构建耗时/模型维度摘要（point_simulator
/// 原来的诊断输出）；pickin_pickout_test.cpp 默认 verbose=false，保持它原
/// 本精简的控制台输出不变。
inline bool loadScene(Scene& scene, bool verbose = false) {
  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_MODEL_DIR) + "/R1000iaBox.xml";
  if (verbose) std::printf("Loading: %s\n", xml.c_str());

  mjSpec* spec = mj_parseXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!spec) {
    std::printf("Load failed: %s\n", err);
    return false;
  }

  // ---- 把"整齐网格、同一尺寸"的占位箱子换成像真的货箱 ----
  // box1/box13 等钉死箱子（见 pickplace_box_layout.hpp）保留 XML 原样；
  // 其余的删掉重新生成，大小/位置/旋转都做有界随机。
  {
    mjsBody* world = mjs_findBody(spec, "world");
    const mjsDefault* cargo_def = mjs_findDefault(spec, "cargo_box");
    for (const auto& cell : originalGridCells()) {
      if (isPinnedOrNearGrasp(cell.name)) continue;
      mjsBody* b = mjs_findBody(spec, cell.name.c_str());
      if (b) mjs_delete(spec, b->element);
    }
    const auto boxes = buildMessyBoxLayout(scene.box_seed);
    perception::spawnBoxesIntoSpec(spec, world, cargo_def, boxes);
  }

  scene.m = mj_compile(spec, nullptr);
  if (!scene.m) {
    std::printf("Compile failed: %s\n", mjs_getError(spec));
    mj_deleteSpec(spec);
    return false;
  }
  mj_deleteSpec(spec);  // 编译完就不再需要 spec，mjModel 是独立的一份数据

  scene.d = mj_makeData(scene.m);

  scene.n_arm = 0;
  for (int i = 0; i < scene.m->nu && scene.n_arm < 6; ++i) {
    const int jid = scene.m->actuator_trnid[2 * i];
    if (jid < 0 || scene.m->jnt_type[jid] != mjJNT_HINGE) continue;
    scene.qpos_adr[scene.n_arm] = scene.m->jnt_qposadr[jid];
    scene.joint_name[scene.n_arm] = mj_id2name(scene.m, mjOBJ_JOINT, jid);
    scene.n_arm++;
  }
  if (scene.n_arm != 6) {
    std::printf("Expected 6 arm joints, found %d\n", scene.n_arm);
    return false;
  }

  scene.base_body = mj_name2id(scene.m, mjOBJ_BODY, "base_link");
  scene.target_box_body = mj_name2id(scene.m, mjOBJ_BODY, targetBoxName());
  if (scene.base_body < 0 || scene.target_box_body < 0) {
    std::printf("base_link / %s body not found\n", targetBoxName());
    return false;
  }

  scene.pos_limits = r1000::tightPosLimits();

  mj_forward(scene.m, scene.d);

  // ---- 碰撞球：从 mesh 顶点拟合（同 gp_drag_demo.cpp）----
  {
    coll::SphereFitter fitter(scene.m, scene.d, r1000::makeArm(), scene.base_body,
                               gtsam::Vector::Zero(6));
    coll::FitOptions fo;
    fo.max_gap = 0.02;
    const gpmp2::BodySphereVector fitted =
        fitter.fitAll(coll::r1000BodyIds(scene.m), fo);
    scene.arm_model = gpmp2::ArmModel(r1000::makeArm(), fitted);
    std::printf("Collision spheres: %zu fitted\n", fitted.size());
  }

  // ---- 距离场：启动时建一次 ----
  {
    coll::SdfBuildOptions bo;
    bo.cell_size = 0.05;
    bo.bbox_min  = gtsam::Point3(-2.6, -2.6, -0.3);
    bo.bbox_max  = gtsam::Point3( 3.2,  2.6,  3.0);
    bo.robot_body_start = scene.base_body;
    // 新生成的"像真的"箱子是 mjSpec 运行时追加的，body id 排在整条机械臂
    // 链（base_link..flange）之后，必须给一个闭区间上界，否则会被误判成
    // 机器人自身而被跳过（见 collision/sdf_builder.hpp 的 robot_body_end
    // 注释）。
    const int flange_body = mj_name2id(scene.m, mjOBJ_BODY, "flange");
    bo.robot_body_end = (flange_body >= 0) ? flange_body : -1;
    const auto t0 = std::chrono::high_resolution_clock::now();
    scene.sdf = coll::buildSdfFromMujoco(scene.m, scene.d, bo);
    const auto t1 = std::chrono::high_resolution_clock::now();
    if (verbose) {
      std::printf("SDF: %dx%dx%d @ %.0f mm, built in %.0f ms\n",
                  scene.sdf.nx(), scene.sdf.ny(), scene.sdf.nz(),
                  scene.sdf.cellSize() * 1000.0,
                  std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
  }

  if (verbose) {
    std::printf("Model: nq=%d nv=%d nu=%d  arm joints=%d  base=%d target_box=%d\n",
                scene.m->nq, scene.m->nv, scene.m->nu, scene.n_arm,
                scene.base_body, scene.target_box_body);
  }
  return true;
}

/// 读取当前 qpos 对应的 6 维关节角（弧度）
inline gtsam::Vector currentQ(const Scene& scene) {
  gtsam::Vector q(6);
  for (int i = 0; i < scene.n_arm; ++i) q(i) = scene.d->qpos[scene.qpos_adr[i]];
  return q;
}

/// 把 q 写回 qpos 并做一次前向运动学（给回放/渲染用）
inline void applyQ(Scene& scene, const gtsam::Vector& q) {
  for (int i = 0; i < scene.n_arm; ++i) scene.d->qpos[scene.qpos_adr[i]] = q(i);
  mj_forward(scene.m, scene.d);
}

inline void destroyScene(Scene& scene) {
  if (scene.d) mj_deleteData(scene.d);
  if (scene.m) mj_deleteModel(scene.m);
  scene.d = nullptr;
  scene.m = nullptr;
}

}  // namespace pickplace
