# 最低CMake版本要求
cmake_minimum_required(VERSION 3.22)

# ⚠ 必须在 project() 之前、以 cache 形式设置，否则 MinGW Makefiles 生成器
#   仍然会把 include 路径塞进响应文件，compile_commands.json 里记的 command 变成：
#       c++.exe @CMakeFiles/xxx.dir/includes_CXX.rsp -std=gnu++17 ...
#   而 **clangd 和 VS Code C/C++ 扩展都不解析 @rsp**，它们只认命令行上直接写的
#   -I / -isystem。结果 IDE 认为该文件一个 include 路径都没有，
#   F12（转到定义）对 <gpmp2/gp/...> 这类头文件就完全失效。
set(CMAKE_CXX_USE_RESPONSE_FILE_FOR_INCLUDES OFF CACHE BOOL "" FORCE)
set(CMAKE_C_USE_RESPONSE_FILE_FOR_INCLUDES OFF CACHE BOOL "" FORCE)

# 项目名称
project(mujoco_test)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ===================== 让 IDE 能解析头文件 =====================
# 导出 compile_commands.json（每个 target 的真实编译参数）。
# clangd / VS Code C++ / CLion 靠它来解析 #include 和宏定义。
# 没有它，IDE 只能靠猜，就会出现「编译能过但编辑器里标红」的情况。
# 生成位置：build/compile_commands.json
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ===================== MinGW 大对象文件（Debug 必需）=====================
# Debug 模式下每个内联函数 / 模板实例化都会生成独立的 section
# （GCC 默认 -ffunction-sections）。gp_drag_demo.cpp 把 GTSAM + gpmp2 +
# collision 全套餐的头文件都 include 进来了，section 数轻易超过 PE/COFF
# 格式的 65535 上限，汇编器报：
#     too many sections (36534)
#     Fatal error: can't write ... 'file too big'
#
# -Wa,-mbig-obj 让汇编器改用支持 64 位 section 计数的 COFF 变体。
# Release 下同样无副作用，所以无条件加。
if(MINGW)
    add_compile_options(-Wa,-mbig-obj)
endif()
# =================================================================

# clangd 默认在「源码根」找 compile_commands.json，所以每次构建顺手同步一份过去。
# 同步时顺带把 @xxx.rsp 展开成真实 -I 参数（见 cmake/flatten_compile_commands.cmake），
# 防止某些生成器/CMake 版本又把 include 塞进响应文件导致 IDE 解析不到。
# 这个文件是生成的，已在 .gitignore 里忽略。
add_custom_target(export_compile_commands ALL
    # 1) 先原地展开 build/ 下的那份（让 build/compile_commands.json 自身也可用）
    COMMAND ${CMAKE_COMMAND}
        -DBUILD_DIR=${CMAKE_BINARY_DIR}
        -DINPUT=${CMAKE_BINARY_DIR}/compile_commands.json
        -DOUTPUT=${CMAKE_BINARY_DIR}/compile_commands.json
        -P ${CMAKE_SOURCE_DIR}/cmake/flatten_compile_commands.cmake
    # 2) 再同步到源码根（clangd 的默认搜索位置）
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_BINARY_DIR}/compile_commands.json
        ${CMAKE_SOURCE_DIR}/compile_commands.json
    COMMENT "同步 compile_commands.json（已展开 @rsp）到源码根，供 IDE 索引"
    VERBATIM
)
# =================================================================

# ===================== 目录约定 =====================
#   apps/        可执行程序源码
#   tests/       数值验证 / 自检程序
#   include/     项目内共享头文件
#   models/      MJCF 模型 + meshes/（XML 与 mesh 相对路径保持一致）
#   robot/       机器人规划模型配置（DH、限位、碰撞球）
#   gpmp2_port/  GPMP2 移植层（去 Boost）
#   extend/      第三方依赖（MuJoCo / GLFW / GTSAM 引用）
#   cmake/       CMake 辅助脚本（flatten_compile_commands.cmake）
#   project_plan/ 设计文档
set(SRC_DIR   ${CMAKE_CURRENT_SOURCE_DIR})
set(APPS_DIR  ${SRC_DIR}/apps)
set(TESTS_DIR ${SRC_DIR}/tests)
set(INC_DIR   ${SRC_DIR}/include)
set(MODEL_DIR ${SRC_DIR}/models)
set(OUT_DIR   ${SRC_DIR}/bin)
# ====================================================

# ===================== MuJoCo（Windows预编译包） =====================
set(MUJOCO_ROOT ${SRC_DIR}/extend/mujoco-4.0.0-windows-x86_64)
include_directories(${MUJOCO_ROOT}/include)
link_directories(${MUJOCO_ROOT}/lib)

# ===================== GLFW（Windows预编译包，MinGW版） =====================
set(GLFW_ROOT ${SRC_DIR}/extend/glfw-3.4.bin.WIN64)
include_directories(${GLFW_ROOT}/include)
link_directories(${GLFW_ROOT}/lib-mingw-w64)
# =================================================================

# ===================== GPMP2 移植层（已去 Boost）=====================
# 说明：
#   上游 gpmp2 依赖 boost::optional / shared_ptr / serialization，而本机 GTSAM 是
#   GTSAM_USE_BOOST_FEATURES=OFF 编译的，系统里也没有 Boost。因此把 gpmp2 逐层移植到
#   gpmp2_port/ 下，用 OptionalRef / std 类型替代 Boost：
#
#     gpmp2_port/gpmp2/gp/          ← GP 先验（Qc/Q/Phi/Lambda/Psi、先验因子、插值器）  ✅
#     gpmp2_port/gpmp2/kinematics/  ← 运动学（ForwardKinematics / Arm / RobotModel）      ✅
#                                   ← 关节限位（JointLimitCost / JointLimitFactorVector）✅
#     gpmp2_port/gpmp2/obstacle/    ← 待移植（SDF、避障因子、铰链损失）
#     gpmp2_port/gpmp2/planner/     ← 部分：轨迹规划逻辑在 include/gp_traj_planner.hpp，
#                                      BatchTrajOptimizer 本体待移植
#
#   GTSAM 是 BUILD_SHARED_LIBS=OFF 编译的静态库，链接后不需要任何额外 DLL。
find_package(GTSAM REQUIRED
    PATHS "D:/2026/robotcontrolAlgorithm/stl_learning/src/extend/gtsam/build-mingw"
    NO_DEFAULT_PATH
)

add_library(gpmp2_port STATIC
    gpmp2_port/gpmp2/gp/GPutils.cpp
    gpmp2_port/gpmp2/kinematics/Arm.cpp
)

# 加 gpmp2_port 根目录，这样 #include <gpmp2/gp/...> 与上游写法完全一致。
# robot/ 放的是机器人特定配置（DH、限位、碰撞球），不属于 gpmp2 上游。
# include/ 是本项目自己的共享头文件（gp_traj_planner / collision_spheres_viz），
# 设为 PUBLIC 后，凡是链接 gpmp2_port 的 target 都能直接 #include。
target_include_directories(gpmp2_port PUBLIC
    ${SRC_DIR}/gpmp2_port
    ${SRC_DIR}/robot
    ${INC_DIR}
)
target_link_libraries(gpmp2_port PUBLIC gtsam)
# =================================================================

# ===================== 通用辅助函数 =====================
# 统一处理：输出目录、include 路径、源码目录宏、静态链接、拷 mujoco.dll
#   add_proj_exe(<target> <源文件> [LINK_GPMP2] [LINK_GUI])
function(add_proj_exe target src)
    # 注意：LINK_GPMP2 / LINK_GUI 是**布尔开关**，必须放在第 2 个参数位（options）。
    # 若误放到第 3 个参数位（oneValueArgs），CMake 会把下一个关键字当成它的值，
    # 结果两个开关都变成 NOTFOUND，target_link_libraries 静默不执行。
    cmake_parse_arguments(A "LINK_GPMP2;LINK_GUI" "" "" ${ARGN})

    add_executable(${target} ${src})
    set_target_properties(${target} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${OUT_DIR}
    )

    # 项目共享头文件：include/ 下用 #include "xxx.hpp" 即可
    target_include_directories(${target} PRIVATE ${INC_DIR})

    # MUJOCO_TEST_SOURCE_DIR：源码根目录（老代码在用）
    # MUJOCO_TEST_MODEL_DIR ：模型目录，拼接 xml 用它
    target_compile_definitions(${target} PRIVATE
        MUJOCO_TEST_SOURCE_DIR="${SRC_DIR}"
        MUJOCO_TEST_MODEL_DIR="${MODEL_DIR}"
    )

    target_link_libraries(${target} PRIVATE mujoco)

    if(A_LINK_GPMP2)
        target_link_libraries(${target} PRIVATE gpmp2_port)
    endif()

    if(A_LINK_GUI)
        target_link_libraries(${target} PRIVATE glfw3 opengl32 gdi32)
    endif()

    # 静态链接 MinGW 运行时，避免运行时还要依赖 libgcc/libstdc++/libwinpthread 的 dll
    target_link_options(${target} PRIVATE -static-libgcc -static-libstdc++ -static)

    # mujoco.dll 需要和 exe 放在一起才能运行
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${MUJOCO_ROOT}/bin/mujoco.dll
            $<TARGET_FILE_DIR:${target}>
    )
endfunction()
# ======================================================

# ===================== 主程序（apps/）=====================
# 主仿真器：关节运动 / 力控 / GP 轨迹回放 + 碰撞球可视化
add_proj_exe(${PROJECT_NAME} ${APPS_DIR}/basic.cpp LINK_GPMP2 LINK_GUI)

# 点位仿真器（pickin/pickout，基于 gp_traj_planner + r1000_model + collision 栈）
add_proj_exe(point_simulator ${APPS_DIR}/point_simulator.cpp LINK_GPMP2 LINK_GUI)

# 无 GUI 精度测试
add_proj_exe(headless_test ${APPS_DIR}/headless_test.cpp)

# R1000 FK 参考数据生成（给 gtsam_test 交叉验证用）
add_proj_exe(fk_reference_gen ${APPS_DIR}/fk_reference_gen.cpp)

# GP 轨迹规划 + MuJoCo 回放（GP 框架驱动机械臂）
add_proj_exe(gp_traj_demo ${APPS_DIR}/gp_traj_demo.cpp LINK_GPMP2 LINK_GUI)

# 鼠标拖拽末端 → GP 规划 → 回放（交互式目标设定）
add_proj_exe(gp_drag_demo ${APPS_DIR}/gp_drag_demo.cpp LINK_GPMP2 LINK_GUI)

# 碰撞球离屏截图 + mesh 覆盖率报告
add_proj_exe(sphere_viz_shot ${APPS_DIR}/sphere_viz_shot.cpp LINK_GPMP2 LINK_GUI)

# ===================== 验证程序（tests/）=====================
# GP 先验层（纯数学，不依赖 MuJoCo）
add_executable(gp_prior_test ${TESTS_DIR}/gp_prior_test.cpp)
set_target_properties(gp_prior_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${OUT_DIR})
target_include_directories(gp_prior_test PRIVATE ${INC_DIR})
target_link_libraries(gp_prior_test PRIVATE gpmp2_port)
target_link_options(gp_prior_test PRIVATE -static-libgcc -static-libstdc++ -static)

# 运动学层（在线对比 MuJoCo mj_forward，含雅可比）
add_proj_exe(kinematics_test ${TESTS_DIR}/kinematics_test.cpp LINK_GPMP2)

# GP 轨迹规划层（含 MuJoCo 回放一致性）
add_proj_exe(gp_traj_test ${TESTS_DIR}/gp_traj_test.cpp LINK_GPMP2)

# 工作空间目标因子（GoalFactorArm / GaussianPriorWorkspacePose），验证 IK 语义
add_proj_exe(workspace_factor_test ${TESTS_DIR}/workspace_factor_test.cpp LINK_GPMP2)

# 笛卡尔目标规划（方案 B）：Pose3 目标 → 整条 GP 轨迹
add_proj_exe(gp_pose_goal_test ${TESTS_DIR}/gp_pose_goal_test.cpp LINK_GPMP2)

# 拖拽 → 规划 全链路（像素映射 / 姿态锁存 / 可达性判定）
add_proj_exe(drag_chain_test ${TESTS_DIR}/drag_chain_test.cpp LINK_GPMP2)
# ===========================================================

# 临时诊断：终点因子权重扫描（调参用，结论落地后可删）
add_proj_exe(drag_param_sweep ${TESTS_DIR}/drag_param_sweep.cpp LINK_GPMP2)

# 碰撞球拟合（从 mesh 顶点，替代手工布球）
add_proj_exe(sphere_fit_test ${TESTS_DIR}/sphere_fit_test.cpp LINK_GPMP2)

# SDF 正确性（数值 / 梯度 / 符号 / 越界）
add_proj_exe(sdf_test ${TESTS_DIR}/sdf_test.cpp LINK_GPMP2)

# 避障因子（残差维度 / 激活条件 / 雅可比）
add_proj_exe(obstacle_factor_test ${TESTS_DIR}/obstacle_factor_test.cpp LINK_GPMP2)

# 避障端到端（独立几何检测复核，不依赖规划器的球模型）
add_proj_exe(collision_check_test ${TESTS_DIR}/collision_check_test.cpp LINK_GPMP2)

# 临时诊断：真实场景里能否撞到箱子
add_proj_exe(avoidance_probe ${TESTS_DIR}/avoidance_probe.cpp LINK_GPMP2)

# 点位仿真器 pickin/pickout 分段规划无 GUI 验证（同一组点位数据，脱离按键交互）
add_proj_exe(pickin_pickout_test ${TESTS_DIR}/pickin_pickout_test.cpp LINK_GPMP2)

# 同一套 pickin/pickout 分段规划的开窗回放验证（复用 pickplace_* 共享模块，
# 控制台 PASS/FAIL 和 pickin_pickout_test 一致，额外开窗口供肉眼确认走位）
add_proj_exe(pickin_pickout_gui_test ${TESTS_DIR}/pickin_pickout_gui_test.cpp LINK_GPMP2 LINK_GUI)

# P1.0 的 CAD 网格只在源模型、网格或编译器变化时重新编译。查看器、控制程序
# 与几何回归使用同一对 MJB。只有显式执行 CAD 回归时才会另读采样 CSV。
add_proj_exe(p10_compile_model ${APPS_DIR}/p10_compile_model.cpp)
add_library(p10_box_scene STATIC src/p10_sim/box_scene.cpp)
target_include_directories(p10_box_scene PUBLIC "${INC_DIR}" "${MUJOCO_ROOT}/include")
target_link_libraries(p10_box_scene PUBLIC gtsam "${MUJOCO_ROOT}/lib/mujoco.lib")
target_link_libraries(p10_compile_model PRIVATE p10_box_scene)
set_property(TARGET p10_compile_model APPEND PROPERTY LINK_DEPENDS "${MUJOCO_ROOT}/bin/mujoco.dll")
set(P10_MODEL_DIR "${OUT_DIR}/p10_models")
set(P10_XML "${MODEL_DIR}/p10_station.xml")
set(P10_BOXES "${MODEL_DIR}/p10_boxes.csv")
file(GLOB_RECURSE P10_MESHES CONFIGURE_DEPENDS
    "${MODEL_DIR}/meshes/p10_station/*.stl" "${MODEL_DIR}/meshes/p10_station/*.msh")
foreach(detail IN ITEMS interactive full)
    set(mjb "${P10_MODEL_DIR}/p10_${detail}.mjb")
    add_custom_command(OUTPUT "${mjb}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${P10_MODEL_DIR}"
        COMMAND p10_compile_model "${P10_XML}" "${mjb}.tmp" "${detail}" "${P10_BOXES}"
        COMMAND ${CMAKE_COMMAND} -E rename "${mjb}.tmp" "${mjb}"
        DEPENDS p10_compile_model "${P10_XML}" "${P10_BOXES}" ${P10_MESHES} "${MUJOCO_ROOT}/bin/mujoco.dll"
        COMMENT "Compiling P1.0 ${detail} meshes to MJB"
        VERBATIM)
    list(APPEND P10_MODELS "${mjb}")
endforeach()
add_custom_target(p10_station_models DEPENDS ${P10_MODELS})

add_library(p10_sim STATIC src/p10_sim/station.cpp src/p10_sim/joint_trajectory.cpp
                           src/p10_sim/collision_scene.cpp
                           src/p10_sim/mj_hw_interface.cpp
                           src/p10_sim/flange_drag.cpp)
target_compile_features(p10_sim PUBLIC cxx_std_17)
# 运动学和 Eigen 模板分布在多个编译单元。只优化规划器时，链接器仍可能
# 选用 GUI 中未优化的同名模板。Debug 保留 -g，仅给交互规划相关目标加优化。
if(MINGW)
    target_compile_options(gpmp2_port PRIVATE $<$<CONFIG:Debug>:-O2>)
    target_compile_options(p10_sim PUBLIC $<$<CONFIG:Debug>:-O2>)
    target_compile_options(p10_box_scene PRIVATE $<$<CONFIG:Debug>:-O2>)
endif()
target_include_directories(p10_sim PUBLIC "${INC_DIR}" "${MUJOCO_ROOT}/include")
target_link_libraries(p10_sim PUBLIC gpmp2_port p10_box_scene "${MUJOCO_ROOT}/lib/mujoco.lib")
target_compile_definitions(p10_sim PRIVATE P10_MODEL_DIR="${P10_MODEL_DIR}")
add_dependencies(p10_sim p10_station_models)

# 点动与 CAD 检查保留原入口。运动控制应用从关节反馈规划并执行轨迹。
add_proj_exe(p10_station_test ${TESTS_DIR}/p10_station_test.cpp LINK_GUI)
target_link_libraries(p10_station_test PRIVATE p10_sim)
add_proj_exe(p10_joint_motion ${APPS_DIR}/p10_joint_motion.cpp LINK_GUI)
target_link_libraries(p10_joint_motion PRIVATE p10_sim)
add_proj_exe(p10_joint_motion_test ${TESTS_DIR}/p10_joint_motion_test.cpp)
target_link_libraries(p10_joint_motion_test PRIVATE p10_sim)
