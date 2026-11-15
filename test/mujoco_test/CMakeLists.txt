# 最低CMake版本要求
cmake_minimum_required(VERSION 3.22)

# 项目名称
project(mujoco_test)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ===================== MuJoCo（Windows预编译包） =====================
set(MUJOCO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/extend/mujoco-4.0.0-windows-x86_64)
include_directories(${MUJOCO_ROOT}/include)
link_directories(${MUJOCO_ROOT}/lib)

# ===================== GLFW（Windows预编译包，MinGW版） =====================
set(GLFW_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/extend/glfw-3.4.bin.WIN64)
include_directories(${GLFW_ROOT}/include)
link_directories(${GLFW_ROOT}/lib-mingw-w64)
# =================================================================

add_executable(${PROJECT_NAME} basic.cpp)

# 在每个子项目自己的 CMakeLists.txt 中，单独对 target 设置
set_target_properties(${PROJECT_NAME} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

# 把项目源码目录传给代码，方便拼接模型文件的绝对路径
target_compile_definitions(${PROJECT_NAME} PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(${PROJECT_NAME}
    mujoco
    glfw3
    opengl32
    gdi32
)

# 静态链接 MinGW 运行时，避免运行时还要依赖 libgcc/libstdc++/libwinpthread 的 dll
target_link_options(${PROJECT_NAME} PRIVATE -static-libgcc -static-libstdc++ -static)

# mujoco.dll 需要和 exe 放在一起才能运行
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:${PROJECT_NAME}>
)

# ===================== 点位仿真器 =====================
add_executable(point_simulator point_simulator.cpp)

set_target_properties(point_simulator PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_compile_definitions(point_simulator PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(point_simulator
    mujoco
    glfw3
    opengl32
    gdi32
)

target_link_options(point_simulator PRIVATE -static-libgcc -static-libstdc++ -static)

add_custom_command(TARGET point_simulator POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:point_simulator>
)

# ===================== 无 GUI 精度测试 =====================
add_executable(headless_test headless_test.cpp)

set_target_properties(headless_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_compile_definitions(headless_test PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(headless_test
    mujoco
)

target_link_options(headless_test PRIVATE -static-libgcc -static-libstdc++ -static)

add_custom_command(TARGET headless_test POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:headless_test>
)

# ===================== R1000 FK 参考数据生成（给 gtsam_test 交叉验证用）=====================
add_executable(fk_reference_gen fk_reference_gen.cpp)

set_target_properties(fk_reference_gen PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_compile_definitions(fk_reference_gen PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(fk_reference_gen
    mujoco
)

target_link_options(fk_reference_gen PRIVATE -static-libgcc -static-libstdc++ -static)

add_custom_command(TARGET fk_reference_gen POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:fk_reference_gen>
)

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
#     gpmp2_port/gpmp2/planner/     ← 部分：轨迹规划逻辑在 gp_traj_planner.hpp 中实现，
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

# 加 gpmp2_port 根目录，这样 #include <gpmp2/gp/...> 与上游写法完全一致，
# 后续移植 obstacle/ planner/ 时不用改任何 include。
# robot/ 放的是机器人特定配置（DH、限位、碰撞球），不属于 gpmp2 上游。
target_include_directories(gpmp2_port PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/
    ${CMAKE_CURRENT_SOURCE_DIR}/robot
)
target_link_libraries(gpmp2_port PUBLIC gtsam)

# ---- GP 先验层验证程序（无 GUI、无 MuJoCo 依赖）----
add_executable(gp_prior_test gp_prior_test.cpp)

set_target_properties(gp_prior_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_link_libraries(gp_prior_test PRIVATE gpmp2_port)

target_link_options(gp_prior_test PRIVATE -static-libgcc -static-libstdc++ -static)

# ---- 运动学层验证程序（在线对比 MuJoCo mj_forward，不需要文件交换）----
# 相比旧的 fk_reference_gen + r1000_fk_crossvalidate 两段式流程，这里：
#   · 单进程直接比对，不用手工同步两份构型表；
#   · 额外验证三个解析雅可比（旧流程只验位姿，验不了雅可比）。
add_executable(kinematics_test kinematics_test.cpp)

set_target_properties(kinematics_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_compile_definitions(kinematics_test PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(kinematics_test
    gpmp2_port
    mujoco
)

target_link_options(kinematics_test PRIVATE -static-libgcc -static-libstdc++ -static)

add_custom_command(TARGET kinematics_test POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:kinematics_test>
)

# ---- GP 轨迹规划 + MuJoCo 回放（GP 框架首次真正驱动机械臂）----
# 依赖链：
#   gp_traj_planner.hpp  ← gpmp2/gp/*（GP 先验、插值器）
#                        ← gpmp2/kinematics/JointLimitFactorVector.h（限位）
#   gp_traj_demo.cpp     ← gp_traj_planner.hpp + r1000_model.hpp（限位表）
#                        ← MuJoCo（回放）
add_executable(gp_traj_demo gp_traj_demo.cpp)

set_target_properties(gp_traj_demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_compile_definitions(gp_traj_demo PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(gp_traj_demo
    gpmp2_port
    mujoco
    glfw3
    opengl32
    gdi32
)

target_link_options(gp_traj_demo PRIVATE -static-libgcc -static-libstdc++ -static)

add_custom_command(TARGET gp_traj_demo POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:gp_traj_demo>
)

# ---- GP 轨迹规划层数值验证（无 GUI，但会加载 MuJoCo 模型验证回放一致性）----
add_executable(gp_traj_test gp_traj_test.cpp)

set_target_properties(gp_traj_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

target_compile_definitions(gp_traj_test PRIVATE
    MUJOCO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(gp_traj_test
    gpmp2_port
    mujoco
)

target_link_options(gp_traj_test PRIVATE -static-libgcc -static-libstdc++ -static)

add_custom_command(TARGET gp_traj_test POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${MUJOCO_ROOT}/bin/mujoco.dll
        $<TARGET_FILE_DIR:gp_traj_test>
)
