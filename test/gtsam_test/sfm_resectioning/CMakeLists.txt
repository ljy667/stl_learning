cmake_minimum_required(VERSION 3.16)
project(sfm_resectioning LANGUAGES CXX)

# ---------------------------------------------------------------------------
# C++ 标准：GTSAM 4.3 需要 C++17（std::optional 等）
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---------------------------------------------------------------------------
# 查找 GTSAM
# ---------------------------------------------------------------------------
# 本机 GTSAM 是源码用 MinGW 编译的，没有 install，所以直接指向 build 目录。
# 如果你的路径不同，改这一行即可。
# ---------------------------------------------------------------------------
set(GTSAM_BUILD_DIR "D:/2026/robotcontrolAlgorithm/stl_learning/src/extend/gtsam/build-mingw")

find_package(GTSAM REQUIRED
  PATHS "${GTSAM_BUILD_DIR}"
  NO_DEFAULT_PATH
)

message(STATUS "GTSAM found: ${GTSAM_DIR}")
message(STATUS "GTSAM include dir: ${GTSAM_INCLUDE_DIR}")

# ---------------------------------------------------------------------------
# 自动把 src/ 下每个 .cpp 编成一个独立可执行文件
# ---------------------------------------------------------------------------
# 这样加新 demo 不用改 CMakeLists，丢一个 .cpp 进去重新 cmake 就行。
# ---------------------------------------------------------------------------
file(GLOB DEMO_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

if(NOT DEMO_SOURCES)
  message(FATAL_ERROR "No .cpp found under ${CMAKE_CURRENT_SOURCE_DIR}/src")
endif()

foreach(demo_src ${DEMO_SOURCES})
  get_filename_component(demo_name "${demo_src}" NAME_WE)

  add_executable(${demo_name} "${demo_src}")

  # GTSAM 的 cmake target 已经把 Eigen 的 include 路径带进来了（传递依赖），
  # 所以这里不需要单独 find_package(Eigen3)。
  target_include_directories(${demo_name} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"   # 共享的自定义因子 pnp_factors.h
    ${GTSAM_INCLUDE_DIR}
  )
  target_link_libraries(${demo_name} PRIVATE gtsam)

  # 可执行文件统一输出到 bin/，方便运行
  set_target_properties(${demo_name} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/bin"
  )

  message(STATUS "  demo target: ${demo_name}")
endforeach()
