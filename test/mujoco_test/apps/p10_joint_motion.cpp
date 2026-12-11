// P1.0 六轴关节运动示例。命令行输入角度，内部规划、反馈和控制统一使用弧度。
// 例：p10_joint_motion --goal-deg 15 -10 20 0 10 30，加 --headless 可无窗口运行。

#include "mj_gl_viewer.hpp"
#include "p10_sim/station.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

constexpr double kDegrees = mjPI / 180.0;
constexpr char kUsage[] =
    "p10_joint_motion [--goal-deg J1 J2 J3 J4 J5 J6] [--vmax-deg-s V] "
    "[--amax-deg-s2 A] [--headless] [--full-detail]";

struct Options {
  gtsam::Vector goal_degrees = (gtsam::Vector(p10::kAxes) << 15, -10, 20, 0, 10, 30).finished();
  double max_speed = 30.0;          // °/s，示例规划限值。
  double max_acceleration = 60.0;   // °/s²。
  bool headless = false;
  bool full_detail = false;
};

// 消耗一个完整的有限实数参数。缺参、溢出和混入单位字符均作输入错误处理。
double NextNumber(int argc, char** argv, int& i) {
  if (++i >= argc) throw std::invalid_argument("Missing numeric argument");
  char* end;
  errno = 0;
  const double value = std::strtod(argv[i], &end);
  if (end == argv[i] || *end != '\0' || errno == ERANGE || !std::isfinite(value)) {
    throw std::invalid_argument(std::string("Invalid number: ") + argv[i]);
  }
  return value;
}

Options ParseOptions(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--goal-deg") {
      for (int j = 0; j < p10::kAxes; ++j) options.goal_degrees[j] = NextNumber(argc, argv, i);
    } else if (arg == "--vmax-deg-s") {
      options.max_speed = NextNumber(argc, argv, i);
    } else if (arg == "--amax-deg-s2") {
      options.max_acceleration = NextNumber(argc, argv, i);
    } else if (arg == "--headless") {
      options.headless = true;
    } else if (arg == "--full-detail") {
      options.full_detail = true;
    } else {
      throw std::invalid_argument("Unknown option: " + std::string(arg));
    }
  }
  if (options.max_speed <= 0 || options.max_acceleration <= 0) {
    throw std::invalid_argument("Motion limits must be positive");
  }
  return options;
}

// 示例从新建仿真的 t=0 启动。在每个模型时间步的起点采样并发出力矩，
// 使有窗口和无窗口执行使用同一控制周期，图形帧率只影响显示频率。
void AdvanceTo(p10::Station& station, const p10::JointTrajectory& path, double deadline) {
  while (station.data()->time < deadline) {
    const double time = station.data()->time;
    station.Step(path.Sample(time));
    if (!(station.data()->time > time)) throw std::runtime_error("Simulation time stopped advancing");
  }
}

// 窗口呈现实际积分得到的姿态。走完后保留最终画面供观察，Esc 可提前退出。
void ShowMotion(p10::Station& station, const p10::JointTrajectory& path, double finish,
                bool full_detail) {
  pickplace::MjGlViewer viewer;
  if (!viewer.open(1280, 900, "P1.0 | Joint motion")) throw std::runtime_error("Cannot open GLFW");
  viewer.makeScene(station.model());
  viewer.scene().flags[mjRND_CULL_FACE] = 0;
  if (!full_detail) viewer.scene().flags[mjRND_SHADOW] = 0;
  auto& camera = viewer.camera();
  mjv_defaultFreeCamera(station.model(), &camera);
  camera.distance = 8.2;
  camera.azimuth = 145;
  camera.elevation = -23;

  double last_frame = glfwGetTime();
  double deadline = 0.0;
  while (!viewer.shouldClose() && glfwGetKey(viewer.window(), GLFW_KEY_ESCAPE) != GLFW_PRESS) {
    const double now = glfwGetTime();
    // 拖动窗口或暂停调试后，每帧最多补算 0.1 s，保持窗口能响应输入。
    deadline = std::min(finish, deadline + std::min(now - last_frame, 0.1));
    last_frame = now;
    AdvanceTo(station, path, deadline);
    mj_forward(station.model(), station.data());
    viewer.updateScene(station.model(), station.data());
    const auto viewport = viewer.render();
    const auto q = station.ReadPosition();
    char hud[200];
    std::snprintf(hud, sizeof(hud), "Simulation %.2f s   |   Planned %.2f s\n"
                  "J1..J6 [deg]  %.1f  %.1f  %.1f  %.1f  %.1f  %.1f",
                  station.data()->time, path.duration(), q[0] / kDegrees, q[1] / kDegrees,
                  q[2] / kDegrees, q[3] / kDegrees, q[4] / kDegrees, q[5] / kDegrees);
    viewer.overlay(viewport, hud);
    glfwSwapBuffers(viewer.window());
    if (deadline < finish) glfwPollEvents();
    else glfwWaitEvents();
  }
  viewer.close();
}

int Run(const Options& options) {
  p10::Station station(options.full_detail);
  const auto start = station.ReadPosition();
  const gtsam::Vector goal = options.goal_degrees * kDegrees;
  const gtsam::Vector max_velocity = gtsam::Vector::Constant(p10::kAxes, options.max_speed * kDegrees);
  const gtsam::Vector max_acceleration =
      gtsam::Vector::Constant(p10::kAxes, options.max_acceleration * kDegrees);
  const auto scene = station.collision().Snapshot();
  const p10::JointTrajectory path(start, goal, max_velocity, max_acceleration, station.PositionLimits(), &scene);
  std::printf("GPMP2: %zu intervals, duration %.4f s, control period %.4f s\n",
              path.intervals(), path.duration(), station.model()->opt.timestep);
  // 到达规划终点后继续保持参考值 0.25 s，再从实际关节反馈读取终点误差。
  const double finish = path.duration() + 0.25;
  if (options.headless) AdvanceTo(station, path, finish);
  else ShowMotion(station, path, finish, options.full_detail);
  if (station.data()->time < finish) {
    std::puts("Playback closed before reaching the goal");
    return 0;
  }
  const auto actual = station.ReadPosition();
  double max_error = 0;
  std::printf("Actual J1..J6 [deg]:");
  for (int i = 0; i < p10::kAxes; ++i) {
    if (!std::isfinite(actual[i])) throw std::runtime_error("Non-finite joint feedback");
    std::printf(" %+.5f", actual[i] / kDegrees);
    max_error = std::max(max_error, std::abs(actual[i] - goal[i]) / kDegrees);
  }
  std::printf("\nMax final error %.6f deg\n", max_error);
  // 目标法兰由 GPMP2 的 DH 链预测，实际位姿来自 MuJoCo 的 site，均在世界系。
  const gtsam::Pose3 target = p10::FlangePose(p10::MakeArmModel(), goal);
  const gtsam::Pose3 measured = station.ReadFlangePose();
  std::printf("Flange error: %.6f mm, %.6f deg\n",
              (target.translation() - measured.translation()).norm() * 1000.0,
              gtsam::Rot3::Logmap(target.rotation().between(measured.rotation())).norm() / kDegrees);
  return max_error <= 0.1 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--help") {
    std::puts(kUsage);
    return 0;
  }
  try {
    return Run(ParseOptions(argc, argv));
  } catch (const std::invalid_argument& error) {
    std::fprintf(stderr, "%s\nUsage: %s\n", error.what(), kUsage);
    return 2;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
