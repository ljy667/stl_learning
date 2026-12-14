#include "p10_sim/joint_trajectory.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

#include "gp_traj_planner.hpp"
#include "p10_model.hpp"
#include "p10_sim/collision_scene.hpp"

namespace p10 {
namespace {

// ±∞ 表示 MJCF 未声明这一侧的行程。显式比较可同时拒绝 NaN。
bool WithinLimits(const gtsam::Vector& q, const gtsam::Matrix& limits) {
  return (q.array() >= limits.col(0).array()).all() &&
         (q.array() <= limits.col(1).array()).all();
}

gtsam::Matrix CheckedLimits(const gtsam::Vector& start, const gtsam::Vector& max_velocity,
                            const gtsam::Vector& max_acceleration, gtsam::Matrix limits) {
  for (const auto* input : {&start, &max_velocity, &max_acceleration}) {
    if (input->size() != kAxes || !input->allFinite()) {
      throw std::invalid_argument("P1.0 requires six finite entries per joint vector");
    }
  }
  if (max_velocity.minCoeff() <= 0 || max_acceleration.minCoeff() <= 0) {
    throw std::invalid_argument("Motion limits must be positive");
  }
  if (limits.rows() == 0 && limits.cols() == 0) {
    limits.resize(kAxes, 2);
    limits.col(0).setConstant(-std::numeric_limits<double>::infinity());
    limits.col(1).setConstant(std::numeric_limits<double>::infinity());
  }
  if (limits.rows() != kAxes || limits.cols() != 2 || !WithinLimits(start, limits)) {
    throw std::invalid_argument("Expected a 6x2 joint range containing start");
  }
  return limits;
}

gptraj::Options PlannerOptions(const gtsam::Matrix& limits, const CollisionSnapshot* scene,
                               bool free_orientation = false) {
  // 固定优化时间尺度，避免短行程造成 GP 协方差病态。优化变量是各支撑点
  // 的关节角与角速度。物理执行时间在取得优化结果后，按各段实际峰值计算。
  gptraj::Options options;
  // 快照持有 SDF，生命周期覆盖整次 LM 求解和执行曲线的复核。
  if (scene) {
    options.enable_obstacle = true;
    options.use_interp_obstacle = true;
    options.sdf = scene->field.get();
  }
  options.enforce_pos_limits = limits.array().isFinite().any();
  options.pos_limit_thresh = 0.0;
  options.conf_prior_sigma = 1e-6;
  options.vel_prior_sigma = 1e-6;
  // LM 迭代预算按论文 GPMP2 的默认值（100 次迭代、相对误差 1e-4）。之前沿用
  // 通用默认的 200 次 + 1e-8——1e-8 比论文严了四个数量级，每次求解都会一路
  // 拖到迭代上限才停（实测 iters 恒等于 max_iter），单次带避障求解 4~8 秒，
  // 重试梯级加起来接近一分钟。收敛判据放宽到论文量级后，同样的图会明显更早
  // 停下，而末端精度由硬先验和验收检查兜底，不受影响。
  options.max_iter = 100;
  options.rel_thresh = 1e-4;
  // 比 goal_pose_sigma（1e-2）松一档，姿态可以为了避障小幅偏转，但不是像之前
  // 1.0 那样几乎完全不管——拖拽时吸盘朝向应该尽量保持住，只有位置该怎么挪
  // 就怎么挪，朝向只在挤不开的时候才松口。
  if (free_orientation) {
    options.goal_rot_sigma = 0.08;
    // 验收阈值必须和上面放宽的因子权重匹配。原来固定 1 mm / 1.15° 时，优化器
    // 按 1 cm / 4.6° 的软约束收敛到一个完全可行的解，却因为超了这两个硬门限
    // 被判成"规划失败"——这是之前成功率异常低的主因之一（实测日志里
    // goal pos 2.88e-03 m / rot 1.3783 deg 就是同时微微超标）。
    options.goal_accept_pos = 0.005;   // 5 mm，约为 goal_pose_sigma 的一半
    options.goal_accept_rot = 0.10;    // 约 5.7°，约为 goal_rot_sigma 的 1.25 倍
  }
  return options;
}

// 规划失败（优化器没收敛，或根本没开避障图）时，候选支撑点仍然是实际存在的
// 构型。沿着它们扫一遍球心/距离场，找「穿透最深」的一个——不像 CheckField
// 遇到第一个违例就抛异常，这里要的是全局最坏点，用来：
//   ① 给 GUI 一个具体的球心/时刻，而不是只有一行文字（可视化诊断）；
//   ② 给下面的避障重试循环一个「这次比上次好不好」的量化指标。
// gap < 0 表示穿透；没有候选球或场外查询全部越界时返回 nullopt。
struct PenetrationProbe {
  double gap;
  CollisionError error;
};

std::optional<PenetrationProbe> WorstPenetration(const CollisionSnapshot& scene,
                                                  const gptraj::Trajectory& gp) {
  std::vector<gtsam::Vector3> centers;
  double worst = std::numeric_limits<double>::infinity();
  gtsam::Vector3 worst_center = gtsam::Vector3::Zero();
  double worst_radius = 0.0;
  size_t worst_link = 0;
  int worst_i = 0;
  bool any = false;
  for (int i = 0; i <= gp.N; ++i) {
    scene.arm->sphereCenters(gp.q[i], centers);
    for (size_t s = 0; s < centers.size(); ++s) {
      double distance;
      if (!scene.field->query(centers[s], &distance)) continue;  // 场外：诊断用途下跳过
      const double gap = distance - scene.arm->sphere_radius(s);
      if (gap < worst) {
        worst = gap;
        worst_center = centers[s];
        worst_radius = scene.arm->sphere_radius(s);
        worst_link = scene.arm->sphere_link_id(s);
        worst_i = i;
        any = true;
      }
    }
  }
  if (!any) return std::nullopt;
  char message[192];
  std::snprintf(message, sizeof(message),
                "worst penetration %.1f mm at link %zu, support point %d/%d (t=%.2f s)",
                -1000.0 * worst, worst_link + 1, worst_i, gp.N, gp.dt * worst_i);
  return PenetrationProbe{worst, CollisionError(message, RejectedSphere{worst_center, worst_radius})};
}

// 几何探路：沿「起点到 IK 终点」的直线初值找最糟的那个球，用它所在位置的 SDF
// 梯度（指向离障碍物更远的方向）和球心对关节角的雅可比，把「球应该往哪挪」
// 翻译成「关节该怎么偏」——相当于人工拖箱子时会绕哪一边的那套直觉，而不是
// 像之前一样盲猜 3 个关节、2 个方向。直线本来就没撞（或算不出方向）时返回
// nullopt，上层应该继续按老的盲猜兜底。
std::optional<gtsam::Vector> GeometricBias(const CollisionSnapshot& scene,
                                           const gtsam::Vector& start, const gtsam::Vector& goal,
                                           int steps, double magnitude) {
  double worst = std::numeric_limits<double>::infinity();
  gtsam::Vector best_bias;
  std::vector<gtsam::Point3> centers;
  std::vector<gtsam::Matrix> jac;
  for (int i = 0; i <= steps; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(steps);
    const gtsam::Vector q = start + u * (goal - start);
    scene.arm->sphereCenters(q, centers, jac);
    for (size_t s = 0; s < centers.size(); ++s) {
      double distance;
      gtsam::Vector3 grad;
      if (!scene.field->query(centers[s], &distance, &grad)) continue;
      const double gap = distance - scene.arm->sphere_radius(s);
      if (gap < worst) {
        worst = gap;
        // 雅可比转置：球心沿 grad 方向的期望位移，翻译成对应的关节角变化方向。
        best_bias = jac[s].transpose() * grad;
      }
    }
  }
  if (!(worst < 0.0)) return std::nullopt;  // 直线本来就没撞，不需要额外偏置
  const double norm = best_bias.norm();
  if (!(norm > 1e-9)) return std::nullopt;  // 梯度退化（比如正好在体素边界），交给盲猜兜底
  return gtsam::Vector(best_bias * (magnitude / norm));
}

// 规划失败时，优化器实际解出来的候选支撑点（哪怕没通过验收）按吸盘末端点位
// 转成世界坐标，供 GUI 画出候选路径。
std::shared_ptr<const std::vector<gtsam::Point3>> CandidateTipPath(const gpmp2::ArmModel& arm_model,
                                                          const gptraj::Trajectory& gp) {
  auto path = std::make_shared<std::vector<gtsam::Point3>>();
  path->reserve(gp.q.size());
  for (const auto& q : gp.q) path->push_back(TipPose(arm_model, q).translation());
  return path;
}

// 重试梯级选"目前最好的候选"时，只看了对外部障碍物的穿透量（WorstPenetration），
// 从没检查过候选本身是否是条正常轨迹——于是出现过这样的真实案例：某个候选
// （典型触发源是换 IK 分支那一步）对外部障碍物穿透浅一点，被选中，但它要求某个
// 关节做一次巨大摆动，按关节限速重新定时后整条轨迹变成 44 秒，而且这种「正常
// 轨迹根本不会经过」的构型在执行到一半时触发了自碰撞——相当于几乎要把机械臂
// 命令去做一次谁也没设计过的诡异大摆动。
//
// 这里复刻 JointTrajectory::BuildSegments 的峰值速度/加速度推导，只用来估算
// 时长（不需要真的构造 JointTrajectory、不触碰自碰撞仿真，足够便宜，可以在
// 重试梯级的每一步都跑一次），时长不合理的候选直接当作「没有更好」处理，不会
// 被选中——不管它对障碍物的穿透指标好看与否。
double EstimateDuration(const gptraj::Trajectory& gp, const gtsam::Vector& max_velocity,
                        const gtsam::Vector& max_acceleration) {
  double segment_time = 0.0;
  for (int i = 0; i < gp.N; ++i) {
    const gtsam::Vector delta = gp.q[i + 1] - gp.q[i];
    const gtsam::Vector left = gp.dt * gp.v[i], right = gp.dt * gp.v[i + 1];
    const gtsam::Vector c = 3 * delta - 2 * left - right;
    const gtsam::Vector d = -2 * delta + left + right;
    if (!c.allFinite() || !d.allFinite()) return std::numeric_limits<double>::infinity();
    for (int j = 0; j < kAxes; ++j) {
      double peak_v = std::max(std::abs(left[j]), std::abs(right[j]));
      if (d[j] != 0.0) {
        const double u = -c[j] / (3 * d[j]);
        if (u > 0.0 && u < 1.0) peak_v = std::max(peak_v, std::abs(left[j] + u * (2 * c[j] + 3 * u * d[j])));
      }
      const double peak_a = std::max(std::abs(2 * c[j]), std::abs(2 * c[j] + 6 * d[j]));
      segment_time = std::max({segment_time, peak_v / max_velocity[j],
                               std::sqrt(peak_a) / std::sqrt(max_acceleration[j])});
    }
  }
  return gp.N * segment_time;
}

// 正常拖拽场景按限速重新定时后大多是 2~5 秒；留出几倍余量给合理的慢速场景，
// 但要卡住"某个候选需要关节绕几圈"这种明显不正常的情况。
constexpr double kMaxSaneDuration = 10.0;

}  // namespace

JointTrajectory::JointTrajectory(const gtsam::Vector& start, const gtsam::Vector& goal,
                                 const gtsam::Vector& max_velocity,
                                 const gtsam::Vector& max_acceleration,
                                 const gtsam::Matrix& position_limits, const CollisionSnapshot* scene)
    : start_(start), goal_(goal) {
  const auto limits = CheckedLimits(start, max_velocity, max_acceleration, position_limits);
  if (goal.size() != kAxes || !goal.allFinite() || !WithinLimits(goal, limits)) {
    throw std::invalid_argument("Expected six finite goal angles within the joint range");
  }
  if (start == goal) {
    if (scene) scene->CheckPath(*this);
    return;
  }
  const auto options = PlannerOptions(limits, scene);
  auto gp = scene ? gptraj::planWithObstacle(start, goal, limits, *scene->arm, options)
                  : gptraj::plan(start, goal, limits, options);
  if (!gp.ok || (gp.q.front() - start).norm() > 1e-7 || (gp.q.back() - goal).norm() > 1e-7) {
    throw std::runtime_error("GPMP2 joint planning failed: " + gp.info);
  }
  BuildSegments(gp, max_velocity, max_acceleration, limits);
  if (scene) scene->CheckPath(*this);
}

JointTrajectory JointTrajectory::ToPose(const gpmp2::ArmModel& arm, const gtsam::Vector& start,
                                        const gtsam::Pose3& target, const gtsam::Vector& max_velocity,
                                        const gtsam::Vector& max_acceleration,
                                        const gtsam::Matrix& position_limits, const CollisionSnapshot* scene,
                                        bool free_orientation) {
  const auto limits = CheckedLimits(start, max_velocity, max_acceleration, position_limits);
  if (arm.dof() != kAxes || !target.matrix().allFinite()) {
    throw std::invalid_argument("Expected a P1.0 arm and a finite world-frame target");
  }
  JointTrajectory result(start);
  if (FlangePose(arm, start).equals(target, 1e-10)) {
    if (scene) scene->CheckPath(result);
    return result;
  }

  std::cout << "Drag start q [rad]: " << start.transpose()
            << "\nFlange target [world m]: " << target.translation().transpose() << '\n';

  // 同一个目标位姿在整轮重试里要用很多次（空旷试、避障图、几何偏置、续算……）。
  // IK 本身很贵（solveIKStepped 最多 20 个子步 × 300 次 LM），每次重试都重算
  // 会白耗 6~8 遍，实测把规划时间拖到接近一分钟。这里只算一次，后面全部复用。
  // steady_clock 不受系统时间校准影响。lambda 用 & 引用捕获本次调用的
  // 计时起点，各规划线程互不共享。保留 GUI 的总计时，方便对照各阶段耗时。
  auto last = std::chrono::steady_clock::now();
  const auto log_stage = [&](const char* stage) {
    const auto now = std::chrono::steady_clock::now();
    std::printf("  %s: %.2f ms\n", stage,
                std::chrono::duration<double, std::milli>(now - last).count());
    last = now;
  };
  const auto base_options = PlannerOptions(limits, nullptr, free_orientation);
  double base_ik_pos = 0.0, base_ik_rot = 0.0;
  const gtsam::Vector base_goal =
      gptraj::solveIKStepped(arm, target, start, base_options, &base_ik_pos, &base_ik_rot,
                             0.05, &limits);
  log_stage("IK");

  // 空旷处先给出一条普通 GP 轨迹。它也必须逐个 2 ms 采样通过完整的
  // 环境、吸具边缘和自碰撞检查；只有通过才能返回给 GUI 执行。
  if (scene) {
    auto free_gp = gptraj::planToPoseFromGoal(start, base_goal, target, limits, *scene->arm,
                                              base_options, nullptr, nullptr,
                                              base_ik_pos, base_ik_rot);
    if (free_gp.ok && (free_gp.q.front() - start).norm() <= 1e-7) {
      JointTrajectory candidate(start);
      candidate.goal_ = free_gp.q.back();
      try {
        if (candidate.goal_ != start)
          candidate.BuildSegments(free_gp, max_velocity, max_acceleration, limits);
        scene->CheckPath(candidate);
        log_stage("free GP + check");
        return candidate;
      } catch (const std::runtime_error& error) {
        // 按 const 引用捕获，保留具体错误内容；局部候选失败后由下方避障图重算。
        std::cout << "Retry with obstacle factors: " << error.what() << '\n';
      }
    }
  }

  log_stage("free GP + check");
  const auto options = PlannerOptions(limits, scene, free_orientation);
  auto gp = gptraj::planToPoseFromGoal(start, base_goal, target, limits, scene ? *scene->arm : arm,
                                       options, nullptr, nullptr, base_ik_pos, base_ik_rot);
  auto probe = scene ? WorstPenetration(*scene, gp) : std::nullopt;
  log_stage("first obstacle GP + probe");
  bool clear = gp.ok && (!probe || probe->gap >= 0.0) &&
               EstimateDuration(gp, max_velocity, max_acceleration) <= kMaxSaneDuration;

  // 直线初值卡在障碍物对称位置时，LM 没有「该往哪边绕」的下降方向，容易收敛到
  // 一个仍穿透的局部解，甚至判定为没收敛（见 project_plan/obstacle_avoidance_design.md
  // §9.5）。先按几何算一个有物理意义的绕行方向试，不行再退到少量盲猜兜底——
  // 比之前「6 组盲猜 × 两阶段续算」的梯级省下大半耗时。
  //
  // 但重试不是免费的：完整梯级要跑 6~7 次带避障的 LM 求解，实测一次失败可以
  // 吃掉 4.7 秒（成功只要 0.1~0.5 秒）。拖拽时每次拖进箱子都会触发，体验上就是
  // 「一碰箱子就卡住」。下面两种情况下重试不可能救回来，直接放弃：
  {
    // ① 目标位姿本身就够不着（IK 残余误差大）——换初值/换偏置都改变不了终点。
    const bool goal_unreachable = gp.ik_pos_err > 0.02 || gp.ik_rot_err > 0.35;
    // ② 首轮候选已经深度穿透（>10 cm）：障碍物卡住的不是"绕行方向"，而是终点
    //    构型或整段路径的几何本身，局部优化的重试解决不了。
    const bool deeply_blocked = probe && probe->gap < -0.10;
    if (scene && !clear && (goal_unreachable || deeply_blocked)) {
      const auto attempted_path = CandidateTipPath(*scene->arm, gp);
      std::string message = std::string("GPMP2 pose goal not reached (no retries: ") +
          (goal_unreachable ? "goal unreachable" : "deeply blocked") + "): " + gp.info;
      if (probe) message += std::string(" | ") + probe->error.what();
      throw CollisionError(message,
          probe ? probe->error.sphere : std::optional<RejectedSphere>{}, attempted_path);
    }
  }
  if (scene && !clear) {
    constexpr double kBiasRad = 0.6;  // 支撑点中点处的最大偏移，约 34 度
    // cart_qc_sigma 平时故意很硬（见 Options 注释，笛卡尔模式要靠它压过 GP 先验
    // 保证末端精度），但这也意味着它会把任何初值偏置迅速抚平、拉回原来的直线——
    // 重试时专门松一档，让偏置真的能把轨迹弯开，不然偏多大都没用（实测验证过）。
    gptraj::Options retry_options = options;
    retry_options.cart_qc_sigma = std::min(options.cart_qc_sigma, 5.0);

    // 避障代价松紧迭代（continuation）：先用更大的 obs_eps（更早感知障碍物）+
    // 更软的 obs_sigma（推力更弱，不和 GP 平滑先验/位姿因子打架）求一次粗解——
    // 影响范围更大、更平滑，容易把轨迹整体推到障碍物一侧，而不是卡在表面附近
    // 反复震荡（hinge 在 d=eps 处不可导，见 obstacle_avoidance_design.md §5.3）。
    // 再拿这个粗解当种子，换回正常代价收紧成贴着安全边界的精确解。只在需要时
    // 才用——先试不带续算的单阶段，省一次 LM 求解。
    gptraj::Options soft_options = retry_options;
    soft_options.obs_eps *= 3.0;
    soft_options.obs_sigma *= 5.0;

    auto tryBias = [&](const gtsam::Vector& bias, bool continuation) {
      gptraj::Trajectory candidate;
      if (continuation) {
        auto soft = gptraj::planToPoseFromGoal(start, base_goal, target, limits, *scene->arm,
                                               soft_options, &bias, nullptr, base_ik_pos, base_ik_rot);
        candidate = gptraj::planToPoseFromGoal(start, base_goal, target, limits, *scene->arm,
                                               retry_options, nullptr, &soft, base_ik_pos, base_ik_rot);
      } else {
        candidate = gptraj::planToPoseFromGoal(start, base_goal, target, limits, *scene->arm,
                                               retry_options, &bias, nullptr, base_ik_pos, base_ik_rot);
      }
      auto candidate_probe = WorstPenetration(*scene, candidate);
      // 时长不合理的候选不参与"是不是比目前更好"的比较——否则哪怕它对外部障碍物
      // 穿透浅一点，也会把更有参考价值的候选挤掉，诊断信息会被那个怪解占掉。
      const bool duration_ok = EstimateDuration(candidate, max_velocity, max_acceleration) <= kMaxSaneDuration;
      const bool candidate_clear = candidate.ok && (!candidate_probe || candidate_probe->gap >= 0.0) && duration_ok;
      const bool better = candidate_clear ||
          (duration_ok && ((!probe) || (candidate_probe && candidate_probe->gap > probe->gap)));
      if (better) {
        gp = std::move(candidate);
        probe = std::move(candidate_probe);
        clear = candidate_clear;
      }
      return clear;
    };

    // ① 几何探路：沿直线初值找最糟的球，用它所在位置的 SDF 梯度 + 雅可比算
    //   绕行方向——这才是「像人拖箱子时会往哪边绕」，不是瞎猜。先单阶段试，
    //   不够再加松紧续算。
    const auto geo_bias = GeometricBias(*scene, start, gp.q_goal, options.total_step, kBiasRad);
    bool solved = false;
    if (geo_bias) {
      solved = tryBias(*geo_bias, /*continuation=*/false);
      if (!solved) solved = tryBias(*geo_bias, /*continuation=*/true);
    }

    // ② 几何方向算不出来（直线本来就没撞、或梯度退化），或算出来还是不够：
    //   退回少量盲猜方向兜底。只试单阶段，不做续算，控制总耗时上限。
    if (!solved) {
      constexpr int kFallbackRetries = 2;
      for (int attempt = 0; attempt < kFallbackRetries && !solved; ++attempt) {
        gtsam::Vector bias = gtsam::Vector::Zero(kAxes);
        bias[attempt % 3] = (attempt % 2 == 0 ? 1.0 : -1.0) * kBiasRad;
        solved = tryBias(bias, /*continuation=*/false);
      }
    }

    // ③ 换 IK 分支：前面不管怎么调初值，都还是在 q_start 这个种子解出来的那个
    //   肘部/腕部分支里找路。如果终点构型本身在这个分支里就会扫过障碍物（比如
    //   之前压测过的 link4 卡住案例），分支内调初值再怎么调也没用——换个分支
    //   让 IK 从别的构型出发重新解才有机会。每个分支只直接求解一次，不做续算
    //   /偏置，控制总耗时；只有前面全部失败才会走到这里。
    //
    //   警告：实测这里选出来的分支确实会解出运动学上很怪的构型——曾经真的
    //   出现过选中的候选需要某个关节绕一大圈、按限速重新定时后变成 44 秒的
    //   轨迹，执行到一半触发自碰撞（J3_ARM_v2 / J6FLANGE）。下面的
    //   EstimateDuration 检查就是专门堵这个口子的，不能删。
    if (!solved) {
      // 固定偏移量而不是取负：start 某一轴正好是 0 时，取负等于没变，
      // 种子和默认分支完全一样，白白浪费一次求解（实测踩过这个坑）。只试
      // 一个候选——实测这类分支切换对真正结构性卡住的案例也救不回来，
      // 多试不划算，这里只是留一次低成本的机会，不把总耗时拖上去。
      std::vector<gtsam::Vector> alt_seeds;
      gtsam::Vector elbow_a = start; elbow_a[2] += M_PI_2;
      if (WithinLimits(elbow_a, limits)) alt_seeds.push_back(elbow_a);
      for (size_t i = 0; i < alt_seeds.size() && !solved; ++i) {
        auto candidate = gptraj::planToPose(start, target, limits, *scene->arm, retry_options,
                                            nullptr, nullptr, &alt_seeds[i]);
        auto candidate_probe = WorstPenetration(*scene, candidate);
        const bool duration_ok = EstimateDuration(candidate, max_velocity, max_acceleration) <= kMaxSaneDuration;
        const bool candidate_clear = candidate.ok && (!candidate_probe || candidate_probe->gap >= 0.0) && duration_ok;
        const bool better = candidate_clear ||
            (duration_ok && ((!probe) || (candidate_probe && candidate_probe->gap > probe->gap)));
        if (better) {
          gp = std::move(candidate);
          probe = std::move(candidate_probe);
          clear = candidate_clear;
        }
        solved = clear;
      }
    }
  }

  log_stage("additional retries");
  if (!clear || (gp.q.front() - start).norm() > 1e-7) {
    // 吸盘末端点位的候选路径，不管下面哪条分支触发都带上，方便 GUI 画出
    // "它想怎么走"，哪怕这条路最终没通过验收。
    const auto attempted_path = scene ? CandidateTipPath(*scene->arm, gp) : nullptr;
    // 若 IK 已抵达请求位姿，检查这个具体候选姿态，让 GUI 区分碰撞和末端求解误差。
    if (scene && gp.ik_pos_err < options.goal_accept_pos && gp.ik_rot_err < options.goal_accept_rot) {
      try {
        scene->CheckPath(JointTrajectory(gp.q_goal));
      } catch (const CollisionError& error) {
        throw CollisionError(std::string("IK candidate: ") + error.what(), error.sphere, attempted_path);
      }
    }
    // 没有唯一 IK 兜底可查、或兜底本身没报碰撞：沿失败的候选支撑点报出穿透最深的
    // 球，哪怕优化器根本没收敛，GUI 也能画出具体位置而不是只有一行文字。
    if (probe) {
      throw CollisionError("GPMP2 pose goal not reached: " + gp.info + " | " + probe->error.what(),
                           probe->error.sphere, attempted_path);
    }
    throw std::runtime_error("GPMP2 pose goal not reached: " + gp.info);
  }
  result.goal_ = gp.q.back();
  if (result.goal_ != start) result.BuildSegments(gp, max_velocity, max_acceleration, limits);
  if (scene) {
    try {
      scene->CheckPath(result);
      log_stage("retime + final check");
    } catch (const CollisionError& error) {
      // 粗检查（WorstPenetration，只看支撑点）说"过了"，但这里的 2 ms 连续采样
      // + 吸具边缘/自碰撞复核更严格，仍能挑出支撑点之间漏过的违例——这种情况下
      // 之前一直没带上候选路径，GUI 只看到一行文字，这里补上。
      throw CollisionError(error.what(), error.sphere, CandidateTipPath(*scene->arm, gp));
    }
  }
  return result;
}

void JointTrajectory::BuildSegments(gptraj::Trajectory& gp, const gtsam::Vector& max_velocity,
                                    const gtsam::Vector& max_acceleration,
                                    const gtsam::Matrix& limits) {
  // 公用优化器的首末节点是高权重先验。执行接口在这两个节点使用精确指令，
  // 保留全部内部优化节点，再用同一组端点构造 GP 插值及其导数。
  gp.q.front() = start_;
  gp.q.back() = goal_;
  gp.v.front().setZero();
  gp.v.back().setZero();
  double segment_time = 0.0;
  for (int i = 0; i < gp.N; ++i) {
    const gtsam::Vector delta = gp.q[i + 1] - gp.q[i];
    const gtsam::Vector left = gp.dt * gp.v[i], right = gp.dt * gp.v[i + 1];
    Segment s{gp.q[i], left, 3 * delta - 2 * left - right, -2 * delta + left + right};
    // 三次曲线位于四个 Bézier 控制点的凸包中。一次检查即可覆盖两节点间
    // 的整个位置区间，避免把软限位因子当作硬保证。
    if (!WithinLimits(s.q, limits) || !WithinLimits(gp.q[i + 1], limits) ||
        !WithinLimits(s.q + left / 3, limits) || !WithinLimits(gp.q[i + 1] - right / 3, limits) ||
        !s.c.allFinite() || !s.d.allFinite()) {
      throw std::runtime_error("GP segment exceeds its joint range or is non-finite");
    }
    for (int j = 0; j < kAxes; ++j) {
      // 速度对 u 为二次，绝对峰值在两端或加速度零点。加速度对 u 为一次。
      double peak_v = std::max(std::abs(left[j]), std::abs(right[j]));
      if (s.d[j] != 0.0) {
        const double u = -s.c[j] / (3 * s.d[j]);
        if (u > 0.0 && u < 1.0) {
          peak_v = std::max(peak_v, std::abs(s.b[j] + u * (2 * s.c[j] + 3 * u * s.d[j])));
        }
      }
      const double peak_a = std::max(std::abs(2 * s.c[j]), std::abs(2 * s.c[j] + 6 * s.d[j]));
      segment_time = std::max({segment_time, peak_v / max_velocity[j],
                               std::sqrt(peak_a) / std::sqrt(max_acceleration[j])});
    }
    segments_.push_back(std::move(s));
  }
  duration_ = gp.N * segment_time;
  if (!(duration_ > 0.0) || !std::isfinite(duration_)) {
    throw std::runtime_error("Unrepresentable GP trajectory duration");
  }
}

std::vector<gtsam::Point3> JointTrajectory::TipPath(const gpmp2::ArmModel& arm, int samples) const {
  std::vector<gtsam::Point3> path;
  path.reserve(static_cast<size_t>(samples) + 1);
  for (int i = 0; i <= samples; ++i) {
    const double t = duration_ * i / samples;
    path.push_back(TipPose(arm, Sample(t).position).translation());
  }
  return path;
}

JointReference JointTrajectory::Sample(double time) const {
  if (!std::isfinite(time)) throw std::invalid_argument("Sample time must be finite");
  if (time < 0 || time >= duration_) {
    return {time < 0 ? start_ : goal_, gtsam::Vector::Zero(kAxes), gtsam::Vector::Zero(kAxes)};
  }
  const double dt = duration_ / segments_.size();
  const double t = time / dt;
  const auto i = std::min(static_cast<std::size_t>(t), segments_.size() - 1);
  const double u = std::min(t - i, 1.0);
  const Segment& s = segments_[i];
  return {s.q + u * (s.b + u * (s.c + u * s.d)),
          (s.b + u * (2 * s.c + 3 * u * s.d)) / dt,
          ((2 * s.c + 6 * u * s.d) / dt) / dt};
}

}  // namespace p10
