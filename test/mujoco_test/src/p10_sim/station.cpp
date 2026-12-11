#include "p10_sim/station.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace p10 {

ModelPtr LoadStationModel(bool full_detail) {
  const char* path = full_detail ? P10_MODEL_DIR "/p10_full.mjb"
                                 : P10_MODEL_DIR "/p10_interactive.mjb";
  ModelPtr model(mj_loadModel(path, nullptr), mj_deleteModel);
  if (!model) throw std::runtime_error(std::string("Cannot load compiled P1.0 model: ") + path);
  return model;
}

namespace {

auto MakeData(const mjModel* model) {
  if (!model) throw std::invalid_argument("Missing station model");
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model), mj_deleteData);
  if (!data) throw std::runtime_error("Cannot allocate P1.0 simulation data");
  mj_forward(model, data.get());
  return data;
}

}  // namespace

Station::Station(bool full_detail)
    : Station(LoadStationModel(full_detail)) {}

Station::Station(ModelPtr model)
    : model_(std::move(model)), data_(MakeData(model_.get())),
      controls_(*model_, *data_), arm_(controls_.controller(kArmDevice)), collision_(*model_, *data_) {
  flange_site_ = mj_name2id(model_.get(), mjOBJ_SITE, "p10_flange_center");
  if (flange_site_ < 0) throw std::runtime_error("Missing P1.0 flange site");
  tip_site_ = mj_name2id(model_.get(), mjOBJ_SITE, "p10_sucker_tip");
  if (tip_site_ < 0) throw std::runtime_error("Missing P1.0 sucker tip site");
  const auto& names = arm_.hardware().joints();
  if (!std::equal(names.begin(), names.end(), kJointNames.begin(), kJointNames.end())) {
    throw std::runtime_error("p10_arm must expose J1 through J6 in GPMP2 order");
  }
  // 在设备共用的物理步安装检测，使速度点动和直接力矩模式也经过检查。
  controls_.SetStepCheck([this] { collision_.CheckActual(); });
}

void Station::Reset() {
  mj_resetData(model_.get(), data_.get());
  mj_forward(model_.get(), data_.get());
  controls_.Reset();
}

gtsam::Vector Station::ReadPosition() const { return arm_.hardware().read().position; }

gtsam::Vector Station::ReadVelocity() const { return arm_.hardware().read().velocity; }

gtsam::Pose3 Station::ReadFlangePose() const {
  // mj_step2 已更新 qpos。只刷新刚体与 site 的几何位姿即可读取当前反馈。
  mj_kinematics(model_.get(), data_.get());
  using RowMajor3 = Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>;
  const Eigen::Map<const RowMajor3> rotation(data_->site_xmat + 9 * flange_site_);
  const Eigen::Map<const gtsam::Point3> origin(data_->site_xpos + 3 * flange_site_);
  return gtsam::Pose3(gtsam::Rot3(gtsam::Matrix3(rotation)), origin);
}

gtsam::Pose3 Station::ReadTipPose() const {
  mj_kinematics(model_.get(), data_.get());
  using RowMajor3 = Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>;
  const Eigen::Map<const RowMajor3> rotation(data_->site_xmat + 9 * tip_site_);
  const Eigen::Map<const gtsam::Point3> origin(data_->site_xpos + 3 * tip_site_);
  return gtsam::Pose3(gtsam::Rot3(gtsam::Matrix3(rotation)), origin);
}

gtsam::Pose3 Station::ReadBoxPose(const std::string& id) const {
  const int body = mj_name2id(model_.get(), mjOBJ_BODY, ("pbox_" + id).c_str());
  if (body < 0) throw std::out_of_range("Unknown box: " + id);
  // 箱体自由关节的 qpos 就是当前世界位姿，可在积分后直接读取。
  const auto* q = data_->qpos + model_->jnt_qposadr[model_->body_jntadr[body]];
  return {gtsam::Rot3::Quaternion(q[3], q[4], q[5], q[6]), gtsam::Point3(q[0], q[1], q[2])};
}

gtsam::Matrix Station::PositionLimits() const { return arm_.hardware().limits(); }

void Station::CheckPosition(const gtsam::Vector& position) const { arm_.CheckPosition(position); }

void Station::Step(const JointReference& reference) {
  arm_.SetReference(reference);
  controls_.Step();
}

}  // namespace p10
