#include "p10_sim/box_scene.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>

#include "perception/box_scene_builder.hpp"

namespace p10 {

std::vector<perception::PerceptionBox> ReadBoxLayout(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("Cannot open box layout: " + path);
  std::string line;
  if (!std::getline(in, line) ||
      line.substr(0, line.find('\r')) != "id,length_mm,width_mm,height_mm,x_mm,y_mm,z_mm,yaw_deg,mass_kg") {
    throw std::runtime_error("Invalid box layout header: " + path);
  }
  std::vector<perception::PerceptionBox> boxes;
  for (int row = 2; std::getline(in, line); ++row) {
    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
    perception::PerceptionBox box;
    std::istringstream fields(line);
    std::getline(fields, box.id, ',');
    double value[8];
    for (double& number : value) {
      std::string field;
      std::getline(fields, field, ',');
      std::istringstream input(field);
      if (!(input >> number) || !(input >> std::ws).eof()) {
        throw std::runtime_error(path + ": invalid number on line " + std::to_string(row));
      }
    }
    if (!fields.eof()) throw std::runtime_error(path + ": extra field on line " + std::to_string(row));
    box.dims_mm = gtsam::Point3(value[0], value[1], value[2]);
    box.center_mm = gtsam::Point3(value[3], value[4], value[5]);
    box.R = Eigen::AngleAxisd(value[6] * mjPI / 180.0, gtsam::Vector3::UnitZ()).toRotationMatrix();
    box.weight = value[7];
    boxes.push_back(std::move(box));
  }
  if (in.bad()) throw std::runtime_error("Cannot read box layout: " + path);
  return boxes;
}

ModelPtr CompileBoxScene(const std::string& xml, bool full_detail,
                         const std::vector<perception::PerceptionBox>& boxes) {
  std::set<std::string> ids;
  for (const auto& box : boxes) {
    if (box.id.empty() || !ids.insert(box.id).second || !box.center_mm.allFinite() ||
        !box.dims_mm.allFinite() || (box.dims_mm.array() <= 0).any() ||
        !box.R.allFinite() || !box.R.isUnitary(1e-6) || box.R.determinant() <= 0 ||
        (box.weight && (!std::isfinite(*box.weight) || *box.weight <= 0))) {
      throw std::invalid_argument("Invalid box ID, geometry, rotation, or mass: " + box.id);
    }
  }
  char error[1024] = {};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) throw std::runtime_error(xml + ": " + error);
  if (full_detail) {
    for (auto* e = mjs_firstElement(spec.get(), mjOBJ_MESH); e;
         e = mjs_nextElement(spec.get(), e)) {
      auto* mesh = mjs_asMesh(e);
      const std::string file = mjs_getString(mesh->file);
      const std::string prefix = "interactive/";
      if (file.compare(0, prefix.size(), prefix) == 0) {
        mjs_setString(mesh->file, file.c_str() + prefix.size());
      }
    }
  }
  // 复用现有感知适配层的毫米换算和旋转矩阵约定。自由关节使每个箱子
  // 独立受重力、箱间接触和托盘支撑力作用，不占用机械臂控制器的轴。
  auto* defaults = mjs_findDefault(spec.get(), "p10_cargo");
  if (!defaults) throw std::runtime_error("Missing p10_cargo geom defaults");
  auto names = perception::spawnBoxesIntoSpec(spec.get(), mjs_findBody(spec.get(), "world"),
                                             defaults, boxes, {"cardboard", "cardboard_light"});
  for (const auto& name : names) mjs_addFreeJoint(mjs_findBody(spec.get(), name.c_str()));
  ModelPtr model(mj_compile(spec.get(), nullptr), mj_deleteModel);
  if (!model) throw std::runtime_error(xml + ": " + mjs_getError(spec.get()));
  return model;
}

}  // namespace p10
