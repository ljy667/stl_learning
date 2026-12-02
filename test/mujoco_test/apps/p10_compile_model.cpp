// 构建时把 P1.0 的装配与所选精度的网格编译为一个自包含的 MuJoCo 模型。
// 输入 XML 和网格保持为建模源文件。两个精度共用零件坐标、关节与驱动定义。

#include "p10_sim/box_scene.hpp"

#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <string_view>

int main(int argc, char** argv) try {
  if (argc != 5 || (std::string_view(argv[3]) != "interactive" &&
                    std::string_view(argv[3]) != "full")) {
    std::fprintf(stderr, "Usage: p10_compile_model input.xml output.mjb interactive|full boxes.csv\n");
    return 2;
  }
  auto model = p10::CompileBoxScene(argv[1], std::string_view(argv[3]) == "full",
                                    p10::ReadBoxLayout(argv[4]));
  // 全精度 MJB 有数百 MB，直接写文件可以省去应用侧等大的序列化缓冲。
  // 先截断临时文件，避免上次中断留下的旧文件碰巧与预期大小相同。
  std::ofstream output(argv[2], std::ios::binary | std::ios::trunc);
  output.close();
  if (!output) {
    std::fprintf(stderr, "Could not write %s\n", argv[2]);
    return 1;
  }
  mj_saveModel(model.get(), argv[2], nullptr, 0);
  std::ifstream saved(argv[2], std::ios::binary | std::ios::ate);
  if (!saved || saved.tellg() != static_cast<std::streamoff>(mj_sizeModel(model.get()))) {
    std::fprintf(stderr, "Incomplete MJB: %s\n", argv[2]);
    return 1;
  }
  return 0;
} catch (const std::exception& error) {
  std::fprintf(stderr, "%s\n", error.what());
  return 1;
}
