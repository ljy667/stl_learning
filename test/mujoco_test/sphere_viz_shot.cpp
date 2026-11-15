/**
 *  @file  sphere_viz_shot.cpp
 *  @brief 离屏渲染碰撞球，输出 BMP 截图（用于验证球的位置/大小是否合理）
 *
 *  ── 为什么需要它 ────────────────────────────────────────────────────
 *  GUI 里按 V 只能人眼看，改一次参数就要重开一次窗口。这个程序直接离屏
 *  渲染存图，可以批量对比「开球 / 关球」「不同构型」的差异，也方便贴到报告里。
 *
 *  ── 用法 ────────────────────────────────────────────────────────────
 *      ./bin/sphere_viz_shot.exe                 # 默认构型，生成两张对比图
 *      ./bin/sphere_viz_shot.exe out_prefix      # 自定义输出前缀
 *
 *  输出：
 *      <prefix>_spheres_on.bmp     碰撞球可见
 *      <prefix>_spheres_off.bmp    碰撞球隐藏（对照）
 **/

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "collision_spheres_viz.hpp"
#include "r1000_model.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// ============================================================
// 写 24 位 BMP
//   OpenGL 的 readPixels 是「自下而上」的行序，BMP 默认也是自下而上，
//   所以不需要翻转，只把 RGB 换成 BGR 即可。
// ============================================================
static bool writeBMP(const char* path, const unsigned char* rgb, int w, int h) {
  const int row_raw = w * 3;
  const int pad = (4 - (row_raw % 4)) % 4;      // 每行补齐到 4 字节
  const int row = row_raw + pad;
  const int image_size = row * h;
  const int file_size = 54 + image_size;

  unsigned char header[54];
  memset(header, 0, sizeof(header));
  header[0] = 'B'; header[1] = 'M';
  header[2] = (unsigned char)(file_size & 0xFF);
  header[3] = (unsigned char)((file_size >> 8) & 0xFF);
  header[4] = (unsigned char)((file_size >> 16) & 0xFF);
  header[5] = (unsigned char)((file_size >> 24) & 0xFF);
  header[10] = 54;                               // 像素数据偏移
  header[14] = 40;                               // BITMAPINFOHEADER 大小
  header[18] = (unsigned char)(w & 0xFF);
  header[19] = (unsigned char)((w >> 8) & 0xFF);
  header[20] = (unsigned char)((w >> 16) & 0xFF);
  header[21] = (unsigned char)((w >> 24) & 0xFF);
  header[22] = (unsigned char)(h & 0xFF);
  header[23] = (unsigned char)((h >> 8) & 0xFF);
  header[24] = (unsigned char)((h >> 16) & 0xFF);
  header[25] = (unsigned char)((h >> 24) & 0xFF);
  header[26] = 1;                                // planes
  header[28] = 24;                               // bpp
  header[34] = (unsigned char)(image_size & 0xFF);
  header[35] = (unsigned char)((image_size >> 8) & 0xFF);
  header[36] = (unsigned char)((image_size >> 16) & 0xFF);
  header[37] = (unsigned char)((image_size >> 24) & 0xFF);

  FILE* f = fopen(path, "wb");
  if (!f) return false;
  fwrite(header, 1, 54, f);

  std::vector<unsigned char> line(row, 0);
  for (int y = 0; y < h; ++y) {
    const unsigned char* src = rgb + (size_t)y * row_raw;
    for (int x = 0; x < w; ++x) {
      line[x * 3 + 0] = src[x * 3 + 2];   // B
      line[x * 3 + 1] = src[x * 3 + 1];   // G
      line[x * 3 + 2] = src[x * 3 + 0];   // R
    }
    fwrite(line.data(), 1, row, f);
  }
  fclose(f);
  return true;
}

// ============================================================
// mesh 覆盖率检查
//   link i 的球 应该覆盖 body(i+1) 的 mesh：
//     jpx[i] 在 body(i+2) 的原点，球从那里往回延伸到 body(i+1) 原点，
//     而 body(i+1) 上挂的正是「J(i+1) → J(i+2)」这段连杆的网格。
//   指标：每个 mesh 顶点到「本连杆最近球心」的距离 − 半径，
//         取最大值。> 0 表示该顶点露在球外面（漏包）。
// ============================================================
static void coverageReport(mjModel* m, mjData* d,
                           const collviz::CollisionSpheresViz& viz,
                           const gpmp2::ArmModel& am) {
  const std::size_t ns = viz.numSpheres();
  std::vector<gtsam::Point3> sc(ns);
  std::vector<double> sr(ns);
  for (std::size_t s = 0; s < ns; ++s) {
    sc[s] = viz.worldCenter(s, d);
    sr[s] = am.sphere_radius(s);
  }

  const char* bodies[6] = {"j1_link", "j2_link", "j3_link",
                           "j4_link", "j5_link", "j6_link"};

  printf("\n=== mesh coverage: link i spheres vs body(i+1) mesh ===\n");
  double worst_all = -1e9;
  for (int i = 0; i < 6; ++i) {
    const int b = mj_name2id(m, mjOBJ_BODY, bodies[i]);
    if (b < 0) continue;

    // 收集本连杆的球
    std::vector<std::size_t> mine;
    for (std::size_t s = 0; s < ns; ++s)
      if (static_cast<int>(am.sphere_link_id(s)) == i) mine.push_back(s);

    double worst = -1e9;     // 最大「露在外面」的距离
    int nvert = 0;
    // body 系 AABB（用来判断漏包的是哪一块几何）
    double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
    const double* bx = d->xpos + 3 * b;
    const double* bm = d->xmat + 9 * b;
    for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; ++g) {
      if (m->geom_type[g] != mjGEOM_MESH) continue;
      const int mid = m->geom_dataid[g];
      if (mid < 0) continue;
      const int v0 = m->mesh_vertadr[mid];
      const int nv = m->mesh_vertnum[mid];
      const double* gx = d->geom_xpos + 3 * g;
      const double* gm = d->geom_xmat + 9 * g;   // 行主序

      for (int v = 0; v < nv; ++v) {
        // 注意：mjModel::mesh_vert 是 float*（不是 mjtNum*），别写成 double
        const float* vt = m->mesh_vert + 3 * (v0 + v);
        double pw[3];
        for (int r = 0; r < 3; ++r)
          pw[r] = gx[r] + gm[r * 3 + 0] * vt[0] + gm[r * 3 + 1] * vt[1] +
                  gm[r * 3 + 2] * vt[2];

        // 世界 → body 系：pb = R_body^T (pw - p_body)
        const double dx = pw[0] - bx[0];
        const double dy = pw[1] - bx[1];
        const double dz = pw[2] - bx[2];
        const double pb[3] = {
            bm[0] * dx + bm[3] * dy + bm[6] * dz,
            bm[1] * dx + bm[4] * dy + bm[7] * dz,
            bm[2] * dx + bm[5] * dy + bm[8] * dz};
        for (int r = 0; r < 3; ++r) {
          if (pb[r] < lo[r]) lo[r] = pb[r];
          if (pb[r] > hi[r]) hi[r] = pb[r];
        }

        double best = 1e9;
        for (std::size_t s : mine) {
          const double ex = pw[0] - sc[s](0);
          const double ey = pw[1] - sc[s](1);
          const double ez = pw[2] - sc[s](2);
          const double gap = std::sqrt(ex * ex + ey * ey + ez * ez) - sr[s];
          if (gap < best) best = gap;
        }
        if (mine.empty()) best = 1e9;
        if (best > worst) worst = best;
        ++nvert;
      }
    }

    printf("  link %d  %-8s  %2zu spheres  %5d verts  worst gap = %+.4f m  %s\n",
           i, bodies[i], mine.size(), nvert, worst,
           (worst <= 1e-6) ? "OK" : "<-- uncovered");
    printf("           mesh AABB in body frame: x[%+.3f,%+.3f] y[%+.3f,%+.3f] z[%+.3f,%+.3f]\n",
           lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]);
    if (worst > worst_all) worst_all = worst;
  }
  printf("  overall worst gap = %+.4f m  (%s)\n", worst_all,
         (worst_all <= 1e-6) ? "fully covered" : "needs tuning");
}

int main(int argc, const char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);

  const std::string prefix = (argc > 1) ? argv[1] : "sphere_viz";

  // ---- GLFW：隐藏窗口，只为了拿到 OpenGL context ----
  if (!glfwInit()) {
    printf("GLFW init failed\n");
    return 1;
  }
  glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  GLFWwindow* win = glfwCreateWindow(64, 64, "offscreen", nullptr, nullptr);
  if (!win) {
    printf("GLFW window failed\n");
    return 1;
  }
  glfwMakeContextCurrent(win);

  // ---- MuJoCo ----
  char err[1000];
  const std::string xml = std::string(MUJOCO_TEST_SOURCE_DIR) + "/R1000iaBox.xml";
  mjModel* m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) {
    printf("Load failed: %s\n", err);
    return 1;
  }
  mjData* d = mj_makeData(m);

  // 关节 qpos 地址
  int qadr[6]; int n = 0;
  for (int i = 0; i < m->nu && n < 6; ++i) {
    const int jid = m->actuator_trnid[2 * i];
    if (jid < 0 || m->jnt_type[jid] != mjJNT_HINGE) continue;
    qadr[n++] = m->jnt_qposadr[jid];
  }
  if (n != 6) {
    printf("Expected 6 joints, found %d\n", n);
    return 1;
  }

  // 一个弯折构型：能同时看到大臂、小臂、腕部的球
  const double kDeg[6] = {20.0, 45.0, -40.0, 30.0, 60.0, 15.0};
  for (int i = 0; i < 6; ++i) d->qpos[qadr[i]] = kDeg[i] * M_PI / 180.0;
  mj_forward(m, d);

  // 可视化
  mjvCamera cam; mjvOption opt; mjvScene scn; mjrContext con;
  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);
  opt.flags[mjVIS_TEXTURE] = 1;
  mjv_makeScene(m, &scn, 10000);
  mjr_makeContext(m, &con, mjFONTSCALE_150);

  cam.lookat[0] = 0.7; cam.lookat[1] = 0.0; cam.lookat[2] = 1.35;
  cam.distance = 3.6; cam.azimuth = 145; cam.elevation = -18;

  // 相机位置 = lookat - distance * forward
  //   forward = (cos(el)cos(az), cos(el)sin(az), -sin(el))
  // 容器墙在 x=3.0 / y=±2.35，写死参数很容易跑到墙外只拍到一面黑墙，
  // 所以这里直接给定「机位」反算 az/el：
  //   机位 (0, -2.0, 1.6)  →  lookat (0.5, 0, 1.3)
  {
    const int base = mj_name2id(m, mjOBJ_BODY, "base_link");
    if (base >= 0)
      printf("base_link world pos = (%.3f, %.3f, %.3f)\n",
             d->xpos[3 * base + 0], d->xpos[3 * base + 1], d->xpos[3 * base + 2]);

    const double eye[3]    = {0.0, -2.0, 1.60};
    const double target[3] = {0.50, 0.0, 1.30};
    const double dx = target[0] - eye[0];
    const double dy = target[1] - eye[1];
    const double dz = target[2] - eye[2];
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

    cam.lookat[0] = target[0];
    cam.lookat[1] = target[1];
    cam.lookat[2] = target[2];
    cam.distance = dist;
    cam.azimuth = std::atan2(dy, dx) * 180.0 / M_PI;
    cam.elevation = -std::asin(dz / dist) * 180.0 / M_PI;

    printf("camera: eye=(%.2f, %.2f, %.2f) dist=%.2f az=%.1f el=%.1f\n",
           eye[0], eye[1], eye[2], cam.distance, cam.azimuth, cam.elevation);
  }

  // 碰撞球可视化
  collviz::CollisionSpheresViz viz;
  viz.init(r1000::makeArmModel(), m, qadr, 6);
  printf("spheres: %zu, ready=%d\n", viz.numSpheres(), (int)viz.ready());

  const int W = 1000, H = 800;
  mjrRect viewport = {0, 0, W, H};
  std::vector<unsigned char> rgb((size_t)W * H * 3);

  // mjr_makeContext 创建的离屏缓冲是固定小尺寸（mjMAXOFFWIDTH x mjMAXOFFHEIGHT），
  // 直接按 1000x800 渲染会只画到左下角一小块。必须先 resize。
  mjr_resizeOffscreen(W, H, &con);

  // 渲染两次：开球 / 关球
  for (int pass = 0; pass < 2; ++pass) {
    const bool show = (pass == 0);

    mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);
    viz.setVisible(show);
    const int added = viz.render(m, d, &scn, 0.38f);

    // 第一遍顺便打印球心世界坐标，便于数值核对
    if (pass == 0) {
      gpmp2::ArmModel am = r1000::makeArmModel();
      printf("  sphere centers (world):\n");
      for (std::size_t s = 0; s < viz.numSpheres(); ++s) {
        const gtsam::Point3 w = viz.worldCenter(s, d);
        printf("    [%2zu] link=%zu r=%.3f  world=(%+.3f, %+.3f, %+.3f)\n",
               s, am.sphere_link_id(s), am.sphere_radius(s), w(0), w(1), w(2));
      }
      coverageReport(m, d, viz, am);
    }

    mjr_setBuffer(mjFB_OFFSCREEN, &con);
    mjr_render(viewport, &scn, &con);
    mjr_readPixels(rgb.data(), nullptr, viewport, &con);

    const std::string path = prefix + (show ? "_spheres_on.bmp" : "_spheres_off.bmp");
    if (writeBMP(path.c_str(), rgb.data(), W, H))
      printf("  wrote %s  (spheres drawn: %d)\n", path.c_str(), added);
    else
      printf("  FAILED to write %s\n", path.c_str());
  }

  mjv_freeScene(&scn);
  mjr_freeContext(&con);
  mj_deleteData(d);
  mj_deleteModel(m);
  glfwDestroyWindow(win);
  glfwTerminate();
  return 0;
}
