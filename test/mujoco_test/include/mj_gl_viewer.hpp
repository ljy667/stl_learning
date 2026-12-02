// MuJoCo 测试程序共用的单窗口 GLFW 查看器。鼠标控制相机，
// 各调用方负责模型状态、键盘操作和重绘时机。

#pragma once

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <functional>
#include <string>
#include <utility>

namespace pickplace {

// 持有窗口、可视场景与 GPU 渲染资源。典型顺序是 open()、makeScene()，
// 每帧调用 updateScene() 和 render()，退出时显式调用 close()。
// makeScene() 借用调用方的模型。窗口回调通过 this 访问查看器，
// 因此窗口打开期间，查看器的地址和模型指针都应保持有效。
class MjGlViewer {
 public:
  // 初始化 GLFW 并创建当前线程的 OpenGL 上下文。width 和 height 使用
  // GLFW 窗口坐标单位。初始化或建窗失败时返回 false，成功后可调用 makeScene()。
  bool open(int width, int height, const char* title) {
    if (!glfwInit()) return false;
    window_ = glfwCreateWindow(width, height, title, nullptr, nullptr);
    if (!window_) {
      glfwTerminate();
      return false;
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);
    glfwShowWindow(window_);

    mjv_defaultCamera(&cam_);
    mjv_defaultOption(&opt_);
    mjv_defaultScene(&scn_);
    mjr_defaultContext(&con_);

    // GLFW 回调只收到窗口句柄，用户指针将事件路由回持有相机的实例。
    glfwSetWindowUserPointer(window_, this);
    glfwSetMouseButtonCallback(window_, &MjGlViewer::mouseButtonThunk);
    glfwSetCursorPosCallback(window_, &MjGlViewer::mouseMoveThunk);
    glfwSetScrollCallback(window_, &MjGlViewer::scrollThunk);
    return true;
  }

  // 在 open() 成功后为模型 m 分配场景和渲染资源。maxgeom 限制可视场景
  // 容纳的几何对象数，网格内部的三角形不占用这些对象名额。
  void makeScene(mjModel* m, int maxgeom = 10000) {
    model_ = m;
    opt_.flags[mjVIS_TEXTURE] = 1;
    mjv_makeScene(m, &scn_, maxgeom);
    mjr_makeContext(m, &con_, mjFONTSCALE_200);
  }

  // 读取或设置窗口的退出标志。主循环观察到该标志后负责调用 close()。
  bool shouldClose() const { return glfwWindowShouldClose(window_); }
  void requestClose() { glfwSetWindowShouldClose(window_, GLFW_TRUE); }

  // 用 m、d 中的当前位姿和相机重建这一帧的可视场景。直接修改 qpos 后，
  // 调用方应先刷新运动学。cat 选择要纳入场景的静态、动态或装饰几何对象。
  // 本帧额外绘制的标记应在该调用之后追加到 scene()。
  void updateScene(mjModel* m, mjData* d, mjtCatBit cat = mjCAT_ALL) {
    mjv_updateScene(m, d, &opt_, nullptr, &cam_, cat, &scn_);
  }

  // 把已更新的场景绘制到当前帧缓冲。返回实际使用的像素视口，
  // 供同帧 overlay() 复用，以适配高 DPI 显示和窗口尺寸变化。
  mjrRect render() {
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
    mjr_render(viewport, &scn_, &con_);
    return viewport;
  }

  // 在视口左上角叠加 text。在 render() 之后、交换缓冲之前调用。
  void overlay(const mjrRect& viewport, const std::string& text) {
    mjr_overlay(mjFONTSCALE_200, mjGRID_TOPLEFT, viewport, "", text.c_str(), &con_);
  }

  // 提交当前帧并轮询待处理事件，适合持续刷新的主循环。
  // 按需重绘的调用方可通过 window() 自行交换缓冲并等待事件。
  void swapAndPoll() {
    glfwSwapBuffers(window_);
    glfwPollEvents();
  }

  // 在已打开的窗口上安装调用方的键盘回调。窗口用户指针由鼠标回调共用。
  void setKeyCallback(GLFWkeyfun cb) { glfwSetKeyCallback(window_, cb); }

  // begin 返回 true 时，本次左键手势交给调用方。move 接收光标坐标和释放标志，
  // 坐标均为 GLFW 窗口单位。空白处按下仍沿用原有相机操作。
  void setLeftDragHandlers(std::function<bool(double, double)> begin,
                           std::function<void(double, double, bool)> move) {
    begin_drag_ = std::move(begin);
    move_drag_ = std::move(move);
  }
  const mjvOption& options() const { return opt_; }

  // 先在 OpenGL 上下文有效时释放渲染资源，再终止进程的 GLFW 会话。
  // 该清理方式适用于由这个查看器管理 GLFW 生命周期的单窗口测试程序。
  void close() {
    mjv_freeScene(&scn_);
    mjr_freeContext(&con_);
    if (window_) glfwTerminate();
    window_ = nullptr;
  }

  // camera() 的更改在下一次 updateScene() 时生效。scene() 可用于设置
  // 渲染标志或追加本帧几何。window() 返回借用的 GLFW 句柄。
  mjvCamera&  camera() { return cam_; }
  mjvScene&   scene()  { return scn_; }
  GLFWwindow* window() const { return window_; }

 private:
  // 按键状态发生变化时记录当前光标，作为本次拖动的起点。
  // 否则下一次移动可能会把两次拖动之间的距离也施加到相机上。
  static void mouseButtonThunk(GLFWwindow* w, int button, int action, int) {
    auto* self = static_cast<MjGlViewer*>(glfwGetWindowUserPointer(w));
    self->btn_left_  = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT)   == GLFW_PRESS;
    self->btn_mid_   = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    self->btn_right_ = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT)  == GLFW_PRESS;
    glfwGetCursorPos(w, &self->lastx_, &self->lasty_);
    if (button != GLFW_MOUSE_BUTTON_LEFT || !self->begin_drag_ || !self->move_drag_) return;
    if (action == GLFW_PRESS) {
      self->drag_captured_ = self->begin_drag_(self->lastx_, self->lasty_);
    } else if (action == GLFW_RELEASE && self->drag_captured_) {
      self->drag_captured_ = false;
      self->move_drag_(self->lastx_, self->lasty_, true);
    }
  }

  // 左键旋转，右键平移，中键缩放。Shift 切换旋转或平移的水平操作方式。
  static void mouseMoveThunk(GLFWwindow* w, double x, double y) {
    auto* self = static_cast<MjGlViewer*>(glfwGetWindowUserPointer(w));
    if (self->drag_captured_) {
      self->move_drag_(x, y, false);
      return;
    }
    if (!self->btn_left_ && !self->btn_mid_ && !self->btn_right_) return;
    const double dx = x - self->lastx_, dy = y - self->lasty_;
    self->lastx_ = x;
    self->lasty_ = y;
    int width, height;
    glfwGetWindowSize(w, &width, &height);
    const bool shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                       glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    mjtMouse action;
    if (self->btn_right_)     action = shift ? mjMOUSE_MOVE_H   : mjMOUSE_MOVE_V;
    else if (self->btn_left_) action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    else                      action = mjMOUSE_ZOOM;
    // GLFW 光标和窗口高度使用同一坐标单位。两个分量都除以窗口高度，
    // 将拖动距离换成 MuJoCo 相机接口使用的相对位移。
    mjv_moveCamera(self->model_, action, dx / height, dy / height, &self->cam_);
  }

  // 用滚轮的纵向增量缩放相机，符号使向上滚动对应拉近视图。
  static void scrollThunk(GLFWwindow* w, double, double yo) {
    auto* self = static_cast<MjGlViewer*>(glfwGetWindowUserPointer(w));
    if (self->drag_captured_) return;
    mjv_moveCamera(self->model_, mjMOUSE_ZOOM, 0, -0.05 * yo, &self->cam_);
  }

  GLFWwindow* window_ = nullptr;
  mjModel*    model_  = nullptr;
  mjvCamera   cam_;
  mjvOption   opt_;
  mjvScene    scn_;
  mjrContext  con_;

  bool   btn_left_ = false, btn_mid_ = false, btn_right_ = false;
  bool drag_captured_ = false;
  std::function<bool(double, double)> begin_drag_;
  std::function<void(double, double, bool)> move_drag_;
  double lastx_ = 0, lasty_ = 0;
};

}  // namespace pickplace
