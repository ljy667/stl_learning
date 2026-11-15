/**
 *  @file  OptionalRef.h
 *  @brief 「可选输出引用」轻量封装，替代上游 gpmp2 的 boost::optional<T&>
 *
 *  ── 为什么需要这个类型 ────────────────────────────────────────────────
 *  上游 gpmp2 的 FK / sphereCenters 接口长这样（boost 时代）：
 *
 *      void forwardKinematics(..., boost::optional<std::vector<Matrix>&> J = boost::none) const;
 *
 *  boost::optional<T&> 能直接从裸引用 T& 隐式构造，所以调用点可以写得很自然：
 *
 *      arm.forwardKinematics(q, none, jpx, none, J_jpx_jp);   // 直接传 vector 引用
 *      arm.forwardKinematics(q, none, jpx, none);             // 不传，表示「不需要雅可比」
 *
 *  但本机 GTSAM 是 GTSAM_USE_BOOST_FEATURES=OFF 编译的，没有 Boost。gtsam_test
 *  里用 std::optional<std::reference_wrapper<T>> 顶替，语义是对的，但**调用点必须
 *  显式包一层 std::ref()**：
 *
 *      arm.forwardKinematics(q, std::nullopt, jpx, std::nullopt, std::ref(J_jpx_jp));
 *
 *  这会带来一个很实际的麻烦：移植 obstacle/ 那一层时，上游代码里所有
 *
 *      robot_.sphereCenters(conf, sph_centers, J_px_jp);
 *
 *  都得逐行改成 std::ref(...)，而且一旦漏改就是编译错误（还算幸运）。更糟的是
 *  forwardKinematics 的第 6/7 个参数类型完全相同、只差语义 —— 手改时极易错位，
 *  编译期却查不出来，运行期静默算错。
 *
 *  ── 这个类的做法 ──────────────────────────────────────────────────
 *  同时接受 T& 和 std::reference_wrapper<T>，于是**两种写法都能编过**：
 *
 *      OptionalRef<std::vector<Matrix>> J;      // 空，等价于 boost::none
 *      OptionalRef<std::vector<Matrix>> J = vec;      // 裸引用
 *      OptionalRef<std::vector<Matrix>> J = std::ref(vec);  // reference_wrapper
 *
 *  使用方式与 std::optional 的指针语义一致：
 *
 *      if (J)  J->resize(n);        // 判空 + 解引用
 *      if (!J) ...                  // 取反
 *
 *  ── 与 std::optional 的差异（故意为之）────────────────────────────────
 *  1) 不做拷贝语义的 ownership —— 它只存指针，从不持有对象；
 *  2) operator bool 是 explicit，与 std::optional 一致（if (J) 可用，J == true 不可用）；
 *  3) 提供 get()，方便沿用上游 RobotModel 里的 `J.get()[i]` 写法。
 **/

#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <type_traits>

namespace gpmp2 {

/**
 * 可选引用。T 可以是 const 类型（如 OptionalRef<const gtsam::Vector>），
 * 此时只能读，不能写。
 */
template <class T>
class OptionalRef {
 private:
  T* ptr_ = nullptr;

 public:
  using value_type = T;

  // ---- 构造：默认空 ----
  OptionalRef() noexcept = default;
  OptionalRef(std::nullptr_t) noexcept {}
  OptionalRef(std::nullopt_t) noexcept {}

  // ---- 构造：从裸引用（这就是让上游调用点零改动的关键）----
  OptionalRef(T& ref) noexcept : ptr_(&ref) {}

  // ---- 构造：从 std::ref / std::cref 的结果 ----
  OptionalRef(std::reference_wrapper<T> wrapper) noexcept : ptr_(&wrapper.get()) {}

  // 允许 OptionalRef<const U> 从 OptionalRef<U> 构造（加 const，不加非 const）
  template <class U, class = std::enable_if_t<std::is_convertible_v<U*, T*>>>
  OptionalRef(const OptionalRef<U>& other) noexcept : ptr_(other.operator->()) {}

  // ---- 赋值 ----
  OptionalRef& operator=(std::nullptr_t) noexcept {
    ptr_ = nullptr;
    return *this;
  }
  OptionalRef& operator=(T& ref) noexcept {
    ptr_ = &ref;
    return *this;
  }
  OptionalRef& operator=(std::reference_wrapper<T> wrapper) noexcept {
    ptr_ = &wrapper.get();
    return *this;
  }

  // ---- 观测 ----
  explicit operator bool() const noexcept { return ptr_ != nullptr; }
  bool has_value() const noexcept { return ptr_ != nullptr; }
  bool empty() const noexcept { return ptr_ == nullptr; }

  T& operator*() const noexcept { return *ptr_; }
  T* operator->() const noexcept { return ptr_; }

  /// 上游 RobotModel 里有 J.get()[i] 的写法，保留 get() 让移植代码更贴近原样
  T& get() const noexcept { return *ptr_; }

  /// 取裸指针（需要显式判空后使用）
  T* get_ptr() const noexcept { return ptr_; }

  void reset() noexcept { ptr_ = nullptr; }
};

/// 只读版本别名，让 OptionalRef<const V> 的意图在调用点更清楚
template <class T>
using OptionalConstRef = OptionalRef<const T>;

}  // namespace gpmp2
