/**
 *  @file  sdf_field.hpp
 *  @brief 有符号距离场：3D 体素网格 + 三线性插值 + 梯度
 * 
 *
 *  ── 和上游 gpmp2::SignedDistanceField 的差异 ─────────────────────────
 *  上游用 `vector<Matrix>` 按 z 分层存（为了 matlab 接口），每层一个 Matrix。
 *  这里改成**连续的一维 vector<double>**，索引 (iz, iy, ix) 直接算出来：
 *
 *      idx = (iz * ny + iy) * nx + ix
 *
 *  好处：缓存友好、查询代码短、构建时可以顺序写。语义完全一致。
 *
 *  ── 为什么需要梯度 ──────────────────────────────────────────────────
 *  避障因子的雅可比是
 *
 *      J = −∇d(p)ᵀ · (∂p/∂q)
 *
 *  ∇d 指向「距离增加最快的方向」，也就是**远离障碍物的方向**。负号让它
 *  变成「撞上去的方向」，优化器沿 −J 走就是在减小残差（远离障碍物）。
 *  所以梯度必须准确，不能用粗糙近似 —— 测试里会和数值差分逐点对比。
 *
 *  ── 越界语义 ────────────────────────────────────────────────────────
 *  上游越界抛 SDFQueryOutOfRange，hinge 里 catch 之后返回 0 —— 等价于
 *  「不知道距离 = 没有碰撞代价」。如果 bbox 画小了，机械臂跑出场外就
 *  完全不受约束，这是隐患。
 *
 *  这里 query() 返回 false 表示越界（调用方自己决定怎么处理），
 *  queryOrFar() 返回一个保守的大正值 —— 语义是「很远、很安全」，
 *  但同时可以通过返回值判断「这次查询其实越界了」，便于统计报警。
 * 
 * 
 * //一个查询点落在格子内部时，怎么由周围格点还原出距离。
 **/

#pragma once

#include <gtsam/geometry/Point3.h>
#include <gtsam/base/Vector.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace coll {

class SdfField {
  
 public:
  SdfField() = default;

  SdfField(const gtsam::Point3& origin, double cell, int nx, int ny, int nz)
      : origin_(origin), cell_(cell), nx_(nx), ny_(ny), nz_(nz),
        data_(static_cast<std::size_t>(nx) * ny * nz, 10.0) {}

  bool valid() const { return nx_ >= 2 && ny_ >= 2 && nz_ >= 2 && cell_ > 0.0; }

  /**
   * 查询有符号距离。
   *
   * @param p     世界坐标
   * @param dist  输出：距离（外正内负）
   * @param grad  输出：∇d（米/米），可选
   * @return false 表示越界（此时 dist/grad 不被写入）
   */
  bool query(const gtsam::Point3& p, double* dist,
             gtsam::Vector3* grad = nullptr) const {
    if (!valid()) return false;

    const double fx = (p.x() - origin_.x()) / cell_;
    const double fy = (p.y() - origin_.y()) / cell_;
    const double fz = (p.z() - origin_.z()) / cell_;

    if (fx < 0.0 || fy < 0.0 || fz < 0.0) return false;
    if (fx > nx_ - 1.0 || fy > ny_ - 1.0 || fz > nz_ - 1.0) return false;
                                          
    int ix = static_cast<int>(std::floor(fx));
    int iy = static_cast<int>(std::floor(fy));
    int iz = static_cast<int>(std::floor(fz));
    if (ix > nx_ - 2) ix = nx_ - 2;
    if (iy > ny_ - 2) iy = ny_ - 2;
    if (iz > nz_ - 2) iz = nz_ - 2;

    const double tx = fx - ix;
    const double ty = fy - iy;
    const double tz = fz - iz;

    const double c000 = at(ix,     iy,     iz);
    const double c100 = at(ix + 1, iy,     iz);
    const double c010 = at(ix,     iy + 1, iz);
    const double c110 = at(ix + 1, iy + 1, iz);
    const double c001 = at(ix,     iy,     iz + 1);
    const double c101 = at(ix + 1, iy,     iz + 1);
    const double c011 = at(ix,     iy + 1, iz + 1);
    const double c111 = at(ix + 1, iy + 1, iz + 1);

    const double ux = 1.0 - tx, uy = 1.0 - ty, uz = 1.0 - tz;

    if (dist) {
      *dist = ux * uy * uz * c000 + tx * uy * uz * c100 +
              ux * ty * uz * c010 + tx * ty * uz * c110 +
              ux * uy * tz * c001 + tx * uy * tz * c101 +
              ux * ty * tz * c011 + tx * ty * tz * c111;
    }

    if (grad) {
      // 三线性插值对 tx/ty/tz 的偏导，再除以 cell 换成「每米」。
      //
      // 展开式（ux = 1-tx 等）：
      //   f = ux·uy·uz·c000 + tx·uy·uz·c100 + ux·ty·uz·c010 + tx·ty·uz·c110
      //     + ux·uy·tz·c001 + tx·uy·tz·c101 + ux·ty·tz·c011 + tx·ty·tz·c111
      //
      // 对 tx 求导时 dux/dtx = -1，所以「含 ux 的项取负、含 tx 的项取正」；
      // 对 ty / tz 同理。**每个变量各自的符号模式不同，不能照抄**。
      const double gx = -(uy * uz) * c000 + (uy * uz) * c100
                        -(ty * uz) * c010 + (ty * uz) * c110
                        -(uy * tz) * c001 + (uy * tz) * c101
                        -(ty * tz) * c011 + (ty * tz) * c111;
      const double gy = -(ux * uz) * c000 - (tx * uz) * c100
                        +(ux * uz) * c010 + (tx * uz) * c110
                        -(ux * tz) * c001 - (tx * tz) * c101
                        +(ux * tz) * c011 + (tx * tz) * c111;
      const double gz = -(ux * uy) * c000 - (tx * uy) * c100
                        -(ux * ty) * c010 - (tx * ty) * c110
                        +(ux * uy) * c001 + (tx * uy) * c101
                        +(ux * ty) * c011 + (tx * ty) * c111;
      (*grad) << gx / cell_, gy / cell_, gz / cell_;
    }
    return true;
  }

  /**
   * 越界时返回 far（默认 10 m，语义「很远很安全」）。
   * 需要区分「真的远」和「越界」时用 query() 的返回值。
   */
  double queryOrFar(const gtsam::Point3& p, gtsam::Vector3* grad = nullptr,
                    double far = 10.0) const {
    double d = far;
    if (!query(p, &d, grad)) {
      if (grad) grad->setZero();
      return far;
    }
    return d;
  }

  // ---- 访问 ----
  double& at(int ix, int iy, int iz) { return data_[idx(ix, iy, iz)]; }
  double  at(int ix, int iy, int iz) const { return data_[idx(ix, iy, iz)]; }

  const gtsam::Point3& origin() const { return origin_; }
  double cellSize() const { return cell_; }
  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int nz() const { return nz_; }
  std::size_t size() const { return data_.size(); }

  gtsam::Point3 cellCenter(int ix, int iy, int iz) const {
    return gtsam::Point3(origin_.x() + ix * cell_,
                         origin_.y() + iy * cell_,
                         origin_.z() + iz * cell_);
  }

  gtsam::Point3 maxCorner() const {
    return gtsam::Point3(origin_.x() + (nx_ - 1) * cell_,
                         origin_.y() + (ny_ - 1) * cell_,
                         origin_.z() + (nz_ - 1) * cell_);
  }

 private:
    /*  一个 z 层有 nx_ * ny_ 个格点，所以跳过前面 iz 层：`iz * ny_ * nx_`
        当前层里，一个 y 行有 nx_ 个格点，所以跳过前面 iy 行：`iy * nx_`
        最后在当前行里走到 ix  
        (iz * ny_ + iy) * nx_ + ix
    */
  std::size_t idx(int ix, int iy, int iz) const {
    return (static_cast<std::size_t>(iz) * static_cast<std::size_t>(ny_) +
            static_cast<std::size_t>(iy)) *
               static_cast<std::size_t>(nx_) +
           static_cast<std::size_t>(ix);
  }

  gtsam::Point3 origin_{0, 0, 0};
  double cell_ = 0.05;
  int nx_ = 0, ny_ = 0, nz_ = 0;
  std::vector<double> data_;
};

}  // namespace coll
