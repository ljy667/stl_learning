# GTSAM 下的 PnP / Camera Resectioning 笔记与可运行代码

> 这个文件夹是「多视图几何 → SfM」这条学习线的**落地实验场**。
> 前面几节讲的是公式（本质矩阵、八点法、PnP、三角化、BA），
> 这里用 GTSAM 把它们**跑起来**，并量化验证几个结论。

---

## 0. 一句话定位

**PnP（Perspective-n-Point）= 已知一堆三维点和它们在照片上的像素，反求相机位姿。**

在 SfM 管线里，PnP 是「把新图接进已有重建」的唯一入口：

```
两视图 → 本质矩阵 E → 分解 → (R, T) → 三角化 → 3D 点
                                                  │
                                            新图进来
                                                  │
                            3D点 + 新图像素 = 3D-2D 对应
                                                  │
                                                 PnP   ← 本文件夹的主题
                                                  │
                                            新相机位姿
                                                  │
                                          三角化更多点 → 循环 → BA
```

---

## 1. 目录结构

```
sfm_resectioning/
├── CMakeLists.txt          # 独立 CMake 工程（不影响上级 gtsam_test 的构建）
├── README.md               # 本文件（笔记 + 运行说明）
├── include/
│   └── pnp_factors.h       # 共享的自定义因子（只优化位姿的投影因子）
├── src/
│   ├── 01_resectioning_basic.cpp   # 官网例子 1:1 复刻（自定义因子）
│   ├── 02_noise_sensitivity.cpp    # 蒙特卡洛实验：噪声如何影响精度
│   ├── 03_pnp_dlt_vs_gtsam.cpp     # 闭式 DLT  vs  迭代 LM
│   └── 04_two_view_ba.cpp          # 两视图三角化 + Bundle Adjustment
├── build/                  # CMake 构建目录（可删）
└── bin/                    # 可执行文件输出
```

四个 demo 是**递进**关系，建议按顺序读代码、按顺序跑。

---

## 2. 编译与运行

### 2.1 环境要求

| 项 | 本机实际值 |
|---|---|
| GTSAM | 4.3.0（源码编译，位于 `D:/2026/robotcontrolAlgorithm/stl_learning/src/extend/gtsam/build-mingw`） |
| 编译器 | MinGW-w64 g++ 15.2.0 |
| CMake | 4.2.1 |
| C++ 标准 | C++17（GTSAM 4.3 要求） |

> 如果 GTSAM 路径不同，改 `CMakeLists.txt` 第 16 行的 `GTSAM_BUILD_DIR` 即可。

### 2.2 编译

```bash
cd sfm_resectioning
mkdir build && cd build
cmake -G "MinGW Makefiles" ..
cmake --build . -j 4
```

`CMakeLists.txt` 用 `file(GLOB ... src/*.cpp)` 自动把每个 `.cpp` 编成一个独立可执行文件，
所以**新增 demo 只需丢一个 .cpp 进 src/，重新 `cmake ..` 即可**，不用改 CMakeLists。

### 2.3 运行

```bash
# 在 sfm_resectioning/ 目录下
./bin/01_resectioning_basic.exe
./bin/02_noise_sensitivity.exe
./bin/03_pnp_dlt_vs_gtsam.exe
./bin/04_two_view_ba.exe
```

> **关于中文输出**：控制台输出刻意用英文。原因是 Windows 控制台默认 GBK 编码，
> 中文字符串在 MinGW 下容易乱码；而源码里的**注释**全是中文，阅读不受影响。
> GTSAM 自身的 `print()` 也是英文，混排时更统一。

---

## 3. 笔记正文

### 3.1 PnP 的问题定义

| | 内容 |
|---|---|
| **已知** | ① N 个三维点在世界系的坐标 $X_i$ ② 它们在照片上的像素 $x_i$ ③ 内参 $K$ |
| **未知** | 相机位姿 $(R, T)$，6 个自由度 |
| **目标** | 求 $(R, T)$ |

和两视图求本质矩阵的关键差别：

```
两视图：2D + 2D  →  相对位姿，尺度不可观测
PnP  ：3D + 2D  →  绝对位姿，尺度已知（因为三维点自带尺度）
```

### 3.2 自由度计数：为什么 3 个点就够

$$R \in SO(3) \;(3) \;+\; T \in \mathbb{R}^3 \;(3) \;=\; 6 \text{ 个未知数}$$

每个 3D-2D 对应提供 **2 个**独立方程（像素的 u、v；齐次坐标的第三位不是独立信息）：

$$2N \geq 6 \;\Longrightarrow\; N \geq 3$$

**但 3 个点必须非共线。** 三点共线时，绕这条直线的旋转不可观测 → 解不唯一。

> 代码对应：`01_resectioning_basic.cpp` 打印了「4 factors → 8 equations for 6 unknowns」。

### 3.3 核心方程

$$\lambda_i \mathbf{x}_i = K\,[R\;T]\begin{bmatrix}X_i\\1\end{bmatrix}$$

用 $K^{-1}$ 归一化（内参已知，先消掉它）：

$$\lambda_i \hat{\mathbf{x}}_i = M\tilde{X}_i, \qquad M = [R\;T]$$

这就是所有 PnP 解法的出发点。区别只在于**怎么解这个方程**：

| 路线 | 做法 | 最少点数 | 特点 |
|---|---|---|---|
| **DLT** | 叉乘消 λ，变成线性方程组，SVD | 6 | 最简单，有代数偏差 |
| **P3P** | 余弦定理 → 四次方程 | 3 | 点数少，但有 4 个解 |
| **EPnP** | 用 4 个虚拟控制点表示 | 4 | 工业界主流 |
| **迭代法** | 最小化重投影误差（LM/GN） | 3 | 精度最高，需初值 |

**真实管线 = 闭式解法给初值 + 迭代法精化**，这就是 demo 03 验证的事。

### 3.4 因子图视角（本笔记的核心）

传统教材讲 PnP 是「解方程」。GTSAM 讲 PnP 是「**搭一张图，然后优化**」。

#### 三个概念

| 概念 | 含义 | 在 PnP 里 |
|---|---|---|
| **变量（Variable）** | 待求的未知量 | 相机位姿 `Pose3` |
| **因子（Factor）** | 一条约束 | 一个 3D-2D 观测 |
| **残差（Residual）** | 当前猜测违反约束的程度 | **重投影误差** |

#### 一个投影因子的解剖

```cpp
Vector evaluateError(const Pose3& pose, Matrix* H) const override {
  PinholeCameraCal3_S2 camera(pose, calib_);
  Point2 predicted = camera.project2(worldPoint_, Dcamera, nullptr);
  *H = Dcamera.leftCols(6);          // 2x6 雅可比
  return predicted - measured_;      // 2 维残差
}
```

**就这三行。** 整个 PnP 的因子化就这么多：

- `predicted - measured_` = 重投影误差 $x_i - \pi(R, T, X_i)$
- `H` = $\partial \pi / \partial (R,T)$，2×6

> ⚠️ **一个实践细节**：`PinholeCamera::project2` 给出的雅可比是 **2×11**
> （前 6 列对位姿、后 5 列对内参 fx,fy,s,cx,cy）。
> 我们的因子只把位姿当变量，所以必须取 `leftCols(6)`。

#### 优化在做什么

$$ \min_{\{R,T\}} \sum_i \rho\left(\left\| \mathbf{x}_i - \pi(R,T,X_i) \right\|^2\right) $$

LM 迭代求解。每一轮：

1. 用当前位姿投影所有点 → 算残差
2. 用雅可比线性化 → 构造正规方程 $(J^TJ + \lambda I)\Delta = -J^Tr$
3. 解出增量 $\Delta$，更新位姿（在 SE(3) 流形上）
4. 残差没降就加大阻尼 λ，降了就减小

### 3.5 闭式解法：DLT 的推导

demo 03 里手写了 DLT，这里补上公式（对应代码里的注释）。

**第 1 步：叉乘消掉 λ**

$$\lambda \hat{u} = \mathbf{m}_1^T\tilde{X}, \quad \lambda \hat{v} = \mathbf{m}_2^T\tilde{X}, \quad \lambda = \mathbf{m}_3^T\tilde{X}$$

第三式代回前两式：

$$\mathbf{m}_1^T\tilde{X} - \hat{u}\,\mathbf{m}_3^T\tilde{X} = 0, \qquad \mathbf{m}_2^T\tilde{X} - \hat{v}\,\mathbf{m}_3^T\tilde{X} = 0$$

**第 2 步：堆成矩阵**（每对点 2 行，共 12 列）

$$
\begin{bmatrix}
X & Y & Z & 1 & 0&0&0&0 & -\hat{u}X & -\hat{u}Y & -\hat{u}Z & -\hat{u}\\
0&0&0&0 & X & Y & Z & 1 & -\hat{v}X & -\hat{v}Y & -\hat{v}Z & -\hat{v}
\end{bmatrix}
\begin{bmatrix}\mathbf{m}_1\\\mathbf{m}_2\\\mathbf{m}_3\end{bmatrix} = 0
$$

**第 3 步：SVD**。M 有 12 个元素但差一个尺度 → 11 个自由度 → $2N \geq 11$ → **N ≥ 6**。
解 = D 的最小右奇异向量。

**第 4 步：从 M 拆 R、T**。这一步有个坑，见 3.6。

### 3.6 ⚠️ 坐标系约定（最容易踩的坑）

**GTSAM 的 `Pose3` 表示「相机 → 世界」的变换**，所以投影用的是**逆变换**：

$$\text{相机坐标} = R^\top (X_w - T)$$

于是投影矩阵是：

$$P = K\left[R^\top \;\middle|\; -R^\top T\right]$$

**不是**教科书里常见的 $K[R|T]$。

这意味着 DLT 解出来的 M 实际是：

$$M = s\left[R^\top \;\middle|\; -R^\top T\right]$$

拆分时必须：

```cpp
Eigen::Matrix3d Rt = A / s;          // ≈ R^T（世界→相机）
Eigen::Matrix3d R  = Rt.transpose(); // 转回「相机→世界」，Pose3 要这个
Eigen::Vector3d t  = -R * M.col(3) / s;
```

> **我在写这个 demo 时就在这里翻车了**：第一版按 $[R|t]$ 写，
> 零噪声下 DLT 的误差是 **3.7 米 / 33 度**（完全错）。
> 修正约定后降到 **0.037 米 / 0.35 度**。
>
> 诊断方法：把真值 $m$ 代进去算 $\|D m\|$。
> 如果它不是 0，说明方程本身写错了（而不是数值问题）。

**同样的坑也适用于三角化**：`P = K[R^\top | -R^\top T]`，代码里 `04_two_view_ba.cpp` 的
`triangulate()` 有明确注释。

### 3.7 统一视角：三个任务，同一张图

这是因子图框架最漂亮的地方：

| 任务 | 自由变量（要优化） | 固定常量 |
|---|---|---|
| **Resectioning / PnP** | 相机位姿 | 3D 点 |
| **Triangulation** | 3D 点 | 相机位姿 |
| **Bundle Adjustment** | 位姿 + 3D 点 | 无 |

**在 GTSAM 里，「固定某个变量」的标准做法不是删掉它，而是给它加一个极紧的先验因子**（σ → 0）。
变量还在图里，但被死死按住不动。

```cpp
// 钉住相机 1 作为基准（否则整个重建可以整体平移/旋转，解不唯一）
graph.add(PriorFactor<Pose3>(X(1), Pose3(),
                             noiseModel::Isotropic::Sigma(6, 1e-6)));
```

> **Gauge freedom（规范自由度）**：如果所有位姿和点都自由，重建可以整体平移/旋转/缩放
> 而不改变任何观测 → Hessian 奇异 → 优化不收敛。必须钉一个基准。
> 代码里 `04_two_view_ba.cpp` 用紧先验固定 `X(1)`。

### 3.8 从 PnP 走向完整 SfM

```
[两视图]
 特征匹配 → 本质矩阵 E → SVD 分解 → (R,T) → 三角化 → 初始 3D 点

[增量]
 循环：新图 → 匹配到已知 3D 点（3D-2D 对应）→ PnP → 新位姿
             → 与所有老图配对三角化 → 点云变密

[全局]
 Bundle Adjustment：同时优化所有位姿 + 所有点
```

**PnP 的位置**：它是「增量」阶段的入口。没有 PnP，你只有两台相机的重建。

---

## 4. 四个 demo 的实验结论

### demo 01 — 官网例子复刻

| 项 | 结果 |
|---|---|
| 输入 | 4 个 3D 点 + 4 个像素，无噪声 |
| 初值 | t = (0, 0, 1)（故意给错 1 米） |
| 输出 | t = (0, 0, 2)，R = diag(1,-1,-1) |
| 平移误差 | 4.7e-10 m |
| 图误差 | 400 → 2.2e-17 |

**学到什么**：一个因子的 `evaluateError()` 返回重投影误差，`H` 是雅可比，LM 把总误差压到 0。

### demo 02 — 噪声敏感性（蒙特卡洛）

20 个点，30 次试验取平均：

| sigma (px) | 平移误差 (m) | 旋转误差 (°) | 重投影 RMS (px) |
|---|---|---|---|
| 0.0 | 0.0000 | 0.0000 | 0.0000 |
| 0.5 | 0.0032 | 0.0522 | 0.2469 |
| 1.0 | 0.0085 | 0.1383 | 0.5452 |
| 2.0 | 0.0140 | 0.2210 | 0.9428 |
| 4.0 | 0.0298 | 0.5455 | 2.1203 |

**学到什么**：
- 误差随噪声**近似线性**增长（最小二乘的经典性质）
- 即使 4 像素噪声，平移误差也只有 3 cm → PnP 很稳
- 经验公式：$\text{平移误差} \approx \dfrac{\sigma \cdot Z}{f \cdot \sqrt{N}}$（Z 平均深度，f 焦距）

### demo 03 — 闭式 DLT vs 迭代 LM

12 个点，1.0 px 噪声：

| 方法 | 平移误差 | 旋转误差 | 重投影 RMS |
|---|---|---|---|
| A. 纯 DLT | 0.0366 m | 0.3527° | **3.23 px** |
| B. DLT + LM | **0.0224 m** | 0.3675° | **1.06 px** |

**学到什么**：
- DLT 最小化的是**代数误差** $\|Dm\|$，不是我们关心的几何误差
- LM 最小化**重投影误差**，RMS 从 3.23 px 降到 1.06 px
- 旋转误差可能**略微**变差 —— 因为目标函数是像素误差，不是旋转误差。这点要诚实
- 所以真实管线：`DLT/P3P 给初值 → LM 精化`

### demo 04 — 两视图三角化 + BA

40 个点，0.5 px 噪声，人为给位姿和点加扰动：

| 指标 | BA 前 | BA 后 |
|---|---|---|
| 相机 2 平移误差 | 0.1414 m | **0.0566 m** |
| 相机 2 旋转误差 | 3.098° | **0.482°** |
| 点云 RMS | 0.2520 m | **0.0753 m** |

**学到什么**：
- BA **同时**改善位姿和点云，因为它让所有重投影误差一起缩小
- 这比「交替做 PnP 和三角化」更强 —— 后者是分步最优，不是全局最优
- 三角化对位姿误差**极其敏感**：视差角小的时候，位姿差一点，点就差很多

---

## 5. 常见坑清单

| # | 坑 | 正确做法 |
|---|---|---|
| 1 | 忘记 GTSAM 是「相机→世界」 | 投影矩阵用 $K[R^\top \| -R^\top T]$ |
| 2 | `project2` 的雅可比是 2×11 | 取 `leftCols(6)` 只保留位姿部分 |
| 3 | 没有初值就调 LM | LM 是局部优化，必须先给闭式解或粗估 |
| 4 | 忘记固定 gauge | 加 `PriorFactor` 钉住一个相机 |
| 5 | `normal_distribution` 用 sigma=0 | 会 assert 失败，需单独处理无噪分支 |
| 6 | 三角化用错位姿 | 位姿误差会被放大到点上（小视差时尤甚） |
| 7 | 以为 BA 一定让 3D 误差变小 | BA 最小化的是**重投影**误差，3D 误差只是间接改善 |

---

## 6. 建议的学习路径

1. **读 `01`，跑起来** —— 先建立「因子图 + 重投影误差 + 雅可比」的直觉
2. **读 `02`，看表格** —— 理解精度和噪声的定量关系
3. **读 `03`，对照 README 3.5** —— 把闭式公式和代码对上
4. **读 `04`，对照 README 3.7** —— 理解「同一张图，固定谁不同」
5. **动手改**：把 `04` 的点数改成 200，看 BA 耗时变化；或去掉 `PriorFactor`，观察不收敛

### 进一步扩展

- 把 `01` 的 4 个点换成 `P3P`（3 点），验证 4 解歧义
- 用 `ISAM2` 替换 `LevenbergMarquardtOptimizer`，体验增量式优化
- 加第三个相机，用 `GenericProjectionFactor` 做真正的三视图 BA
- 接真实数据：用 OpenCV 提 SIFT 特征 + 匹配，喂给这里的图

---

## 7. 参考资料

- GTSAM 官方教程：<https://borglab.github.io/gtsam/cameraresectioning/>
- GTSAM 源码：`D:/2026/robotcontrolAlgorithm/stl_learning/src/extend/gtsam`
- openMVG 的 PnP 实现（6 点线性）：`src/openMVG/multiview/solver_resection_kernel.hpp`
  —— 对应本笔记 3.5 的 DLT，`MINIMUM_SAMPLES = 6`
