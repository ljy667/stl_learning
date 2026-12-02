可以。我们就把你项目里的 `gptraj::solveIK()` 当作学习入口，按 **“问题怎么建模 → 数据怎么存 → 因子怎么计算误差 → 优化器怎么修改关节角”** 四层拆开讲，并对应本机 GTSAM 源码。

先明确：这个函数没有调用一个现成的“逆运动学黑盒”，而是把“让末端到达目标”写成一个小型优化问题，再交给 GTSAM 求解。本次只阅读和讲解，不修改代码。

## 第一层：先弄清楚“求什么”，再看函数

`solveIK()` 位于 `test/mujoco_test/include/gp_traj_planner.hpp:217–254`。

假设你告诉机械臂：**“末端到这里，并转成这个朝向。”** 我们不知道六个关节分别应该转多少，因此把它们写成未知向量：

\[
q=[q_1,q_2,q_3,q_4,q_5,q_6]^T
\]

函数收到三个主要输入：


| 输入        | 白话含义                             | 是否参与优化             |
| ----------- | ------------------------------------ | ------------------------ |
| `arm_model` | 机械臂的几何说明书，提供 FK 和雅可比 | 不优化                   |
| `goal_pose` | 末端的目标位置、目标朝向             | 不优化                   |
| `q_seed`    | 从哪组关节角开始尝试                 | 是常量；用于初始化和先验 |
| 图里的`q`   | 正在尝试的六个关节角                 | **唯一被修改的变量**     |

**“一个变量”不是“只有一个关节”。** 图中只有一个变量节点，但这个节点存着一个六维向量。

### 为什么还要给 `q_seed`？

它在代码中扮演两个不同角色：

```cpp
init.insert(k, Vector(q_seed));            // 起步时，先试这组角度
graph.add(PriorFactor<Vector>(k, q_seed, ...)); // 后续别偏离这组角度太多
```

- **作为初值**：相当于“先把车停在这里，开始找路”。
- **作为先验**：相当于“找路的时候，尽量不要离这里太远”。

只放初值，优化过程中仍可以跑得很远；加入先验，跑远就会增加代价。

> 更正源码中的一处解释：六关节求完整六维位姿任务，通常不是冗余任务，但仍可能多解或接近奇异位形。这个先验主要是**偏好靠近种子、改善局部求解稳定性**，并不保证找到全局最近的 IK 解。

图里的两个方框，就是“末端尽量到位”和“关节尽量少改”这两条评分规则。


## 第二层：GTSAM 为什么把 `graph` 和 `Values` 分开？

可以把它们理解成**评分规则表**和**当前答案表**：

```cpp
const Key k = Symbol('q', 0);
NonlinearFactorGraph graph;
Values init;
init.insert(k, Vector(q_seed));
```

### 1. `Key` / `Symbol`：变量的身份证

`Symbol('q', 0)` 显示起来像 `q0`，实际转换成一个 `uint64_t` 整数：高位编码字符，低位编码编号。

**它不是关节角，不是指针，也不表示变量类型。** 两个因子都保存同一个 `k`，于是知道自己应该读取同一组关节角。

### 2. `Values`：`身份证 → 当前数值`

本机 `nonlinear/Values.h:74–79` 的真实容器是：

```cpp
std::map<Key, std::unique_ptr<Value>>  // 省略比较器、分配器
```

为什么不直接用 `map<Key, Vector>`？因为 GTSAM 还要存 `Pose3`、`Rot3`、点、偏置等不同类型。

它用了 **`Value` 基类 + `GenericValue<T>` 包装**：

```text
q0 → GenericValue<Vector> → 真正的六维关节角
其他 Key → GenericValue<Pose3> → 真正的位置与旋转
```

这叫**类型擦除**：外层容器统一看到 `Value`，里面仍保留真正的类型。`at<Vector>(k)` 会检查类型再取出向量；写错类型会报错，并不是任意强制转换。

### 3. `NonlinearFactorGraph`：存因子对象，不存关节角

它继承 `FactorGraph<NonlinearFactor>`，底层是类似下面的容器：

```cpp
std::vector<std::shared_ptr<NonlinearFactor>>
```

两个元素分别指向两个具体因子。因子记住 `k`、目标、噪声模型，以及误差计算方法。

**重要：`graph.add(...)` 不会立刻解 IK。** 它只是登记规则；`init.insert(...)` 只是登记初始答案。直到 `optimizer.optimize()`，两者才一起参与求解。

这里还涉及两种指针：

- `unique_ptr<Value>`：这份 `Values` 拥有自己的变量对象。
- `shared_ptr<NonlinearFactor>`：多个图对象可以共享因子，自动管理寿命。

但位姿因子内部的 `const Robot& robot_` 是普通引用，**不会延长机器人模型的寿命**；模型需要在优化期间一直有效。

## 第三层：因子到底怎样给关节角“打分”？

### 1. 关节先验：偏离种子多少？

\[
e_{\rm prior}(q)=q-q_{\rm seed}
\]

这是一个六维向量，不是一个数字。比如只有 J1 比种子多转 `0.1 rad`，它的误差就是：

```text
[0.1, 0, 0, 0, 0, 0]
```

对应 `PriorFactor<Vector>`。本机这版实现放在它的基类 `ExtendedPriorFactor.h:147–158`；对向量来说，残差就是上式，雅可比为单位阵 \(I\)。

### 2. 末端因子：这组关节角，让末端偏了多少？

先做正运动学：

\[
T(q)=FK(q)
\]

`Pose3` 表示**旋转 + 平移**，可理解为齐次变换 \(\begin{bmatrix}R&p\\0&1\end{bmatrix}\)，不是直接把 XYZ 和欧拉角拼起来的六维向量。

再算目标到实际的相对变换：

\[
e_{\rm goal}(q)=\operatorname{Log}\!\left(T_{\rm goal}^{-1}T(q)\right)
\]

这里的 `Log` 是**位姿的对数映射**，不是前面讲高斯概率时的“取负对数”。它把相对位姿转成六维误差，顺序为**旋转三维、平移相关三维**；平移部分一般不直接等于世界坐标下的 XYZ 差。

先不用深入李群：记住 **“位姿不能随便相减，所以用相对变换再取 Log；完全到位时误差为零。”**

对应你的因子 `GaussianPriorWorkspacePose.h:114–122`：

```cpp
robot_.fk_model().forwardKinematics(pose, nullptr, joint_pos, nullptr, J_jpx_jp);
Vector error = des_pose_.logmap(joint_pos[joint_], nullptr, H_ep);
*H1 = H_ep * J_jpx_jp[joint_];
return error;
```

这三步分别是：**FK → 位姿误差 → 对关节角的雅可比**。

### 3. 六维误差，为什么最后变成一个总代价？

高斯模型把“小误差”看成更合理的情况。两个因子的概率相乘，取负对数后，变成两个代价相加：

\[
p(q\mid T_{\rm goal})\propto
\underbrace{p(q)}_{\text{种子先验}}
\underbrace{p(T_{\rm goal}\mid q)}_{\text{末端目标}}
\]

\[
F(q)=
\frac{1}{2\sigma_{\rm prior}^{2}}\|q-q_{\rm seed}\|^{2}
+\frac{1}{2\sigma_{\rm goal}^{2}}\|e_{\rm goal}(q)\|^{2}
\]

**这就是 `solveIK()` 实际求的数学问题：找到让 \(F(q)\) 小的关节角。**

源码默认用 `σ_prior=0.4`、`σ_goal=0.001`。`Sigma(...)` 接收**标准差**，不是方差；平方后才是协方差尺度。小 σ 对偏差更严格。

这两个数对应不同物理量，不能只比较大小就说“末端权重一定大多少倍”。特别是位姿误差里包含弧度和米，后续更严谨的设计可用 `Diagonal::Sigmas(...)` 分别设置姿态与位置尺度。

### 4. 雅可比为什么必需？

误差告诉你“偏了多少”，雅可比告诉你“关节稍微改一点，误差会怎么变”：

\[
e(q+\delta)\approx e(q)+J(q)\delta
\]

例如某方向位置误差是 `−0.02 m`，某关节的局部影响是 `0.5 m/rad`，那么该关节增加约 `0.04 rad`，可以抵消这项位置误差。真实机械臂六关节互相影响，要把所有误差一起考虑，不能逐项简单相除。

你的位姿雅可比是链式法则：

\[
J_{\rm goal}
=\underbrace{\frac{\partial e}{\partial T}}_{\text{GTSAM 的 H_ep，6×6}}
\underbrace{\frac{\partial T}{\partial q}}_{\text{已有 FK 雅可比，6×6}}
\]

**FK + 雅可比让优化器能够反向改关节角，这就是“用正运动学来解逆运动学”。**## 第四层：GTSAM 怎样从误差算出“下一步转多少”？

### 第一步：把当前非线性问题，临时近似成线性问题

机械臂 FK 里有正弦、余弦，所以一般不能一次解完。

例如用一个简化模型 `y(q)=sin(q)`，想让 `y=0.5`：

- 在 `q=0` 附近，`sin(q)≈q`，先猜 `q=0.5 rad`。
- 但 `sin(0.5)` 还不是 `0.5`，因此需要在新位置重新算误差和导数。
- 反复修正，才接近正确角度。

GTSAM 对真实机械臂也这样做：**算误差和雅可比 → 求小增量 → 移到新位置 → 重新算**。

### 第二步：白化——把误差换成“偏了几个标准差”

对于你的各向同性噪声：

```text
白化误差   = e / σ
白化雅可比 = J / σ
```

比如某项误差 `0.002`，对应 σ 是 `0.001`，白化后就是 `2`，意思是“偏了两个标准差”。

两个因子拼起来，得到：

\[
A=
\begin{bmatrix}
I/\sigma_{\rm prior}\\
J_{\rm goal}/\sigma_{\rm goal}
\end{bmatrix},
\qquad
b=
-\begin{bmatrix}
e_{\rm prior}/\sigma_{\rm prior}\\
e_{\rm goal}/\sigma_{\rm goal}
\end{bmatrix}
\]

然后求：

\[
\min_\delta \frac12\|A\delta-b\|^2
\]

**这里 \(A\) 是 `12×6`，\(b\) 是 `12×1`，\(\delta\) 是 `6×1`。** 十二项误差，共同决定六个关节的修改量。

为什么 \(b\) 前面有负号？因为希望 `e+Jδ` 接近零，也就是 `Jδ≈−e`。

对应本机 `gtsam/nonlinear/NonlinearFactor.cpp:159–182`：

```cpp
std::vector<Matrix> A(size());
Vector b = -unwhitenedError(x, A);  // 取误差和各变量的雅可比
noiseModel_->WhitenSystem(A, b);   // 同时白化
return GaussianFactor::shared_ptr(new JacobianFactor(terms, b));
```

注意这里 `A(size())` 的 `size()` 指**因子连接了几个变量**。你这两个都是一元因子，所以每个先有一个 `6×6` 雅可比块；整体 `12×6` 是把两个因子的行组合起来后的数学表示。

### 第三步：LM 加一个“别迈太大步”的限制

LM 在上述小问题中加入：

\[
\min_\delta\;
\frac12\|A\delta-b\|^2
+\frac{\lambda}{2}\|\delta\|^2
\]

它和种子先验不同：

- **种子先验**惩罚 `q` 偏离最初的 `q_seed`。
- **LM 阻尼**惩罚本轮修改量 `δ` 太大。

你设置 `lambdaInitial=1e-2`，只是给第一轮一个初始阻尼，并不是每轮都固定为这个数。

本机默认的实现很直观：向线性图加入 `A=I、b=0、σ=1/√λ` 的增量因子。因此白化后多出六行 `√λ I`，**不需要你自己写矩阵求逆**。
继续。已经核对了你项目中的 `solveIK` 和它调用的 GTSAM 源码。

先抓住一个核心：**`solveIK` 不是“套一个逆运动学公式”，而是“不断试着修改六个关节角，让末端误差变小”。** 因子图负责定义“什么算好答案”，优化器负责寻找答案。

这里还要纠正前面一句话：**`solveIK` 自身没有 GP 先验因子。** 它只有一个六维关节变量、两个评分因子；求出的关节角，随后才用于整条 GP 轨迹规划。

### 先把五个角色分清


| 对象                   | 通俗理解             | 在这个函数中                     |
| ---------------------- | -------------------- | -------------------------------- |
| `Key`                  | 答案的编号           | 用`Symbol('q', 0)` 生成          |
| `Values`               | 当前答案表           | 保存六个关节角组成的向量         |
| `NonlinearFactorGraph` | 评分规则表           | 保存两个因子                     |
| 因子                   | 根据答案算误差的规则 | “别离种子太远”和“末端到目标” |
| LM 优化器              | 修改答案的人         | 计算关节增量，试着让总分下降     |

**图上的一个变量节点，不等于一个关节。** 这里一个 `q0` 节点里装着六个关节角；`q0` 中的 `0` 是变量编号，不是 J1。

### 第一步：明确“求什么”和“已知什么”

函数入口在 `include/gp_traj_planner.hpp:217`：

```cpp
solveIK(arm_model, goal_pose, q_seed, opt, &pos_err, &rot_err)
```

- **未知：** `q`，六个关节角，单位是弧度。
- **已知：** 机器人运动学模型、末端目标位姿、关节初始猜测。
- **输出：** 求得的关节角，以及 FK 回代后的实际位置、姿态误差。

`goal_pose` 虽然是一个 `Pose3`，**却不是这里被优化的变量**。它是固定的目标。优化器只修改 `q`。

### 第二步：建“答案表”

```cpp
const Key k = Symbol('q', 0);
Values init;
init.insert(k, Vector(q_seed));
```

可以把它想成：

```text
答案表 init
└── q0 → [六个初始关节角]
```

GTSAM 为什么不直接用一个 `Vector`？因为更大的问题可能同时优化关节角、机器人位姿、三维点等不同类型。`Values` 就是统一保存这些对象的容器。

### 第三步：加两个“评分规则”

```cpp
graph.add(PriorFactor<Vector>(
    k, Vector(q_seed), noiseModel::Isotropic::Sigma(dof, 0.4)));
```

这条规则的误差是：

\[
e_{\mathrm{prior}}(q)=q-q_{\mathrm{seed}}
\]

意思是：**如果有几种办法都能到目标，尽量别把关节改得太远。** 但它只是软偏好，不保证得到全局最近的解。

注意 `q_seed` 在这里有两种用途：

1. `init.insert(...)`：告诉优化器“从这里开始猜”。
2. `PriorFactor(...)`：告诉优化器“最终答案也尽量靠近这里”。

**只改初值，不等于修改目标；但修改这个先验的中心，会修改优化问题本身。**

另一条规则是：

```cpp
graph.add(GaussianPriorWorkspacePoseArm(
    k, arm_model, dof - 1, goal_pose,
    noiseModel::Isotropic::Sigma(6, 1e-3)));
```

它读取**同一个 `q0`**，先做 FK，再比较末端实际位姿和目标。`dof - 1` 在六轴模型中是 `5`，表示选取 `jpx[5]`，并不是“只控制第六轴”。

### 第四步：为什么优化器知道“关节该往哪边改”？

关键就在移植因子的 `evaluateError()`，位置是：

`gpmp2_port/gpmp2/kinematics/GaussianPriorWorkspacePose.h:106–122`

```cpp
robot_.fk_model().forwardKinematics(
    pose, nullptr, joint_pos, nullptr, J_jpx_jp);

Vector error = des_pose_.logmap(joint_pos[joint_], nullptr, H_ep);
*H1 = H_ep * J_jpx_jp[joint_];
return error;
```

分三层看：

1. `forwardKinematics`：**给关节角，算实际末端位姿**。
2. `logmap`：**把“两个位姿的差”变成六维误差向量**。前三维对应旋转，后三维对应平移的李代数坐标；有旋转差时，后三维不应简单理解为世界坐标下 XYZ 相减。
3. `H_ep * J_jpx_jp`：**算关节角改一点，六维误差会怎样改变**。这个灵敏度矩阵就是雅可比。

可以先用一个不代表真实机械臂的简单例子理解：

> 假设位置公式是 \(p(q)=2q\)，目标位置是 \(1\)。
> 当前 \(q=0.4\)，位置误差是 \(2\times0.4-1=-0.2\)。
> 雅可比是 \(J=2\)：关节增加 \(0.01\)，位置就增加 \(0.02\)。
> 所以要补上 \(0.2\) 的位置误差，关节可以尝试增加 \(0.1\)。

真实机械臂是六变量的非线性问题，不能一次算准。**雅可比提供本轮“小范围内”的预测；LM 试走一步，然后重新 FK、重新评估误差。**

下面这张图把数据类型和每轮步骤对应起来。图中的 \(A\) 是两个因子白化后合起来的雅可比；加入 LM 阻尼后，还会多出六行增量约束。
可以。**用 `solveIK` 入门 GTSAM 很合适：它足够小，却包含“变量、因子、误差、雅可比、优化、结果检查”的完整流程。** 下面按你本机代码解释，本次没有修改文件。

## 1．先看它究竟在求什么

入口：`include/gp_traj_planner.hpp:217–254`。

已知机器人模型、目标位姿 `goal_pose`、初始关节角 `q_seed`，寻找六个关节角 \(q\)，让：

- 末端尽量到达目标；
- 关节角尽量不要偏离 `q_seed` 太远。

**这里只有一个六维变量，不是六个变量节点；目标位姿是已知条件，不是优化变量。**

## 2．前三行：编号、规则表、答案表

```cpp
const Key k = Symbol('q', 0);
NonlinearFactorGraph graph;
Values init;
init.insert(k, Vector(q_seed));
```

三个对象各司其职：


| 对象                   | 通俗含义           | 本机底层结构                              |
| ---------------------- | ------------------ | ----------------------------------------- |
| `Key` / `Symbol`       | 变量身份证，如`q0` | `Key` 是 64 位整数；Symbol 编入字符和编号 |
| `Values`               | 当前答案表         | `std::map<Key, std::unique_ptr<Value>>`   |
| `NonlinearFactorGraph` | 评分规则表         | 保存非线性因子的`shared_ptr` 数组         |

`Values` 为什么存 `Value` 而不是 `Vector`？因为 GTSAM 还要保存 `Pose3`、三维点等类型。实际向量包装成 `GenericValue<Vector>`，对外统一为 `Value`，内部仍保留原类型。

**`init.insert()` 保存初值；因子保存 Key 和评分条件，再通过 Key 去 Values 查询当前答案。**

## 3．两个 `graph.add()`：定义什么是好答案

**第一条：关节先验。** `PriorFactor<Vector>` 的误差：
\[
e_p(q)=q-q_{\mathrm{seed}}
\]
它鼓励关节少动。注意：`q_seed` 既是**开始猜的位置**，又是**先验希望靠近的位置**，这两个用途不同。

**第二条：末端位姿因子。** `GaussianPriorWorkspacePoseArm` 的误差：
\[
e_g(q)=\operatorname{Log}\!\left(T_{\mathrm{goal}}^{-1}T_{\mathrm{end}}(q)\right)
\]
先 FK 算实际末端，再把相对位姿转换成六维误差：前三维旋转，后三维平移的李代数坐标。两位姿重合时误差为零。

两个高斯因子相乘表示联合偏好，取负对数就得到要最小化的评分：
\[
F(q)=\frac{\|q-q_{\mathrm{seed}}\|^2}{2\sigma_p^2}
+\frac{\|e_g(q)\|^2}{2\sigma_g^2}
\]
**误差越大，扣分越多；σ 越小，对该误差越严格。** 当前 σ 分别为 `0.4` 和 `1e-3`；位姿误差混合旋转与平移，实际工程中可分别配置两者的尺度。

## 4．雅可比：告诉优化器“改关节会怎样”

核心在 `GaussianPriorWorkspacePose.h:114–122`：

```cpp
forwardKinematics(..., joint_pos, ..., J_jpx_jp);
Vector error = des_pose_.logmap(joint_pos[joint_], nullptr, H_ep);
*H1 = H_ep * J_jpx_jp[joint_];
```

最后一行就是链式法则：**关节改变 → 末端改变 → 位姿误差改变**。得到 \(6\times6\) 的雅可比 \(J\)。

本轮只在当前答案附近预测：
\[
e(q+\delta)\approx e(q)+J\delta
\]
随后 GTSAM 同时把误差和雅可比除以 σ，称为**白化**。两个因子合起来形成：
\[
A=\begin{bmatrix}I/\sigma_p\\J_g/\sigma_g\end{bmatrix},
\qquad b=-\begin{bmatrix}e_p/\sigma_p\\e_g/\sigma_g\end{bmatrix}
\]
于是本轮问题变成“找六维增量 δ，让 \(\|A\delta-b\|^2\) 尽量小”。原始 `evaluateError()` 不要重复加权。

## 5．LM：不是一次猜准，而是小步试走

`optimizer.optimize()` 内部反复执行：

1. 计算当前误差、雅可比，建立线性近似；
2. 加入增量阻尼，求 \(\min_\delta \frac12\|A\delta-b\|^2+\frac{\lambda}{2}\|\delta\|^2\)；
3. 用 `Values::retract(delta)` 生成候选答案；这里存的是 Vector，因此就是 \(q_{\mathrm{new}}=q+\delta\)；
4. 重新 FK、计算真实总代价；模型预测得到足够验证才接受，否则增大 λ 重试。

**λ 管“这一步迈多大”，先验 σ 管“最终答案偏好什么”，不是同一个旋钮。** 本机默认线性求解走多重前沿、优先 Cholesky 消元与三角回代，不是显式求逆。

## 6．返回关节角，不等于确认 IK 成功

`optimize().at<Vector>(k)` 从结果 `Values` 中取回关节向量；随后代码再次 FK，分别计算位置误差、旋转角误差，写入 `pos_err`、`rot_err`。

当前函数**没有关节限位、没有避障、没有 GP 因子，也不保证全局最近解**。不可达目标可能得到一个有限的近似解，不能因此认定成功；局部优化也可能失败。`relativeErrorTol=1e-12` 是代价变化的停止条件，不是末端精度保证。

## 7．它与 GPMP2 的关系，以及源码阅读顺序

**`solveIK` 先求一个终点候选；`planToPose` 再把末端位姿因子、GP 平滑因子、限位因子放进轨迹图联合优化。** IK 求“一组角度”，轨迹规划求“一系列角度和速度”。

建议按这个顺序阅读：

- `gp_traj_planner.hpp:217–254`：看问题怎样组装。
- `GaussianPriorWorkspacePose.h:106–122`：看自定义误差和雅可比。
- GTSAM `nonlinear/Values.h:74–79`、`inference/FactorGraph.h`：看答案与规则怎样存储。
- `nonlinear/NonlinearFactor.cpp:138–182`：看误差如何变成代价、如何白化成 `JacobianFactor`。
- `nonlinear/LevenbergMarquardtOptimizer.cpp`：看线性化、阻尼、求增量、候选验收。

**先理解“规则表 + 答案表 → 误差与灵敏度 → 小步修改答案”，再读消元和贝叶斯树，学习跳跃会小很多。**
