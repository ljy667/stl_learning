# 项目长期记录

## 学习与讲解偏好
- 用户学习 GPMP2/机器人运动规划时自述为初学者，要求通俗、透彻地结合论文公式与当前 C++ 工程理解；后续讲解按实际任务、符号含义、数值例子、真实源码和行号的顺序展开，区分论文、上游库、项目自定义逻辑。
- 理论/模块示意图采用浅色背景，不用黑色背景板。

## GPMP2 对照注意事项
- 论文《Motion Planning as Probabilistic Inference using Gaussian Processes and Factor Graphs》第 5 页写 Sigma_obs = sigma_obs I；GTSAM Isotropic::Sigma 的参数是标准差，实际协方差为 sigma^2 I，不能直接照搬论文同名数值。
- 当前规划器显式保存 x_i=q_i 与 v_i；GaussianProcessPriorLinear 四 key 对应两个时间状态。避障插值开关启用时当前每段增加一个中点，不等于连续碰撞认证；traj.ok 主要检查终点而非全路径安全。

## Python / GTSAM WNOA demo 环境约定
- `test/python_scripts/gtsam_wnoa_se3_demo.py` 是 GTSAM 官网 SE(3) WNOA 连续时间 GP 教程的可运行实现，默认 auto 后端。
- Windows 无法安装 `gtsam` / `gtsam-develop`（PyPI 只有 macOS/Linux wheel）；本机运行请用 conda 环境 `snd_ctrl`：`D:/robot_ws/conda/envs/snd_ctrl/python.exe`，已含 numpy/scipy/matplotlib。
- 真实 GTSAM API 后端需 Linux/Mac + `pip install gtsam-develop`，用 `--backend gtsam` 启用。

## 开发环境
- IDE: VS Code + MinGW64 GDB 16.3（带 Python 3.12），Windows。同时安装了 Visual Studio 18 Community。
- Eigen 3.4.0，源码位于 GTSAM 3rdparty: src/extend/gtsam/gtsam/3rdparty/Eigen。
- 已安装 Eigen natvis 可视化文件（eigen.natvis）到 VS 全局 Visualizers 目录和用户级 Documents\Visual Studio 2022\Visualizers 目录，供 VS IDE 使用。
- 已配置 GDB Eigen pretty-printer（VS Code 实际使用方案）：.vscode/eigen_printers.gdb 加载 Eigen 自带的 debug/gdb/printers.py，在 launch.json setupCommands 中 source 该脚本。调试时可直接展开 Eigen 矩阵/向量的数值。
