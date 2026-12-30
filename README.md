# my_own_vins

从零重构的 **VINS-Fusion**（双目 + IMU 视觉惯性里程计）。

核心算法层 `core/` **只用 Eigen + 标准库**：不依赖 ROS，也不依赖 OpenCV / Ceres / camodocal。
前端特征跟踪、MEI 相机模型、IMU 预积分、逆深度因子、滑窗优化与边缘化、LM 求解器全部手写。

*Monocular/stereo-inertial odometry, rewriting VINS-Fusion from scratch — pure Eigen core, zero ROS / OpenCV dependency.*

---

## ✨ 特性

- 🧱 **core 零 ROS / 零 OpenCV**：算法库 `vins_core` 只链接 Eigen 与 pthread（OpenCV 仅在 app 层解码图像）
- 🎯 **手写前端**：Shi-Tomasi 角点 + 金字塔 LK 光流（反向光流校验）+ 右目匹配，不依赖 OpenCV 特征接口
- 📷 **相机模型**：针孔 + radtan 畸变、MEI（全向）相机模型，支持 `liftProjective` / `spaceToPlane` 及解析雅可比
- ∫ **IMU 预积分**：中值积分 + 18 维噪声传播 + 对 bias 的雅可比 + 重线性化，与 VINS-Fusion 离散化对拍
- 🧮 **自研优化器**：Levenberg-Marquardt + 稠密 LDLT，类型擦除变量块 / 残差块接口，支持 Huber 核
- 🧩 **滑窗因子图**：IMU 因子 + 逆深度重投影因子 + 边缘化先验（Schur complement），关键帧判定与 MARGIN_SECOND_NEW 两套滑窗策略
- 🧰 **零依赖小工具**：自带 `nano_yaml`（读 EuRoC 配置）、`csv`、`log`、`backtrace`、`micro_cv`、`gplot`
- ✅ **80 个单元测试**：相机、预积分、各因子雅可比对数值求导、三角化、PnP、优化器、前端、类型全覆盖

## 📁 目录结构

```
vins/
├── CMakeLists.txt                # 纯 CMake 工程（无 ROS / catkin）
├── config/euroc/                 # cam0/cam1 MEI 标定 + 双目 IMU 配置
└── src/
    ├── core/                     # 零 ROS / 零 OpenCV 算法库（vins_core）
    │   ├── common/               # nano_yaml / csv / log / backtrace / micro_cv / gplot ...
    │   ├── logic/vio_logic/      # VioLogic：整条 VIO 流程编排（初始化 → 滑窗优化 → 边缘化 → 输出）
    │   ├── module/
    │   │   ├── camera/           # CameraModel / PinholeRadTan / MEI
    │   │   ├── feature_tracker/  # 角点检测 / 光流 / 特征跟踪器
    │   │   ├── geometry/         # PnP / 三角化
    │   │   ├── preintegration/   # IMU 预积分
    │   │   ├── estimator/        # FeatureManager + 因子（IMU / 重投影 / 逆深度 / 先验）
    │   │   └── optimizer/        # LM + LDLT 优化器
    │   └── types/                # Pose3D / Rotation / Point3D / SpeedBias / Feature / Odometry ...
    ├── app/vins_lab/             # imgui 可视化/回放/仿真评测工具（vins_lab）
    └── app/test/                 # 单元测试 + 离线 VIO 评测（vins_test）
```

## 🧭 流程一览

```
FeedImu / FeedImage
   └─ FeatureTracker     左目 LK 跟踪 + 补角点 + 右目 LK 匹配
   └─ 初始化              首帧 PnP → 逐帧 PnP → 陀螺 bias 求解并重积分 → 窗口优化
   └─ 滑窗优化            BuildWindow → OptimizeWindow（LM）
   └─ 剔除离群点          单观测重投影误差超阈值即删特征
   └─ 滑窗 / 边缘化       KEYFRAME（边缘化最老帧）或 MARGIN_SECOND_NEW（丢次新帧）
   └─ 输出 Odometry        T_w_b / 速度 / bias，可注册回调
```

状态约定：位姿 `T_w_b` 为 body 在 world 系，相机位姿 `T_w_c = T_w_b · T_b_c`；
逆深度因子以 host 帧相机系为参考。支持环境变量 `VINS_DIAG_CSV=<path>` 输出逐帧诊断 CSV。

## 🔨 构建与测试

依赖：Eigen3、OpenCV（仅 app 层解码图像）、支持 AVX2/FMA 的 CPU、CMake ≥ 3.10 + C++17 编译器。
纯 CMake 工程，**不需要 ROS / catkin**：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
```

单元测试（80 个用例）：

```bash
./build/vins_test --all             # 跑全部
./build/vins_test --list            # 列出用例
./build/vins_test --filter=Imu      # 按名字过滤
```

## 🔬 VINS Lab（imgui 可视化 / 回放 / 仿真）

`vins_lab` 是对齐 `soft2_lab` 的评测工具：图像特征 overlay、指标曲线、2D 轨迹地图（含 GT）、
逐帧诊断表、参数重跑、断点、trace 回放与 baseline 对照。设计见
[`doc/vins_lab_design.md`](doc/vins_lab_design.md)。

```bash
# GUI（WSL 无显示器时用 xvfb-run / VcXsrv）
./build/vins_lab --mav0=/data/MH_01_easy/mav0 --cfg=config/euroc --autoplay --speed=1

# 无头跑 + 写 trace（帧级 CSV：诊断 + 位姿 + GT 误差）
./build/vins_lab --headless --mav0=/data/MH_01_easy/mav0 --cfg=config/euroc \
                 --max_frames=200 --trace=/tmp/t.csv

# trace 回放 + baseline 对照
./build/vins_lab --replay=/tmp/t.csv --baseline=/tmp/t_other.csv

# 断点：帧断点 / 每 N 帧 / 条件断点（优化失败、离群剔除、边缘化秩截断、重投影超阈值…）
./build/vins_lab --headless --mav0=... --bp_frame=40 --bp_mask=8 --bp_every=25
```

## 🛰 离线评测（EuRoC）

`vins_test` 内置离线 VIO：读取 EuRoC `mav0/`（`cam0/`、`cam1/`、`imu0/`）目录，使用 MH_01 的内参/外参
（EuRoC cam0/cam1 MEI + `body_T_cam`）依次喂入图像与 IMU，输出 TUM 格式轨迹：

```bash
./build/vins_test \
    --mav0=/path/to/MH_01_easy/mav0 \
    --out=/path/to/traj.tum \
    [--max_frames=200] [--verbose]
```

轨迹可用 `evo_ape` / `evo_rpe` 与 `state_groundtruth_estimate0/data.csv` 对齐评估。

## 🧩 与 VINS-Fusion 的差异

| 项 | VINS-Fusion | 本实现 |
| --- | --- | --- |
| 优化后端 | Ceres Solver | 自研 LM + 稠密 LDLT（`module/optimizer`） |
| 相机模型 | camodocal（OpenCV 依赖） | 手写 PinholeRadTan / MEI（纯 Eigen） |
| 光流 / 角点 | OpenCV `calcOpticalFlowPyrLK` / `goodFeaturesToTrack` | 手写金字塔 LK（反向校验）+ Shi-Tomasi |
| 配置 / 工具 | OpenCV FileStorage、ROS | `nano_yaml`、自有 `csv` / `log` / `micro_cv` 等 |
| 依赖 | Ceres + OpenCV + ROS | core 仅 Eigen（OpenCV 只出现在 app 层解码图像） |

## 📄 License

参考 HKUST-Aerial-Robotics/VINS-Fusion（GPLv3），本仓库同样以 **GPLv3** 发布。
