# VINS Lab — 可视化 / 回放 / 仿真评测工具

> 对齐 `soft2` 的 `soft2_lab`（`soft2/doc/soft2_lab_design.md`）：同一套分层
> **Source + Session + Snapshot + imgui 观察者**，只是算法换成本仓库的 `VioLogic`
> （EuRoC 双目 + IMU，滑窗优化）。GUI 无关部分可 `--headless` 运行。

---

## 1. 分层

```
src/app/vins_lab/
  data_source.h/.cc   EurocSource：mav0(cam0/cam1/imu0) + GT + config/euroc/*.yaml 标定解析
  snapshot.h          FrameInfo / FrameSnapshot / FrameFlag / BpFlag（纯数据，无 imgui 类型）
  trace.h/.cc         trace CSV 读写（帧级，回放/baseline 用）
  session.h/.cc       Session：状态机 + worker 线程 + 播放时钟 + VioLogic + 快照 + trace + 断点
  lab_ui.h/.cc        imgui 界面（LabApp）：顶栏/时间轴、图像 overlay、右侧 tab、2D 地图、回放/baseline
  main.cc             GLFW + OpenGL3 + imgui bootstrap；CLI；--headless；--shot 截图

src/core/logic/vio_logic/vio_diag.h   VioLogic 的只读诊断数据（DiagFrame / DiagDerived /
                                      FeatureView / WindowState），core 只在每帧结束时填充
```

线程模型与 soft2_lab 一致：GUI 线程只调 Session 公开方法并读 `snapshot()/history()/events()`；
一个 worker 线程独占 `VioLogic`、`EurocSource::load`、trace 写入；帧处理不持锁，只在发布快照
/ 追加 history 时加锁。

## 2. 对 core 的改动（只读，不改算法）

| 位置 | 改动 |
|---|---|
| `vio_diag.h` | 新增 `DiagFrame`（从 `VioLogic` 私有结构提出来）、`DiagDerived`、`FeatureView`、`WindowState` |
| `vio_logic.h` | getter：`lastDiag() / lastDerived() / lastFeatures() / lastWindow() / lastOdometry() / windowSize()` |
| `vio_logic.cc` | 新增 `FillDiagSnapshot()`：每帧结束（`recordStats`）算派生统计（特征观测分布、重投影误差、huber 比例）、当前帧特征视图、滑窗状态；`WriteDiagFrame` 改为读 `m_derived`（CSV 列与之前完全一致）；`PublishOdometry` 无回调时也记录 `m_last_odom` |
| `DiagFrame` 新增字段 | `m_t_total_ms / m_t_track_ms / m_initialized / m_ok_opt` |

`VINS_DIAG_CSV=<path>` 的 CSV 输出保持向后兼容。

## 3. 功能

### 3.1 sim（仿真/重跑）

- 打开 EuRoC `mav0` → 逐帧 `FeedImu`（锁步：喂到覆盖图像时刻再多喂一条）+ `FeedImage`。
- 顶栏：`Play / Pause / Step / Stop`、速度（0.25x…4x / full）、帧游标 `SliderInt`（拖动 = seek）。
- **seek**：重建 `VioLogic`，从 `frame - warmup` 重喂到 `frame` 后暂停（轨迹原点在重喂起点）。
- **Sim from cursor**（Sim tab）：从当前游标（含 warmup）重跑并继续播放；`Sim & pause` 则跑到游标停。
- **参数面板**（Params tab）：改 `VioConfig`（窗口大小、迭代数、sigma_px、min_obs、outlier/parallax
  阈值、跟踪器参数、warmup）→ `Apply & re-sim from cursor` 重建 `VioLogic` 重跑。
- **断点**（Sim tab / CLI）：帧断点、每 N 帧、条件断点（优化失败 / 未初始化 / 剔除离群 /
  边缘化秩截断 / 关键帧 / 平均重投影超阈值 / 特征数过低），命中即暂停并显示原因。

### 3.2 图像 overlay（P0）

左目大图（可切右目），滚轮缩放、中键拖动平移：

| 语义 | 画法 |
|---|---|
| 有逆深度（已三角化） | 绿实心点（轨迹 ≥4 帧的更大） |
| 无逆深度 | 黄空心圈 |
| 有右目观测 | 青外环 |
| 该特征平均重投影 > 2px | 红点 |
| 选中特征 | 十字准星 + Frame tab 详情（id/uv/深度/轨迹长度/重投影） |

### 3.3 右侧 tab

- **Frame**：逐帧诊断表（位姿/速度/ba/bg、跟踪统计、轨迹数与深度数、观测长度分布、
  重投影误差/huber 比例、因子数、先验 rank、优化 cost/iter、耗时、边缘化（feats/nd/rank/eig/耗时）、
  关键帧判定与视差、预测误差、与 GT 的位置误差）+ 选中特征详情。
- **Curves**：tracks / depth / reproj / huber / opt cost / opt iter / prior rank / marg eig max /
  process ms / t_eval / t_linear / parallax / err vs GT / |v| / |ba| / |bg| 共 16 条曲线。
- **Events**：事件日志（优化失败、边缘化秩截断、位置误差 > 0.5m、断点命中、UI 操作）。
- **Sim**：仿真控制 + 断点面板 + 命中提示。
- **View**：overlay 与地图显示开关、回放/baseline 状态。
- **Params**：VioConfig 编辑 + Apply。

### 3.4 2D 俯视地图

- 世界 `(x, y)` 平面；自动 fit（跟随轨迹包围盒）；滚轮缩放、中键平移。
- 内容：估计轨迹（绿）、GT 轨迹（灰，对齐到 VIO world 系）、baseline 轨迹（品红）、
  滑窗各槽位状态（蓝圈 + 朝向箭头）、当前位姿箭头、当前帧有深度特征的 3D 点
  （像素 → MEI `liftProjective` → host 相机系 `/rho` → `T_w_b(host) · T_b_c0` → world）。

**GT 对齐（踩过的坑）**：`VioLogic` 的 world 系是**首帧加速度重力对齐**得到的
（`vio_logic.cc:182` `m_pose[0] = gravityToRotation(avg)`），**不是**首帧 body 系。
所以不能直接用 `T_RS(ref)^{-1} · T_RS(i)`（那样轨迹会差一个 ~180° 旋转，看起来"对不上"）。
正确做法：等 VIO 给出参考帧位姿后，建 `world <- GT` 变换

```
T_w_gt = T_w_b(ref) · T_RS(ref)^{-1}        # T_w_b(ref) 取 window[0].m_pose
gt_in_world(i) = T_w_gt · T_RS(i)
```

修好之后 MH_01 前 1000 帧（`--max_frames=1000`）逐帧位置误差 mean 0.173 m / max 0.307 m，
估计与 GT 的三轴跨度一致（est `[0.746, 0.834, 0.567]` vs gt `[0.727, 0.846, 0.558]` m）。

### 3.5 trace / 回放 / baseline

- `--trace=<csv>`：每帧一行（DiagFrame + DiagDerived + 位姿/四元数/速度/ba/bg + 耗时 + flags +
  GT 误差），头部写 `seq=` 路径。
- `--replay=<csv>`：只加载 trace 回放（不重算）；trace 头的 `seq` 可读时同时显示图像；
  帧级曲线/统计/地图/GT 都可用（点级 overlay 需现场重跑）。
- `--baseline=<csv>`：地图叠另一条轨迹 + 顶栏同帧对照（把两 run 的 trace 放一起 diff）。

## 4. 用法

```bash
# 构建（需要 OpenCV + GLFW + OpenGL；imgui 已 vendored 在 third_party/imgui）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j8

# GUI（WSL 无显示器时用 xvfb-run 或 VcXsrv/WSLg）
./build/vins_lab --mav0=/data/MH_01_easy/mav0 --cfg=config/euroc --autoplay --speed=1

# 无头跑 + 写 trace（CI/回归）
./build/vins_lab --headless --mav0=/data/MH_01_easy/mav0 --cfg=config/euroc \
                 --max_frames=200 --trace=/tmp/t.csv

# 回放 + baseline 对照
./build/vins_lab --replay=/tmp/t.csv --baseline=/tmp/t_other.csv

# 断点（CLI）
./build/vins_lab --headless --mav0=... --bp_frame=40
./build/vins_lab --headless --mav0=... --bp_mask=8          # bit3 = 剔除离群
./build/vins_lab --headless --mav0=... --bp_every=25

# 截图（验证/回归）：GUI 跑 N 个 UI 帧后存 PNG
xvfb-run -a -s "-screen 0 1600x940x24" ./build/vins_lab --mav0=... --autoplay --speed=0 \
    --shot=/tmp/shot.png --shot_frames=90
VINS_LAB_TAB=3 xvfb-run ... # 初始选中的右侧 tab（0 Frame / 1 Curves / 2 Events / 3 Sim / 4 View / 5 Params）
```

VIO 参数 flag：`--window_size --init_frames --max_iter --sigma_px --min_obs --outlier_px
--parallax_px --max_cnt --min_dist --lk_levels --lk_win --no_flow_back`。

## 5. 已知边界

- 回放只有帧级数据（特征点级 overlay 需 `--mav0` 现场重跑）；trace 里没写滑窗各槽位位姿，
  回放时地图不画窗口状态。
- seek/重跑会重建 `VioLogic` 从 `frame-warmup` 重新初始化（VIO 有初始化与先验记忆，
  warmup 语义与 VO 不同）；`warmup=0` 表示从游标帧重新初始化，轨迹原点即游标帧。
- 无时间线 checkpoint（seek 回退要重跑，200 帧约 6-7 s）。
