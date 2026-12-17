# FAST_LIVO2_Modular —— 模块化激光-惯导-视觉紧耦合里程计

本工程是脱离 ROS 依赖、面向 Windows / Visual Studio 2026 原生开发的模块化 C++17 版 **FAST-LIVO2**。  
核心目标是将原版耦合在一起的**激光点面观测、视觉光度观测、三维地图管理与状态估计滤波器（ESIKF）彻底拆开**，在保证所有模式（LIVO 前向/逆向、纯 LIO、纯 LO）解算结果与原版**逐字节一致**的前提下，让滤波器可以像“插拔零件”一样独立测试和替换。

---

## 一、整体架构：一句话看懂各模块关系

可以把整套系统想象成**分工明确的后厨流水线**：
- **前端车间（`INS` / `Lidar` / `Vision`）**：只负责“洗菜切菜、量偏差、列账单”，绝不自己动手改全局状态协方差；
- **地图档案柜（`Map`）**：只负责“存取三维体素平面”，不掺和位姿优化；
- **纯数学账房（`Filter`）**：不碰任何点云、图片或地图，只接收矩阵和残差做纯数学推算；
- **总调度长（`Fusion`）**：手里拿着唯一一份导航状态 `_state` 和滤波器实例 `filter_`，按时间顺序指挥全场。

```text
【第5层：启动入口 (.exe)】
   replay_runner (离线全速回放)         realtime_runner (按真实时间节流喂入/实时接入)
         │                                     │
         └──────────────────┬──────────────────┘
                            ▼ (通过 SensorIO 读取硬盘数据或采集端流，喂入 Fusion 回调)
【第4层：总调度层】
   Fusion (LIVMapper：持有唯一状态 _state 与滤波器实例 IFilter，统筹全局生命周期)
     ├──► DataSync (排号切包机：将异频到达的 IMU / 雷达 / 图像按时间对齐切包)
     │
【第3层：三大传感器前端】(仅依赖抽象接口契约 FilterAPI，看不到任何具体滤波器实现类)
     ├──► INS    (惯导前端：静止检测初始化、逐样本调用 predict、激光运动去畸变)
     ├──► Lidar  (激光前端：点云预处理 + 候选位姿点到平面残差/雅可比线性化) ──┐
     └──► Vision (视觉前端：稀疏视觉地图跟踪 + 候选位姿图像块光度残差/雅可比) ──┼──► Map (八叉树体素平面地图)
                                                                            │
【第2层：纯数学滤波器层】◄──────────────────────────────────────────────────┘ (仅由 Fusion 选型并注入)
   Filter (IFilter 接口合同 + OriginalESIKF 原版误差状态迭代卡尔曼滤波器，仅依赖 Eigen)

【第1层：基础地基】
   Common (19维导航状态与 SO(3) 数学，纯 Eigen) │ ThirdParty (vikit 相机模型 + Sophus + 轻量垫片) │ SensorTypes (PCL 点云与消息壳)
```

> **编译期硬隔离（见 `CMakeLists.txt`）：**  
> `INS`、`Lidar`、`Vision` 仅链接接口库 `FilterAPI`（只暴露 `Filter/IFilter.h` 与 `Filter/Prediction.h`），在编译期就无法 `#include "OriginalESIKF.h"`；只有 `Fusion` 私有链接 `Filter` 实现库并决定实例化哪一种滤波器。

---

## 二、目录结构与 VS 独立工程说明

打开根目录下的 `FAST_LIVO2_Modular.sln`，包含以下独立工程：

### 1. 核心业务静态库（8 个 `.lib`）

| 工程 / 目录 | 通俗定位 | 主要文件 | 负责什么 | 故意不管什么 |
| :--- | :--- | :--- | :--- | :--- |
| **`Filter`** | 纯数学账房 | `IFilter.h`<br>`Prediction.h`<br>`OriginalESIKF/OriginalESIKF.h`<br>`OriginalESIKF/Prediction.cpp`<br>`OriginalESIKF/LidarUpdate.cpp`<br>`OriginalESIKF/VisualUpdate.cpp` | 定义滤波器统一接口契约；实现原版 ESIKF 的时间预测、激光迭代重匹配更新、视觉金字塔由粗到细迭代更新、残差恶化/丢点回退及协方差更新。 | 不依赖 PCL、OpenCV、ROS，完全不知道点云、图像和体素地图的存在。 |
| **`Map`** | 三维地图档案柜 | `voxel_map.h`<br>`voxel_map.cpp` | 维护哈希八叉树体素平面地图：拟合平面与平面不确定度、并行查找点到平面对应关系、按 LRU（最近最少使用）淘汰超限旧体素。 | 只管地图存取与几何查询，**绝不修改滤波器状态**。 |
| **`INS`** | 惯导与去畸变车间 | `IMU_Processing.h`<br>`IMU_Processing.cpp`<br>`imu_integrator.cpp` | 开机静止段自动检测与重力/零偏初始化；组装去除零偏和尺度后的 `Prediction` 步，调用 `IFilter::predict`；利用传播历史对帧内激光点做反向运动去畸变。 | 不直接手写状态转移矩阵 `F_x` 和过程噪声 `Q` 的协方差传播公式。 |
| **`Lidar`** | 激光观测车间 | `preprocess.h` / `.cpp`<br>`LidarFrontend.h` / `.cpp` | `preprocess` 将原始雷达包清洗为统一去盲区点云；`LidarFrontend` 在每次滤波器给出候选位姿时，去 `Map` 重新配准并生成 `N×6` 雅可比、点面有符号距离残差及噪声逆方差，收敛后再将点插入地图。 | 不计算卡尔曼增益，不叠加先验项，不更新 `state.cov`。 |
| **`Vision`** | 视觉观测车间 | `vio.h` / `.cpp`<br>`VisualObservation.cpp`<br>`frame.*` / `feature.h` / `visual_point.*` | `vio.cpp` 管理视觉稀疏子图（检索可见地图点、仿射变形参考块、提取新角点、更新法向量）；`VisualObservation.cpp` 针对候选位姿构建前向（`N×7` 含逆曝光）或逆向组合（`N×6`）光度残差与雅可比。 | 不控制迭代步进、收敛判据、回退逻辑和协方差更新，全部交由 `IFilter::updateVisual` 控制。 |
| **`DataSync`** | 排号配对机 | `MeasurementQueue.h`<br>`MeasurementQueue.cpp` | 线程安全缓存 IMU、雷达、图像三路流；在 LIVO 模式下按图像曝光时刻将跨界雷达帧精准切分为前后两段，依次吐出同时间戳的“上半场 `LIO` 包”与“下半场 `VIO` 包”。 | 不做任何坐标变换或状态估计。 |
| **`Fusion`** | 总调度长 | `LIVMapper.h` / `.cpp`<br>`SensorCallbacks.cpp`<br>`SceneAdapter.h` | 加载配置参数，持有 `_state` 与 `std::unique_ptr<IFilter>`，驱动主循环（取包 → IMU 预测 → `scene: auto` 雷达测距/退化自适应 → LIO/VIO 更新 → LRU 内存治理 → 200Hz 平滑轨迹与彩色 PCD 落盘）。 | 具体观测线性化与滤波矩阵求解均委托给各子模块。 |
| **`SensorIO`** | 数据读写搬运工 | `data_loaders.h`<br>`calib_stream_loader.*`<br>`file_replay_source.*`<br>`rt_source.h`<br>`device_source_stub.h`<br>`param_loader.cpp` / `calib.cpp` | 支持三层叠纸配置（`base_defaults` → `devices/*.yaml` → `preset` → `run.yaml`）与生效参数快照落盘；优先通过 `CalibDecoder.dll` **零中间文件流式直读原始设备数据**（`Lidar/*.lid` + 可选 `Motor/*.mot` + `Pos/*.dat` / `*.imu`），无原始文件时自动回退旧版 `.txt`；提供可插拔实时数据源接口 `ISensorSource` 并兼容中文路径。 | 不参与核心 SLAM 解算逻辑。 |

### 2. 底层基础工程（3 个依赖目标）

- **`Common`**（纯头文件接口库）：定义 19 维状态结构体 `StatesGroup`（`Common/State.h`）及李代数 `Exp`/`Log`/反对称矩阵运算（`Common/utils/so3_math.h`），**仅依赖 Eigen3**。
- **`ThirdParty`**（静态库）：内置 `vikit` 相机几何模型（针孔、等距鱼眼、多项式等）、`Sophus` 李群库，以及去 ROS 化所需的轻量级消息与日志垫片（`ThirdParty/shim/`）。同目录下的 `ThirdParty/calib_decoder/` 存放随仓库分发的解码库（10 个文件，非源码、不参与编译，运行时动态加载，见第五节第 1 小节）。
- **`SensorTypes`**（纯头文件接口库）：在 `Common` + `ThirdParty` 之上引入 PCL 点云类型定义（`Common/utils/types.h`）与帧间数据包结构（`Common/common_lib.h`）。

### 3. 可执行程序（7 个 `.exe`）

- **`replay_runner`**（VS 默认启动项，`Main/replay_runner.cpp`）：离线全速回放运行器，支持**三层配置（`--device` + `--run`）**及旧版 `--params` + `--camera`，支持直接传入原始设备目录（`.lid` / `.dat` / `.imu`）或导出 `.txt` 目录，以算法消化进度做 1 秒前瞻背压控制，跑完自动落盘轨迹、点云及生效参数快照。
- **`realtime_runner`**（`Main/realtime_runner.cpp`）：实时工况运行器，支持同样的三层配置与原始直读，按墙钟倍速节流喂数，带队列水位监控、图像主动抽稀（`--img-decim`）和超限保序丢帧保护，跑完将产物归档到独立目录。
- **`filter_tests`**（`Tests/FilterTests.cpp`）：纯数学滤波器单元测试（脱离点云和图像，覆盖 IMU 预测、纯雷达匀速预测、激光双收敛重匹配更新、前向/逆向视觉更新、残差恶化与丢点回退、非法输入拦截）。
- **`raw_reader_tests`**（`Tests/RawReaderTests.cpp`）：原始二进制直读单元测试（覆盖 `.txt` 回退、203G Mid360 `.lid+.dat`、123G 中文路径旋转电机 `.lid+.mot+.dat`、`.dat` 与 `_IMU.txt` 逐样本对账及提前取消退出）。
- **`config_adapt_tests`**（`Tests/ConfigAdaptTests.cpp`）：三层配置优先级、单文件设备内参加载、挡位展开与 `SceneAdapter` 自适应数学单元测试。
- **`calib_test`**（`Tests/calib_test.cpp`）：独立标定文件解析自测工具。
- **`result_viewer`**（`Main/result_viewer.cpp`）：结果浏览程序，在 OpenCV 窗口内做三维浏览（鼠标旋转/平移/缩放、滑条移动光标、联动显示当时相机图像），不参与解算、无新增依赖。两种模式：①**结果模式**（默认）——载入一次解算的轨迹与 `pcd/` 点云整图浏览；②**采集回放**（加 `--ds <数据集根目录>`）——解码原始雷达流，按轨迹位姿把每一帧点摆到世界系，光标走到哪一帧点云就累积到哪一帧（当前帧品红高亮、其余按高度着色），默认按采集原速播放，可调速、可单步。用法：`result_viewer --traj <Output/Log/result/<seq>.txt> [--ds <数据集根目录>] [--img <图像目录>]`（结果模式的 `pcd/` 按轨迹文件位置取同级 `pcd/`；`--img` 可在任一模式下手动指定图像目录；采集回放的雷达外参/切帧/解码配置取自轨迹旁的 `<seq>_effective_params.yaml`，缺项用与 `replay_runner` 相同的默认值）。快捷键：`空格` 播放/暂停，`A`/`D` 单步一帧雷达，`Z`/`C` 上一张/下一张图像，`=`/`-` 倍速 ×2/÷2，`R` 复位视角，`Q`/`ESC` 退出。

*(注：VS 中的 `ALL_BUILD`、`RUN_TESTS`、`ZERO_CHECK` 为 CMake 标准辅助工程。)*

---

## 三、单帧数据是怎么流转的？

以 **LIVO（激光 + 惯导 + 视觉）模式** 为例，每处理一帧图像时刻 $t_{\text{img}}$ 的完整闭环如下：

1. **排号切包（`DataSync::MeasurementQueue::next`）**  
   当雷达点云和 IMU 时间都已覆盖 $t_{\text{img}}$ 时，队列先切出 $(t_{\text{last}}, t_{\text{img}}]$ 区间的 IMU 和激光点，标记为 **`LIO` 阶段**。
2. **IMU 前向预测与点云去畸变（`INS::ImuProcess::Process2`）**  
   逐对取出 IMU 样本，扣除零偏并做重力归一化后填入 `livo::Prediction`，调用 `filter_.predict(_state, step)` 推进名义状态与 19×19 协方差，把传播末态记为本帧先验 `state_propagat`，并将帧内所有激光点统一变换到 $t_{\text{img}}$ 时刻车体系。
3. **激光观测与迭代更新（`Fusion::LIVMapper::handleLIO`）**  
   - 降采样点云（首帧直接初始化体素地图 `Map`）；
   - 构造 `livo::LidarFrontend scan(...)`，将其 `linearize` 方法作为回调传给 `filter_->updateLidar(_state, state_propagat, max_iter, ...)`；
   - 滤波器在每次迭代候选位姿处回调 `scan.linearize(candidate, obs)` 重新查地图找平面、重算残差和 `N×6` 雅可比，收敛后一次性提交协方差更新；
   - 调用 `scan.insertIntoMap(_state)` 用后验位姿和后验协方差更新 `Map`。
4. **视觉观测与金字塔更新（`Fusion::LIVMapper::handleVIO`）**  
   - 队列紧接着发出同一时刻 $t_{\text{img}}$ 的 **`VIO` 阶段**包裹（不再重复积分 IMU，以刚刚激光更新后的 `_state` 作为先验 `state_propagat`）；
   - `VIOManager` 从稀疏视觉地图检索当前视野内的地图点并预变形参考图像块；
   - 调用 `filter_.updateVisual(...)` 从粗金字塔层到细金字塔层迭代：每步回调 `VisualObservation.cpp` 构建光度残差与雅可比（若某步光度均方误差增大或点移出视野，滤波器自动回滚到上一步有效位姿），结束后一次性更新协方差；
   - 用最终位姿提取新视觉地图点、更新参考块法向量，给点云赋 RGB 颜色并写出轨迹。

---

## 四、滤波器契约与接入自定义滤波器指南

### 1. 19 维状态向量约定（`Common/State.h`）

姿态增量采用**右乘李代数扰动**（`R_new = R * Exp(dphi)`），19 维误差状态排列顺序固定为：

| 索引区间 | 维度 | 对应 `StatesGroup` 成员 | 物理含义 |
| :--- | :---: | :--- | :--- |
| `0 .. 2` | 3 | `rot_end` | 机体到世界系旋转 $R_{wi}$（右扰动角 $\delta\phi$，rad） |
| `3 .. 5` | 3 | `pos_end` | 世界系位置 $p_{wi}$（m） |
| `6` | 1 | `inv_expo_time` | 相机逆曝光时间系数 $\tau$（无量纲） |
| `7 .. 9` | 3 | `vel_end` | 世界系速度 $v_{wi}$（m/s） |
| `10 .. 12` | 3 | `bias_g` | 陀螺仪零偏 $b_g$（rad/s；纯 LO 模式下复用为常值角速度） |
| `13 .. 15` | 3 | `bias_a` | 加速度计零偏 $b_a$（m/s²） |
| `16 .. 18` | 3 | `gravity` | 世界系重力加速度矢量 $g$（m/s²） |

### 2. 观测残差统一符号约定（`Filter/IFilter.h`）

激光前端与视觉前端输出的残差统一定义为：
```text
residual = h(candidate) - z
```
- **激光（`LidarObservation`）**：`H` 为 `N×6`（对应索引 `0..5` 位姿列），`residual` 为点到平面的有符号距离（m），`inverseVariance` 为对角观测噪声协方差的倒数 $R^{-1}$。
- **视觉（`VisualObservation`）**：前向模式 `H` 为 `N×7`（对应索引 `0..6` 位姿 + 逆曝光列；关闭曝光估计时第 7 列保持为 0），逆向组合模式 `H` 为 `N×6`；`residual` 为像素光度差，`meanSquaredError` 为有效像素均方光度误差。
- **职责铁律**：观测回调只负责在给定 `candidate` 处计算 `H` 和 `residual`（无有效观测时返回 `false`），**严禁在回调内叠加先验项或修改 `state.cov`**；负号（`-residual`）与先验约束统一由 `IFilter` 实现类内部处理。

### 3. 三步替换为你自己的滤波器

1. **新建实现类**：在 `Filter/` 下新建子目录（例如 `Filter/CustomFilter/`），创建继承自 `livo::IFilter` 的类，实现 `predict`、`updateLidar`、`updateVisual` 三个接口，并把新 `.cpp` 加入 `CMakeLists.txt` 的 `Filter` 目标。
2. **注入总调度**：
   - 测试或外部调用时，直接通过重载构造函数注入：`LIVMapper mapper(nh, std::make_unique<livo::CustomFilter>());`
   - 若要设为全局默认，仅需修改 `Fusion/LIVMapper.cpp` 第 20 行默认委托构造中的 `std::make_unique<livo::OriginalESIKF>()`。
3. **独立单测验证**：在 `Tests/FilterTests.cpp` 中实例化新滤波器，无需准备任何点云或图像数据集即可验证全部矩阵方程。

---

## 五、编译、调试与运行指南

### 1. 环境前置依赖

- **Visual Studio 2026**（含 `x64` C++ 工具集 `v145` 及内置 CMake / CTest）。
- **第三方静态库**（`x64-windows-static`，仓库不含，依赖清单见根目录 `vcpkg.json`）：Eigen3 5.0.1、yaml-cpp 0.9.0、PCL 1.15.1（连带 Boost 1.92.0）、OpenCV 4.12.0，版本锁定在 vcpkg 官方仓库提交 `52d8083`（2026-09-11）；OpenMP 由 VS 编译器自带。获取方式二选一：
  - **方式 A：复用已编译好的离线静态包（无需联网）**。离线包不在仓库内（约 9.2 GB），需另行获取。用 `-VcpkgRoot` 指定 vcpkg 目录（也可用环境变量 `VCPKG_ROOT`）、`-VcpkgInstalledDir` 指定其 `vcpkg_installed` 目录；两者都不传时，脚本默认找与仓库同级的工作区目录 `..\FAST_LIVO2_HU\ENV\vcpkg` 和 `..\FAST_LIVO2_HU\src\livo_core\build\vcpkg_installed`，存在才使用。
  - **方式 B：联网自动安装**。只指定 vcpkg 目录：首次配置时 CMake 按 `vcpkg.json` 自动执行 `vcpkg install`，装到 `build\vs2026\vcpkg_installed`。vcpkg 从 `https://github.com/microsoft/vcpkg` 或镜像 `https://gitee.com/mirrors/vcpkg.git` 克隆，其历史需包含提交 `52d8083`；OpenCV、PCL 要从源码编译，耗时较长。
- **解码库**（直读原始 `.lid` / `.dat` / `.imu` / `.mot` 时用，读 `.txt` 不需要）：仓库已随附在 `ThirdParty\calib_decoder\`，共 10 个文件——`CalibDecoder.dll` 及其依赖 `LidDecodeDll.dll`、`Base.dll`、`EpicEpr.dll`、`KS2900.dll`、4 个 `LjyyLaserSDK*.dll`，以及跳秒表 `leapseconds.ini`（2026-12-17 取自标定工程 `05_1_SpaticalCalibration` 的 `build\bin`）。运行时自动加载，无需安装；需要 VC++ 运行库（随 VS 安装）。

### 2. 一键生成 VS 解决方案并编译

在 PowerShell 中进入 `FAST_LIVO2_Modular` 目录执行：

```powershell
# 生成 FAST_LIVO2_Modular.sln 及 build/vs2026/，并编译 Release 版本
.\GenerateVS.ps1 -Build -Configuration Release

# 如需生成带调试符号的优化版（方便断点单步看变量）
.\GenerateVS.ps1 -Build -Configuration RelWithDebInfo

# 其他电脑：指定 vcpkg 目录与现成的离线静态包目录
.\GenerateVS.ps1 -Build -Configuration Release -VcpkgRoot <vcpkg目录> -VcpkgInstalledDir <vcpkg_installed目录>

# 其他电脑：没有离线包时只指定 vcpkg 目录，按 vcpkg.json 联网自动安装
.\GenerateVS.ps1 -Build -Configuration Release -VcpkgRoot <vcpkg目录>
```

生成后可直接双击打开 **`FAST_LIVO2_Modular.sln`**：
- `replay_runner` 已自动设为默认启动工程，且预置了 `Tests/synthetic` 合成静态测试集的调试参数，直接按 **`F5`** 即可启动运行和断点调试。

### 3. 运行单元测试

```powershell
ctest --test-dir build\vs2026 -C Release --output-on-failure
```

### 4. 命令行运行示例与三层配置体系

推荐采用**三层叠纸配置（后一层自动覆盖前一层）**，避免每次跑实验都复制 100 行参数：
```text
Config/
 ├── base_defaults.yaml            # Layer 1：算法底层默认（自动加载，平时无需打开）
 ├── devices/                      # Layer 2：一机一档（合并了相机内参+外参+电机标定，换设备才切）
 │    ├── 203G_26076410.yaml
 │    └── 133G_26086449.yaml
 └── run.yaml                      # Layer 3：日常任务（仅 ~8 行：preset.mode/scene + seq_name + pcd_save_en）
```
- `preset/mode` 支持 `livo`（激+惯+视）、`lio`（纯激+惯）、`lo`（纯激光）；
- `preset/scene` 支持：
  - **`auto`（推荐）**：首帧根据雷达中位测距 $r_{50}$ 自动定档 `voxel_size`（室内 `0.2m` / 街道 `0.5m` / 开阔室外 `1.0m`），运行期每帧平滑自适应 `filter_size_surf`（带防 `VoxelGrid` 溢出保护）、`max_range`、按点距缩放的新建体素平面门槛，以及按激光法向退化度自适应调整视觉权重 `vio/img_point_cov`；
  - `indoor` / `outdoor`：固定室内或室外预设档；
  - 在 `run.yaml` 中直接写出的任意参数项均优先覆盖 `preset` 与底座默认。
- 每次启动会自动把最终合并生效的全部参数落盘为 `Output/Log/result/<seq_name>_effective_params.yaml`，方便事后复盘与复现。

**（1）推荐用法：三层配置直跑原始设备目录**
```powershell
.\build\vs2026\Release\replay_runner.exe `
  --ds "D:\Data\HandData\203G_FASTLIVO2\Project_job546-09301040" `
  --device .\Config\devices\203G_26076410.yaml `
  --run .\Config\run.yaml
```

**（2）兼容旧版：`--params` + `--camera` 离线回放 `replay_runner`**
```powershell
.\build\vs2026\Release\replay_runner.exe `
  --ds .\Tests\synthetic `
  --params .\Tests\synthetic\synthetic.yaml `
  --camera .\Config\203G_26076410\camera_pinhole.yaml
```
- `--ds` 数据集目录结构约定：
  - **推荐（零中间文件直读）**：`Lidar/*.lid` + `Pos/*.dat`（或 `*.imu`）+ 可选 `Motor/*.mot`（旋转电机雷达自动转电机 0° 系→Body）+ 可选 `Image/M/*-M.JPG`（纯 LIO 模式允许无图像目录）。
  - **兼容旧版**：目录中无 `.lid` 或无 `.dat/.imu` 时，自动回退读取 `Lidar/*.txt` 与 `Pos/*_IMU.txt`（如 `Tests/synthetic`）。
  - 直读依赖运行期动态加载的 `CalibDecoder.dll`（按序查找：`.exe` 同目录 → 环境变量 `LIVO_CALIB_DECODER_DIR` → 本机默认联编目录 `E:\StoneRecord\ws-Work\05_1_SpaticalCalibration\build\bin` → 仓库随附副本 `ThirdParty\calib_decoder` → 系统 `PATH`）。单独分发 exe 时，把 `ThirdParty\calib_decoder\` 下的 10 个文件与 exe 放在同一目录；解码库有更新时用新文件覆盖该目录（联编目录存在时程序仍优先用联编目录的最新构建）。
- 运行输出默认写入 `Output/Log/`：
  - `Output/Log/result/<seq_name>.txt`：输出轨迹与速度（`t px py pz qx qy qz qw vx vy vz`）
  - `Output/Log/result/<seq_name>_effective_params.yaml`：本次运行合并生效的完整参数快照
  - `Output/Log/pcd/`：保存的三维点云（`.pcd`）与雷达位姿
  - `Output/Log/mat_pre.txt` / `mat_out.txt` / `imu.txt`：滤波更新前先验状态、更新后后验状态及 IMU 诊断日志

**（3）实时工况节流回放 `realtime_runner`**
```powershell
.\build\vs2026\Release\realtime_runner.exe `
  --ds "D:\Data\HandData\203G_FASTLIVO2\Project_job546-09301040" `
  --device .\Config\devices\203G_26076410.yaml `
  --run .\Config\run.yaml `
  --speed 1.0 --img-decim 3
```
- 支持 `--speed`（回放倍速）、`--img-decim N`（每 N 张图喂 1 张做视觉降频）、`--cap-img` / `--cap-lid`（积压上限保险丝）与 `--out <归档目录>`（同样兼容旧版 `--params` + `--camera`）。

---

## 六、从原始数据开始断点调试指南

如果你想拿设备实采的一段原始数据，从“文件读入”一路单步跟踪到“滤波更新与轨迹落盘”，按下面 4 步走最快：

### 1. 准备好原始设备目录（免导出中间 `.txt`）
现在可以直接把 `--ds` 指到设备原始采集工程目录（如 `D:\Data\HandData\203G_FASTLIVO2\Project_job546-09301040`），程序通过 `CalibDecoder.dll` 在内存里流式解码 `.lid`（固定雷达走 `CD_ReadLidStream`，旋转电机雷达检测到 `Motor/*.mot` 自动走 `CD_ReadLidMotor0Stream`）和 `.dat`/`.imu`（走纯 C++ 零依赖 `CD_ReadImuStream`，支持 `NavTech` 与 `ICM40609`），**不会在磁盘生成任何巨大的中间 `.txt`**：
```text
<原始设备目录>/
 ├── Lidar/
 │    └── *.lid               # 原始激光二进制（支持 203G Mid360 / 133G·123G·103G 旋转电机 / XT32 / JT128）
 ├── Pos/
 │    └── *.dat（或 *.imu）    # 原始惯导/组合导航二进制（优先 .dat > .imu > _IMU.txt）
 ├── Motor/                   # （可选）旋转电机雷达存在 *.mot 时自动解算至电机 0° 系
 │    └── *.mot
 └── Image/M/                 # （可选）中相机图像（文件名：GPS周-周内秒-毫秒_序号-M.JPG；纯 LIO 可省略）
      └── *-M.JPG
```
> **说明**：
> - 既有已导出 `.txt` 目录（如 `Tests/synthetic`、`nei2_133_449`、`nei3_203_410`）仍 100% 兼容：目录下无 `.lid` 时自动回退 `TxtLidReader`，无 `.dat/.imu` 时自动回退 `load_imu_txt`。
> - 旋转电机雷达如需覆写安装角或把电机 0° 系进一步转到 Body（B1）系以配合 `Config\133G_26086449\lio_params.yaml`，可在 YAML 中按需添加 `raw_calib:` 段（可选字段：`use_motor0`、`motor_mount_ang`、`motor_res_ang`、`motor_mount_t`、`motor_to_body_ang`、`motor_to_body_err`、`motor_to_body_t`；欧拉角遵循公司 BASE 库 ZYX 顺时针度约定）。
> - **提速小窍门**：只想单步跟算法流程时，新建小目录仅拷贝第 1 个 `.lid`、对应 `.dat` 和前 30~100 张 `.JPG` 即可秒级启动。

### 2. 选对匹配的设备配置文件
- **203G Mid360 原始数据**（如 `D:\Data\HandData\203G_FASTLIVO2\Project_job546-09301040`）：直接用 `Config\203G_26076410\lio_params.yaml` 与 `Config\203G_26076410\camera_pinhole.yaml`（零修改即可直跑）。
- **133G 旋转电机设备**（如 `nei2_133_449`）：参数用 `Config\133G_26086449\lio_params.yaml`（导出 `.txt` 时 `lidar_txt_format: 2`；原始 `.lid+.mot` 时按需在 `raw_calib:` 填入 `motor_to_body_*`），相机用 `Config\133G_26086449\camera_pinhole.yaml`。

### 3. 在 VS 2026 中切到 `RelWithDebInfo` 并配置启动参数
1. 双击打开 `FAST_LIVO2_Modular.sln`，将 VS 顶部配置下拉框从 `Release` 切换为 **`RelWithDebInfo`**（带 `.pdb` 调试符号，可断点单步看变量；若需要彻底关闭某一个文件的编译器优化以便逐行观察局部变量，可在该 `.cpp` 顶部临时加一行 `#pragma optimize("", off)`，调完删掉即可）。
2. 右键 **`replay_runner` → 属性 → 配置属性 → 调试 → 命令参数**，改为你的真实数据路径，例如：
   ```text
   --ds "D:\Data\HandData\fastlivo2-test\nei2_133_449" --params "Config\133G_26086449\lio_params.yaml" --camera "Config\133G_26086449\camera_pinhole.yaml"
   ```

### 4. 按数据流顺序下“黄金 6 断点”
按 **`F5`** 启动后，顺着下面 6 个断点就能把一帧数据从头跟到尾：

| 顺序 | 模块 | 文件与函数位置 | 单步到这里重点看什么 |
| :---: | :--- | :--- | :--- |
| **①** | 数据读入 | `Main/replay_runner.cpp`<br>`main()` 加载处 & `feed_lidar / feed_imu / feed_img` | 三路原始文件是否正常打开、样本数与起止时间戳是否对齐（解析细节进 `SensorIO/data_loaders.h`）。 |
| **②** | 时间切包 | `DataSync/MeasurementQueue.cpp`<br>`MeasurementQueue::next()` | 当前吐出的是上半场 `LIO` 还是下半场 `VIO`？`pcl_proc_cur` 切出了多少激光点、`m.imu` 收集了多少条 IMU？ |
| **③** | 惯导预测 | `INS/IMU_Processing.cpp` `Process2() → UndistortPcl()`<br>`Filter/OriginalESIKF/Prediction.cpp` `predict()` | 静止初始化是否完成（`imu_need_init == false`）？预测后的先验状态 `state_propagat` 和去畸变点云 `feats_undistort`。 |
| **④** | 激光更新 | `Lidar/LidarFrontend.cpp` `linearize()`<br>`Filter/OriginalESIKF/LidarUpdate.cpp` `updateLidar()` | `matches_` 匹配上了多少个体素平面？点面残差 `obs.residual`、雅可比 `obs.H`、每次迭代算出的修正量 `dx` 及收敛后的 `_state`。 |
| **⑤** | 视觉更新 | `Vision/VisualObservation.cpp` `buildForwardObservation()`<br>`Filter/OriginalESIKF/VisualUpdate.cpp` `updateVisual()` | 检索到多少历史视觉点 `total_points`？有效像素数 `n_meas`、光度均方误差 `meanSquaredError`、金字塔逐层更新后的 `_state` 与 `inv_expo_time`。 |
| **⑥** | 轨迹落盘 | `Fusion/LIVMapper.cpp`<br>`FlushImuRatePoses()` / `WriteEvoPose()` / `savePCD()` | 200Hz 轨迹平滑插值结果，以及退出循环后点云 `.pcd` 落盘。 |

> **多线程调试小技巧**：`replay_runner` 运行时有“主线程（喂数据）”和“`run_thr` 线程（跑 `LIVMapper::run()` 解算）”两条核心线程。如果想直接跳到第 N 帧，可在 `LIVMapper::handleLIO` 设**条件断点**（如 `frame_num == 10`）。

---

## 七、测试排错提示与常见雷区

### 1. 数据与配置常见问题
- **一启动就报“数据集目录不合规”或找不到 `CalibDecoder.dll`**：检查 `--ds` 目录下是否存在 `Lidar/`（含 `.lid` 或 `.txt`）和 `Pos/`（含 `.dat`、`.imu` 或 `*_IMU.txt`）；纯 LIO（`img_en: 0`）可无 `Image/M/`，开启视觉（`img_en: 1`）时图片必须在 `Image/M/` 下。若提示未能加载 `CalibDecoder.dll`，先确认 `ThirdParty\calib_decoder\` 完整（10 个文件）；使用仓库外的 exe 时，把该目录下的文件放到 exe 同目录，或设置环境变量 `LIVO_CALIB_DECODER_DIR` 指向该目录。
- **一直打印“背压等待 / 预滚扩容”不进解算**：99% 是 `preprocess/lidar_txt_format` 选错了（把 133G 数据用了 `0`，或把 203G 数据用了 `2`），导致解析出的雷达时间戳与 IMU 时间戳不在同一个数量级。
- **短片段数据跑完提示 `(无EKF更新)`、轨迹文件为空**：YAML 默认 `imu/init_mode: 1` 需要开头有**连续 5 秒严格静止**才会完成初始化；在此之前（最长等待 `init_timeout_sec: 30` 秒）雷达帧会被跳过。测几秒钟的截取短片段或全程晃动数据时，将 `init_mode` 改为 `0` 并把 `imu_int_frame` 调小（如 `20`~`50`）即可立即起算。

### 2. 实验管理与工程编译注意事项
- **连跑多组实验前先备份 `Output/Log/`**：`replay_runner` 每次都会覆写 `Output/Log/mat_pre.txt`、`mat_out.txt`、`imu.txt` 以及同 `evo/seq_name` 的轨迹文件。做 A/B 参数对比前，请先移走上一轮 `Output/Log/` 或修改 `seq_name`（`realtime_runner` 可直接用 `--out <目录>` 自动隔离归档）。
- **起始帧曾随线程调度漂移（已修，2026-12-17）**：`imu/init_mode: 1` 时，初始化在"静止检测器已锁定"的那一帧完成，**下一帧才开始解算**，所以起始帧是谁直接决定整条轨迹。修复前 `ImuProcess::Process2` 只看 `det_latched` 旗标，而该旗标由喂数据线程在 `imu_cbk → detector_update`（`Fusion/SensorCallbacks.cpp:38-40`）里置位，解算线程（`Main/replay_runner.cpp:150` 另起）处理每一帧时"此刻"旗标是否已置位，取决于两个线程谁快——离线回放喂得比实采快，同一份数据的起始帧会随编译产物、机器负载、目录里有没有 `Image/` 而变。实测（203G `Project_job546-09301040`，`img_en: 0`，修复前的程序各启动 8 次）：`Image/` 存在时 8/8 从第 4 帧起算（首个 `Raw feature num: 16251`）；把 `Image/` 移走后 8/8 从第 2 帧起算（`16466`）；两种起始的整条轨迹都不同（同一时刻位置直线距离最大差 14.9 cm，`mat_out.txt` 2673 行对 2675 行）。**修法**：按数据时刻判定——检测器首次锁定时记下 `det_latch_t`（`INS/IMU_Processing.cpp:175`），帧结束时刻 `pcl_end_time >= det_latch_t` 才封盘（`INS/IMU_Processing.cpp:453`），等价于在线实采的到达顺序（本组数据锁定时刻 1790736054.070 落在第 3 帧 1790736054.003~1790736054.099 之内，故第 3 帧完成初始化、第 4 帧起算）。**验证**：修复后 16 次启动试验（带/不带 `Image/` 各 8 次）全部从第 4 帧起算；纯雷达整轮带、不带 `Image/` 各跑一遍，`mat_out.txt`、`mat_pre.txt`、`imu.txt`、全部 pcd 逐字节一致，且与修复前"第 4 帧起算"的归档相同。**带图像模式（`img_en: 1`）的结果因此有变化**：修复前 2 次运行（不同编译产物）都在第 6 个解算包初始化（首个 `Raw feature num: 8112`），修复后在第 7 个包（`6580`，与实采一致），同一数据前后整条轨迹同一时刻位置直线距离最大差 6.5 cm；修复后连跑两遍，全部产物逐字节一致。该判定在 INS 内，`realtime_runner` 与在线版本走同一路径（本次仅对 `replay_runner` 实测）。
- **精确核对算法改动请看 `mat_out.txt`**：`mat_out.txt` 严格记录每次 EKF 更新完成瞬间的后验状态，在起始帧固定后（见上条）重复运行逐字节一致，最适合做零误差回归核对。开启 `uav/imu_rate_odom: true` 时的 200Hz 轨迹文件**开头若干行**仍受双线程调度时机影响：喂数据线程要等解算线程把 `initializing_` 清零（`Fusion/LIVMapper.cpp:283`）后才开始为轨迹缓存 IMU（`Fusion/SensorCallbacks.cpp:53`），解算线程起得越晚，开头缺的行越多。实测同一程序连跑两遍，开头相差 8 行，其余行逐位相同；解算线程晚启动时（`img_en: 0` 且无 `Image/`）开头少 197 行，另有 15 行有微米级差异（单轴最大差 6e-6 m）。对比轨迹时请跳过开头一段，或以 `mat_out.txt` 为准。
- **不要在 VS 中手动新建 `Debug` 配置**：第三方静态库（`vcpkg_installed/x64-windows-static`）均为 Release `/MT` 运行库，新建 `/MTd` 的 `Debug` 配置会导致链接冲突。日常测速用 `Release`，断点调试一律用 `RelWithDebInfo`。
- **30Hz 高帧率相机实时性掉速**：视觉前端设计工作频率约 10Hz，跑 `realtime_runner` 测 ~30Hz 相机数据时可加 `--img-decim 3`（每 3 帧取 1 帧），即可回到实时倍速以上。

### 3. 接入自研滤波器时的“四大必防雷区”
1. **残差符号别搞反**：激光与视觉前端输出的 `obs.residual` 统一为 **`h(x) - z`（预测减观测）**，滤波器求状态修正量时新息必须取负号（`-obs.residual`），漏掉负号会直接反向发散。
2. **协方差一帧只能更新一次**：同一帧内的多次激光重匹配或视觉多层金字塔迭代，都必须固定使用进入本阶段时的同一个先验协方差，**只在最后一轮有效迭代结束时提交一次 `state.cov` 更新**；若每步迭代都更新 `cov`，协方差会被重复缩减导致滤波器迅速失真发散。
3. **姿态误差是右乘扰动**：`StatesGroup`（`Common/State.h`）的姿态加减与前端雅可比 `H` 的前 3 列均基于**右乘扰动** $R \leftarrow R\operatorname{Exp}(\delta\phi)$。若自研滤波器内部采用左乘姿态误差，进出接口时必须乘 $R$ 做伴随变换。
4. **下标 `6` 是逆曝光，速度从下标 `7` 开始**：19 维状态中 `inv_expo_time` 插在位置（`3..5`）和速度（`7..9`）之间。从常规 15/18 维惯导滤波器迁移矩阵分块代码时，切忌把 `6..8` 当成速度块——写完新滤波器后先跑一遍 `ctest`（`filter_tests`），能立刻排查上述四类问题。

