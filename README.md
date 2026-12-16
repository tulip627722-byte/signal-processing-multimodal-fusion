# 多模态感知信息实时融合系统

项目成员：余佳欣、苟怡菲、闫傲雪

面向室内验证、普通室外 3–7 m 与后续矿山感知场景，构建 **ADT7880 毫米波雷达 + 视觉相机 + Livox MID-70 激光雷达** 的多源同步采集、标定与融合平台。

---

## 一、项目目标

### 考核指标

| 项 | 目标 |
|---|---|
| 项目目标 | 多模态感知信息实时同步采集、可视化与后续识别融合，逐步交付完整系统 |
| 硬件平台 | ADT7880 毫米波雷达 + 视觉相机 + Livox MID-70 激光雷达 |
| 丢帧率 | `< 1%` |
| P95 预览时延 | `≤ 2` 个帧周期 |
| 稳定性 | 连续 `30 min` 无异常断流 |
| 几何验证 | 独立数据三维板心误差 `≤ 0.15 m` |

### 技术路线

贯穿「理论 → 仿真 → 实现 → 工程化」：

1. **理论与算法**：FMCW 雷达原理、信号处理与融合
2. **仿真与算法验证**：MATLAB 处理链（距离–多普勒 / CFAR / 近场 Bartlett / 聚类）
3. **实时采集实现**：C# WinForms 四路同步采集上位机
4. **工程化训练**：时空同步与校准、无硬件自测、压力测试、代码工程化

### 场景与传感器路线

- **室内 / 短距对照**：Astra Pro 深度相机
- **普通室外 3–7 m**：优先验证被动双目 Stereolabs ZED 2i
- **车载 / 露天矿 / 长期工业部署**：ZED X 级工业双目 + LiDAR 融合

最终型号需在真实多云、逆光、粉尘、振动条件下完成 3 / 5 / 7 m A/B 测试。

---

## 二、已完成成果

### 1. 相机–毫米波雷达标定

已完成深度相机到 ADT7880 雷达坐标系的外参标定与投影验证。

- 相机坐标：X 向右、Y 向下、Z 向前；雷达坐标：X 向右、Y 向前、Z 向上。
- 正式外参留出板心误差由 `0.473 m` 降至 `0.150 m`。
- 五组实验平均三维误差由 `0.359 m` 降至 `0.102 m`，留一验证 `4 / 5` 组达到 `0.15 m` 门限。

![相机–毫米波雷达坐标对齐前后](docs/extrinsics/alignment_before_after.png)

![相机目标中心补偿与留一验证](docs/experiments/2026-11-05/center_alignment_before_after.png)

### 2. LiDAR–毫米波雷达标定（2026-12-02）

使用 `12-2-3` 的 2–7 m 五组室内静态棋盘数据，完成 Livox MID-70 到 ADT7880 的外参标定。

- 标定前板心误差中位数：`241 mm`。
- 平移拟合后误差中位数：`62 mm`。
- 整组留一验证误差中位数：`80 mm`，满足当前 `150 mm` 适用性门限。
- 正式安装平移为 `[0, 0, -0.145] m`，并补偿约 `4.65°` 的安装斜角。

正式外参文件为 `matlab/lidar_radar_extrinsics.json`。

![2026-12-02 LiDAR–毫米波雷达标定汇总](docs/images/20261202_lidar_radar_calibration_summary.png)

### 3. 三点云统一与融合

深度相机、MID-70 和毫米波点云均转换到 ADT7880 坐标系。墙体、地面和棋盘区域的整体轮廓基本重合，毫米波稀疏点能够落在对应目标附近。剩余差异主要来自毫米波点数稀疏、LiDAR `1000 ms` 累积窗口和传感器采样时刻差异。

![2026-12-02 三点云融合结果](docs/images/20261202_view_take_three_cloud_fusion.png)

### 4. 多模态实时采集与自动处理

- C# WinForms 上位机统一采集雷达 ADC、RGB、深度和 MID-70 数据，并记录帧时间轴、丢包和设备状态。
- ADT7880 SDK 实时点云、RGB-D 和 MID-70 已在同一窗口稳定显示；当前页面是实时采集与可视化，不将识别结果误称为已完成的实时融合。
- MATLAB 完成距离–多普勒、CFAR、近场 Bartlett、聚类和点云转换。
- `auto_process_and_view` 可串联执行数据处理、LiDAR 标定和 `view_take` 播放；正式外参不会被未通过验证的实验候选自动覆盖。

![多模态采集与可视化上位机](docs/images/multiview-dashboard.png)

![2026-12-10 ADT7880 SDK 实时采集界面](docs/images/20261210_realtime_capture.png)

截图所示为当前可运行版本：Astra Pro RGB-D、ADT7880 毫米波实时点云和 Livox MID-70 同窗预览，采集状态、帧率和点数均在界面中显示。识别模型尚未并入该页面，列入下一阶段计划。

完整结论见 [2026-12-02 标定与三点云融合结论](docs/20261202-calibration-conclusion.md)，复现说明见 [docs/lidar-radar-alignment.md](docs/lidar-radar-alignment.md)。

### 当前状态与下一步

项目已完成多传感器同步采集、时间轴记录、相机标定、LiDAR 标定、三点云统一坐标和离线融合验证，并已接入 ADT7880 SDK 实时点云接收、逐帧 NPY 落盘和实时预览。当前阶段重点是把识别模型接入采集与融合链路，并继续验证动态目标、硬件级时间同步、实时延迟和连续稳定性。

---

## 三、仓库结构

```text
signal-processing-multimodal-fusion/
├─ capture/                C# WinForms 同步采集程序（相机 / 雷达 / LiDAR / 深度 / 预览）
│  ├─ app/                 采集上位机源码与 build.ps1
│  ├─ docs/                采集说明、进度、固件改动、丢帧排查
│  └─ native/LivoxBridge/  MID-70 原生桥接（C++/CMake）
├─ matlab/                 信号处理链与外参标定 / 验证工具
│  ├─ algorithm/           距离 FFT / CFAR / 近场 Bartlett / 聚类
│  ├─ tools/               外参标定、候选求解、残差与板心验证
│  └─ verify_range_fft/    距离 FFT 验证 GUI
├─ docs/
│  ├─ extrinsics/          雷达–相机外参标定结果与坐标投影说明
│  ├─ experiments/2026-11-05/  室外 3–7 m 棋盘实验报告
│  └─ images/              文档配图
└─ README.md
take/
├─ radar_adc.mat             毫米波原始 ADC
├─ radar_frames.csv          雷达帧完整性和丢包统计
├─ color/*.png               RGB 帧
├─ depth/*.png               16-bit 深度帧
├─ lidar/*.bin               LIVOXBIN_V3 原始笛卡尔记录（兼容读取 V1/V2）
├─ lidar_frames.csv          LiDAR 批次时间与完整性统计
├─ depth_scale.txt
├─ manifest.csv              四路统一时间轴
└─ meta.json                 设备、模式、内参、帧率、统计与告警
```

---

## 四、快速运行

### 直接下载完整运行包（推荐）

不需要配置编译环境，直接下载：

- [完整采集程序与驱动](https://github.com/tulip627722-byte/signal-processing-multimodal-fusion/raw/refs/heads/main/releases/Acquire-realtime-windows-x64-20261210.zip)：采集程序、相机/雷达/LiDAR 运行文件、Orbbec 驱动、CP210x 串口驱动和 VC++ x64 运行库。
- [ADT7880 SD 启动镜像](https://github.com/tulip627722-byte/signal-processing-multimodal-fusion/raw/refs/heads/main/releases/ADT7880-SD30-R5-BOOT-20261203.zip)：ADT7880 配套 SD 启动镜像；雷达已能从 `192.168.221.2:5001` 输出点云时不需要重复刷写。

解压第一个压缩包，以管理员身份运行 `install-prerequisites.ps1`，然后运行 `Acquire-realtime.exe`。完整安装、接线、网卡和防火墙设置见 [运行包安装说明](releases/INSTALL.md)，文件哈希见 [SHA-256 校验表](releases/SHA256SUMS.txt)。

没有硬件时可先验证运行包：

```powershell
.\Acquire-realtime.exe --self-test --delay 0 --duration 3 --fps 2
```

自检通过只表示软件和文件结构完整；真机验收仍需分别确认 Astra Pro、ADT7880 和 MID-70 都有真实数据。

### 从源码构建

采集程序（.NET Framework 4.0 / WinForms / x64，系统 `csc.exe` 构建）：

```powershell
cd E:\leida\radar-camera-alignment\capture\app
.\build.ps1 -OutputName Acquire-realtime.exe
.\bin\Acquire-realtime.exe
```

### ADT7880 毫米波实时点云（当前正式模式）

采集程序现在默认使用 ADT7880 SDK 板端实时点云，不需要 FPGA 诊断工程或 JTAG 采集器。启动前确认：

- 板端 SDK/BOOT 程序已启动，雷达网口地址为 `192.168.221.2`；
- 电脑连接雷达网口的有线网卡配置为 `192.168.221.100/24`；
- 控制串口使用雷达 CP210x 串口（通常为 `COM3`），参数 `115200 8N1`；
- 防火墙允许 UDP 入站端口 `5001`。

程序监听 `0.0.0.0:5001`，只接收来源 `192.168.221.2` 的点云。开始采集时自动发送 `Stop D001 → Start D000`，结束时发送 `Stop D001`。每个完整点云帧会实时写入：

```text
take/
├─ radar/*.npy             float32 (N,6): X Y Z 强度 径向速度 分簇号
├─ radar_pointcloud.csv    每帧索引、时间戳和点数
├─ radar_frames.csv        帧完整性与丢帧统计
└─ manifest.csv            与 RGB、Depth、MID-70 共用的统一时间轴
```

空闲时也可以在 GUI 中启动“毫米波实时预览”检查点云是否正常返回；预览和正式采集使用同一 UDP 接收与组帧逻辑。MATLAB `compute_take` / `compute_all` 可直接读取上述 NPY，并将三路点云统一到 ADT7880 坐标系。FPGA 诊断模式仍保留用于旧版 ADC 批量回传，不能与 SDK 实时模式同时使用。

无硬件四路全链路测试：

```powershell
.\bin\Acquire-realtime.exe --self-test --delay 0 --duration 3 --fps 2
```

MATLAB 单组或批量处理：

```matlab
cd('E:\leida\radar-camera-alignment\matlab')
run_compute_interactive
```

MID-70 原始记录生成 PLY 点云：

```powershell
cd E:\leida\radar-camera-alignment\capture\app
.\export-lidar.ps1 -TakeDirectory "完整take目录" -Merged
```

空间对齐继续以 ADT7880 雷达坐标 `X右 / Y前 / Z上` 为统一坐标：相机使用已有 `camera→radar` 外参，MID-70 使用 `matlab/lidar` 中的 `lidar→radar` 框架。流程见 [docs/lidar-radar-alignment.md](docs/lidar-radar-alignment.md)。

更多采集格式与设备说明见 [capture/README.md](capture/README.md)，自动测试与 30 分钟压力测试结果见 [docs/multiview-validation.md](docs/multiview-validation.md)，MID-70 原生桥接见 [capture/native/LivoxBridge/README.md](capture/native/LivoxBridge/README.md)。

更多分支说明见 [docs/BRANCHES.md](docs/BRANCHES.md)，历史课设资料见 [docs/legacy-course-design/README.md](docs/legacy-course-design/README.md)。

在线操作手册：[三模态点云融合执行手册](https://guide.tulip.yu/docs/offline-fusion-workflow.html)

无需网页部署也可直接查看 Markdown 版：[三模态点云融合操作指南](docs/offline-fusion-guide.md)

---

## 五、后续计划

1. 接入目标识别模型，明确输入（RGB-D / 毫米波 / LiDAR）与输出类别、位置和置信度。
2. 将识别结果接入实时采集界面，与三路点云和 RGB-D 统一时间轴显示。
3. 接入 MID-70 真机，验证 PTPv2 / PPS 时间同步与断流恢复，并开展动态目标测试。
4. 在识别模型接入后评估实时延迟、丢帧率 `< 1%`、P95 时延 `≤ 2` 帧周期与连续 `30 min` 稳定性。
