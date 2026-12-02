# 3.2 —— 距离参数按固件改正版

3.2 = 3.1 + **把测距参数改成固件里的真实值**。全自写、零二进制、无经验系数。

## 一、改了什么

原来的距离换算用的是 **chirp 周期 67 µs** 当斜坡时间。固件 `mmw_message.c` 里写的是：

```c
.startFreq = 77.000f;   .fm = 4000;        // 4 GHz
.chirpT0 = 2.00f;   .chirpT1 = 60.00f;     // ← 上升沿只有 60 µs
.chirpT2 = 5.00f;   .chirpT3 = 0.00f;      // 周期 = 2+60+5+0 = 67 µs
.adcSampleFreq = ADC_CLOCK_16P67M;         // 250 MHz / 15 = 16.667 MHz
.adcSamplePoint = 1024;
```

所以 `process_final.m` 现在这样算：

```matlab
T0 = 2e-6; T1 = 60e-6; T2 = 5e-6; T3 = 0;
Tchirp = T0+T1+T2+T3;      % 67 µs，只用于速度
Tramp  = T1;               % 60 µs，斜率用它
slope  = fm / Tramp;
dR     = c*Fs/(2*slope*NfftR);    % = 3.66 cm/bin
dv8T   = lambda/(2*Ndop*8*Tchirp);
```

**没有任何经验系数**（原来的 `rangeScale` 已删除）。`rangeOffsetM` 保留但默认 0，留给将来的偏移标定用。

修正前 dR = 4.09 cm（+12%），修正后 3.66 cm。

## 二、现在的残差（板子差分法实测）

| 标注 | 深度板 | 雷达 bin | 雷达 m | 雷达−深度 | 相对 |
|---|---|---|---|---|---|
| 2.0 m | 1.94 | 58 | 2.09 | **+0.15** | 7.8% |
| 2.5 m | 2.42 | 72 | 2.60 | **+0.18** | 7.4% |
| 3.0 m | （深度差分失败） | 86 | 3.11 | — | — |

**残差约 +0.16 m / 7%。** 顺便验证了一件事：去掉 12% 的斜率错误之后，2 米那组的板子峰从错误的 bin 68 挪到了正确的 **bin 58**，说明参数改对之后峰识别也变准了。

## 三、这 7% 到底是什么，还没定

两个模型都能拟合这两个点：

| 模型 | 参数 | 残差 |
|---|---|---|
| 固定偏移 | `r = r + 0.17` | 0.15 / 0.18 → 误差 < 3 cm |
| 比例误差 | `r = 1.075 · r` | 2.09/2.60/3.11 vs 1.94/2.42/2.93 → 误差 < 3 cm |

两个点跨越只有 0.5 m，分不出"加常数"还是"乘系数"。

**判别方法**：再采 1.0 / 1.5 / 4.0 / 5.0 m 四组板子（有板无板成对），6 个点一起拟合
`rng = a·bin + b`：

- `b ≈ 0`、`a` 大 7% → 比例误差（改斜率或带宽）
- `b ≈ 0.17`、`a` 正常 → 固定偏移（射频链群时延，约 1.1 ns，`rangeOffsetM` 设 −0.17 即可）

## 四、顺带查到的疑点

厂家库 `analog.c` 里有个寄存器换算：

```c
ch1Df = round(fm * 131.072 / (ch1StepNum - 1));
fmcwActualFM = ch1Df * (ch1StepNum - 1) * 1200 / pow(2,18);   // MHz
```

按 4 GHz / 7500 步代进去，算出来是 **2400 MHz**，不是 4000。要么量纲我读错了，要么实际扫频只有标称的 60%。
没有数据手册没法定论，先记在这里。

## 五、用法

### 图形化选择文件（推荐）

在 MATLAB 命令窗口运行：

```matlab
cd('E:\leida\3.2\matlab')
run_compute_interactive
```

界面支持：

- 单组计算：选择采集目录中的 `radar_adc.mat`。
- 批量计算：选择包含多组采集的父目录，例如 `E:\leida\11-5`。
- 稳定主分支默认零补偿；需要试算时可在界面手动输入距离、方位和俯仰偏差。
- 结果统一保存在 `3.2\results\takes`。

### 命令行调用

```matlab
cd <3.2>\matlab
compute_all                                        % 计算新数据，并自动尝试 LiDAR→雷达标定
compute_all([], struct('root','...\takes\11-4'))   % 指定采集根目录
compute_all([], struct('autoCalibrate', false))    % 只计算雷达/深度，关闭自动标定
auto_process_and_view                              % 计算、标定并打开最新结果
```

采集 GUI 在采集落盘后会自动启动 MATLAB 并调用 `auto_process_and_view`；因此通常不需要再手动改外参或运行命令。若电脑未安装在常见 MATLAB 路径，GUI 会记录提示，此时仍可从 MATLAB 手动运行该入口。

### 雷达/相机对齐规则

- 时间：用 `radar_frames.csv` 中每个雷达物理帧的首包/末包时刻中点，匹配最近的深度帧和彩色帧。
- 坐标轴：相机 `X 右 / Y 下 / Z 前` 转为雷达 `X 右 / Y 前 / Z 上`。
- 平移：默认相机光心在雷达原点上方 `0.10 m`，来自装机尺寸，属于安装估计，不是精密外参标定。
- 旧的“每帧用 2% 高度分位数拉到地面”会随场景漂移，默认已关闭；仅可用 `useFloorAlignment=true` 复现旧结果。
- 外参唯一来源是 `radar_camera_extrinsics.json`。其中 `cameraToRadarR` 把相机点旋转到雷达轴；当前 `cameraOriginInRadarM=[-0.0093,-0.0063,0.1000] m`。X/Y 来自五组同步表面拟合，另一整组随机留出验证；Z=10 cm 仍来自安装测量，因为当前正前方数据不能独立约束垂直平移。
- `view_take` 的深度点云已经通过相机→雷达外参转换到 ADT7880 坐标；take 同时包含 `lidar_frames.csv` 和 `lidar/*.bin` 时，前三格显示毫米波、深度和 MID-70，第四格直接以 3D 方式叠加三路统一坐标点云，便于检查是否重合。
- `compute_take` 保留原始 16-bit 深度图不动，并在反投影后执行边缘飞点、小区域、固定 ROI、15 mm 体素和孤立体素清理。`res.mat` 中 `depthPts` 是清理后主点云，`depthPtsRaw` 是按 `stride` 抽样的原始审计点云，`depthFilterStats` 保存逐帧统计。播放器可切换原始/清理显示，融合始终使用清理后主点云。
- MID-70 默认累计当前毫米波帧之前 1000 ms，可用 `'lidarWindowMs', 500` 等参数调整；第四格不读取 RGB 图片，也不需要连接相机或导出工厂标定。
- `compute_take` 的抽样模式（`maxFrames`）必须指定 `outputFile`，防止诊断工具覆盖正式 `results/takes/*_res.mat`；正式结果会记录 `resultMode/fullFrameCount/processedFrameCount`。
- `compute_all` 默认在批量计算后自动运行 LiDAR→雷达标定；传入 `struct('autoCalibrate', false)` 可关闭。标定失败不会覆盖已有有效候选。
- `auto_process_and_view` 是采集后的单命令入口：自动计算新 take、运行标定并打开最新结果。`view_take` 会递归扫描 `results`（包括 `diagnostics`）并使用最新的 `applicable=true` 外参；也可以显式传入 `lidarExtrinsicsFile`。
- 修改外参文件后重新运行 `compute_all([], struct('force',true))`。每个结果的 `metaOut` 会保存实际使用的旋转矩阵、平移和外参状态。

## 六、工具

| 脚本 | 用途 |
|---|---|
| `tools\residual_check.m` | 板子差分，量当前参数下的残差（就是上面那张表） |
| `tools\alignment_report.m` | 把雷达点投影到同步深度图，报告空间残差与时间误差 |
| `tools\calibrate_extrinsics_from_res.m` | 仅用九组 `res.mat` 点云差分，生成含角度、平移、测距偏差及六折验证的候选外参 |
| `tools\calibrate_camera_radar_translation.m` | 固定相机轴向旋转，只拟合相机→毫米波平移；输出五折整组留出、测距混淆检查和候选 JSON |

### 基于 3.2 点云标定三脚架角度

```matlab
cd <3.2>\matlab
addpath tools
report = calibrate_extrinsics_from_res;
```

输出在 `results\extrinsics_calibration`。脚本不会覆盖正式外参；只有报告为 `PASS`、候选 JSON 中 `applicable=true` 时才能显式应用：

```matlab
candidate = fullfile('..','results','extrinsics_calibration','radar_camera_extrinsics_candidate.json');
compute_take(takeDir, struct('extrinsicsFile', candidate));
```

候选中的 `radarRangeBiasM` 会作为独立雷达测距补偿应用，不会混入相机到雷达的平移向量。

### 清理后重新校准相机平移

```matlab
cd('E:\leida\radar-camera-alignment\matlab')
compute_all([], struct('root','E:\leida\11-18','force',true))
addpath tools
report = calibrate_camera_radar_translation;
```

校准器固定 `cameraToRadarR`，只在当前平移附近搜索 `X/Y ±5 cm、Z ±2 cm`。候选必须同时通过整组留出中位 `≤0.15 m`、P90 `≤0.30 m`、相对改善 `≥20%`、不贴搜索边界以及“加入雷达测距偏差后平移变化 `≤2 cm`”门禁，才会标为 `applicable=true`。输出位于 `results/camera_radar_translation_candidate/`，不会自动覆盖正式外参。MID-70 只作辅助检查，因为现有 MID-70 标定曾由深度棋盘中心引导，并非独立真值。
| `tools\board_diff.m` | 同上，早期版本 |
| `tools\verify_range.m` | 用 res 点云核对板子距离 |

### MID-70 与毫米波采集验收

MID-70 保存的是设备原生笛卡尔 XYZ，不使用深度相机的针孔反投影。采完后运行：

```matlab
addpath('lidar')
report = inspect_lidar_radar_take(takeDir);
```

它会检查 LiDAR 原始批次、反射率、坐标范围、毫米波丢包和两路时间配对，并绘制激光点云与时间差。需要生成毫米波检测点并与激光点云并排查看时，使用：

```matlab
report = inspect_lidar_radar_take(takeDir, struct('processRadar', true));
```

在 `lidar -> radar` 外参正式标定前，两路点云不会强行叠加。

LiDAR 或相机安装位置变化后，在采集程序点击“安装位置…”保存相对毫米波的 `[右, 前, 上]` 初值；MATLAB 的 `lidar_radar_calibration_config` 会自动读取 `capture/app/calibration_installation.json`。也可以直接编辑配置模板，然后运行：

```matlab
addpath('lidar')
config = lidar_radar_calibration_config();
report = run_lidar_radar_auto_calibration(config);
```

也可以让批处理在计算完所有 take 后自动标定并生成候选外参：

```matlab
compute_all([], struct('autoCalibrate', true));
view_take;
```

自动标定要求所选 take 是包含棋盘、深度、LiDAR 和雷达数据的静态采集组。标定失败不会覆盖已有外参；`view_take` 会回退到最近一次有效结果。

程序自动提取棋盘中心、补偿倾斜板面、拟合外参并生成候选 JSON 和标定前后实景图，不覆盖正式外参。
| `tools\measure_gate.m` | CFAR 门限对比（1.60 / 1.53） |
| `tools\compare_dump.m` | 两版算法逐帧对比 |
