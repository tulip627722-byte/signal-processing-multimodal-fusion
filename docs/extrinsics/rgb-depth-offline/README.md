# RGB/Depth 离线候选标定（2026-12-10）

本目录保存基于 `12-2-2` 和 `12-2-3` 棋盘采集的离线 RGB→Depth 尝试结果。

## 状态

结果状态为 `candidate_review`，不能作为正式外参使用。质量检查显示法向误差中位数约 `10.8°`、平面偏差 P95 约 `4.62 m`，说明现有 RGB/Depth 帧不能可靠恢复两路相机的物理外参。候选矩阵仅供第三方程序做兼容性试投影，不代表已验收标定。

## 文件

- `rgb_depth_extrinsics_candidate.json`：RGB 光学坐标 → Depth 坐标。
- `rgb_radar_extrinsics_candidate.json`：由上述候选与正式 Depth→ADT7880 外参连乘得到。
- `mid70_rgb_extrinsics_candidate.json`：正式 MID-70→ADT7880 外参与上述候选组合得到。
- `sample_errors.csv`：逐样本误差。
- `calibrate_rgb_depth_offline.m`：可复现实验脚本。

数据分支包含此前整理的 11-4、11-5 和 12-2-3 原始采集集（RGB、Depth、雷达、MID-70 及时间轴）；这些数据通过 Git LFS 管理。

正式可用的 MID-70→ADT7880 外参仍以 `matlab/lidar_radar_extrinsics.json` 为准；不要用本目录候选覆盖正式文件。
