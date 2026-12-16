# 多模态采集程序安装说明

适用硬件：Orbbec Astra Pro、ADT7880 毫米波雷达、Livox MID-70；适用系统：Windows 10/11 x64。

## 下载

从 GitHub `main` 分支直接下载：

1. [Acquire-realtime-windows-x64-20261210.zip](https://github.com/tulip627722-byte/signal-processing-multimodal-fusion/raw/refs/heads/main/releases/Acquire-realtime-windows-x64-20261210.zip)：必须下载，包含 Windows 上位机及全部 PC 端依赖。
2. [ADT7880-SD30-R5-BOOT-20261203.zip](https://github.com/tulip627722-byte/signal-processing-multimodal-fusion/raw/refs/heads/main/releases/ADT7880-SD30-R5-BOOT-20261203.zip)：仅当雷达没有兼容固件时下载。

请完整解压，不要直接在 ZIP 内运行程序。

## 包内文件

- `Acquire-realtime.exe`：正式采集入口。
- `LivoxBridge.dll`：已静态链接 Livox-SDK v2.3.1，不需要另装 Livox SDK。
- `OpenNI2.dll`、`OpenNI2/Drivers/`、`ds_capture.dll`：Astra Pro 深度和彩色运行文件。
- `drivers/orbbec/SensorDriver_V4.3.0.17.exe`：Orbbec Windows 设备驱动。
- `drivers/cp210x/`：ADT7880 控制串口使用的 Silicon Labs CP210x 驱动。
- `prerequisites/vcredist_x64_2013.exe`：OpenNI2 所需 VC++ 2013 x64 运行库。
- `prerequisites/vc_redist.x64_2015-2022.exe`：Livox 和彩色采集桥接所需 VC++ 2015–2022 x64 运行库。
- `calib.json`、`calibration_installation.json`：默认内参与安装位置配置，换安装结构后必须重新标定或修改。

## 安装

1. 右键 PowerShell，选择“以管理员身份运行”。
2. 进入解压目录，执行：

   ```powershell
   Set-ExecutionPolicy -Scope Process Bypass
   .\install-prerequisites.ps1
   ```

3. 安装脚本会安装两套 VC++ x64 运行库、CP210x 串口驱动，并启动 Orbbec 驱动安装程序。
4. 插入设备后，在设备管理器确认 Astra Pro 和 Silicon Labs CP210x COM 端口无黄色感叹号。

## 网络和设备配置

### ADT7880

- 雷达板端：`192.168.221.2`。
- 电脑有线网卡：`192.168.221.100/24`，不要设置同网段的重复地址。
- UDP：程序监听 `0.0.0.0:5001`，Windows 防火墙需允许入站。
- 串口：CP210x，`115200 8N1`；程序发送 `Stop D001`、`Start D000` 控制采集。

若板端尚未安装兼容固件，解压 `ADT7880-SD30-R5-BOOT-20261203.zip`，把 `BOOT.BIN` 复制到 FAT32 SD 卡根目录。先保留原卡或原镜像，断电换卡后再启动。该镜像只适用于本项目对应的 ADT7880/ZU5 硬件。

### Livox MID-70

- 不需要 Windows 设备驱动；程序通过以太网和 `LivoxBridge.dll` 连接。
- MID-70 与 ADT7880 应使用独立网卡或不同网段。
- Windows 防火墙需允许 `Acquire-realtime.exe` 的 UDP 通信。
- 固件最低版本为 `10.04.0`。

### Orbbec Astra Pro

- 深度流使用包内 OpenNI2/Orbbec 驱动。
- 彩色流是标准 UVC，使用 Windows Media Foundation。
- 建议连接 USB 3.x 端口；运行前关闭 OrbbecViewer、NiViewer 等可能占用相机的程序。

## 验证

无硬件软件自检：

```powershell
.\Acquire-realtime.exe --self-test --delay 0 --duration 3 --fps 2
```

真机检查：

```powershell
.\Acquire-realtime.exe --list-cameras
```

随后打开 GUI，分别确认 RGB、Depth、ADT7880 点云和 MID-70 点云持续刷新。采集完成后检查 `meta.json`；只有真实传感器均有效时 `validForCalibration` 才会为 `true`。

## 校验

仓库中的 `releases/SHA256SUMS.txt` 提供每个下载文件的 SHA-256。下载后可执行：

```powershell
Get-FileHash .\Acquire-realtime-windows-x64-20261210.zip -Algorithm SHA256
```
