# RID Workbench

基于 ESP32-S3 的无人机远程识别（RID）接收与实验工作台，面向中国大陆广播场景。手机或电脑连接设备热点后，可在浏览器查看收到的身份和位置，也可在发射界面使用模拟数据。

> 当前版本：2.30。在 2.29 四标准协议栈与协议深度透视基础上，全面升级 **反欺骗逼真度与物理一致性引擎**：动态精度随机游走（按高度/遮挡/RTK 能力随时间变化）、气压高度与起飞海拔/QNH 物理联动、跨小时单调同源时间戳、7 类机型差异化运动学档案、悬停 `C1` 平滑 GPS/IMU 微漂、飞手动态走动（`LIVE_GNSS`）、真实大疆 IEEE MAC OUI 与隐藏/拟真 SSID、每机独立连续 `+1` 计数器、硬件级发送 Jitter 以及同一架机 `< 15 ms` Wi-Fi/BLE 同源配对广播。

版本变化见 [更新日志](CHANGELOG.md)，最新同步与验证说明见 [2.30 发布说明](docs/releases/2.30.md) 与 [2.29 发布说明](docs/releases/2.29.md)，预编译固件见 [GitHub Releases](https://github.com/HengX019/rid-workbench/releases)。

自 2026-12-13 起，本仓库与实体 ESP32-S3 保持同步并已演进至 **`v2.30` 实机验证版**；源码中的 `RID_Workbench/map_picker.h` 包含设备本地扩展离线底图（中国城市、省界／国界概览线、历史地市界线与历史县城）及离线优先搜索功能，侦测页支持高德在线街道／卫星图与 WGS-84 ↔ GCJ-02 自动纠偏。历史区划与地名仅供离线概览，原始地图数据的来源与再分发许可说明见 `RID_Workbench/OFFLINE_MAP.md`。

## 实机验证记录

- **开发板硬件**：已在 ESP32-S3 N16R8（16 MB Flash / 8 MB OPI PSRAM，覆盖常规 `68:4018` Flash 与 **XMC `20:7018`** Flash 两种批次）完成实机烧录、启动、Wi-Fi 热点接入、Web 控制台交互及长时间发射／侦测验证。
- **接收端互操作**：已在实体无人机与 DJI RC Pro 2（「嗖嗖fly」）上实机验证 200 台模拟机型 100% 识别、四标准（`ASTM F3411-22a` / `GB 42590-2023` / `GB 46750-2025` / 双标准同发）广播解析、同机 `Wi-Fi + BLE` 双通道合并与反欺骗物理一致性升级（`v2.30`）。

## 功能

- 监听设备支持的 **2.4 GHz Wi-Fi 和 Bluetooth LE** RID 广播，展示收到的身份、位置和其他有效字段；不接收 5.8 GHz Wi-Fi。
- 根据广播中明确的型号自述或本地 SN 前缀库显示英文机型名，例如 `mavic4pro`、`mini5pro`、`neo2` 和 `antigravitya1`。前缀未收录或存在歧义时保留未知或候选信息，不能保证识别全部机型和生产批次。未实现 UOM 按 SN 自动查询。
- 支持单机和多机模拟广播，使用虚拟身份和轨迹；其他接收器能否显示型号取决于其解析方式。请仅在适合的受控环境中使用发射功能。
- 发射选点地图内置中国及周边的简化海岸线、427 个中国城市、省界／国界概览线，以及 1,870 个历史县城与历史地市界线，断网可用，并支持城市／历史县城离线优先搜索。可向浏览器导入自行取得的 XYZ 离线瓦片；内置概览没有街道和建筑。IP 粗定位与本地未命中时的地点搜索需要联网。
- 电脑客户端可在预先启用后台监听后检测相应 ESP32 USB 插入。网页通过设备 Wi-Fi 访问；USB 用于供电和检测设备。macOS 提供应用源码与构建脚本；Windows 提供源码与本机编译脚本，尚未在 Windows 实机验证。

## 硬件与使用

- ESP32-S3 N16R8，16 MB Flash，8 MB OPI PSRAM。
- 设备启动后连接其 Wi-Fi 热点，浏览器访问 `http://192.168.4.1/`。新设备默认热点名称 `RID-Test-ESP32`；已有设备沿用保存的热点设置。默认热点无密码，设备控制通过局域网 HTTP 提供；在公开场所使用前，请在设备设置中设置热点密码，避免不受信任的人连接。
- 点击“开始监测”查看接收记录。飞机未发送位置、接收链路不匹配或信号未被收到时，页面无法凭空显示数据。
- 固定参数和模拟发射页面均支持单指或鼠标拖动、点击选点；手机双指捏合缩放，电脑鼠标滚轮缩放。缩放以双指中点或鼠标位置为中心，不会改变选定坐标。详细离线瓦片的格式和浏览器存储限制见 `RID_Workbench/OFFLINE_MAP.md`。
- 设备设置提供短时接收诊断和导出。分享诊断前请自行去除位置、序列号等不希望公开的信息。

影翎 A1 起桨后用户报告未识别；现有记录不能证明原因，仍需实际运行时的室外原始诊断。不要将型号库条目理解为该机型已完成实机兼容验证。

## 预编译固件直接烧录

可在 [GitHub Releases (`v2.30`)](https://github.com/HengX019/rid-workbench/releases/tag/v2.30) 下载对应 ESP32-S3 N16R8（16 MB Flash / 8 MB OPI PSRAM）的预编译 `.bin` 固件与 `SHA256SUMS.txt`：

- **全新空白板单文件整刷**（会清空 `0x9000` NVS 区域并恢复默认热点 `RID-Test-ESP32`）：
  - 常规 Flash：`esptool --chip esp32s3 --port PORT --baud 460800 write-flash --flash-mode dio --flash-freq 80m --flash-size 16MB 0x0 RID_Workbench_v2.30_ESP32S3_merged.bin`
  - 若板载 **XMC `20:7018`** Flash（刷原版引导时报 `bootloader_flash: XMC flash startup fail` 循环重启）：改刷 `RID_Workbench_v2.30_ESP32S3_XMC207018_merged.bin`
- **已有板保留 NVS 热点/配置整刷**：分别写入 `0x0`（常规或 XMC 兼容 `bootloader`）、`0x8000`（`partitions`）、`0xe000`（`boot_app0`）与 `0x10000`（`app`），不触碰 `0x9000` NVS 分区。
- **同分区布局板卡仅升级应用**：只写入 `0x10000 RID_Workbench_v2.30_app.bin`。

## 从源码构建固件

以下工具链组合已用于 **`v2.30`** 实机编译与烧录验证：Arduino CLI、Espressif Arduino ESP32 core 3.3.12、NimBLE-Arduino 2.5.1。需要先安装 Arduino CLI 和相应 ESP32 core，将 NimBLE-Arduino 2.5.1 放在 `RID_Dependencies/NimBLE-Arduino`（或将命令中的 `--libraries` 指向对应路径），在仓库根目录运行：

```sh
arduino-cli compile \
  --fqbn 'esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=cdc' \
  --library RID_Dependencies/NimBLE-Arduino \
  --build-path build \
  RID_Workbench
```

烧录前先核实板型、端口与现有分区布局。初次安装时，在核实板型和全新设备的分区布局后，写入构建输出的引导程序、分区表和应用：

```sh
esptool --chip esp32s3 --port PORT --baud 460800 write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 16MB \
  0x0 build/RID_Workbench.ino.bootloader.bin \
  0x8000 build/RID_Workbench.ino.partitions.bin \
  0xe000 build/boot_app0.bin \
  0x10000 build/RID_Workbench.ino.bin
```

升级现有相同分区布局的设备可以只写入应用区域，避免擦除配置：

```sh
esptool --chip esp32s3 --port PORT --baud 460800 write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 16MB \
  0x10000 build/RID_Workbench.ino.bin
```

将 `PORT` 替换为实际串口；不要对不确定分区布局的设备使用上述升级命令。首次安装会覆盖所列区域，已有设备升级前建议先备份并核实。

## 电脑客户端

参见 `PC_Client/使用说明.md`。自动弹窗需要先安装客户端并启用登录后后台监听；单纯插入 USB 不会自动安装程序。当前检测 USB VID/PID `303A:1001`，同类设备可能误触发，使用其他 USB 接口的板子可能无法触发。

## 项目资料

- `RID_Workbench/MODEL_LOOKUP.md`、`RID_Workbench/MODEL_CODES.json`：型号库和依据。
- `RID_Workbench/OFFLINE_MAP.md`：离线地图、数据来源及瓦片格式。
- `RID_Workbench/ANTIGRAVITY_A1.md`：影翎 A1 的现有信息和未解决问题。
- `RID_Workbench/SOURCES.md`：标准、设备和上游项目资料。

## 许可和数据来源

本项目原创代码采用 **[MIT License](LICENSE)** 开源发布。第三方组件分别遵循其原有许可（如 Apache-2.0 等）；第三方许可、来源及修改说明见 [THIRD_PARTY.md](THIRD_PARTY.md)。

## 模拟遥测、逼真度与回归检查（v2.30）

- **单目标与 200 台多标准模拟**：支持 `1 / 10 / 20 / 50 / 100 / 200` 台规模、`100 m – 50 km` 自定义分布半径，以及 `ASTM F3411-22a (0xF2)`（默认）、`旧国标 GB 42590-2023 (0xF1)`、`新国标 GB 46750-2025 (0xFF)` 与 `双标准同发` 四种协议标准。
- **动态精度与气压高度联动**：5 项精度等级（水平 / 垂直 / 气压 / 速度 / 时间）随机型 GNSS/RTK 能力、飞行高度、多径遮挡与时间动态随机游走；ASTM 与 GB 46750 同步输出联动本地 QNH 偏置与升降率的 `AltitudeBaro`。
- **单调同源时钟与物理一致性**：每次“开始发射”由浏览器同步 UTC 毫秒时间（无需联网），`BroadcastClock` 强制单调不回退，`Location (0.1 s)`、`System (UTC s)` 与 `GB 46750 (Unix ms)` 由同一 100 ms 快照派生，跨小时边界严格对齐；7 类机型动力学、悬停 `C1` 平滑微漂、飞手动态走动（`LIVE_GNSS`）、真实大疆 IEEE MAC OUI、每机独立 `+1` 计数器、硬件级发送 Jitter 与 `< 15 ms` Wi-Fi/BLE 同源配对均已实机验证。

自动化回归检查：

```sh
sh tests/run_telemetry.sh
node --test tests/map_gestures.test.cjs
# 已安装 Playwright 及其 Chromium 时：
node tests/telemetry_ui.test.cjs
```

`RID_PLAYWRIGHT_MODULE` 可指定 `playwright-core` 路径；`RID_CHROME_PATH` 可指定本地 Chrome 可执行文件。自动化测试覆盖 8 项 C++ 协议与反欺骗一致性测试（14,448+ 模拟载荷、跨小时单调时钟、动态精度游走、气压高联动、7 类动力学与双链路合并）、9 项地图手势与 GCJ-02 纠偏测试以及 Chrome 桌面／移动端完整 UI 交互回归。
