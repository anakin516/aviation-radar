# Aviation Radar · 航空 ADS-B 雷达

面向 **ESP32-S3 N16R8（16 MB Flash / 8 MB OPI PSRAM）+ 4.0 寸 480×320 触摸屏**的独立航空雷达固件。通过公开 ADS-B 数据源显示选定机场周边 80 NM 内的实时飞机，支持雷达图、航班列表、离港/进港、航班详情、机场切换、GPS 最近机场跟随、飞机照片与 TF 卡缓存。

当前版本：**V0.6.1**

> 本固件仅用于个人兴趣和航空观测参考，**不是**认证空管设备或导航设备。ADS-B 覆盖取决于社区接收站，可能缺失、延迟或错误；航班目的地来自第三方航路查询，可能缺少或因呼号复用而不准。请勿用于飞行、管制或任何安全相关决策。

## 功能概览

- **实时雷达**：以选定机场为中心查询 80 NM 范围内的 ADS-B 目标，显示呼号、机型符号、高度分色（10,000 ft 以下绿色、25,000 ft 以下黄色、以上红色）、航向、速度、航迹与扫描线。
- **机场与量程**：内置离线机场库（OurAirports，11,000+ 条），支持 IATA/ICAO 输入切换；量程 10/20/40/80 NM 循环切换并保存。
- **列表与详情**：航班列表、离港/进港、航班详情；点选雷达目标查看信息。
- **航路查询**：按呼号异步查询 adsbdb，显示目的地 IATA；结果有正/负缓存，查询串行化避免 TLS 并发耗尽内存。
- **GPS 跟随机场（V0.6.0）**：可选接 ATGM336H（UART1 / 9600 8N1，TX 接扩展口 IO21，GND 共地，3.3 V TTL）。打开「跟随 GPS 选机场」后按距离自动选择最近机场，带迟滞与防抖；关闭时仍显示定位状态和最近机场。
- **飞机照片（V0.5.1）**：从 Wikimedia Commons 按需获取缩略图，内存 + TF 卡缓存（目录 `/RADAR-PHOTO`），支持 USB 辅助工具 `tools/commons_usb.py`。
- **设置持久化**：量程、目标过滤、航迹、呼号标签、扫描线、刷新间隔（15/30/60 s）、屏幕亮度、Wi-Fi 状态、版本/堆信息等保存在 NVS 命名空间 `radar`；Wi-Fi 凭据保存在 NVS 命名空间 `wifi`。
- **启动行为（V0.6.1）**：正常运行在 app0 时，正常复位/断电重上电仍直接进入雷达，不再跳回引导页；设置页底部「重启到固件引导页」需双击确认才会切到 app1。
- **安静模式**：GPIO1 在启动最开始即输出高电平，保持功放关闭；音频/电台/HLS 源码不参与本固件编译。

## 硬件

| 项目 | 规格 |
|---|---|
| 主控 | ESP32-S3 N16R8，16 MB Flash，8 MB OPI PSRAM |
| 屏幕 | LCDWIKI ES3C40P 4.0 寸，ST7796S，480×320，SPI |
| 触摸 | FT6336U，I2C |
| 功放 | FM8002E（本固件中始终禁用） |
| GPS（可选） | ATGM336H，UART1 9600 8N1，TX → IO21 |
| 分区表 | `default_16MB.csv`（app0 @ 0x10000，6.25 MB；app1 为多固件引导程序槽） |

引脚定义见 `include/board_pins.h`。

## 固件下载

最新应用镜像位于 `firmware/`。为满足仓库单文件上传大小限制，镜像以 gzip 压缩形式存放：

- 文件：`firmware/aviation-radar-v0.6.1-app0.bin.gz`（解压后得到 `aviation-radar-v0.6.1-app0.bin`）
- 版本：V0.6.1
- 大小与 SHA-256 见 `firmware/SHA256SUMS.txt`（同时列出压缩包与解压后镜像的校验值）

解压固件（Windows 10 及以上自带 `tar`）：

```powershell
tar -xzf firmware/aviation-radar-v0.6.1-app0.bin.gz
```

该文件只是**应用镜像（app0）**，不是整片 Flash 合并镜像。刷写时只写 app0 偏移 `0x10000`，不要改写 bootloader、分区表、otadata、app1 或 NVS。

### 首次刷写（USB）

```powershell
python -m esptool --chip esp32s3 --port COM5 --baud 460800 --no-stub write_flash --flash_mode qio --flash_freq 80m --flash_size 16MB 0x10000 firmware/aviation-radar-v0.6.1-app0.bin
```

（`COM5` 替换为实际串口；若当前固件原本通过 TF 卡多固件引导程序管理，可把镜像放到 TF 卡后由引导程序写入 app0，具体以设备原有引导程序为准。）

> 首次升级说明：如果旧设备之前把下次启动分区设为了 app1，仅更新 app0 镜像不会改变已有启动选择；首次仍可能进入引导页，在菜单里选择启动 app0 即可，之后正常重启会留在雷达。

## 构建

环境：PlatformIO Core（ESP32-S3 Arduino 框架），依赖 `LovyanGFX`、`ArduinoJson`，由 PlatformIO 自动下载。

```powershell
pio run -e esp32-s3 -j 2
```

构建产物：`.pio/build/esp32-s3/firmware.bin`，即 app0 应用镜像。`platformio.ini` 中已通过 `build_src_filter` 排除电台/音频/HLS/目录相关源码，仅编译雷达所需文件。

> 字库源码 `src/fonts/font28.c` 约 6.4 MB，超出仓库单文件上传限制，仓库中以 `src/fonts/font28.c.gz` 存放。`platformio.ini` 已配置 `extra_scripts = pre:scripts/prepare_fonts.py`，构建前会自动解压出 `src/fonts/font28.c`（该文件已列入 `.gitignore`）；也可手动执行 `tar -xzf src/fonts/font28.c.gz -C src/fonts`，或用 `tools/gen_font.py` 重新生成。

辅助脚本与工具：

- `tools/gen_font.py`：从源码用到的字符重新生成点阵字库（需 Pillow 与 Windows 字体：微软雅黑、Times New Roman）。
- `tools/gen_icons.py`：生成界面图标。
- `tools/gen_airports.py`：由 OurAirports `airports.csv` 生成 `src/airports.inc`。
- `tools/commons_usb.py`：可选的 USB 串口照片辅助工具。
- `scripts/package_tfcard.py`：把构建产物登记到多固件 TF 卡载荷目录（可选）。

V0.6.1 发布镜像使用普通 `pio run -e esp32-s3 -j 2` 构建。`platformio.ini` 中的 `-fmacro-prefix-map=${sysenv.USERPROFILE}=.` 仅用于把编译时框架路径替换为相对路径，避免固件内嵌本机用户名/目录；发布镜像即按此配置编译。

## 目录结构

```text
.
├── platformio.ini          # 工程与构建配置
├── default_16MB.csv        # 16 MB 分区表
├── include/
│   ├── board_pins.h        # 板级引脚定义
│   ├── fw_version.h        # 固件版本与标题
│   └── radio_config.h      # 设备名、AP 前缀、NVS 命名空间等配置
├── src/
│   ├── main.cpp            # 启动流程
│   ├── radar.cpp/.h        # 雷达/列表/进出港/详情/设置界面
│   ├── radar_data.cpp/.h   # adsb.fi 数据拉取与缓存
│   ├── route_lookup.cpp/.h # adsbdb 航路查询
│   ├── aircraft_photo.cpp/.h # Wikimedia Commons 照片与 TF 缓存
│   ├── airport_db.cpp/.h, airports.inc # 离线机场库
│   ├── gps_receiver.cpp/.h # ATGM336H 解析与最近机场
│   ├── wifi_radio.cpp/.h   # Wi-Fi 连接、配网热点与网页
│   ├── store.cpp/.h        # NVS 读写
│   ├── fw_menu.cpp/.h      # 切回多固件引导页
│   ├── board_lgfx.hpp      # 屏幕/触摸驱动配置
│   ├── ui_font.cpp/.h, fonts/  # 中文点阵字库
│   ├── battery.cpp/.h, diag.cpp/.h, log.cpp/.h, radar_tls.h, icons/
│   └── (电台/音频/UI 旧文件：保留但不参与编译)
├── scripts/                # TF 卡打包脚本
├── tools/                  # 字库/图标/机场表等生成器与辅助工具
└── firmware/               # 已编译的最新 app0 镜像与校验
```

## 配网与设置

- 设备启动时优先读取 NVS 中已保存的 Wi-Fi；连接失败会启动配置热点并扫码。
- 配置热点名前缀为 `AviationRadar`（后接连字符和芯片后缀，例如 `AviationRadar-A1B2`），默认密码 `PISTAR1234`（可在 NVS 的 `wifi/appw` 中修改）。浏览器打开设备 AP 地址即可进入配网页面。
- 雷达数据源为 adsb.fi 公开 v3 接口，无需 API Key；默认机场为石家庄正定 SJW/ZBSJ（38.2807, 114.6966）。默认轮询间隔 30 s，失败退避 30 s，HTTP 429 退避 90 s；画面只显示 `seen_pos` 在 180 s 内的目标，不会注入测试飞机。
- 设置页显示只读数据来源 `adsb.fi · adsbdb`。

## 数据来源与第三方说明

- **ADS-B 数据**：adsb.fi Open Data API（<https://opendata.adsb.fi/>，接口说明见 <https://github.com/adsbfi/opendata>）。公共服务限个人非商业使用，要求署名并链接其主页；公开接口请求限制约 1 次/秒。本固件遵循该限制并退避。
- **航路数据**：adsbdb（<https://www.adsbdb.com/>）。其航路数据注明来自 David Taylor 与 Jim Mason，不得批量下载、导出或并入其他数据库；本固件仅按单个呼号即时查询用于屏幕显示，并遵守其速率限制。
- **机场数据**：OurAirports（公有领域）。
- **照片来源**：Wikimedia Commons（缩略图按需获取，缓存含作者、许可与来源信息）。
- **库**：LovyanGFX（MIT）、ArduinoJson（MIT）。`src/helix/`、`src/minimp3.h` 等为旧电台功能遗留源码，不参与本固件编译。

## 与私人版的差异（脱敏说明）

为公开分享，本仓库相对私人版做了标识清理：

| 项目 | 私人版 | 本仓库 |
|---|---|---|
| 固件标题 / 日志标题 | 带个人呼号 | `Aviation Radar`、`AVIATION RADAR`、`航空雷达` |
| Wi-Fi 主机名 / 设备名 | 带个人呼号 | `AviationRadar` |
| 配网 AP 前缀 | 带个人呼号 | `AviationRadar` |
| HTTP User-Agent | 带个人呼号 | `AviationRadar/0.3`、`AviationRadar/0.5.2` |
| TF 卡照片缓存目录 | 带个人呼号 | `/RADAR-PHOTO` |
| TF 卡打包脚本生成器标识 | 带个人呼号 | `Pi-Star 多固件卡` |

**注意**：内部标识已改名，与私人版相比，设备主机名、配网热点名、照片缓存目录和旧版按设备名保存的配置不通用；旧 NVS 设置（`radar` / `wifi` 命名空间键名未变）通常仍可读取，但 TF 卡上的旧照片缓存不会复用，需要重新缓存；若旧设备使用过带呼号的热点名/主机名，请按新名称重新配网。默认 AP 密码 `PISTAR1234` 为公开的默认值，请自行修改。
