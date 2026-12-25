# XiaoZhi AI 语音助手固件 — 项目文档

> 面向开发者的软件架构与使用说明。权威信息以 `README.md`、`AGENTS.md` 及 `docs/` 下专题文档为准。

## 1. 项目简介

XiaoZhi 是基于乐鑫 ESP-IDF 的 C/C++ 语音助手固件，以语音交互为入口，借助通义千问 / DeepSeek 等大模型能力，并通过 **MCP 协议**实现多端设备控制。

- 固件版本：`2.6.0`（定义于根 `CMakeLists.txt` 的 `set(PROJECT_VER "2.6.0")`）
- 开源协议：MIT
- 代码风格：Google C++（仓库根 `.clang-format`）

### 主要能力

- 联网：Wi-Fi、有线以太网、USB RNDIS、ML307/EC801E、NT26 Cat.1 4G；部分板子可在 Wi-Fi 与 4G 间切换
- 基于 ESP-SR 的离线语音唤醒，支持自定义唤醒词
- 双传输通道：WebSocket 与 MQTT + UDP
- Opus 音频流，支持流式 ASR + LLM + TTS 与 Realtime 端到端语音模型；带 AEC 硬件可全双工
- OLED / LCD / LVGL 显示与表情动画；部分板子支持摄像头视觉输入
- 电池电量显示与电源管理
- 39 种界面语言，含本地化语音提示（缺失时回退英语）
- 支持芯片：ESP32、ESP32-C3/C5/C6、ESP32-S3/S31、ESP32-P4
- Wi-Fi 配网：热点配网或 BluFi
- 设备端 MCP（控制扬声器、LED、舵机、GPIO 等）与云端 MCP（扩展大模型能力）

## 2. 技术栈与运行环境

| 项目 | 要求 |
| --- | --- |
| SDK | **ESP-IDF v6.0.1 及以上**，推荐 `release/v6.1` 分支；**不支持 IDF 5.x** |
| 语言 | C / C++（C++17 风格，FreeRTOS） |
| 构建 | CMake + Ninja（`idf.py`） |
| 组件管理 | `main/idf_component.yml`（ESP-IDF Component Manager） |
| 推荐系统 | Linux（编译更快、驱动问题更少） |
| 编辑器 | VSCode / Cursor + ESP-IDF 插件 |

> 注意：请使用 `release/v6.1` 分支而非 `v6.1` 发布标签（标签版本存在 ESP32-C3 Wi-Fi 初始化失败问题，见 issue #2344）。切换 SDK 修订版本后，需在 ESP-IDF 目录执行 `git submodule update --init --recursive`，source 其 `export.sh`，并在本项目执行 `idf.py fullclean` 后再重建。

## 3. 软件架构

### 3.1 分层总览

```
┌──────────────────────────────────────────────────────────┐
│  应用层  application.* / main.cc                          │
│  主事件循环、协议生命周期、设备状态机、高层行为            │
├──────────────────────────────────────────────────────────┤
│  服务层  audio_service / protocol / ota / mcp_server      │
│  音频采集播放、网络传输、固件升级、设备端 MCP 工具调度     │
├──────────────────────────────────────────────────────────┤
│  抽象层  Board / AudioCodec / Display / Led / Protocol    │
│  与具体硬件解耦的接口，核心代码只依赖接口                  │
├──────────────────────────────────────────────────────────┤
│  板级层  main/boards/<厂商>/<板子>/                        │
│  引脚、初始化、变体配置；通过 DECLARE_BOARD 导出唯一工厂   │
└──────────────────────────────────────────────────────────┘
```

### 3.2 核心模块

| 模块 | 位置 | 职责 |
| --- | --- | --- |
| 程序入口 | `main/main.cc` | `app_main`：初始化 NVS，启动 `Application` 单例 |
| 应用核心 | `main/application.*` | 主事件循环、协议生命周期、高层行为；持有 `Protocol`、`AudioService`、`Ota`、`DeviceStateMachine`、`NotifyPlayer` |
| 状态机 | `main/device_state_machine.*` + `device_state.h` | 约束合法的运行时状态迁移 |
| 板子抽象 | `main/boards/common/board.*` | `Board` 接口与 `create_board()` 工厂；`DECLARE_BOARD` 宏导出唯一工厂 |
| 网络板基类 | `main/boards/common/` | `wifi_board`、`ml307_board`、`nt26_board`、`dual_network_board`、`ethernet_board`、`rndis_board` 等可复用实现 |
| 音频子系统 | `main/audio/` | `audio_service` 调度；`codecs/`（ES8311/ES8388/ES8374/ES8389/box/no/dummy）；`engines/`（`afe_audio_engine` 用于 S3/P4/S31，`lite_audio_engine` 用于 C3/C5/C6）；`wake_words/`（`esp_wake_word`/`custom_wake_word`）；`demuxer/`（ogg） |
| 传输层 | `main/protocols/` | `Protocol` 抽象 + `websocket_protocol` + `mqtt_protocol`（MQTT + UDP）；共享消息语义集中在 `Protocol` |
| 显示 | `main/display/` | 统一 `Display` 接口 + `oled_display` / `lcd_display` / `lvgl_display` / `emote_display` |
| LED | `main/led/` | 单点 LED、圆形灯带、GPIO LED 等 |
| 设备端 MCP | `main/mcp_server.*` + `mcp_tools.*` | 工具注册与分发（扬声器、LED、舵机、GPIO 等） |
| 通知播放 | `main/notify/` | `NotifyPlayer` 处理通知音频与字幕 |
| OTA | `main/ota.*` | 设备激活 HTTP API 与固件升级 |
| 资源 | `main/assets.*` + `main/assets/` | 多语言语音提示、音效、字库、表情等 |
| 系统信息 | `main/system_info.*` | 上报设备状态 JSON |

### 3.3 设备状态机

定义于 `main/device_state.h`，合法状态如下：

```
kDeviceStateUnknown
kDeviceStateStarting          启动中
kDeviceStateWifiConfiguring   配网中
kDeviceStateIdle              空闲
kDeviceStateConnecting        连接服务器中
kDeviceStateListening         聆听中
kDeviceStateSpeaking          说话中
kDeviceStateNotifying         通知播放中
kDeviceStateUpgrading         升级中
kDeviceStateActivating        激活中
kDeviceStateAudioTesting      音频测试中
kDeviceStateFatalError        致命错误
```

运行时状态只能通过 `Application::SetDeviceState()` 经状态机变更，禁止在板级或其它模块直接跳变。

### 3.4 主事件循环与数据流

`Application::Run()` 在主任务中阻塞等待 `EventGroup` 事件位（`MAIN_EVENT_*`，见 `application.h`）并分发处理。回调可能运行在主任务之外，因此应用层变更需通过 `Application::Schedule()` 或事件位切回主任务，避免阻塞主循环或音频任务。

典型语音上行数据流：

```
麦克风 → Board::GetAudioCodec() → AudioService 采集
     → AFE / Lite 引擎（VAD / AEC / 唤醒词）
     → MAIN_EVENT_WAKE_WORD_DETECTED / MAIN_EVENT_VAD_CHANGE
     → Application 主循环 → Protocol 编码（Opus）
     → WebSocket / MQTT → 服务器（ASR + LLM + TTS）
```

下行数据流：

```
服务器 TTS 音频 → WebSocket / MQTT → Protocol 解码
     → AudioService 播放 → Board::GetAudioCodec() → 扬声器
```

### 3.5 板子抽象与工厂

- 每次构建恰好通过 `DECLARE_BOARD(ClassName)` 导出一个板子工厂（`create_board()`），由 `Board::GetInstance()` 懒加载单例。
- 核心代码只依赖 `Board` 接口，绝不依赖具体板子类或其 `config.h`。
- 摄像头、背光、显示、LED、电池等能力均为可选：对应 `GetXxx()` 默认返回 `nullptr`。
- 板子位于 `main/boards/` 下，可为扁平目录（如 `bread-compact-wifi`）或 `<厂商>/<板子>` 两级目录（如 `espressif/esp32-p4-function-ev-board`）。

## 4. 目录结构

```
xiaozhi-esp32/
├── CMakeLists.txt              # 根构建：项目名、版本号、MINIMAL_BUILD
├── main/
│   ├── CMakeLists.txt          # 源文件 / 包含目录 / 板子选择
│   ├── Kconfig.projbuild       # 板子与功能 Kconfig
│   ├── idf_component.yml        # 组件依赖（含按 target 的 rules）
│   ├── main.cc                 # app_main 入口
│   ├── application.*           # 应用核心
│   ├── device_state*.h/.cc     # 状态机
│   ├── audio/                   # 音频子系统
│   ├── boards/                  # 板级实现（common + 各厂商板子）
│   ├── protocols/              # WebSocket / MQTT 传输
│   ├── display/  led/  notify/ # UI、LED、通知
│   ├── mcp_server.* mcp_tools.*# 设备端 MCP
│   ├── ota.*                    # 升级与激活
│   ├── assets.*  assets/       # 资源
│   └── settings.*  system_info.*
├── scripts/
│   ├── build.py                 # 标准板子/变体构建入口
│   ├── release.py / publish_firmware.py
│   └── tests/                   # 主机端单元测试
├── docs/                        # 专题文档（协议、OTA、自定义板子等）
├── docker/firmware-builder/     # 云端构建镜像
├── build.sh                     # 便捷构建封装（本项目）
└── .github/workflows/           # CI 构建矩阵
```

## 5. 构建系统

### 5.1 板子选择链

板子选择是一条耦合链路，新增板子或变体时需更新链上每个环节：

```
config.json → scripts/build.py → main/Kconfig.projbuild → main/CMakeLists.txt → 板子源码与 config.h
```

### 5.2 板子配置 config.json

每个板子目录下的 `config.json` 描述芯片目标、OTA 上报标识与变体：

```json
{
  "manufacturer": "espressif",
  "type": "esp32-p4-function-ev-board",
  "target": "esp32p4",
  "builds": [
    { "name": "esp32-p4-function-ev-board",  "sdkconfig_append": [ ] },
    { "name": "esp32-p4x-function-ev-board", "sdkconfig_append": [ ] }
  ]
}
```

- `target`：ESP-IDF 目标芯片（`esp32p4`、`esp32s3` 等）
- `builds[].name`：变体名，即 OTA 上报的板名
- `builds[].sdkconfig_append`：追加的 Kconfig 符号（如引脚、外设、Flash 类型）

### 5.3 标准构建入口 scripts/build.py

`scripts/build.py` 是官方构建入口，负责：解析 `config.json` → 选择目标芯片与变体 → 生成 `sdkconfig` 片段 → `idf.py reconfigure` → `idf.py build` → 可选 `merge-bin` + 打包 `releases/`。切换目标芯片时会自动 `fullclean`。

常用命令：

```sh
# 列出所有支持的板子与变体
python3 scripts/build.py --list-boards

# 构建指定板子的指定变体
python3 scripts/build.py <板子目录> --name <变体名>

# 构建（不指定 --name 时交互式选择变体）
python3 scripts/build.py espressif/esp32-p4-function-ev-board --name esp32-p4x-function-ev-board

# 指定语言 / 唤醒词 / 打包发布
python3 scripts/build.py bread-compact-wifi --language zh-CN --wake-word nihaoxiaozhi --zip
```

## 6. 使用指南

> 项目根目录提供便捷脚本 `build.sh`（封装 `scripts/build.py`，自动激活 ESP-IDF 环境）。以下示例优先使用该脚本。

### 6.1 环境准备

1. 安装 ESP-IDF（推荐 `release/v6.1` 分支）。
2. 激活环境（二选一）：
   ```sh
   export IDF_PATH=/path/to/esp-idf
   # 或
   source /path/to/esp-idf/export.sh
   ```
3. 若未手动激活，`build.sh` 会尝试从常见位置（`$IDF_PATH`、`$HOME/esp-idf`、`$HOME/esp/v6.1/esp-idf`、`/opt/esp-idf`）自动 source `export.sh`。

### 6.2 列出支持的板子

```sh
./build.sh list            # 人类可读列表
./build.sh list --json     # JSON 格式，便于脚本处理
```

### 6.3 构建固件

```sh
# 交互式选择变体
./build.sh build espressif/esp32-p4-function-ev-board

# 指定变体 + 中文语言
./build.sh build espressif/esp32-p4-function-ev-board esp32-p4x-function-ev-board --language zh-CN

# 构建并打包发布 zip（输出到 releases/）
./build.sh build bread-compact-wifi --language zh-CN --zip
```

可透传的 `scripts/build.py` 选项：`--language`、`--wake-word`、`--wake-word-display-name`、`--zip`、`--build-options-json`、`--config` 等。

### 6.4 烧录与串口监视

```sh
./build.sh flash                 # 烧录
./build.sh flash monitor         # 烧录后立即监视（idf.py 支持串联）
./build.sh monitor               # 仅监视
```

### 6.5 清理

```sh
./build.sh clean                 # 等价于 idf.py fullclean（切换目标芯片时必要）
```

### 6.6 图形化配置

```sh
./build.sh menuconfig
```

### 6.7 进入已激活 IDF 的 Shell

```sh
./build.sh shell
```

### 6.8 主机端单元测试（核心/公共模块改动后）

```sh
python3 -m unittest discover -s scripts/tests -v
```

## 7. 开发约定（要点）

> 完整规则见根 `AGENTS.md` 与 `docs/code_style.md`。

- 保留无关工作区改动，补丁保持聚焦；只格式化改动过的 C/C++ 文件（`clang-format -i`）。
- 一次构建必须且只能通过 `DECLARE_BOARD(...)` 导出一个板子工厂。
- **禁止**为适配不同硬件修改已有板子的引脚；应新增唯一命名的板子或变体（板子标识影响 OTA 兼容）。
- 核心代码依赖 `Board` 接口，绝不依赖具体板子类或其 `config.h`。
- 摄像头、背光、显示、LED、电池等能力视为可选。
- 运行时状态通过 `Application::SetDeviceState()` + 状态机变更。
- 回调可能运行在主任务之外，用 `Application::Schedule()` 或事件位调度应用层变更。
- 不要阻塞主事件循环或音频任务；音频路径避免无界队列与反复大块分配。
- 共享消息语义放在 `Protocol`，改动其契约时同时验证 WebSocket 与 MQTT/UDP。
- 校验网络输入，保留 `cJSON` 所有权；NVS 键是持久化 API，改动需迁移。
- 目标相关特性用 Kconfig / 组件规则守护，不要假设每个目标都有 PSRAM 或 S3/P4 资源。
- 不要手动编辑生成/第三方产物：`build/`、`releases/`、`managed_components/`、`components/`、`sdkconfig*`、`main/assets/lang_config.h`、生成的 mmap 头。

## 8. 相关文档

- 总览与 SDK 策略：`README.md` / `README_zh.md`
- 板子开发指南：`docs/custom-board.md`（含中文版）
- 音频设计：`main/audio/README.md`
- 代码风格：`docs/code_style.md`（含中文版）
- 协议：`docs/websocket.md`、`docs/mqtt-udp.md`、`docs/mcp-protocol.md`
- OTA / 激活：`docs/ota.md`
- MCP 使用：`docs/mcp-usage.md`
- CI 矩阵：`.github/workflows/build.yml`
- 构建规则与约定：`AGENTS.md`
