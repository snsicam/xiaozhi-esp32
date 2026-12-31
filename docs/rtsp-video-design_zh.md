# XiaoZhi + ESP32-P4 H.264/RTSP 视频推流融合设计

## 1. 目标与范围

在 `xiaozhi-esp32` 中融入 `esp32p4-uvc-video` 的视频推流能力，使同一块 Waveshare ESP32-P4-NANO-WIFI6-DB 同时具备小智语音助手与 H.264 over RTSP 视频流。

- **主体工程**：`xiaozhi-esp32`（IDF v6.1.1，C/C++，Board 抽象、音频/协议/OTA/配网/LVGL 完整框架）
- **能力来源**：`esp32p4-uvc-video`（OV5647 MIPI CSI → ISP → 硬件 H.264 → RTP/RTSP）
- **保留**：视频采集、ISP/IPA 调校、硬件 H.264 双码流编码、RTSP 1.0 / RTP RFC 6184 多客户端推流
- **最后阶段追加**：RTSP 音轨（默认 G.711A/PCMA，Kconfig 可选 AAC-LC），排在全部视频功能之后实施，见 §4「音频编码（最后阶段）」与 §9
- **不移植**：UVC 1.5、TinyUSB、`usb_device_uvc`、`apply_tinyusb_patches.sh`、MJPEG/JPEG 编码推流、UVC PU 控制；WiFi/Ethernet/SD/OTA/HTTP 控制沿用 xiaozhi 现有实现

### 方向选择依据（已核实）

| 维度 | xiaozhi-esp32 | esp32p4-uvc-video |
|---|---|---|
| 分区与固件 | `partitions/v2/16m.csv`：ota_0/ota_1 各 `0x3f0000`（~4MB）+ assets 8MB；`xiaozhi.bin` 2.9MB | `partitions.csv`：ota_0/ota_1 各 2MB；`esp_video_uvc.bin` 1.4MB |
| 视频栈 | `esp_video 2.6.0` / `esp_cam_sensor 2.7.0` / `esp_ipa 2.5.0` | 三者版本与 component_hash 完全一致 |
| 硬件 | 已有 `main/boards/waveshare/esp32-p4-nano`，C5 WiFi6 + OV5647 + ES8311 + JD9365，I2C SDA=7/SCL=8 | 同一块板，SCCB 7/8 |
| 框架 | 85 个 managed_components、55+ 板子、Board/Protocol/状态机/CI | ~30 个 C 文件、线性 `app_main` |

反向合并会把 2.9MB 的 xiaozhi app 与 8MB assets 塞进 2MB OTA 分区，且无法继承上游框架；正向合并分区不动、共享依赖已对齐。

---

## 2. 总体架构

```
OV5647 (MIPI CSI 2-lane, RAW10 1280x960 binning 45fps)
   │  XCLK=GPIO2 (24MHz), SCCB=I2C0 SDA7/SCL8 (与 ES8311 共总线)
   ▼
esp_video (CSI + ISP + IPA: ov5647_ipa.json)
   │  V4L2 /dev/video0, YUV420 1280x960
   ├──────────────────────────┐
   │                          │
   ▼                          ▼
EspVideo::Capture()       video_rtsp 自采集循环
(大模型视觉问答)            (仅任一码流有 PLAYING 客户端时运行)
   │                          │
   └────── 互斥仲裁 ──────────┘
                                │
                                ▼
                  PPA SRM 硬件缩放 1280x960 → 640x480 (0.5×0.5)
                                │
                  ┌─────────────┴─────────────┐
                  │  cfg0 主码流 1280x960     │  cfg1 次码流 640x480
                  ▼                           ▼
        双路硬件 H.264: esp_h264_enc_dual_hw_new
        process_one(0) → process_one(1) 严格 0,1 交替
        主 8Mbps / GOP10 / QP20-38；次 2Mbps / GOP10 / QP26-40
                                │
                                ▼
                        RTSP 1.0 :554
        rtsp://<ip>/ch0/stream0  主码流 1280x960
        rtsp://<ip>/ch0/stream1  次码流 640x480
                  → RTP/UDP (两路合计最多 4 客户端)
                        RFC 6184 Single NAL / FU-A

[最后阶段] ES8311 麦克风 → AudioService 非阻塞 tap (24kHz → 8kHz)
                  → G.711A(PCMA, PT8) / 可选 AAC-LC(RFC 3640)
                  → 同一 RTSP 会话的第二条音轨 (track2)
```

网络层（C5 WiFi6 / IP101 以太网）、配网、OTA、HTTP、音频链路完全复用 xiaozhi 现有实现；RTSP 只绑定 TCP 554 并按需使用 UDP 临时端口。音频编码为最后阶段任务，不影响上述视频链路。

**双码流编码不经过 V4L2 H.264 M2M 设备**：`managed_components/espressif__esp_video/src/device/esp_video_h264_device.c:196-200` 强制 capture 与 output 宽高一致，无法在 M2M 内缩放。因此参考 `../demo/hw_dual_enc_ppa_one/`，由 PPA SRM 硬件缩放到 640x480，再用 `esp_h264_enc_dual_hw_new()` 创建双路硬件编码器，`esp_h264_enc_dual_process_one()` 按 0、1、0、1 顺序成对送编码。

**芯片范围**：仅支持 ESP32-P4 rev v3.1（ECO5）及以上（`CONFIG_ESP32P4_REV_MIN_301=y`，`CONFIG_ESP32P4_SELECTS_REV_LESS_V3` 不设置），不兼容 rev<3 变体，也不做软件缩放回退。

---

## 3. 模块划分与文件清单

新增目录 `main/video_rtsp/`（遵循 `AGENTS.md`：不手工编辑根 `components/` 或 `managed_components/`）。

| 文件 | 来源 | 裁剪/适配要点 |
|---|---|---|
| `camera_pipeline.h/.c` | `main/camera_pipeline.c` | 删除 `camera_init()` 中的 LDO/XCLK/I2C/`esp_video_init()`，改由板级传入已初始化的 `i2c_master_bus_handle_t`；保留 `camera_open/start/stop/dequeue/enqueue`、OV5647 AWB/AGC 寄存器修补、ISP color profile |
| `dual_encoder_manager.h/.c` | `../demo/hw_dual_enc_ppa_one/main/hw_dual_enc_ppa_one_main.c` 的编码部分 | 用 `esp_h264_enc_dual_hw_new()` 建 `esp_h264_enc_cfg_dual_hw_t`（cfg0=1280x960 主、cfg1=640x480 次），`esp_h264_enc_dual_open/close/del`；编码任务按 0、1、0、1 严格交替调用 `esp_h264_enc_dual_process_one()`；两路 GOP 必须相同（硬件取两路 GOP 平均值） |
| `ppa_scaler.h/.c` | `../demo/hw_dual_enc_ppa_one/main/hw_dual_enc_ppa_one_main.c` 的 PPA 部分 | `ppa_register_client(PPA_OPERATION_SRM)` + `ppa_do_scale_rotate_mirror()`，输入/输出均为 `PPA_SRM_COLOR_MODE_YUV420`，`scale_x = scale_y = 0.5`，1280x960 → 640x480；无软件缩放回退 |
| `rtp_sender.h/.c` | `main/rtp_sender.c` | 原样移植（RFC 6184 打包）；最后阶段把 `rtp_session_t` 的 90kHz 时钟抽象为可配置 clock rate，并增加 G.711A / AAC-LC RTP 打包 |
| `rtsp_server.h/.c` | `main/rtsp_server.c` | 删除 `rtsp_server_feed_h264`、`rtsp_server_notify_uvc_start/stop` 及 feed 模式双缓冲；`rtsp_server_start()` 接收 camera/dual_encoder 上下文；解析请求行 URI，`/ch0/stream0` → 主码流、`/ch0/stream1` → 次码流，DESCRIBE 返回对应 SDP、每个客户端记录 `stream_id`、按 `stream_id` 广播对应 H.264 帧；扩展 `SET_PARAMETER`/`GET_PARAMETER` 解析 `x-h264-*` 并调用 `video_rtsp_set_params()/get_params()`（空 body 仍按保活返回 200 OK）；`RTSP_BUF_SIZE` 2048→1024 以满足 `-Werror=frame-larger-than=1536`；保留自采集循环与多客户端广播；最后阶段扩展 `DESCRIBE` 双轨 SDP 与 `SETUP` 的 `trackID` |
| `rtsp_params.h/.c`（新增） | — | 编码参数结构、范围校验、NVS 持久化（`Settings("rtsp_video")`）与 `x-h264-*` 文本编解码 |
| `rtsp_audio.h/.c`（新增，最后阶段） | — | 基于 `esp_audio_codec` 的 G.711A / 可选 AAC-LC 编码与 RTP 打包，配合 `AudioService` 非阻塞 PCM tap；仅 RTSP 有 PLAYING 客户端时启用 |
| `ov5647_ipa.json` | `main/ov5647_ipa.json` | 原样移植，IPA 提供 AWB/BLC/gamma/denoise |
| `video_rtsp.h/.c`（新增） | — | 统一入口 `video_rtsp_start(i2c_bus, camera, scaler, dual_encoder, cfg)`、摄像头仲裁锁 `video_rtsp_camera_lock()/unlock()`，以及编码参数读写接口 `video_rtsp_get_params()/set_params()/force_idr()/reconfigure()` |

**关键约束**：`esp_video_init()` 非幂等，且 xiaozhi 的 `EspVideo` 构造函数已调用它。RTSP 模块绝不再次调用 `esp_video_init()`，只打开 `/dev/video0`（CSI capture），双码流编码直接走 `esp_h264_enc_dual_*` API 而非第二个 V4L2 设备。

---

## 4. 摄像头与视觉问答仲裁

1. 板上电时板级 `InitializeCamera()` 完成一次 `esp_video_init()` 并构造 `EspVideo`。
2. `video_rtsp_start()` 仅初始化 RTSP 监听任务与同步原语，**不占用摄像头**。
3. 仅当任一码流至少有一个 RTSP 客户端处于 `PLAYING` 时，自采集循环才执行 `camera_start()` + 双路编码器 `open`；最后一个客户端 `TEARDOWN`/断开后立即 `esp_h264_enc_dual_close()` + `camera_stop()`，释放 `/dev/video0`。两路码流共享同一帧采集，因此同开同关、FPS 一致。
4. 互斥锁：板级 `GetCamera()` 返回包装 `Camera`，其 `Capture()` 与 RTSP 自采集的 `camera_start()/camera_stop()` 共用 `video_rtsp_camera_lock()`，避免双方同时执行 `VIDIOC_S_FMT`/`STREAMON` 导致帧错乱或驱动状态冲突。
5. Sensor 模式统一为 `RAW10 1280x960 binning 45fps`（原 xiaozhi 视觉配置为 `RAW8 800x800 50fps`），由 Kconfig 在编译期固定；ISP 输出 YUV420 供 H.264 编码，视觉问答使用同一 sensor 的图，分辨率更高。
6. `CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP=y` 对 RTSP 无影响（RTSP 显式请求 YUV420），但视觉问答的 `EspVideo` 按 `main/boards/common/esp_video.cc:231-255` 的 rank 会自动选 packed YUYV（rank 10 优于 YUV420 的 13），16-bit 字节交换仍用于纠正 U/V 顺序，因此不能无条件移除；除非同时让 `EspVideo` 固定选 YUV420。

### 双码流与 URL 映射

| URL | 码流 | 分辨率 | 默认码率 | GOP / QP | 编码器通道 |
|---|---|---|---|---|---|
| `rtsp://<ip>/ch0/stream0` | 主码流 | 1280x960 | 8 Mbps | GOP 10 / QP 20-38 | `cfg0` / `process_one(..., 0, ...)` |
| `rtsp://<ip>/ch0/stream1` | 次码流 | 640x480 | 2 Mbps | GOP 10 / QP 26-40 | `cfg1` / `process_one(..., 1, ...)` |

- `DESCRIBE` 按请求 URI 返回对应码流的 SDP（`a=control:track1`）；`SETUP`/`PLAY` 时把 `stream_id` 绑定到客户端会话；`rtsp_broadcast_h264()` 只向 `PLAYING` 且 `stream_id` 匹配的客户端发送该路帧。两路合计最多 4 个并发客户端，两个 URL 可同时被播放。
- 每帧流程与 `hw_dual_enc_ppa_one` 一致：从 `/dev/video0` dequeue 一帧 1280x960 YUV420 → PPA SRM 缩放到 640x480 YUV420 → `process_one(0, 主码流帧)` → `process_one(1, 次码流帧)` → 分别广播 → enqueue 回 V4L2。必须严格保持 0、1、0、1 顺序；出现 `ESP_H264_ERR_OVERFLOW` 时丢弃该帧对并让下一帧对强制 IDR，其余编码错误需重置序号为 0 并强制 IDR。
- 640 (40×16) 与 480 (30×16) 满足硬件 H.264 对 16 对齐的要求；两路 GOP 必须相同（`esp_h264_enc_dual_hw_new()` 取两路 GOP 平均值）。

**PPA 缩放参数确认**：PPA SRM 缩放比例量化到 1/16，YUV420 要求偶数分子（等效步长 1/8）。1280x960 → 640x480 为 `scale_x = scale_y = 0.5`（8/16，偶数），`ppa_yuv420_scaled_len()` 结果正好是 640x480，两轴均为 16 的倍数且 ≥80x80，保持 4:3 等比，一次 PPA 到位，不需要软件缩放或两阶段缩放。

### 编码参数动态配置接口（预留）

**内部 C API**（`main/video_rtsp/video_rtsp.h`，与传输层解耦，后续 HTTP/MCP/私有 TCP 均可复用）：

```c
typedef struct {
    uint32_t bitrate;   /* bps, 500000..20000000，动态 */
    uint8_t  gop;       /* 1..120，动态（双路共用） */
    uint8_t  fps;       /* 1..45，动态 */
    uint8_t  qp_min;    /* 0..51，静态（创建编码器时生效） */
    uint8_t  qp_max;    /* 0..51，静态（创建编码器时生效） */
} video_rtsp_enc_params_t;

esp_err_t video_rtsp_get_params(uint8_t stream, video_rtsp_enc_params_t *out);  /* stream: 0 主 / 1 次 */
esp_err_t video_rtsp_set_params(uint8_t stream, const video_rtsp_enc_params_t *in, bool persist);
esp_err_t video_rtsp_force_idr(void);      /* 双路同时强制 IDR */
esp_err_t video_rtsp_reconfigure(void);    /* 停流→按新静态参数重建双编码器→按需恢复 */
```

- **动态可改（无需断流）**：esp_h264 1.5.2 通过 `esp_h264_enc_dual_hw_get_param_hd0()/hd1()` 暴露每路 `esp_h264_enc_param_hw_handle_t`，可调用 `esp_h264_enc_set_bitrate()`、`esp_h264_enc_set_gop()`、`esp_h264_enc_set_fps()`、`esp_h264_enc_force_idr()`。注意双路硬件 GOP 是两路 GOP 的平均值，改任一路 GOP 时须同步两路句柄并保持两路配置一致；`force_idr()` 用任一路句柄都会让两路同出 IDR。
- **静态参数（需重建）**：`qp_min/qp_max` 与分辨率只存在于 `esp_h264_enc_cfg_t`，`esp_h264_enc_hw_set_qp()` 仅在 `esp_h264/hw/src` 内部、未公开导出，因此不直接调用；修改这些参数需走 `video_rtsp_reconfigure()`（先停 camera + 双编码器，再 `esp_h264_enc_dual_hw_new()` 并按原客户端状态恢复），网络侧暂时返回 `501 Not Implemented`。
- **并发安全**：RTSP 客户端任务绝不直接操作编码器句柄，只把校验后的参数写入 pending 结构并置位；编码任务在每帧 `process_one(0/1)` 之前于帧边界统一 apply，避免与 `esp_h264_enc_dual_process_one()` 并发；`esp_h264_enc_dual_close()/del()` 只在编码任务退出后执行。
- **持久化**：默认值来自 Kconfig；`persist=true` 时经 `Settings("rtsp_video", true)`（`main/settings.h`）写入 NVS，重启后覆盖编译期默认；`persist=false` 仅临时生效。
- **空闲预设**：无客户端 PLAYING、流水线未启动时同样可用 `SET_PARAMETER` 预设 bitrate/gop/fps/QP。此时 `video_rtsp_set_params()` 只更新 `s_params[]` 并写 NVS（同步主码流 `s_capture_fps`），不置运行时 pending；下次 PLAY 由 `build_encoder_config()` 按新值初始化编码器。仅运行中才置 pending / 触发 `video_rtsp_reconfigure()`，因此空闲调用不再返回 `503 Service Unavailable`。

**网络自定义协议**（受 `RTSP_ENABLE_PARAM_CONTROL` 控制）：复用已有 RTSP TCP 554 的 `SET_PARAMETER` / `GET_PARAMETER`（`OPTIONS` 的 `Public:` 已声明，无需新增端口或另起协议；VLC/live555 的保活请求为空 body，保持原 `200 OK` 行为），以 `text/parameters` 承载 `x-h264-*` 自定义头：

```
SET_PARAMETER rtsp://<ip>/ch0/stream0 RTSP/1.0
CSeq: 3
Content-Type: text/parameters
Content-Length: 62

x-h264-bitrate: 6000000
x-h264-gop: 15
x-h264-force-idr: 1
```

```
GET_PARAMETER rtsp://<ip>/ch0/stream0 RTSP/1.0
CSeq: 4

→ 200 OK
  x-h264-bitrate: 6000000
  x-h264-gop: 15
  x-h264-fps: 30
  x-h264-qp-min: 20
  x-h264-qp-max: 38
  x-h264-width: 1280
  x-h264-height: 960
```

- URI 映射：`/ch0/stream0` → 主码流，`/ch0/stream1` → 次码流，`/ch0` 或 `/ch0/control` → 两路同时设置；每路独立保存 `bitrate/gop/fps`，GOP 与 `force_idr` 对双路生效。
- 支持字段：`x-h264-bitrate`、`x-h264-gop`、`x-h264-fps`、`x-h264-qp-min`、`x-h264-qp-max`、`x-h264-force-idr`；响应 `200 OK` / `400 Bad Request`（语法或范围非法）/ `501 Not Implemented`（静态参数动态修改）/ `503 Service Unavailable`（编码器未运行）。所有数值解析后做范围校验并限幅，避免引入不当码率冲垮 WiFi 或 PSRAM。
- 该协议仅用于局域网，与 RTSP 一样无鉴权；若后续需要公网或独立控制面，可在 `video_rtsp_*_params()` 之上再挂 HTTP/私有 TCP，不必改编码模块。

### 音频编码（最后阶段）

**定位**：排在全部视频功能与动态调参之后实施，不阻塞视频双码流上线。默认 **G.711A（PCMA）** 做保底兼容，**AAC-LC** 作为 Kconfig 可选高音质档；编码器全部来自已引入的 `espressif/esp_audio_codec ~2.5.0`（软件编码，`CONFIG_AUDIO_ENCODER_G711_SUPPORT` / `CONFIG_AUDIO_ENCODER_AAC_SUPPORT` 默认为 `y`，无需新增依赖），通过 `esp_audio_enc_register_default()` + `esp_audio_enc_open()/process()/close()` 调用。

| 档位 | Kconfig | RTP / SDP | 采样率与码率 | 说明 |
|---|---|---|---|---|
| G.711A（默认） | `RTSP_AUDIO_CODEC_G711A` | RFC 3551 PT 8，`a=rtpmap:8 PCMA/8000/1`，20ms/160B | 8kHz 单声道 64kbps | ffplay/VLC/NVR/ONVIF 通吃，CPU 最轻；需 24k→8k 重采样 |
| AAC-LC（可选） | `RTSP_AUDIO_CODEC_AAC` | RFC 3640 `MPEG4-GENERIC`，动态 PT 96，`a=fmtp:96 streamtype=5;profile-level-id=1;mode=AAC-hbr;sizelength=13;indexlength=3;indexdeltalength=3;config=<AudioSpecificConfig>` | 16kHz（或 24kHz）单声道 32–64kbps，1024 样本/帧 | 音质/带宽更好；`config` 由 `esp_aac_enc_get_info()` 返回的 `codec_spec_info`/`spec_info_len`（AudioSpecificConfig）转十六进制生成 |

- **音频源与隔离**：P4 Nano 麦克风当前 24kHz 单声道（`main/boards/waveshare/esp32-p4-nano/config.h:6`），由 `AudioService` 的 `audio_input_task` 消费。在 `AudioService` 中增加非阻塞 tap（有界队列/回调），仅当 RTSP 有 `PLAYING` 客户端且 `RTSP_ENABLE_AUDIO` 时复制 PCM；`AudioService::ReadAudioData(data, 8000, samples)` 已支持重采样，G.711A 走 8kHz、AAC-LC 走 16/24kHz。绝不在 `audio_input_task` 内做编码或阻塞等待，避免影响唤醒与全双工通话。
- **RTSP 会话扩展**：`DESCRIBE` 增加音频 `m=audio` 行（`a=control:track2`，视频为 `track0`/`track1`）；`SETUP` 按 `trackID` 为客户端建立独立 video/audio `rtp_session_t`，音频 RTP 时钟按编码设定（G.711A 为 8kHz、AAC-LC 为采样率）；`PLAY`/`TEARDOWN` 同步启停音频编码任务，音频编码失败只停音轨、不中断视频。视频 URL `/ch0/stream0`、`/ch0/stream1` 保持不变。
- **控制面**：音频开关/码率可复用 `SET_PARAMETER`/`GET_PARAMETER` 的 `x-audio-codec`、`x-audio-bitrate` 字段；编解码器类型切换若需重建实例，按静态参数处理。
- **资源**：G.711A 增量约 64kbps + 数 KB 状态；AAC-LC 约 64kbps + 编码实例内存（需实测），均在 32MB PSRAM 与双核 400MHz 预算内，但需与 AFE/Opus 并发实测。

---

## 5. Kconfig / CMake / 依赖接入

### 5.1 `main/Kconfig.projbuild`

新增 `menu "RTSP Video Streaming"`，`depends on IDF_TARGET_ESP32P4`：

| 符号 | 默认值 | 说明 |
|---|---|---|
| `XIAOZHI_ENABLE_RTSP_VIDEO` | n | 总开关 |
| `RTSP_PORT` | 554 | RTSP TCP 端口 |
| `RTSP_CAMERA_WIDTH` / `RTSP_CAMERA_HEIGHT` | 1280 / 960 | 采集与主码流分辨率 |
| `RTSP_H264_BITRATE` | 8000000 | 主码流 `/ch0/stream0` 目标码率 bps |
| `RTSP_H264_I_PERIOD` | 10 | GOP（双路硬件编码器共用，两路必须相同） |
| `RTSP_H264_MIN_QP` | 20 | 主码流最小 QP |
| `RTSP_H264_MAX_QP` | 38 | 主码流最大 QP |
| `RTSP_SUB_STREAM_WIDTH` / `RTSP_SUB_STREAM_HEIGHT` | 640 / 480 | 次码流 `/ch0/stream1` 分辨率（PPA SRM 0.5×0.5 输出，16 对齐） |
| `RTSP_SUB_STREAM_BITRATE` | 2000000 | 次码流目标码率 bps |
| `RTSP_SUB_STREAM_MIN_QP` | 26 | 次码流最小 QP |
| `RTSP_SUB_STREAM_MAX_QP` | 40 | 次码流最大 QP |
| `RTSP_ENABLE_PARAM_CONTROL` | y | 允许通过 `SET_PARAMETER`/`GET_PARAMETER` 动态改码率/GOP/FPS |
| `RTSP_ENABLE_AUDIO`（最后阶段） | y | 启用 RTSP 音轨 |
| `RTSP_AUDIO_CODEC`（choice） | `RTSP_AUDIO_CODEC_G711A` | 默认 G.711A(PCMA)；可选 `RTSP_AUDIO_CODEC_AAC`（AAC-LC） |
| `RTSP_AUDIO_AAC_BITRATE` | 64000 | AAC-LC 目标码率 bps（仅选 AAC 时有效） |

### 5.2 `main/CMakeLists.txt`

- `if(CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO)` 时追加 `video_rtsp/*.c` 与 `INCLUDE_DIRS "video_rtsp"`；
- 保持 `-Werror=frame-larger-than=1536`、`-Werror=vla` 全部通过。

### 5.3 `main/idf_component.yml`

- 新增 `espressif/esp_h264: "1.5.2"`（xiaozhi 当前经 `esp_video` 传递依赖 1.4.1，只有 `esp_h264_enc_dual_process()` 数组接口；双码流参考的 `esp_h264_enc_dual_process_one()` 在 1.5.2 中提供，同时对齐 uvc-video 已验证版本）；
- 依赖 `driver/ppa`（`PPA_OPERATION_SRM`）与 `CONFIG_IDF_EXPERIMENTAL_FEATURES=y`（demo 配置要求）；`esp_h264_enc_dual_hw_*` 在 1.5.2 中由组件在 `IDF_TARGET_esp32p4` 下无条件编译，不需要 `CONFIG_ESP_VIDEO_ENABLE_HW_H264_VIDEO_DEVICE`；
- `espressif/esp_audio_codec: ~2.5.0` 与 `CONFIG_AUDIO_ENCODER_G711_SUPPORT=y` / `CONFIG_AUDIO_ENCODER_AAC_SUPPORT=y` 已在 `main/idf_component.yml` 和 `sdkconfig` 中具备，音频编码无需新增依赖；
- `espressif/esp_hosted` 保持 `~2.12.11`（当前解析 2.12.13，与 uvc-video 的 2.12.12 同系列，不动以免破坏 C5 协处理器兼容）。

### 5.4 P4 Nano 板级 `config.json`

仅针对 `esp32-p4x-nano-10.1-a`（P4X rev v3.1 / ECO5 及以上）变体；`esp32-p4-nano-10.1-a`（rev<3）不在支持范围内，不追加 RTSP 配置。在该变体 `sdkconfig_append` 中移除 `CONFIG_CAMERA_OV5647_MIPI_RAW8_800X800_50FPS=y`，补充：

```
CONFIG_ESP32P4_REV_MIN_301=y
CONFIG_CAMERA_OV5647_MIPI_RAW10_1280X960_BINNING_45FPS=y
CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW10_1280X960_BINNING_45FPS=y
CONFIG_CAMERA_OV5647_CUSTOMIZED_IPA_JSON_CONFIGURATION_FILE=y
CONFIG_CAMERA_OV5647_CUSTOMIZED_IPA_JSON_CONFIGURATION_FILE_PATH="main/video_rtsp/ov5647_ipa.json"
CONFIG_ESP_VIDEO_ENABLE_ISP_PIPELINE_CONTROLLER=y
CONFIG_ISP_PIPELINE_CONTROLLER_TASK_STACK_USE_PSRAM=y
CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO=y
CONFIG_VFS_MAX_COUNT=12
```

`CONFIG_ESP32P4_SELECTS_REV_LESS_V3` 保持不设置（与 rev v3.1 库匹配）。双码流直接调用 `esp_h264_enc_dual_hw_new()`，不再需要 `CONFIG_ESP_VIDEO_ENABLE_HW_H264_VIDEO_DEVICE=y`；`CONFIG_IDF_EXPERIMENTAL_FEATURES=y` 与 PPA 支持在 `sdkconfig.defaults.esp32p4` 中已开启。

`CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP=y` 保留（原因见 §4 第 6 条）。

---

## 6. 资源预算

| 资源 | 当前 xiaozhi | 增量 | 余量判断 |
|---|---|---|---|
| Flash app | 2.9MB / 4MB 分区 | 净增 < 300KB（共享 esp_video/esp_cam_sensor/esp_ipa/esp_h264，已剔除 TinyUSB/USB 栈） | 充足 |
| PSRAM | 32MB hex @200MHz | 2×V4L2 YUV420 帧 ≈ 3.7MB + 2×次码流 640x480 YUV420 帧 ≈ 0.9MB + 2×码流输出缓冲 ≈ 0.9MB + 256KB×2 RTSP frame_buf + 256KB RTP send_buf + 8KB×N 任务栈 | 需实机压测 |
| CPU | 双核 400MHz | RTSP/RTP 任务优先级 10，PPA 缩放任务与双路编码任务分核并行（参考 demo：PPA 核 1、编码核 0），采集编码随 PLAYING 启停；最后阶段音轨软件编码增量 G.711A 极小 / AAC-LC 中等 | 需与 AFE/Opus 并发实测 |

---

## 7. 验证要求

### 构建与静态检查

- IDF v6.1.1 下构建 `waveshare/esp32-p4-nano` 的 `esp32-p4x-nano-10.1-a` 变体（rev v3.1+），零错误、零新增警告；固件小于 `0x3f0000`（4032KB）
- 关闭 `CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO` 的构建仍通过
- host 单元测试通过；`clang-format --dry-run -Werror` 通过
- 仅一处 `esp_video_init()` 调用路径；模块内无 UVC/TinyUSB/JPEG 依赖

### 实机验证清单（构建通过不代表硬件通过）

- 主码流 `ffplay -fflags nobuffer -flags low_delay -framedrop rtsp://<device-ip>:554/ch0/stream0`（1280x960）与次码流 `ffplay -fflags nobuffer -flags low_delay -framedrop rtsp://<device-ip>:554/ch0/stream1`（640x480）可分别及同时播放，VLC 亦可
- 两路分别/同时 PLAY/TEARDOWN、多客户端（合计 ≤4）、`GET_PARAMETER` 保活；次码流最后退出时不能误停主码流
- 核对两路 FPS 一致、`process_one(0/1)` 顺序无错误、IDR 对齐及 640x480 4:3 画面比例/色彩
- 用 `SET_PARAMETER` 在线改主/次码流 `x-h264-bitrate`、`x-h264-gop`、`x-h264-fps` 并 `GET_PARAMETER` 回读，验证不中断播放、码率生效、非法值返回 400、静态参数返回 501、VLC/live555 保活仍正常；重启后 NVS 持久化值生效
- （最后阶段）`ffplay` 播放音视频双轨，分别用 `G.711A` 默认与 `AAC-LC` 可选档核对音轨解码、A/V 同步、音源不阻塞 `audio_input_task`；音频编码失败时视频仍正常
- 语音对话与 RTSP 推流并发：唤醒率、全双工、延迟、PSRAM/CPU 占用
- RTSP PLAYING 期间触发大模型视觉问答，验证互斥切换后视频与视觉均恢复
- 长时间推流（≥30min）内存稳定与断线重连

---

## 8. 明确不做

- USB UVC device / TinyUSB / DWC2 补丁 / `components/usb_device_uvc`
- MJPEG / UYVY 视频格式与 UVC PU/Extension Unit 控制
- 独立 WiFi/Ethernet/SD/OTA/HTTP 初始化（全部使用 xiaozhi 现有能力）

---

## 9. 实施顺序（音频编码放最后）

1. **视频双码流基础**：OV5647 RAW10 1280x960 binning 45fps、PPA SRM 0.5×0.5 缩放 640x480、双路硬件 H.264、RTSP 双 URL `/ch0/stream0` 与 `/ch0/stream1`、仅 P4 rev v3.1（ECO5）+；
2. **编码参数接口**：内部 C API + `SET_PARAMETER`/`GET_PARAMETER` 动态改码率/GOP/FPS + NVS 持久化；
3. **RTSP 音轨（最后）**：默认 G.711A(PCMA)、Kconfig 可选 AAC-LC，`AudioService` 非阻塞 tap、双轨 SDP/RTP 会话与实机音视频并发验证。

前两步完成并验证后，才开始第 3 步；音频编码不进入首版上线范围。

---

## 10. WiFi 推流拥塞与马赛克抑制（当前实现）

> 本节记录当前代码中的 WiFi 发送链路与恢复策略，以代码为准，覆盖早期规划中关于发送链路的描述。与 `esp32p4-uvc-video` 项目保持同一套参数和机制。

### 10.1 瓶颈定位

以太网推流 0 丢包，WiFi 推流丢帧/马赛克的根因在 **ESP32-C5 协处理器侧**，不是 P4 SDIO 发送层溢出：

- C5 WiFi TX buffer 动态按需分配，耗尽时 `esp_wifi_internal_tx()` 返回 `ESP_ERR_NO_MEM`，`wifi_tx_with_retry()` 默认 5×1ms 重试耗尽后计 `H2S fail`，造成真实空口丢包。
- C5 SDIO RX 队列（`CONFIG_ESP_SDIO_RX_Q_SIZE=40`，每包 1536B ≈ 60KB）占用超过 80%（约 32 包）时向主机发 `HOST_INT_START_THROTTLE`，主机置 `wifi_tx_throttling=1`，`sendto()` 返回 `ENOBUFS` 并计入 `flowctrl_drop`（主机 `flwctl{on/off}` 计数未递增，不能作为流控判据）。
- 带宽本身不是主矛盾：AP 广播 80MHz VHT（center freq 155），但 ESP32-C5 在 11ac/11ax 下最高仅 20MHz（40MHz 只在 11n/11an 可用，不支持 80MHz），实链 `max_rate:144`；8Mbps 平均码率余量充足，问题在于 I 帧/大帧突发打满 C5 缓冲。主机侧 `esp_wifi_set_bandwidths()` 无法让 C5 跑 80MHz，20→40MHz 也不是解法。

### 10.2 生效参数

| 位置 | 参数 | 值 | 作用 |
|---|---|---|---|
| 板级 `sdkconfig_append` / `sdkconfig` | `CONFIG_WIFI_RMT_STATIC_RX_BUFFER_NUM` | 16 | 主机 RPC 覆盖 C5 初始化值；静态 RX 每块约 1.6KB、在 `esp_wifi_init` 时一次分配，保留 16 以保证 OTA/HTTP 下载吞吐 |
| 同上 | `CONFIG_WIFI_RMT_DYNAMIC_RX_BUFFER_NUM` | 16 | 原 64→32→16；视频推流是纯 TX，但设备下载走 RX，取 16 作为内存与下载速度的折中 |
| 同上 | `CONFIG_WIFI_RMT_DYNAMIC_TX_BUFFER_NUM` | 96 | 原 64；动态 buffer 按需从堆分配，C5 内部堆总计约 112KiB（DRAM 96KiB + RTC fast 16KiB），96 是上限不是预分配 |
| 同上 | `CONFIG_WIFI_RMT_TX_BA_WIN` / `RX_BA_WIN` | 32 / 16 | 发送维持 32；RX BA 16 保证下行 A-MPDU 聚合，且满足 `wifi_init.c` 的 `RX_BA_WIN <= DYNAMIC_RX_BUFFER_NUM` |
| C5 固件 `sdkconfig.defaults.esp32c5` | `CONFIG_ESP_SDIO_RX_Q_SIZE` / `TX_Q_SIZE` | 40 / 8 | RX 静态 40×1536B=60KiB 走视频上行；TX_Q_SIZE 20→8 使 C5→主机 mempool 从 22→10 块，真实省约 18KiB 堆给 WiFi TX（需重刷 C5） |
| C5 固件 `sdkconfig.defaults.esp32c5` | `CONFIG_ESP_HOSTED_WIFI_TX_NUM_RETRY` | 20 | 原 5×1ms 太短导致 `H2S fail`；扩到 20×1ms，零 RAM 成本（需重刷 C5） |
| `main/video_rtsp/rtp_sender.c` | `RTP_SEND_RETRIES` | 100 × 1ms | 扛住 C5 20~50ms 流控停顿，避免瞬时背压触发整帧中止 |
| `main/video_rtsp/rtp_sender.c` | `RTP_PACE_PKTS_PER_TICK` | 1 | WiFi-only 帧内 pacing，每成功发 1 包让出 1 tick（约 1.4MB/s ≈ 11Mbps），使 C5 RX 队列到达 80% 高水位的时间翻倍到约 32ms |
| `main/video_rtsp/rtsp_server.c` | `RTSP_TX_QUEUE_DEPTH` | 12 | 约 400ms@30fps，吸收 pacing 后的 I 帧突发（可达 ~135ms） |

Pacing 只针对 WiFi STA 出口：`handle_setup()` 用 `wifi_sta_is_local_ip(local_ip)` 判断 RTSP 连接的本地 IP 是否等于 STA netif 地址，命中才调用 `rtp_session_set_pace(..., true)`；以太网维持原突发发送。

### 10.3 恢复策略与诊断

- `rtp_send_datagram()` 任一包重试耗尽即中止整帧，避免残缺 NAL 污染解码；`rtx_task()` 随即 flush 该客户端全部排队帧并置 `tx_wait_idr=true`，后续非 IDR 丢弃直到自然 IDR。**`sendto` 失败路径不强制请求 IDR**，避免给已拥塞链路再叠 I 帧突发。
- 队列溢出/发送失败后的重同步**不主动强制请求 IDR**（IDR 远大于 P 帧，会给已拥塞的链路再叠加突发，反而加重马赛克），仅置 `tx_wait_idr=true` 丢弃非 IDR 帧，等待编码器的自然 IDR（GOP=30，约 1.1s）。`s_param_handlers.force_idr` 只由 `SET_PARAMETER x-h264-force-idr: 1`、运行时改 fps 等显式控制操作触发。
- 两条 flush 路径均打 `ESP_LOGW`：`TX queue full (depth=..., flush N queued frames, tx_wait_idr=true)` 与 `TX send failed (...)`；配合主机 `stats: STA` 的 `flowctrl_drop` 及 `enc stats` 的 `txdrop / txovf / txslow / txmax / rtp_fail` 判断瓶颈位置。

### 10.4 实测边界

- pacing=2 时 C5 流控频繁（`flowctrl_drop` 每 10s +~1700）；pacing=1 后基本消失，8Mbps/1080p30 下处于临界平衡，仍可能偶发 `TX queue full`（约 7 次/170s，集中在连接前期）。
- 8Mbps 下编码侧依然偏载：`enc≈35ms > 33.3ms`、`fps≈27`、`qdrop≈26~30`/10s，会放大帧间隔抖动与接收端马赛克。若要彻底清掉偶发 flush，需把码率降到 5~6Mbps 或降低帧率。
- C5 固件 `CONFIG_ESP_HOSTED_WIFI_TX_NUM_RETRY` 已由 5 调至 20、`CONFIG_ESP_SDIO_TX_Q_SIZE` 由 20 调至 8（需重刷 C5 后生效）；5×1ms 时实测 `H2S fail` 约 0.37%，调整后待复测。
