# XiaoZhi ESP32-P4 RTSP 双码流实施任务单

依据：`docs/rtsp-video-design_zh.md`（审核确认版）。状态：**阶段 A/B/C 代码已实施并通过构建与 host 单测，未提交；阶段 D（音轨）与实机硬件验证待办**。

## 冻结参数

| 项 | 值 |
|---|---|
| 芯片范围 | 仅 ESP32-P4 rev v3.1（ECO5）+，`CONFIG_ESP32P4_REV_MIN_301=y`，`CONFIG_ESP32P4_SELECTS_REV_LESS_V3` 不设置；仅 `esp32-p4x-nano-10.1-a` 变体，rev<3 不考虑 |
| Sensor | OV5647 MIPI RAW10 1280x960 binning 45fps，ISP 输出 YUV420 |
| 次码流缩放 | 仅 PPA SRM 硬件缩放 `scale_x=scale_y=0.5`，1280x960 → 640x480，无软件回退 |
| 编码 | `esp_h264_enc_dual_hw_new` 双路硬件 H.264，`process_one(0/1)` 严格交替；主 `cfg0` 1280x960 / 8Mbps / GOP10 / QP20-38，次 `cfg1` 640x480 / 2Mbps / GOP10 / QP26-40 |
| RTSP | TCP 554，主 `rtsp://<ip>/ch0/stream0`，次 `rtsp://<ip>/ch0/stream1`，合计 ≤4 客户端 |
| 端序 | 保留 `CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP=y`（视觉问答 `EspVideo` 自动选 YUYV，RTSP 不受影响） |
| 参数控制 | 内部 C API + `SET_PARAMETER`/`GET_PARAMETER` 的 `x-h264-*`，动态改 bitrate/gop/fps，QP/分辨率静态；NVS 持久化 |
| 音轨（最后） | 默认 G.711A(PCMA)，Kconfig 可选 AAC-LC；排在所有视频任务之后 |

## 阶段 A｜配置链与依赖（前置）

| 编号 | 任务 | 涉及文件 | 验收 |
|---|---|---|---|
| A1 | 升级 `espressif/esp_h264` 到 `1.5.2`（提供 `esp_h264_enc_dual_process_one`）；`esp_hosted` 保持 `~2.12.11` | `main/idf_component.yml` | `dependencies.lock` 解析为 1.5.2，C5 版本不变 |
| A2 | 新增 `menu "RTSP Video Streaming"`，`depends on IDF_TARGET_ESP32P4`，定义 §5.1 全部符号与默认值 | `main/Kconfig.projbuild` | 默认值与文档一致，开关关闭可编译 |
| A3 | 条件追加 `video_rtsp/*.c` 与 `INCLUDE_DIRS "video_rtsp"` | `main/CMakeLists.txt` | `-Werror=frame-larger-than=1536`、`-Werror=vla` 通过 |
| A4 | 仅 `esp32-p4x-nano-10.1-a` 变体追加 `CONFIG_ESP32P4_REV_MIN_301=y`、OV5647 RAW10 1280x960 binning 45fps + default fmt、定制 IPA 路径、ISP pipeline controller、`XIAOZHI_ENABLE_RTSP_VIDEO=y`、`VFS_MAX_COUNT=12`；保留 `ENDIANNESS_SWAP=y`，不动 rev<3 变体 | `main/boards/waveshare/esp32-p4-nano/config.json` | `python3 scripts/build.py --list-boards` 正常，仅该变体生效 |

## 阶段 B｜视频双码流核心（首版上线范围）

| 编号 | 任务 | 涉及文件 | 验收 |
|---|---|---|---|
| B1 | 移植 `ov5647_ipa.json`；适配 `camera_pipeline`：删除 LDO/XCLK/I2C/`esp_video_init()`，由板级传入已初始化 `i2c_master_bus_handle_t`，保留 open/start/stop/dequeue/enqueue、OV5647 AWB/AGC 修补与 ISP color profile | `main/video_rtsp/ov5647_ipa.json`, `camera_pipeline.h/.c` | 全工程仅一处 `esp_video_init()` |
| B2 | PPA SRM 硬件缩放 1280x960 → 640x480（`PPA_SRM_COLOR_MODE_YUV420`，`scale_x=scale_y=0.5`），任务分核、cache writeback/invalidate、有界队列；不做软件回退 | `main/video_rtsp/ppa_scaler.h/.c` | 输出 640x480 YUV420 连续稳定，无 PPA 错误 |
| B3 | 双路硬件 H.264：`esp_h264_enc_dual_hw_new` 配 `cfg0`/`cfg1`；`process_one(0/1)` 严格交替，overflow 丢帧对并下一帧对强制 IDR | `main/video_rtsp/dual_encoder_manager.h/.c` | 两路 FPS 一致、IDR 对齐、无顺序错误 |
| B4 | 移植 RFC 6184 Single NAL / FU-A 打包 | `main/video_rtsp/rtp_sender.h/.c` | 两路码流均可被 ffplay/VLC 解码 |
| B5 | RTSP 1.0 `:554`：URI 区分 `/ch0/stream0`、`/ch0/stream1`，`DESCRIBE` 对应 SDP、`SETUP` 绑定 `stream_id`、按流广播、总客户端 ≤4、空 body `GET_PARAMETER` 保活 200 OK、`RTSP_BUF_SIZE=1024` | `main/video_rtsp/rtsp_server.h/.c` | 两 URL 可单独及同时播放；次码流退出不误停主码流 |
| B6 | 统一入口与摄像头仲裁锁 `video_rtsp_camera_lock()/unlock()`，仅 `PLAYING` 时 `camera_start()` + 编码器 open，全退出即释放 `/dev/video0`；与板级 `GetCamera()` 互斥 | `main/video_rtsp/video_rtsp.h/.c` + 板级接线 | 视觉问答与 RTSP 并发切换后两路均恢复 |
| B7 | 阶段 B 构建与实机验收 | — | `esp32-p4x-nano-10.1-a` 零错误零新增警告、固件 < `0x3f0000`；关闭 RTSP 开关仍通过；host 单测与 clang-format 通过；双 URL 播放、640x480 4:3 画面/色彩、语音并发、≥30min 稳定 |

## 阶段 C｜编码参数动态接口（B 完成后）

| 编号 | 任务 | 涉及文件 | 验收 |
|---|---|---|---|
| C1 | 参数结构、范围校验、`Settings("rtsp_video")` NVS 持久化、`x-h264-*` 文本编解码 | `main/video_rtsp/rtsp_params.h/.c` | 非法值被拒，NVS 重启覆盖 Kconfig |
| C2 | `video_rtsp_get_params/set_params/force_idr/reconfigure`；经 `esp_h264_enc_dual_hw_get_param_hd0/hd1` 调 `set_bitrate/set_gop/set_fps/force_idr`；GOP 双路同步；客户端只写 pending，编码任务在帧边界 apply；QP/分辨率静态需重建 | `main/video_rtsp/video_rtsp.h/.c`, `dual_encoder_manager.h/.c` | 动态改参不中断播放，无并发访问编码器句柄 |
| C3 | `SET_PARAMETER`/`GET_PARAMETER` 解析 `x-h264-*`，URI `/ch0/stream0`、`/ch0/stream1`、`/ch0`；状态码 200/400/501/503；保活行为不变 | `main/video_rtsp/rtsp_server.h/.c` | 在线改参并回读生效，非法 400、静态 501，VLC/live555 保活正常 |

## 阶段 D｜RTSP 音轨（最后执行，B/C 验收后才开始）

| 编号 | 任务 | 涉及文件 | 验收 |
|---|---|---|---|
| D1 | `AudioService` 增加非阻塞 PCM tap（有界队列/回调），仅 RTSP `PLAYING` 且 `RTSP_ENABLE_AUDIO` 时启用；G.711A 用 `ReadAudioData(..., 8000, ...)` 重采样 | `main/audio/audio_service.h/.cc` | 不阻塞 `audio_input_task`，唤醒/全双工无退化 |
| D2 | 基于已有 `esp_audio_codec ~2.5.0` 实现默认 G.711A(PCMA, PT8, 8kHz/64kbps/20ms) 与 Kconfig 可选 AAC-LC(RFC 3640, `config=` 取自 `codec_spec_info`) | `main/video_rtsp/rtsp_audio.h/.c` | 两档均可独立建链编码 |
| D3 | RTSP 双轨 SDP（视频 `track0`/`track1`、音频 `track2`）、`SETUP` 按 `trackID` 建立独立 video/audio RTP 会话（音频时钟 G.711A=8kHz / AAC=采样率）；音频失败只停音轨 | `main/video_rtsp/rtsp_server.h/.c`, `rtp_sender.h/.c` | ffplay 音视频双轨播放与 A/V 同步，视频 URL 不变 |
| D4 | 音频 Kconfig 符号与可选 `x-audio-*` 控制字段 | `main/Kconfig.projbuild`, `rtsp_params.h/.c` | 默认 G.711A，可切 AAC-LC |
| D5 | 阶段 D 实机验收 | — | 两档音轨解码正常；与语音助手并发、长稳无内存泄漏 |

## 范围排除

- UVC 1.5 / TinyUSB / DWC2 补丁 / `components/usb_device_uvc`
- MJPEG / UYVY 视频格式与 UVC PU/Extension Unit 控制
- 独立 WiFi/Ethernet/SD/OTA/HTTP 初始化（全部使用 xiaozhi 现有能力）
- rev<3 变体、软件缩放、704x480、G.711U/OPUS/AMR 等其他音轨编码
