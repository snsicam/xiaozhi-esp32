#include "sdkconfig.h"

#if CONFIG_XIAOZHI_NETWORK_ETHERNET
#include "ethernet_board.h"
#else
#include "wifi_board.h"
#endif
#include "codecs/es8311_audio_codec.h"
#include "application.h"
#include "display/lcd_display.h"
// #include "display/no_display.h"
#include "button.h"

#include <ssid_manager.h>

#include "esp_video.h"
#include "esp_video_init.h"
#include "esp_cam_sensor_xclk.h"

#include "esp_lcd_panel_ops.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_ldo_regulator.h"

#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_jd9365.h"
#include "lcd_init_cmds.h"
#include "config.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lvgl_port.h>
#include <material_symbols.h>
#include "esp_lcd_touch_gt911.h"

#if CONFIG_SLAVE_SOC_WIFI_SUPPORT_5G && !CONFIG_XIAOZHI_NETWORK_ETHERNET
#include <esp_event.h>
#include <esp_wifi.h>
#endif

#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
#include "video_rtsp.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "http_control.h"
#include "ota_manager.h"
#include "sd_manager.h"
#include "wifi_init.h"
#include "wifi_prov.h"

// Serializes vision-question-answering Capture() with RTSP camera ownership.
class ArbitratedCamera : public Camera {
public:
    explicit ArbitratedCamera(EspVideo* inner) : inner_(inner) {}

    void SetExplainUrl(const std::string& url, const std::string& token) override {
        inner_->SetExplainUrl(url, token);
    }
    bool Capture() override {
        video_rtsp_camera_lock();
        bool ok = inner_->Capture();
        video_rtsp_camera_unlock();
        return ok;
    }
    bool SetHMirror(bool enabled) override { return inner_->SetHMirror(enabled); }
    bool SetVFlip(bool enabled) override { return inner_->SetVFlip(enabled); }
    std::expected<std::string, std::string> Explain(const std::string& question) override {
        return inner_->Explain(question);
    }
    std::expected<std::string, std::string> Explain(const std::string& question,
                                                    const std::string& url,
                                                    const std::string& token) override {
        return inner_->Explain(question, url, token);
    }

    static esp_err_t Suspend(void* ctx) {
        auto* self = static_cast<ArbitratedCamera*>(ctx);
        return self->inner_->Suspend() ? ESP_OK : ESP_FAIL;
    }
    static esp_err_t Resume(void* ctx) {
        auto* self = static_cast<ArbitratedCamera*>(ctx);
        return self->inner_->Resume() ? ESP_OK : ESP_FAIL;
    }

private:
    EspVideo* inner_;
};

/* Post-network extension init: microSD (shares SDMMC with ESP-Hosted) and the
 * HTTP control server. Run once after the first got-ip event. */
static void RtspExtStartTask(void* /*arg*/) {
#if CONFIG_SD_CARD_ENABLE
    {
        esp_err_t err = sd_manager_init();
        if (err != ESP_OK) {
            ESP_LOGW("WaveshareEsp32p4nano", "sd_manager_init: %s", esp_err_to_name(err));
        }
    }
#endif
#if CONFIG_HTTP_CONTROL_ENABLE
    {
        esp_err_t err = http_control_start();
        if (err != ESP_OK) {
            ESP_LOGW("WaveshareEsp32p4nano", "http_control_start: %s", esp_err_to_name(err));
        }
    }
#endif
    vTaskDelete(nullptr);
}

#if CONFIG_XIAOZHI_NETWORK_ETHERNET
/* xiaozhi's EthernetBoard never initializes the C5 WiFi driver, so the synced
 * standalone WiFi/BLE provisioning stack brings it up as a secondary link
 * (RTSP/HTTP listen on INADDR_ANY). WifiBoard variants keep xiaozhi's own
 * WifiManager instead. */
static void RtspStandaloneWifiInit() {
    esp_err_t err = wifi_init_base();
    if (err != ESP_OK) {
        ESP_LOGW("WaveshareEsp32p4nano", "wifi_init_base: %s", esp_err_to_name(err));
        return;
    }
    char ssid[33] = { 0 };
    char password[65] = { 0 };
    if (wifi_prov_load_credentials(ssid, sizeof(ssid), password, sizeof(password))) {
        ESP_LOGI("WaveshareEsp32p4nano", "Using WiFi credentials from NVS: '%s'", ssid);
        (void)wifi_apply_config(ssid, password);
        return;
    }
    if (CONFIG_RTSP_WIFI_SSID[0] != '\0') {
        ESP_LOGI("WaveshareEsp32p4nano", "Using compiled-in RTSP WiFi SSID: '%s'",
                 CONFIG_RTSP_WIFI_SSID);
        (void)wifi_apply_config(CONFIG_RTSP_WIFI_SSID, CONFIG_RTSP_WIFI_PASSWORD);
        return;
    }
#if CONFIG_BLE_PROVISION_ENABLE
    if (wifi_prov_should_start()) {
        ESP_LOGI("WaveshareEsp32p4nano", "No WiFi credentials; starting BLE provisioning");
        err = wifi_prov_start();
        if (err != ESP_OK) {
            ESP_LOGE("WaveshareEsp32p4nano", "BLE provisioning start failed: %s",
                     esp_err_to_name(err));
        }
    }
#endif
}
#endif  // CONFIG_XIAOZHI_NETWORK_ETHERNET

/* Starts the RTSP TCP listener. Triggered by got-ip event; safe because
 * esp_netif_init() + esp_event_loop_create_default() run inside
 * WifiManager::Initialize() before any got-ip event fires. */
static void OnRtspGotIp(void* /*arg*/, esp_event_base_t /*base*/,
                        int32_t /*event_id*/, void* /*event_data*/) {
    static bool s_ext_started = false;
    if (!s_ext_started) {
        s_ext_started = true;
        /* SD mount/FAT and HTTP server need lwIP up; run them off the event
         * loop task so a blocking SD retry does not stall IP events. */
        xTaskCreate(RtspExtStartTask, "rtsp_ext", 6144, nullptr, 5, nullptr);
    }
    esp_err_t err = video_rtsp_on_network_ready();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW("WaveshareEsp32p4nano", "video_rtsp_on_network_ready: %s",
                 esp_err_to_name(err));
    }
}

/* Registers the got-ip handler. Polls until the default event loop exists
 * (created by WifiManager::Initialize() / EthernetBoard::StartNetwork()),
 * then subscribes to WiFi STA and Ethernet got-ip events. */
static void RtspEventRegisterTask(void* /*arg*/) {
    for (int attempt = 0; attempt < 120; attempt++) {  // up to 60s
        esp_err_t err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                  OnRtspGotIp, nullptr);
        if (err == ESP_ERR_INVALID_STATE) {
            /* Default loop not created yet; wait and retry. */
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        /* Loop exists (or already registered). Also subscribe to Ethernet. */
        esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                  OnRtspGotIp, nullptr);
        break;
    }
    vTaskDelete(nullptr);
}
#endif  // CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO

#define TAG "WaveshareEsp32p4nano"

#if !CONFIG_XIAOZHI_NETWORK_ETHERNET
// 预置默认 WiFi（仅当 NVS 中无任何已保存 SSID 时写入一次，避免覆盖配网结果）。
// 可通过 menuconfig -> Default WiFi (Waveshare ESP32-P4-NANO) 修改；
// SSID 留空则关闭预置 WiFi，改用配网方式。
#define DEFAULT_WIFI_SSID     CONFIG_XIAOZHI_DEFAULT_WIFI_SSID
#define DEFAULT_WIFI_PASSWORD CONFIG_XIAOZHI_DEFAULT_WIFI_PASSWORD
#endif

#if CONFIG_SLAVE_SOC_WIFI_SUPPORT_5G && !CONFIG_XIAOZHI_NETWORK_ETHERNET
// ESP32-C5 从机在 STA 启动时需要显式下发一次 band mode，否则 5G AP 扫描失败（reason 201）。
static void OnWifiStaStart(void* /*arg*/, esp_event_base_t /*base*/,
                           int32_t /*id*/, void* /*data*/) {
    esp_err_t err = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_band_mode(AUTO) failed: %s", esp_err_to_name(err));
    }
}
#endif

#if CONFIG_XIAOZHI_NETWORK_ETHERNET
using WaveshareEsp32p4nanoBase = EthernetBoard;
#else
using WaveshareEsp32p4nanoBase = WifiBoard;
#endif

class CustomBacklight : public Backlight {
public:
    CustomBacklight(i2c_master_bus_handle_t i2c_handle)
        : Backlight(), i2c_handle_(i2c_handle) {}

protected:
    i2c_master_bus_handle_t i2c_handle_;

    virtual void SetBrightnessImpl(uint8_t brightness) override {
        uint8_t i2c_address = 0x45;     // 7-bit address
        uint8_t reg = 0x96;
        uint8_t data[2] = {reg, brightness};

        i2c_master_dev_handle_t dev_handle;
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = i2c_address,
            .scl_speed_hz = 100000,
        };

        esp_err_t err = i2c_master_bus_add_device(i2c_handle_, &dev_cfg, &dev_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(err));
            return;
        }

        err = i2c_master_transmit(dev_handle, data, sizeof(data), -1);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to transmit brightness: %s", esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "Backlight brightness set to %u", brightness);
        }

        // i2c_master_bus_rm_device(dev_handle);
    }
};

class WaveshareEsp32p4nano : public WaveshareEsp32p4nanoBase {
private:
    i2c_master_bus_handle_t codec_i2c_bus_;
    Button boot_button_;
    LcdDisplay *display__ = nullptr;
    EspVideo* camera_ = nullptr;
#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
    ArbitratedCamera* arbitrated_camera_ = nullptr;
#endif
    CustomBacklight *backlight_ = nullptr;
#if CONFIG_XIAOZHI_NETWORK_ETHERNET && CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
    NetworkEventCallback app_network_callback_;
    bool wifi_connected_ = false;
    bool reported_connected_ = false;

    static void OnWifiGotIp(void* arg, esp_event_base_t /*base*/,
                            int32_t /*event_id*/, void* /*data*/) {
        auto* self = static_cast<WaveshareEsp32p4nano*>(arg);
        self->wifi_connected_ = true;
        self->ReportNetworkState(true, "WiFi");
    }
    static void OnWifiDisconnected(void* arg, esp_event_base_t /*base*/,
                                   int32_t /*event_id*/, void* /*data*/) {
        auto* self = static_cast<WaveshareEsp32p4nano*>(arg);
        self->wifi_connected_ = false;
        self->ReportNetworkState(false, "");
    }
    void ReportNetworkState(bool connected_event, const std::string& data) {
        bool now = connected_ || wifi_connected_;
        if (connected_event) {
            if (now && !reported_connected_) {
                reported_connected_ = true;
                if (app_network_callback_) {
                    app_network_callback_(NetworkEvent::Connected, data);
                }
            }
        } else if (!now && reported_connected_) {
            reported_connected_ = false;
            if (app_network_callback_) {
                app_network_callback_(NetworkEvent::Disconnected, "");
            }
        }
    }
#endif

    void InitializeCodecI2c() {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_1,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &codec_i2c_bus_));
    }

    static esp_err_t bsp_enable_dsi_phy_power(void) {
#if MIPI_DSI_PHY_PWR_LDO_CHAN > 0
        // Turn on the power for MIPI DSI PHY, so it can go from "No Power" state to "Shutdown" state
        static esp_ldo_channel_handle_t phy_pwr_chan = NULL;
        esp_ldo_channel_config_t ldo_cfg = {
            .chan_id = MIPI_DSI_PHY_PWR_LDO_CHAN,
            .voltage_mv = MIPI_DSI_PHY_PWR_LDO_VOLTAGE_MV,
        };
        esp_ldo_acquire_channel(&ldo_cfg, &phy_pwr_chan);
        ESP_LOGI(TAG, "MIPI DSI PHY Powered on");
#endif // BSP_MIPI_DSI_PHY_PWR_LDO_CHAN > 0

        return ESP_OK;
    }

    void InitializeLCD() {
        uint8_t chip_addr = 0x45;
        uint8_t write_cmds[4][2] = {{0x95, 0x11}, {0x95, 0x17}, {0x96, 0x00}, {0x96, 0xFF}};
        i2c_device_config_t i2c_dev_conf = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = chip_addr,
            .scl_speed_hz = 100000,
        };
        i2c_master_dev_handle_t dev_handle = NULL;
        if (i2c_master_bus_add_device(codec_i2c_bus_, &i2c_dev_conf, &dev_handle) == ESP_OK)
        {
            for (uint8_t i = 0; i < 4; i++)
            {
                i2c_master_transmit(dev_handle, write_cmds[i], 2, 50);
            }
            i2c_master_bus_rm_device(dev_handle);
        }

        bsp_enable_dsi_phy_power();
        esp_lcd_panel_io_handle_t io = NULL;
        esp_lcd_panel_handle_t disp_panel = NULL;

        esp_lcd_dsi_bus_handle_t mipi_dsi_bus = NULL;
        esp_lcd_dsi_bus_config_t bus_config = {
            .bus_id = 0,
            .num_data_lanes = 2,
            .lane_bit_rate_mbps = 1500,
        };
        esp_lcd_new_dsi_bus(&bus_config, &mipi_dsi_bus);

        ESP_LOGI(TAG, "Install MIPI DSI LCD control panel");
        // we use DBI interface to send LCD commands and parameters
        esp_lcd_dbi_io_config_t dbi_config = JD9365_PANEL_IO_DBI_CONFIG();
        esp_lcd_new_panel_io_dbi(mipi_dsi_bus, &dbi_config, &io);

        esp_lcd_dpi_panel_config_t dpi_config = {
            .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
            .dpi_clock_freq_mhz = 80,
            .in_color_format = LCD_COLOR_FMT_RGB565,
            .out_color_format = LCD_COLOR_FMT_RGB565,
            .num_fbs = 1,
            .video_timing = {
                .h_size = 800,
                .v_size = 1280,
                .hsync_pulse_width = 20,
                .hsync_back_porch = 20,
                .hsync_front_porch = 40,
                .vsync_pulse_width = 10,
                .vsync_back_porch = 4,
                .vsync_front_porch = 30,
            },
        };

        jd9365_vendor_config_t vendor_config = {
            .init_cmds = lcd_init_cmds,
            .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
            .mipi_config = {
                .dsi_bus = mipi_dsi_bus,
                .dpi_config = &dpi_config,
                .lane_num = 2,
            },
        };

        const esp_lcd_panel_dev_config_t lcd_dev_config = {
            .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
            .bits_per_pixel = 16,
            .reset_gpio_num = PIN_NUM_LCD_RST,
            .vendor_config = &vendor_config,
        };
        esp_lcd_new_panel_jd9365(io, &lcd_dev_config, &disp_panel);
        esp_lcd_panel_reset(disp_panel);
        esp_lcd_panel_init(disp_panel);

        display__ = new MipiLcdDisplay(io, disp_panel, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                       DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
        backlight_ = new CustomBacklight(codec_i2c_bus_);
        backlight_->RestoreBrightness();
    }
    void InitializeTouch()
    {
        esp_lcd_touch_handle_t tp;
        esp_lcd_touch_config_t tp_cfg = {
            .x_max = DISPLAY_WIDTH,
            .y_max = DISPLAY_HEIGHT,
            .rst_gpio_num = GPIO_NUM_NC,
            .int_gpio_num = GPIO_NUM_NC,
            .levels = {
                .reset = 0,
                .interrupt = 0,
            },
            .flags = {
                .swap_xy = 0,
                .mirror_x = 0,
                .mirror_y = 0,
            },
        };
        esp_lcd_panel_io_handle_t tp_io_handle = NULL;
        esp_lcd_panel_io_i2c_config_t tp_io_config = {
            .dev_addr = ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS, 
            .control_phase_bytes = 1,
            .dc_bit_offset = 0,
            .lcd_cmd_bits = 16,                            
            .flags =
            {
                .disable_control_phase = 1,
            }
	    };
        tp_io_config.scl_speed_hz = 100 * 1000;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(codec_i2c_bus_, &tp_io_config, &tp_io_handle));
        ESP_LOGI(TAG, "Initialize touch controller");
        ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_gt911(tp_io_handle, &tp_cfg, &tp));
        const lvgl_port_touch_cfg_t touch_cfg = {
            .disp = lv_display_get_default(),
            .handle = tp,
        };
        lvgl_port_add_touch(&touch_cfg);
        ESP_LOGI(TAG, "Touch panel initialized successfully");
    }
    void InitializeCamera() {
        esp_video_init_csi_config_t base_csi_config = {
            .sccb_config = {
                .init_sccb = false,
                .i2c_handle = codec_i2c_bus_,
                .freq = 400000,
            },
            .reset_pin = GPIO_NUM_NC,
            .pwdn_pin  = GPIO_NUM_NC,
        };

        esp_video_init_config_t cam_config = {
            .csi      = &base_csi_config,
        };

        camera_ = new EspVideo(cam_config);
    }
    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
#if CONFIG_XIAOZHI_NETWORK_ETHERNET
            if (app.GetDeviceState() != kDeviceStateStarting) {
                app.ToggleChatState();
            }
#else
            // During startup (before connected), pressing BOOT button enters Wi-Fi config mode without reboot
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
#endif
        });
    }

public:
#if CONFIG_SLAVE_SOC_WIFI_SUPPORT_5G && !CONFIG_XIAOZHI_NETWORK_ETHERNET
    void StartNetwork() override {
        // Register before WifiStation::Start() so band mode is applied before its first scan.
        esp_event_loop_create_default();
        esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_START,
                                            &OnWifiStaStart, nullptr, nullptr);
        WifiBoard::StartNetwork();
    }
#endif
#if CONFIG_XIAOZHI_NETWORK_ETHERNET
    void StartNetwork() override {
        // Run Ethernet and C5 WiFi simultaneously: EthernetBoard brings up EMAC,
        // the standalone WiFi stack connects to the configured SSID (or BLE
        // provisioning) and feeds the same application network state.
        EthernetBoard::StartNetwork();
#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
        esp_event_loop_create_default();
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                            &OnWifiGotIp, this, nullptr);
        esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                            &OnWifiDisconnected, this, nullptr);
        RtspStandaloneWifiInit();
#endif
    }
#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        app_network_callback_ = std::move(callback);
        EthernetBoard::SetNetworkEventCallback([this](NetworkEvent event,
                                                      const std::string& data) {
            if (event == NetworkEvent::Connected) {
                ReportNetworkState(true, data);
            } else if (event == NetworkEvent::Disconnected) {
                ReportNetworkState(false, "");
            } else if (!connected_ && !wifi_connected_ && app_network_callback_) {
                app_network_callback_(event, data);
            }
        });
    }
    const char* GetNetworkStateIcon() override {
        if (connected_) {
            return MATERIAL_SYMBOLS_ANDROID_CELL_4_BAR;
        }
        if (wifi_connected_) {
            return MATERIAL_SYMBOLS_WIFI;
        }
        return MATERIAL_SYMBOLS_ANDROID_CELL_4_BAR_OFF;
    }
#endif  // CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
#endif  // CONFIG_XIAOZHI_NETWORK_ETHERNET

    WaveshareEsp32p4nano() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeCodecI2c();
#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO && CONFIG_OTA_ENABLE
        /* Confirm the booted app for rollback protection and start periodic
         * OTA check (separate from xiaozhi's built-in OTA client). */
        if (ota_manager_init() != ESP_OK) {
            ESP_LOGW(TAG, "ota_manager_init failed");
        }
#endif
// 硬件不接屏时关闭 LCD/触摸/背光初始化，避免 DSI read timeout 与 I2C 0x45 NACK 刷屏。
// 接回屏幕时将下方宏改为 1 即可恢复。
#ifndef CONFIG_WAVESHARE_P4_NANO_ENABLE_LCD
#define CONFIG_WAVESHARE_P4_NANO_ENABLE_LCD 0
#endif
#if CONFIG_WAVESHARE_P4_NANO_ENABLE_LCD
        InitializeLCD();
        InitializeTouch();
#endif
        InitializeCamera();
#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
        arbitrated_camera_ = new ArbitratedCamera(camera_);
        video_rtsp_set_camera_arbiter(ArbitratedCamera::Suspend,
                                      ArbitratedCamera::Resume,
                                      arbitrated_camera_);
        if (video_rtsp_start(codec_i2c_bus_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to start RTSP video");
        }
        /* Periodic CPU usage report for tuning the dual-stream pipeline. */
        video_rtsp_perf_monitor_start();
        /* Register got-ip handler so the RTSP listener starts only after
         * esp_netif_init() + tcpip mbox are ready (WifiManager::Initialize). */
        xTaskCreate(RtspEventRegisterTask, "rtsp_evt_reg", 4096, nullptr, 5, nullptr);
#endif
        InitializeButtons();
#if !CONFIG_XIAOZHI_NETWORK_ETHERNET
        InitializeDefaultWifi();
#endif
    }

#if !CONFIG_XIAOZHI_NETWORK_ETHERNET
    // 预置默认 WiFi：仅当 NVS 中无任何已保存 SSID 时写入一次，
    // 这样首次启动即可自动连接，无需手动配网；用户后续配网的结果会保留并覆盖。
    void InitializeDefaultWifi() {
        if (DEFAULT_WIFI_SSID[0] == '\0') {
            return;  // 未配置预置 SSID，等待热点/BluFi 配网
        }
        auto& ssid_manager = SsidManager::GetInstance();
        if (!ssid_manager.GetSsidList().empty()) {
            return;  // 已有保存的 SSID（来自配网或上次预置），不覆盖
        }
        ESP_LOGI(TAG, "No saved SSID, injecting default WiFi: %s", DEFAULT_WIFI_SSID);
        ssid_manager.AddSsid(DEFAULT_WIFI_SSID, DEFAULT_WIFI_PASSWORD);
    }
#endif

    virtual AudioCodec *GetAudioCodec() override {
        static Es8311AudioCodec audio_codec(codec_i2c_bus_, I2C_NUM_1, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
                                            AUDIO_I2S_GPIO_MCLK, AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN,
                                            AUDIO_CODEC_PA_PIN, AUDIO_CODEC_ES8311_ADDR);
        return &audio_codec;
    }

    virtual Display *GetDisplay() override {
        // 未接屏时 display__ 为 nullptr，回退到 NoDisplay（空实现），避免应用层解引用崩溃
        if (display__ == nullptr) {
            static NoDisplay no_display;
            return &no_display;
        }
        return display__;
    }

    virtual Camera* GetCamera() override {
#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO
        return arbitrated_camera_;
#else
        return camera_;
#endif
    }

    virtual Backlight *GetBacklight() override {
         return backlight_;
     }

#if CONFIG_XIAOZHI_ENABLE_RTSP_VIDEO && !CONFIG_XIAOZHI_NETWORK_ETHERNET
    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        /* RTSP 视频需要持续吞吐与低延时：与 esp32p4-uvc-video 一致禁用 WiFi 省电
         * (WIFI_PS_NONE)。否则 C5 从机进入 MAX_MODEM 后 RTP UDP 突发会被缓冲/延迟。 */
        (void)level;
        WifiBoard::SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    }
#endif
};

DECLARE_BOARD(WaveshareEsp32p4nano);
