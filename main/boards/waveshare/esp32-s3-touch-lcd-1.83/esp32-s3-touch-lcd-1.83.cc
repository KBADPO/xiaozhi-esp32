#include "wifi_board.h"
#include "display/lcd_display.h"
#include "codecs/box_audio_codec.h"
#include "application.h"
#include "button.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "config.h"
#include "power_save_timer.h"
#include "axp2101.h"
#include "i2c_device.h"

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include "settings.h"

#include <esp_lcd_touch_cst816s.h>
#include <esp_lvgl_port.h>
#include <esp_timer.h>
#include <lvgl.h>
#include <cmath>

#define TAG "WaveshareEsp32s3TouchLCD1inch83"

class Pmic : public Axp2101 {
public:
    Pmic(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : Axp2101(i2c_bus, addr) {
        WriteReg(0x22, 0b110); // PWRON > OFFLEVEL as POWEROFF Source enable
        WriteReg(0x27, 0x10);  // hold 4s to power off

        // Disable All DCs but DC1
        WriteReg(0x80, 0x01);
        // Disable All LDOs
        WriteReg(0x90, 0x00);
        WriteReg(0x91, 0x00);

        // Set DC1 to 3.3V
        WriteReg(0x82, (3300 - 1500) / 100);

        // Set ALDO1 to 3.3V
        WriteReg(0x92, (3300 - 500) / 100);

        // Enable ALDO1(MIC)
        WriteReg(0x90, 0x01);

        WriteReg(0x64, 0x02); // CV charger voltage setting to 4.1V

        WriteReg(0x61, 0x02); // set Main battery precharge current to 50mA
        WriteReg(0x62, 0x08); // set Main battery charger current to 400mA ( 0x08-200mA, 0x09-300mA, 0x0A-400mA )
        WriteReg(0x63, 0x01); // set Main battery term charge current to 25mA
    }
};

class Qmi8658 : public I2cDevice {
public:
    Qmi8658(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr) {}

    bool Init() {
        uint8_t who_am_i = ReadReg(0x00);
        if (who_am_i != 0x05) {
            ESP_LOGW(TAG, "QMI8658 not found (WHO_AM_I=0x%02X)", who_am_i);
            return false;
        }
        WriteReg(0x02, 0x60);  // CTRL1: address auto-increment
        WriteReg(0x03, 0x24);  // CTRL2: Accel +-8g, 250Hz
        WriteReg(0x04, 0x54);  // CTRL3: Gyro +-512dps, 250Hz
        WriteReg(0x08, 0x03);  // CTRL7: Enable Accel + Gyro
        ESP_LOGI(TAG, "QMI8658 IMU initialized (0x%02X)", device_address_);
        return true;
    }

    void ReadAccelGyro(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
        uint8_t buf[12] = {0};
        ReadRegs(0x35, buf, sizeof(buf));
        auto to_i16 = [&](int idx) -> int16_t {
            return static_cast<int16_t>(buf[idx] | (buf[idx + 1] << 8));
        };
        ax = to_i16(0) / 4096.0f;
        ay = to_i16(2) / 4096.0f;
        az = to_i16(4) / 4096.0f;
        gx = to_i16(6) / 64.0f;
        gy = to_i16(8) / 64.0f;
        gz = to_i16(10) / 64.0f;
    }
};

class WaveshareEsp32s3TouchLCD1inch83 : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_;
    Pmic* pmic_ = nullptr;
    Qmi8658* qmi8658_ = nullptr;
    esp_timer_handle_t imu_timer_ = nullptr;
    Button boot_button_;
    Display* display_;
    PowerSaveTimer* power_save_timer_;
    bool in_sleep_mode_ = false;
    bool face_down_active_ = false;
    int face_down_ticks_ = 0;
    int shake_cooldown_ticks_ = 0;
    int orient_ticks_ = 0;
    lv_display_rotation_t current_rotation_ = LV_DISPLAY_ROTATION_0;

    void InitializePowerSaveTimer() {
        power_save_timer_ = new PowerSaveTimer(-1, 300, 900);
        power_save_timer_->OnEnterSleepMode([this]() {
            in_sleep_mode_ = true;
            GetDisplay()->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(0); });
        power_save_timer_->OnExitSleepMode([this]() {
            in_sleep_mode_ = false;
            GetDisplay()->SetPowerSaveMode(false);
            if (!face_down_active_) {
                GetBacklight()->RestoreBrightness();
            } });
        power_save_timer_->OnShutdownRequest([this](){ 
            pmic_->PowerOff(); });
        power_save_timer_->SetEnabled(true);
    }

    void InitializeCodecI2c() {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void InitializeAxp2101() {
        ESP_LOGI(TAG, "Init AXP2101");
        pmic_ = new Pmic(i2c_bus_, 0x34);
    }

    void PollImu() {
        if (qmi8658_ == nullptr) {
            return;
        }
        float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
        qmi8658_->ReadAccelGyro(ax, ay, az, gx, gy, gz);
        float mag = std::sqrt(ax * ax + ay * ay + az * az);
        float delta_g = std::fabs(mag - 1.0f);
        float gyro_sum = std::fabs(gx) + std::fabs(gy) + std::fabs(gz);

        // 1. Raise-to-wake when sleeping
        if (in_sleep_mode_ && !face_down_active_ && (delta_g > 0.28f || gyro_sum > 80.0f)) {
            power_save_timer_->WakeUp();
        }

        // 2. Face-down detection: stop conversation and turn off screen
        if (az < -0.82f && std::fabs(ax) < 0.45f && std::fabs(ay) < 0.45f) {
            if (face_down_ticks_ < 10) {
                face_down_ticks_++;
            }
            if (face_down_ticks_ == 8 && !face_down_active_) {
                face_down_active_ = true;
                GetBacklight()->SetBrightness(0);
                auto& app = Application::GetInstance();
                app.Schedule([&app]() {
                    auto st = app.GetDeviceState();
                    if (st == kDeviceStateSpeaking) {
                        app.AbortSpeaking(kAbortReasonNone);
                    } else if (st == kDeviceStateListening) {
                        app.StopListening();
                    }
                });
            }
        } else {
            face_down_ticks_ = 0;
            if (face_down_active_ && az > -0.45f) {
                face_down_active_ = false;
                if (!in_sleep_mode_) {
                    GetBacklight()->RestoreBrightness();
                }
            }
        }

        // 3. Shake detection (with 3s cooldown)
        if (shake_cooldown_ticks_ > 0) {
            shake_cooldown_ticks_--;
        } else if (!face_down_active_) {
            if (delta_g > 1.85f) {
                shake_cooldown_ticks_ = 30;
                power_save_timer_->WakeUp();
                auto& app = Application::GetInstance();
                app.Schedule([this]() {
                    GetDisplay()->SetEmotion("shocked");
                    GetDisplay()->SetChatMessage("system", "Ой! Не тряси мене так!");
                });
            } else if (delta_g > 1.15f) {
                shake_cooldown_ticks_ = 30;
                power_save_timer_->WakeUp();
                auto& app = Application::GetInstance();
                if (app.GetDeviceState() == kDeviceStateIdle) {
                    app.ToggleChatState();
                }
            }
        }

        // 4. Auto-rotate 0 <-> 180 deg when held upright or upside-down
        lv_display_rotation_t target_rot = current_rotation_;
        if (ay > 0.65f) {
            target_rot = LV_DISPLAY_ROTATION_0;
        } else if (ay < -0.65f) {
            target_rot = LV_DISPLAY_ROTATION_180;
        }
        if (target_rot != current_rotation_) {
            orient_ticks_++;
            if (orient_ticks_ >= 8) {
                orient_ticks_ = 0;
                current_rotation_ = target_rot;
                if (lvgl_port_lock(50)) {
                    lv_display_set_rotation(lv_display_get_default(), current_rotation_);
                    lvgl_port_unlock();
                }
                if (current_rotation_ == LV_DISPLAY_ROTATION_180) {
                    Application::GetInstance().Schedule([this]() {
                        GetDisplay()->SetEmotion("silly");
                    });
                }
            }
        } else {
            orient_ticks_ = 0;
        }
    }

    void InitializeImu() {
        qmi8658_ = new Qmi8658(i2c_bus_, 0x6B);
        if (!qmi8658_->Init()) {
            delete qmi8658_;
            qmi8658_ = nullptr;
            return;
        }
        esp_timer_create_args_t imu_timer_args = {
            .callback = [](void* arg) {
                static_cast<WaveshareEsp32s3TouchLCD1inch83*>(arg)->PollImu();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "imu_timer",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&imu_timer_args, &imu_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(imu_timer_, 100 * 1000));  // 100ms
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH*  DISPLAY_HEIGHT*  sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

#if CONFIG_USE_DEVICE_AEC
        boot_button_.OnDoubleClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateIdle) {
                app.SetAecMode(app.GetAecMode() == kAecOff ? kAecOnDeviceSide : kAecOff);
            }
        });
#endif
    }

    void InitializeDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;

        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = 0;
        io_config.pclk_hz = 24 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, true);
        // esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        esp_lcd_panel_disp_on_off(panel, true);
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeTouch() {
        esp_lcd_touch_handle_t tp;
        esp_lcd_touch_config_t tp_cfg = {
            .x_max = DISPLAY_WIDTH - 1,
            .y_max = DISPLAY_HEIGHT - 1,
            .rst_gpio_num = GPIO_NUM_39,
            .int_gpio_num = GPIO_NUM_13,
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
        esp_lcd_panel_io_i2c_config_t tp_io_config = {};
        tp_io_config.dev_addr = ESP_LCD_TOUCH_IO_I2C_CST816S_ADDRESS;
        tp_io_config.scl_speed_hz = 400 * 1000;
        tp_io_config.control_phase_bytes = 1;
        tp_io_config.dc_bit_offset = 0;
        tp_io_config.lcd_cmd_bits = 8;
        tp_io_config.lcd_param_bits = 0;
        tp_io_config.flags.disable_control_phase = 1;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_, &tp_io_config, &tp_io_handle));
        ESP_LOGI(TAG, "Initialize touch controller");
        ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));
        const lvgl_port_touch_cfg_t touch_cfg = {
            .disp = lv_display_get_default(),
            .handle = tp,
        };
        lvgl_port_add_touch(&touch_cfg);
        ESP_LOGI(TAG, "Touch panel initialized successfully");
    }

    // 初始化工具
    void InitializeTools() {
        auto &mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.system.reconfigure_wifi",
            "End this conversation and enter WiFi configuration mode.\n"
            "**CAUTION** You must ask the user to confirm this action.",
            PropertyList(), [this](const PropertyList& properties) {
                EnterWifiConfigMode();
                return true;
            });

        mcp_server.AddTool("self.power.set_sleep_timer",
            "Set screen dim timeout (dim_minutes, 0 to disable) and auto power-off timeout (off_minutes, 0 to disable).",
            PropertyList({
                Property("dim_minutes", kPropertyTypeInteger, 0, 1440),
                Property("off_minutes", kPropertyTypeInteger, 0, 1440)
            }), [this](const PropertyList& properties) {
                int dim_min = properties["dim_minutes"].value<int>();
                int off_min = properties["off_minutes"].value<int>();
                Settings settings("wifi", true);
                settings.SetInt("sleep_dim_min", dim_min);
                settings.SetInt("sleep_off_min", off_min);
                if (power_save_timer_ != nullptr) {
                    power_save_timer_->ApplySettings();
                }
                return true;
            });
    }

public:
    WaveshareEsp32s3TouchLCD1inch83() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializePowerSaveTimer();
        InitializeCodecI2c();
        InitializeAxp2101();
        InitializeImu();
        InitializeSpi();
        InitializeDisplay();
        InitializeTouch();
        InitializeButtons();
        InitializeTools();
        GetBacklight()->RestoreBrightness();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static BoxAudioCodec audio_codec(
            i2c_bus_, 
            AUDIO_INPUT_SAMPLE_RATE, 
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK, 
            AUDIO_I2S_GPIO_BCLK, 
            AUDIO_I2S_GPIO_WS, 
            AUDIO_I2S_GPIO_DOUT, 
            AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN, 
            AUDIO_CODEC_ES8311_ADDR, 
            AUDIO_CODEC_ES7210_ADDR, 
            AUDIO_INPUT_REFERENCE);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    virtual bool GetBatteryLevel(int &level, bool &charging, bool &discharging) override {
        static bool last_discharging = false;
        charging = pmic_->IsCharging();
        discharging = pmic_->IsDischarging();
        if (discharging != last_discharging)
        {
            power_save_timer_->SetEnabled(discharging);
            last_discharging = discharging;
        }

        level = pmic_->GetBatteryLevel();
        return true;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (level != PowerSaveLevel::LOW_POWER) {
            power_save_timer_->WakeUp();
        }
        WifiBoard::SetPowerSaveLevel(level);
    }
};

DECLARE_BOARD(WaveshareEsp32s3TouchLCD1inch83);
