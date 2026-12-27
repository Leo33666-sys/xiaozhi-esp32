#include "wifi_board.h"
#include "display/lcd_display.h"
#include "esp_lcd_co5300.h"

#include "codecs/box_audio_codec.h"
#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "config.h"
#include "power_save_timer.h"
#include "axp2101.h"
#include "i2c_device.h"
#include "qmi8658_imu.h"
#include "robot_sfx.h"

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include "esp_io_expander_tca9554.h"
#include "settings.h"
#include <esp_heap_caps.h>
#include <esp_lcd_touch_cst9217.h>
#include <esp_lvgl_port.h>
#include <esp_http_client.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <wifi_manager.h>
#include <ssid_manager.h>

#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lvgl.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#define TAG "WaveshareEsp32s3TouchAMOLED1inch75"
#define CARD_SERVER_BASE "http://192.168.219.100:8004"
#define INFO_SERVER_URL  "http://192.168.219.100:8004/api/info"

class Pmic : public Axp2101 {
public:
    Pmic(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : Axp2101(i2c_bus, addr) {
        WriteReg(0x22, 0b110); // PWRON > OFFLEVEL as POWEROFF Source enable
        WriteReg(0x27, 0x10);  // hold 4s to power off

        WriteReg(0x80, 0x01);
        WriteReg(0x90, 0x00);
        WriteReg(0x91, 0x00);
        WriteReg(0x82, (3300 - 1500) / 100);
        WriteReg(0x92, (3300 - 500) / 100);
        WriteReg(0x90, 0x01);

        WriteReg(0x64, 0x02);
        WriteReg(0x61, 0x02);
        WriteReg(0x62, 0x08);
        WriteReg(0x63, 0x01);

        // Enable PWRON short-press IRQ (Reg 0x41 bit 3 = ponsp_irq_en) and clear pending flags (Reg 0x49)
        uint8_t irq_en1 = ReadReg(0x41);
        WriteReg(0x41, static_cast<uint8_t>(irq_en1 | 0x08));
        WriteReg(0x49, 0xFF);
    }

    bool ConsumePowerShortPress() {
        uint8_t st = ReadReg(0x49);
        if (st & 0x08) {
            WriteReg(0x49, 0x08);  // Write-1-to-clear ponsp_irq
            return true;
        }
        return false;
    }
};

#define LCD_OPCODE_WRITE_CMD (0x02ULL)
#define LCD_OPCODE_READ_CMD (0x03ULL)
#define LCD_OPCODE_WRITE_COLOR (0x32ULL)

static const co5300_lcd_init_cmd_t vendor_specific_init[] = {
    {0xFE, (uint8_t[]){0x20}, 1, 0},
    {0x19, (uint8_t[]){0x10}, 1, 0},
    {0x1C, (uint8_t[]){0xA0}, 1, 0},

    {0xFE, (uint8_t[]){0x00}, 1, 0},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 0},
    {0x51, (uint8_t[]){0xFF}, 1, 0},
    {0x63, (uint8_t[]){0xFF}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x06, 0x01, 0xD7}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x01, 0xD1}, 4, 600},
    {0x11, NULL, 0, 600},
    {0x29, NULL, 0, 0},
};

class CustomLcdDisplay : public SpiLcdDisplay {
public:
    enum TopPage {
        kPageHome = 0,
        kPageClock = 1,
        kPageLauncher = 2,
        kTopPageCount = 3,
    };

    enum NativeApp {
        kAppNone = 0,
        kAppWeather = 1,
        kAppSchedule = 2,
        kAppAlarm = 3,
        kAppTimer = 4,
        kAppCalc = 5,
        kAppCrosshair = 6,
        kAppFidget = 7,
        kAppSettings = 8,
        kAppWifi = 9,
        kAppCoupang = 10,
        kAppStock = 11,
    };

    enum FidgetToy {
        kFidgetBubble = 0,
        kFidgetSwitch = 1,
        kFidgetDial = 2,
        kFidgetRipple = 3,
        kFidgetGravity = 4,
        kFidgetCount = 5,
    };

private:
    std::function<void()> on_wifi_reset_;
    std::function<void(bool)> on_sleep_toggle_;
    std::function<void()> on_pwr_short_press_;
    Qmi8658Imu* imu_ = nullptr;
    Pmic* pmic_ = nullptr;
    int pwr_poll_div_ = 0;
    lv_obj_t* sleep_lock_shield_ = nullptr;
    bool touch_locked_ = false;

    TopPage top_page_ = kPageHome;
    NativeApp active_app_ = kAppNone;
    int64_t last_gesture_us_ = 0;

    // ===== Home Native Petting / Shake Reaction (Big Face + Cute SFX only) =====
    lv_obj_t* home_touch_layer_ = nullptr;
    int64_t last_poke_us_ = 0;
    int64_t last_shake_us_ = 0;
    bool poke_active_ = false;

    // ===== Galaxy Watch Style Quick Settings Panel (Swipe Down) =====
    lv_obj_t* quick_panel_ = nullptr;
    lv_obj_t* quick_status_lbl_ = nullptr;
    lv_obj_t* quick_torch_btn_ = nullptr;
    lv_obj_t* quick_mute_btn_ = nullptr;
    lv_obj_t* quick_mute_lbl_ = nullptr;
    lv_obj_t* quick_sleep_btn_ = nullptr;
    lv_obj_t* quick_sleep_lbl_ = nullptr;
    lv_obj_t* quick_bright_btn_ = nullptr;
    lv_obj_t* quick_bright_lbl_ = nullptr;
    lv_obj_t* bright_slider_ = nullptr;
    lv_obj_t* vol_slider_ = nullptr;
    int prev_volume_ = 70;
    bool is_muted_ = false;

    // Flashlight Overlay
    lv_obj_t* flashlight_panel_ = nullptr;
    int prev_brightness_ = 80;

    // ===== Native Clock Watch Face (Page 1) =====
    lv_obj_t* clock_panel_ = nullptr;
    lv_obj_t* clock_analog_box_ = nullptr;
    lv_obj_t* clock_digital_box_ = nullptr;
    lv_obj_t* clock_hour_line_ = nullptr;
    lv_obj_t* clock_min_line_ = nullptr;
    lv_obj_t* clock_sec_line_ = nullptr;
    lv_point_precise_t clock_hour_pts_[2] = {{233, 233}, {233, 140}};
    lv_point_precise_t clock_min_pts_[2] = {{233, 233}, {233, 95}};
    lv_point_precise_t clock_sec_pts_[2] = {{233, 233}, {233, 75}};
    lv_obj_t* clock_analog_date_lbl_ = nullptr;
    lv_obj_t* clock_analog_mini_lbl_ = nullptr;
    lv_obj_t* clock_dig_time_lbl_ = nullptr;
    lv_obj_t* clock_dig_sec_lbl_ = nullptr;
    lv_obj_t* clock_dig_date_lbl_ = nullptr;
    lv_obj_t* clock_dig_weather_lbl_ = nullptr;
    bool clock_digital_mode_ = false;

    // ===== Native 3x3 App Launcher (Page 2, Settings removed -> Fidget Hub added) =====
    lv_obj_t* launcher_panel_ = nullptr;

    // ===== Native App Container =====
    lv_obj_t* app_panel_ = nullptr;
    lv_obj_t* app_weather_view_ = nullptr;
    lv_obj_t* app_schedule_view_ = nullptr;
    lv_obj_t* app_alarm_view_ = nullptr;
    lv_obj_t* app_timer_view_ = nullptr;
    lv_obj_t* app_calc_view_ = nullptr;
    lv_obj_t* app_crosshair_view_ = nullptr;
    lv_obj_t* app_fidget_view_ = nullptr;
    lv_obj_t* app_settings_view_ = nullptr;
    lv_obj_t* app_wifi_view_ = nullptr;
    lv_obj_t* app_coupang_view_ = nullptr;
    lv_obj_t* app_stock_view_ = nullptr;

    // Stock Total Mini-App UI (Total + KR + US split!)
    lv_obj_t* stock_hdr_lbl_ = nullptr;
    lv_obj_t* stock_card_ = nullptr;
    lv_obj_t* stock_total_lbl_ = nullptr;
    lv_obj_t* stock_diff_lbl_ = nullptr;
    lv_obj_t* stock_kr_row_ = nullptr;
    lv_obj_t* stock_kr_lbl_ = nullptr;
    lv_obj_t* stock_kr_val_lbl_ = nullptr;
    lv_obj_t* stock_us_row_ = nullptr;
    lv_obj_t* stock_us_lbl_ = nullptr;
    lv_obj_t* stock_us_val_lbl_ = nullptr;
    lv_obj_t* stock_times_lbl_ = nullptr;
    int stock_count_ = 0;
    int stock_up_ = 0;
    int stock_kr_count_ = 0;
    int stock_kr_up_ = 0;
    int stock_us_count_ = 0;
    int stock_us_up_ = 0;
    std::string stock_total_ = "0원";
    std::string stock_diff_ = "0원";
    std::string stock_pct_ = "0.0%";
    std::string stock_kr_total_ = "0원";
    std::string stock_kr_pct_ = "0.0%";
    std::string stock_us_total_ = "0원";
    std::string stock_us_pct_ = "0.0%";
    std::string stock_time_ = "--:--";
    std::string stock_times_ = "08:55, 15:35";

    // Weather UI (0ms Today <-> 7-Day Weekly Forecast)
    struct WeatherDay {
        std::string label;
        std::string desc;
        int tmin = 0;
        int tmax = 0;
        int pop = 0;
    };
    static constexpr int kWeatherWeekRows = 4;
    int weather_subpage_ = 0;  // 0: Today, 1: Week days 1-4, 2: Week days 5-7
    lv_obj_t* weather_today_box_ = nullptr;
    lv_obj_t* weather_week_box_ = nullptr;
    lv_obj_t* weather_city_lbl_ = nullptr;
    lv_obj_t* weather_temp_lbl_ = nullptr;
    lv_obj_t* weather_desc_lbl_ = nullptr;
    lv_obj_t* weather_detail_lbl_ = nullptr;
    lv_obj_t* weather_time_lbl_ = nullptr;
    lv_obj_t* weather_wk_hdr_lbl_ = nullptr;
    lv_obj_t* weather_wk_row_boxes_[kWeatherWeekRows] = {nullptr};
    lv_obj_t* weather_wk_day_lbls_[kWeatherWeekRows] = {nullptr};
    lv_obj_t* weather_wk_desc_lbls_[kWeatherWeekRows] = {nullptr};
    lv_obj_t* weather_wk_temp_lbls_[kWeatherWeekRows] = {nullptr};
    lv_obj_t* weather_wk_nav_lbl_ = nullptr;
    lv_obj_t* weather_wk_dots_lbl_ = nullptr;
    std::vector<WeatherDay> weather_weekly_;
    std::string weather_text_ = "날씨 불러오는 중...";
    std::string weather_city_ = "광명시";
    std::string weather_temp_ = "--";
    std::string weather_desc_ = "로딩중";
    std::string weather_tmin_ = "-";
    std::string weather_tmax_ = "-";
    std::string weather_hum_ = "-";
    std::string weather_updated_ = "--:--";

    // Memo Pad + Schedule UI (0ms 2-Tab: 0=Memo Pad, 1=Schedule & Alarms)
    struct MemoItem {
        std::string id;
        std::string text;
        std::string when;
    };
    struct MemoDelReq {
        CustomLcdDisplay* self;
        std::string memo_id;
    };
    static constexpr int kMemoPerPage = 2;
    int sched_subpage_ = 0;  // 0: Memo Pad, 1: Schedule & Alarms
    int memo_page_ = 0;
    int memo_del_confirm_idx_ = -1;
    std::vector<MemoItem> memos_;
    lv_obj_t* memo_box_ = nullptr;
    lv_obj_t* sched_box_ = nullptr;
    lv_obj_t* memo_hdr_lbl_ = nullptr;
    lv_obj_t* memo_page_lbl_ = nullptr;
    lv_obj_t* memo_row_boxes_[kMemoPerPage] = {nullptr};
    lv_obj_t* memo_row_when_[kMemoPerPage] = {nullptr};
    lv_obj_t* memo_row_text_[kMemoPerPage] = {nullptr};
    lv_obj_t* memo_row_del_[kMemoPerPage] = {nullptr};
    lv_obj_t* memo_row_del_lbl_[kMemoPerPage] = {nullptr};
    lv_obj_t* schedule_date_lbl_ = nullptr;
    lv_obj_t* schedule_body_lbl_ = nullptr;
    std::string schedule_text_ = "일정 불러오는 중...";
    std::atomic<bool> fetching_{false};
    std::atomic<bool> fetch_force_{false};

    // Alarm UI & State
    lv_obj_t* alarm_time_lbl_ = nullptr;
    lv_obj_t* alarm_status_lbl_ = nullptr;
    lv_obj_t* alarm_switch_ = nullptr;
    lv_obj_t* alarm_stop_btn_ = nullptr;
    int alarm_hour_ = 7;
    int alarm_min_ = 30;
    bool alarm_enabled_ = false;
    bool alarm_ringing_ = false;
    int alarm_last_fired_min_ = -1;
    int alarm_ring_tick_ = 0;

    // Timer UI & State
    lv_obj_t* timer_arc_ = nullptr;
    lv_obj_t* timer_label_ = nullptr;
    lv_obj_t* timer_start_lbl_ = nullptr;
    int timer_total_sec_ = 180;
    int timer_remain_sec_ = 180;
    bool timer_running_ = false;
    bool timer_done_ = false;
    int timer_ring_tick_ = 0;

    // Calculator UI & State
    lv_obj_t* calc_expr_lbl_ = nullptr;
    lv_obj_t* calc_val_lbl_ = nullptr;
    std::string calc_input_ = "0";
    double calc_acc_ = 0.0;
    char calc_op_ = 0;
    bool calc_new_entry_ = true;

    // Crosshair (6-Axis Level) UI & State
    lv_obj_t* ch_ring_outer_ = nullptr;
    lv_obj_t* ch_ring_mid_ = nullptr;
    lv_obj_t* ch_ring_inner_ = nullptr;
    lv_obj_t* ch_axis_h_ = nullptr;
    lv_obj_t* ch_axis_v_ = nullptr;
    lv_obj_t* ch_bubble_ = nullptr;
    lv_obj_t* ch_angle_lbl_ = nullptr;
    int ch_palette_idx_ = 0;

    // ===== Digital Fidget Hub (5 Toys, Swipe Left/Right to switch, Swipe Up / BOOT to exit) =====
    FidgetToy fidget_toy_ = kFidgetBubble;
    lv_obj_t* fidget_title_lbl_ = nullptr;
    lv_obj_t* fidget_dots_lbl_ = nullptr;
    lv_obj_t* fidget_panels_[kFidgetCount] = {nullptr};

    // Toy 0: Bubble Pop (7 bubbles)
    lv_obj_t* bubble_btns_[7] = {nullptr};
    bool bubble_popped_[7] = {false};

    // Toy 1: Mechanical Click Switch
    lv_obj_t* sw_outer_btn_ = nullptr;
    lv_obj_t* sw_cap_ = nullptr;
    lv_obj_t* sw_cap_lbl_ = nullptr;
    lv_obj_t* sw_count_lbl_ = nullptr;
    bool sw_state_ = false;
    int sw_clicks_ = 0;

    // Toy 2: Rotary Click Wheel (12 detents)
    lv_obj_t* dial_dots_[12] = {nullptr};
    lv_obj_t* dial_center_lbl_ = nullptr;
    int dial_pos_ = 0;
    int dial_turns_ = 0;

    // Toy 3: Zen Ripple Pond (3 expanding rings)
    struct RippleSlot {
        lv_obj_t* obj = nullptr;
        int x = 233;
        int y = 233;
        int radius = 0;
        bool active = false;
    };
    RippleSlot ripples_[3];
    int ripple_next_ = 0;

    // Toy 4: Gravity Ball (6-axis + bounce SFX)
    lv_obj_t* grav_ring_ = nullptr;
    lv_obj_t* grav_ball_ = nullptr;
    float grav_x_ = 0.0f;
    float grav_y_ = 0.0f;
    float grav_vx_ = 0.0f;
    float grav_vy_ = 0.0f;
    int grav_color_idx_ = 0;
    int64_t last_bounce_sfx_us_ = 0;

    // Settings UI & State (3-subpage: 0=Main, 1=Sleep Timers, 2=Battery Usage Graph)
    struct BattSample {
        uint8_t pct = 0;
        bool chg = false;
    };
    static constexpr int kBattBars = 24;
    int settings_subpage_ = 0;
    lv_obj_t* set_main_box_ = nullptr;
    lv_obj_t* set_sleep_box_ = nullptr;
    lv_obj_t* set_batt_box_ = nullptr;
    lv_obj_t* set_batt_lbl_ = nullptr;
    lv_obj_t* set_imu_lbl_ = nullptr;
    lv_obj_t* set_bright_lbl_ = nullptr;
    lv_obj_t* set_vol_lbl_ = nullptr;
    lv_obj_t* set_sleep_mode_lbl_ = nullptr;
    lv_obj_t* set_dim_lbl_ = nullptr;
    lv_obj_t* set_off_lbl_ = nullptr;
    lv_obj_t* batt_stat_lbl_ = nullptr;
    lv_obj_t* batt_meta_lbl_ = nullptr;
    lv_obj_t* batt_bars_[kBattBars] = {nullptr};
    bool sleep_enabled_ = true;
    int sleep_dim_sec_ = 60;  // NVS wifi/sleep_dim_sec (0 = off, default 60 sec)
    int sleep_off_min_ = 5;   // NVS wifi/sleep_off_min (0 = off, default 5 min)
    std::vector<BattSample> batt_hist_;
    int batt_sample_sec_ = 0;
    int batt_dischg_start_pct_ = -1;
    int64_t batt_dischg_start_sec_ = 0;

    // ===== On-Board Wi-Fi Scanner, Touch Keypad & OTA URL Manager =====
    struct WifiScanItem {
        std::string ssid;
        int rssi = -100;
        bool secured = true;
    };
    struct WifiConnectReq {
        CustomLcdDisplay* self;
        std::string ssid;
        std::string password;
    };
    static constexpr int kWifiPageSize = 4;
    static constexpr int kKbKeyCount = 38;
    int wifi_subview_ = 0;  // 0: AP List, 1: Touch Keypad, 2: OTA Editor
    int wifi_list_page_ = 0;
    std::vector<WifiScanItem> wifi_scan_results_;
    std::atomic<bool> wifi_scanning_{false};
    std::atomic<bool> wifi_connecting_{false};

    lv_obj_t* wifi_list_box_ = nullptr;
    lv_obj_t* wifi_status_lbl_ = nullptr;
    lv_obj_t* wifi_row_btns_[kWifiPageSize] = {nullptr};
    lv_obj_t* wifi_row_lbls_[kWifiPageSize] = {nullptr};
    lv_obj_t* wifi_page_lbl_ = nullptr;

    lv_obj_t* wifi_kb_box_ = nullptr;
    lv_obj_t* kb_title_lbl_ = nullptr;
    lv_obj_t* kb_preview_lbl_ = nullptr;
    lv_obj_t* kb_mode_lbl_ = nullptr;
    lv_obj_t* kb_submit_lbl_ = nullptr;
    lv_obj_t* kb_key_lbls_[kKbKeyCount] = {nullptr};
    int kb_mode_ = 0;  // 0: abc, 1: ABC, 2: !@#
    bool kb_for_ota_ = false;
    std::string kb_target_ssid_;
    std::string kb_text_;

    lv_obj_t* wifi_ota_box_ = nullptr;
    lv_obj_t* ota_cur_lbl_ = nullptr;
    std::string ota_draft_url_;

    // ===== Native 0ms LVGL Coupang App (15 Pre-Cached 140x140 Thumbs + Interactive Cart) =====
    static constexpr int kCpThumbW = 140;
    static constexpr int kCpThumbH = 140;
    static constexpr size_t kCpThumbBytes = kCpThumbW * kCpThumbH * 2;
    static constexpr int kCpMaxThumbs = 15;
    static constexpr int kCpCartPerPage = 2;
    static constexpr int kCpQrSize = 216;
    static constexpr size_t kCpQrBytes = kCpQrSize * kCpQrSize * 2;
    struct CpQrReq {
        CustomLcdDisplay* self;
        int idx;
        bool send_tg;
    };
    struct CpProduct {
        std::string name;
        std::string price;
        std::string sub;
        bool rocket = false;
    };
    struct CpCartItem {
        std::string name;
        std::string price;
        int qty = 1;
        bool checked = false;
    };
    struct CpFetchReq {
        CustomLcdDisplay* self;
        std::string url;
        bool load_thumbs = true;
        bool preserve_cart_page = false;
    };
    struct CpAddReq {
        CustomLcdDisplay* self;
        int idx;
        int qty;
    };

    lv_obj_t* cp_browse_box_ = nullptr;
    lv_obj_t* cp_hdr_lbl_ = nullptr;
    lv_obj_t* cp_thumb_card_ = nullptr;
    lv_obj_t* cp_thumb_img_ = nullptr;
    lv_obj_t* cp_name_lbl_ = nullptr;
    lv_obj_t* cp_price_lbl_ = nullptr;
    lv_obj_t* cp_sub_lbl_ = nullptr;
    lv_obj_t* cp_q_dn_btn_ = nullptr;
    lv_obj_t* cp_q_up_btn_ = nullptr;
    lv_obj_t* cp_qty_lbl_ = nullptr;
    lv_obj_t* cp_cart_btn_ = nullptr;
    lv_obj_t* cp_add_btn_ = nullptr;
    lv_obj_t* cp_phone_btn_ = nullptr;
    lv_obj_t* cp_naver_phone_btn_ = nullptr;
    lv_obj_t* cp_toast_lbl_ = nullptr;
    std::string cp_source_ = "coupang";

    lv_obj_t* cp_qr_box_ = nullptr;
    lv_obj_t* cp_qr_hdr_lbl_ = nullptr;
    lv_obj_t* cp_qr_img_ = nullptr;
    lv_obj_t* cp_qr_name_lbl_ = nullptr;
    uint8_t* cp_qr_buf_ = nullptr;
    lv_image_dsc_t cp_qr_dsc_ = {};
    bool cp_in_qr_ = false;
    bool cp_qr_ready_ = false;
    std::string cp_qr_status_;
    std::string cp_qr_title_;

    lv_obj_t* cp_cart_box_ = nullptr;
    lv_obj_t* cp_cart_hdr_lbl_ = nullptr;
    lv_obj_t* cp_cart_sub_lbl_ = nullptr;
    lv_obj_t* cp_cart_row_boxes_[kCpCartPerPage] = {nullptr};
    lv_obj_t* cp_cart_row_chk_[kCpCartPerPage] = {nullptr};
    lv_obj_t* cp_cart_row_chk_lbl_[kCpCartPerPage] = {nullptr};
    lv_obj_t* cp_cart_row_name_[kCpCartPerPage] = {nullptr};
    lv_obj_t* cp_cart_row_meta_[kCpCartPerPage] = {nullptr};
    lv_obj_t* cp_cart_row_del_[kCpCartPerPage] = {nullptr};
    lv_obj_t* cp_cart_row_del_lbl_[kCpCartPerPage] = {nullptr};

    uint8_t* cp_thumb_buf_[kCpMaxThumbs] = {nullptr};
    uint8_t* cp_thumb_tmp_ = nullptr;
    lv_image_dsc_t cp_thumb_dsc_[kCpMaxThumbs] = {};
    bool cp_thumb_ready_[kCpMaxThumbs] = {false};

    std::vector<CpProduct> cp_items_;
    std::vector<CpCartItem> cp_cart_items_;
    std::string cp_cart_total_ = "0원";
    int cp_cart_checked_cnt_ = 0;
    std::string cp_toast_msg_;
    int cp_slot_ = 0;
    int cp_qty_ = 1;
    int cp_cart_page_ = 0;
    int cp_del_confirm_idx_ = -1;
    bool cp_in_cart_ = false;
    std::atomic<bool> cp_busy_{false};

    // Timers
    lv_timer_t* sec_timer_ = nullptr;
    lv_timer_t* anim_timer_ = nullptr;

    // ===== Optional PC Image Card Overlay (Coupang thumbnails) =====
    static constexpr int kCardW = 466;
    static constexpr int kCardH = 466;
    static constexpr size_t kCardBytes = kCardW * kCardH * 2;
    lv_obj_t* card_panel_ = nullptr;
    lv_obj_t* card_img_ = nullptr;
    lv_image_dsc_t card_img_dsc_ = {};
    uint8_t* card_buf_ = nullptr;
    uint8_t* card_tmp_buf_ = nullptr;
    std::string current_card_name_;
    std::atomic<bool> card_fetching_{false};

    struct CardReq {
        CustomLcdDisplay* self;
        std::string card_name;
        std::string url;
    };

    static void PlaySfxAsync(std::string_view sfx) {
        if (sfx.empty()) return;
        Application::GetInstance().Schedule([sfx]() {
            Application::GetInstance().PlaySound(sfx);
        });
    }

    static void MakeFullscreenPanel(lv_obj_t* obj, uint32_t bg_hex = 0x000000) {
        lv_obj_set_size(obj, LV_HOR_RES, LV_VER_RES);
        lv_obj_set_style_radius(obj, 0, 0);
        lv_obj_set_style_border_width(obj, 0, 0);
        lv_obj_set_style_pad_all(obj, 0, 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(bg_hex), 0);
        lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
        lv_obj_set_scrollbar_mode(obj, LV_SCROLLBAR_MODE_OFF);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(obj, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(obj, LV_ALIGN_CENTER, 0, 0);
    }

    static lv_obj_t* CreatePillBtn(lv_obj_t* parent, const char* text, int w, int h,
                                   uint32_t bg_hex, uint32_t border_hex,
                                   lv_event_cb_t cb, void* user_data, lv_obj_t** out_lbl = nullptr) {
        lv_obj_t* btn = lv_button_create(parent);
        lv_obj_set_size(btn, w, h);
        lv_obj_set_style_radius(btn, h / 2, 0);
        lv_obj_set_style_bg_color(btn, lv_color_hex(bg_hex), 0);
        lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(btn, border_hex ? 2 : 0, 0);
        lv_obj_set_style_border_color(btn, lv_color_hex(border_hex), 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_t* lbl = lv_label_create(btn);
        lv_label_set_text(lbl, text);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(lbl);
        if (cb != nullptr) {
            lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
        }
        if (out_lbl != nullptr) *out_lbl = lbl;
        return btn;
    }

    static lv_obj_t* CreateRoundToggle(lv_obj_t* parent, const char* text, int diameter,
                                       uint32_t bg_hex, uint32_t border_hex,
                                       lv_event_cb_t cb, void* user_data, lv_obj_t** out_lbl = nullptr) {
        lv_obj_t* btn = lv_button_create(parent);
        lv_obj_set_size(btn, diameter, diameter);
        lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(btn, lv_color_hex(bg_hex), 0);
        lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(btn, 2, 0);
        lv_obj_set_style_border_color(btn, lv_color_hex(border_hex), 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_t* lbl = lv_label_create(btn);
        lv_label_set_text(lbl, text);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(lbl);
        if (cb != nullptr) {
            lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
        }
        if (out_lbl != nullptr) *out_lbl = lbl;
        return btn;
    }

    // ===== PC Card Overlay Helpers (Coupang) =====
    static bool FetchCardBinary(const std::string& url, uint8_t* dst, size_t expected_size) {
        if (dst == nullptr) return false;
        esp_http_client_config_t cfg = {};
        cfg.url = url.c_str();
        cfg.timeout_ms = 6000;
        cfg.buffer_size = 4096;

        esp_http_client_handle_t client = esp_http_client_init(&cfg);
        if (client == nullptr) return false;

        size_t total = 0;
        if (esp_http_client_open(client, 0) == ESP_OK) {
            esp_http_client_fetch_headers(client);
            if (esp_http_client_get_status_code(client) == 200) {
                while (total < expected_size) {
                    int n = esp_http_client_read(client, reinterpret_cast<char*>(dst + total), expected_size - total);
                    if (n <= 0) break;
                    total += static_cast<size_t>(n);
                }
            }
            esp_http_client_close(client);
        }
        esp_http_client_cleanup(client);
        return total == expected_size;
    }

    static void FetchCardTask(void* arg) {
        auto* req = static_cast<CardReq*>(arg);
        auto* self = req->self;
        std::string card_name = req->card_name;
        bool ok = FetchCardBinary(req->url, self->card_tmp_buf_, kCardBytes);
        delete req;
        self->card_fetching_.store(false);

        if (ok) {
            Application::GetInstance().Schedule([self, card_name]() {
                DisplayLockGuard lock(self);
                if (self->card_buf_ && self->card_tmp_buf_ && self->card_panel_ && self->card_img_) {
                    memcpy(self->card_buf_, self->card_tmp_buf_, kCardBytes);
                    self->current_card_name_ = card_name;
                    lv_image_set_src(self->card_img_, &self->card_img_dsc_);
                    lv_obj_invalidate(self->card_img_);
                    lv_obj_remove_flag(self->card_panel_, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_move_foreground(self->card_panel_);
                }
            });
        }
        vTaskDelete(nullptr);
    }

    void RequestCardUrl(const std::string& card_name, const std::string& url) {
        if (card_buf_ == nullptr || card_tmp_buf_ == nullptr) return;
        bool expected = false;
        if (card_fetching_.compare_exchange_strong(expected, true)) {
            auto* req = new CardReq{this, card_name, url};
            if (xTaskCreate(FetchCardTask, "card_fetch", 6144, req, 2, nullptr) != pdPASS) {
                delete req;
                card_fetching_.store(false);
            }
        }
    }

    bool IsCardOpen() const {
        return card_panel_ != nullptr && !lv_obj_has_flag(card_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    void HideCard() {
        if (card_panel_ != nullptr) {
            lv_obj_add_flag(card_panel_, LV_OBJ_FLAG_HIDDEN);
        }
        current_card_name_.clear();
    }

    void ShowCardByName(const std::string& name) {
        std::string url = std::string(CARD_SERVER_BASE) + "/api/card?name=" + name;
        RequestCardUrl(name, url);
    }

    static void CardClickCb(lv_event_t* e) {
        auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
        if (self == nullptr || self->current_card_name_.empty()) return;
        if (esp_timer_get_time() - self->last_gesture_us_ < 300000) return;
        lv_indev_t* indev = lv_indev_active();
        if (indev == nullptr) return;
        lv_point_t pt;
        lv_indev_get_point(indev, &pt);
        char url[192];
        snprintf(url, sizeof(url), "%s/api/touch?name=%s&x=%d&y=%d",
                 CARD_SERVER_BASE, self->current_card_name_.c_str(),
                 static_cast<int>(pt.x), static_cast<int>(pt.y));
        self->RequestCardUrl(self->current_card_name_, url);
    }

    void SetupCardOverlay(lv_obj_t* screen) {
        card_buf_ = static_cast<uint8_t*>(heap_caps_malloc(kCardBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        card_tmp_buf_ = static_cast<uint8_t*>(heap_caps_malloc(kCardBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (card_buf_ == nullptr || card_tmp_buf_ == nullptr) return;
        memset(card_buf_, 0, kCardBytes);

        card_img_dsc_.header.magic = LV_IMAGE_HEADER_MAGIC;
        card_img_dsc_.header.cf = LV_COLOR_FORMAT_RGB565;
        card_img_dsc_.header.flags = 0;
        card_img_dsc_.header.w = kCardW;
        card_img_dsc_.header.h = kCardH;
        card_img_dsc_.header.stride = kCardW * 2;
        card_img_dsc_.data_size = kCardBytes;
        card_img_dsc_.data = card_buf_;

        card_panel_ = lv_obj_create(screen);
        lv_obj_remove_style_all(card_panel_);
        lv_obj_set_size(card_panel_, kCardW, kCardH);
        lv_obj_align(card_panel_, LV_ALIGN_CENTER, 0, 0);
        lv_obj_add_flag(card_panel_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(card_panel_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_add_flag(card_panel_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_event_cb(card_panel_, CardClickCb, LV_EVENT_SHORT_CLICKED, this);

        card_img_ = lv_image_create(card_panel_);
        lv_obj_set_size(card_img_, kCardW, kCardH);
        lv_obj_align(card_img_, LV_ALIGN_CENTER, 0, 0);
        lv_obj_remove_flag(card_img_, LV_OBJ_FLAG_CLICKABLE);
        lv_image_set_src(card_img_, &card_img_dsc_);
    }

    // ===== Dynamic Speech Bubble Style (Expands for Long Text so Nothing Clips!) =====
    static int CountUtf8Chars(const char* s) {
        if (s == nullptr) return 0;
        int cnt = 0;
        while (*s) {
            if ((static_cast<unsigned char>(*s) & 0xC0) != 0x80) cnt++;
            s++;
        }
        return cnt;
    }

    void ApplyBubbleStyle(int char_count = 0) {
        if (bottom_bar_ != nullptr) {
            bool is_long = (char_count > 36);
            bool is_medium = (char_count > 18);
            int box_w = is_long ? 396 : (is_medium ? 366 : 336);
            int max_h = is_long ? 336 : (is_medium ? 220 : 148);
            int pad_v = is_long ? 14 : 12;
            int pad_h = is_long ? 18 : 16;

            lv_obj_set_width(bottom_bar_, box_w);
            lv_obj_set_height(bottom_bar_, LV_SIZE_CONTENT);
            lv_obj_set_style_max_height(bottom_bar_, max_h, 0);
            lv_obj_set_style_radius(bottom_bar_, 22, 0);
            lv_obj_set_style_bg_color(bottom_bar_, lv_color_hex(0x141824), 0);
            lv_obj_set_style_bg_opa(bottom_bar_, is_long ? LV_OPA_90 : LV_OPA_90, 0);
            lv_obj_set_style_border_width(bottom_bar_, 2, 0);
            lv_obj_set_style_border_color(bottom_bar_, lv_color_hex(is_long ? 0x5CE1FF : 0x6E6E73), 0);
            lv_obj_set_style_pad_top(bottom_bar_, pad_v, 0);
            lv_obj_set_style_pad_bottom(bottom_bar_, pad_v, 0);
            lv_obj_set_style_pad_left(bottom_bar_, pad_h, 0);
            lv_obj_set_style_pad_right(bottom_bar_, pad_h, 0);
            lv_obj_set_scrollbar_mode(bottom_bar_, LV_SCROLLBAR_MODE_OFF);
            if (is_long) {
                lv_obj_align(bottom_bar_, LV_ALIGN_CENTER, 0, 12);
            } else {
                lv_obj_align(bottom_bar_, LV_ALIGN_BOTTOM_MID, 0, -46);
            }
        }
        if (chat_message_label_ != nullptr) {
            bool is_long = (char_count > 36);
            bool is_medium = (char_count > 18);
            int lbl_w = is_long ? 356 : (is_medium ? 330 : 300);
            lv_obj_set_width(chat_message_label_, lbl_w);
            lv_label_set_long_mode(chat_message_label_, LV_LABEL_LONG_WRAP);
            lv_obj_set_style_text_align(chat_message_label_, LV_TEXT_ALIGN_CENTER, 0);
            lv_obj_set_style_text_color(chat_message_label_, lv_color_hex(0xFFFFFF), 0);
            lv_obj_set_style_text_line_space(chat_message_label_, 4, 0);
            lv_obj_align(chat_message_label_, LV_ALIGN_TOP_MID, 0, 0);
        }
    }

    // ===== Lightweight JSON Fetch for Native Weather & Schedule =====
    struct InfoSnapshot {
        std::string weather;
        std::string schedule;
        std::string city;
        std::string temp;
        std::string desc;
        std::string tmin;
        std::string tmax;
        std::string humidity;
        std::string time_str;
        std::vector<WeatherDay> weekly;
        std::vector<MemoItem> memos;
        int stock_count = 0;
        int stock_up = 0;
        int stock_kr_count = 0;
        int stock_kr_up = 0;
        int stock_us_count = 0;
        int stock_us_up = 0;
        std::string stock_total;
        std::string stock_diff;
        std::string stock_pct;
        std::string stock_kr_total;
        std::string stock_kr_pct;
        std::string stock_us_total;
        std::string stock_us_pct;
        std::string stock_time;
        std::string stock_times;
        bool ok = false;
    };

    static InfoSnapshot FetchInfoSync(bool force = false) {
        InfoSnapshot out;
        std::string url = INFO_SERVER_URL;
        if (force) url += "?force=1";
        std::string resp;
        esp_http_client_config_t cfg = {};
        cfg.url = url.c_str();
        cfg.timeout_ms = 4500;

        esp_http_client_handle_t client = esp_http_client_init(&cfg);
        if (client != nullptr) {
            if (esp_http_client_open(client, 0) == ESP_OK) {
                esp_http_client_fetch_headers(client);
                char buf[512];
                int n = 0;
                while ((n = esp_http_client_read(client, buf, sizeof(buf) - 1)) > 0 && resp.size() < 12288) {
                    buf[n] = '\0';
                    resp.append(buf, n);
                }
                esp_http_client_close(client);
            }
            esp_http_client_cleanup(client);
        }
        if (resp.empty()) return out;

        cJSON* root = cJSON_Parse(resp.c_str());
        if (root == nullptr) return out;

        auto get_str = [&](const char* key) -> std::string {
            cJSON* it = cJSON_GetObjectItem(root, key);
            return (cJSON_IsString(it) && it->valuestring) ? std::string(it->valuestring) : std::string();
        };
        out.weather = get_str("weather");
        out.schedule = get_str("schedule");
        out.city = get_str("city");
        out.temp = get_str("temp");
        out.desc = get_str("desc");
        out.tmin = get_str("tmin");
        out.tmax = get_str("tmax");
        out.humidity = get_str("humidity");
        out.time_str = get_str("time_str");
        cJSON* warr = cJSON_GetObjectItem(root, "weekly");
        if (cJSON_IsArray(warr)) {
            int wn = cJSON_GetArraySize(warr);
            for (int i = 0; i < wn && i < 7; ++i) {
                cJSON* item = cJSON_GetArrayItem(warr, i);
                if (!cJSON_IsObject(item)) continue;
                WeatherDay wd;
                cJSON* jlbl = cJSON_GetObjectItem(item, "label");
                cJSON* jday = cJSON_GetObjectItem(item, "day");
                cJSON* jdesc = cJSON_GetObjectItem(item, "desc");
                cJSON* jmin = cJSON_GetObjectItem(item, "tmin");
                cJSON* jmax = cJSON_GetObjectItem(item, "tmax");
                cJSON* jpop = cJSON_GetObjectItem(item, "pop");
                if (cJSON_IsString(jlbl) && jlbl->valuestring) wd.label = jlbl->valuestring;
                else if (cJSON_IsString(jday) && jday->valuestring) wd.label = jday->valuestring;
                if (cJSON_IsString(jdesc) && jdesc->valuestring) wd.desc = jdesc->valuestring;
                if (cJSON_IsNumber(jmin)) wd.tmin = jmin->valueint;
                if (cJSON_IsNumber(jmax)) wd.tmax = jmax->valueint;
                if (cJSON_IsNumber(jpop)) wd.pop = jpop->valueint;
                out.weekly.push_back(std::move(wd));
            }
        }
        cJSON* marr = cJSON_GetObjectItem(root, "memos");
        if (cJSON_IsArray(marr)) {
            int mn = cJSON_GetArraySize(marr);
            for (int i = 0; i < mn && i < 12; ++i) {
                cJSON* item = cJSON_GetArrayItem(marr, i);
                if (!cJSON_IsObject(item)) continue;
                MemoItem mi;
                cJSON* jid = cJSON_GetObjectItem(item, "id");
                cJSON* jtxt = cJSON_GetObjectItem(item, "text");
                cJSON* jwh = cJSON_GetObjectItem(item, "when");
                if (cJSON_IsString(jid) && jid->valuestring) mi.id = jid->valuestring;
                if (cJSON_IsString(jtxt) && jtxt->valuestring) mi.text = jtxt->valuestring;
                if (cJSON_IsString(jwh) && jwh->valuestring) mi.when = jwh->valuestring;
                if (!mi.text.empty()) out.memos.push_back(std::move(mi));
            }
        }
        cJSON* pf = cJSON_GetObjectItem(root, "portfolio");
        if (cJSON_IsObject(pf)) {
            auto gi = [&](const char* k) -> int {
                cJSON* v = cJSON_GetObjectItem(pf, k);
                return cJSON_IsNumber(v) ? v->valueint : 0;
            };
            auto gs = [&](const char* k) -> std::string {
                cJSON* v = cJSON_GetObjectItem(pf, k);
                return (cJSON_IsString(v) && v->valuestring) ? std::string(v->valuestring) : std::string();
            };
            out.stock_count = gi("count");
            out.stock_up = gi("up");
            out.stock_kr_count = gi("kr_count");
            out.stock_kr_up = gi("kr_up");
            out.stock_us_count = gi("us_count");
            out.stock_us_up = gi("us_up");
            out.stock_total = gs("total");
            out.stock_diff = gs("diff");
            out.stock_pct = gs("pct");
            out.stock_kr_total = gs("kr_total");
            out.stock_kr_pct = gs("kr_pct");
            out.stock_us_total = gs("us_total");
            out.stock_us_pct = gs("us_pct");
            out.stock_time = gs("time");
            out.stock_times = gs("times");
        }
        out.ok = !out.weather.empty() || !out.schedule.empty();
        cJSON_Delete(root);
        return out;
    }

    void ApplyInfoSnapshot(const InfoSnapshot& s) {
        if (s.ok) {
            if (!s.weather.empty()) weather_text_ = s.weather;
            if (!s.schedule.empty()) schedule_text_ = s.schedule;
            if (!s.city.empty()) weather_city_ = s.city;
            if (!s.temp.empty()) weather_temp_ = s.temp;
            if (!s.desc.empty()) weather_desc_ = s.desc;
            if (!s.tmin.empty()) weather_tmin_ = s.tmin;
            if (!s.tmax.empty()) weather_tmax_ = s.tmax;
            if (!s.humidity.empty()) weather_hum_ = s.humidity;
            if (!s.time_str.empty()) weather_updated_ = s.time_str;
            if (!s.weekly.empty()) weather_weekly_ = s.weekly;
            memos_ = s.memos;
            memo_del_confirm_idx_ = -1;
            stock_count_ = s.stock_count;
            stock_up_ = s.stock_up;
            stock_kr_count_ = s.stock_kr_count;
            stock_kr_up_ = s.stock_kr_up;
            stock_us_count_ = s.stock_us_count;
            stock_us_up_ = s.stock_us_up;
            if (!s.stock_total.empty()) stock_total_ = s.stock_total;
            if (!s.stock_diff.empty()) stock_diff_ = s.stock_diff;
            if (!s.stock_pct.empty()) stock_pct_ = s.stock_pct;
            if (!s.stock_kr_total.empty()) stock_kr_total_ = s.stock_kr_total;
            if (!s.stock_kr_pct.empty()) stock_kr_pct_ = s.stock_kr_pct;
            if (!s.stock_us_total.empty()) stock_us_total_ = s.stock_us_total;
            if (!s.stock_us_pct.empty()) stock_us_pct_ = s.stock_us_pct;
            if (!s.stock_time.empty()) stock_time_ = s.stock_time;
            if (!s.stock_times.empty()) stock_times_ = s.stock_times;
        } else {
            if (weather_text_ == "날씨 불러오는 중...") {
                weather_desc_ = "PC 연결 확인";
                weather_text_ = "PC 정보 서버에\n연결할 수 없습니다\n(포트 8004 확인)";
            }
            if (schedule_text_ == "일정 불러오는 중...") {
                schedule_text_ = "PC 정보 서버에\n연결할 수 없습니다";
            }
        }
        UpdateWeatherUI();
        UpdateScheduleUI();
        UpdateStockUI();
        UpdateClockUI();
    }

    static void FetchInfoTask(void* arg) {
        auto* self = static_cast<CustomLcdDisplay*>(arg);
        bool force = self->fetch_force_.exchange(false);
        InfoSnapshot snap = FetchInfoSync(force);
        self->fetching_.store(false);
        Application::GetInstance().Schedule([self, snap]() {
            DisplayLockGuard lock(self);
            self->ApplyInfoSnapshot(snap);
        });
        vTaskDelete(nullptr);
    }

    void RequestInfoRefresh(bool force = false) {
        if (force) fetch_force_.store(true);
        bool expected = false;
        if (fetching_.compare_exchange_strong(expected, true)) {
            if (xTaskCreate(FetchInfoTask, "info_fetch", 4096, this, 2, nullptr) != pdPASS) {
                fetching_.store(false);
            }
        }
    }

    static void MemoDeleteTask(void* arg) {
        auto* req = static_cast<MemoDelReq*>(arg);
        auto* self = req->self;
        std::string mid = req->memo_id;
        delete req;

        std::string url = std::string(CARD_SERVER_BASE) + "/api/memo/delete?id=" + mid;
        std::string body = HttpGetString(url, 6000);
        std::vector<MemoItem> updated;
        bool ok = false;
        if (!body.empty()) {
            cJSON* root = cJSON_Parse(body.c_str());
            if (root) {
                ok = cJSON_IsTrue(cJSON_GetObjectItem(root, "ok"));
                cJSON* marr = cJSON_GetObjectItem(root, "memos");
                if (cJSON_IsArray(marr)) {
                    int mn = cJSON_GetArraySize(marr);
                    for (int i = 0; i < mn && i < 12; ++i) {
                        cJSON* item = cJSON_GetArrayItem(marr, i);
                        if (!cJSON_IsObject(item)) continue;
                        MemoItem mi;
                        cJSON* jid = cJSON_GetObjectItem(item, "id");
                        cJSON* jtxt = cJSON_GetObjectItem(item, "text");
                        cJSON* jwh = cJSON_GetObjectItem(item, "when");
                        if (cJSON_IsString(jid) && jid->valuestring) mi.id = jid->valuestring;
                        if (cJSON_IsString(jtxt) && jtxt->valuestring) mi.text = jtxt->valuestring;
                        if (cJSON_IsString(jwh) && jwh->valuestring) mi.when = jwh->valuestring;
                        if (!mi.text.empty()) updated.push_back(std::move(mi));
                    }
                }
                cJSON_Delete(root);
            }
        }
        Application::GetInstance().Schedule([self, ok, updated]() {
            DisplayLockGuard lock(self);
            if (ok) self->memos_ = updated;
            self->memo_del_confirm_idx_ = -1;
            self->UpdateScheduleUI();
        });
        vTaskDelete(nullptr);
    }

    void RequestMemoDelete(const std::string& memo_id) {
        if (memo_id.empty()) return;
        auto* req = new MemoDelReq{this, memo_id};
        if (xTaskCreate(MemoDeleteTask, "memo_del", 4096, req, 2, nullptr) != pdPASS) {
            delete req;
        }
    }

    // ===== Native 0ms Coupang / Naver Shopping App Helpers =====
    static std::string HttpGetString(const std::string& url, int timeout_ms = 6000) {
        std::string resp;
        esp_http_client_config_t cfg = {};
        cfg.url = url.c_str();
        cfg.timeout_ms = timeout_ms;
        esp_http_client_handle_t client = esp_http_client_init(&cfg);
        if (!client) return resp;
        if (esp_http_client_open(client, 0) == ESP_OK) {
            esp_http_client_fetch_headers(client);
            if (esp_http_client_get_status_code(client) == 200) {
                char buf[512];
                int n = 0;
                while ((n = esp_http_client_read(client, buf, sizeof(buf) - 1)) > 0 && resp.size() < 16384) {
                    buf[n] = '\0';
                    resp.append(buf, n);
                }
            }
            esp_http_client_close(client);
        }
        esp_http_client_cleanup(client);
        return resp;
    }

    void UpdateCoupangUI() {
        if (!cp_browse_box_ || !cp_cart_box_) return;
        if (cp_in_qr_ && cp_qr_box_) {
            lv_obj_add_flag(cp_browse_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(cp_cart_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(cp_qr_box_, LV_OBJ_FLAG_HIDDEN);
            if (cp_qr_hdr_lbl_) {
                lv_label_set_text(cp_qr_hdr_lbl_, cp_qr_status_.empty() ? "폰으로 전송 · QR" : cp_qr_status_.c_str());
                bool sent = (cp_qr_status_.find("완료") != std::string::npos);
                lv_obj_set_style_text_color(cp_qr_hdr_lbl_, lv_color_hex(sent ? 0x4ADE80 : 0x38BDF8), 0);
            }
            if (cp_qr_name_lbl_) {
                lv_label_set_text(cp_qr_name_lbl_, cp_qr_title_.c_str());
            }
            if (cp_qr_img_) {
                if (cp_qr_ready_ && cp_qr_buf_) {
                    lv_image_set_src(cp_qr_img_, &cp_qr_dsc_);
                    lv_obj_remove_flag(cp_qr_img_, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_invalidate(cp_qr_img_);
                } else {
                    lv_obj_add_flag(cp_qr_img_, LV_OBJ_FLAG_HIDDEN);
                }
            }
            return;
        }
        if (cp_qr_box_) lv_obj_add_flag(cp_qr_box_, LV_OBJ_FLAG_HIDDEN);
        if (cp_in_cart_) {
            lv_obj_add_flag(cp_browse_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(cp_cart_box_, LV_OBJ_FLAG_HIDDEN);

            int total = static_cast<int>(cp_cart_items_.size());
            int pages = std::max(1, (total + kCpCartPerPage - 1) / kCpCartPerPage);
            if (cp_cart_page_ >= pages) cp_cart_page_ = pages - 1;
            if (cp_cart_page_ < 0) cp_cart_page_ = 0;

            if (cp_cart_hdr_lbl_) {
                lv_label_set_text_fmt(cp_cart_hdr_lbl_, "선택 %d / %d", cp_cart_checked_cnt_, total);
            }
            if (cp_cart_sub_lbl_) {
                if (cp_busy_.load()) {
                    lv_label_set_text(cp_cart_sub_lbl_,
                                      cp_toast_msg_.empty() ? "불러오는 중..." : cp_toast_msg_.c_str());
                } else {
                    const char* tot_s = cp_cart_total_.empty() ? "0원" : cp_cart_total_.c_str();
                    lv_label_set_text_fmt(cp_cart_sub_lbl_, "%s  (%d/%d)", tot_s, cp_cart_page_ + 1, pages);
                }
            }
            for (int i = 0; i < kCpCartPerPage; ++i) {
                int idx = cp_cart_page_ * kCpCartPerPage + i;
                if (!cp_cart_row_boxes_[i]) continue;
                if (idx < total) {
                    const auto& ci = cp_cart_items_[idx];
                    lv_obj_set_style_border_color(cp_cart_row_boxes_[i],
                                                  lv_color_hex(ci.checked ? 0x22C55E : 0x334155), 0);
                    lv_obj_set_style_bg_color(cp_cart_row_boxes_[i],
                                              lv_color_hex(ci.checked ? 0x07241A : 0x0F172A), 0);
                    if (cp_cart_row_chk_[i]) {
                        lv_obj_remove_flag(cp_cart_row_chk_[i], LV_OBJ_FLAG_HIDDEN);
                        lv_obj_set_style_bg_color(cp_cart_row_chk_[i],
                                                  lv_color_hex(ci.checked ? 0x16A34A : 0x1E293B), 0);
                        lv_obj_set_style_border_color(cp_cart_row_chk_[i],
                                                      lv_color_hex(ci.checked ? 0x4ADE80 : 0x64748B), 0);
                    }
                    if (cp_cart_row_chk_lbl_[i]) {
                        lv_label_set_text(cp_cart_row_chk_lbl_[i], ci.checked ? "V" : "");
                    }
                    if (cp_cart_row_name_[i]) lv_label_set_text(cp_cart_row_name_[i], ci.name.c_str());
                    if (cp_cart_row_meta_[i]) {
                        lv_label_set_text_fmt(cp_cart_row_meta_[i], "%d개 · %s", ci.qty, ci.price.c_str());
                    }
                    if (cp_cart_row_del_[i] && cp_cart_row_del_lbl_[i]) {
                        lv_obj_remove_flag(cp_cart_row_del_[i], LV_OBJ_FLAG_HIDDEN);
                        bool confirm = (cp_del_confirm_idx_ == idx);
                        lv_label_set_text(cp_cart_row_del_lbl_[i], confirm ? "확인?" : "삭제");
                        lv_obj_set_style_bg_color(cp_cart_row_del_[i],
                                                  lv_color_hex(confirm ? 0xDC2626 : 0x45121B), 0);
                        lv_obj_set_style_border_color(cp_cart_row_del_[i],
                                                      lv_color_hex(confirm ? 0xFCA5A5 : 0xF87171), 0);
                    }
                    lv_obj_remove_flag(cp_cart_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
                } else if (i == 0 && total == 0) {
                    lv_obj_set_style_border_color(cp_cart_row_boxes_[i], lv_color_hex(0x334155), 0);
                    lv_obj_set_style_bg_color(cp_cart_row_boxes_[i], lv_color_hex(0x0F172A), 0);
                    if (cp_cart_row_chk_[i]) lv_obj_add_flag(cp_cart_row_chk_[i], LV_OBJ_FLAG_HIDDEN);
                    if (cp_cart_row_del_[i]) lv_obj_add_flag(cp_cart_row_del_[i], LV_OBJ_FLAG_HIDDEN);
                    if (cp_cart_row_name_[i]) {
                        lv_label_set_text(cp_cart_row_name_[i],
                                          cp_busy_.load() ? "불러오는 중..." : "장바구니가 비어 있어요");
                    }
                    if (cp_cart_row_meta_[i]) lv_label_set_text(cp_cart_row_meta_[i], "");
                    lv_obj_remove_flag(cp_cart_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
                } else {
                    lv_obj_add_flag(cp_cart_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
                }
            }
            return;
        }

        // Browse view (continuous 1..15 items, 0ms swipe! Supports both COUPANG and NAVER)
        lv_obj_add_flag(cp_cart_box_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(cp_browse_box_, LV_OBJ_FLAG_HIDDEN);

        bool is_naver = (cp_source_ == "naver");
        auto set_vis = [](lv_obj_t* o, bool show) {
            if (!o) return;
            if (show) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        };
        set_vis(cp_q_dn_btn_, !is_naver);
        set_vis(cp_q_up_btn_, !is_naver);
        set_vis(cp_qty_lbl_, !is_naver);
        set_vis(cp_cart_btn_, !is_naver);
        set_vis(cp_add_btn_, !is_naver);
        set_vis(cp_phone_btn_, !is_naver);
        set_vis(cp_sub_lbl_, is_naver);
        set_vis(cp_naver_phone_btn_, is_naver);

        int cnt = static_cast<int>(cp_items_.size());
        if (cnt == 0) {
            if (cp_hdr_lbl_) {
                lv_label_set_text(cp_hdr_lbl_, is_naver ? "NAVER" : "COUPANG");
                lv_obj_set_style_text_color(cp_hdr_lbl_, lv_color_hex(is_naver ? 0x03C75A : 0x94A3B8), 0);
            }
            if (cp_name_lbl_) {
                lv_label_set_text(cp_name_lbl_,
                                  cp_busy_.load() ? "상품 불러오는 중..." : "\"쿠팡/네이버에서 검색해줘\"\n라고 말해봐!");
            }
            if (cp_price_lbl_) lv_label_set_text(cp_price_lbl_, "");
            if (cp_sub_lbl_) lv_label_set_text(cp_sub_lbl_, "");
            if (cp_qty_lbl_) lv_label_set_text(cp_qty_lbl_, "1개");
            if (cp_thumb_img_) lv_obj_add_flag(cp_thumb_img_, LV_OBJ_FLAG_HIDDEN);
            if (cp_toast_lbl_) {
                if (cp_toast_msg_.empty()) lv_obj_add_flag(cp_toast_lbl_, LV_OBJ_FLAG_HIDDEN);
                else {
                    lv_label_set_text(cp_toast_lbl_, cp_toast_msg_.c_str());
                    lv_obj_remove_flag(cp_toast_lbl_, LV_OBJ_FLAG_HIDDEN);
                }
            }
            return;
        }

        if (cp_slot_ < 0) cp_slot_ = 0;
        if (cp_slot_ >= cnt) cp_slot_ = cnt - 1;
        const auto& it = cp_items_[cp_slot_];

        if (cp_hdr_lbl_) {
            lv_label_set_text_fmt(cp_hdr_lbl_, "%s %d / %d", is_naver ? "NAVER" : "COUPANG", cp_slot_ + 1, cnt);
            lv_obj_set_style_text_color(cp_hdr_lbl_, lv_color_hex(is_naver ? 0x03C75A : 0x94A3B8), 0);
        }
        if (cp_thumb_card_) {
            uint32_t brd = is_naver ? 0x03C75A : (it.rocket ? 0x38BDF8 : 0x475569);
            lv_obj_set_style_border_color(cp_thumb_card_, lv_color_hex(brd), 0);
        }
        if (cp_thumb_img_) {
            if (cp_slot_ < kCpMaxThumbs && cp_thumb_ready_[cp_slot_] && cp_thumb_buf_[cp_slot_]) {
                lv_image_set_src(cp_thumb_img_, &cp_thumb_dsc_[cp_slot_]);
                lv_obj_remove_flag(cp_thumb_img_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_invalidate(cp_thumb_img_);
            } else {
                lv_obj_add_flag(cp_thumb_img_, LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (cp_name_lbl_) lv_label_set_text(cp_name_lbl_, it.name.c_str());
        if (cp_price_lbl_) {
            if (!is_naver && it.rocket) lv_label_set_text_fmt(cp_price_lbl_, "%s · 로켓", it.price.c_str());
            else lv_label_set_text(cp_price_lbl_, it.price.c_str());
        }
        if (cp_sub_lbl_ && is_naver) {
            lv_label_set_text(cp_sub_lbl_, it.sub.empty() ? "네이버 쇼핑" : it.sub.c_str());
        }
        if (cp_qty_lbl_) lv_label_set_text_fmt(cp_qty_lbl_, "%d개", cp_qty_);
        if (cp_toast_lbl_) {
            if (cp_toast_msg_.empty()) {
                lv_obj_add_flag(cp_toast_lbl_, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_label_set_text(cp_toast_lbl_, cp_toast_msg_.c_str());
                lv_obj_remove_flag(cp_toast_lbl_, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    static void CoupangFetchTask(void* arg) {
        auto* req = static_cast<CpFetchReq*>(arg);
        auto* self = req->self;
        std::string url = req->url;
        bool load_thumbs = req->load_thumbs;
        bool preserve_page = req->preserve_cart_page;
        delete req;

        std::string body = HttpGetString(url, 15000);
        std::vector<CpProduct> parsed_items;
        std::vector<CpCartItem> parsed_cart;
        std::string cart_total = "0원";
        int cart_checked = 0;
        std::string source = "coupang";
        std::string mode;
        std::string msg;

        if (!body.empty()) {
            cJSON* root = cJSON_Parse(body.c_str());
            if (root) {
                auto gstr = [&](cJSON* obj, const char* k) -> std::string {
                    cJSON* v = cJSON_GetObjectItem(obj, k);
                    return (cJSON_IsString(v) && v->valuestring) ? std::string(v->valuestring) : std::string();
                };
                auto gint = [&](cJSON* obj, const char* k, int def_v = 0) -> int {
                    cJSON* v = cJSON_GetObjectItem(obj, k);
                    return cJSON_IsNumber(v) ? v->valueint : def_v;
                };
                std::string s = gstr(root, "source");
                if (!s.empty()) source = s;
                mode = gstr(root, "mode");
                msg = gstr(root, "message");
                cart_total = gstr(root, "cart_total");
                cart_checked = gint(root, "cart_checked_count", 0);

                cJSON* arr = cJSON_GetObjectItem(root, "items");
                if (cJSON_IsArray(arr)) {
                    int n = cJSON_GetArraySize(arr);
                    for (int i = 0; i < n && i < kCpMaxThumbs; ++i) {
                        cJSON* it = cJSON_GetArrayItem(arr, i);
                        if (!cJSON_IsObject(it)) continue;
                        CpProduct p;
                        p.name = gstr(it, "name");
                        p.price = gstr(it, "price");
                        p.sub = gstr(it, "sub");
                        cJSON* rk = cJSON_GetObjectItem(it, "rocket");
                        p.rocket = cJSON_IsTrue(rk);
                        parsed_items.push_back(std::move(p));
                    }
                }
                cJSON* carr = cJSON_GetObjectItem(root, "cart_items");
                if (cJSON_IsArray(carr)) {
                    int n = cJSON_GetArraySize(carr);
                    for (int i = 0; i < n && i < 20; ++i) {
                        cJSON* ci = cJSON_GetArrayItem(carr, i);
                        if (!cJSON_IsObject(ci)) continue;
                        CpCartItem c;
                        c.name = gstr(ci, "name");
                        c.price = gstr(ci, "price");
                        c.qty = gint(ci, "qty", 1);
                        c.checked = cJSON_IsTrue(cJSON_GetObjectItem(ci, "checked"));
                        parsed_cart.push_back(std::move(c));
                    }
                }
                cJSON_Delete(root);
            }
        }

        bool enter_cart = (mode == "cart") || preserve_page;
        int thumb_cnt = static_cast<int>(parsed_items.size());

        // Immediately update UI text (<30ms!)
        Application::GetInstance().Schedule([self, source, parsed_items, parsed_cart, cart_total, cart_checked, enter_cart, preserve_page, msg, load_thumbs]() {
            DisplayLockGuard lock(self);
            self->cp_source_ = source;
            if (!parsed_items.empty() || !preserve_page) {
                self->cp_items_ = parsed_items;
            }
            self->cp_cart_items_ = parsed_cart;
            self->cp_cart_total_ = cart_total;
            self->cp_cart_checked_cnt_ = cart_checked;
            if (!preserve_page) {
                self->cp_slot_ = 0;
                self->cp_qty_ = 1;
                self->cp_cart_page_ = 0;
            }
            self->cp_del_confirm_idx_ = -1;
            self->cp_in_cart_ = enter_cart;
            self->cp_toast_msg_ = (enter_cart || msg.empty()) ? "" : msg;
            if (load_thumbs && !enter_cart) {
                for (int i = 0; i < kCpMaxThumbs; ++i) self->cp_thumb_ready_[i] = false;
            }
            self->UpdateCoupangUI();
        });

        // Pre-cache all 15 tiny 140x140 thumbnails (39KB each) sequentially into PSRAM (~0.5s total)
        if (load_thumbs && !enter_cart && self->cp_thumb_tmp_ != nullptr) {
            for (int s = 0; s < thumb_cnt && s < kCpMaxThumbs; ++s) {
                if (self->cp_thumb_buf_[s] == nullptr) continue;
                char turl[128];
                snprintf(turl, sizeof(turl), "%s/api/coupang/thumb?idx=%d", CARD_SERVER_BASE, s);
                if (FetchCardBinary(turl, self->cp_thumb_tmp_, kCpThumbBytes)) {
                    DisplayLockGuard lock(self);
                    memcpy(self->cp_thumb_buf_[s], self->cp_thumb_tmp_, kCpThumbBytes);
                    self->cp_thumb_ready_[s] = true;
                    if (self->active_app_ == kAppCoupang && !self->cp_in_cart_ && self->cp_slot_ == s) {
                        self->UpdateCoupangUI();
                    }
                }
            }
        }

        self->cp_busy_.store(false);
        Application::GetInstance().Schedule([self]() {
            DisplayLockGuard lock(self);
            if (self->active_app_ == kAppCoupang) {
                self->UpdateCoupangUI();
            }
        });
        vTaskDelete(nullptr);
    }

    void RequestCoupangState(bool fetch_live_cart = false) {
        bool expected = false;
        if (!cp_busy_.compare_exchange_strong(expected, true)) return;

        std::string url;
        if (fetch_live_cart) {
            cp_in_cart_ = true;
            cp_del_confirm_idx_ = -1;
            cp_toast_msg_ = "장바구니 불러오는 중...";
            url = std::string(CARD_SERVER_BASE) + "/api/coupang/cart";
        } else {
            url = std::string(CARD_SERVER_BASE) + "/api/coupang/state";
        }
        UpdateCoupangUI();

        auto* req = new CpFetchReq{this, url, !fetch_live_cart, false};
        if (xTaskCreate(CoupangFetchTask, "cp_fetch", 6144, req, 2, nullptr) != pdPASS) {
            delete req;
            cp_busy_.store(false);
        }
    }

    void RequestCoupangCartAction(const char* action, int abs_idx) {
        bool expected = false;
        if (!cp_busy_.compare_exchange_strong(expected, true)) return;

        cp_del_confirm_idx_ = -1;
        cp_toast_msg_ = (strcmp(action, "delete") == 0) ? "삭제 중..." : "금액 계산 중...";
        UpdateCoupangUI();

        char url[128];
        snprintf(url, sizeof(url), "%s/api/coupang/cart_%s?idx=%d", CARD_SERVER_BASE, action, abs_idx);
        auto* req = new CpFetchReq{this, std::string(url), false, true};
        if (xTaskCreate(CoupangFetchTask, "cp_cact", 6144, req, 2, nullptr) != pdPASS) {
            delete req;
            cp_busy_.store(false);
        }
    }

    static void CoupangAddTask(void* arg) {
        auto* req = static_cast<CpAddReq*>(arg);
        auto* self = req->self;
        int idx = req->idx;
        int qty = req->qty;
        delete req;

        char url[128];
        snprintf(url, sizeof(url), "%s/api/coupang/add?idx=%d&qty=%d", CARD_SERVER_BASE, idx, qty);
        std::string body = HttpGetString(url, 22000);
        bool ok = false;
        std::string msg = "담기 실패 · 크롬 확인";
        if (!body.empty()) {
            cJSON* root = cJSON_Parse(body.c_str());
            if (root) {
                ok = cJSON_IsTrue(cJSON_GetObjectItem(root, "ok"));
                cJSON* m = cJSON_GetObjectItem(root, "message");
                if (cJSON_IsString(m) && m->valuestring) msg = m->valuestring;
                cJSON_Delete(root);
            }
        }

        self->cp_busy_.store(false);
        Application::GetInstance().Schedule([self, ok, msg]() {
            DisplayLockGuard lock(self);
            self->cp_toast_msg_ = msg;
            PlaySfxAsync(ok ? kSfxBubbleDoneView() : kSfxClickOffView());
            if (self->active_app_ == kAppCoupang) {
                self->UpdateCoupangUI();
            }
        });
        vTaskDelete(nullptr);
    }

    static void ProductQrTask(void* arg) {
        auto* req = static_cast<CpQrReq*>(arg);
        auto* self = req->self;
        int idx = req->idx;
        bool send_tg = req->send_tg;
        delete req;

        std::string hdr = "카메라로 스캔하세요";
        std::string title;
        bool tg_ok = false;

        if (send_tg) {
            char surl[128];
            if (idx >= 0) snprintf(surl, sizeof(surl), "%s/api/product/send?idx=%d", CARD_SERVER_BASE, idx);
            else snprintf(surl, sizeof(surl), "%s/api/product/send", CARD_SERVER_BASE);
            std::string body = HttpGetString(surl, 10000);
            if (!body.empty()) {
                cJSON* root = cJSON_Parse(body.c_str());
                if (root) {
                    tg_ok = cJSON_IsTrue(cJSON_GetObjectItem(root, "ok"));
                    cJSON* jmsg = cJSON_GetObjectItem(root, "message");
                    cJSON* jnm = cJSON_GetObjectItem(root, "name");
                    cJSON* jpr = cJSON_GetObjectItem(root, "price");
                    if (tg_ok) hdr = "텔레그램 전송 완료!";
                    else if (cJSON_IsString(jmsg) && jmsg->valuestring) hdr = "QR 스캔 · 텔레그램 대기";
                    if (cJSON_IsString(jnm) && jnm->valuestring) {
                        title = jnm->valuestring;
                        if (cJSON_IsString(jpr) && jpr->valuestring && jpr->valuestring[0]) {
                            title += " · ";
                            title += jpr->valuestring;
                        }
                    }
                    cJSON_Delete(root);
                }
            }
        } else {
            hdr = "폰 전송 · QR 스캔";
        }

        bool qr_ok = false;
        if (self->cp_qr_buf_ != nullptr) {
            char qurl[128];
            if (idx >= 0) snprintf(qurl, sizeof(qurl), "%s/api/product/qr?idx=%d", CARD_SERVER_BASE, idx);
            else snprintf(qurl, sizeof(qurl), "%s/api/product/qr", CARD_SERVER_BASE);
            uint8_t* tmp = static_cast<uint8_t*>(heap_caps_malloc(kCpQrBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (tmp) {
                if (FetchCardBinary(qurl, tmp, kCpQrBytes)) {
                    DisplayLockGuard lock(self);
                    memcpy(self->cp_qr_buf_, tmp, kCpQrBytes);
                    qr_ok = true;
                }
                heap_caps_free(tmp);
            }
        }

        self->cp_busy_.store(false);
        Application::GetInstance().Schedule([self, hdr, title, qr_ok, tg_ok]() {
            DisplayLockGuard lock(self);
            self->cp_qr_status_ = hdr;
            if (!title.empty()) self->cp_qr_title_ = title;
            self->cp_qr_ready_ = qr_ok;
            PlaySfxAsync(tg_ok ? kSfxBubbleDoneView() : kSfxClickOnView());
            if (self->active_app_ == kAppCoupang) {
                self->UpdateCoupangUI();
            }
        });
        vTaskDelete(nullptr);
    }

    void RequestProductSendAndQr(int idx, bool send_tg = true) {
        bool expected = false;
        if (!cp_busy_.compare_exchange_strong(expected, true)) return;

        cp_in_qr_ = true;
        cp_in_cart_ = false;
        cp_qr_ready_ = false;
        cp_qr_status_ = send_tg ? "폰으로 전송 중..." : "QR 불러오는 중...";
        if (idx >= 0 && idx < static_cast<int>(cp_items_.size())) {
            cp_qr_title_ = cp_items_[idx].name + " · " + cp_items_[idx].price;
        } else {
            cp_qr_title_.clear();
        }
        UpdateCoupangUI();

        auto* req = new CpQrReq{this, idx, send_tg};
        if (xTaskCreate(ProductQrTask, "cp_qr", 6144, req, 2, nullptr) != pdPASS) {
            delete req;
            cp_busy_.store(false);
        }
    }

    void RequestCoupangAddCurrent() {
        if (cp_items_.empty()) return;
        bool expected = false;
        if (!cp_busy_.compare_exchange_strong(expected, true)) return;
        cp_toast_msg_ = "장바구니에 담는 중...";
        UpdateCoupangUI();
        PlaySfxAsync(kSfxClickOnView());

        auto* req = new CpAddReq{this, cp_slot_, cp_qty_};
        if (xTaskCreate(CoupangAddTask, "cp_add", 6144, req, 2, nullptr) != pdPASS) {
            delete req;
            cp_busy_.store(false);
        }
    }

    void CoupangSwipeNext() {
        if (cp_in_cart_) {
            int pages = std::max(1, (static_cast<int>(cp_cart_items_.size()) + kCpCartPerPage - 1) / kCpCartPerPage);
            if (pages > 1) {
                cp_cart_page_ = (cp_cart_page_ + 1) % pages;
                cp_del_confirm_idx_ = -1;
                PlaySfxAsync(kSfxDialTickView());
                UpdateCoupangUI();
            }
            return;
        }
        int cnt = static_cast<int>(cp_items_.size());
        if (cnt <= 0) return;
        cp_slot_ = (cp_slot_ + 1) % cnt;
        cp_qty_ = 1;
        cp_toast_msg_.clear();
        PlaySfxAsync(kSfxDialTickView());
        UpdateCoupangUI();
    }

    void CoupangSwipePrev() {
        if (cp_in_cart_) {
            int pages = std::max(1, (static_cast<int>(cp_cart_items_.size()) + kCpCartPerPage - 1) / kCpCartPerPage);
            if (pages > 1) {
                cp_cart_page_ = (cp_cart_page_ - 1 + pages) % pages;
                cp_del_confirm_idx_ = -1;
                PlaySfxAsync(kSfxDialTickView());
                UpdateCoupangUI();
            }
            return;
        }
        int cnt = static_cast<int>(cp_items_.size());
        if (cnt <= 0) return;
        cp_slot_ = (cp_slot_ - 1 + cnt) % cnt;
        cp_qty_ = 1;
        cp_toast_msg_.clear();
        PlaySfxAsync(kSfxDialTickView());
        UpdateCoupangUI();
    }

    // ===== Trigger Wi-Fi AP Hotspot Mode (Phone Fallback) =====
    void TriggerWifiHotspot() {
        CloseFlashlight();
        CloseQuickSettings();
        GoToTopPage(kPageHome);
        PlaySfxAsync(kSfxClickOnView());
        if (on_wifi_reset_) {
            auto cb = on_wifi_reset_;
            Application::GetInstance().Schedule([this, cb]() {
                ShowNotification("폰 연동 핫스팟 여는 중...", 3000);
                cb();
            });
        }
    }

    // ===== On-Board Wi-Fi Scan / Connect / OTA Helpers =====
    static const char* KbMapForMode(int mode) {
        static const char* kMaps[3] = {
            "qwertyuiopasdfghjklzxcvbnm-_1234567890",
            "QWERTYUIOPASDFGHJKLZXCVBNM./1234567890",
            "!@#$%^&*():/.-_+=?~[]{}<>,;'1234567890",
        };
        return kMaps[(mode % 3 + 3) % 3];
    }

    void ShowWifiSubView(int sub) {
        wifi_subview_ = sub;
        if (wifi_list_box_) {
            if (sub == 0) lv_obj_remove_flag(wifi_list_box_, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(wifi_list_box_, LV_OBJ_FLAG_HIDDEN);
        }
        if (wifi_kb_box_) {
            if (sub == 1) lv_obj_remove_flag(wifi_kb_box_, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(wifi_kb_box_, LV_OBJ_FLAG_HIDDEN);
        }
        if (wifi_ota_box_) {
            if (sub == 2) lv_obj_remove_flag(wifi_ota_box_, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(wifi_ota_box_, LV_OBJ_FLAG_HIDDEN);
        }
        if (sub == 0) UpdateWifiListUI();
        else if (sub == 1) UpdateKeypadUI();
        else if (sub == 2) UpdateOtaUI();
    }

    void UpdateWifiListUI() {
        auto& wifi = WifiManager::GetInstance();
        if (wifi_status_lbl_) {
            if (wifi_scanning_.load()) {
                lv_label_set_text(wifi_status_lbl_, "주변 Wi-Fi 검색 중...");
                lv_obj_set_style_text_color(wifi_status_lbl_, lv_color_hex(0xFBBF24), 0);
            } else if (wifi_connecting_.load()) {
                lv_label_set_text_fmt(wifi_status_lbl_, "연결 중: %s", kb_target_ssid_.c_str());
                lv_obj_set_style_text_color(wifi_status_lbl_, lv_color_hex(0x38BDF8), 0);
            } else if (wifi.IsConnected()) {
                std::string cur = wifi.GetSsid();
                if (cur.size() > 18) cur = cur.substr(0, 17) + "~";
                lv_label_set_text_fmt(wifi_status_lbl_, "연결됨: %s", cur.c_str());
                lv_obj_set_style_text_color(wifi_status_lbl_, lv_color_hex(0x4ADE80), 0);
            } else {
                lv_label_set_text(wifi_status_lbl_, "미연결 (네트워크 선택)");
                lv_obj_set_style_text_color(wifi_status_lbl_, lv_color_hex(0x94A3B8), 0);
            }
        }

        int total = static_cast<int>(wifi_scan_results_.size());
        int total_pages = std::max(1, (total + kWifiPageSize - 1) / kWifiPageSize);
        if (wifi_list_page_ >= total_pages) wifi_list_page_ = total_pages - 1;
        if (wifi_list_page_ < 0) wifi_list_page_ = 0;

        std::string connected_ssid = wifi.IsConnected() ? wifi.GetSsid() : "";
        for (int i = 0; i < kWifiPageSize; ++i) {
            int idx = wifi_list_page_ * kWifiPageSize + i;
            if (!wifi_row_btns_[i] || !wifi_row_lbls_[i]) continue;
            if (idx < total) {
                const auto& item = wifi_scan_results_[idx];
                std::string disp = item.ssid;
                if (disp.size() > 16) disp = disp.substr(0, 15) + "~";
                int pct = std::max(10, std::min(100, (item.rssi + 100) * 2));
                lv_label_set_text_fmt(wifi_row_lbls_[i], "%s%s (%d%%)",
                                      disp.c_str(), item.secured ? " *" : "", pct);
                bool is_cur = (!connected_ssid.empty() && connected_ssid == item.ssid);
                lv_obj_set_style_bg_color(wifi_row_btns_[i],
                                          lv_color_hex(is_cur ? 0x064E3B : 0x132038), 0);
                lv_obj_set_style_border_color(wifi_row_btns_[i],
                                              lv_color_hex(is_cur ? 0x34D399 : 0x38BDF8), 0);
                lv_obj_remove_flag(wifi_row_btns_[i], LV_OBJ_FLAG_HIDDEN);
            } else if (i == 0 && total == 0) {
                lv_label_set_text(wifi_row_lbls_[i],
                                  wifi_scanning_.load() ? "검색 중입니다..." : "재검색을 눌러주세요");
                lv_obj_set_style_bg_color(wifi_row_btns_[i], lv_color_hex(0x1E293B), 0);
                lv_obj_set_style_border_color(wifi_row_btns_[i], lv_color_hex(0x475569), 0);
                lv_obj_remove_flag(wifi_row_btns_[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(wifi_row_btns_[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (wifi_page_lbl_) {
            lv_label_set_text_fmt(wifi_page_lbl_, "%d/%d", wifi_list_page_ + 1, total_pages);
        }
    }

    void UpdateKeypadUI() {
        if (kb_title_lbl_) {
            if (kb_for_ota_) {
                lv_label_set_text(kb_title_lbl_, "OTA 주소 입력");
            } else {
                std::string s = kb_target_ssid_;
                if (s.size() > 14) s = s.substr(0, 13) + "~";
                lv_label_set_text_fmt(kb_title_lbl_, "비번: %s", s.c_str());
            }
        }
        if (kb_preview_lbl_) {
            std::string shown = kb_text_;
            if (shown.size() > 18) {
                shown = "..." + shown.substr(shown.size() - 15);
            }
            shown += "_";
            lv_label_set_text(kb_preview_lbl_, shown.c_str());
        }
        if (kb_mode_lbl_) {
            static const char* kModeNames[3] = {"ABC", "!@#", "abc"};
            lv_label_set_text(kb_mode_lbl_, kModeNames[kb_mode_ % 3]);
        }
        if (kb_submit_lbl_) {
            lv_label_set_text(kb_submit_lbl_, kb_for_ota_ ? "적용" : "연결");
        }
        const char* map = KbMapForMode(kb_mode_);
        char buf[2] = {0, 0};
        for (int i = 0; i < kKbKeyCount; ++i) {
            if (!kb_key_lbls_[i]) continue;
            buf[0] = map[i];
            lv_label_set_text(kb_key_lbls_[i], buf);
        }
    }

    void OpenKeypadForWifi(const std::string& ssid) {
        kb_for_ota_ = false;
        kb_target_ssid_ = ssid;
        kb_text_.clear();
        // Pre-fill saved password if this SSID is already stored
        const auto& saved = SsidManager::GetInstance().GetSsidList();
        for (const auto& it : saved) {
            if (it.ssid == ssid) {
                kb_text_ = it.password;
                break;
            }
        }
        kb_mode_ = 0;
        ShowWifiSubView(1);
    }

    void OpenKeypadForOta() {
        kb_for_ota_ = true;
        kb_target_ssid_.clear();
        kb_text_ = ota_draft_url_.empty() ? "http://" : ota_draft_url_;
        kb_mode_ = 0;
        ShowWifiSubView(1);
    }

    void UpdateOtaUI() {
        if (ota_cur_lbl_) {
            if (ota_draft_url_.empty()) {
                lv_label_set_text(ota_cur_lbl_, "현재: 공식 기본 서버");
            } else {
                lv_label_set_text(ota_cur_lbl_, ota_draft_url_.c_str());
            }
        }
    }

    void LoadOtaFromNvs() {
        Settings settings("wifi", false);
        ota_draft_url_ = settings.GetString("ota_url");
    }

    void SaveOtaToNvs(bool reboot_after) {
        Settings settings("wifi", true);
        if (ota_draft_url_.empty()) {
            settings.EraseKey("ota_url");
        } else {
            settings.SetString("ota_url", ota_draft_url_);
        }
        PlaySfxAsync(kSfxBubbleDoneView());
        if (reboot_after) {
            if (ota_cur_lbl_) lv_label_set_text(ota_cur_lbl_, "저장 완료! 재부팅 중...");
            Application::GetInstance().Schedule([]() {
                vTaskDelay(pdMS_TO_TICKS(500));
                Application::GetInstance().Reboot();
            });
        } else {
            if (ota_cur_lbl_) {
                if (ota_draft_url_.empty()) {
                    lv_label_set_text(ota_cur_lbl_, "저장됨: 공식 기본 서버");
                } else {
                    std::string msg = "저장됨:\n" + ota_draft_url_;
                    lv_label_set_text(ota_cur_lbl_, msg.c_str());
                }
            }
        }
    }

    static void WifiScanTask(void* arg) {
        auto* self = static_cast<CustomLcdDisplay*>(arg);
        auto& wifi = WifiManager::GetInstance();
        std::vector<WifiScanItem> found;

        if (wifi.IsInitialized()) {
            if (wifi.IsConfigMode()) {
                wifi.StopConfigAp();
            }
            wifi.StopStation();
            vTaskDelay(pdMS_TO_TICKS(100));

            esp_wifi_set_mode(WIFI_MODE_STA);
            if (esp_wifi_start() == ESP_OK) {
                wifi_scan_config_t scan_cfg = {};
                scan_cfg.show_hidden = false;
                if (esp_wifi_scan_start(&scan_cfg, true) == ESP_OK) {
                    uint16_t ap_count = 0;
                    esp_wifi_scan_get_ap_num(&ap_count);
                    if (ap_count > 24) ap_count = 24;
                    if (ap_count > 0) {
                        std::vector<wifi_ap_record_t> recs(ap_count);
                        if (esp_wifi_scan_get_ap_records(&ap_count, recs.data()) == ESP_OK) {
                            std::sort(recs.begin(), recs.begin() + ap_count,
                                      [](const wifi_ap_record_t& a, const wifi_ap_record_t& b) {
                                          return a.rssi > b.rssi;
                                      });
                            for (uint16_t i = 0; i < ap_count; ++i) {
                                std::string s(reinterpret_cast<const char*>(recs[i].ssid));
                                if (s.empty()) continue;
                                bool dup = false;
                                for (const auto& ex : found) {
                                    if (ex.ssid == s) {
                                        dup = true;
                                        break;
                                    }
                                }
                                if (!dup) {
                                    found.push_back({s, recs[i].rssi, recs[i].authmode != WIFI_AUTH_OPEN});
                                }
                                if (found.size() >= 12) break;
                            }
                        }
                    }
                }
                esp_wifi_stop();
            }

            // Reconnect to saved station cleanly in background if user doesn't pick a new one
            if (!SsidManager::GetInstance().GetSsidList().empty()) {
                wifi.StartStation();
            }
        }

        self->wifi_scanning_.store(false);
        Application::GetInstance().Schedule([self, found]() {
            DisplayLockGuard lock(self);
            self->wifi_scan_results_ = found;
            self->wifi_list_page_ = 0;
            self->UpdateWifiListUI();
        });
        vTaskDelete(nullptr);
    }

    void StartWifiScan() {
        bool expected = false;
        if (wifi_scanning_.compare_exchange_strong(expected, true)) {
            UpdateWifiListUI();
            if (xTaskCreate(WifiScanTask, "wifi_scan", 6144, this, 2, nullptr) != pdPASS) {
                wifi_scanning_.store(false);
                UpdateWifiListUI();
            }
        }
    }

    static void WifiConnectTask(void* arg) {
        auto* req = static_cast<WifiConnectReq*>(arg);
        auto* self = req->self;
        std::string ssid = req->ssid;
        std::string password = req->password;
        delete req;

        auto& ssid_mgr = SsidManager::GetInstance();
        ssid_mgr.AddSsid(ssid, password);
        const auto& list = ssid_mgr.GetSsidList();
        for (int i = 0; i < static_cast<int>(list.size()); ++i) {
            if (list[i].ssid == ssid) {
                ssid_mgr.SetDefaultSsid(i);
                break;
            }
        }

        auto& wifi = WifiManager::GetInstance();
        if (wifi.IsInitialized()) {
            if (wifi.IsConfigMode()) {
                wifi.StopConfigAp();
            }
            wifi.StopStation();
            vTaskDelay(pdMS_TO_TICKS(150));
            wifi.StartStation();
        }

        bool ok = false;
        for (int i = 0; i < 24; ++i) {
            vTaskDelay(pdMS_TO_TICKS(500));
            if (wifi.IsConnected() && wifi.GetSsid() == ssid) {
                ok = true;
                break;
            }
        }

        self->wifi_connecting_.store(false);
        Application::GetInstance().Schedule([self, ssid, ok]() {
            {
                DisplayLockGuard lock(self);
                self->UpdateWifiListUI();
                if (!ok && self->wifi_status_lbl_) {
                    lv_label_set_text(self->wifi_status_lbl_, "연결 실패 (비번 확인)");
                    lv_obj_set_style_text_color(self->wifi_status_lbl_, lv_color_hex(0xFB7185), 0);
                }
            }
            if (ok) {
                PlaySfxAsync(kSfxBubbleDoneView());
                self->ShowNotification(("Wi-Fi 연결됨: " + ssid).c_str(), 3000);
            } else {
                PlaySfxAsync(kSfxClickOffView());
                self->ShowNotification("연결 실패 - 비번 확인", 3000);
            }
        });
        vTaskDelete(nullptr);
    }

    void StartWifiConnect(const std::string& ssid, const std::string& password) {
        if (ssid.empty()) return;
        bool expected = false;
        if (wifi_connecting_.compare_exchange_strong(expected, true)) {
            kb_target_ssid_ = ssid;
            ShowWifiSubView(0);
            auto* req = new WifiConnectReq{this, ssid, password};
            if (xTaskCreate(WifiConnectTask, "wifi_conn", 6144, req, 2, nullptr) != pdPASS) {
                delete req;
                wifi_connecting_.store(false);
                UpdateWifiListUI();
            }
        }
    }

    // ===== Flashlight (Galaxy Watch Torch) =====
    bool IsFlashlightOpen() const {
        return flashlight_panel_ != nullptr && !lv_obj_has_flag(flashlight_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    void OpenFlashlight() {
        if (flashlight_panel_ == nullptr) return;
        CloseQuickSettings();
        auto* bl = Board::GetInstance().GetBacklight();
        prev_brightness_ = bl ? bl->brightness() : 80;
        lv_obj_remove_flag(flashlight_panel_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(flashlight_panel_);
        PlaySfxAsync(kSfxClickOnView());
        Application::GetInstance().Schedule([]() {
            if (auto* b = Board::GetInstance().GetBacklight()) b->SetBrightness(100);
        });
    }

    void CloseFlashlight() {
        if (!IsFlashlightOpen()) return;
        lv_obj_add_flag(flashlight_panel_, LV_OBJ_FLAG_HIDDEN);
        int restore = prev_brightness_;
        PlaySfxAsync(kSfxClickOffView());
        Application::GetInstance().Schedule([restore]() {
            if (auto* b = Board::GetInstance().GetBacklight()) b->SetBrightness(restore);
        });
    }

    bool CanNativeInteract() const {
        auto st = Application::GetInstance().GetDeviceState();
        return st != kDeviceStateListening &&
               st != kDeviceStateSpeaking &&
               st != kDeviceStateUpgrading &&
               st != kDeviceStateNotifying;
    }

    // ===== Home Native 0ms Petting & Shake (Face + Cute Robot SFX only) =====
    void TriggerNativeReaction(const char* emotion, std::string_view sfx) {
        last_poke_us_ = esp_timer_get_time();
        poke_active_ = true;

        std::string emo_name = emotion ? emotion : "neutral";
        Application::GetInstance().Schedule([this, emo_name, sfx]() {
            SetEmotion(emo_name.c_str());
            if (!sfx.empty()) {
                Application::GetInstance().PlaySound(sfx);
            }
        });
    }

    void ClearNativePokeOverlay() {
        poke_active_ = false;
        if (CanNativeInteract()) {
            Application::GetInstance().Schedule([this]() {
                if (CanNativeInteract()) {
                    SetEmotion("neutral");
                }
            });
        }
    }

    static void HomeTouchCb(lv_event_t* e) {
        auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
        if (self == nullptr) return;
        if (self->top_page_ != kPageHome || self->active_app_ != kAppNone || self->IsCardOpen()) return;
        if (self->IsQuickOpen() || self->IsFlashlightOpen()) return;
        if (esp_timer_get_time() - self->last_gesture_us_ < 320000) return;
        if (!self->CanNativeInteract()) return;

        lv_indev_t* indev = lv_indev_active();
        if (indev == nullptr) return;
        lv_point_t pt;
        lv_indev_get_point(indev, &pt);

        int pick = static_cast<int>((esp_timer_get_time() / 137) % 3);
        if (pt.y < 175) {
            self->TriggerNativeReaction(pick == 2 ? "relaxed" : (pick == 1 ? "laughing" : "happy"), kSfxPatView());
        } else if (pt.y > 315) {
            self->TriggerNativeReaction(pick == 0 ? "loving" : "relaxed", kSfxPatView());
        } else if (pt.x < 170 || pt.x > 296) {
            self->TriggerNativeReaction(pick == 1 ? "angry" : "embarrassed", kSfxCheekView());
        } else {
            self->TriggerNativeReaction(pick == 2 ? "winking" : "surprised", kSfxNoseView());
        }
    }

    // ===== Navigation Helpers =====
    bool IsQuickOpen() const {
        return quick_panel_ != nullptr && !lv_obj_has_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    void SyncVisibleLayers() {
        if (clock_panel_) {
            if (active_app_ == kAppNone && top_page_ == kPageClock) {
                lv_obj_remove_flag(clock_panel_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_foreground(clock_panel_);
                UpdateClockUI();
            } else {
                lv_obj_add_flag(clock_panel_, LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (launcher_panel_) {
            if (active_app_ == kAppNone && top_page_ == kPageLauncher) {
                lv_obj_remove_flag(launcher_panel_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_foreground(launcher_panel_);
            } else {
                lv_obj_add_flag(launcher_panel_, LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (app_panel_) {
            if (active_app_ != kAppNone) {
                lv_obj_remove_flag(app_panel_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_foreground(app_panel_);
            } else {
                lv_obj_add_flag(app_panel_, LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (quick_panel_ && IsQuickOpen()) {
            lv_obj_move_foreground(quick_panel_);
        }
        if (flashlight_panel_ && IsFlashlightOpen()) {
            lv_obj_move_foreground(flashlight_panel_);
        }
        if (card_panel_ && IsCardOpen()) {
            lv_obj_move_foreground(card_panel_);
        }

        // Fast 30fps loop when Crosshair / Ripple / Gravity Ball is active
        if (anim_timer_) {
            bool fast = (active_app_ == kAppCrosshair) ||
                        (active_app_ == kAppFidget &&
                         (fidget_toy_ == kFidgetGravity || fidget_toy_ == kFidgetRipple));
            lv_timer_set_period(anim_timer_, fast ? 33 : 125);
        }
    }

    void GoToTopPage(TopPage page) {
        HideCard();
        active_app_ = kAppNone;
        top_page_ = static_cast<TopPage>((static_cast<int>(page) + kTopPageCount) % kTopPageCount);
        if (top_page_ == kPageClock && weather_temp_ == "--") {
            RequestInfoRefresh();
        }
        SyncVisibleLayers();
    }

    void SwitchFidgetToy(int idx, bool play_tick = true) {
        fidget_toy_ = static_cast<FidgetToy>((idx + kFidgetCount) % kFidgetCount);
        static const char* kToyNames[kFidgetCount] = {
            "뽁뽁이", "딸깍이", "다이얼", "물결", "자이로 구슬"
        };
        static const char* kToyDots[kFidgetCount] = {
            "● ○ ○ ○ ○", "○ ● ○ ○ ○", "○ ○ ● ○ ○", "○ ○ ○ ● ○", "○ ○ ○ ○ ●"
        };
        if (fidget_title_lbl_) lv_label_set_text(fidget_title_lbl_, kToyNames[fidget_toy_]);
        if (fidget_dots_lbl_) lv_label_set_text(fidget_dots_lbl_, kToyDots[fidget_toy_]);
        for (int i = 0; i < kFidgetCount; ++i) {
            if (!fidget_panels_[i]) continue;
            if (i == fidget_toy_) lv_obj_remove_flag(fidget_panels_[i], LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(fidget_panels_[i], LV_OBJ_FLAG_HIDDEN);
        }
        if (fidget_toy_ == kFidgetGravity) {
            grav_x_ = grav_y_ = grav_vx_ = grav_vy_ = 0.0f;
            ApplyGravityColor();
        }
        if (play_tick) PlaySfxAsync(kSfxDialTickView());
        SyncVisibleLayers();
    }

    void OpenApp(NativeApp app, bool trigger_fetch = true) {
        HideCard();
        CloseQuickSettings();
        CloseFlashlight();
        active_app_ = app;

        auto show_only = [&](lv_obj_t* target) {
            lv_obj_t* views[] = {
                app_weather_view_, app_schedule_view_, app_alarm_view_, app_timer_view_,
                app_calc_view_, app_crosshair_view_, app_fidget_view_, app_settings_view_,
                app_wifi_view_, app_coupang_view_, app_stock_view_,
            };
            for (lv_obj_t* v : views) {
                if (!v) continue;
                if (v == target) lv_obj_remove_flag(v, LV_OBJ_FLAG_HIDDEN);
                else lv_obj_add_flag(v, LV_OBJ_FLAG_HIDDEN);
            }
        };

        switch (app) {
            case kAppWeather:
                show_only(app_weather_view_);
                UpdateWeatherUI();
                if (trigger_fetch) RequestInfoRefresh();
                break;
            case kAppSchedule:
                show_only(app_schedule_view_);
                UpdateScheduleUI();
                if (trigger_fetch) RequestInfoRefresh();
                break;
            case kAppAlarm:
                show_only(app_alarm_view_);
                UpdateAlarmUI();
                break;
            case kAppTimer:
                show_only(app_timer_view_);
                UpdateTimerUI();
                break;
            case kAppCalc:
                show_only(app_calc_view_);
                UpdateCalcUI();
                break;
            case kAppCrosshair:
                show_only(app_crosshair_view_);
                ApplyCrosshairPalette();
                break;
            case kAppFidget:
                show_only(app_fidget_view_);
                SwitchFidgetToy(static_cast<int>(fidget_toy_), false);
                return;  // SwitchFidgetToy calls SyncVisibleLayers()
            case kAppSettings:
                show_only(app_settings_view_);
                LoadSleepConfigFromNvs();
                UpdateSettingsUI();
                break;
            case kAppWifi:
                show_only(app_wifi_view_);
                LoadOtaFromNvs();
                ShowWifiSubView(0);
                if (trigger_fetch && wifi_scan_results_.empty()) {
                    StartWifiScan();
                }
                break;
            case kAppCoupang:
                show_only(app_coupang_view_);
                cp_toast_msg_.clear();
                cp_in_qr_ = false;
                UpdateCoupangUI();
                if (trigger_fetch) {
                    RequestCoupangState(false);
                }
                break;
            case kAppStock:
                show_only(app_stock_view_);
                UpdateStockUI();
                if (trigger_fetch) RequestInfoRefresh(false);
                break;
            default:
                active_app_ = kAppNone;
                break;
        }
        SyncVisibleLayers();
    }

    void NavigateBack() {
        if (IsFlashlightOpen()) {
            CloseFlashlight();
            return;
        }
        if (IsQuickOpen()) {
            CloseQuickSettings();
            return;
        }
        if (IsCardOpen()) {
            HideCard();
            SyncVisibleLayers();
            return;
        }
        if (active_app_ == kAppCoupang) {
            if (cp_in_qr_) {
                cp_in_qr_ = false;
                UpdateCoupangUI();
                return;
            }
            if (cp_in_cart_ && !cp_items_.empty()) {
                cp_in_cart_ = false;
                UpdateCoupangUI();
                return;
            }
            active_app_ = kAppNone;
            SyncVisibleLayers();
            return;
        }
        if (active_app_ == kAppWifi) {
            if (wifi_subview_ != 0) {
                ShowWifiSubView(0);
                return;
            }
            active_app_ = kAppNone;
            SyncVisibleLayers();
            return;
        }
        if (active_app_ == kAppSettings) {
            active_app_ = kAppNone;
            SyncVisibleLayers();
            return;
        }
        if (active_app_ != kAppNone) {
            active_app_ = kAppNone;
            top_page_ = kPageLauncher;
            SyncVisibleLayers();
            return;
        }
        if (top_page_ != kPageHome) {
            top_page_ = kPageHome;
            SyncVisibleLayers();
        }
    }

    // ===== Galaxy Watch Quick Settings Refresh =====
    void RefreshQuickPanelUI() {
        auto& board = Board::GetInstance();
        int bright = board.GetBacklight() ? board.GetBacklight()->brightness() : 80;
        int vol = board.GetAudioCodec() ? board.GetAudioCodec()->output_volume() : 70;
        is_muted_ = (vol == 0);
        int batt = 0;
        bool chg = false, dischg = false;
        board.GetBatteryLevel(batt, chg, dischg);

        time_t now = time(nullptr);
        struct tm tm_now;
        localtime_r(&now, &tm_now);
        if (quick_status_lbl_) {
            if (tm_now.tm_year + 1900 >= 2024) {
                lv_label_set_text_fmt(quick_status_lbl_, "%02d:%02d  배터리 %d%%%s",
                                      tm_now.tm_hour, tm_now.tm_min, batt, chg ? "+" : "");
            } else {
                lv_label_set_text_fmt(quick_status_lbl_, "배터리 %d%%%s", batt, chg ? " 충전" : "");
            }
        }
        if (bright_slider_) lv_slider_set_value(bright_slider_, bright, LV_ANIM_OFF);
        if (vol_slider_) lv_slider_set_value(vol_slider_, vol, LV_ANIM_OFF);
        if (quick_bright_lbl_) lv_label_set_text_fmt(quick_bright_lbl_, "%d%%", bright);

        if (quick_mute_btn_ && quick_mute_lbl_) {
            lv_label_set_text(quick_mute_lbl_, is_muted_ ? "무음" : "소리");
            lv_obj_set_style_bg_color(quick_mute_btn_, lv_color_hex(is_muted_ ? 0x591C2B : 0x0C3559), 0);
            lv_obj_set_style_border_color(quick_mute_btn_, lv_color_hex(is_muted_ ? 0xFB7185 : 0x38BDF8), 0);
        }
        if (quick_sleep_btn_ && quick_sleep_lbl_) {
            lv_label_set_text(quick_sleep_lbl_, sleep_enabled_ ? "절전" : "상시");
            lv_obj_set_style_bg_color(quick_sleep_btn_, lv_color_hex(sleep_enabled_ ? 0x282159 : 0x1E293B), 0);
            lv_obj_set_style_border_color(quick_sleep_btn_, lv_color_hex(sleep_enabled_ ? 0x818CF8 : 0x64748B), 0);
        }
    }

    void OpenQuickSettings() {
        if (quick_panel_ == nullptr) return;
        RefreshQuickPanelUI();
        lv_obj_remove_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(quick_panel_);
    }

    void CloseQuickSettings() {
        if (quick_panel_ != nullptr) {
            lv_obj_add_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    // ===== Clock Update =====
    void UpdateClockUI() {
        if (clock_panel_ == nullptr) return;
        time_t now = time(nullptr);
        struct tm tm_now;
        localtime_r(&now, &tm_now);

        static const char* kDays[7] = {"일", "월", "화", "수", "목", "금", "토"};
        int wday = (tm_now.tm_wday >= 0 && tm_now.tm_wday < 7) ? tm_now.tm_wday : 0;

        char date_buf[48];
        if (tm_now.tm_year + 1900 >= 2024) {
            snprintf(date_buf, sizeof(date_buf), "%d월 %d일 (%s)", tm_now.tm_mon + 1, tm_now.tm_mday, kDays[wday]);
        } else {
            snprintf(date_buf, sizeof(date_buf), "시간 동기화 대기");
        }

        constexpr float kPi = 3.14159265f;
        float sec_ang = (tm_now.tm_sec * 6.0f - 90.0f) * kPi / 180.0f;
        float min_ang = ((tm_now.tm_min + tm_now.tm_sec / 60.0f) * 6.0f - 90.0f) * kPi / 180.0f;
        float hr_ang = (((tm_now.tm_hour % 12) + tm_now.tm_min / 60.0f) * 30.0f - 90.0f) * kPi / 180.0f;

        clock_hour_pts_[0] = {233, 233};
        clock_hour_pts_[1] = {static_cast<lv_value_precise_t>(233 + cosf(hr_ang) * 96.0f),
                              static_cast<lv_value_precise_t>(233 + sinf(hr_ang) * 96.0f)};
        clock_min_pts_[0] = {233, 233};
        clock_min_pts_[1] = {static_cast<lv_value_precise_t>(233 + cosf(min_ang) * 144.0f),
                             static_cast<lv_value_precise_t>(233 + sinf(min_ang) * 144.0f)};
        clock_sec_pts_[0] = {static_cast<lv_value_precise_t>(233 - cosf(sec_ang) * 26.0f),
                             static_cast<lv_value_precise_t>(233 - sinf(sec_ang) * 26.0f)};
        clock_sec_pts_[1] = {static_cast<lv_value_precise_t>(233 + cosf(sec_ang) * 164.0f),
                             static_cast<lv_value_precise_t>(233 + sinf(sec_ang) * 164.0f)};

        if (clock_hour_line_) lv_line_set_points(clock_hour_line_, clock_hour_pts_, 2);
        if (clock_min_line_) lv_line_set_points(clock_min_line_, clock_min_pts_, 2);
        if (clock_sec_line_) lv_line_set_points(clock_sec_line_, clock_sec_pts_, 2);
        if (clock_analog_date_lbl_) lv_label_set_text(clock_analog_date_lbl_, date_buf);

        char mini_buf[64];
        snprintf(mini_buf, sizeof(mini_buf), "%s %s°C", weather_city_.c_str(), weather_temp_.c_str());
        if (clock_analog_mini_lbl_) lv_label_set_text(clock_analog_mini_lbl_, mini_buf);

        if (clock_dig_time_lbl_) lv_label_set_text_fmt(clock_dig_time_lbl_, "%02d : %02d", tm_now.tm_hour, tm_now.tm_min);
        if (clock_dig_sec_lbl_) lv_label_set_text_fmt(clock_dig_sec_lbl_, "%02d초", tm_now.tm_sec);
        if (clock_dig_date_lbl_) lv_label_set_text(clock_dig_date_lbl_, date_buf);
        if (clock_dig_weather_lbl_) {
            lv_label_set_text_fmt(clock_dig_weather_lbl_, "%s  %s°C  %s",
                                  weather_city_.c_str(), weather_temp_.c_str(), weather_desc_.c_str());
        }
    }

    // ===== Weather & Schedule Update (Today <-> 7-Day Weekly Forecast) =====
    void UpdateWeatherUI() {
        if (weather_subpage_ < 0 || weather_subpage_ > 2) weather_subpage_ = 0;

        if (weather_today_box_ && weather_week_box_) {
            if (weather_subpage_ == 0) {
                lv_obj_remove_flag(weather_today_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(weather_week_box_, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(weather_today_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(weather_week_box_, LV_OBJ_FLAG_HIDDEN);
            }
        }

        // Subpage 0: Today
        if (weather_city_lbl_) lv_label_set_text(weather_city_lbl_, weather_city_.c_str());
        if (weather_temp_lbl_) lv_label_set_text_fmt(weather_temp_lbl_, "%s°C", weather_temp_.c_str());
        if (weather_desc_lbl_) lv_label_set_text(weather_desc_lbl_, weather_desc_.c_str());
        if (weather_detail_lbl_) {
            lv_label_set_text_fmt(weather_detail_lbl_, "최저 %s°  최고 %s°\n습도 %s%%",
                                  weather_tmin_.c_str(), weather_tmax_.c_str(), weather_hum_.c_str());
        }
        if (weather_time_lbl_) {
            lv_label_set_text_fmt(weather_time_lbl_, "%s · ● ○ ○", weather_updated_.c_str());
        }

        // Subpages 1 & 2: 7-Day Weekly Forecast (1: days 0..3, 2: days 4..6)
        if (weather_wk_hdr_lbl_) {
            lv_label_set_text_fmt(weather_wk_hdr_lbl_, "%s 주간", weather_city_.c_str());
        }
        if (weather_wk_nav_lbl_) {
            lv_label_set_text(weather_wk_nav_lbl_, (weather_subpage_ == 1) ? "다음 3일" : "이전 4일");
        }
        if (weather_wk_dots_lbl_) {
            lv_label_set_text(weather_wk_dots_lbl_, (weather_subpage_ == 1) ? "○ ● ○" : "○ ○ ●");
        }

        int start_idx = (weather_subpage_ == 2) ? 4 : 0;
        int total = static_cast<int>(weather_weekly_.size());
        for (int i = 0; i < kWeatherWeekRows; ++i) {
            if (!weather_wk_row_boxes_[i]) continue;
            int idx = start_idx + i;
            if (idx < total) {
                const auto& wd = weather_weekly_[idx];
                if (weather_wk_day_lbls_[i]) {
                    lv_label_set_text(weather_wk_day_lbls_[i], wd.label.c_str());
                    lv_obj_set_style_text_color(weather_wk_day_lbls_[i],
                                                lv_color_hex(idx == 0 ? 0x5CE1FF : 0x93C5FD), 0);
                }
                if (weather_wk_desc_lbls_[i]) {
                    lv_label_set_text(weather_wk_desc_lbls_[i], wd.desc.c_str());
                }
                if (weather_wk_temp_lbls_[i]) {
                    if (wd.pop >= 10) {
                        lv_label_set_text_fmt(weather_wk_temp_lbls_[i], "%d/%d° %d%%",
                                              wd.tmin, wd.tmax, wd.pop);
                        lv_obj_set_style_text_color(weather_wk_temp_lbls_[i],
                                                    lv_color_hex(wd.pop >= 50 ? 0x38BDF8 : 0xFBBF24), 0);
                    } else {
                        lv_label_set_text_fmt(weather_wk_temp_lbls_[i], "%d/%d°", wd.tmin, wd.tmax);
                        lv_obj_set_style_text_color(weather_wk_temp_lbls_[i], lv_color_hex(0xFDE68A), 0);
                    }
                }
                lv_obj_remove_flag(weather_wk_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
            } else if (i == 0 && total == 0) {
                if (weather_wk_day_lbls_[i]) lv_label_set_text(weather_wk_day_lbls_[i], "");
                if (weather_wk_desc_lbls_[i]) lv_label_set_text(weather_wk_desc_lbls_[i], "주간 예보 불러오는 중");
                if (weather_wk_temp_lbls_[i]) lv_label_set_text(weather_wk_temp_lbls_[i], "");
                lv_obj_remove_flag(weather_wk_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(weather_wk_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    void UpdateScheduleUI() {
        if (memo_box_ && sched_box_) {
            if (sched_subpage_ == 0) {
                lv_obj_remove_flag(memo_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(sched_box_, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(memo_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(sched_box_, LV_OBJ_FLAG_HIDDEN);
            }
        }

        // Subpage 0: Memo Pad (2 spacious cards/page)
        int total = static_cast<int>(memos_.size());
        int pages = std::max(1, (total + kMemoPerPage - 1) / kMemoPerPage);
        if (memo_page_ >= pages) memo_page_ = pages - 1;
        if (memo_page_ < 0) memo_page_ = 0;

        if (memo_hdr_lbl_) {
            lv_label_set_text_fmt(memo_hdr_lbl_, "메모장 (%d) · ● ○", total);
        }
        if (memo_page_lbl_) {
            lv_label_set_text_fmt(memo_page_lbl_, "%d / %d · 좌우 스와이프", memo_page_ + 1, pages);
        }
        for (int i = 0; i < kMemoPerPage; ++i) {
            if (!memo_row_boxes_[i]) continue;
            int idx = memo_page_ * kMemoPerPage + i;
            if (idx < total) {
                const auto& m = memos_[idx];
                bool has_when = !m.when.empty();
                lv_obj_set_style_border_color(memo_row_boxes_[i],
                                              lv_color_hex(has_when ? 0x38BDF8 : 0x4338CA), 0);
                if (memo_row_when_[i]) {
                    lv_label_set_text(memo_row_when_[i], has_when ? m.when.c_str() : "기억 메모");
                    lv_obj_set_style_text_color(memo_row_when_[i],
                                                lv_color_hex(has_when ? 0x38BDF8 : 0x94A3B8), 0);
                }
                if (memo_row_text_[i]) lv_label_set_text(memo_row_text_[i], m.text.c_str());
                if (memo_row_del_[i] && memo_row_del_lbl_[i]) {
                    lv_obj_remove_flag(memo_row_del_[i], LV_OBJ_FLAG_HIDDEN);
                    bool confirm = (memo_del_confirm_idx_ == idx);
                    lv_label_set_text(memo_row_del_lbl_[i], confirm ? "확인?" : "삭제");
                    lv_obj_set_style_bg_color(memo_row_del_[i],
                                              lv_color_hex(confirm ? 0xDC2626 : 0x45121B), 0);
                    lv_obj_set_style_border_color(memo_row_del_[i],
                                                  lv_color_hex(confirm ? 0xFCA5A5 : 0xF87171), 0);
                }
                lv_obj_remove_flag(memo_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
            } else if (i == 0 && total == 0) {
                lv_obj_set_style_border_color(memo_row_boxes_[i], lv_color_hex(0x334155), 0);
                if (memo_row_when_[i]) {
                    lv_label_set_text(memo_row_when_[i], "비어 있음");
                    lv_obj_set_style_text_color(memo_row_when_[i], lv_color_hex(0x94A3B8), 0);
                }
                if (memo_row_text_[i]) lv_label_set_text(memo_row_text_[i], "\"기억해둬\"라고 말해봐!");
                if (memo_row_del_[i]) lv_obj_add_flag(memo_row_del_[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(memo_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(memo_row_boxes_[i], LV_OBJ_FLAG_HIDDEN);
            }
        }

        // Subpage 1: Schedule & Alarms
        if (schedule_date_lbl_) {
            time_t now = time(nullptr);
            struct tm tm_now;
            localtime_r(&now, &tm_now);
            static const char* kDays[7] = {"일", "월", "화", "수", "목", "금", "토"};
            int wday = (tm_now.tm_wday >= 0 && tm_now.tm_wday < 7) ? tm_now.tm_wday : 0;
            if (tm_now.tm_year + 1900 >= 2024) {
                lv_label_set_text_fmt(schedule_date_lbl_, "%d월 %d일 (%s)", tm_now.tm_mon + 1, tm_now.tm_mday, kDays[wday]);
            } else {
                lv_label_set_text(schedule_date_lbl_, "오늘 일정");
            }
        }
        if (schedule_body_lbl_) lv_label_set_text(schedule_body_lbl_, schedule_text_.c_str());
    }

    // ===== Stock Total Mini-App Update (Total + KR + US Split) =====
    void UpdateStockUI() {
        auto dir_color = [](int u) -> uint32_t {
            return (u > 0) ? 0xFB7185 : ((u < 0) ? 0x38BDF8 : 0x94A3B8);
        };
        uint32_t tot_col = dir_color(stock_up_);
        uint32_t kr_col = dir_color(stock_kr_up_);
        uint32_t us_col = dir_color(stock_us_up_);

        if (stock_hdr_lbl_) {
            lv_label_set_text_fmt(stock_hdr_lbl_, "보유 자산 · %s", stock_time_.c_str());
        }
        if (stock_card_) {
            lv_obj_set_style_border_color(stock_card_, lv_color_hex(tot_col), 0);
        }
        if (stock_count_ <= 0) {
            if (stock_total_lbl_) lv_label_set_text(stock_total_lbl_, "종목 미등록");
            if (stock_diff_lbl_) {
                lv_label_set_text(stock_diff_lbl_, "텔레그램 사진으로 등록!");
                lv_obj_set_style_text_color(stock_diff_lbl_, lv_color_hex(0x94A3B8), 0);
            }
            if (stock_kr_row_) lv_obj_add_flag(stock_kr_row_, LV_OBJ_FLAG_HIDDEN);
            if (stock_us_row_) lv_obj_add_flag(stock_us_row_, LV_OBJ_FLAG_HIDDEN);
        } else {
            if (stock_total_lbl_) lv_label_set_text(stock_total_lbl_, stock_total_.c_str());
            if (stock_diff_lbl_) {
                lv_label_set_text_fmt(stock_diff_lbl_, "%s (%s)", stock_diff_.c_str(), stock_pct_.c_str());
                lv_obj_set_style_text_color(stock_diff_lbl_, lv_color_hex(tot_col), 0);
            }
            if (stock_kr_row_) {
                lv_obj_remove_flag(stock_kr_row_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_style_border_color(stock_kr_row_, lv_color_hex(kr_col), 0);
            }
            if (stock_kr_lbl_) {
                lv_label_set_text_fmt(stock_kr_lbl_, "국내 %s", stock_kr_pct_.c_str());
                lv_obj_set_style_text_color(stock_kr_lbl_, lv_color_hex(kr_col), 0);
            }
            if (stock_kr_val_lbl_) {
                lv_label_set_text(stock_kr_val_lbl_, stock_kr_total_.c_str());
            }
            if (stock_us_row_) {
                lv_obj_remove_flag(stock_us_row_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_style_border_color(stock_us_row_, lv_color_hex(us_col), 0);
            }
            if (stock_us_lbl_) {
                lv_label_set_text_fmt(stock_us_lbl_, "해외 %s", stock_us_pct_.c_str());
                lv_obj_set_style_text_color(stock_us_lbl_, lv_color_hex(us_col), 0);
            }
            if (stock_us_val_lbl_) {
                lv_label_set_text(stock_us_val_lbl_, stock_us_total_.c_str());
            }
        }
        if (stock_times_lbl_) {
            lv_label_set_text_fmt(stock_times_lbl_, "자동 %s",
                                  stock_times_.empty() ? "08:55, 15:35" : stock_times_.c_str());
        }
    }

    // ===== Alarm Update =====
    void UpdateAlarmUI() {
        if (alarm_time_lbl_) lv_label_set_text_fmt(alarm_time_lbl_, "%02d : %02d", alarm_hour_, alarm_min_);
        if (alarm_switch_) {
            if (alarm_enabled_) lv_obj_add_state(alarm_switch_, LV_STATE_CHECKED);
            else lv_obj_remove_state(alarm_switch_, LV_STATE_CHECKED);
        }
        if (alarm_status_lbl_) {
            if (alarm_ringing_) {
                lv_label_set_text(alarm_status_lbl_, "알람 울리는 중!");
                lv_obj_set_style_text_color(alarm_status_lbl_, lv_color_hex(0xFF453A), 0);
            } else if (alarm_enabled_) {
                lv_label_set_text(alarm_status_lbl_, "알람 켜짐");
                lv_obj_set_style_text_color(alarm_status_lbl_, lv_color_hex(0x4ADE80), 0);
            } else {
                lv_label_set_text(alarm_status_lbl_, "알람 꺼짐");
                lv_obj_set_style_text_color(alarm_status_lbl_, lv_color_hex(0x94A3B8), 0);
            }
        }
        if (alarm_stop_btn_) {
            if (alarm_ringing_) lv_obj_remove_flag(alarm_stop_btn_, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(alarm_stop_btn_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    // ===== Timer Update =====
    void UpdateTimerUI() {
        if (timer_arc_) {
            int pct = 0;
            if (timer_total_sec_ > 0 && timer_remain_sec_ > 0) {
                pct = (timer_remain_sec_ * 100) / timer_total_sec_;
            }
            lv_arc_set_value(timer_arc_, pct);
            uint32_t col = timer_done_ ? 0xFF453A : (timer_running_ ? 0x5CE1FF : 0x38BDF8);
            lv_obj_set_style_arc_color(timer_arc_, lv_color_hex(col), LV_PART_INDICATOR);
        }
        if (timer_label_) {
            if (timer_done_) {
                lv_label_set_text(timer_label_, "종료!");
                lv_obj_set_style_text_color(timer_label_, lv_color_hex(0xFF453A), 0);
            } else {
                int mins = timer_remain_sec_ / 60;
                int secs = timer_remain_sec_ % 60;
                lv_label_set_text_fmt(timer_label_, "%02d : %02d", mins, secs);
                lv_obj_set_style_text_color(timer_label_,
                                            timer_running_ ? lv_color_hex(0x5CE1FF) : lv_color_hex(0xFFFFFF), 0);
            }
        }
        if (timer_start_lbl_) {
            lv_label_set_text(timer_start_lbl_, timer_running_ ? "일시정지" : "시작");
        }
    }

    // ===== Calculator Logic (newlib-nano safe, pure integer formatting) =====
    static std::string UInt64ToStr(uint64_t n) {
        if (n == 0) return "0";
        char tmp[24];
        int len = 0;
        while (n > 0 && len < 22) {
            tmp[len++] = static_cast<char>('0' + (n % 10));
            n /= 10;
        }
        std::string s;
        s.reserve(len);
        for (int i = len - 1; i >= 0; --i) s.push_back(tmp[i]);
        return s;
    }

    static std::string FormatCalcNumber(double v) {
        if (!std::isfinite(v) || std::fabs(v) > 999999999999.0) return "오류";
        if (std::fabs(v) < 1e-6) return "0";
        bool neg = v < 0.0;
        double av = neg ? -v : v;
        uint64_t scaled = static_cast<uint64_t>(av * 10000.0 + 0.5);
        uint64_t ipart = scaled / 10000ULL;
        uint32_t fpart = static_cast<uint32_t>(scaled % 10000ULL);
        std::string res = neg ? "-" : "";
        res += UInt64ToStr(ipart);
        if (fpart > 0) {
            char fbuf[8];
            snprintf(fbuf, sizeof(fbuf), "%04u", static_cast<unsigned>(fpart));
            int end = 4;
            while (end > 0 && fbuf[end - 1] == '0') --end;
            res.push_back('.');
            res.append(fbuf, end);
        }
        return res;
    }

    void UpdateCalcUI() {
        if (calc_val_lbl_) lv_label_set_text(calc_val_lbl_, calc_input_.c_str());
        if (calc_expr_lbl_) {
            if (calc_op_ != 0) {
                std::string expr = FormatCalcNumber(calc_acc_) + " " + std::string(1, calc_op_);
                lv_label_set_text(calc_expr_lbl_, expr.c_str());
            } else {
                lv_label_set_text(calc_expr_lbl_, "");
            }
        }
    }

    void HandleCalcKey(const char* key) {
        if (strcmp(key, "C") == 0) {
            calc_input_ = "0";
            calc_acc_ = 0.0;
            calc_op_ = 0;
            calc_new_entry_ = true;
        } else if (strcmp(key, "<") == 0) {
            if (!calc_new_entry_ && calc_input_.size() > 1) {
                calc_input_.pop_back();
            } else {
                calc_input_ = "0";
                calc_new_entry_ = true;
            }
        } else if (strcmp(key, "=") == 0) {
            double cur = strtod(calc_input_.c_str(), nullptr);
            if (calc_op_ != 0) {
                double res = cur;
                if (calc_op_ == '+') res = calc_acc_ + cur;
                else if (calc_op_ == '-') res = calc_acc_ - cur;
                else if (calc_op_ == 'x') res = calc_acc_ * cur;
                else if (calc_op_ == '/') res = (cur != 0.0) ? (calc_acc_ / cur) : NAN;
                calc_input_ = FormatCalcNumber(res);
                calc_acc_ = std::isfinite(res) ? res : 0.0;
                calc_op_ = 0;
                calc_new_entry_ = true;
            }
        } else if (key[0] == '+' || key[0] == '-' || key[0] == 'x' || key[0] == '/') {
            double cur = strtod(calc_input_.c_str(), nullptr);
            if (calc_op_ != 0 && !calc_new_entry_) {
                if (calc_op_ == '+') calc_acc_ += cur;
                else if (calc_op_ == '-') calc_acc_ -= cur;
                else if (calc_op_ == 'x') calc_acc_ *= cur;
                else if (calc_op_ == '/') calc_acc_ = (cur != 0.0) ? (calc_acc_ / cur) : NAN;
                calc_input_ = FormatCalcNumber(calc_acc_);
            } else {
                calc_acc_ = cur;
            }
            calc_op_ = key[0];
            calc_new_entry_ = true;
        } else if (key[0] == '.') {
            if (calc_new_entry_) {
                calc_input_ = "0.";
                calc_new_entry_ = false;
            } else if (calc_input_.find('.') == std::string::npos && calc_input_.size() < 11) {
                calc_input_.push_back('.');
            }
        } else if (key[0] >= '0' && key[0] <= '9') {
            if (calc_new_entry_ || calc_input_ == "0" || calc_input_ == "오류") {
                calc_input_ = std::string(1, key[0]);
                calc_new_entry_ = false;
            } else if (calc_input_.size() < 11) {
                calc_input_.push_back(key[0]);
            }
        }
        UpdateCalcUI();
    }

    // ===== Fidget Toys Helpers =====
    void RefreshBubblesUI() {
        static const uint32_t kBubColors[7] = {
            0x5CE1FF, 0xFF6B9D, 0xFFD166, 0x4ADE80, 0xA78BFA, 0x38BDF8, 0xFB7185
        };
        for (int i = 0; i < 7; ++i) {
            if (!bubble_btns_[i]) continue;
            if (bubble_popped_[i]) {
                lv_obj_set_style_bg_color(bubble_btns_[i], lv_color_hex(0x0F172A), 0);
                lv_obj_set_style_border_color(bubble_btns_[i], lv_color_hex(0x334155), 0);
                lv_obj_set_size(bubble_btns_[i], 68, 68);
            } else {
                lv_obj_set_style_bg_color(bubble_btns_[i], lv_color_hex(kBubColors[i]), 0);
                lv_obj_set_style_border_color(bubble_btns_[i], lv_color_hex(0xFFFFFF), 0);
                lv_obj_set_size(bubble_btns_[i], 82, 82);
            }
        }
    }

    void RefreshSwitchUI() {
        uint32_t accent = sw_state_ ? 0xFB7185 : 0x5CE1FF;
        uint32_t bg = sw_state_ ? 0x4C1D2D : 0x0C3559;
        if (sw_outer_btn_) {
            lv_obj_set_style_bg_color(sw_outer_btn_, lv_color_hex(bg), 0);
            lv_obj_set_style_border_color(sw_outer_btn_, lv_color_hex(accent), 0);
        }
        if (sw_cap_) {
            lv_obj_set_style_bg_color(sw_cap_, lv_color_hex(accent), 0);
            lv_obj_align(sw_cap_, LV_ALIGN_CENTER, 0, sw_state_ ? 16 : -16);
        }
        if (sw_cap_lbl_) lv_label_set_text(sw_cap_lbl_, sw_state_ ? "ON" : "OFF");
        if (sw_count_lbl_) lv_label_set_text_fmt(sw_count_lbl_, "%d회", sw_clicks_);
    }

    void RefreshDialUI() {
        for (int i = 0; i < 12; ++i) {
            if (!dial_dots_[i]) continue;
            bool cur = (i == dial_pos_);
            bool trail = (i == (dial_pos_ + 11) % 12);
            int sz = cur ? 24 : (trail ? 16 : 12);
            lv_obj_set_size(dial_dots_[i], sz, sz);
            lv_obj_set_style_bg_color(dial_dots_[i],
                                      lv_color_hex(cur ? 0xFFD166 : (trail ? 0x5CE1FF : 0x334155)), 0);
        }
        if (dial_center_lbl_) {
            lv_label_set_text_fmt(dial_center_lbl_, "%d", dial_pos_ + 1);
        }
    }

    void SpawnRipple(int x, int y) {
        RippleSlot& slot = ripples_[ripple_next_ % 3];
        ripple_next_ = (ripple_next_ + 1) % 3;
        slot.x = x;
        slot.y = y;
        slot.radius = 24;
        slot.active = true;

        static const uint32_t kRippleCols[3] = {0x5CE1FF, 0xFF6B9D, 0x4ADE80};
        int zone = (x < 160) ? 0 : (x > 306 ? 2 : 1);
        if (slot.obj) {
            lv_obj_set_style_border_color(slot.obj, lv_color_hex(kRippleCols[zone]), 0);
            lv_obj_set_style_border_opa(slot.obj, LV_OPA_COVER, 0);
            lv_obj_set_size(slot.obj, slot.radius * 2, slot.radius * 2);
            lv_obj_set_pos(slot.obj, slot.x - slot.radius, slot.y - slot.radius);
            lv_obj_remove_flag(slot.obj, LV_OBJ_FLAG_HIDDEN);
        }
        if (zone == 0) PlaySfxAsync(kSfxKalimba1View());
        else if (zone == 1) PlaySfxAsync(kSfxKalimba2View());
        else PlaySfxAsync(kSfxKalimba3View());
    }

    // ===== Crosshair & Gravitysphere Visuals =====
    void ApplyCrosshairPalette() {
        static const uint32_t kPalettes[4] = {0x5CE1FF, 0x4ADE80, 0xFFD166, 0xFF6B6B};
        uint32_t c = kPalettes[ch_palette_idx_ % 4];
        if (ch_ring_outer_) lv_obj_set_style_border_color(ch_ring_outer_, lv_color_hex(c), 0);
        if (ch_ring_mid_) lv_obj_set_style_border_color(ch_ring_mid_, lv_color_hex(c), 0);
        if (ch_ring_inner_) lv_obj_set_style_border_color(ch_ring_inner_, lv_color_hex(c), 0);
        if (ch_axis_h_) lv_obj_set_style_bg_color(ch_axis_h_, lv_color_hex(c), 0);
        if (ch_axis_v_) lv_obj_set_style_bg_color(ch_axis_v_, lv_color_hex(c), 0);
        if (ch_bubble_) lv_obj_set_style_bg_color(ch_bubble_, lv_color_hex(c), 0);
    }

    void ApplyGravityColor() {
        static const uint32_t kColors[5] = {0x5CE1FF, 0xFF6B9D, 0xFFD166, 0x4ADE80, 0xA78BFA};
        uint32_t c = kColors[grav_color_idx_ % 5];
        if (grav_ring_) lv_obj_set_style_border_color(grav_ring_, lv_color_hex(c), 0);
        if (grav_ball_) lv_obj_set_style_bg_color(grav_ball_, lv_color_hex(c), 0);
    }

    // ===== Sleep Timer NVS & Battery Usage Graph Helpers =====
    void LoadSleepConfigFromNvs() {
        Settings st("wifi", false);
        sleep_enabled_ = st.GetBool("sleep_mode", true);
        int dim_sec = st.GetInt("sleep_dim_sec", -1);
        if (dim_sec >= 0 && dim_sec <= 86400) {
            sleep_dim_sec_ = dim_sec;
        } else {
            int dim_v = st.GetInt("sleep_dim_min", -1);
            sleep_dim_sec_ = (dim_v >= 0 && dim_v <= 1440) ? (dim_v * 60) : 60;
        }
        int off_v = st.GetInt("sleep_off_min", -1);
        sleep_off_min_ = (off_v >= 0 && off_v <= 1440) ? off_v : 5;
    }

    void SaveSleepConfigToNvs() {
        Settings st("wifi", true);
        st.SetBool("sleep_mode", sleep_enabled_);
        st.SetInt("sleep_dim_sec", sleep_dim_sec_);
        st.SetInt("sleep_dim_min", (sleep_dim_sec_ <= 0) ? 0 : (sleep_dim_sec_ + 59) / 60);
        st.SetInt("sleep_off_min", sleep_off_min_);
        if (on_sleep_toggle_) {
            bool en = sleep_enabled_;
            auto cb = on_sleep_toggle_;
            Application::GetInstance().Schedule([cb, en]() { cb(en); });
        }
    }

    void RecordBatterySample(bool force) {
        auto& board = Board::GetInstance();
        int batt = 0;
        bool chg = false, dischg = false;
        board.GetBatteryLevel(batt, chg, dischg);
        if (batt < 0) batt = 0;
        if (batt > 100) batt = 100;

        int64_t now_s = esp_timer_get_time() / 1000000LL;
        if (dischg) {
            if (batt_dischg_start_pct_ < 0 || batt > batt_dischg_start_pct_) {
                batt_dischg_start_pct_ = batt;
                batt_dischg_start_sec_ = now_s;
            }
        } else {
            batt_dischg_start_pct_ = -1;
            batt_dischg_start_sec_ = 0;
        }

        if (force || batt_hist_.empty()) {
            batt_hist_.push_back({static_cast<uint8_t>(batt), chg});
            if (static_cast<int>(batt_hist_.size()) > kBattBars) {
                batt_hist_.erase(batt_hist_.begin());
            }
        } else {
            batt_hist_.back().pct = static_cast<uint8_t>(batt);
            batt_hist_.back().chg = chg;
        }
    }

    void UpdateBatteryGraphUI() {
        auto& board = Board::GetInstance();
        int batt = 0;
        bool chg = false, dischg = false;
        board.GetBatteryLevel(batt, chg, dischg);
        float temp_c = 0.0f;
        bool has_temp = (pmic_ != nullptr) && pmic_->GetTemperature(temp_c);

        if (batt_stat_lbl_) {
            const char* st_txt = chg ? "충전중" : (dischg ? "사용중" : "완충");
            if (has_temp) {
                lv_label_set_text_fmt(batt_stat_lbl_, "%d%% · %s · %d°C",
                                      batt, st_txt, static_cast<int>(std::lround(temp_c)));
            } else {
                lv_label_set_text_fmt(batt_stat_lbl_, "%d%% · %s", batt, st_txt);
            }
            lv_obj_set_style_text_color(batt_stat_lbl_,
                                        lv_color_hex(chg ? 0x38BDF8 : (batt < 20 ? 0xFB7185 : 0x4ADE80)), 0);
        }

        int cnt = static_cast<int>(batt_hist_.size());
        int min_p = 100, max_p = 0;
        for (int i = 0; i < kBattBars; ++i) {
            if (!batt_bars_[i]) continue;
            // Right-align recorded samples so newest is always on the right edge
            int hist_idx = i - (kBattBars - cnt);
            if (hist_idx >= 0 && hist_idx < cnt) {
                const auto& s = batt_hist_[hist_idx];
                int p = s.pct;
                if (p < min_p) min_p = p;
                if (p > max_p) max_p = p;
                int h = std::max(6, (p * 124) / 100);
                uint32_t col = s.chg ? 0x38BDF8 : (p >= 50 ? 0x4ADE80 : (p >= 20 ? 0xFBBF24 : 0xFB7185));
                lv_obj_set_size(batt_bars_[i], 9, h);
                lv_obj_set_pos(batt_bars_[i], 22 + i * 12, 146 - h);
                lv_obj_set_style_bg_color(batt_bars_[i], lv_color_hex(col), 0);
                lv_obj_remove_flag(batt_bars_[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(batt_bars_[i], LV_OBJ_FLAG_HIDDEN);
            }
        }

        if (batt_meta_lbl_) {
            int64_t elapsed_s = (batt_dischg_start_sec_ > 0)
                                    ? (esp_timer_get_time() / 1000000LL - batt_dischg_start_sec_)
                                    : 0;
            int drop = (batt_dischg_start_pct_ >= 0) ? (batt_dischg_start_pct_ - batt) : 0;
            if (dischg && drop >= 2 && elapsed_s >= 120) {
                int rem_min = static_cast<int>((static_cast<int64_t>(batt) * elapsed_s) / (drop * 60LL));
                int rem_h = rem_min / 60;
                int rem_m = rem_min % 60;
                if (rem_h > 0) {
                    lv_label_set_text_fmt(batt_meta_lbl_, "예상 %d시간 %d분 남음", rem_h, rem_m);
                } else {
                    lv_label_set_text_fmt(batt_meta_lbl_, "예상 약 %d분 남음", rem_m);
                }
            } else if (cnt > 0) {
                int span_min = std::max(1, (cnt - 1) * 2);
                lv_label_set_text_fmt(batt_meta_lbl_, "최고 %d%% · 최저 %d%% (%d분)", max_p, min_p, span_min);
            } else {
                lv_label_set_text(batt_meta_lbl_, "기록 수집 중 (2분 간격)");
            }
        }
    }

    // ===== Settings Update (0=Main, 1=Sleep Timers, 2=Battery Graph) =====
    void UpdateSettingsUI() {
        if (settings_subpage_ < 0 || settings_subpage_ > 2) settings_subpage_ = 0;

        auto show_sub = [&](lv_obj_t* target) {
            lv_obj_t* subs[] = {set_main_box_, set_sleep_box_, set_batt_box_};
            for (lv_obj_t* b : subs) {
                if (!b) continue;
                if (b == target) lv_obj_remove_flag(b, LV_OBJ_FLAG_HIDDEN);
                else lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);
            }
        };
        if (settings_subpage_ == 0) show_sub(set_main_box_);
        else if (settings_subpage_ == 1) show_sub(set_sleep_box_);
        else show_sub(set_batt_box_);

        auto& board = Board::GetInstance();
        int bright = board.GetBacklight() ? board.GetBacklight()->brightness() : 80;
        int vol = board.GetAudioCodec() ? board.GetAudioCodec()->output_volume() : 70;
        int batt = 0;
        bool chg = false, dischg = false;
        board.GetBatteryLevel(batt, chg, dischg);
        float temp_c = 0.0f;
        bool has_temp = (pmic_ != nullptr) && pmic_->GetTemperature(temp_c);

        if (set_batt_lbl_) {
            if (has_temp) {
                int temp_int = static_cast<int>(std::lround(temp_c));
                lv_label_set_text_fmt(set_batt_lbl_, "배터리 %d%%%s · %d°C",
                                      batt, chg ? " 충전" : "", temp_int);
            } else {
                lv_label_set_text_fmt(set_batt_lbl_, "배터리 %d%%%s", batt, chg ? " 충전" : "");
            }
        }
        if (set_imu_lbl_) {
            if (imu_ && imu_->IsReady()) {
                lv_label_set_text(set_imu_lbl_, "6축 센서 정상 · 좌/우 스와이프");
            } else {
                lv_label_set_text(set_imu_lbl_, "좌/우 스와이프로 절전·배터리");
            }
        }
        if (set_bright_lbl_) lv_label_set_text_fmt(set_bright_lbl_, "밝기 %d%%", bright);
        if (set_vol_lbl_) lv_label_set_text_fmt(set_vol_lbl_, "소리 %d%%", vol);

        if (set_sleep_mode_lbl_) {
            lv_label_set_text(set_sleep_mode_lbl_, sleep_enabled_ ? "자동절전 : 켜짐" : "자동절전 : 꺼짐");
        }
        if (set_dim_lbl_) {
            if (sleep_dim_sec_ <= 0) {
                lv_label_set_text(set_dim_lbl_, "어두워짐 : 안함");
            } else if (sleep_dim_sec_ < 60) {
                lv_label_set_text_fmt(set_dim_lbl_, "어두워짐 : %d초", sleep_dim_sec_);
            } else {
                lv_label_set_text_fmt(set_dim_lbl_, "어두워짐 : %d분", sleep_dim_sec_ / 60);
            }
        }
        if (set_off_lbl_) {
            if (sleep_off_min_ <= 0) lv_label_set_text(set_off_lbl_, "자동 꺼짐 : 안함");
            else lv_label_set_text_fmt(set_off_lbl_, "자동 꺼짐 : %d분", sleep_off_min_);
        }

        if (settings_subpage_ == 2) {
            UpdateBatteryGraphUI();
        }
    }

    // ===== 1-Second Tick =====
    void OnSecondTick() {
        // Record battery history every 120 seconds (first sample immediately)
        batt_sample_sec_++;
        if (batt_hist_.empty() && batt_sample_sec_ >= 2) {
            RecordBatterySample(true);
            batt_sample_sec_ = 0;
        } else if (batt_sample_sec_ >= 120) {
            RecordBatterySample(true);
            batt_sample_sec_ = 0;
        } else if (batt_sample_sec_ % 10 == 0 && !batt_hist_.empty()) {
            RecordBatterySample(false);
        }
        if (active_app_ == kAppSettings && settings_subpage_ == 2 && (batt_sample_sec_ % 5 == 0)) {
            UpdateBatteryGraphUI();
        }
        if (active_app_ == kAppNone && top_page_ == kPageClock) {
            UpdateClockUI();
        }
        if (IsQuickOpen()) {
            RefreshQuickPanelUI();
        }
        if (poke_active_ && (esp_timer_get_time() - last_poke_us_ > 3500000LL)) {
            ClearNativePokeOverlay();
        }

        // Native Timer Countdown
        if (timer_running_ && timer_remain_sec_ > 0) {
            timer_remain_sec_--;
            if (timer_remain_sec_ == 0) {
                timer_running_ = false;
                timer_done_ = true;
                timer_ring_tick_ = 4;
                OpenApp(kAppTimer, false);
                Application::GetInstance().Schedule([]() {
                    if (auto* bl = Board::GetInstance().GetBacklight()) bl->SetBrightness(100);
                    Application::GetInstance().PlaySound(Lang::Sounds::OGG_EXCLAMATION);
                });
            }
            if (active_app_ == kAppTimer) UpdateTimerUI();
        } else if (timer_done_ && timer_ring_tick_ > 0) {
            timer_ring_tick_--;
            if (timer_ring_tick_ % 2 == 0) {
                PlaySfxAsync(Lang::Sounds::OGG_EXCLAMATION);
            }
        }

        // Native Hardware Alarm Check (works offline too!)
        time_t now = time(nullptr);
        struct tm tm_now;
        localtime_r(&now, &tm_now);
        if (alarm_enabled_ && !alarm_ringing_ && tm_now.tm_year + 1900 >= 2024) {
            int cur_min_key = tm_now.tm_hour * 60 + tm_now.tm_min;
            if (tm_now.tm_hour == alarm_hour_ && tm_now.tm_min == alarm_min_ && cur_min_key != alarm_last_fired_min_) {
                alarm_last_fired_min_ = cur_min_key;
                alarm_ringing_ = true;
                alarm_ring_tick_ = 0;
                OpenApp(kAppAlarm, false);
                Application::GetInstance().Schedule([]() {
                    if (auto* bl = Board::GetInstance().GetBacklight()) bl->SetBrightness(100);
                    Application::GetInstance().PlaySound(Lang::Sounds::OGG_EXCLAMATION);
                });
            }
        }
        if (alarm_ringing_) {
            alarm_ring_tick_++;
            if (alarm_ring_tick_ % 2 == 0 && alarm_ring_tick_ <= 60) {
                PlaySfxAsync(Lang::Sounds::OGG_EXCLAMATION);
            }
            if (alarm_ring_tick_ > 60) {
                alarm_ringing_ = false;
                UpdateAlarmUI();
            }
        }
    }

    // ===== 30fps Animation & 6-Axis IMU Tick =====
    void OnAnimTick() {
        // 0) Poll AXP2101 upper PWR button short-press every 250ms (serialized on LVGL thread with IMU I2C)
        if (++pwr_poll_div_ >= 2) {
            pwr_poll_div_ = 0;
            if (pmic_ && pmic_->ConsumePowerShortPress()) {
                if (on_pwr_short_press_) {
                    auto cb = on_pwr_short_press_;
                    Application::GetInstance().Schedule([cb]() { cb(); });
                }
            }
        }
        // Skip UI animations while screen is manually locked off
        if (touch_locked_) {
            return;
        }

        // 1) Zen Ripple Pond animation
        if (active_app_ == kAppFidget && fidget_toy_ == kFidgetRipple) {
            for (int i = 0; i < 3; ++i) {
                RippleSlot& r = ripples_[i];
                if (!r.active || !r.obj) continue;
                r.radius += 9;
                if (r.radius >= 150) {
                    r.active = false;
                    lv_obj_add_flag(r.obj, LV_OBJ_FLAG_HIDDEN);
                } else {
                    int opa = 255 - (r.radius * 255) / 150;
                    lv_obj_set_size(r.obj, r.radius * 2, r.radius * 2);
                    lv_obj_set_pos(r.obj, r.x - r.radius, r.y - r.radius);
                    lv_obj_set_style_border_opa(r.obj, static_cast<lv_opa_t>(std::max(0, opa)), 0);
                }
            }
            return;
        }

        if (imu_ == nullptr || !imu_->IsReady()) return;
        float ax = 0.0f, ay = 0.0f, az = 1.0f;
        if (!imu_->ReadAccel(ax, ay, az)) return;

        // 2) Crosshair 6-axis level
        if (active_app_ == kAppCrosshair && ch_bubble_) {
            float tx = std::max(-1.0f, std::min(1.0f, ax));
            float ty = std::max(-1.0f, std::min(1.0f, ay));
            lv_obj_align(ch_bubble_, LV_ALIGN_CENTER, static_cast<int>(tx * 135.0f), static_cast<int>(ty * 135.0f));
            int deg_x = static_cast<int>(std::atan2(ax, std::sqrt(ay * ay + az * az)) * 57.2958f);
            int deg_y = static_cast<int>(std::atan2(ay, std::sqrt(ax * ax + az * az)) * 57.2958f);
            bool level = (std::abs(deg_x) <= 3 && std::abs(deg_y) <= 3);
            if (level) {
                lv_obj_set_style_bg_color(ch_bubble_, lv_color_hex(0x4ADE80), 0);
            } else {
                static const uint32_t kPalettes[4] = {0x5CE1FF, 0x4ADE80, 0xFFD166, 0xFF6B6B};
                lv_obj_set_style_bg_color(ch_bubble_, lv_color_hex(kPalettes[ch_palette_idx_ % 4]), 0);
            }
            if (ch_angle_lbl_) {
                lv_label_set_text_fmt(ch_angle_lbl_, level ? "수평! (%d°, %d°)" : "X %d°  Y %d°", deg_x, deg_y);
            }
            return;
        }

        // 3) Fidget Gravity Ball + Wall Bounce SFX
        if (active_app_ == kAppFidget && fidget_toy_ == kFidgetGravity && grav_ball_) {
            grav_vx_ = (grav_vx_ + ax * 4.2f) * 0.94f;
            grav_vy_ = (grav_vy_ + ay * 4.2f) * 0.94f;
            grav_x_ += grav_vx_;
            grav_y_ += grav_vy_;
            constexpr float kMaxR = 148.0f;
            float dist = std::sqrt(grav_x_ * grav_x_ + grav_y_ * grav_y_);
            if (dist > kMaxR && dist > 0.001f) {
                float nx = grav_x_ / dist;
                float ny = grav_y_ / dist;
                grav_x_ = nx * kMaxR;
                grav_y_ = ny * kMaxR;
                float dot = grav_vx_ * nx + grav_vy_ * ny;
                if (dot > 0.0f) {
                    if (dot > 3.2f) {
                        int64_t now = esp_timer_get_time();
                        if (now - last_bounce_sfx_us_ > 200000LL) {
                            last_bounce_sfx_us_ = now;
                            PlaySfxAsync(kSfxBounceView());
                        }
                    }
                    grav_vx_ -= 1.65f * dot * nx;
                    grav_vy_ -= 1.65f * dot * ny;
                }
            }
            lv_obj_align(grav_ball_, LV_ALIGN_CENTER, static_cast<int>(grav_x_), static_cast<int>(grav_y_));
            return;
        }

        // 4) Home Companion Shake Reaction (works offline too!)
        if (active_app_ == kAppNone && top_page_ == kPageHome && !IsQuickOpen() && !IsFlashlightOpen() && !IsCardOpen()) {
            float mag = std::sqrt(ax * ax + ay * ay + az * az);
            int64_t now = esp_timer_get_time();
            if (mag > 2.15f && (now - last_shake_us_ > 2800000LL) && CanNativeInteract()) {
                last_shake_us_ = now;
                int pick = static_cast<int>((now / 97) % 3);
                TriggerNativeReaction(pick == 2 ? "angry" : "shocked", kSfxShakeView());
            }
        }
    }

    // ===== UI Builders =====
    void BuildHomePettingOverlay(lv_obj_t* screen) {
        home_touch_layer_ = lv_obj_create(screen);
        lv_obj_remove_style_all(home_touch_layer_);
        lv_obj_set_size(home_touch_layer_, LV_HOR_RES, LV_VER_RES);
        lv_obj_align(home_touch_layer_, LV_ALIGN_CENTER, 0, 0);
        lv_obj_add_flag(home_touch_layer_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(home_touch_layer_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_add_event_cb(home_touch_layer_, HomeTouchCb, LV_EVENT_SHORT_CLICKED, this);
    }

    void BuildClockPanel(lv_obj_t* screen) {
        clock_panel_ = lv_obj_create(screen);
        MakeFullscreenPanel(clock_panel_, 0x000000);
        lv_obj_add_flag(clock_panel_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(clock_panel_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 300000) return;
            self->clock_digital_mode_ = !self->clock_digital_mode_;
            if (self->clock_digital_mode_) {
                lv_obj_add_flag(self->clock_analog_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(self->clock_digital_box_, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_remove_flag(self->clock_analog_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(self->clock_digital_box_, LV_OBJ_FLAG_HIDDEN);
            }
            self->UpdateClockUI();
        }, LV_EVENT_SHORT_CLICKED, this);

        lv_obj_t* bezel = lv_obj_create(clock_panel_);
        lv_obj_set_size(bezel, 444, 444);
        lv_obj_set_style_radius(bezel, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(bezel, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(bezel, 4, 0);
        lv_obj_set_style_border_color(bezel, lv_color_hex(0x1E3A5F), 0);
        lv_obj_remove_flag(bezel, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(bezel, LV_ALIGN_CENTER, 0, 0);

        clock_analog_box_ = lv_obj_create(clock_panel_);
        lv_obj_remove_style_all(clock_analog_box_);
        lv_obj_set_size(clock_analog_box_, LV_HOR_RES, LV_VER_RES);
        lv_obj_remove_flag(clock_analog_box_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(clock_analog_box_, LV_ALIGN_CENTER, 0, 0);

        constexpr float kPi = 3.14159265f;
        for (int i = 0; i < 12; ++i) {
            float ang = (i * 30.0f - 90.0f) * kPi / 180.0f;
            bool major = (i % 3 == 0);
            lv_obj_t* dot = lv_obj_create(clock_analog_box_);
            lv_obj_remove_style_all(dot);
            int sz = major ? 12 : 6;
            lv_obj_set_size(dot, sz, sz);
            lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(dot, lv_color_hex(major ? 0x5CE1FF : 0x475569), 0);
            lv_obj_align(dot, LV_ALIGN_CENTER,
                         static_cast<int>(cosf(ang) * 196.0f), static_cast<int>(sinf(ang) * 196.0f));
        }

        clock_analog_date_lbl_ = lv_label_create(clock_analog_box_);
        lv_obj_set_style_text_color(clock_analog_date_lbl_, lv_color_hex(0x93C5FD), 0);
        lv_obj_align(clock_analog_date_lbl_, LV_ALIGN_CENTER, 0, -76);

        clock_analog_mini_lbl_ = lv_label_create(clock_analog_box_);
        lv_obj_set_style_text_color(clock_analog_mini_lbl_, lv_color_hex(0xCBD5E1), 0);
        lv_obj_align(clock_analog_mini_lbl_, LV_ALIGN_CENTER, 0, 88);

        auto make_hand = [&](int width, uint32_t color) -> lv_obj_t* {
            lv_obj_t* ln = lv_line_create(clock_analog_box_);
            lv_obj_set_size(ln, LV_HOR_RES, LV_VER_RES);
            lv_obj_align(ln, LV_ALIGN_TOP_LEFT, 0, 0);
            lv_obj_set_style_line_width(ln, width, 0);
            lv_obj_set_style_line_color(ln, lv_color_hex(color), 0);
            lv_obj_set_style_line_rounded(ln, true, 0);
            lv_obj_remove_flag(ln, LV_OBJ_FLAG_CLICKABLE);
            return ln;
        };
        clock_hour_line_ = make_hand(10, 0xFFFFFF);
        clock_min_line_ = make_hand(7, 0x5CE1FF);
        clock_sec_line_ = make_hand(3, 0xFF6B9D);

        lv_obj_t* hub = lv_obj_create(clock_analog_box_);
        lv_obj_remove_style_all(hub);
        lv_obj_set_size(hub, 18, 18);
        lv_obj_set_style_radius(hub, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(hub, lv_color_hex(0xFF6B9D), 0);
        lv_obj_set_style_bg_opa(hub, LV_OPA_COVER, 0);
        lv_obj_align(hub, LV_ALIGN_CENTER, 0, 0);

        clock_digital_box_ = lv_obj_create(clock_panel_);
        lv_obj_remove_style_all(clock_digital_box_);
        lv_obj_set_size(clock_digital_box_, LV_HOR_RES, LV_VER_RES);
        lv_obj_remove_flag(clock_digital_box_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(clock_digital_box_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_align(clock_digital_box_, LV_ALIGN_CENTER, 0, 0);

        clock_dig_date_lbl_ = lv_label_create(clock_digital_box_);
        lv_obj_set_style_text_color(clock_dig_date_lbl_, lv_color_hex(0x93C5FD), 0);
        lv_obj_align(clock_dig_date_lbl_, LV_ALIGN_CENTER, 0, -96);

        clock_dig_time_lbl_ = lv_label_create(clock_digital_box_);
        lv_obj_set_style_text_color(clock_dig_time_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(clock_dig_time_lbl_, LV_ALIGN_CENTER, 0, -24);

        clock_dig_sec_lbl_ = lv_label_create(clock_digital_box_);
        lv_obj_set_style_text_color(clock_dig_sec_lbl_, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(clock_dig_sec_lbl_, LV_ALIGN_CENTER, 0, 32);

        clock_dig_weather_lbl_ = lv_label_create(clock_digital_box_);
        lv_obj_set_style_text_color(clock_dig_weather_lbl_, lv_color_hex(0xCBD5E1), 0);
        lv_obj_align(clock_dig_weather_lbl_, LV_ALIGN_CENTER, 0, 96);

        lv_obj_t* dots = lv_label_create(clock_panel_);
        lv_label_set_text(dots, "○  ●  ○");
        lv_obj_set_style_text_color(dots, lv_color_hex(0x64748B), 0);
        lv_obj_align(dots, LV_ALIGN_BOTTOM_MID, 0, -24);

        lv_obj_add_flag(clock_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    void BuildLauncherPanel(lv_obj_t* screen) {
        launcher_panel_ = lv_obj_create(screen);
        MakeFullscreenPanel(launcher_panel_, 0x05070D);

        lv_obj_t* hdr = lv_label_create(launcher_panel_);
        lv_label_set_text(hdr, "앱 목록");
        lv_obj_set_style_text_color(hdr, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(hdr, LV_ALIGN_TOP_MID, 0, 30);

        struct AppTile {
            const char* name;
            uint32_t bg;
            uint32_t border;
            int app_id;  // >0 NativeApp, -1 Home Poke, -2 Coupang Card
        };
        static const AppTile kTiles[9] = {
            {"날씨",   0x0C3559, 0x38BDF8, kAppWeather},
            {"메모",   0x282159, 0x818CF8, kAppSchedule},
            {"알람",   0x591C2B, 0xFB7185, kAppAlarm},
            {"타이머", 0x0D4542, 0x2DD4BF, kAppTimer},
            {"계산기", 0x52360D, 0xFBBF24, kAppCalc},
            {"수평계", 0x0B3D4F, 0x5CE1FF, kAppCrosshair},
            {"피젯",   0x3A1D5C, 0xC084FC, kAppFidget},
            {"주식",   0x3B1224, 0xFB7185, kAppStock},
            {"쇼핑",   0x0E3A5C, 0x60A5FA, -2},
        };

        for (int i = 0; i < 9; ++i) {
            int row = i / 3;
            int col = i % 3;
            int x_off = (col - 1) * 102;
            int y_off = (row - 1) * 98 + 4;

            lv_obj_t* tile = lv_button_create(launcher_panel_);
            lv_obj_set_size(tile, 88, 84);
            lv_obj_set_style_radius(tile, 26, 0);
            lv_obj_set_style_bg_color(tile, lv_color_hex(kTiles[i].bg), 0);
            lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(tile, 2, 0);
            lv_obj_set_style_border_color(tile, lv_color_hex(kTiles[i].border), 0);
            lv_obj_set_style_shadow_width(tile, 0, 0);
            lv_obj_add_flag(tile, LV_OBJ_FLAG_GESTURE_BUBBLE);
            lv_obj_align(tile, LV_ALIGN_CENTER, x_off, y_off);

            lv_obj_t* lbl = lv_label_create(tile);
            lv_label_set_text(lbl, kTiles[i].name);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
            lv_obj_center(lbl);

            int target_id = kTiles[i].app_id;
            lv_obj_set_user_data(tile, reinterpret_cast<void*>(static_cast<intptr_t>(target_id)));
            lv_obj_add_event_cb(tile, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
                int id = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                if (id == -1) {
                    self->GoToTopPage(kPageHome);
                    self->TriggerNativeReaction("winking", kSfxNoseView());
                } else if (id == -2) {
                    self->OpenApp(kAppCoupang, true);
                } else {
                    self->OpenApp(static_cast<NativeApp>(id));
                }
            }, LV_EVENT_CLICKED, this);
        }

        lv_obj_t* dots = lv_label_create(launcher_panel_);
        lv_label_set_text(dots, "○  ○  ●");
        lv_obj_set_style_text_color(dots, lv_color_hex(0x64748B), 0);
        lv_obj_align(dots, LV_ALIGN_BOTTOM_MID, 0, -24);

        lv_obj_add_flag(launcher_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    void BuildFidgetHubView(lv_obj_t* parent) {
        fidget_title_lbl_ = lv_label_create(parent);
        lv_label_set_text(fidget_title_lbl_, "뽁뽁이");
        lv_obj_set_style_text_color(fidget_title_lbl_, lv_color_hex(0xC084FC), 0);
        lv_obj_align(fidget_title_lbl_, LV_ALIGN_TOP_MID, 0, 26);

        fidget_dots_lbl_ = lv_label_create(parent);
        lv_label_set_text(fidget_dots_lbl_, "● ○ ○ ○ ○");
        lv_obj_set_style_text_color(fidget_dots_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(fidget_dots_lbl_, LV_ALIGN_BOTTOM_MID, 0, -24);

        auto make_sub = [&]() -> lv_obj_t* {
            lv_obj_t* p = lv_obj_create(parent);
            lv_obj_remove_style_all(p);
            lv_obj_set_size(p, LV_HOR_RES, 356);
            lv_obj_align(p, LV_ALIGN_CENTER, 0, 0);
            lv_obj_add_flag(p, LV_OBJ_FLAG_GESTURE_BUBBLE);
            lv_obj_add_flag(p, LV_OBJ_FLAG_HIDDEN);
            return p;
        };

        // ---- Toy 0: Bubble Pop (7 circular glossy bubbles) ----
        fidget_panels_[kFidgetBubble] = make_sub();
        constexpr float kPi = 3.14159265f;
        for (int i = 0; i < 7; ++i) {
            int bx = 0, by = 0;
            if (i > 0) {
                float ang = ((i - 1) * 60.0f - 90.0f) * kPi / 180.0f;
                bx = static_cast<int>(cosf(ang) * 104.0f);
                by = static_cast<int>(sinf(ang) * 104.0f);
            }
            lv_obj_t* b = lv_button_create(fidget_panels_[kFidgetBubble]);
            lv_obj_set_size(b, 82, 82);
            lv_obj_set_style_radius(b, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_border_width(b, 3, 0);
            lv_obj_set_style_shadow_width(b, 0, 0);
            lv_obj_add_flag(b, LV_OBJ_FLAG_GESTURE_BUBBLE);
            lv_obj_align(b, LV_ALIGN_CENTER, bx, by);
            lv_obj_set_user_data(b, reinterpret_cast<void*>(static_cast<intptr_t>(i)));
            lv_obj_add_event_cb(b, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
                int idx = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                if (idx < 0 || idx >= 7) return;
                if (!self->bubble_popped_[idx]) {
                    self->bubble_popped_[idx] = true;
                    bool all_done = true;
                    for (int k = 0; k < 7; ++k) if (!self->bubble_popped_[k]) all_done = false;
                    if (all_done) {
                        PlaySfxAsync(kSfxBubbleDoneView());
                        for (int k = 0; k < 7; ++k) self->bubble_popped_[k] = false;
                    } else {
                        PlaySfxAsync(kSfxBubblePopView());
                    }
                    self->RefreshBubblesUI();
                } else {
                    // Tapping popped bubble brings it back with a tiny click
                    self->bubble_popped_[idx] = false;
                    PlaySfxAsync(kSfxDialTickView());
                    self->RefreshBubblesUI();
                }
            }, LV_EVENT_CLICKED, this);
            bubble_btns_[i] = b;
        }
        RefreshBubblesUI();

        // ---- Toy 1: Mechanical Click Switch ----
        fidget_panels_[kFidgetSwitch] = make_sub();
        sw_outer_btn_ = lv_button_create(fidget_panels_[kFidgetSwitch]);
        lv_obj_set_size(sw_outer_btn_, 168, 210);
        lv_obj_set_style_radius(sw_outer_btn_, 44, 0);
        lv_obj_set_style_border_width(sw_outer_btn_, 4, 0);
        lv_obj_set_style_shadow_width(sw_outer_btn_, 0, 0);
        lv_obj_add_flag(sw_outer_btn_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(sw_outer_btn_, LV_ALIGN_CENTER, 0, -16);
        lv_obj_add_event_cb(sw_outer_btn_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
            self->sw_state_ = !self->sw_state_;
            self->sw_clicks_++;
            PlaySfxAsync(self->sw_state_ ? kSfxClickOnView() : kSfxClickOffView());
            self->RefreshSwitchUI();
        }, LV_EVENT_CLICKED, this);

        sw_cap_ = lv_obj_create(sw_outer_btn_);
        lv_obj_remove_style_all(sw_cap_);
        lv_obj_set_size(sw_cap_, 124, 118);
        lv_obj_set_style_radius(sw_cap_, 32, 0);
        lv_obj_set_style_bg_opa(sw_cap_, LV_OPA_COVER, 0);
        lv_obj_remove_flag(sw_cap_, LV_OBJ_FLAG_CLICKABLE);
        sw_cap_lbl_ = lv_label_create(sw_cap_);
        lv_obj_set_style_text_color(sw_cap_lbl_, lv_color_hex(0x0B0F1A), 0);
        lv_obj_center(sw_cap_lbl_);

        sw_count_lbl_ = lv_label_create(fidget_panels_[kFidgetSwitch]);
        lv_obj_set_style_text_color(sw_count_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(sw_count_lbl_, LV_ALIGN_BOTTOM_MID, 0, -12);
        RefreshSwitchUI();

        // ---- Toy 2: Rotary Click Dial (12 detents) ----
        fidget_panels_[kFidgetDial] = make_sub();
        lv_obj_t* dial_ring = lv_obj_create(fidget_panels_[kFidgetDial]);
        lv_obj_remove_style_all(dial_ring);
        lv_obj_set_size(dial_ring, 290, 290);
        lv_obj_set_style_radius(dial_ring, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_width(dial_ring, 3, 0);
        lv_obj_set_style_border_color(dial_ring, lv_color_hex(0x1E293B), 0);
        lv_obj_remove_flag(dial_ring, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(dial_ring, LV_ALIGN_CENTER, 0, 0);

        for (int i = 0; i < 12; ++i) {
            float ang = (i * 30.0f - 90.0f) * kPi / 180.0f;
            lv_obj_t* d = lv_obj_create(fidget_panels_[kFidgetDial]);
            lv_obj_remove_style_all(d);
            lv_obj_set_size(d, 14, 14);
            lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
            lv_obj_remove_flag(d, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_align(d, LV_ALIGN_CENTER,
                         static_cast<int>(cosf(ang) * 145.0f), static_cast<int>(sinf(ang) * 145.0f));
            dial_dots_[i] = d;
        }
        lv_obj_t* dial_btn = CreateRoundToggle(fidget_panels_[kFidgetDial], "1", 142, 0x0F172A, 0x5CE1FF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
            self->dial_pos_ = (self->dial_pos_ + 1) % 12;
            if (self->dial_pos_ == 0) {
                self->dial_turns_++;
                PlaySfxAsync(kSfxBubbleDoneView());
            } else {
                PlaySfxAsync(kSfxDialTickView());
            }
            self->RefreshDialUI();
        }, this, &dial_center_lbl_);
        lv_obj_align(dial_btn, LV_ALIGN_CENTER, 0, 0);
        RefreshDialUI();

        // ---- Toy 3: Zen Ripple Pond ----
        fidget_panels_[kFidgetRipple] = make_sub();
        lv_obj_add_flag(fidget_panels_[kFidgetRipple], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(fidget_panels_[kFidgetRipple], [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
            lv_indev_t* indev = lv_indev_active();
            if (!indev) return;
            lv_point_t pt;
            lv_indev_get_point(indev, &pt);
            int local_y = std::max(20, std::min(336, static_cast<int>(pt.y) - 55));
            self->SpawnRipple(static_cast<int>(pt.x), local_y);
        }, LV_EVENT_SHORT_CLICKED, this);

        lv_obj_t* rip_hint = lv_label_create(fidget_panels_[kFidgetRipple]);
        lv_label_set_text(rip_hint, "화면을 톡톡 눌러봐");
        lv_obj_set_style_text_color(rip_hint, lv_color_hex(0x475569), 0);
        lv_obj_align(rip_hint, LV_ALIGN_CENTER, 0, 0);

        for (int i = 0; i < 3; ++i) {
            lv_obj_t* rg = lv_obj_create(fidget_panels_[kFidgetRipple]);
            lv_obj_remove_style_all(rg);
            lv_obj_set_size(rg, 40, 40);
            lv_obj_set_style_radius(rg, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_border_width(rg, 4, 0);
            lv_obj_remove_flag(rg, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_flag(rg, LV_OBJ_FLAG_HIDDEN);
            ripples_[i].obj = rg;
            ripples_[i].active = false;
        }

        // ---- Toy 4: Gravity Ball (6-Axis + Bounce SFX) ----
        fidget_panels_[kFidgetGravity] = make_sub();
        lv_obj_add_flag(fidget_panels_[kFidgetGravity], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(fidget_panels_[kFidgetGravity], [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
            self->grav_color_idx_ = (self->grav_color_idx_ + 1) % 5;
            PlaySfxAsync(kSfxDialTickView());
            self->ApplyGravityColor();
        }, LV_EVENT_SHORT_CLICKED, this);

        grav_ring_ = lv_obj_create(fidget_panels_[kFidgetGravity]);
        lv_obj_remove_style_all(grav_ring_);
        lv_obj_set_size(grav_ring_, 344, 344);
        lv_obj_set_style_radius(grav_ring_, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_width(grav_ring_, 5, 0);
        lv_obj_set_style_border_opa(grav_ring_, LV_OPA_70, 0);
        lv_obj_remove_flag(grav_ring_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(grav_ring_, LV_ALIGN_CENTER, 0, 0);

        grav_ball_ = lv_obj_create(fidget_panels_[kFidgetGravity]);
        lv_obj_remove_style_all(grav_ball_);
        lv_obj_set_size(grav_ball_, 46, 46);
        lv_obj_set_style_radius(grav_ball_, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(grav_ball_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(grav_ball_, 4, 0);
        lv_obj_set_style_border_color(grav_ball_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_remove_flag(grav_ball_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(grav_ball_, LV_ALIGN_CENTER, 0, 0);
        ApplyGravityColor();
    }

    void BuildAppPanel(lv_obj_t* screen) {
        app_panel_ = lv_obj_create(screen);
        MakeFullscreenPanel(app_panel_, 0x000000);

        auto make_view = [&](uint32_t bg = 0x000000) -> lv_obj_t* {
            lv_obj_t* v = lv_obj_create(app_panel_);
            MakeFullscreenPanel(v, bg);
            lv_obj_add_flag(v, LV_OBJ_FLAG_HIDDEN);
            return v;
        };

        // ---- 1. Weather (0ms Swipe: Today <-> 7-Day Weekly Forecast) ----
        app_weather_view_ = make_view(0x061024);

        // Subpage 0: Today
        weather_today_box_ = lv_obj_create(app_weather_view_);
        MakeFullscreenPanel(weather_today_box_, 0x061024);

        weather_city_lbl_ = lv_label_create(weather_today_box_);
        lv_obj_set_style_text_color(weather_city_lbl_, lv_color_hex(0x93C5FD), 0);
        lv_obj_align(weather_city_lbl_, LV_ALIGN_TOP_MID, 0, 38);

        weather_temp_lbl_ = lv_label_create(weather_today_box_);
        lv_obj_set_style_text_color(weather_temp_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(weather_temp_lbl_, LV_ALIGN_TOP_MID, 0, 92);

        weather_desc_lbl_ = lv_label_create(weather_today_box_);
        lv_obj_set_style_text_color(weather_desc_lbl_, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(weather_desc_lbl_, LV_ALIGN_TOP_MID, 0, 146);

        lv_obj_t* wcard = lv_obj_create(weather_today_box_);
        lv_obj_set_size(wcard, 320, 98);
        lv_obj_set_style_radius(wcard, 22, 0);
        lv_obj_set_style_bg_color(wcard, lv_color_hex(0x112240), 0);
        lv_obj_set_style_border_width(wcard, 2, 0);
        lv_obj_set_style_border_color(wcard, lv_color_hex(0x1E3A5F), 0);
        lv_obj_add_flag(wcard, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(wcard, LV_ALIGN_CENTER, 0, 22);
        weather_detail_lbl_ = lv_label_create(wcard);
        lv_obj_set_style_text_align(weather_detail_lbl_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(weather_detail_lbl_, lv_color_hex(0xE2E8F0), 0);
        lv_obj_center(weather_detail_lbl_);

        lv_obj_t* wwk_btn = CreatePillBtn(weather_today_box_, "주간 예보", 140, 46, 0x0F766E, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->weather_subpage_ = 1;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateWeatherUI();
        }, this);
        lv_obj_align(wwk_btn, LV_ALIGN_TOP_MID, -74, 334);

        lv_obj_t* wref = CreatePillBtn(weather_today_box_, "새로고침", 132, 46, 0x1D4ED8, 0x60A5FA, [](lv_event_t* e) {
            PlaySfxAsync(kSfxClickOnView());
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->RequestInfoRefresh(true);
        }, this);
        lv_obj_align(wref, LV_ALIGN_TOP_MID, 72, 334);

        weather_time_lbl_ = lv_label_create(weather_today_box_);
        lv_obj_set_style_text_color(weather_time_lbl_, lv_color_hex(0x64748B), 0);
        lv_obj_align(weather_time_lbl_, LV_ALIGN_BOTTOM_MID, 0, -24);

        // Subpages 1 & 2: 7-Day Weekly Forecast (4 clean single-line rows per page, zero overlap)
        weather_week_box_ = lv_obj_create(app_weather_view_);
        MakeFullscreenPanel(weather_week_box_, 0x061024);
        lv_obj_add_flag(weather_week_box_, LV_OBJ_FLAG_HIDDEN);

        weather_wk_hdr_lbl_ = lv_label_create(weather_week_box_);
        lv_obj_set_style_text_color(weather_wk_hdr_lbl_, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(weather_wk_hdr_lbl_, LV_ALIGN_TOP_MID, 0, 26);

        for (int i = 0; i < kWeatherWeekRows; ++i) {
            lv_obj_t* row = lv_obj_create(weather_week_box_);
            lv_obj_set_size(row, 326, 54);
            lv_obj_set_style_radius(row, 16, 0);
            lv_obj_set_style_bg_color(row, lv_color_hex(0x0E1E3A), 0);
            lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(row, 2, 0);
            lv_obj_set_style_border_color(row, lv_color_hex(0x1E3A5F), 0);
            lv_obj_set_style_pad_all(row, 0, 0);
            lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_add_flag(row, LV_OBJ_FLAG_GESTURE_BUBBLE);
            lv_obj_align(row, LV_ALIGN_TOP_MID, 0, 76 + i * 62);
            weather_wk_row_boxes_[i] = row;

            lv_obj_t* dl = lv_label_create(row);
            lv_obj_set_style_text_color(dl, lv_color_hex(0x93C5FD), 0);
            lv_obj_align(dl, LV_ALIGN_LEFT_MID, 14, 0);
            weather_wk_day_lbls_[i] = dl;

            lv_obj_t* sl = lv_label_create(row);
            lv_obj_set_style_text_color(sl, lv_color_hex(0xE2E8F0), 0);
            lv_obj_align(sl, LV_ALIGN_LEFT_MID, 84, 0);
            weather_wk_desc_lbls_[i] = sl;

            lv_obj_t* tl = lv_label_create(row);
            lv_obj_set_style_text_color(tl, lv_color_hex(0xFDE68A), 0);
            lv_obj_align(tl, LV_ALIGN_RIGHT_MID, -14, 0);
            weather_wk_temp_lbls_[i] = tl;
        }

        lv_obj_t* wk_today_btn = CreatePillBtn(weather_week_box_, "오늘", 110, 46, 0x1E293B, 0x64748B, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->weather_subpage_ = 0;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateWeatherUI();
        }, this);
        lv_obj_align(wk_today_btn, LV_ALIGN_TOP_MID, -68, 334);

        lv_obj_t* wk_nav_btn = CreatePillBtn(weather_week_box_, "다음 3일", 136, 46, 0x1D4ED8, 0x60A5FA, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->weather_subpage_ = (self->weather_subpage_ == 1) ? 2 : 1;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateWeatherUI();
        }, this, &weather_wk_nav_lbl_);
        lv_obj_align(wk_nav_btn, LV_ALIGN_TOP_MID, 64, 334);

        weather_wk_dots_lbl_ = lv_label_create(weather_week_box_);
        lv_obj_set_style_text_color(weather_wk_dots_lbl_, lv_color_hex(0x64748B), 0);
        lv_obj_align(weather_wk_dots_lbl_, LV_ALIGN_BOTTOM_MID, 0, -24);

        // ---- 2. Memo Pad & Schedule (0ms 2-Tab: Memo Pad <-> Schedule & Alarms) ----
        app_schedule_view_ = make_view(0x0D0A24);

        // Subpage 0: Memo Pad (2 spacious cards per page, zero overlap + 2-tap delete)
        memo_box_ = lv_obj_create(app_schedule_view_);
        MakeFullscreenPanel(memo_box_, 0x0D0A24);

        memo_hdr_lbl_ = lv_label_create(memo_box_);
        lv_label_set_text(memo_hdr_lbl_, "메모장 (0) · ● ○");
        lv_obj_set_style_text_color(memo_hdr_lbl_, lv_color_hex(0xFBBF24), 0);
        lv_obj_align(memo_hdr_lbl_, LV_ALIGN_TOP_MID, 0, 22);

        for (int i = 0; i < kMemoPerPage; ++i) {
            lv_obj_t* card = lv_obj_create(memo_box_);
            lv_obj_set_size(card, 344, 112);
            lv_obj_set_style_radius(card, 18, 0);
            lv_obj_set_style_bg_color(card, lv_color_hex(0x181538), 0);
            lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(card, 2, 0);
            lv_obj_set_style_border_color(card, lv_color_hex(0x4338CA), 0);
            lv_obj_set_style_pad_all(card, 10, 0);
            lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_add_flag(card, LV_OBJ_FLAG_GESTURE_BUBBLE);
            lv_obj_align(card, LV_ALIGN_TOP_MID, 0, 68 + i * 122);
            memo_row_boxes_[i] = card;

            lv_obj_t* wl = lv_label_create(card);
            lv_obj_set_width(wl, 232);
            lv_label_set_long_mode(wl, LV_LABEL_LONG_DOT);
            lv_obj_set_style_text_color(wl, lv_color_hex(0x38BDF8), 0);
            lv_obj_align(wl, LV_ALIGN_TOP_LEFT, 2, 0);
            memo_row_when_[i] = wl;

            lv_obj_t* dbtn = CreatePillBtn(card, "삭제", 76, 36, 0x45121B, 0xF87171, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                if (esp_timer_get_time() - self->last_gesture_us_ < 220000) return;
                int slot = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                int abs_idx = self->memo_page_ * kMemoPerPage + slot;
                if (abs_idx < 0 || abs_idx >= static_cast<int>(self->memos_.size())) return;
                if (self->memo_del_confirm_idx_ != abs_idx) {
                    self->memo_del_confirm_idx_ = abs_idx;
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateScheduleUI();
                } else {
                    std::string mid = self->memos_[abs_idx].id;
                    self->memo_del_confirm_idx_ = -1;
                    PlaySfxAsync(kSfxClickOffView());
                    self->RequestMemoDelete(mid);
                }
            }, this, &memo_row_del_lbl_[i]);
            lv_obj_set_user_data(dbtn, reinterpret_cast<void*>(static_cast<intptr_t>(i)));
            lv_obj_align(dbtn, LV_ALIGN_TOP_RIGHT, 0, -2);
            memo_row_del_[i] = dbtn;

            lv_obj_t* tl = lv_label_create(card);
            lv_obj_set_width(tl, 318);
            lv_obj_set_style_max_height(tl, 50, 0);
            lv_label_set_long_mode(tl, LV_LABEL_LONG_DOT);
            lv_obj_set_style_text_color(tl, lv_color_hex(0xFFFFFF), 0);
            lv_obj_align(tl, LV_ALIGN_BOTTOM_LEFT, 2, 0);
            memo_row_text_[i] = tl;
        }

        lv_obj_t* mp_prev = CreatePillBtn(memo_box_, "<", 56, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int pages = std::max(1, (static_cast<int>(self->memos_.size()) + kMemoPerPage - 1) / kMemoPerPage);
            self->memo_page_ = (self->memo_page_ - 1 + pages) % pages;
            self->memo_del_confirm_idx_ = -1;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateScheduleUI();
        }, this);
        lv_obj_align(mp_prev, LV_ALIGN_TOP_MID, -114, 326);

        lv_obj_t* to_sched = CreatePillBtn(memo_box_, "일정 보기", 148, 44, 0x4F46E5, 0xA5B4FC, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->sched_subpage_ = 1;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateScheduleUI();
        }, this);
        lv_obj_align(to_sched, LV_ALIGN_TOP_MID, 0, 326);

        lv_obj_t* mp_next = CreatePillBtn(memo_box_, ">", 56, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int pages = std::max(1, (static_cast<int>(self->memos_.size()) + kMemoPerPage - 1) / kMemoPerPage);
            self->memo_page_ = (self->memo_page_ + 1) % pages;
            self->memo_del_confirm_idx_ = -1;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateScheduleUI();
        }, this);
        lv_obj_align(mp_next, LV_ALIGN_TOP_MID, 114, 326);

        memo_page_lbl_ = lv_label_create(memo_box_);
        lv_obj_set_style_text_color(memo_page_lbl_, lv_color_hex(0x64748B), 0);
        lv_obj_align(memo_page_lbl_, LV_ALIGN_BOTTOM_MID, 0, -22);

        // Subpage 1: Schedule & Alarms
        sched_box_ = lv_obj_create(app_schedule_view_);
        MakeFullscreenPanel(sched_box_, 0x0D0A24);
        lv_obj_add_flag(sched_box_, LV_OBJ_FLAG_HIDDEN);

        lv_obj_t* shdr = lv_label_create(sched_box_);
        lv_label_set_text(shdr, "일정 · 알림 · ○ ●");
        lv_obj_set_style_text_color(shdr, lv_color_hex(0xC4B5FD), 0);
        lv_obj_align(shdr, LV_ALIGN_TOP_MID, 0, 34);

        schedule_date_lbl_ = lv_label_create(sched_box_);
        lv_obj_set_style_text_color(schedule_date_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(schedule_date_lbl_, LV_ALIGN_TOP_MID, 0, 74);

        lv_obj_t* scard = lv_obj_create(sched_box_);
        lv_obj_set_size(scard, 340, 194);
        lv_obj_set_style_radius(scard, 22, 0);
        lv_obj_set_style_bg_color(scard, lv_color_hex(0x181538), 0);
        lv_obj_set_style_border_width(scard, 2, 0);
        lv_obj_set_style_border_color(scard, lv_color_hex(0x4338CA), 0);
        lv_obj_add_flag(scard, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(scard, LV_ALIGN_CENTER, 0, 4);
        schedule_body_lbl_ = lv_label_create(scard);
        lv_obj_set_width(schedule_body_lbl_, 304);
        lv_label_set_long_mode(schedule_body_lbl_, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_align(schedule_body_lbl_, LV_TEXT_ALIGN_LEFT, 0);
        lv_obj_set_style_text_color(schedule_body_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(schedule_body_lbl_);

        lv_obj_t* to_memo = CreatePillBtn(sched_box_, "메모장", 128, 46, 0x52360D, 0xFBBF24, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->sched_subpage_ = 0;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateScheduleUI();
        }, this);
        lv_obj_align(to_memo, LV_ALIGN_BOTTOM_MID, -72, -46);

        lv_obj_t* sref = CreatePillBtn(sched_box_, "새로고침", 132, 46, 0x4F46E5, 0xA5B4FC, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->RequestInfoRefresh();
        }, this);
        lv_obj_align(sref, LV_ALIGN_BOTTOM_MID, 72, -46);

        // ---- 3. Alarm ----
        app_alarm_view_ = make_view(0x140812);
        lv_obj_t* ahdr = lv_label_create(app_alarm_view_);
        lv_label_set_text(ahdr, "알람");
        lv_obj_set_style_text_color(ahdr, lv_color_hex(0xFB7185), 0);
        lv_obj_align(ahdr, LV_ALIGN_TOP_MID, 0, 38);

        alarm_status_lbl_ = lv_label_create(app_alarm_view_);
        lv_obj_align(alarm_status_lbl_, LV_ALIGN_TOP_MID, 0, 80);

        alarm_time_lbl_ = lv_label_create(app_alarm_view_);
        lv_obj_set_style_text_color(alarm_time_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(alarm_time_lbl_, LV_ALIGN_CENTER, 0, -56);

        auto add_alarm_btn = [&](const char* txt, int x_off, int y_off, int dh, int dm) {
            lv_obj_t* b = CreatePillBtn(app_alarm_view_, txt, 84, 48, 0x2D1624, 0xFB7185, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                int packed = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                int dh_v = (packed >> 8) - 10;
                int dm_v = (packed & 0xFF) - 60;
                self->alarm_hour_ = (self->alarm_hour_ + dh_v + 24) % 24;
                self->alarm_min_ = (self->alarm_min_ + dm_v + 60) % 60;
                self->alarm_last_fired_min_ = -1;
                PlaySfxAsync(kSfxDialTickView());
                self->UpdateAlarmUI();
            }, this);
            int packed = ((dh + 10) << 8) | ((dm + 60) & 0xFF);
            lv_obj_set_user_data(b, reinterpret_cast<void*>(static_cast<intptr_t>(packed)));
            lv_obj_align(b, LV_ALIGN_CENTER, x_off, y_off);
        };
        add_alarm_btn("시+", -104, 10, +1, 0);
        add_alarm_btn("시-", -104, 68, -1, 0);
        add_alarm_btn("분+",  104, 10, 0, +5);
        add_alarm_btn("분-",  104, 68, 0, -5);

        alarm_switch_ = lv_switch_create(app_alarm_view_);
        lv_obj_set_size(alarm_switch_, 96, 48);
        lv_obj_set_style_bg_color(
            alarm_switch_, lv_color_hex(0xFB7185),
            static_cast<lv_style_selector_t>(LV_PART_INDICATOR) |
                static_cast<lv_style_selector_t>(LV_STATE_CHECKED));
        lv_obj_align(alarm_switch_, LV_ALIGN_CENTER, 0, 38);
        lv_obj_add_event_cb(alarm_switch_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->alarm_enabled_ = lv_obj_has_state(lv_event_get_target_obj(e), LV_STATE_CHECKED);
            self->alarm_ringing_ = false;
            self->alarm_last_fired_min_ = -1;
            PlaySfxAsync(self->alarm_enabled_ ? kSfxClickOnView() : kSfxClickOffView());
            self->UpdateAlarmUI();
        }, LV_EVENT_VALUE_CHANGED, this);

        alarm_stop_btn_ = CreatePillBtn(app_alarm_view_, "알람 끄기", 190, 52, 0xDC2626, 0xFCA5A5, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->alarm_ringing_ = false;
            self->UpdateAlarmUI();
        }, this);
        lv_obj_align(alarm_stop_btn_, LV_ALIGN_BOTTOM_MID, 0, -44);
        lv_obj_add_flag(alarm_stop_btn_, LV_OBJ_FLAG_HIDDEN);

        // ---- 4. Timer ----
        app_timer_view_ = make_view(0x041214);
        timer_arc_ = lv_arc_create(app_timer_view_);
        lv_obj_set_size(timer_arc_, 432, 432);
        lv_arc_set_rotation(timer_arc_, 270);
        lv_arc_set_bg_angles(timer_arc_, 0, 360);
        lv_arc_set_range(timer_arc_, 0, 100);
        lv_arc_set_value(timer_arc_, 100);
        lv_obj_remove_style(timer_arc_, nullptr, LV_PART_KNOB);
        lv_obj_remove_flag(timer_arc_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_width(timer_arc_, 12, LV_PART_MAIN);
        lv_obj_set_style_arc_width(timer_arc_, 12, LV_PART_INDICATOR);
        lv_obj_set_style_arc_color(timer_arc_, lv_color_hex(0x16333B), LV_PART_MAIN);
        lv_obj_set_style_arc_color(timer_arc_, lv_color_hex(0x38BDF8), LV_PART_INDICATOR);
        lv_obj_align(timer_arc_, LV_ALIGN_CENTER, 0, 0);

        lv_obj_t* thdr = lv_label_create(app_timer_view_);
        lv_label_set_text(thdr, "타이머");
        lv_obj_set_style_text_color(thdr, lv_color_hex(0x5EEAD4), 0);
        lv_obj_align(thdr, LV_ALIGN_TOP_MID, 0, 54);

        timer_label_ = lv_label_create(app_timer_view_);
        lv_label_set_text(timer_label_, "03 : 00");
        lv_obj_align(timer_label_, LV_ALIGN_CENTER, 0, -68);

        auto add_t_btn = [&](const char* txt, int x_off, int y_off, int w, uint32_t bg, uint32_t brd,
                             lv_event_cb_t cb, lv_obj_t** out_l = nullptr) {
            lv_obj_t* b = CreatePillBtn(app_timer_view_, txt, w, 48, bg, brd, cb, this, out_l);
            lv_obj_align(b, LV_ALIGN_CENTER, x_off, y_off);
        };
        add_t_btn("+1분", -104, 8, 96, 0x16333B, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_done_ = false;
            self->timer_remain_sec_ += 60;
            if (self->timer_remain_sec_ > self->timer_total_sec_) self->timer_total_sec_ = self->timer_remain_sec_;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateTimerUI();
        });
        add_t_btn("+5분", 0, 8, 96, 0x16333B, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_done_ = false;
            self->timer_remain_sec_ += 300;
            if (self->timer_remain_sec_ > self->timer_total_sec_) self->timer_total_sec_ = self->timer_remain_sec_;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateTimerUI();
        });
        add_t_btn("+10분", 104, 8, 96, 0x16333B, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_done_ = false;
            self->timer_remain_sec_ += 600;
            if (self->timer_remain_sec_ > self->timer_total_sec_) self->timer_total_sec_ = self->timer_remain_sec_;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateTimerUI();
        });
        add_t_btn("시작", -68, 76, 128, 0x0284C7, 0x7DD3FC, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (self->timer_remain_sec_ <= 0) {
                self->timer_remain_sec_ = 60;
                self->timer_total_sec_ = 60;
            }
            self->timer_done_ = false;
            self->timer_running_ = !self->timer_running_;
            PlaySfxAsync(self->timer_running_ ? kSfxClickOnView() : kSfxClickOffView());
            self->UpdateTimerUI();
        }, &timer_start_lbl_);
        add_t_btn("초기화", 68, 76, 118, 0x3F1D28, 0xF87171, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_running_ = false;
            self->timer_done_ = false;
            self->timer_remain_sec_ = 0;
            self->timer_total_sec_ = 0;
            PlaySfxAsync(kSfxClickOffView());
            self->UpdateTimerUI();
        });

        // ---- 5. Calculator ----
        app_calc_view_ = make_view(0x05070B);
        calc_expr_lbl_ = lv_label_create(app_calc_view_);
        lv_obj_set_style_text_color(calc_expr_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(calc_expr_lbl_, LV_ALIGN_TOP_MID, 0, 34);

        calc_val_lbl_ = lv_label_create(app_calc_view_);
        lv_obj_set_width(calc_val_lbl_, 280);
        lv_obj_set_style_text_align(calc_val_lbl_, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_style_text_color(calc_val_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(calc_val_lbl_, "0");
        lv_obj_align(calc_val_lbl_, LV_ALIGN_TOP_MID, 0, 72);

        static const char* kCalcKeys[20] = {
            "C", "<", "/", "x",
            "7", "8", "9", "-",
            "4", "5", "6", "+",
            "1", "2", "3", "=",
            "0", ".", "00", "=",
        };
        for (int r = 0; r < 5; ++r) {
            int cols = (r == 4) ? 3 : 4;
            for (int c = 0; c < cols; ++c) {
                int idx = r * 4 + c;
                const char* k = (r == 4 && c == 2) ? "=" : kCalcKeys[idx];
                int bw = (r == 4 && c == 0) ? 116 : 66;
                int bh = 46;
                int x_off = 0;
                if (r < 4) x_off = (c - 1) * 74 - 37;
                else x_off = (c == 0) ? -74 : ((c == 1) ? 22 : 96);
                int y_pos = 122 + r * 54;
                bool is_op = (k[0] == '/' || k[0] == 'x' || k[0] == '-' || k[0] == '+');
                bool is_eq = (k[0] == '=');
                bool is_fn = (k[0] == 'C' || k[0] == '<');
                uint32_t bg = is_eq ? 0xD97706 : (is_op ? 0x1E3A5F : (is_fn ? 0x334155 : 0x171E2E));
                uint32_t brd = is_eq ? 0xFBBF24 : (is_op ? 0x38BDF8 : 0x334155);

                lv_obj_t* btn = CreatePillBtn(app_calc_view_, k, bw, bh, bg, brd, [](lv_event_t* e) {
                    auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                    const char* key_str = static_cast<const char*>(lv_obj_get_user_data(lv_event_get_target_obj(e)));
                    if (strcmp(key_str, "00") == 0) {
                        self->HandleCalcKey("0");
                        self->HandleCalcKey("0");
                    } else {
                        self->HandleCalcKey(key_str);
                    }
                }, this);
                lv_obj_set_user_data(btn, const_cast<char*>(k));
                lv_obj_align(btn, LV_ALIGN_TOP_MID, x_off, y_pos);
            }
        }

        // ---- 6. Crosshair ----
        app_crosshair_view_ = make_view(0x000000);
        lv_obj_add_flag(app_crosshair_view_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(app_crosshair_view_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 300000) return;
            self->ch_palette_idx_ = (self->ch_palette_idx_ + 1) % 4;
            PlaySfxAsync(kSfxDialTickView());
            self->ApplyCrosshairPalette();
        }, LV_EVENT_SHORT_CLICKED, this);

        auto make_ring = [&](int d, int bw) -> lv_obj_t* {
            lv_obj_t* rg = lv_obj_create(app_crosshair_view_);
            lv_obj_remove_style_all(rg);
            lv_obj_set_size(rg, d, d);
            lv_obj_set_style_radius(rg, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_border_width(rg, bw, 0);
            lv_obj_set_style_border_opa(rg, LV_OPA_70, 0);
            lv_obj_remove_flag(rg, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_align(rg, LV_ALIGN_CENTER, 0, 0);
            return rg;
        };
        ch_ring_outer_ = make_ring(380, 3);
        ch_ring_mid_ = make_ring(240, 2);
        ch_ring_inner_ = make_ring(92, 3);

        ch_axis_h_ = lv_obj_create(app_crosshair_view_);
        lv_obj_remove_style_all(ch_axis_h_);
        lv_obj_set_size(ch_axis_h_, 410, 2);
        lv_obj_set_style_bg_opa(ch_axis_h_, LV_OPA_60, 0);
        lv_obj_remove_flag(ch_axis_h_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(ch_axis_h_, LV_ALIGN_CENTER, 0, 0);

        ch_axis_v_ = lv_obj_create(app_crosshair_view_);
        lv_obj_remove_style_all(ch_axis_v_);
        lv_obj_set_size(ch_axis_v_, 2, 410);
        lv_obj_set_style_bg_opa(ch_axis_v_, LV_OPA_60, 0);
        lv_obj_remove_flag(ch_axis_v_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(ch_axis_v_, LV_ALIGN_CENTER, 0, 0);

        ch_bubble_ = lv_obj_create(app_crosshair_view_);
        lv_obj_remove_style_all(ch_bubble_);
        lv_obj_set_size(ch_bubble_, 36, 36);
        lv_obj_set_style_radius(ch_bubble_, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(ch_bubble_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(ch_bubble_, 3, 0);
        lv_obj_set_style_border_color(ch_bubble_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_remove_flag(ch_bubble_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(ch_bubble_, LV_ALIGN_CENTER, 0, 0);

        ch_angle_lbl_ = lv_label_create(app_crosshair_view_);
        lv_label_set_text(ch_angle_lbl_, "크로스헤어");
        lv_obj_set_style_text_color(ch_angle_lbl_, lv_color_hex(0xE2E8F0), 0);
        lv_obj_align(ch_angle_lbl_, LV_ALIGN_BOTTOM_MID, 0, -34);

        // ---- 7. Digital Fidget Hub (5 Toys!) ----
        app_fidget_view_ = make_view(0x04060D);
        BuildFidgetHubView(app_fidget_view_);

        // ---- 8. Settings (3 Subpages: 0=Main, 1=Sleep Timers, 2=Battery Graph) ----
        app_settings_view_ = make_view(0x080B14);

        // Subpage 0: Main Settings
        set_main_box_ = lv_obj_create(app_settings_view_);
        MakeFullscreenPanel(set_main_box_, 0x080B14);

        lv_obj_t* sethdr = lv_label_create(set_main_box_);
        lv_label_set_text(sethdr, "설정 · ● ○ ○");
        lv_obj_set_style_text_color(sethdr, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(sethdr, LV_ALIGN_TOP_MID, 0, 26);

        set_batt_lbl_ = lv_label_create(set_main_box_);
        lv_obj_set_style_text_color(set_batt_lbl_, lv_color_hex(0x4ADE80), 0);
        lv_obj_align(set_batt_lbl_, LV_ALIGN_TOP_MID, 0, 68);

        set_bright_lbl_ = lv_label_create(set_main_box_);
        lv_obj_set_style_text_color(set_bright_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(set_bright_lbl_, LV_ALIGN_TOP_MID, 0, 122);
        lv_obj_t* b_dn = CreatePillBtn(set_main_box_, "-", 58, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            auto* bl = Board::GetInstance().GetBacklight();
            if (bl) {
                int v = std::max(10, static_cast<int>(bl->brightness()) - 15);
                Application::GetInstance().Schedule([v]() {
                    if (auto* b = Board::GetInstance().GetBacklight()) b->SetBrightness(v);
                });
                lv_label_set_text_fmt(self->set_bright_lbl_, "밝기 %d%%", v);
            }
        }, this);
        lv_obj_align(b_dn, LV_ALIGN_TOP_MID, -124, 114);
        lv_obj_t* b_up = CreatePillBtn(set_main_box_, "+", 58, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            auto* bl = Board::GetInstance().GetBacklight();
            if (bl) {
                int v = std::min(100, static_cast<int>(bl->brightness()) + 15);
                Application::GetInstance().Schedule([v]() {
                    if (auto* b = Board::GetInstance().GetBacklight()) b->SetBrightness(v);
                });
                lv_label_set_text_fmt(self->set_bright_lbl_, "밝기 %d%%", v);
            }
        }, this);
        lv_obj_align(b_up, LV_ALIGN_TOP_MID, 124, 114);

        set_vol_lbl_ = lv_label_create(set_main_box_);
        lv_obj_set_style_text_color(set_vol_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(set_vol_lbl_, LV_ALIGN_TOP_MID, 0, 180);
        lv_obj_t* v_dn = CreatePillBtn(set_main_box_, "-", 58, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            auto* c = Board::GetInstance().GetAudioCodec();
            if (c) {
                int v = std::max(0, c->output_volume() - 10);
                Application::GetInstance().Schedule([v]() {
                    if (auto* ac = Board::GetInstance().GetAudioCodec()) ac->SetOutputVolume(v);
                });
                lv_label_set_text_fmt(self->set_vol_lbl_, "소리 %d%%", v);
            }
        }, this);
        lv_obj_align(v_dn, LV_ALIGN_TOP_MID, -124, 172);
        lv_obj_t* v_up = CreatePillBtn(set_main_box_, "+", 58, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            auto* c = Board::GetInstance().GetAudioCodec();
            if (c) {
                int v = std::min(100, c->output_volume() + 10);
                Application::GetInstance().Schedule([v]() {
                    if (auto* ac = Board::GetInstance().GetAudioCodec()) ac->SetOutputVolume(v);
                });
                lv_label_set_text_fmt(self->set_vol_lbl_, "소리 %d%%", v);
            }
        }, this);
        lv_obj_align(v_up, LV_ALIGN_TOP_MID, 124, 172);

        lv_obj_t* slp_nav = CreatePillBtn(set_main_box_, "절전 시간", 148, 48, 0x0F766E, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->settings_subpage_ = 1;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateSettingsUI();
        }, this);
        lv_obj_align(slp_nav, LV_ALIGN_TOP_MID, -78, 238);

        lv_obj_t* bat_nav = CreatePillBtn(set_main_box_, "배터리", 148, 48, 0x14532D, 0x4ADE80, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->settings_subpage_ = 2;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateSettingsUI();
        }, this);
        lv_obj_align(bat_nav, LV_ALIGN_TOP_MID, 78, 238);

        lv_obj_t* wf_btn = CreatePillBtn(set_main_box_, "Wi-Fi/OTA", 148, 48, 0x1E3A8A, 0x60A5FA, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->OpenApp(kAppWifi);
        }, this);
        lv_obj_align(wf_btn, LV_ALIGN_TOP_MID, -78, 298);

        lv_obj_t* rb_btn = CreatePillBtn(set_main_box_, "재부팅", 148, 48, 0x7F1D1D, 0xF87171, [](lv_event_t* e) {
            Application::GetInstance().Schedule([]() { Application::GetInstance().Reboot(); });
        }, this);
        lv_obj_align(rb_btn, LV_ALIGN_TOP_MID, 78, 298);

        set_imu_lbl_ = lv_label_create(set_main_box_);
        lv_obj_set_style_text_color(set_imu_lbl_, lv_color_hex(0x64748B), 0);
        lv_obj_align(set_imu_lbl_, LV_ALIGN_BOTTOM_MID, 0, -24);

        // Subpage 1: Sleep & Power-Off Timer Config (Saved to NVS)
        set_sleep_box_ = lv_obj_create(app_settings_view_);
        MakeFullscreenPanel(set_sleep_box_, 0x080B14);
        lv_obj_add_flag(set_sleep_box_, LV_OBJ_FLAG_HIDDEN);

        lv_obj_t* slphdr = lv_label_create(set_sleep_box_);
        lv_label_set_text(slphdr, "절전 시간 · ○ ● ○");
        lv_obj_set_style_text_color(slphdr, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(slphdr, LV_ALIGN_TOP_MID, 0, 28);

        lv_obj_t* sm_btn = CreatePillBtn(set_sleep_box_, "자동절전 : 켜짐", 296, 52, 0x1E293B, 0x818CF8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->sleep_enabled_ = !self->sleep_enabled_;
            self->SaveSleepConfigToNvs();
            PlaySfxAsync(self->sleep_enabled_ ? kSfxClickOnView() : kSfxClickOffView());
            self->UpdateSettingsUI();
        }, this, &set_sleep_mode_lbl_);
        lv_obj_align(sm_btn, LV_ALIGN_TOP_MID, 0, 82);

        lv_obj_t* dim_btn = CreatePillBtn(set_sleep_box_, "어두워짐 : 1분", 310, 54, 0x0C3559, 0x38BDF8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            static const int kDimPresets[] = {15, 30, 60, 120, 180, 300, 600, 0};
            constexpr int kDimCount = static_cast<int>(sizeof(kDimPresets) / sizeof(kDimPresets[0]));
            int next = kDimPresets[0];
            for (int i = 0; i < kDimCount; ++i) {
                if (self->sleep_dim_sec_ == kDimPresets[i]) {
                    next = kDimPresets[(i + 1) % kDimCount];
                    break;
                }
            }
            self->sleep_dim_sec_ = next;
            self->SaveSleepConfigToNvs();
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateSettingsUI();
        }, this, &set_dim_lbl_);
        lv_obj_align(dim_btn, LV_ALIGN_TOP_MID, 0, 150);

        lv_obj_t* off_btn = CreatePillBtn(set_sleep_box_, "자동 꺼짐 : 5분", 310, 54, 0x2D1624, 0xFB7185, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            static const int kOffPresets[] = {5, 10, 30, 60, 0};
            int next = kOffPresets[0];
            for (int i = 0; i < 5; ++i) {
                if (self->sleep_off_min_ == kOffPresets[i]) {
                    next = kOffPresets[(i + 1) % 5];
                    break;
                }
            }
            self->sleep_off_min_ = next;
            self->SaveSleepConfigToNvs();
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateSettingsUI();
        }, this, &set_off_lbl_);
        lv_obj_align(off_btn, LV_ALIGN_TOP_MID, 0, 220);

        lv_obj_t* slp_hint = lv_label_create(set_sleep_box_);
        lv_label_set_text(slp_hint, "화면 터치 시 즉시 깨어남");
        lv_obj_set_style_text_color(slp_hint, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(slp_hint, LV_ALIGN_TOP_MID, 0, 294);

        lv_obj_t* slp_back = CreatePillBtn(set_sleep_box_, "기본 설정", 156, 46, 0x1E293B, 0x64748B, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->settings_subpage_ = 0;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateSettingsUI();
        }, this);
        lv_obj_align(slp_back, LV_ALIGN_TOP_MID, 0, 348);

        // Subpage 2: Battery Usage Graph (24 bars, 2-min intervals)
        set_batt_box_ = lv_obj_create(app_settings_view_);
        MakeFullscreenPanel(set_batt_box_, 0x080B14);
        lv_obj_add_flag(set_batt_box_, LV_OBJ_FLAG_HIDDEN);

        lv_obj_t* bathdr = lv_label_create(set_batt_box_);
        lv_label_set_text(bathdr, "배터리 · ○ ○ ●");
        lv_obj_set_style_text_color(bathdr, lv_color_hex(0x4ADE80), 0);
        lv_obj_align(bathdr, LV_ALIGN_TOP_MID, 0, 26);

        batt_stat_lbl_ = lv_label_create(set_batt_box_);
        lv_obj_set_style_text_color(batt_stat_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(batt_stat_lbl_, LV_ALIGN_TOP_MID, 0, 66);

        lv_obj_t* gcard = lv_obj_create(set_batt_box_);
        lv_obj_set_size(gcard, 330, 166);
        lv_obj_set_style_radius(gcard, 18, 0);
        lv_obj_set_style_bg_color(gcard, lv_color_hex(0x0B1528), 0);
        lv_obj_set_style_bg_opa(gcard, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(gcard, 2, 0);
        lv_obj_set_style_border_color(gcard, lv_color_hex(0x1E3A5F), 0);
        lv_obj_set_style_pad_all(gcard, 0, 0);
        lv_obj_remove_flag(gcard, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(gcard, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(gcard, LV_ALIGN_TOP_MID, 0, 112);

        // Guide lines (100%, 50%, 0%)
        const int guide_ys[3] = {22, 84, 146};
        for (int g = 0; g < 3; ++g) {
            lv_obj_t* gl = lv_obj_create(gcard);
            lv_obj_remove_style_all(gl);
            lv_obj_set_size(gl, 302, 1);
            lv_obj_set_style_bg_color(gl, lv_color_hex(0x1E293B), 0);
            lv_obj_set_style_bg_opa(gl, LV_OPA_COVER, 0);
            lv_obj_set_pos(gl, 14, guide_ys[g]);
            lv_obj_remove_flag(gl, LV_OBJ_FLAG_CLICKABLE);
        }

        for (int i = 0; i < kBattBars; ++i) {
            lv_obj_t* bar = lv_obj_create(gcard);
            lv_obj_remove_style_all(bar);
            lv_obj_set_size(bar, 9, 10);
            lv_obj_set_style_radius(bar, 3, 0);
            lv_obj_set_style_bg_color(bar, lv_color_hex(0x4ADE80), 0);
            lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
            lv_obj_remove_flag(bar, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_flag(bar, LV_OBJ_FLAG_HIDDEN);
            batt_bars_[i] = bar;
        }

        batt_meta_lbl_ = lv_label_create(set_batt_box_);
        lv_obj_set_style_text_color(batt_meta_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(batt_meta_lbl_, LV_ALIGN_TOP_MID, 0, 290);

        lv_obj_t* bat_back = CreatePillBtn(set_batt_box_, "설정으로", 136, 46, 0x1E293B, 0x64748B, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->settings_subpage_ = 0;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateSettingsUI();
        }, this);
        lv_obj_align(bat_back, LV_ALIGN_TOP_MID, -74, 346);

        lv_obj_t* bat_clr = CreatePillBtn(set_batt_box_, "초기화", 122, 46, 0x334155, 0x64748B, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->batt_hist_.clear();
            self->batt_dischg_start_pct_ = -1;
            self->RecordBatterySample(true);
            PlaySfxAsync(kSfxClickOffView());
            self->UpdateBatteryGraphUI();
        }, this);
        lv_obj_align(bat_clr, LV_ALIGN_TOP_MID, 72, 346);

        // ---- 9. On-Board Wi-Fi Scanner, Touch Keypad & OTA URL Manager ----
        app_wifi_view_ = make_view(0x060B18);
        BuildWifiManagerView(app_wifi_view_);

        // ---- 10. Native 0ms Minimalist Coupang / Naver Shopping App ----
        app_coupang_view_ = make_view(0x000000);
        BuildCoupangView(app_coupang_view_);

        // ---- 11. Stock Total Asset Mini-App (Total + KR + US Split) ----
        app_stock_view_ = make_view(0x050C14);
        stock_hdr_lbl_ = lv_label_create(app_stock_view_);
        lv_label_set_text(stock_hdr_lbl_, "보유 자산");
        lv_obj_set_style_text_color(stock_hdr_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(stock_hdr_lbl_, LV_ALIGN_TOP_MID, 0, 22);

        // Hero Total Card
        stock_card_ = lv_obj_create(app_stock_view_);
        lv_obj_set_size(stock_card_, 328, 92);
        lv_obj_set_style_radius(stock_card_, 20, 0);
        lv_obj_set_style_bg_color(stock_card_, lv_color_hex(0x0D1B2A), 0);
        lv_obj_set_style_bg_opa(stock_card_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(stock_card_, 3, 0);
        lv_obj_set_style_border_color(stock_card_, lv_color_hex(0x64748B), 0);
        lv_obj_set_style_pad_all(stock_card_, 6, 0);
        lv_obj_remove_flag(stock_card_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(stock_card_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(stock_card_, LV_ALIGN_TOP_MID, 0, 60);

        stock_total_lbl_ = lv_label_create(stock_card_);
        lv_label_set_text(stock_total_lbl_, "불러오는 중...");
        lv_obj_set_style_text_color(stock_total_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(stock_total_lbl_, LV_ALIGN_TOP_MID, 0, 4);

        stock_diff_lbl_ = lv_label_create(stock_card_);
        lv_label_set_text(stock_diff_lbl_, "");
        lv_obj_set_style_text_color(stock_diff_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(stock_diff_lbl_, LV_ALIGN_BOTTOM_MID, 0, -4);

        // KR Stocks Row
        stock_kr_row_ = lv_obj_create(app_stock_view_);
        lv_obj_set_size(stock_kr_row_, 346, 58);
        lv_obj_set_style_radius(stock_kr_row_, 16, 0);
        lv_obj_set_style_bg_color(stock_kr_row_, lv_color_hex(0x0B1626), 0);
        lv_obj_set_style_bg_opa(stock_kr_row_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(stock_kr_row_, 2, 0);
        lv_obj_set_style_border_color(stock_kr_row_, lv_color_hex(0x334155), 0);
        lv_obj_set_style_pad_all(stock_kr_row_, 0, 0);
        lv_obj_remove_flag(stock_kr_row_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(stock_kr_row_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(stock_kr_row_, LV_ALIGN_TOP_MID, 0, 164);

        stock_kr_lbl_ = lv_label_create(stock_kr_row_);
        lv_label_set_text(stock_kr_lbl_, "국내");
        lv_obj_align(stock_kr_lbl_, LV_ALIGN_LEFT_MID, 14, 0);

        stock_kr_val_lbl_ = lv_label_create(stock_kr_row_);
        lv_label_set_text(stock_kr_val_lbl_, "0원");
        lv_obj_set_style_text_color(stock_kr_val_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(stock_kr_val_lbl_, LV_ALIGN_RIGHT_MID, -14, 0);

        // US Stocks Row
        stock_us_row_ = lv_obj_create(app_stock_view_);
        lv_obj_set_size(stock_us_row_, 346, 58);
        lv_obj_set_style_radius(stock_us_row_, 16, 0);
        lv_obj_set_style_bg_color(stock_us_row_, lv_color_hex(0x0B1626), 0);
        lv_obj_set_style_bg_opa(stock_us_row_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(stock_us_row_, 2, 0);
        lv_obj_set_style_border_color(stock_us_row_, lv_color_hex(0x334155), 0);
        lv_obj_set_style_pad_all(stock_us_row_, 0, 0);
        lv_obj_remove_flag(stock_us_row_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(stock_us_row_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(stock_us_row_, LV_ALIGN_TOP_MID, 0, 232);

        stock_us_lbl_ = lv_label_create(stock_us_row_);
        lv_label_set_text(stock_us_lbl_, "해외");
        lv_obj_align(stock_us_lbl_, LV_ALIGN_LEFT_MID, 14, 0);

        stock_us_val_lbl_ = lv_label_create(stock_us_row_);
        lv_label_set_text(stock_us_val_lbl_, "0원");
        lv_obj_set_style_text_color(stock_us_val_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(stock_us_val_lbl_, LV_ALIGN_RIGHT_MID, -14, 0);

        stock_times_lbl_ = lv_label_create(app_stock_view_);
        lv_label_set_text(stock_times_lbl_, "자동 08:55, 15:35");
        lv_obj_set_style_text_color(stock_times_lbl_, lv_color_hex(0x64748B), 0);
        lv_obj_align(stock_times_lbl_, LV_ALIGN_TOP_MID, 0, 302);

        lv_obj_t* stref = CreatePillBtn(app_stock_view_, "새로고침", 156, 46, 0x1D4ED8, 0x60A5FA, [](lv_event_t* e) {
            PlaySfxAsync(kSfxClickOnView());
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->RequestInfoRefresh(true);
        }, this);
        lv_obj_align(stref, LV_ALIGN_TOP_MID, 0, 348);

        lv_obj_add_flag(app_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    void BuildCoupangView(lv_obj_t* parent) {
        // Allocate 15 tiny 140x140 thumbnail buffers + 1 staging buffer in PSRAM (~627KB total)
        cp_thumb_tmp_ = static_cast<uint8_t*>(heap_caps_malloc(kCpThumbBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        for (int i = 0; i < kCpMaxThumbs; ++i) {
            cp_thumb_buf_[i] = static_cast<uint8_t*>(heap_caps_malloc(kCpThumbBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (cp_thumb_buf_[i]) memset(cp_thumb_buf_[i], 0xFF, kCpThumbBytes);
            cp_thumb_dsc_[i].header.magic = LV_IMAGE_HEADER_MAGIC;
            cp_thumb_dsc_[i].header.cf = LV_COLOR_FORMAT_RGB565;
            cp_thumb_dsc_[i].header.flags = 0;
            cp_thumb_dsc_[i].header.w = kCpThumbW;
            cp_thumb_dsc_[i].header.h = kCpThumbH;
            cp_thumb_dsc_[i].header.stride = kCpThumbW * 2;
            cp_thumb_dsc_[i].data_size = kCpThumbBytes;
            cp_thumb_dsc_[i].data = cp_thumb_buf_[i];
        }

        // ---- Sub-View 0: Minimalist Continuous 1..15 Product Browse ----
        cp_browse_box_ = lv_obj_create(parent);
        MakeFullscreenPanel(cp_browse_box_, 0x000000);

        cp_hdr_lbl_ = lv_label_create(cp_browse_box_);
        lv_label_set_text(cp_hdr_lbl_, "COUPANG");
        lv_obj_set_style_text_color(cp_hdr_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(cp_hdr_lbl_, LV_ALIGN_TOP_MID, 0, 22);

        cp_thumb_card_ = lv_obj_create(cp_browse_box_);
        lv_obj_set_size(cp_thumb_card_, 152, 152);
        lv_obj_set_style_radius(cp_thumb_card_, 24, 0);
        lv_obj_set_style_bg_color(cp_thumb_card_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(cp_thumb_card_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(cp_thumb_card_, 3, 0);
        lv_obj_set_style_border_color(cp_thumb_card_, lv_color_hex(0x38BDF8), 0);
        lv_obj_set_style_pad_all(cp_thumb_card_, 0, 0);
        lv_obj_remove_flag(cp_thumb_card_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(cp_thumb_card_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(cp_thumb_card_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(cp_thumb_card_, LV_ALIGN_TOP_MID, 0, 58);
        lv_obj_add_event_cb(cp_thumb_card_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
            if (!self->cp_items_.empty()) {
                self->RequestProductSendAndQr(self->cp_slot_, true);
            }
        }, LV_EVENT_SHORT_CLICKED, this);

        cp_thumb_img_ = lv_image_create(cp_thumb_card_);
        lv_obj_set_size(cp_thumb_img_, kCpThumbW, kCpThumbH);
        lv_obj_center(cp_thumb_img_);
        lv_obj_remove_flag(cp_thumb_img_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(cp_thumb_img_, LV_OBJ_FLAG_HIDDEN);

        lv_obj_t* l_btn = CreateRoundToggle(cp_browse_box_, "<", 48, 0x0F172A, 0x334155, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 220000) return;
            self->CoupangSwipePrev();
        }, this);
        lv_obj_align(l_btn, LV_ALIGN_TOP_MID, -138, 110);

        lv_obj_t* r_btn = CreateRoundToggle(cp_browse_box_, ">", 48, 0x0F172A, 0x334155, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (esp_timer_get_time() - self->last_gesture_us_ < 220000) return;
            self->CoupangSwipeNext();
        }, this);
        lv_obj_align(r_btn, LV_ALIGN_TOP_MID, 138, 110);

        cp_name_lbl_ = lv_label_create(cp_browse_box_);
        lv_obj_set_width(cp_name_lbl_, 336);
        lv_obj_set_style_max_height(cp_name_lbl_, 64, 0);
        lv_label_set_long_mode(cp_name_lbl_, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(cp_name_lbl_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(cp_name_lbl_, lv_color_hex(0xF8FAFC), 0);
        lv_obj_align(cp_name_lbl_, LV_ALIGN_TOP_MID, 0, 218);

        cp_price_lbl_ = lv_label_create(cp_browse_box_);
        lv_obj_set_style_text_color(cp_price_lbl_, lv_color_hex(0xFBBF24), 0);
        lv_obj_align(cp_price_lbl_, LV_ALIGN_TOP_MID, 0, 282);

        cp_sub_lbl_ = lv_label_create(cp_browse_box_);
        lv_obj_set_width(cp_sub_lbl_, 320);
        lv_label_set_long_mode(cp_sub_lbl_, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(cp_sub_lbl_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(cp_sub_lbl_, lv_color_hex(0x86EFAC), 0);
        lv_obj_align(cp_sub_lbl_, LV_ALIGN_TOP_MID, 0, 326);
        lv_obj_add_flag(cp_sub_lbl_, LV_OBJ_FLAG_HIDDEN);

        cp_naver_phone_btn_ = CreatePillBtn(cp_browse_box_, "폰으로 보기 · QR", 224, 46, 0x059669, 0x34D399, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (!self->cp_items_.empty()) {
                self->RequestProductSendAndQr(self->cp_slot_, true);
            }
        }, this);
        lv_obj_align(cp_naver_phone_btn_, LV_ALIGN_TOP_MID, 0, 368);
        lv_obj_add_flag(cp_naver_phone_btn_, LV_OBJ_FLAG_HIDDEN);

        cp_q_dn_btn_ = CreatePillBtn(cp_browse_box_, "-", 54, 38, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (self->cp_qty_ > 1) {
                self->cp_qty_--;
                PlaySfxAsync(kSfxDialTickView());
                self->UpdateCoupangUI();
            }
        }, this);
        lv_obj_align(cp_q_dn_btn_, LV_ALIGN_TOP_MID, -74, 318);

        cp_qty_lbl_ = lv_label_create(cp_browse_box_);
        lv_label_set_text(cp_qty_lbl_, "1개");
        lv_obj_set_style_text_color(cp_qty_lbl_, lv_color_hex(0x7DD3FC), 0);
        lv_obj_align(cp_qty_lbl_, LV_ALIGN_TOP_MID, 0, 322);

        cp_q_up_btn_ = CreatePillBtn(cp_browse_box_, "+", 54, 38, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (self->cp_qty_ < 20) {
                self->cp_qty_++;
                PlaySfxAsync(kSfxDialTickView());
                self->UpdateCoupangUI();
            }
        }, this);
        lv_obj_align(cp_q_up_btn_, LV_ALIGN_TOP_MID, 74, 318);

        // Clean 3-button bottom bar: [장바구니] [폰으로] [담기]
        cp_cart_btn_ = CreatePillBtn(cp_browse_box_, "장바구니", 104, 46, 0x064E3B, 0x34D399, [](lv_event_t* e) {
            PlaySfxAsync(kSfxClickOnView());
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->RequestCoupangState(true);
        }, this);
        lv_obj_align(cp_cart_btn_, LV_ALIGN_TOP_MID, -104, 368);

        cp_phone_btn_ = CreatePillBtn(cp_browse_box_, "폰으로", 94, 46, 0x4C1D95, 0xC084FC, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (!self->cp_items_.empty()) {
                self->RequestProductSendAndQr(self->cp_slot_, true);
            }
        }, this);
        lv_obj_align(cp_phone_btn_, LV_ALIGN_TOP_MID, 0, 368);

        cp_add_btn_ = CreatePillBtn(cp_browse_box_, "담기", 94, 46, 0x0284C7, 0x7DD3FC, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->RequestCoupangAddCurrent();
        }, this);
        lv_obj_align(cp_add_btn_, LV_ALIGN_TOP_MID, 102, 368);

        cp_toast_lbl_ = lv_label_create(cp_browse_box_);
        lv_obj_set_style_bg_color(cp_toast_lbl_, lv_color_hex(0x064E3B), 0);
        lv_obj_set_style_bg_opa(cp_toast_lbl_, LV_OPA_90, 0);
        lv_obj_set_style_radius(cp_toast_lbl_, 14, 0);
        lv_obj_set_style_pad_hor(cp_toast_lbl_, 14, 0);
        lv_obj_set_style_pad_ver(cp_toast_lbl_, 6, 0);
        lv_obj_set_style_text_color(cp_toast_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cp_toast_lbl_, LV_ALIGN_TOP_MID, 0, 114);
        lv_obj_add_flag(cp_toast_lbl_, LV_OBJ_FLAG_HIDDEN);

        // ---- Sub-View 1: Spacious 2-Card Interactive Cart List (ZERO overlap + Toggle + Delete!) ----
        cp_cart_box_ = lv_obj_create(parent);
        MakeFullscreenPanel(cp_cart_box_, 0x000000);
        lv_obj_add_flag(cp_cart_box_, LV_OBJ_FLAG_HIDDEN);

        cp_cart_hdr_lbl_ = lv_label_create(cp_cart_box_);
        lv_label_set_text(cp_cart_hdr_lbl_, "선택 0 / 0");
        lv_obj_set_style_text_color(cp_cart_hdr_lbl_, lv_color_hex(0x4ADE80), 0);
        lv_obj_align(cp_cart_hdr_lbl_, LV_ALIGN_TOP_MID, 0, 18);

        cp_cart_sub_lbl_ = lv_label_create(cp_cart_box_);
        lv_label_set_text(cp_cart_sub_lbl_, "0원");
        lv_obj_set_style_text_color(cp_cart_sub_lbl_, lv_color_hex(0xFBBF24), 0);
        lv_obj_align(cp_cart_sub_lbl_, LV_ALIGN_TOP_MID, 0, 52);

        for (int i = 0; i < kCpCartPerPage; ++i) {
            lv_obj_t* box = lv_obj_create(cp_cart_box_);
            lv_obj_set_size(box, 356, 116);
            lv_obj_set_style_radius(box, 20, 0);
            lv_obj_set_style_bg_color(box, lv_color_hex(0x0F172A), 0);
            lv_obj_set_style_border_width(box, 2, 0);
            lv_obj_set_style_border_color(box, lv_color_hex(0x334155), 0);
            lv_obj_set_style_pad_all(box, 10, 0);
            lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_add_flag(box, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_flag(box, LV_OBJ_FLAG_GESTURE_BUBBLE);
            lv_obj_align(box, LV_ALIGN_TOP_MID, 0, 92 + i * 126);
            lv_obj_set_user_data(box, reinterpret_cast<void*>(static_cast<intptr_t>(i)));
            lv_obj_add_event_cb(box, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
                int slot = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                int abs_idx = self->cp_cart_page_ * kCpCartPerPage + slot;
                if (abs_idx >= 0 && abs_idx < static_cast<int>(self->cp_cart_items_.size())) {
                    PlaySfxAsync(kSfxClickOnView());
                    self->RequestCoupangCartAction("toggle", abs_idx);
                }
            }, LV_EVENT_SHORT_CLICKED, this);

            // Top-left checkbox badge (38x38)
            lv_obj_t* chk = lv_obj_create(box);
            lv_obj_set_size(chk, 38, 38);
            lv_obj_set_style_radius(chk, 10, 0);
            lv_obj_set_style_bg_color(chk, lv_color_hex(0x1E293B), 0);
            lv_obj_set_style_border_width(chk, 2, 0);
            lv_obj_set_style_border_color(chk, lv_color_hex(0x64748B), 0);
            lv_obj_set_style_pad_all(chk, 0, 0);
            lv_obj_remove_flag(chk, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_align(chk, LV_ALIGN_TOP_LEFT, 0, 0);
            lv_obj_t* chk_lbl = lv_label_create(chk);
            lv_label_set_text(chk_lbl, "");
            lv_obj_set_style_text_color(chk_lbl, lv_color_hex(0xFFFFFF), 0);
            lv_obj_center(chk_lbl);

            // Top-right 1-line product name (occupies y=2..38, plenty of space above bottom row!)
            lv_obj_t* nm = lv_label_create(box);
            lv_obj_set_width(nm, 280);
            lv_label_set_long_mode(nm, LV_LABEL_LONG_DOT);
            lv_obj_set_style_text_color(nm, lv_color_hex(0xFFFFFF), 0);
            lv_obj_remove_flag(nm, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_align(nm, LV_ALIGN_TOP_LEFT, 48, 2);

            // Bottom-left qty & price (occupies y=58..92, 20px below top row — ZERO overlap!)
            lv_obj_t* mt = lv_label_create(box);
            lv_obj_set_width(mt, 238);
            lv_label_set_long_mode(mt, LV_LABEL_LONG_DOT);
            lv_obj_set_style_text_color(mt, lv_color_hex(0x7DD3FC), 0);
            lv_obj_remove_flag(mt, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_align(mt, LV_ALIGN_BOTTOM_LEFT, 2, -2);

            // Bottom-right safe 2-tap Delete button
            lv_obj_t* del_lbl = nullptr;
            lv_obj_t* del_btn = CreatePillBtn(box, "삭제", 82, 40, 0x45121B, 0xF87171, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
                int slot = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                int abs_idx = self->cp_cart_page_ * kCpCartPerPage + slot;
                if (abs_idx < 0 || abs_idx >= static_cast<int>(self->cp_cart_items_.size())) return;
                if (self->cp_del_confirm_idx_ != abs_idx) {
                    self->cp_del_confirm_idx_ = abs_idx;
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateCoupangUI();
                } else {
                    PlaySfxAsync(kSfxClickOffView());
                    self->RequestCoupangCartAction("delete", abs_idx);
                }
            }, this, &del_lbl);
            lv_obj_set_user_data(del_btn, reinterpret_cast<void*>(static_cast<intptr_t>(i)));
            lv_obj_align(del_btn, LV_ALIGN_BOTTOM_RIGHT, 0, 0);

            cp_cart_row_boxes_[i] = box;
            cp_cart_row_chk_[i] = chk;
            cp_cart_row_chk_lbl_[i] = chk_lbl;
            cp_cart_row_name_[i] = nm;
            cp_cart_row_meta_[i] = mt;
            cp_cart_row_del_[i] = del_btn;
            cp_cart_row_del_lbl_[i] = del_lbl;
        }

        lv_obj_t* cp_prev = CreatePillBtn(cp_cart_box_, "<", 56, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->CoupangSwipePrev();
        }, this);
        lv_obj_align(cp_prev, LV_ALIGN_TOP_MID, -104, 356);

        lv_obj_t* cp_back = CreatePillBtn(cp_cart_box_, "상품목록", 132, 44, 0x0C3559, 0x38BDF8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            PlaySfxAsync(kSfxClickOffView());
            self->cp_in_cart_ = false;
            self->cp_del_confirm_idx_ = -1;
            self->UpdateCoupangUI();
        }, this);
        lv_obj_align(cp_back, LV_ALIGN_TOP_MID, 0, 356);

        lv_obj_t* cp_next = CreatePillBtn(cp_cart_box_, ">", 56, 44, 0x1E293B, 0x475569, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->CoupangSwipeNext();
        }, this);
        lv_obj_align(cp_next, LV_ALIGN_TOP_MID, 104, 356);

        // ---- Sub-View 2: Phone Send + High-Contrast 216x216 QR Code ----
        cp_qr_buf_ = static_cast<uint8_t*>(heap_caps_malloc(kCpQrBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (cp_qr_buf_) memset(cp_qr_buf_, 0xFF, kCpQrBytes);
        cp_qr_dsc_.header.magic = LV_IMAGE_HEADER_MAGIC;
        cp_qr_dsc_.header.cf = LV_COLOR_FORMAT_RGB565;
        cp_qr_dsc_.header.flags = 0;
        cp_qr_dsc_.header.w = kCpQrSize;
        cp_qr_dsc_.header.h = kCpQrSize;
        cp_qr_dsc_.header.stride = kCpQrSize * 2;
        cp_qr_dsc_.data_size = kCpQrBytes;
        cp_qr_dsc_.data = cp_qr_buf_;

        cp_qr_box_ = lv_obj_create(parent);
        MakeFullscreenPanel(cp_qr_box_, 0x050810);
        lv_obj_add_flag(cp_qr_box_, LV_OBJ_FLAG_HIDDEN);

        cp_qr_hdr_lbl_ = lv_label_create(cp_qr_box_);
        lv_label_set_text(cp_qr_hdr_lbl_, "폰으로 전송 · QR");
        lv_obj_set_style_text_color(cp_qr_hdr_lbl_, lv_color_hex(0x4ADE80), 0);
        lv_obj_align(cp_qr_hdr_lbl_, LV_ALIGN_TOP_MID, 0, 22);

        lv_obj_t* qr_card = lv_obj_create(cp_qr_box_);
        lv_obj_set_size(qr_card, 232, 232);
        lv_obj_set_style_radius(qr_card, 18, 0);
        lv_obj_set_style_bg_color(qr_card, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(qr_card, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(qr_card, 0, 0);
        lv_obj_set_style_pad_all(qr_card, 0, 0);
        lv_obj_remove_flag(qr_card, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(qr_card, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_align(qr_card, LV_ALIGN_TOP_MID, 0, 62);

        cp_qr_img_ = lv_image_create(qr_card);
        lv_obj_set_size(cp_qr_img_, kCpQrSize, kCpQrSize);
        lv_obj_center(cp_qr_img_);
        lv_obj_remove_flag(cp_qr_img_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(cp_qr_img_, LV_OBJ_FLAG_HIDDEN);

        cp_qr_name_lbl_ = lv_label_create(cp_qr_box_);
        lv_obj_set_width(cp_qr_name_lbl_, 324);
        lv_label_set_long_mode(cp_qr_name_lbl_, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(cp_qr_name_lbl_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(cp_qr_name_lbl_, lv_color_hex(0xE2E8F0), 0);
        lv_obj_align(cp_qr_name_lbl_, LV_ALIGN_TOP_MID, 0, 306);

        lv_obj_t* qr_close = CreatePillBtn(cp_qr_box_, "닫기", 136, 46, 0x1E293B, 0x64748B, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            PlaySfxAsync(kSfxClickOffView());
            self->cp_in_qr_ = false;
            self->UpdateCoupangUI();
        }, this);
        lv_obj_align(qr_close, LV_ALIGN_TOP_MID, 0, 356);
    }

    void BuildWifiManagerView(lv_obj_t* parent) {
        auto make_sub = [&]() -> lv_obj_t* {
            lv_obj_t* p = lv_obj_create(parent);
            MakeFullscreenPanel(p, 0x060B18);
            lv_obj_add_flag(p, LV_OBJ_FLAG_HIDDEN);
            return p;
        };

        // ---- Sub-view 0: Wi-Fi Scan List ----
        wifi_list_box_ = make_sub();
        lv_obj_t* whdr = lv_label_create(wifi_list_box_);
        lv_label_set_text(whdr, "Wi-Fi 설정");
        lv_obj_set_style_text_color(whdr, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(whdr, LV_ALIGN_TOP_MID, 0, 22);

        wifi_status_lbl_ = lv_label_create(wifi_list_box_);
        lv_label_set_text(wifi_status_lbl_, "준비 중...");
        lv_obj_set_style_text_color(wifi_status_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(wifi_status_lbl_, LV_ALIGN_TOP_MID, 0, 58);

        for (int i = 0; i < kWifiPageSize; ++i) {
            lv_obj_t* lbl = nullptr;
            lv_obj_t* row = CreatePillBtn(wifi_list_box_, "", 330, 46, 0x132038, 0x38BDF8, [](lv_event_t* e) {
                auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                if (esp_timer_get_time() - self->last_gesture_us_ < 250000) return;
                if (self->wifi_scanning_.load() || self->wifi_connecting_.load()) return;
                int slot = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                int idx = self->wifi_list_page_ * kWifiPageSize + slot;
                if (idx < 0 || idx >= static_cast<int>(self->wifi_scan_results_.size())) {
                    self->StartWifiScan();
                    return;
                }
                const auto& ap = self->wifi_scan_results_[idx];
                PlaySfxAsync(kSfxClickOnView());
                if (!ap.secured) {
                    self->StartWifiConnect(ap.ssid, "");
                } else {
                    self->OpenKeypadForWifi(ap.ssid);
                }
            }, this, &lbl);
            lv_obj_set_user_data(row, reinterpret_cast<void*>(static_cast<intptr_t>(i)));
            lv_obj_align(row, LV_ALIGN_TOP_MID, 0, 96 + i * 54);
            wifi_row_btns_[i] = row;
            wifi_row_lbls_[i] = lbl;
        }

        lv_obj_t* prev_btn = CreatePillBtn(wifi_list_box_, "<", 56, 42, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (self->wifi_list_page_ > 0) {
                self->wifi_list_page_--;
                PlaySfxAsync(kSfxDialTickView());
                self->UpdateWifiListUI();
            }
        }, this);
        lv_obj_align(prev_btn, LV_ALIGN_TOP_MID, -120, 318);

        lv_obj_t* scan_btn = CreatePillBtn(wifi_list_box_, "재검색", 124, 42, 0x1D4ED8, 0x60A5FA, [](lv_event_t* e) {
            PlaySfxAsync(kSfxClickOnView());
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->StartWifiScan();
        }, this);
        lv_obj_align(scan_btn, LV_ALIGN_TOP_MID, -18, 318);

        wifi_page_lbl_ = lv_label_create(wifi_list_box_);
        lv_label_set_text(wifi_page_lbl_, "1/1");
        lv_obj_set_style_text_color(wifi_page_lbl_, lv_color_hex(0x94A3B8), 0);
        lv_obj_align(wifi_page_lbl_, LV_ALIGN_TOP_MID, 66, 326);

        lv_obj_t* next_btn = CreatePillBtn(wifi_list_box_, ">", 56, 42, 0x1E293B, 0x475569, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int total = static_cast<int>(self->wifi_scan_results_.size());
            int max_p = std::max(0, (total + kWifiPageSize - 1) / kWifiPageSize - 1);
            if (self->wifi_list_page_ < max_p) {
                self->wifi_list_page_++;
                PlaySfxAsync(kSfxDialTickView());
                self->UpdateWifiListUI();
            }
        }, this);
        lv_obj_align(next_btn, LV_ALIGN_TOP_MID, 120, 318);

        lv_obj_t* ota_btn = CreatePillBtn(wifi_list_box_, "OTA 서버", 132, 44, 0x4C1D95, 0xC084FC, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            PlaySfxAsync(kSfxClickOnView());
            self->LoadOtaFromNvs();
            self->ShowWifiSubView(2);
        }, this);
        lv_obj_align(ota_btn, LV_ALIGN_TOP_MID, -72, 372);

        lv_obj_t* ap_btn = CreatePillBtn(wifi_list_box_, "폰 연동", 120, 44, 0x1E293B, 0x64748B, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->TriggerWifiHotspot();
        }, this);
        lv_obj_align(ap_btn, LV_ALIGN_TOP_MID, 66, 372);

        // ---- Sub-view 1: Circular On-Board Touch Keypad (QWERTY + 0-9 + Symbols) ----
        wifi_kb_box_ = make_sub();
        kb_title_lbl_ = lv_label_create(wifi_kb_box_);
        lv_label_set_text(kb_title_lbl_, "비밀번호 입력");
        lv_obj_set_style_text_color(kb_title_lbl_, lv_color_hex(0x5CE1FF), 0);
        lv_obj_align(kb_title_lbl_, LV_ALIGN_TOP_MID, 0, 20);

        lv_obj_t* prev_box = lv_obj_create(wifi_kb_box_);
        lv_obj_set_size(prev_box, 300, 40);
        lv_obj_set_style_radius(prev_box, 14, 0);
        lv_obj_set_style_bg_color(prev_box, lv_color_hex(0x0F172A), 0);
        lv_obj_set_style_border_width(prev_box, 2, 0);
        lv_obj_set_style_border_color(prev_box, lv_color_hex(0x38BDF8), 0);
        lv_obj_set_style_pad_all(prev_box, 0, 0);
        lv_obj_remove_flag(prev_box, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_align(prev_box, LV_ALIGN_TOP_MID, 0, 58);

        kb_preview_lbl_ = lv_label_create(prev_box);
        lv_label_set_text(kb_preview_lbl_, "_");
        lv_obj_set_style_text_color(kb_preview_lbl_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(kb_preview_lbl_);

        static const int kRowCounts[4] = {10, 9, 9, 10};
        static const int kRowKeyW[4] = {35, 39, 39, 35};
        static const int kRowPitch[4] = {37, 42, 42, 37};
        int key_idx = 0;
        for (int r = 0; r < 4; ++r) {
            int cnt = kRowCounts[r];
            int kw = kRowKeyW[r];
            int pitch = kRowPitch[r];
            int start_x = -((cnt - 1) * pitch) / 2;
            int y_pos = 112 + r * 50;
            for (int c = 0; c < cnt; ++c) {
                lv_obj_t* klbl = nullptr;
                uint32_t kbg = (r == 3) ? 0x16263E : 0x1E293B;
                uint32_t kbrd = (r == 3) ? 0x38BDF8 : 0x475569;
                lv_obj_t* kbtn = CreatePillBtn(wifi_kb_box_, "", kw, 44, kbg, kbrd, [](lv_event_t* e) {
                    auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
                    if (esp_timer_get_time() - self->last_gesture_us_ < 180000) return;
                    int idx = static_cast<int>(reinterpret_cast<intptr_t>(lv_obj_get_user_data(lv_event_get_target_obj(e))));
                    if (idx < 0 || idx >= kKbKeyCount) return;
                    size_t max_len = self->kb_for_ota_ ? 96 : 63;
                    if (self->kb_text_.size() < max_len) {
                        self->kb_text_.push_back(KbMapForMode(self->kb_mode_)[idx]);
                        PlaySfxAsync(kSfxDialTickView());
                        self->UpdateKeypadUI();
                    }
                }, this, &klbl);
                lv_obj_set_style_radius(kbtn, 10, 0);
                lv_obj_set_user_data(kbtn, reinterpret_cast<void*>(static_cast<intptr_t>(key_idx)));
                lv_obj_align(kbtn, LV_ALIGN_TOP_MID, start_x + c * pitch, y_pos);
                kb_key_lbls_[key_idx] = klbl;
                key_idx++;
            }
        }

        lv_obj_t* mode_btn = CreatePillBtn(wifi_kb_box_, "ABC", 84, 46, 0x3B1E6E, 0xA78BFA, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->kb_mode_ = (self->kb_mode_ + 1) % 3;
            PlaySfxAsync(kSfxDialTickView());
            self->UpdateKeypadUI();
        }, this, &kb_mode_lbl_);
        lv_obj_align(mode_btn, LV_ALIGN_TOP_MID, -108, 318);

        lv_obj_t* bs_btn = CreatePillBtn(wifi_kb_box_, "지움", 84, 46, 0x334155, 0x94A3B8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (!self->kb_text_.empty()) {
                self->kb_text_.pop_back();
                PlaySfxAsync(kSfxClickOffView());
                self->UpdateKeypadUI();
            }
        }, this);
        lv_obj_align(bs_btn, LV_ALIGN_TOP_MID, -14, 318);

        lv_obj_t* ok_btn = CreatePillBtn(wifi_kb_box_, "연결", 112, 46, 0x059669, 0x34D399, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            PlaySfxAsync(kSfxClickOnView());
            if (self->kb_for_ota_) {
                self->ota_draft_url_ = self->kb_text_;
                self->SaveOtaToNvs(false);
                self->ShowWifiSubView(2);
            } else {
                self->StartWifiConnect(self->kb_target_ssid_, self->kb_text_);
            }
        }, this, &kb_submit_lbl_);
        lv_obj_align(ok_btn, LV_ALIGN_TOP_MID, 94, 318);

        lv_obj_t* cancel_btn = CreatePillBtn(wifi_kb_box_, "취소", 104, 42, 0x1E293B, 0x64748B, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            PlaySfxAsync(kSfxClickOffView());
            self->ShowWifiSubView(self->kb_for_ota_ ? 2 : 0);
        }, this);
        lv_obj_align(cancel_btn, LV_ALIGN_TOP_MID, -60, 374);

        lv_obj_t* clr_btn = CreatePillBtn(wifi_kb_box_, "전체지움", 114, 42, 0x4C1D24, 0xFB7185, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->kb_text_.clear();
            PlaySfxAsync(kSfxClickOffView());
            self->UpdateKeypadUI();
        }, this);
        lv_obj_align(clr_btn, LV_ALIGN_TOP_MID, 60, 374);

        // ---- Sub-view 2: OTA Server URL Editor ----
        wifi_ota_box_ = make_sub();
        lv_obj_t* ohdr = lv_label_create(wifi_ota_box_);
        lv_label_set_text(ohdr, "OTA 서버 설정");
        lv_obj_set_style_text_color(ohdr, lv_color_hex(0xC084FC), 0);
        lv_obj_align(ohdr, LV_ALIGN_TOP_MID, 0, 26);

        lv_obj_t* ocard = lv_obj_create(wifi_ota_box_);
        lv_obj_set_size(ocard, 326, 76);
        lv_obj_set_style_radius(ocard, 18, 0);
        lv_obj_set_style_bg_color(ocard, lv_color_hex(0x14132E), 0);
        lv_obj_set_style_border_width(ocard, 2, 0);
        lv_obj_set_style_border_color(ocard, lv_color_hex(0x6D28D9), 0);
        lv_obj_set_style_pad_all(ocard, 8, 0);
        lv_obj_remove_flag(ocard, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_align(ocard, LV_ALIGN_TOP_MID, 0, 68);

        ota_cur_lbl_ = lv_label_create(ocard);
        lv_obj_set_width(ota_cur_lbl_, 302);
        lv_label_set_long_mode(ota_cur_lbl_, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_align(ota_cur_lbl_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(ota_cur_lbl_, lv_color_hex(0xE2E8F0), 0);
        lv_obj_center(ota_cur_lbl_);

        lv_obj_t* p_home = CreatePillBtn(wifi_ota_box_, "집 PC (192.168.219.100)", 294, 48, 0x1D4ED8, 0x60A5FA, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->ota_draft_url_ = "http://192.168.219.100:8003/xiaozhi/ota/";
            self->SaveOtaToNvs(false);
        }, this);
        lv_obj_align(p_home, LV_ALIGN_TOP_MID, 0, 158);

        lv_obj_t* p_def = CreatePillBtn(wifi_ota_box_, "공식 서버 (기본값)", 294, 48, 0x0F766E, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->ota_draft_url_.clear();
            self->SaveOtaToNvs(false);
        }, this);
        lv_obj_align(p_def, LV_ALIGN_TOP_MID, 0, 216);

        lv_obj_t* p_custom = CreatePillBtn(wifi_ota_box_, "직접 입력 (키보드)", 294, 48, 0x4C1D95, 0xC084FC, [](lv_event_t* e) {
            PlaySfxAsync(kSfxClickOnView());
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->OpenKeypadForOta();
        }, this);
        lv_obj_align(p_custom, LV_ALIGN_TOP_MID, 0, 274);

        lv_obj_t* p_reboot = CreatePillBtn(wifi_ota_box_, "저장+재부팅", 148, 46, 0x059669, 0x34D399, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->SaveOtaToNvs(true);
        }, this);
        lv_obj_align(p_reboot, LV_ALIGN_TOP_MID, -74, 342);

        lv_obj_t* p_back = CreatePillBtn(wifi_ota_box_, "뒤로", 112, 46, 0x334155, 0x64748B, [](lv_event_t* e) {
            PlaySfxAsync(kSfxClickOffView());
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->ShowWifiSubView(0);
        }, this);
        lv_obj_align(p_back, LV_ALIGN_TOP_MID, 68, 342);
    }

    // ===== Galaxy Watch Style Quick Panel (Swipe Down from top) =====
    void BuildQuickSettingsPanel(lv_obj_t* screen) {
        quick_panel_ = lv_obj_create(screen);
        MakeFullscreenPanel(quick_panel_, 0x070A12);

        // Top curved status bar (time + battery)
        quick_status_lbl_ = lv_label_create(quick_panel_);
        lv_obj_set_style_text_color(quick_status_lbl_, lv_color_hex(0x4ADE80), 0);
        lv_label_set_text(quick_status_lbl_, "배터리 --%");
        lv_obj_align(quick_status_lbl_, LV_ALIGN_TOP_MID, 0, 26);

        // Row 1 (y = -76): Flashlight | Mute/Sound | Auto-Sleep
        quick_torch_btn_ = CreateRoundToggle(quick_panel_, "손전등", 84, 0x423009, 0xFBBF24, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->OpenFlashlight();
        }, this);
        lv_obj_align(quick_torch_btn_, LV_ALIGN_CENTER, -98, -76);

        quick_mute_btn_ = CreateRoundToggle(quick_panel_, "소리", 84, 0x0C3559, 0x38BDF8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            auto* codec = Board::GetInstance().GetAudioCodec();
            if (!codec) return;
            int cur = codec->output_volume();
            int next = 0;
            if (cur > 0) {
                self->prev_volume_ = cur;
                next = 0;
            } else {
                next = (self->prev_volume_ > 0) ? self->prev_volume_ : 70;
            }
            Application::GetInstance().Schedule([next]() {
                if (auto* c = Board::GetInstance().GetAudioCodec()) c->SetOutputVolume(next);
            });
            self->is_muted_ = (next == 0);
            if (self->vol_slider_) lv_slider_set_value(self->vol_slider_, next, LV_ANIM_OFF);
            if (self->quick_mute_lbl_) lv_label_set_text(self->quick_mute_lbl_, self->is_muted_ ? "무음" : "소리");
            lv_obj_set_style_bg_color(self->quick_mute_btn_, lv_color_hex(self->is_muted_ ? 0x591C2B : 0x0C3559), 0);
            lv_obj_set_style_border_color(self->quick_mute_btn_, lv_color_hex(self->is_muted_ ? 0xFB7185 : 0x38BDF8), 0);
            if (next > 0) PlaySfxAsync(kSfxClickOnView());
        }, this, &quick_mute_lbl_);
        lv_obj_align(quick_mute_btn_, LV_ALIGN_CENTER, 0, -76);

        quick_sleep_btn_ = CreateRoundToggle(quick_panel_, "절전", 84, 0x282159, 0x818CF8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->sleep_enabled_ = !self->sleep_enabled_;
            self->SaveSleepConfigToNvs();
            PlaySfxAsync(self->sleep_enabled_ ? kSfxClickOnView() : kSfxClickOffView());
            self->RefreshQuickPanelUI();
        }, this, &quick_sleep_lbl_);
        lv_obj_align(quick_sleep_btn_, LV_ALIGN_CENTER, 98, -76);

        // Row 2 (y = 20): Brightness Step | Wi-Fi | Settings
        quick_bright_btn_ = CreateRoundToggle(quick_panel_, "80%", 84, 0x0D4542, 0x2DD4BF, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            auto* bl = Board::GetInstance().GetBacklight();
            int cur = bl ? bl->brightness() : 80;
            int next = (cur < 45) ? 65 : ((cur < 85) ? 100 : 30);
            Application::GetInstance().Schedule([next]() {
                if (auto* b = Board::GetInstance().GetBacklight()) b->SetBrightness(next);
            });
            if (self->bright_slider_) lv_slider_set_value(self->bright_slider_, next, LV_ANIM_OFF);
            if (self->quick_bright_lbl_) lv_label_set_text_fmt(self->quick_bright_lbl_, "%d%%", next);
            PlaySfxAsync(kSfxDialTickView());
        }, this, &quick_bright_lbl_);
        lv_obj_align(quick_bright_btn_, LV_ALIGN_CENTER, -98, 20);

        lv_obj_t* q_wifi = CreateRoundToggle(quick_panel_, "Wi-Fi", 84, 0x1E3A8A, 0x60A5FA, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            PlaySfxAsync(kSfxClickOnView());
            self->OpenApp(kAppWifi);
        }, this);
        lv_obj_align(q_wifi, LV_ALIGN_CENTER, 0, 20);

        lv_obj_t* q_set = CreateRoundToggle(quick_panel_, "설정", 84, 0x1E293B, 0x94A3B8, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->CloseQuickSettings();
            self->OpenApp(kAppSettings);
        }, this);
        lv_obj_align(q_set, LV_ALIGN_CENTER, 98, 20);

        // Compact bottom sliders (Brightness + Volume)
        bright_slider_ = lv_slider_create(quick_panel_);
        lv_obj_set_size(bright_slider_, 240, 18);
        lv_slider_set_range(bright_slider_, 10, 100);
        lv_obj_set_style_bg_color(bright_slider_, lv_color_hex(0x2DD4BF), LV_PART_INDICATOR);
        lv_obj_align(bright_slider_, LV_ALIGN_TOP_MID, 0, 326);
        lv_obj_add_event_cb(bright_slider_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int val = lv_slider_get_value(lv_event_get_target_obj(e));
            if (self->quick_bright_lbl_) lv_label_set_text_fmt(self->quick_bright_lbl_, "%d%%", val);
            Application::GetInstance().Schedule([val]() {
                if (auto* bl = Board::GetInstance().GetBacklight()) bl->SetBrightness(val);
            });
        }, LV_EVENT_VALUE_CHANGED, this);

        vol_slider_ = lv_slider_create(quick_panel_);
        lv_obj_set_size(vol_slider_, 240, 18);
        lv_slider_set_range(vol_slider_, 0, 100);
        lv_obj_set_style_bg_color(vol_slider_, lv_color_hex(0x38BDF8), LV_PART_INDICATOR);
        lv_obj_align(vol_slider_, LV_ALIGN_TOP_MID, 0, 370);
        lv_obj_add_event_cb(vol_slider_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int val = lv_slider_get_value(lv_event_get_target_obj(e));
            self->is_muted_ = (val == 0);
            if (val > 0) self->prev_volume_ = val;
            Application::GetInstance().Schedule([val]() {
                if (auto* codec = Board::GetInstance().GetAudioCodec()) codec->SetOutputVolume(val);
            });
        }, LV_EVENT_VALUE_CHANGED, this);

        lv_obj_t* hint = lv_label_create(quick_panel_);
        lv_label_set_text(hint, "위로 올려 닫기");
        lv_obj_set_style_text_color(hint, lv_color_hex(0x64748B), 0);
        lv_obj_align(hint, LV_ALIGN_BOTTOM_MID, 0, -18);

        lv_obj_add_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);

        // Flashlight fullscreen pure-white overlay
        flashlight_panel_ = lv_obj_create(screen);
        MakeFullscreenPanel(flashlight_panel_, 0xFFFFFF);
        lv_obj_add_flag(flashlight_panel_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(flashlight_panel_, [](lv_event_t* e) {
            static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e))->CloseFlashlight();
        }, LV_EVENT_SHORT_CLICKED, this);
        lv_obj_add_flag(flashlight_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    // ===== Global Swipe Gesture Handler =====
    static void GestureEventCb(lv_event_t* e) {
        auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
        if (self->touch_locked_) return;
        lv_indev_t* indev = lv_indev_active();
        if (indev == nullptr) return;
        lv_dir_t dir = lv_indev_get_gesture_dir(indev);
        if (dir == LV_DIR_NONE) return;

        self->last_gesture_us_ = esp_timer_get_time();

        if (self->IsFlashlightOpen()) {
            lv_indev_wait_release(indev);
            self->CloseFlashlight();
            return;
        }

        if (dir == LV_DIR_BOTTOM && !self->IsQuickOpen()) {
            lv_indev_wait_release(indev);
            self->OpenQuickSettings();
        } else if (dir == LV_DIR_TOP) {
            lv_indev_wait_release(indev);
            self->NavigateBack();
        } else if (!self->IsQuickOpen() && !self->IsCardOpen()) {
            if (self->active_app_ == kAppFidget) {
                // Inside Digital Fidget Hub: Left/Right swipes switch between the 5 fidget toys!
                if (dir == LV_DIR_LEFT) {
                    lv_indev_wait_release(indev);
                    self->SwitchFidgetToy(static_cast<int>(self->fidget_toy_) + 1, true);
                } else if (dir == LV_DIR_RIGHT) {
                    lv_indev_wait_release(indev);
                    self->SwitchFidgetToy(static_cast<int>(self->fidget_toy_) - 1, true);
                }
            } else if (self->active_app_ == kAppWeather) {
                // Inside Native Weather App: 0ms Left/Right swipe cycles Today <-> Week 1-4 <-> Week 5-7!
                if (dir == LV_DIR_LEFT) {
                    lv_indev_wait_release(indev);
                    self->weather_subpage_ = (self->weather_subpage_ + 1) % 3;
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateWeatherUI();
                } else if (dir == LV_DIR_RIGHT) {
                    lv_indev_wait_release(indev);
                    self->weather_subpage_ = (self->weather_subpage_ + 2) % 3;
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateWeatherUI();
                }
            } else if (self->active_app_ == kAppSchedule) {
                // Inside Memo Pad & Schedule: 0ms Left/Right swipe switches Memo pages <-> Schedule!
                if (dir == LV_DIR_LEFT || dir == LV_DIR_RIGHT) {
                    lv_indev_wait_release(indev);
                    self->memo_del_confirm_idx_ = -1;
                    if (self->sched_subpage_ == 1) {
                        self->sched_subpage_ = 0;
                    } else {
                        int pages = std::max(1, (static_cast<int>(self->memos_.size()) + kMemoPerPage - 1) / kMemoPerPage);
                        if (dir == LV_DIR_LEFT) {
                            if (self->memo_page_ + 1 < pages) self->memo_page_++;
                            else self->sched_subpage_ = 1;
                        } else {
                            if (self->memo_page_ > 0) self->memo_page_--;
                            else self->sched_subpage_ = 1;
                        }
                    }
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateScheduleUI();
                }
            } else if (self->active_app_ == kAppSettings) {
                // Inside Settings: 0ms Left/Right swipe cycles Main <-> Sleep Timers <-> Battery Graph!
                if (dir == LV_DIR_LEFT) {
                    lv_indev_wait_release(indev);
                    self->settings_subpage_ = (self->settings_subpage_ + 1) % 3;
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateSettingsUI();
                } else if (dir == LV_DIR_RIGHT) {
                    lv_indev_wait_release(indev);
                    self->settings_subpage_ = (self->settings_subpage_ + 2) % 3;
                    PlaySfxAsync(kSfxDialTickView());
                    self->UpdateSettingsUI();
                }
            } else if (self->active_app_ == kAppCoupang) {
                // Inside Native Coupang App: 0ms Left/Right swipe switches products / cart pages!
                if (dir == LV_DIR_LEFT) {
                    lv_indev_wait_release(indev);
                    self->CoupangSwipeNext();
                } else if (dir == LV_DIR_RIGHT) {
                    lv_indev_wait_release(indev);
                    self->CoupangSwipePrev();
                }
            } else if (self->active_app_ == kAppNone) {
                if (dir == LV_DIR_LEFT) {
                    lv_indev_wait_release(indev);
                    self->GoToTopPage(static_cast<TopPage>(static_cast<int>(self->top_page_) + 1));
                } else if (dir == LV_DIR_RIGHT) {
                    lv_indev_wait_release(indev);
                    self->GoToTopPage(static_cast<TopPage>(static_cast<int>(self->top_page_) - 1));
                }
            }
        }
    }

public:
    static void rounder_event_cb(lv_event_t* e) {
        lv_area_t* area = (lv_area_t*)lv_event_get_param(e);
        uint16_t x1 = area->x1;
        uint16_t x2 = area->x2;
        uint16_t y1 = area->y1;
        uint16_t y2 = area->y2;

        area->x1 = (x1 >> 1) << 1;
        area->y1 = (y1 >> 1) << 1;
        area->x2 = ((x2 >> 1) << 1) + 1;
        area->y2 = ((y2 >> 1) << 1) + 1;
    }

    CustomLcdDisplay(esp_lcd_panel_io_handle_t io_handle,
                     esp_lcd_panel_handle_t panel_handle,
                     int width,
                     int height,
                     int offset_x,
                     int offset_y,
                     bool mirror_x,
                     bool mirror_y,
                     bool swap_xy,
                     Qmi8658Imu* imu = nullptr,
                     Pmic* pmic = nullptr,
                     std::function<void()> on_wifi_reset = nullptr,
                     std::function<void(bool)> on_sleep_toggle = nullptr,
                     std::function<void()> on_pwr_short_press = nullptr)
        : SpiLcdDisplay(io_handle, panel_handle,
                        width, height, offset_x, offset_y, mirror_x, mirror_y, swap_xy),
          on_wifi_reset_(std::move(on_wifi_reset)),
          on_sleep_toggle_(std::move(on_sleep_toggle)),
          on_pwr_short_press_(std::move(on_pwr_short_press)),
          imu_(imu),
          pmic_(pmic) {
    }

    void SetTouchLockOverlay(bool locked) {
        DisplayLockGuard lock(this);
        touch_locked_ = locked;
        if (!sleep_lock_shield_) return;
        if (locked) {
            lv_obj_remove_flag(sleep_lock_shield_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(sleep_lock_shield_);
        } else {
            lv_obj_add_flag(sleep_lock_shield_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    bool IsTouchLocked() const {
        return touch_locked_;
    }

    bool IsInsideSubScreen() const {
        return active_app_ != kAppNone || IsQuickOpen() || IsFlashlightOpen() || IsCardOpen() || top_page_ != kPageHome;
    }

    std::string SetHardwareAlarmByVoice(int hour, int minute, bool enabled) {
        DisplayLockGuard lock(this);
        if (enabled) {
            alarm_hour_ = std::max(0, std::min(23, hour));
            alarm_min_ = std::max(0, std::min(59, minute));
            alarm_enabled_ = true;
            alarm_ringing_ = false;
            alarm_last_fired_min_ = -1;
        } else {
            alarm_enabled_ = false;
            alarm_ringing_ = false;
        }
        UpdateAlarmUI();
        return enabled ? "보드 알람을 동기화했습니다." : "보드 알람을 껐습니다.";
    }

    std::string ShowPageByVoice(int page) {
        if (page == 1 || page == 2) {
            InfoSnapshot snap = FetchInfoSync(false);
            DisplayLockGuard lock(this);
            ApplyInfoSnapshot(snap);
            if (page == 1) weather_subpage_ = 0;
            OpenApp(page == 1 ? kAppWeather : kAppSchedule, false);
            return (page == 1) ? weather_text_ : schedule_text_;
        } else if (page == 3) {
            DisplayLockGuard lock(this);
            OpenApp(kAppTimer, false);
            return "타이머 화면을 열었습니다.";
        } else {
            DisplayLockGuard lock(this);
            CloseFlashlight();
            CloseQuickSettings();
            GoToTopPage(kPageHome);
            return "기본 화면으로 돌아왔습니다.";
        }
    }

    std::string ShowCardByVoice(const std::string& name) {
        if (name == "fidget") {
            DisplayLockGuard lock(this);
            OpenApp(kAppFidget, false);
            return "디지털 피젯 놀이를 열었습니다.";
        }
        if (name == "poke") {
            DisplayLockGuard lock(this);
            CloseFlashlight();
            CloseQuickSettings();
            GoToTopPage(kPageHome);
            TriggerNativeReaction("winking", kSfxNoseView());
            return "네이티브 톡톡 놀이를 시작했습니다.";
        }
        if (name == "weather_week" || name == "weekly_weather") {
            InfoSnapshot snap = FetchInfoSync(false);
            DisplayLockGuard lock(this);
            ApplyInfoSnapshot(snap);
            weather_subpage_ = 1;
            OpenApp(kAppWeather, false);
            return "주간 날씨 화면을 열었습니다.";
        }
        if (name == "weather") return ShowPageByVoice(1);
        if (name == "memo" || name == "memos" || name == "note") {
            InfoSnapshot snap = FetchInfoSync(false);
            DisplayLockGuard lock(this);
            ApplyInfoSnapshot(snap);
            sched_subpage_ = 0;
            memo_page_ = 0;
            OpenApp(kAppSchedule, false);
            return "메모장 화면을 열었습니다.";
        }
        if (name == "schedule") {
            InfoSnapshot snap = FetchInfoSync(false);
            DisplayLockGuard lock(this);
            ApplyInfoSnapshot(snap);
            sched_subpage_ = 1;
            OpenApp(kAppSchedule, false);
            return schedule_text_;
        }
        if (name == "timer") return ShowPageByVoice(3);
        if (name == "home") return ShowPageByVoice(0);
        if (name == "clock") {
            DisplayLockGuard lock(this);
            CloseQuickSettings();
            GoToTopPage(kPageClock);
            return "시계 화면을 열었습니다.";
        }
        if (name == "apps" || name == "launcher") {
            DisplayLockGuard lock(this);
            CloseQuickSettings();
            GoToTopPage(kPageLauncher);
            return "앱 목록을 열었습니다.";
        }
        if (name == "alarm") {
            DisplayLockGuard lock(this);
            OpenApp(kAppAlarm, false);
            return "알람 화면을 열었습니다.";
        }
        if (name == "calc" || name == "calculator") {
            DisplayLockGuard lock(this);
            OpenApp(kAppCalc, false);
            return "계산기 화면을 열었습니다.";
        }
        if (name == "crosshair" || name == "level") {
            DisplayLockGuard lock(this);
            OpenApp(kAppCrosshair, false);
            return "크로스헤어 수평계를 열었습니다.";
        }
        if (name == "gravity") {
            DisplayLockGuard lock(this);
            fidget_toy_ = kFidgetGravity;
            OpenApp(kAppFidget, false);
            return "자이로 구슬 피젯을 열었습니다.";
        }
        if (name == "settings") {
            DisplayLockGuard lock(this);
            settings_subpage_ = 0;
            OpenApp(kAppSettings, false);
            return "설정 화면을 열었습니다.";
        }
        if (name == "sleep") {
            DisplayLockGuard lock(this);
            settings_subpage_ = 1;
            OpenApp(kAppSettings, false);
            return "절전 시간 설정 화면을 열었습니다.";
        }
        if (name == "battery") {
            DisplayLockGuard lock(this);
            settings_subpage_ = 2;
            OpenApp(kAppSettings, false);
            return "배터리 사용량 그래프를 열었습니다.";
        }
        if (name == "wifi" || name == "ota") {
            DisplayLockGuard lock(this);
            OpenApp(kAppWifi, true);
            return "Wi-Fi 및 OTA 설정 화면을 열었습니다.";
        }
        if (name == "stock" || name == "portfolio" || name == "asset") {
            InfoSnapshot snap = FetchInfoSync(false);
            DisplayLockGuard lock(this);
            ApplyInfoSnapshot(snap);
            OpenApp(kAppStock, false);
            return "보유 자산 총액 화면을 열었습니다.";
        }
        if (name == "product_qr" || name == "qr") {
            DisplayLockGuard lock(this);
            OpenApp(kAppCoupang, false);
            RequestProductSendAndQr(-1, false);
            return "상품 QR 코드를 화면에 띄웠습니다.";
        }
        if (name == "coupang" || name == "naver" || name == "naver_shopping" || name == "shopping") {
            DisplayLockGuard lock(this);
            OpenApp(kAppCoupang, true);
            return (name == "naver" || name == "naver_shopping") ? "네이버 쇼핑 화면을 열었습니다." : "쇼핑 화면을 열었습니다.";
        }

        // Fallback: PC rendered card (e.g. coupang product images)
        {
            DisplayLockGuard lock(this);
            CloseQuickSettings();
        }
        ShowCardByName(name);
        return "화면에 카드를 표시했습니다.";
    }

    virtual void SetupUI() override {
        SpiLcdDisplay::SetupUI();

        DisplayLockGuard lock(this);
        lv_obj_t* screen = lv_screen_active();

        if (top_bar_ != nullptr) {
            lv_obj_set_style_pad_left(top_bar_, LV_HOR_RES * 22 / 100, 0);
            lv_obj_set_style_pad_right(top_bar_, LV_HOR_RES * 22 / 100, 0);
            lv_obj_align(top_bar_, LV_ALIGN_TOP_MID, 0, 18);
        }
        if (status_bar_ != nullptr) {
            lv_obj_set_style_pad_left(status_bar_, LV_HOR_RES * 18 / 100, 0);
            lv_obj_set_style_pad_right(status_bar_, LV_HOR_RES * 18 / 100, 0);
            lv_obj_align(status_bar_, LV_ALIGN_TOP_MID, 0, 18);
        }
        if (emoji_box_ != nullptr) {
            lv_obj_align(emoji_box_, LV_ALIGN_CENTER, 0, 0);
        }

        ApplyBubbleStyle();

        // Layer order (bottom -> top): Home Touch -> Clock -> Launcher -> App -> QuickSettings/Flashlight -> PC Card
        BuildHomePettingOverlay(screen);
        BuildClockPanel(screen);
        BuildLauncherPanel(screen);
        BuildAppPanel(screen);
        BuildQuickSettingsPanel(screen);
        SetupCardOverlay(screen);
        LoadSleepConfigFromNvs();

        // Topmost black shield for manual screen-off + touch lock (absorbs all touches & swipes)
        sleep_lock_shield_ = lv_obj_create(screen);
        lv_obj_set_size(sleep_lock_shield_, LV_HOR_RES, LV_VER_RES);
        lv_obj_set_style_radius(sleep_lock_shield_, 0, 0);
        lv_obj_set_style_border_width(sleep_lock_shield_, 0, 0);
        lv_obj_set_style_pad_all(sleep_lock_shield_, 0, 0);
        lv_obj_set_style_bg_color(sleep_lock_shield_, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(sleep_lock_shield_, LV_OPA_COVER, 0);
        lv_obj_remove_flag(sleep_lock_shield_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(sleep_lock_shield_, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_add_flag(sleep_lock_shield_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(sleep_lock_shield_, LV_ALIGN_CENTER, 0, 0);
        lv_obj_add_flag(sleep_lock_shield_, LV_OBJ_FLAG_HIDDEN);

        lv_obj_add_event_cb(screen, GestureEventCb, LV_EVENT_GESTURE, this);
        lv_display_add_event_cb(display_, rounder_event_cb, LV_EVENT_INVALIDATE_AREA, NULL);

        sec_timer_ = lv_timer_create([](lv_timer_t* t) {
            static_cast<CustomLcdDisplay*>(lv_timer_get_user_data(t))->OnSecondTick();
        }, 1000, this);

        anim_timer_ = lv_timer_create([](lv_timer_t* t) {
            static_cast<CustomLcdDisplay*>(lv_timer_get_user_data(t))->OnAnimTick();
        }, 125, this);
    }

    virtual bool SetEmotion(const char* emotion) override {
        // Keep the cute animated robot face alive even when offline or server is unreachable
        if (emotion != nullptr &&
            (strcmp(emotion, "cloud_off") == 0 ||
             strcmp(emotion, "cancel") == 0 ||
             strcmp(emotion, "warning") == 0 ||
             strcmp(emotion, "gear") == 0)) {
            return SpiLcdDisplay::SetEmotion("neutral");
        }
        return SpiLcdDisplay::SetEmotion(emotion);
    }

    virtual void SetChatMessage(const char* role, const char* content) override {
        SpiLcdDisplay::SetChatMessage(role, content);
        DisplayLockGuard lock(this);
        if (poke_active_ && content != nullptr && content[0] != '\0') {
            poke_active_ = false;
        }
        int chars = CountUtf8Chars(content);
        ApplyBubbleStyle(chars);
    }

    virtual void SetTheme(Theme* theme) override {
        SpiLcdDisplay::SetTheme(theme);
        DisplayLockGuard lock(this);
        ApplyBubbleStyle();
    }
};

class CustomBacklight : public Backlight {
public:
    CustomBacklight(esp_lcd_panel_io_handle_t panel_io) : Backlight(), panel_io_(panel_io) {}

protected:
    esp_lcd_panel_io_handle_t panel_io_;

    virtual void SetBrightnessImpl(uint8_t brightness) override {
        auto display = Board::GetInstance().GetDisplay();
        DisplayLockGuard lock(display);
        uint8_t data[1] = {((uint8_t)((255 * brightness) / 100))};
        int lcd_cmd = 0x51;
        lcd_cmd &= 0xff;
        lcd_cmd <<= 8;
        lcd_cmd |= LCD_OPCODE_WRITE_CMD << 24;
        esp_lcd_panel_io_tx_param(panel_io_, lcd_cmd, &data, sizeof(data));
    }
};

class WaveshareEsp32s3TouchAMOLED1inch75 : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_;
    Pmic* pmic_ = nullptr;
    Qmi8658Imu imu_;
    Button boot_button_;
    CustomLcdDisplay* display_;
    CustomBacklight* backlight_;
    esp_io_expander_handle_t io_expander = NULL;
    PowerSaveTimer* power_save_timer_;
    bool user_sleep_enabled_ = true;
    std::atomic<bool> manual_screen_off_{false};
    int64_t last_touch_wake_us_ = 0;

    void EnterManualScreenOff() {
        manual_screen_off_.store(true);
        if (display_) display_->SetTouchLockOverlay(true);
        if (backlight_) backlight_->SetBrightness(0, false);
        ESP_LOGI(TAG, "Manual screen-off + touch lock enabled");
    }

    void WakeFromManualScreenOff() {
        if (!manual_screen_off_.exchange(false)) return;
        if (display_) {
            display_->SetTouchLockOverlay(false);
            display_->SetPowerSaveMode(false);
        }
        if (backlight_) backlight_->RestoreBrightness();
        if (power_save_timer_) power_save_timer_->WakeUp();
        ESP_LOGI(TAG, "Woke from manual screen-off + touch lock");
    }

    void ToggleManualScreenOff() {
        if (manual_screen_off_.load()) {
            WakeFromManualScreenOff();
        } else {
            EnterManualScreenOff();
        }
    }

    void InitializePowerSaveTimer() {
        Settings st("wifi", false);
        user_sleep_enabled_ = st.GetBool("sleep_mode", true);
        power_save_timer_ = new PowerSaveTimer(-1, 60, 300);
        power_save_timer_->OnEnterSleepMode([this]() {
            if (!manual_screen_off_.load()) {
                GetDisplay()->SetPowerSaveMode(true);
                GetBacklight()->SetBrightness(20);
            }
        });
        power_save_timer_->OnExitSleepMode([this]() {
            if (!manual_screen_off_.load()) {
                GetDisplay()->SetPowerSaveMode(false);
                GetBacklight()->RestoreBrightness();
            }
        });
        power_save_timer_->OnShutdownRequest([this](){
            pmic_->PowerOff(); });
        power_save_timer_->SetEnabled(user_sleep_enabled_);
    }

    void InitializeCodecI2c() {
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

    void InitializeTca9554(void) {
        esp_err_t ret = esp_io_expander_new_i2c_tca9554(i2c_bus_, I2C_ADDRESS, &io_expander);
        if (ret != ESP_OK)
            ESP_LOGE(TAG, "TCA9554 create returned error");
        ret = esp_io_expander_set_dir(io_expander, IO_EXPANDER_PIN_NUM_4, IO_EXPANDER_INPUT);
        ESP_ERROR_CHECK(ret);
    }

    void InitializeAxp2101() {
        ESP_LOGI(TAG, "Init AXP2101");
        pmic_ = new Pmic(i2c_bus_, 0x34);
    }

    void InitializeImu() {
        imu_.Init(i2c_bus_);
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.sclk_io_num = EXAMPLE_PIN_NUM_LCD_PCLK;
        buscfg.data0_io_num = EXAMPLE_PIN_NUM_LCD_DATA0;
        buscfg.data1_io_num = EXAMPLE_PIN_NUM_LCD_DATA1;
        buscfg.data2_io_num = EXAMPLE_PIN_NUM_LCD_DATA2;
        buscfg.data3_io_num = EXAMPLE_PIN_NUM_LCD_DATA3;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        buscfg.flags = SPICOMMON_BUSFLAG_QUAD;
        ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            // If screen is manually locked off, side button wakes it cleanly first!
            if (manual_screen_off_.load()) {
                WakeFromManualScreenOff();
                return;
            }
            auto& app = Application::GetInstance();
            // If user is inside Fidget Hub / App / Quick Panel / Wi-Fi UI, BOOT button cleanly exits to Home!
            if (display_ && display_->IsInsideSubScreen()) {
                display_->ShowPageByVoice(0);
                return;
            }
            if (app.GetDeviceState() == kDeviceStateStarting) {
                if (display_) {
                    display_->ShowCardByVoice("wifi");
                }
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

        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = EXAMPLE_PIN_NUM_LCD_CS;
        io_config.dc_gpio_num = GPIO_NUM_NC;
        io_config.spi_mode = 0;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 32;
        io_config.lcd_param_bits = 8;
        io_config.flags.quad_mode = true;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &panel_io));

        ESP_LOGD(TAG, "Install LCD driver");
        const co5300_vendor_config_t vendor_config = {
            .init_cmds = &vendor_specific_init[0],
            .init_cmds_size = sizeof(vendor_specific_init) / sizeof(co5300_lcd_init_cmd_t),
            .flags = {
                .use_qspi_interface = 1,
            }};

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = EXAMPLE_PIN_NUM_LCD_RST;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        panel_config.vendor_config = (void*)&vendor_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_co5300(panel_io, &panel_config, &panel));
        esp_lcd_panel_set_gap(panel, 0x06, 0);
        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, false);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        esp_lcd_panel_disp_on_off(panel, true);
        display_ = new CustomLcdDisplay(
            panel_io, panel,
            DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
            DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY,
            &imu_, pmic_,
            [this]() {
                // Ensure EnterWifiConfigMode succeeds from ANY state (even Activating/Unknown)
                auto& app = Application::GetInstance();
                auto st = app.GetDeviceState();
                if (st != kDeviceStateStarting && st != kDeviceStateIdle &&
                    st != kDeviceStateListening && st != kDeviceStateSpeaking &&
                    st != kDeviceStateNotifying) {
                    app.SetDeviceState(kDeviceStateIdle);
                }
                EnterWifiConfigMode();
            },
            [this](bool enabled) {
                user_sleep_enabled_ = enabled;
                bool dischg = pmic_ ? pmic_->IsDischarging() : true;
                power_save_timer_->SetEnabled(enabled && dischg);
                power_save_timer_->WakeUp();
            },
            [this]() {
                ToggleManualScreenOff();
            });
        backlight_ = new CustomBacklight(panel_io);
        backlight_->RestoreBrightness();
    }

    void InitializeTouch() {
        esp_lcd_touch_handle_t tp;
        esp_lcd_touch_config_t tp_cfg = {
            .x_max = DISPLAY_WIDTH - 1,
            .y_max = DISPLAY_HEIGHT - 1,
            .rst_gpio_num = PIN_NUM_TOUCH_RST,
            .int_gpio_num = PIN_NUM_TOUCH_INT,
            .levels = {
                .reset = 0,
                .interrupt = 0,
            },
            .flags = {
                .swap_xy = 0,
                .mirror_x = 1,
                .mirror_y = 1,
            },
        };
        esp_lcd_panel_io_handle_t tp_io_handle = NULL;
        esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST9217_CONFIG();
        tp_io_config.scl_speed_hz = 400 * 1000;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_, &tp_io_config, &tp_io_handle));
        ESP_LOGI(TAG, "Initialize touch controller");
        ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst9217(tp_io_handle, &tp_cfg, &tp));
        const lvgl_port_touch_cfg_t touch_cfg = {
            .disp = lv_display_get_default(),
            .handle = tp,
        };
        lv_indev_t* touch_indev = lvgl_port_add_touch(&touch_cfg);
        if (touch_indev != nullptr) {
            // Wake immediately from auto-dim on touch, EXCEPT when manually screen-locked!
            lv_indev_add_event_cb(touch_indev, [](lv_event_t* e) {
                auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch75*>(lv_event_get_user_data(e));
                if (!self || self->manual_screen_off_.load()) return;
                int64_t now_us = esp_timer_get_time();
                if (now_us - self->last_touch_wake_us_ < 400000LL) return;
                self->last_touch_wake_us_ = now_us;
                Application::GetInstance().Schedule([self]() {
                    if (self->power_save_timer_ && !self->manual_screen_off_.load()) {
                        self->power_save_timer_->WakeUp();
                    }
                });
            }, LV_EVENT_PRESSED, this);
        }
        ESP_LOGI(TAG, "Touch panel initialized successfully");
    }

    void InitializeTools() {
        auto &mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.system.reconfigure_wifi",
            "End this conversation and enter WiFi configuration mode.\n"
            "**CAUTION** You must ask the user to confirm this action.",
            PropertyList(), [this](const PropertyList& properties) {
                EnterWifiConfigMode();
                return true;
            });

        mcp_server.AddTool("self.ui.show_weather",
            "Fetch current local weather, display the native weather screen on the device, and return the weather text.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(1);
            });

        mcp_server.AddTool("self.ui.show_schedule",
            "Fetch today's schedule and alarms, display the native schedule screen on the device, and return the schedule text.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(2);
            });

        mcp_server.AddTool("self.ui.show_timer",
            "Display the native timer screen on the device.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(3);
            });

        mcp_server.AddTool("self.ui.show_home",
            "Return the device screen to the main robot face home screen.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(0);
            });

        mcp_server.AddTool("self.ui.show_card",
            "Display a native app or PC card on the device (fidget, clock, apps, weather, weather_week, memo, schedule, alarm, timer, calc, crosshair, gravity, poke, settings, sleep, battery, wifi, coupang, naver, product_qr, stock).",
            PropertyList({Property("name", kPropertyTypeString)}),
            [this](const PropertyList& properties) {
                return display_->ShowCardByVoice(properties["name"].value<std::string>());
            });

        mcp_server.AddTool("self.alarm.set",
            "Synchronize the device's built-in offline hardware alarm (hour 0-23, minute 0-59, enabled bool).",
            PropertyList({
                Property("hour", kPropertyTypeInteger, 0, 23),
                Property("minute", kPropertyTypeInteger, 0, 59),
                Property("enabled", kPropertyTypeBoolean),
            }),
            [this](const PropertyList& properties) {
                int h = properties["hour"].value<int>();
                int m = properties["minute"].value<int>();
                bool en = properties["enabled"].value<bool>();
                return display_->SetHardwareAlarmByVoice(h, m, en);
            });
    }

public:
    WaveshareEsp32s3TouchAMOLED1inch75() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializePowerSaveTimer();
        InitializeCodecI2c();
#if CONFIG_BOARD_TYPE_WAVESHARE_ESP32_S3_TOUCH_AMOLED_1_75
        InitializeTca9554();
#endif
        InitializeAxp2101();
        InitializeImu();
        InitializeSpi();
        InitializeDisplay();
        InitializeTouch();
        InitializeButtons();
        InitializeTools();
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
        return backlight_;
    }

    virtual bool GetBatteryLevel(int &level, bool &charging, bool &discharging) override {
        static bool initialized = false;
        static bool last_discharging = false;
        charging = pmic_->IsCharging();
        discharging = pmic_->IsDischarging();
        if (!initialized || discharging != last_discharging) {
            power_save_timer_->SetEnabled(user_sleep_enabled_ && discharging);
            last_discharging = discharging;
            initialized = true;
        }
        level = pmic_->GetBatteryLevel();
        return true;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (level != PowerSaveLevel::LOW_POWER) {
            if (manual_screen_off_.load()) {
                WakeFromManualScreenOff();
            } else {
                power_save_timer_->WakeUp();
            }
        }
        WifiBoard::SetPowerSaveLevel(level);
    }
};

DECLARE_BOARD(WaveshareEsp32s3TouchAMOLED1inch75);
