#include "wifi_board.h"
#include "display/lcd_display.h"
#include "esp_lcd_co5300.h"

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
#include "esp_io_expander_tca9554.h"
#include "settings.h"
#include <esp_heap_caps.h>
#include <cstring>
#define CARD_SERVER_BASE "http://192.168.219.100:8004"
#include <esp_lcd_touch_cst9217.h>
#include <esp_lvgl_port.h>
#include <esp_http_client.h>

#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lvgl.h>
#include <atomic>
#include <functional>
#include <cstdio>
#include <string>

#define TAG "WaveshareEsp32s3TouchAMOLED1inch75"
#define INFO_SERVER_URL "http://192.168.219.100:8004/api/info"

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
private:
    std::function<void()> on_wifi_reset_;
    lv_obj_t* quick_panel_ = nullptr;
    lv_obj_t* bright_label_ = nullptr;
    lv_obj_t* bright_slider_ = nullptr;
    lv_obj_t* vol_label_ = nullptr;
    lv_obj_t* vol_slider_ = nullptr;
    lv_obj_t* batt_info_label_ = nullptr;

    lv_obj_t* page_panel_ = nullptr;
    lv_obj_t* page_title_ = nullptr;
    lv_obj_t* page_body_ = nullptr;
    lv_obj_t* page_dots_ = nullptr;
    lv_obj_t* refresh_btn_ = nullptr;
    lv_obj_t* home_btn_ = nullptr;

    lv_obj_t* timer_box_ = nullptr;
    lv_obj_t* timer_label_ = nullptr;
    lv_obj_t* timer_start_lbl_ = nullptr;
    lv_timer_t* countdown_timer_ = nullptr;
    int timer_remain_sec_ = 0;
    bool timer_running_ = false;
    bool timer_done_ = false;

    int current_page_ = 0;  // 0: 메인(로봇), 1: 날씨, 2: 일정, 3: 타이머
    std::string weather_text_ = "날씨 불러오는 중...";
    std::string schedule_text_ = "일정 불러오는 중...";
    std::atomic<bool> fetching_{false};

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

public:
    std::string ShowCardByVoice(const std::string& name) {
        {
            DisplayLockGuard lock(this);
            if (quick_panel_ != nullptr && !lv_obj_has_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN)) {
                CloseQuickSettings();
            }
        }
        ShowCardByName(name);
        return "화면에 카드를 표시했습니다.";
    }
private:

    void ApplyBubbleStyle() {
        if (bottom_bar_ != nullptr) {
            lv_obj_set_width(bottom_bar_, 310);
            lv_obj_set_height(bottom_bar_, LV_SIZE_CONTENT);
            lv_obj_set_style_max_height(bottom_bar_, 115, 0);
            lv_obj_set_style_radius(bottom_bar_, 18, 0);
            lv_obj_set_style_bg_color(bottom_bar_, lv_color_hex(0x1C1C1E), 0);
            lv_obj_set_style_bg_opa(bottom_bar_, LV_OPA_90, 0);
            lv_obj_set_style_border_width(bottom_bar_, 2, 0);
            lv_obj_set_style_border_color(bottom_bar_, lv_color_hex(0x6E6E73), 0);
            lv_obj_set_style_pad_top(bottom_bar_, 10, 0);
            lv_obj_set_style_pad_bottom(bottom_bar_, 10, 0);
            lv_obj_set_style_pad_left(bottom_bar_, 16, 0);
            lv_obj_set_style_pad_right(bottom_bar_, 16, 0);
            lv_obj_align(bottom_bar_, LV_ALIGN_BOTTOM_MID, 0, -54);
        }
        if (chat_message_label_ != nullptr) {
            lv_obj_set_width(chat_message_label_, 274);
            lv_label_set_long_mode(chat_message_label_, LV_LABEL_LONG_WRAP);
            lv_obj_set_style_text_align(chat_message_label_, LV_TEXT_ALIGN_CENTER, 0);
            lv_obj_set_style_text_color(chat_message_label_, lv_color_hex(0xFFFFFF), 0);
            lv_obj_align(chat_message_label_, LV_ALIGN_CENTER, 0, 0);
        }
    }

    static bool FetchInfoSync(std::string& out_weather, std::string& out_schedule) {
        std::string resp;
        esp_http_client_config_t cfg = {};
        cfg.url = INFO_SERVER_URL;
        cfg.timeout_ms = 3500;

        esp_http_client_handle_t client = esp_http_client_init(&cfg);
        if (client != nullptr) {
            if (esp_http_client_open(client, 0) == ESP_OK) {
                esp_http_client_fetch_headers(client);
                char buf[256];
                int n = 0;
                while ((n = esp_http_client_read(client, buf, sizeof(buf) - 1)) > 0 && resp.size() < 4096) {
                    buf[n] = '\0';
                    resp.append(buf, n);
                }
                esp_http_client_close(client);
            }
            esp_http_client_cleanup(client);
        }

        if (resp.empty()) return false;

        cJSON* root = cJSON_Parse(resp.c_str());
        if (root == nullptr) return false;

        bool ok = false;
        cJSON* w = cJSON_GetObjectItem(root, "weather");
        cJSON* s = cJSON_GetObjectItem(root, "schedule");
        if (cJSON_IsString(w) && w->valuestring) {
            out_weather = w->valuestring;
            ok = true;
        }
        if (cJSON_IsString(s) && s->valuestring) {
            out_schedule = s->valuestring;
            ok = true;
        }
        cJSON_Delete(root);
        return ok;
    }

    static void FetchInfoTask(void* arg) {
        auto* self = static_cast<CustomLcdDisplay*>(arg);
        std::string new_weather;
        std::string new_schedule;
        FetchInfoSync(new_weather, new_schedule);
        self->fetching_.store(false);

        Application::GetInstance().Schedule([self, new_weather, new_schedule]() {
            DisplayLockGuard lock(self);
            if (!new_weather.empty()) self->weather_text_ = new_weather;
            else if (self->weather_text_ == "날씨 불러오는 중...") self->weather_text_ = "PC 정보 서버에\n연결할 수 없습니다\n(포트 8004 확인)";

            if (!new_schedule.empty()) self->schedule_text_ = new_schedule;
            else if (self->schedule_text_ == "일정 불러오는 중...") self->schedule_text_ = "PC 정보 서버에\n연결할 수 없습니다\n(포트 8004 확인)";

            if (self->current_page_ == 1 && self->page_body_ != nullptr) {
                lv_label_set_text(self->page_body_, self->weather_text_.c_str());
            } else if (self->current_page_ == 2 && self->page_body_ != nullptr) {
                lv_label_set_text(self->page_body_, self->schedule_text_.c_str());
            }
        });

        vTaskDelete(nullptr);
    }

    void RequestInfoRefresh() {
        bool expected = false;
        if (fetching_.compare_exchange_strong(expected, true)) {
            xTaskCreate(FetchInfoTask, "info_fetch", 4096, this, 2, nullptr);
        }
    }

    void UpdateTimerDisplay() {
        if (timer_label_ == nullptr) return;
        if (timer_done_) {
            lv_label_set_text(timer_label_, "타이머 종료!");
            lv_obj_set_style_text_color(timer_label_, lv_color_hex(0xFF453A), 0);
        } else {
            int mins = timer_remain_sec_ / 60;
            int secs = timer_remain_sec_ % 60;
            lv_label_set_text_fmt(timer_label_, "%02d : %02d", mins, secs);
            lv_obj_set_style_text_color(
                timer_label_,
                timer_running_ ? lv_color_hex(0x60D2FF) : lv_color_hex(0xFFFFFF),
                0);
        }
        if (timer_start_lbl_ != nullptr) {
            lv_label_set_text(timer_start_lbl_, timer_running_ ? "일시정지" : "시작");
        }
    }

    void OpenQuickSettings() {
        if (quick_panel_ == nullptr) return;
        auto& board = Board::GetInstance();
        int bright = board.GetBacklight() ? board.GetBacklight()->brightness() : 80;
        int vol = board.GetAudioCodec() ? board.GetAudioCodec()->output_volume() : 70;
        int batt = 0;
        bool chg = false, dischg = false;
        board.GetBatteryLevel(batt, chg, dischg);

        lv_slider_set_value(bright_slider_, bright, LV_ANIM_OFF);
        lv_label_set_text_fmt(bright_label_, "밝기  %d%%", bright);
        lv_slider_set_value(vol_slider_, vol, LV_ANIM_OFF);
        lv_label_set_text_fmt(vol_label_, "소리  %d%%", vol);
        lv_label_set_text_fmt(batt_info_label_, "배터리 %d%%%s", batt, chg ? " (충전중)" : "");

        lv_obj_remove_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(quick_panel_);
    }

    void CloseQuickSettings() {
        if (quick_panel_ != nullptr) {
            lv_obj_add_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    void SwitchPage(int page, bool trigger_fetch = true) {
        if (quick_panel_ != nullptr && !lv_obj_has_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN)) {
            CloseQuickSettings();
        }
        current_page_ = (page + 4) % 4;
        if (page_panel_ == nullptr) return;

        if (current_page_ == 0) {
            lv_obj_add_flag(page_panel_, LV_OBJ_FLAG_HIDDEN);
            HideCard();
            return;
        }

        if (current_page_ == 1) {
            lv_label_set_text(page_title_, "날씨");
            lv_label_set_text(page_body_, weather_text_.c_str());
            lv_label_set_text(page_dots_, "○  ●  ○  ○");
            lv_obj_remove_flag(page_body_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(timer_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(refresh_btn_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_align(home_btn_, LV_ALIGN_BOTTOM_MID, 66, -70);
            if (trigger_fetch) RequestInfoRefresh();
            ShowCardByName("weather");
        } else if (current_page_ == 2) {
            lv_label_set_text(page_title_, "오늘 일정");
            lv_label_set_text(page_body_, schedule_text_.c_str());
            lv_label_set_text(page_dots_, "○  ○  ●  ○");
            lv_obj_remove_flag(page_body_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(timer_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(refresh_btn_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_align(home_btn_, LV_ALIGN_BOTTOM_MID, 66, -70);
            if (trigger_fetch) RequestInfoRefresh();
            ShowCardByName("schedule");
        } else if (current_page_ == 3) {
            lv_label_set_text(page_title_, "타이머");
            lv_label_set_text(page_dots_, "○  ○  ○  ●");
            lv_obj_add_flag(page_body_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(timer_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(refresh_btn_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_align(home_btn_, LV_ALIGN_BOTTOM_MID, 0, -68);
            UpdateTimerDisplay();
            ShowCardByName("timer");
        }

        lv_obj_remove_flag(page_panel_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(page_panel_);
    }

    void CreateOverlayPanels(lv_obj_t* screen) {
        page_panel_ = lv_obj_create(screen);
        lv_obj_set_size(page_panel_, LV_HOR_RES, LV_VER_RES);
        lv_obj_set_style_radius(page_panel_, 0, 0);
        lv_obj_set_style_border_width(page_panel_, 0, 0);
        lv_obj_set_style_bg_color(page_panel_, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(page_panel_, LV_OPA_COVER, 0);
        lv_obj_set_scrollbar_mode(page_panel_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(page_panel_, LV_ALIGN_CENTER, 0, 0);

        page_title_ = lv_label_create(page_panel_);
        lv_obj_set_style_text_color(page_title_, lv_color_hex(0x60D2FF), 0);
        lv_obj_align(page_title_, LV_ALIGN_TOP_MID, 0, 44);

        page_body_ = lv_label_create(page_panel_);
        lv_obj_set_width(page_body_, 330);
        lv_label_set_long_mode(page_body_, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_align(page_body_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(page_body_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(page_body_, LV_ALIGN_CENTER, 0, -14);

        timer_box_ = lv_obj_create(page_panel_);
        lv_obj_set_size(timer_box_, 340, 230);
        lv_obj_set_style_bg_opa(timer_box_, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(timer_box_, 0, 0);
        lv_obj_set_style_pad_all(timer_box_, 0, 0);
        lv_obj_set_scrollbar_mode(timer_box_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(timer_box_, LV_ALIGN_CENTER, 0, 2);

        timer_label_ = lv_label_create(timer_box_);
        lv_label_set_text(timer_label_, "00 : 00");
        lv_obj_set_style_text_color(timer_label_, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(timer_label_, LV_ALIGN_TOP_MID, 0, 12);

        auto make_timer_btn = [this](const char* text, int x_off, int y_off, uint32_t color, lv_event_cb_t cb) -> lv_obj_t* {
            lv_obj_t* btn = lv_button_create(timer_box_);
            lv_obj_set_size(btn, 126, 46);
            lv_obj_set_style_radius(btn, 23, 0);
            lv_obj_set_style_bg_color(btn, lv_color_hex(color), 0);
            lv_obj_align(btn, LV_ALIGN_TOP_MID, x_off, y_off);
            lv_obj_t* lbl = lv_label_create(btn);
            lv_label_set_text(lbl, text);
            lv_obj_center(lbl);
            lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, this);
            return lbl;
        };

        make_timer_btn("+1분", -70, 76, 0x2C2C2E, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_done_ = false;
            self->timer_remain_sec_ += 60;
            self->UpdateTimerDisplay();
        });
        make_timer_btn("+5분", 70, 76, 0x2C2C2E, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_done_ = false;
            self->timer_remain_sec_ += 300;
            self->UpdateTimerDisplay();
        });
        timer_start_lbl_ = make_timer_btn("시작", -70, 134, 0x2C5AA0, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            if (self->timer_remain_sec_ > 0) {
                self->timer_done_ = false;
                self->timer_running_ = !self->timer_running_;
                self->UpdateTimerDisplay();
            }
        });
        make_timer_btn("초기화", 70, 134, 0x3A3A3C, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->timer_running_ = false;
            self->timer_done_ = false;
            self->timer_remain_sec_ = 0;
            self->UpdateTimerDisplay();
        });

        lv_obj_add_flag(timer_box_, LV_OBJ_FLAG_HIDDEN);

        refresh_btn_ = lv_button_create(page_panel_);
        lv_obj_set_size(refresh_btn_, 120, 44);
        lv_obj_set_style_radius(refresh_btn_, 22, 0);
        lv_obj_set_style_bg_color(refresh_btn_, lv_color_hex(0x2C5AA0), 0);
        lv_obj_align(refresh_btn_, LV_ALIGN_BOTTOM_MID, -66, -70);
        lv_obj_t* ref_lbl = lv_label_create(refresh_btn_);
        lv_label_set_text(ref_lbl, "새로고침");
        lv_obj_center(ref_lbl);
        lv_obj_add_event_cb(refresh_btn_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->RequestInfoRefresh();
        }, LV_EVENT_CLICKED, this);

        home_btn_ = lv_button_create(page_panel_);
        lv_obj_set_size(home_btn_, 110, 44);
        lv_obj_set_style_radius(home_btn_, 22, 0);
        lv_obj_set_style_bg_color(home_btn_, lv_color_hex(0x2C2C2E), 0);
        lv_obj_align(home_btn_, LV_ALIGN_BOTTOM_MID, 66, -70);
        lv_obj_t* home_lbl = lv_label_create(home_btn_);
        lv_label_set_text(home_lbl, "홈");
        lv_obj_center(home_lbl);
        lv_obj_add_event_cb(home_btn_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->SwitchPage(0);
        }, LV_EVENT_CLICKED, this);

        page_dots_ = lv_label_create(page_panel_);
        lv_obj_set_style_text_color(page_dots_, lv_color_hex(0x8E8E93), 0);
        lv_obj_align(page_dots_, LV_ALIGN_BOTTOM_MID, 0, -28);

        lv_obj_add_flag(page_panel_, LV_OBJ_FLAG_HIDDEN);

        countdown_timer_ = lv_timer_create([](lv_timer_t* t) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_timer_get_user_data(t));
            if (self->timer_running_ && self->timer_remain_sec_ > 0) {
                self->timer_remain_sec_--;
                if (self->timer_remain_sec_ == 0) {
                    self->timer_running_ = false;
                    self->timer_done_ = true;
                    self->SwitchPage(3, false);
                    Application::GetInstance().Schedule([]() {
                        if (auto* bl = Board::GetInstance().GetBacklight()) {
                            bl->SetBrightness(100);
                        }
                    });
                }
                if (self->current_page_ == 3) {
                    self->UpdateTimerDisplay();
                }
            }
        }, 1000, this);

        quick_panel_ = lv_obj_create(screen);
        lv_obj_set_size(quick_panel_, LV_HOR_RES, LV_VER_RES);
        lv_obj_set_style_radius(quick_panel_, 0, 0);
        lv_obj_set_style_border_width(quick_panel_, 0, 0);
        lv_obj_set_style_bg_color(quick_panel_, lv_color_hex(0x0B0B0D), 0);
        lv_obj_set_style_bg_opa(quick_panel_, LV_OPA_COVER, 0);
        lv_obj_set_scrollbar_mode(quick_panel_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(quick_panel_, LV_ALIGN_CENTER, 0, 0);

        batt_info_label_ = lv_label_create(quick_panel_);
        lv_obj_set_style_text_color(batt_info_label_, lv_color_hex(0xA0E868), 0);
        lv_label_set_text(batt_info_label_, "배터리 --%");
        lv_obj_align(batt_info_label_, LV_ALIGN_TOP_MID, 0, 42);

        bright_label_ = lv_label_create(quick_panel_);
        lv_obj_set_style_text_color(bright_label_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(bright_label_, "밝기  80%");
        lv_obj_align(bright_label_, LV_ALIGN_TOP_MID, 0, 96);

        bright_slider_ = lv_slider_create(quick_panel_);
        lv_obj_set_size(bright_slider_, 260, 22);
        lv_slider_set_range(bright_slider_, 10, 100);
        lv_obj_align(bright_slider_, LV_ALIGN_TOP_MID, 0, 138);
        lv_obj_add_event_cb(bright_slider_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int val = lv_slider_get_value(lv_event_get_target_obj(e));
            lv_label_set_text_fmt(self->bright_label_, "밝기  %d%%", val);
            Application::GetInstance().Schedule([val]() {
                if (auto* bl = Board::GetInstance().GetBacklight()) {
                    bl->SetBrightness(val);
                }
            });
        }, LV_EVENT_VALUE_CHANGED, this);

        vol_label_ = lv_label_create(quick_panel_);
        lv_obj_set_style_text_color(vol_label_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(vol_label_, "소리  70%");
        lv_obj_align(vol_label_, LV_ALIGN_TOP_MID, 0, 196);

        vol_slider_ = lv_slider_create(quick_panel_);
        lv_obj_set_size(vol_slider_, 260, 22);
        lv_slider_set_range(vol_slider_, 0, 100);
        lv_obj_align(vol_slider_, LV_ALIGN_TOP_MID, 0, 238);
        lv_obj_add_event_cb(vol_slider_, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            int val = lv_slider_get_value(lv_event_get_target_obj(e));
            lv_label_set_text_fmt(self->vol_label_, "소리  %d%%", val);
            Application::GetInstance().Schedule([val]() {
                if (auto* codec = Board::GetInstance().GetAudioCodec()) {
                    codec->SetOutputVolume(val);
                }
            });
        }, LV_EVENT_VALUE_CHANGED, this);

        lv_obj_t* wifi_btn = lv_button_create(quick_panel_);
        lv_obj_set_size(wifi_btn, 145, 50);
        lv_obj_set_style_radius(wifi_btn, 25, 0);
        lv_obj_set_style_bg_color(wifi_btn, lv_color_hex(0x2C5AA0), 0);
        lv_obj_align(wifi_btn, LV_ALIGN_BOTTOM_MID, -82, -74);
        lv_obj_t* wifi_lbl = lv_label_create(wifi_btn);
        lv_label_set_text(wifi_lbl, "Wi-Fi 설정");
        lv_obj_center(wifi_lbl);
        lv_obj_add_event_cb(wifi_btn, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->CloseQuickSettings();
            if (self->on_wifi_reset_) {
                auto cb = self->on_wifi_reset_;
                Application::GetInstance().Schedule([cb]() { cb(); });
            }
        }, LV_EVENT_CLICKED, this);

        lv_obj_t* close_btn = lv_button_create(quick_panel_);
        lv_obj_set_size(close_btn, 120, 50);
        lv_obj_set_style_radius(close_btn, 25, 0);
        lv_obj_set_style_bg_color(close_btn, lv_color_hex(0x3A3A3C), 0);
        lv_obj_align(close_btn, LV_ALIGN_BOTTOM_MID, 76, -74);
        lv_obj_t* close_lbl = lv_label_create(close_btn);
        lv_label_set_text(close_lbl, "닫기");
        lv_obj_center(close_lbl);
        lv_obj_add_event_cb(close_btn, [](lv_event_t* e) {
            auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
            self->CloseQuickSettings();
        }, LV_EVENT_CLICKED, this);

        lv_obj_add_flag(quick_panel_, LV_OBJ_FLAG_HIDDEN);
    }

    static void GestureEventCb(lv_event_t* e) {
        auto* self = static_cast<CustomLcdDisplay*>(lv_event_get_user_data(e));
        lv_indev_t* indev = lv_indev_active();
        if (indev == nullptr) return;
        lv_dir_t dir = lv_indev_get_gesture_dir(indev);
        bool quick_open = (self->quick_panel_ != nullptr) &&
                          !lv_obj_has_flag(self->quick_panel_, LV_OBJ_FLAG_HIDDEN);

        if (dir == LV_DIR_BOTTOM && !quick_open) {
            lv_indev_wait_release(indev);
            self->OpenQuickSettings();
        } else if (dir == LV_DIR_TOP && quick_open) {
            lv_indev_wait_release(indev);
            self->CloseQuickSettings();
        } else if (!quick_open && dir == LV_DIR_LEFT) {
            lv_indev_wait_release(indev);
            self->SwitchPage(self->current_page_ + 1);
        } else if (!quick_open && dir == LV_DIR_RIGHT) {
            lv_indev_wait_release(indev);
            self->SwitchPage(self->current_page_ - 1);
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
                     std::function<void()> on_wifi_reset = nullptr)
        : SpiLcdDisplay(io_handle, panel_handle,
                        width, height, offset_x, offset_y, mirror_x, mirror_y, swap_xy),
          on_wifi_reset_(std::move(on_wifi_reset)) {
    }

    std::string ShowPageByVoice(int page) {
        if (page == 1 || page == 2) {
            std::string w, s;
            bool ok = FetchInfoSync(w, s);
            DisplayLockGuard lock(this);
            if (ok) {
                if (!w.empty()) weather_text_ = w;
                if (!s.empty()) schedule_text_ = s;
            } else {
                if (weather_text_ == "날씨 불러오는 중...") weather_text_ = "PC 정보 서버에\n연결할 수 없습니다\n(포트 8004 확인)";
                if (schedule_text_ == "일정 불러오는 중...") schedule_text_ = "PC 정보 서버에\n연결할 수 없습니다\n(포트 8004 확인)";
            }
            SwitchPage(page, false);
            return (page == 1) ? weather_text_ : schedule_text_;
        } else {
            DisplayLockGuard lock(this);
            SwitchPage(page, false);
            return (page == 3) ? "타이머 화면을 열었습니다." : "기본 화면으로 돌아왔습니다.";
        }
    }

    virtual void SetupUI() override {
        SpiLcdDisplay::SetupUI();

        DisplayLockGuard lock(this);
        lv_obj_t* screen = lv_screen_active();
        SetupCardOverlay(screen);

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
            lv_obj_align(emoji_box_, LV_ALIGN_CENTER, 0, -42);
        }

        ApplyBubbleStyle();
        CreateOverlayPanels(screen);
        lv_obj_add_event_cb(screen, GestureEventCb, LV_EVENT_GESTURE, this);

        lv_display_add_event_cb(display_, rounder_event_cb, LV_EVENT_INVALIDATE_AREA, NULL);
    }

    virtual void SetChatMessage(const char* role, const char* content) override {
        SpiLcdDisplay::SetChatMessage(role, content);
        DisplayLockGuard lock(this);
        if (bottom_bar_ != nullptr) {
            lv_obj_align(bottom_bar_, LV_ALIGN_BOTTOM_MID, 0, -54);
        }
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
    Button boot_button_;
    CustomLcdDisplay* display_;
    CustomBacklight* backlight_;
    esp_io_expander_handle_t io_expander = NULL;
    PowerSaveTimer* power_save_timer_;

    void InitializePowerSaveTimer() {
        power_save_timer_ = new PowerSaveTimer(-1, 60, 300);
        power_save_timer_->OnEnterSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(20); });
        power_save_timer_->OnExitSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(false);
            GetBacklight()->RestoreBrightness(); });
        power_save_timer_->OnShutdownRequest([this](){
            pmic_->PowerOff(); });
        power_save_timer_->SetEnabled(true);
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
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            if (display_) {
                display_->ShowPageByVoice(0);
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
            [this]() { EnterWifiConfigMode(); });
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
        lvgl_port_add_touch(&touch_cfg);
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
            "Fetch current local weather, display the weather screen on the device, and return the weather text. Call this whenever the user asks about the weather or current temperature.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(1);
            });

        mcp_server.AddTool("self.ui.show_schedule",
            "Fetch today's schedule, display the schedule screen on the device, and return the schedule text. Call this whenever the user asks about today's schedule or plans.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(2);
            });

        mcp_server.AddTool("self.ui.show_timer",
            "Display the timer screen on the device.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(3);
            });

        mcp_server.AddTool("self.ui.show_home",
            "Return the device screen to the main robot face home screen.",
            PropertyList(), [this](const PropertyList& properties) {
                return display_->ShowPageByVoice(0);
            });
        mcp_server.AddTool("self.ui.show_card",
            "Display a custom HTML widget card rendered by the PC server (e.g. weather, schedule, timer, gmail, coupang).",
            PropertyList({Property("name", kPropertyTypeString)}),
            [this](const PropertyList& properties) {
                return display_->ShowCardByVoice(properties["name"].value<std::string>());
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

DECLARE_BOARD(WaveshareEsp32s3TouchAMOLED1inch75);
