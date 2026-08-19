#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "nvs_flash.h"
#include "esp_http_client.h"
#include "lvgl.h"

static const char *TAG = "INDOOR_GATEWAY";

// ==============================================================================
//  WIFI VÀ BLYNK
// ==============================================================================
#define WIFI_SSID           "VNPT758283_Lau1"       // tên WiFi
#define WIFI_PASS           "7582831998"          // mật khẩu WiFi
#define BLYNK_AUTH_TOKEN    "COEb_4TlVzR_Wj_iZnPUclFWvy_TumhX" // Token Blynk

// ==============================================================================
// CẤU HÌNH MÀN HÌNH SPI
// ==============================================================================
#define PIN_NUM_MISO -1   
#define PIN_NUM_MOSI 7    
#define PIN_NUM_CLK  6    
#define PIN_NUM_CS   10   
#define PIN_NUM_DC   3    
#define PIN_NUM_RST  1    
#define LCD_WIDTH    240
#define LCD_HEIGHT   320

spi_device_handle_t spi;
lv_obj_t *label_temp, *label_hum, *label_dust, *label_press, *label_wind, *label_status;

QueueHandle_t espnow_queue = NULL;
static EventGroupHandle_t wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
static bool is_wifi_connected = false;

// ==============================================================================
// 1. DRIVER MÀN HÌNH
// ==============================================================================
static void lcd_cmd(const uint8_t cmd) { 
    gpio_set_level(PIN_NUM_DC, 0); 
    spi_transaction_t t = {.length=8, .tx_buffer=&cmd}; 
    spi_device_polling_transmit(spi, &t); 
}

static void lcd_data(const uint8_t data) { 
    gpio_set_level(PIN_NUM_DC, 1); 
    spi_transaction_t t = {.length=8, .tx_buffer=&data}; 
    spi_device_polling_transmit(spi, &t); 
}

static void disp_flush(lv_disp_drv_t *disp_drv, const lv_area_t *area, lv_color_t *color_p) {
    lcd_cmd(0x2A); lcd_data(area->x1 >> 8); lcd_data(area->x1 & 0xFF); lcd_data(area->x2 >> 8); lcd_data(area->x2 & 0xFF);
    lcd_cmd(0x2B); lcd_data(area->y1 >> 8); lcd_data(area->y1 & 0xFF); lcd_data(area->y2 >> 8); lcd_data(area->y2 & 0xFF);
    lcd_cmd(0x2C); 
    
    uint32_t len = (area->x2 - area->x1 + 1) * (area->y2 - area->y1 + 1);
    uint16_t *buf = (uint16_t *)color_p;
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = (buf[i] << 8) | (buf[i] >> 8);
    }

    gpio_set_level(PIN_NUM_DC, 1);
    spi_transaction_t t = { .length = len * 16, .tx_buffer = color_p };
    spi_device_polling_transmit(spi, &t);
    lv_disp_flush_ready(disp_drv); 
}

static void lcd_init(void) {
    gpio_config_t io_conf = { .pin_bit_mask = (1ULL << PIN_NUM_DC) | (1ULL << PIN_NUM_RST), .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io_conf);
    gpio_set_level(PIN_NUM_RST, 0); vTaskDelay(pdMS_TO_TICKS(100)); 
    gpio_set_level(PIN_NUM_RST, 1); vTaskDelay(pdMS_TO_TICKS(100));

    spi_bus_config_t buscfg = { 
        .miso_io_num = PIN_NUM_MISO, .mosi_io_num = PIN_NUM_MOSI, 
        .sclk_io_num = PIN_NUM_CLK,  .quadwp_io_num = -1, .quadhd_io_num = -1, 
        .max_transfer_sz = 240 * 40 * 2 + 8 
    };
    spi_device_interface_config_t devcfg = { 
        .clock_speed_hz = 20 * 1000 * 1000, .mode = 0, 
        .spics_io_num = PIN_NUM_CS, .queue_size = 7 
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &spi));

    lcd_cmd(0x01); vTaskDelay(pdMS_TO_TICKS(150)); 
    lcd_cmd(0x11); vTaskDelay(pdMS_TO_TICKS(150)); 
    lcd_cmd(0x3A); lcd_data(0x55); 
    lcd_cmd(0x36); lcd_data(0x88); 
    lcd_cmd(0x29); vTaskDelay(pdMS_TO_TICKS(100));
}

static void lvgl_init_porting(void) {
    lv_init();
    static lv_disp_draw_buf_t draw_buf;
    static lv_color_t buf1[LCD_WIDTH * 40]; 
    lv_disp_draw_buf_init(&draw_buf, buf1, NULL, LCD_WIDTH * 40);
    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = LCD_WIDTH; 
    disp_drv.ver_res = LCD_HEIGHT; 
    disp_drv.flush_cb = disp_flush; 
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);
}

// ==============================================================================
// 2. GIAO DIỆN HIỂN THỊ
// ==============================================================================
static void build_ui(void) {
    lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(lv_scr_act(), LV_OPA_COVER, 0);

    lv_obj_t *title = lv_label_create(lv_scr_act());
    lv_label_set_text(title, "WEATHER STATION");
    lv_obj_set_style_text_color(title, lv_color_hex(0x00E5FF), 0); 
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

    label_status = lv_label_create(lv_scr_act());
    lv_label_set_text(label_status, "WiFi: Connecting...");
    lv_obj_set_style_text_color(label_status, lv_color_hex(0x888888), 0);
    lv_obj_align(label_status, LV_ALIGN_TOP_MID, 0, 30);

    label_temp = lv_label_create(lv_scr_act()); 
    lv_label_set_text(label_temp, "Temp: --.- °C"); 
    lv_obj_set_style_text_color(label_temp, lv_color_hex(0xFF5252), 0); 
    lv_obj_align(label_temp, LV_ALIGN_TOP_LEFT, 15, 55);

    label_hum = lv_label_create(lv_scr_act()); 
    lv_label_set_text(label_hum, "Hum:  --.- %"); 
    lv_obj_set_style_text_color(label_hum, lv_color_hex(0x448AFF), 0); 
    lv_obj_align(label_hum, LV_ALIGN_TOP_LEFT, 15, 90);

    label_press = lv_label_create(lv_scr_act()); 
    lv_label_set_text(label_press, "Press: ---- hPa\nLux: ---- lx | UV: -.-"); 
    lv_obj_set_style_text_color(label_press, lv_color_hex(0xFFD740), 0); 
    lv_obj_align(label_press, LV_ALIGN_TOP_LEFT, 15, 130);

    label_dust = lv_label_create(lv_scr_act()); 
    lv_label_set_text(label_dust, "Dust PM2.5: -- ug/m3\n(PM1.0: -- | PM10: --)"); 
    lv_obj_set_style_text_color(label_dust, lv_color_hex(0x69F0AE), 0); 
    lv_obj_align(label_dust, LV_ALIGN_TOP_LEFT, 15, 185);

    label_wind = lv_label_create(lv_scr_act()); 
    lv_label_set_text(label_wind, "Wind: -.-- m/s (-- - --°)\nRain: -.-- mm"); 
    lv_obj_set_style_text_color(label_wind, lv_color_hex(0xFFFFFF), 0); 
    lv_obj_align(label_wind, LV_ALIGN_TOP_LEFT, 15, 240);
}

// ==============================================================================
// 3. ĐẨY DỮ LIỆU LÊN BLYNK CLOUD 
// ==============================================================================
static void send_to_blynk_task(void *pvParameters) {
    char *url = (char *)pvParameters;
    
    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 4000,
        .is_async = false,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    esp_err_t err = esp_http_client_perform(client);
    
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "☁️ Đã đồng bộ lên Blynk IoT thành công!");
    } else {
        ESP_LOGW(TAG, "❌ Lỗi đẩy dữ liệu lên Blynk: %s", esp_err_to_name(err));
    }
    esp_http_client_cleanup(client);
    free(url);
    vTaskDelete(NULL);
}

static void trigger_blynk_update(float t, float h, float p, float u, float lux, 
                                unsigned int d1, unsigned int d2, unsigned int d10, 
                                float w, unsigned int g, const char *a, float r) {
    if (!is_wifi_connected) return;

    char *url_buf = malloc(512);
    if (url_buf == NULL) return;

    // API Batch 
    snprintf(url_buf, 512, 
        "http://blynk.cloud/external/api/batch/update?token=%s&v0=%.1f&v1=%.1f&v2=%.0f&v3=%.1f&v4=%.0f&v5=%u&v6=%u&v7=%u&v8=%.1f&v9=%u&v10=%s&v11=%.1f",
        BLYNK_AUTH_TOKEN, t, h, p, u, lux, d1, d2, d10, w, g, a, r);

    xTaskCreate(send_to_blynk_task, "blynk_task", 4096, (void *)url_buf, 4, NULL);
}

// ==============================================================================
// 4. WIFI & ESP-NOW COEXISTENCE
// ==============================================================================
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        is_wifi_connected = false;
        ESP_LOGW(TAG, "Mất kết nối WiFi, đang thử lại...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        is_wifi_connected = true;
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "🟢 Đã kết nối WiFi Internet!");
    }
}

static void on_data_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len > 0) {
        char local_buffer[256] = {0};
        int copy_len = (len < sizeof(local_buffer) - 1) ? len : (sizeof(local_buffer) - 1);
        memcpy(local_buffer, data, copy_len);
        local_buffer[copy_len] = '\0'; 
        
        ESP_LOGI(TAG, "📥 ĐÃ NHẬN: %s", local_buffer);
        if (espnow_queue != NULL) {
            xQueueSend(espnow_queue, local_buffer, 0);
        }
    }
}

static void wifi_espnow_init(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init()); 
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT(); 
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Khởi tạo ESP-NOW, WiFi Station
    ESP_ERROR_CHECK(esp_now_init()); 
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_data_recv));
}

// ==============================================================================
// 5. MAIN APP
// ==============================================================================
void app_main(void)
{
    espnow_queue = xQueueCreate(5, 256);

    lcd_init();
    lvgl_init_porting();
    build_ui();
    wifi_espnow_init();

    ESP_LOGI(TAG, "Trạm trong nhà khởi động thành công!");

    float t = 0.0f, h = 0.0f, p = 0.0f, u = 0.0f, lux = 0.0f, w = 0.0f, r = 0.0f;
    unsigned int d1 = 0, d2 = 0, d10 = 0, g = 0;
    char a[10] = "N";

    char txt_buf[128];
    char rx_buffer[256];

    while (1) {
        lv_tick_inc(10); 
        lv_timer_handler();

        // Cập nhật trạng thái WiFi trên màn hình
        if (is_wifi_connected) {
            lv_label_set_text(label_status, "WiFi: Connected  |  Blynk: Online");
            lv_obj_set_style_text_color(label_status, lv_color_hex(0x00FF00), 0);
        } else {
            lv_label_set_text(label_status, "WiFi: Connecting...");
            lv_obj_set_style_text_color(label_status, lv_color_hex(0xFF9800), 0);
        }

        if (espnow_queue != NULL && xQueueReceive(espnow_queue, rx_buffer, 0) == pdPASS) {
            ESP_LOGI(TAG, "Xử lý: %s", rx_buffer);

            if (rx_buffer[0] == 'T') {
                int matched = sscanf(rx_buffer, 
                    "T:%f,H:%f,P:%f,U:%f,L:%f,D1:%u,D2:%u,D10:%u,W:%f,G:%u,A:%9[^,],R:%f", 
                    &t, &h, &p, &u, &lux, &d1, &d2, &d10, &w, &g, a, &r);
                
                if (matched >= 8) {
                    // Cập nhật lên màn hình LCD
                    snprintf(txt_buf, sizeof(txt_buf), "Temp: %.1f °C", t);
                    lv_label_set_text(label_temp, txt_buf);

                    snprintf(txt_buf, sizeof(txt_buf), "Hum:  %.1f %%", h);
                    lv_label_set_text(label_hum, txt_buf);

                    snprintf(txt_buf, sizeof(txt_buf), "Press: %.0f hPa\nLux: %.0f lx  |  UV: %.1f", p, lux, u);
                    lv_label_set_text(label_press, txt_buf);

                    snprintf(txt_buf, sizeof(txt_buf), "Dust PM2.5: %u ug/m3\n(PM1.0: %u | PM10: %u)", d2, d1, d10);
                    lv_label_set_text(label_dust, txt_buf);

                    snprintf(txt_buf, sizeof(txt_buf), "Wind: %.1f m/s (%s - %u°)\nRain: %.1f mm", w, a, g, r);
                    lv_label_set_text(label_wind, txt_buf);

                    // Đẩy đồng bộ lên App Blynk
                    trigger_blynk_update(t, h, p, u, lux, d1, d2, d10, w, g, a, r);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10)); 
    }
}