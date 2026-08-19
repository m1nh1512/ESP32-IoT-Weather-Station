#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

static const char *TAG = "OUTDOOR_NODE";

// Khóa bảo vệ ngắt
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ==============================================================================
// ĐỊNH NGHĨA CHÂN VÀ THÔNG SỐ
// ==============================================================================
#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_MASTER_SDA_IO   21      
#define I2C_MASTER_SCL_IO   22      
#define I2C_MASTER_FREQ_HZ  100000  

#define DFR_LTR390_ADDR     0x1C
#define BME280_ADDR         0x76

#define PIN_WIND_SPEED      GPIO_NUM_25  
#define PIN_RAIN            GPIO_NUM_26  

#define PIN_DIR_N           GPIO_NUM_18
#define PIN_DIR_E           GPIO_NUM_27
#define PIN_DIR_S           GPIO_NUM_32
#define PIN_DIR_W           GPIO_NUM_33


#define UART_PORT_NUM       UART_NUM_1
#define UART_TX_PIN         17 
#define UART_RX_PIN         16 
#define UART_BAUD_RATE      1200

// ==============================================================================
// BIẾN TOÀN CỤC & STRUCT
// ==============================================================================
volatile uint32_t wind_pulse_count = 0;
volatile uint32_t rain_pulse_count = 0;
volatile uint32_t last_wind_time = 0;
volatile uint32_t last_rain_time = 0;

typedef struct __attribute__((packed)) {
    float temp;      
    float hum;       
    float press;     
    float uvi;       
    float lux;       
    uint16_t pm1_0;  
    uint16_t pm2_5;  
    uint16_t pm10;   
    float wind_speed;   
    uint16_t wind_angle; 
    char wind_dir_str[5];
    float rain_fall;    
} weather_data_t;

weather_data_t weather_data = {0}; 
uint8_t broadcast_mac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ==============================================================================
// 1. ESP-NOW & WIFI
// ==============================================================================
static void wifi_espnow_init(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());    
    
    ESP_ERROR_CHECK(esp_now_init());

    esp_now_peer_info_t peerInfo = {0};
    memcpy(peerInfo.peer_addr, broadcast_mac, 6);
    peerInfo.channel = 0; 
    peerInfo.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peerInfo));
    
    ESP_LOGI(TAG, "ESP-NOW Khởi tạo thành công!");
}

// ==============================================================================
// 2. NGẮT GIÓ VÀ MƯA
// ==============================================================================
static void IRAM_ATTR wind_speed_isr(void* arg) {
    uint32_t current_time = xTaskGetTickCountFromISR();
    if (current_time - last_wind_time > pdMS_TO_TICKS(30)) { 
        portENTER_CRITICAL_ISR(&mux);
        wind_pulse_count++;
        last_wind_time = current_time;
        portEXIT_CRITICAL_ISR(&mux);
    }
}

static void IRAM_ATTR rain_isr(void* arg) {
    uint32_t current_time = xTaskGetTickCountFromISR();
    if (current_time - last_rain_time > pdMS_TO_TICKS(200)) { 
        portENTER_CRITICAL_ISR(&mux);
        rain_pulse_count++; 
        last_rain_time = current_time;
        portEXIT_CRITICAL_ISR(&mux);
    }
}

static void wind_rain_init(void) {
    gpio_config_t io_conf_intr = { 
        .intr_type = GPIO_INTR_NEGEDGE, 
        .mode = GPIO_MODE_INPUT, 
        .pin_bit_mask = (1ULL << PIN_WIND_SPEED) | (1ULL << PIN_RAIN), 
        .pull_up_en = 1 
    };
    gpio_config(&io_conf_intr);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIN_WIND_SPEED, wind_speed_isr, NULL); 
    gpio_isr_handler_add(PIN_RAIN, rain_isr, NULL);

    gpio_config_t io_conf_dir = { 
        .intr_type = GPIO_INTR_DISABLE, 
        .mode = GPIO_MODE_INPUT, 
        .pin_bit_mask = (1ULL << PIN_DIR_N) | (1ULL << PIN_DIR_E) | (1ULL << PIN_DIR_S) | (1ULL << PIN_DIR_W), 
        .pull_up_en = 1 
    };
    gpio_config(&io_conf_dir);
    strcpy(weather_data.wind_dir_str, "N");
}

static void process_wind_rain(void) {
    uint32_t current_wind, current_rain;
    portENTER_CRITICAL(&mux);
    current_wind = wind_pulse_count; wind_pulse_count = 0;
    current_rain = rain_pulse_count; rain_pulse_count = 0;
    portEXIT_CRITICAL(&mux);

    weather_data.wind_speed = (current_wind / 5.0) * 0.34; 
    weather_data.rain_fall = current_rain * 0.2794; 
    
    int n = !gpio_get_level(PIN_DIR_N); int e = !gpio_get_level(PIN_DIR_E); 
    int s = !gpio_get_level(PIN_DIR_S); int w = !gpio_get_level(PIN_DIR_W);
    
    if      (n && !e && !s && !w) { weather_data.wind_angle = 0;   strcpy(weather_data.wind_dir_str, "N"); }
    else if (n &&  e && !s && !w) { weather_data.wind_angle = 45;  strcpy(weather_data.wind_dir_str, "NE"); }
    else if (!n && e && !s && !w) { weather_data.wind_angle = 90;  strcpy(weather_data.wind_dir_str, "E"); }
    else if (!n && e &&  s && !w) { weather_data.wind_angle = 135; strcpy(weather_data.wind_dir_str, "SE"); }
    else if (!n && !e && s && !w) { weather_data.wind_angle = 180; strcpy(weather_data.wind_dir_str, "S"); }
    else if (!n && !e && s &&  w) { weather_data.wind_angle = 225; strcpy(weather_data.wind_dir_str, "SW"); }
    else if (!n && !e && !s && w) { weather_data.wind_angle = 270; strcpy(weather_data.wind_dir_str, "W"); }
    else if (n  && !e && !s && w) { weather_data.wind_angle = 315; strcpy(weather_data.wind_dir_str, "NW"); }
}

// ==============================================================================
// 3. I2C VÀ UART
// ==============================================================================
static esp_err_t i2c_master_init(void) {
    i2c_config_t conf = { .mode = I2C_MODE_MASTER, .sda_io_num = I2C_MASTER_SDA_IO, .scl_io_num = I2C_MASTER_SCL_IO, .sda_pullup_en = 1, .scl_pullup_en = 1, .master.clk_speed = I2C_MASTER_FREQ_HZ };
    i2c_param_config(I2C_MASTER_NUM, &conf); 
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

// UART APM2000
static void apm2000_uart_init(void) {
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_APB,
    };
    uart_driver_install(UART_PORT_NUM, 256, 0, 0, NULL, 0);
    uart_param_config(UART_PORT_NUM, &uart_config);
    uart_set_pin(UART_PORT_NUM, UART_TX_PIN, UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void apm2000_read_data(void) {
    const uint8_t cmd[] = {0xFE, 0xA5, 0x00, 0x01, 0xA6};
    uart_write_bytes(UART_PORT_NUM, (const char *)cmd, sizeof(cmd));
    uint8_t data[11];
    int len = uart_read_bytes(UART_PORT_NUM, data, sizeof(data), 1000 / portTICK_PERIOD_MS);
    if (len == 11 && data[0] == 0xFE && data[1] == 0xA5) {
        uint8_t checksum = 0;
        for (int i = 1; i <= 9; i++) checksum += data[i];
        if (checksum == data[10]) {
            weather_data.pm1_0 = (data[4] << 8) | data[5];
            weather_data.pm2_5 = (data[6] << 8) | data[7];
            weather_data.pm10  = (data[8] << 8) | data[9];
        }
    }
}

// I2C LTR390
static esp_err_t dfr_write_holding_reg(uint8_t r, uint8_t v) { uint8_t w[3]={r+5, v, 0x00}; return i2c_master_write_to_device(I2C_MASTER_NUM, DFR_LTR390_ADDR, w, 3, 1000/portTICK_PERIOD_MS); }
static esp_err_t dfr_read_input_reg32(uint8_t r, uint32_t *o) { uint8_t b[4]={0}; esp_err_t e=i2c_master_write_read_device(I2C_MASTER_NUM, DFR_LTR390_ADDR, &r, 1, b, 4, 1000/portTICK_PERIOD_MS); if(e==ESP_OK) *o=(b[3]<<24)|(b[2]<<16)|(b[1]<<8)|b[0]; return e; }
static void ltr390_init(void) { uint8_t p[2]={0}, r=0; if(i2c_master_write_read_device(I2C_MASTER_NUM, DFR_LTR390_ADDR, &r, 1, p, 2, 1000/portTICK_PERIOD_MS)==ESP_OK) { dfr_write_holding_reg(0x0D, 0x22); vTaskDelay(pdMS_TO_TICKS(10)); dfr_write_holding_reg(0x06, 0x01); } }
static void ltr390_read_data(void) { uint32_t a=0, u=0; dfr_write_holding_reg(0x0E, 0x02); vTaskDelay(pdMS_TO_TICKS(150)); if(dfr_read_input_reg32(0x07, &a)==ESP_OK) weather_data.lux=(0.6*a)/3.0; dfr_write_holding_reg(0x0E, 0x0A); vTaskDelay(pdMS_TO_TICKS(150)); if(dfr_read_input_reg32(0x09, &u)==ESP_OK) weather_data.uvi=u/95.82; dfr_write_holding_reg(0x0E, 0x00); }

// I2C BME280
struct { uint16_t T1; int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9, H2, H4, H5; uint16_t P1; uint8_t H1, H3; int8_t H6; } bme280_calib; int32_t t_fine;
static esp_err_t i2c_read_bme(uint8_t r, uint8_t *d, size_t l) { return i2c_master_write_read_device(I2C_MASTER_NUM, BME280_ADDR, &r, 1, d, l, 1000/portTICK_PERIOD_MS); }
static esp_err_t i2c_write_bme(uint8_t r, uint8_t d) { uint8_t b[2]={r, d}; return i2c_master_write_to_device(I2C_MASTER_NUM, BME280_ADDR, b, 2, 1000/portTICK_PERIOD_MS); }

static void bme280_init(void) { 
    uint8_t b[24]; 
    if(i2c_read_bme(0x88, b, 24) != ESP_OK) return; 
    bme280_calib.T1 = b[0] | (b[1] << 8); 
    bme280_calib.T2 = b[2] | (b[3] << 8); 
    bme280_calib.T3 = b[4] | (b[5] << 8); 
    bme280_calib.P1 = b[6] | (b[7] << 8); 
    bme280_calib.P2 = b[8] | (b[9] << 8); 
    bme280_calib.P3 = b[10] | (b[11] << 8); 
    bme280_calib.P4 = b[12] | (b[13] << 8); 
    bme280_calib.P5 = b[14] | (b[15] << 8); 
    bme280_calib.P6 = b[16] | (b[17] << 8); 
    bme280_calib.P7 = b[18] | (b[19] << 8); 
    bme280_calib.P8 = b[20] | (b[21] << 8); 
    bme280_calib.P9 = b[22] | (b[23] << 8); 
    i2c_read_bme(0xA1, &bme280_calib.H1, 1); 
    i2c_read_bme(0xE1, b, 7); 
    bme280_calib.H2 = b[0] | (b[1] << 8); 
    bme280_calib.H3 = b[2]; 
    bme280_calib.H4 = (b[3] << 4) | (b[4] & 0x0F); 
    bme280_calib.H5 = (b[5] << 4) | (b[4] >> 4); 
    bme280_calib.H6 = b[6]; 
    i2c_write_bme(0xF2, 0x01); 
    i2c_write_bme(0xF4, 0x27); 
}

static void bme280_read_data(void) { 
    uint8_t b[8]; 
    if(i2c_read_bme(0xF7, b, 8) != ESP_OK) {
        bme280_init();
        return; 
    }

    int32_t aP = (b[0] << 12) | (b[1] << 4) | (b[2] >> 4);
    int32_t aT = (b[3] << 12) | (b[4] << 4) | (b[5] >> 4);
    int32_t aH = (b[6] << 8) | b[7]; 

    if (aT == 0x80000 || aP == 0x80000 || aP == 0) {
        bme280_init();
        return;
    }

    int32_t v1T = (((aT >> 3) - ((int32_t)bme280_calib.T1 << 1)) * ((int32_t)bme280_calib.T2)) >> 11; 
    int32_t v2T = (((((aT >> 4) - ((int32_t)bme280_calib.T1)) * ((aT >> 4) - ((int32_t)bme280_calib.T1))) >> 12) * ((int32_t)bme280_calib.T3)) >> 14; 
    t_fine = v1T + v2T; 
    float temp_calc = ((t_fine * 5 + 128) >> 8) / 100.0f; 

    int64_t v1P, v2P, p; 
    v1P = ((int64_t)t_fine) - 128000; 
    v2P = v1P * v1P * (int64_t)bme280_calib.P6; 
    v2P = v2P + ((v1P * (int64_t)bme280_calib.P5) << 17); 
    v2P = v2P + (((int64_t)bme280_calib.P4) << 35); 
    v1P = ((v1P * v1P * (int64_t)bme280_calib.P3) >> 8) + ((v1P * (int64_t)bme280_calib.P2) << 12); 
    v1P = ((((int64_t)1 << 47) + v1P)) * ((int64_t)bme280_calib.P1) >> 33; 
    
    if (v1P != 0) { 
        p = 1048576 - aP; 
        p = (((p << 31) - v2P) * 3125) / v1P; 
        v1P = (((int64_t)bme280_calib.P9) * (p >> 13) * (p >> 13)) >> 25; 
        v2P = (((int64_t)bme280_calib.P8) * p) >> 19; 
        p = ((p + v1P + v2P) >> 8) + (((int64_t)bme280_calib.P7) << 4); 
        float press_calc = (float)p / 25600.0f;

        if (press_calc >= 800.0f && press_calc <= 1200.0f) {
            weather_data.temp = temp_calc;
            weather_data.press = press_calc;
        }
    } 

    int32_t v1H = (t_fine - ((int32_t)76800)); 
    v1H = (((((aH << 14) - (((int32_t)bme280_calib.H4) << 20) - (((int32_t)bme280_calib.H5) * v1H)) + ((int32_t)16384)) >> 15) * (((((((v1H * ((int32_t)bme280_calib.H6)) >> 10) * (((v1H * ((int32_t)bme280_calib.H3)) >> 11) + ((int32_t)32768))) >> 10) + ((int32_t)2097152)) * ((int32_t)bme280_calib.H2) + 8192) >> 14)); 
    v1H = (v1H - (((((v1H >> 15) * (v1H >> 15)) >> 7) * ((int32_t)bme280_calib.H1)) >> 4)); 
    v1H = (v1H < 0) ? 0 : v1H; 
    weather_data.hum = (float)(v1H >> 12) / 1024.0f; 
}

// ==============================================================================
// 4. MAIN APP
// ==============================================================================
void app_main(void)
{
    
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "--- TRẠM NGOÀI TRỜI KHỞI ĐỘNG ---");

    ESP_ERROR_CHECK(i2c_master_init());
    wind_rain_init();
    bme280_init();
    ltr390_init();
    wifi_espnow_init();
    apm2000_uart_init();

    while (1) {
        bme280_read_data(); 
        ltr390_read_data(); 
        apm2000_read_data(); 
        process_wind_rain();

        char send_buffer[250];
        snprintf(send_buffer, sizeof(send_buffer), 
                 "T:%.1f,H:%.1f,P:%.0f,U:%.1f,L:%.1f,D1:%u,D2:%u,D10:%u,W:%.1f,G:%u,A:%s,R:%.1f", 
                 weather_data.temp, weather_data.hum, weather_data.press, 
                 weather_data.uvi, weather_data.lux,
                 weather_data.pm1_0, weather_data.pm2_5, weather_data.pm10,
                 weather_data.wind_speed, weather_data.wind_angle,
                 weather_data.wind_dir_str, weather_data.rain_fall);

        for (uint8_t ch = 1; ch <= 11; ch += 2) { 
            esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
            esp_now_send(broadcast_mac, (uint8_t *)send_buffer, strlen(send_buffer) + 1);
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        ESP_LOGI(TAG, "Đã phát gói tin: %s", send_buffer);
        vTaskDelay(pdMS_TO_TICKS(4000)); 
    }
}