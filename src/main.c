#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/gptimer.h"
#include "esp_log.h"
#include "dht11.h"
#include "i2c_lcd.h"

static const char *TAG = "SMART_FARM";

// --- CẤU HÌNH PIN ---
#define DHT11_PIN        GPIO_NUM_4
#define RELAY_FAN_PIN    GPIO_NUM_25 
#define RELAY_PUMP_PIN   GPIO_NUM_26 
#define IR_SENSOR_PIN    GPIO_NUM_2  
#define BUZZER_PIN       GPIO_NUM_23    
#define WATER_POWER_PIN  GPIO_NUM_18
#define WATER_SIGNAL_PIN GPIO_NUM_35

// Nút nhấn
#define BTN_MODE_PIN     GPIO_NUM_13 
#define BTN_FAN_PIN      GPIO_NUM_32 
#define BTN_PUMP_PIN     GPIO_NUM_15 

#define I2C_MASTER_NUM    I2C_NUM_0
#define LCD_ADDR          0x27 
#define MAX_PUMP_TIME     120 

typedef struct {
    float temp, hum;
    bool is_water_low;
    int ir_signal;
    int pump_time_left;
    bool pump_emergency_stop;
    bool is_manual_mode;
    bool manual_fan_state;
    bool manual_pump_state;
} SystemState_t;

QueueHandle_t state_queue;
SystemState_t current_state;
TaskHandle_t control_task_handle = NULL;

int pump_timer_sec = 0;
bool pump_is_actually_running = false; 
volatile bool mode_interrupted = false;

// --- 1. HÀM XỬ LÝ NGẮT NGOÀI (ISR) ---
static void IRAM_ATTR btn_mode_isr_handler(void* arg) {
    static uint32_t last_time = 0;
    uint32_t now = xTaskGetTickCountFromISR();
    if (now - last_time > pdMS_TO_TICKS(250)) {
        mode_interrupted = true; 
        last_time = now;
    }
}

// --- 2. HÀM NGẮT TIMER ---
static bool IRAM_ATTR timer_on_alarm_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_data) {
    if (pump_is_actually_running) pump_timer_sec++;
    else pump_timer_sec = 0;
    
    BaseType_t high_task_awoken = pdFALSE;
    vTaskNotifyGiveFromISR(control_task_handle, &high_task_awoken);
    return high_task_awoken == pdTRUE;
}

// --- 3. KHỞI TẠO PHẦN CỨNG ---
void init_hardware(void) {
    // Xóa cảnh báo TAG không sử dụng
    ESP_LOGI(TAG, "Khoi tao phan cung...");

    // Cấu hình các chân Relay và Cảm biến
    gpio_set_direction(IR_SENSOR_PIN, GPIO_MODE_INPUT);
    gpio_set_direction(WATER_SIGNAL_PIN, GPIO_MODE_INPUT);
    gpio_set_direction(WATER_POWER_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RELAY_FAN_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RELAY_PUMP_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(BUZZER_PIN, GPIO_MODE_OUTPUT);

    // Cấu hình Nút nhấn 32, 15 (Polling)
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL<<BTN_FAN_PIN) | (1ULL<<BTN_PUMP_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    // Cấu hình Nút nhấn 13 (Ngắt ngoài)
    gpio_config_t intr_conf = {
        .pin_bit_mask = (1ULL << BTN_MODE_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&intr_conf);

    // Cài đặt dịch vụ ngắt GPIO (Đây là nơi fix lỗi)
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BTN_MODE_PIN, btn_mode_isr_handler, (void*) BTN_MODE_PIN);
}

// --- 4. TASK ĐIỀU KHIỂN ---
void system_control_task(void *pvParameters) {
    bool last_f_btn = 1, last_p_btn = 1;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (mode_interrupted) {
            current_state.is_manual_mode = !current_state.is_manual_mode;
            current_state.manual_fan_state = false;
            current_state.manual_pump_state = false;
            current_state.pump_emergency_stop = false;
            pump_timer_sec = 0;
            mode_interrupted = false; 
        }

        dht11_reading r1 = dht11_read(DHT11_PIN);
        if (r1.temperature != -1) {
            current_state.temp = r1.temperature;
            current_state.hum = r1.humidity;
        }

        gpio_set_level(WATER_POWER_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
        current_state.is_water_low = (gpio_get_level(WATER_SIGNAL_PIN) == 0);
        gpio_set_level(WATER_POWER_PIN, 0);

        if (current_state.is_manual_mode) {
            bool f_btn = gpio_get_level(BTN_FAN_PIN);
            bool p_btn = gpio_get_level(BTN_PUMP_PIN);
            if (last_f_btn == 1 && f_btn == 0) current_state.manual_fan_state = !current_state.manual_fan_state;
            if (last_p_btn == 1 && p_btn == 0) current_state.manual_pump_state = !current_state.manual_pump_state;
            gpio_set_level(RELAY_FAN_PIN, current_state.manual_fan_state);
            
            if (current_state.pump_emergency_stop) {
                gpio_set_level(RELAY_PUMP_PIN, 0);
                pump_is_actually_running = false;
            } else {
                gpio_set_level(RELAY_PUMP_PIN, current_state.manual_pump_state);
                pump_is_actually_running = current_state.manual_pump_state;
            }
            last_f_btn = f_btn; last_p_btn = p_btn;
        } else {
            gpio_set_level(RELAY_FAN_PIN, (current_state.temp >= 38.0));
            if (current_state.is_water_low && !current_state.pump_emergency_stop) {
                gpio_set_level(RELAY_PUMP_PIN, 1);
                pump_is_actually_running = true;
            } else {
                gpio_set_level(RELAY_PUMP_PIN, 0);
                pump_is_actually_running = false;
            }
        }

        if (pump_timer_sec >= MAX_PUMP_TIME) current_state.pump_emergency_stop = true;
        if (!current_state.is_water_low && !pump_is_actually_running) {
             current_state.pump_emergency_stop = false;
             pump_timer_sec = 0;
        }
        current_state.pump_time_left = MAX_PUMP_TIME - pump_timer_sec;
        current_state.ir_signal = gpio_get_level(IR_SENSOR_PIN);
        gpio_set_level(BUZZER_PIN, (current_state.ir_signal == 0));

        xQueueOverwrite(state_queue, &current_state);
    }
}

// --- 5. TASK LCD ---
void lcd_display_task(void *pvParameters) {
    SystemState_t state;
    char line1[17], line2[17];
    while (1) {
        if (xQueueReceive(state_queue, &state, portMAX_DELAY)) {
            snprintf(line1, sizeof(line1), "T:%.0fC H:%.0f%%  %c", state.temp, state.hum, state.is_manual_mode ? 'M' : 'A');
            if (state.pump_emergency_stop) snprintf(line2, sizeof(line2), "STOP: OVER TIME!");
            else snprintf(line2, sizeof(line2), "N:%-3s T:%-3ds P:%d", state.is_water_low ? "Can" : "Day", state.pump_time_left, state.ir_signal);
            lcd_set_cursor(0, 0); lcd_puts(line1);
            lcd_set_cursor(0, 1); lcd_puts(line2);
        }
    }
}

// --- KHỞI TẠO CHUNG ---
static esp_err_t i2c_master_init(void) {
    i2c_config_t conf = {.mode = I2C_MODE_MASTER, .sda_io_num = 21, .scl_io_num = 22, .sda_pullup_en = 1, .scl_pullup_en = 1, .master.clk_speed = 50000};
    i2c_param_config(I2C_MASTER_NUM, &conf);
    return i2c_driver_install(I2C_MASTER_NUM, I2C_MODE_MASTER, 0, 0, 0);
}

void init_hardware_timer() {
    gptimer_handle_t gptimer = NULL;
    gptimer_config_t timer_config = {.clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 1000000};
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &gptimer));
    gptimer_event_callbacks_t cbs = {.on_alarm = timer_on_alarm_cb};
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(gptimer, &cbs, NULL));
    gptimer_alarm_config_t alarm_config = {.reload_count = 0, .alarm_count = 1000000, .flags.auto_reload_on_alarm = true};
    ESP_ERROR_CHECK(gptimer_set_alarm_action(gptimer, &alarm_config));
    ESP_ERROR_CHECK(gptimer_enable(gptimer));
    ESP_ERROR_CHECK(gptimer_start(gptimer));
}

void app_main(void) {
    init_hardware();
    i2c_master_init();
    lcd_init(LCD_ADDR, I2C_MASTER_NUM);
    lcd_clear();
    state_queue = xQueueCreate(1, sizeof(SystemState_t));
    xTaskCreate(system_control_task, "Control", 4096, NULL, 3, &control_task_handle);
    xTaskCreate(lcd_display_task, "LCD", 4096, NULL, 2, NULL);
    init_hardware_timer();
}