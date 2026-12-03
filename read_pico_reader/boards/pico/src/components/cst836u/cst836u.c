/*
 * SPDX-FileCopyrightText: 2026 mindreset
 * SPDX-License-Identifier: Apache-2.0
 *
 * CST836U 主机：中断唤醒后台采样，刷屏或加载阻塞期间缓存按下快照，支持深睡与 RST 唤醒。
 *
 * CST836U host: interrupt-driven background sampler caching presses across display/load stalls, with deep sleep and RST wake.
 */

#include "cst836u.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define CST836U_REG_TOUCH_DATA 0x00
#define CST836U_REG_INFO 0xA6

#define CST836U_CMD_NORMAL 0xFE00
#define CST836U_CMD_DEEPSLEEP 0xA503

#define I2C_TIMEOUT_MS 100
#define RST_HOLD_MS 10
#define RST_BOOT_MS 50
#define FEED_POLL_MS 10
#define FEED_ERR_POLL_MS 100
#define FEED_STACK_BYTES 3072
#define FEED_TASK_PRIO 5

static const char* TAG = "cst836u";

struct cst836u_dev_t {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    gpio_num_t int_gpio;
    gpio_num_t rst_gpio;
    esp_err_t (*reset_fn)(void);
    cst836u_info_t info;
    cst836u_mode_t mode;
    bool info_ready;
    bool irq_ready;
    bool stopping;
    bool pending_press;
    bool pending_move;
    bool reported_down;
    esp_err_t error;
    cst836u_touch_t sample;
    cst836u_touch_t press;
    cst836u_touch_t move;
    portMUX_TYPE lock;
    SemaphoreHandle_t io_lock;
    SemaphoreHandle_t done;
    TaskHandle_t task;
};

static bool gpio_ok(gpio_num_t gpio) {
    return gpio != GPIO_NUM_NC && GPIO_IS_VALID_GPIO(gpio);
}

static esp_err_t read_regs(cst836u_handle_t h, uint8_t reg, uint8_t* data, size_t length) {
    esp_err_t err = i2c_master_transmit(h->dev, &reg, 1, I2C_TIMEOUT_MS);
    if (err != ESP_OK) return err;
    esp_rom_delay_us(5);
    return i2c_master_receive(h->dev, data, length, I2C_TIMEOUT_MS);
}

static esp_err_t write_cmd(cst836u_handle_t h, uint16_t cmd) {
    uint8_t buf[2] = { (uint8_t)(cmd >> 8), (uint8_t)(cmd & 0xFF) };
    return i2c_master_transmit(h->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t int_as_input(cst836u_handle_t h, gpio_int_type_t intr_type) {
    if (!gpio_ok(h->int_gpio)) return ESP_ERR_INVALID_ARG;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << h->int_gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = intr_type,
    };
    return gpio_config(&io);
}

static esp_err_t rst_as_output(cst836u_handle_t h) {
    if (!gpio_ok(h->rst_gpio)) return ESP_ERR_INVALID_ARG;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << h->rst_gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) return err;
    return gpio_set_level(h->rst_gpio, 1);
}

static esp_err_t load_info(cst836u_handle_t h) {
    uint8_t info[6] = { 0 };
    esp_err_t err = read_regs(h, CST836U_REG_INFO, info, sizeof(info));
    if (err != ESP_OK) return err;
    h->info.fw = info[0];
    h->info.id = info[1];
    h->info.module = info[2];
    h->info.project = info[3];
    h->info.type = (uint16_t)info[5] << 8 | info[4];
    h->info_ready = true;
    return ESP_OK;
}

static esp_err_t sample_touch(cst836u_handle_t h, cst836u_touch_t* touch) {
    uint8_t data[CST836U_RAW_LEN] = { 0 };
    esp_err_t err = ESP_FAIL;
    for (int retry = 0; retry < 3; retry++) {
        err = read_regs(h, CST836U_REG_TOUCH_DATA, data, sizeof(data));
        if (err != ESP_OK) return err;
        if (data[2] < 3) {
            err = ESP_OK;
            break;
        }
        err = ESP_ERR_INVALID_RESPONSE;
    }
    if (err != ESP_OK) return err;

    memset(touch, 0, sizeof(*touch));
    memcpy(touch->raw, data, sizeof(data));
    touch->count = data[2] & 0x0F;

    uint8_t active_n = 0;
    bool have_primary = false;
    for (int i = 0; i < CST836U_MAX_POINTS; i++) {
        const uint8_t* src = &data[3 + i * 6];
        cst836u_point_t* pt = &touch->points[i];
        uint8_t event = src[0] >> 6;
        uint8_t id = src[2] >> 4;
        pt->event = event;
        pt->id = id;
        pt->x = (uint16_t)(src[0] & 0x0F) << 8 | src[1];
        pt->y = (uint16_t)(src[2] & 0x0F) << 8 | src[3];
        if (id > 1 || event == 3) {
            pt->active = false;
            continue;
        }
        pt->active = event != 1;
        if (!have_primary) {
            touch->x = pt->x;
            touch->y = pt->y;
            have_primary = true;
        }
        if (pt->active) active_n++;
    }
    touch->touched = active_n != 0;
    return ESP_OK;
}

static void IRAM_ATTR touch_isr(void* arg) {
    cst836u_handle_t h = (cst836u_handle_t)arg;
    BaseType_t higher = pdFALSE;
    if (h != NULL && h->task != NULL) {
        vTaskNotifyGiveFromISR(h->task, &higher);
    }
    if (higher) portYIELD_FROM_ISR();
}

static void clear_cached_state(cst836u_handle_t h, cst836u_mode_t mode) {
    portENTER_CRITICAL(&h->lock);
    h->mode = mode;
    h->pending_press = false;
    h->pending_move = false;
    h->reported_down = false;
    h->error = ESP_OK;
    memset(&h->sample, 0, sizeof(h->sample));
    memset(&h->press, 0, sizeof(h->press));
    memset(&h->move, 0, sizeof(h->move));
    portEXIT_CRITICAL(&h->lock);
}

static void feed_task(void* arg) {
    cst836u_handle_t h = (cst836u_handle_t)arg;
    uint8_t err_streak = 0;
    for (;;) {
        bool stopping = false;
        bool normal = false;
        cst836u_touch_t t = { 0 };
        esp_err_t err = ESP_OK;

        // 采样与深睡/唤醒命令串行，避免向进入深睡后的触摸发送 I2C 读。
        // Serialize sampling with sleep/wake commands so I2C never reads a sleeping touch chip.
        xSemaphoreTake(h->io_lock, portMAX_DELAY);
        stopping = h->stopping;
        normal = !stopping && h->mode == CST836U_MODE_NORMAL;
        if (normal) err = sample_touch(h, &t);
        portENTER_CRITICAL(&h->lock);
        bool was_down = h->sample.touched;
        if (normal && !h->stopping && h->mode == CST836U_MODE_NORMAL) {
            if (err == ESP_OK) {
                if (t.touched && !was_down) {
                    h->press = t;
                    h->pending_press = true;
                    h->pending_move = false;
                } else if (t.touched && (h->pending_press || h->pending_move)) {
                    // 阻塞期间同时保留最后接触点，避免快速划屏退化成原点点击。
                    // Keep the final contact while a deferred press waits so fast swipes never degrade to origin taps.
                    h->move = t;
                    h->pending_move = true;
                }
                h->sample = t;
            }
            h->error = err;
        }
        portEXIT_CRITICAL(&h->lock);
        xSemaphoreGive(h->io_lock);

        if (stopping) break;
        if (normal && err == ESP_OK) err_streak = 0;
        else if (normal && err != ESP_OK && err_streak < 10) ++err_streak;
        bool int_low = normal && gpio_ok(h->int_gpio) && gpio_get_level(h->int_gpio) == 0;
        bool retry = normal && (t.touched || err != ESP_OK || !h->irq_ready || int_low);
        uint32_t wait_ms = FEED_POLL_MS;
        if (normal && err != ESP_OK && err_streak >= 3) wait_ms = FEED_ERR_POLL_MS;
        ulTaskNotifyTake(pdTRUE, retry ? pdMS_TO_TICKS(wait_ms) : portMAX_DELAY);
    }
    if (h->done != NULL) xSemaphoreGive(h->done);
    vTaskDelete(NULL);
}

esp_err_t cst836u_init(i2c_master_bus_handle_t bus_handle, const cst836u_config_t* config,
                       cst836u_handle_t* handle) {
    if (bus_handle == NULL || config == NULL || handle == NULL) return ESP_ERR_INVALID_ARG;

    cst836u_handle_t h = calloc(1, sizeof(*h));
    if (h == NULL) return ESP_ERR_NO_MEM;

    h->bus = bus_handle;
    h->int_gpio = config->int_gpio;
    h->rst_gpio = config->rst_gpio;
    h->reset_fn = config->reset_fn;
    h->mode = CST836U_MODE_NORMAL;
    h->lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;

    uint8_t addr = config->i2c_addr ? config->i2c_addr : CST836U_ADDR_DEFAULT;
    uint32_t hz = config->scl_speed_hz ? config->scl_speed_hz : CST836U_I2C_HZ_DEFAULT;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = hz,
    };
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &h->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C device add failed: %s", esp_err_to_name(err));
        free(h);
        return err;
    }

    if (gpio_ok(h->rst_gpio)) {
        err = rst_as_output(h);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "RST GPIO%d failed: %s", (int)h->rst_gpio, esp_err_to_name(err));
        }
    }

    err = load_info(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Chip information read failed: %s", esp_err_to_name(err));
        i2c_master_bus_rm_device(h->dev);
        free(h);
        return err;
    }

    h->io_lock = xSemaphoreCreateMutex();
    h->done = xSemaphoreCreateBinary();
    if (h->io_lock == NULL || h->done == NULL) {
        if (h->io_lock) vSemaphoreDelete(h->io_lock);
        if (h->done) vSemaphoreDelete(h->done);
        i2c_master_bus_rm_device(h->dev);
        free(h);
        return ESP_ERR_NO_MEM;
    }

    if (gpio_ok(h->int_gpio)) {
        esp_err_t irq_err = int_as_input(h, GPIO_INTR_DISABLE);
        if (irq_err == ESP_OK) {
            irq_err = gpio_install_isr_service(0);
            if (irq_err == ESP_OK || irq_err == ESP_ERR_INVALID_STATE) {
                irq_err = gpio_isr_handler_add(h->int_gpio, touch_isr, h);
            }
        }
        h->irq_ready = irq_err == ESP_OK;
        if (!h->irq_ready) {
            ESP_LOGW(TAG, "INT GPIO%d IRQ unavailable (%s); polling at %d ms",
                     (int)h->int_gpio, esp_err_to_name(irq_err), FEED_POLL_MS);
            (void)int_as_input(h, GPIO_INTR_DISABLE);
        }
    }

    if (xTaskCreate(feed_task, "cst836u_feed", FEED_STACK_BYTES, h, FEED_TASK_PRIO, &h->task) != pdPASS) {
        h->task = NULL;
        if (h->irq_ready && gpio_ok(h->int_gpio)) {
            (void)gpio_isr_handler_remove(h->int_gpio);
            h->irq_ready = false;
        }
        vSemaphoreDelete(h->io_lock);
        vSemaphoreDelete(h->done);
        i2c_master_bus_rm_device(h->dev);
        free(h);
        return ESP_ERR_NO_MEM;
    }

    if (h->irq_ready && gpio_ok(h->int_gpio)) {
        (void)gpio_set_intr_type(h->int_gpio, GPIO_INTR_NEGEDGE);
        (void)gpio_intr_enable(h->int_gpio);
        // 补偿挂接与开中断窗口已经拉低的边沿，确保首触不丢。
        // Catch any contact already holding INT low before edge interrupts were enabled.
        if (gpio_get_level(h->int_gpio) == 0) xTaskNotifyGive(h->task);
    }

    ESP_LOGI(
        TAG,
        "Ready: FW=0x%02X, ID=0x%02X, module=0x%02X, project=0x%02X, type=0x%04X",
        h->info.fw, h->info.id, h->info.module, h->info.project, h->info.type
    );
    *handle = h;
    return ESP_OK;
}

esp_err_t cst836u_deinit(cst836u_handle_t h) {
    if (h == NULL) return ESP_OK;
    if (h->irq_ready && gpio_ok(h->int_gpio)) {
        (void)gpio_intr_disable(h->int_gpio);
        (void)gpio_isr_handler_remove(h->int_gpio);
        h->irq_ready = false;
    }
    if (h->io_lock != NULL) {
        xSemaphoreTake(h->io_lock, portMAX_DELAY);
        h->stopping = true;
        // 在锁内发通知后再放锁，保证任务在检查到退出前句柄不会因高优先级抢占而提前销毁。
        // Notify under io_lock before releasing so feed_task cannot observe stopping and self-delete first.
        if (h->task != NULL) xTaskNotifyGive(h->task);
        xSemaphoreGive(h->io_lock);
    }
    if (h->task != NULL) {
        if (h->done != NULL) (void)xSemaphoreTake(h->done, portMAX_DELAY);
        h->task = NULL;
    }
    if (h->done != NULL) vSemaphoreDelete(h->done);
    if (h->io_lock != NULL) vSemaphoreDelete(h->io_lock);
    if (h->dev) i2c_master_bus_rm_device(h->dev);
    free(h);
    return ESP_OK;
}

esp_err_t cst836u_get_info(cst836u_handle_t h, cst836u_info_t* info) {
    if (h == NULL || info == NULL) return ESP_ERR_INVALID_ARG;
    if (!h->info_ready) return ESP_ERR_INVALID_STATE;
    *info = h->info;
    return ESP_OK;
}

esp_err_t cst836u_read(cst836u_handle_t h, cst836u_touch_t* touch) {
    if (h == NULL || touch == NULL) return ESP_ERR_INVALID_ARG;

    portENTER_CRITICAL(&h->lock);
    if (h->mode != CST836U_MODE_NORMAL) {
        portEXIT_CRITICAL(&h->lock);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = h->error;
    if (h->pending_press && h->reported_down) {
        // 上一拍仍处于按下态，先返还一次释放边界再交出新一笔短按。
        // Prior contact was still down; yield one release before delivering the queued press.
        memset(touch, 0, sizeof(*touch));
        err = ESP_OK;
    } else if (h->pending_press) {
        *touch = h->press;
        h->pending_press = false;
        err = ESP_OK;
    } else if (h->pending_move) {
        *touch = h->move;
        h->pending_move = false;
        err = ESP_OK;
    } else {
        *touch = h->sample;
    }
    h->reported_down = err == ESP_OK && touch->touched;
    portEXIT_CRITICAL(&h->lock);
    return err;
}

esp_err_t cst836u_set_mode(cst836u_handle_t h, cst836u_mode_t mode) {
    if (h == NULL || h->dev == NULL) return ESP_ERR_INVALID_STATE;
    uint16_t cmd;
    switch (mode) {
        case CST836U_MODE_NORMAL: cmd = CST836U_CMD_NORMAL; break;
        case CST836U_MODE_DEEPSLEEP: cmd = CST836U_CMD_DEEPSLEEP; break;
        default: return ESP_ERR_INVALID_ARG;
    }

    if (h->io_lock != NULL) xSemaphoreTake(h->io_lock, portMAX_DELAY);
    if (mode == CST836U_MODE_DEEPSLEEP && h->irq_ready && gpio_ok(h->int_gpio)) {
        (void)gpio_intr_disable(h->int_gpio);
    }
    esp_err_t err = write_cmd(h, cmd);
    if (err == ESP_OK) {
        clear_cached_state(h, mode);
        if (mode == CST836U_MODE_NORMAL && h->irq_ready && gpio_ok(h->int_gpio)) {
            (void)gpio_intr_enable(h->int_gpio);
        }
    } else if (mode == CST836U_MODE_DEEPSLEEP && h->mode == CST836U_MODE_NORMAL &&
               h->irq_ready && gpio_ok(h->int_gpio)) {
        (void)gpio_intr_enable(h->int_gpio);
    }
    if (h->io_lock != NULL) xSemaphoreGive(h->io_lock);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Mode %d command failed: %s", mode, esp_err_to_name(err));
        return err;
    }
    if (mode == CST836U_MODE_NORMAL && h->task != NULL) xTaskNotifyGive(h->task);
    ESP_LOGI(TAG, "Work mode %s (command 0x%04X)", cst836u_mode_name(mode), cmd);
    return ESP_OK;
}

cst836u_mode_t cst836u_get_mode(cst836u_handle_t h) {
    return h == NULL ? CST836U_MODE_NORMAL : h->mode;
}

esp_err_t cst836u_reset(cst836u_handle_t h) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    if (gpio_ok(h->rst_gpio)) {
        gpio_set_level(h->rst_gpio, 0);
        vTaskDelay(pdMS_TO_TICKS(RST_HOLD_MS));
        gpio_set_level(h->rst_gpio, 1);
        return ESP_OK;
    }
    if (h->reset_fn != NULL) return h->reset_fn();
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t cst836u_wake(cst836u_handle_t h) {
    if (h == NULL || h->dev == NULL) return ESP_ERR_INVALID_STATE;
    if (h->io_lock != NULL) xSemaphoreTake(h->io_lock, portMAX_DELAY);
    esp_err_t err = cst836u_reset(h);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(RST_BOOT_MS));
        err = write_cmd(h, CST836U_CMD_NORMAL);
        if (err == ESP_OK) {
            clear_cached_state(h, CST836U_MODE_NORMAL);
            if (h->irq_ready && gpio_ok(h->int_gpio)) (void)gpio_intr_enable(h->int_gpio);
        }
    } else {
        ESP_LOGE(TAG, "Touch reset failed: %s", esp_err_to_name(err));
    }
    if (h->io_lock != NULL) xSemaphoreGive(h->io_lock);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wake normal command failed: %s", esp_err_to_name(err));
        return err;
    }
    if (h->task != NULL) xTaskNotifyGive(h->task);
    ESP_LOGI(TAG, "Work mode %s (command 0x%04X)", cst836u_mode_name(CST836U_MODE_NORMAL), CST836U_CMD_NORMAL);
    return ESP_OK;
}

bool cst836u_int_asserted(cst836u_handle_t h) {
    return h != NULL && gpio_ok(h->int_gpio) && gpio_get_level(h->int_gpio) == 0;
}

int cst836u_int_level(cst836u_handle_t h) {
    if (h == NULL || !gpio_ok(h->int_gpio)) return 1;
    return gpio_get_level(h->int_gpio);
}

gpio_num_t cst836u_int_gpio(cst836u_handle_t h) {
    return h == NULL ? GPIO_NUM_NC : h->int_gpio;
}

const char* cst836u_mode_name(cst836u_mode_t mode) {
    switch (mode) {
        case CST836U_MODE_NORMAL: return "normal";
        case CST836U_MODE_DEEPSLEEP: return "deepsleep";
        default: return "unknown";
    }
}

const char* cst836u_event_name(uint8_t event) {
    switch (event) {
        case 0: return "down";
        case 1: return "up";
        case 2: return "move";
        default: return "---";
    }
}
