/*
To use JPEG, comment out the CONFIG_FORMAT_UNCOMPR_CAM1=y line
in the skdconfig.defaults file and uncomment the respective MJEG line.
Delete sdkconfig file, full clean and rebuild the project.
*/

#include <stdint.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "usb_device_uvc.h"

#include <MLX90642_depends.h>
#include <MLX90642.h>

#define I2C_SDA_GPIO 5
#define I2C_SCL_GPIO 6
#define USE_I2C_FM_PLUS
// #define USE_I2C_FM

#define SENSOR_WIDTH 32
#define SENSOR_HEIGHT 24
#define SENSOR_PIXEL_COUNT (SENSOR_WIDTH * SENSOR_HEIGHT)

static volatile uint8_t streaming = 0;

static int16_t thermal_raw[SENSOR_PIXEL_COUNT] = {0};
static uint8_t gray8_frame[SENSOR_PIXEL_COUNT] = {0};

#ifndef CONFIG_FORMAT_UNCOMPR_CAM1
#include "esp_jpeg_enc.h"
#define MAX_FRAME_BYTES (8 * 1024) // 8 KiB to be safe
static uint8_t latest_frame[MAX_FRAME_BYTES];
static int latest_frame_len = 0;
static uint8_t uvc_driver_buf[MAX_FRAME_BYTES];
static jpeg_enc_handle_t jpeg_encoder = NULL;
static uint8_t encode_buf[MAX_FRAME_BYTES];
#else
static uint8_t latest_frame[SENSOR_PIXEL_COUNT * 2];
static const int latest_frame_len = SENSOR_PIXEL_COUNT * 2;
static uint8_t uvc_driver_buf[SENSOR_PIXEL_COUNT * 2];
#endif

static uint8_t tx_frame[sizeof(latest_frame)];

static uvc_fb_t tx_fb;
static SemaphoreHandle_t latest_frame_mutex;

static const char *TAG_MAIN = "main.c";

static int gray16_to_gray8(int16_t *data_in, uint8_t *data_out, int32_t data_in_len)
{
    if (data_in == NULL || data_out == NULL || data_in_len <= 0)
    {
        return -1;
    }

    int32_t pix_max = INT16_MIN;
    int32_t pix_min = INT16_MAX;

    for (int32_t i = 0; i < data_in_len; i++)
    {
        if (data_in[i] > pix_max)
        {
            pix_max = data_in[i];
        }
        if (data_in[i] < pix_min)
        {
            pix_min = data_in[i];
        }
    }

    int32_t range = pix_max - pix_min;
    if (range == 0)
    {
        range = 1;
    }

    for (uint32_t i = 0; i < data_in_len; i++)
    {
        data_out[i] = (uint8_t)((uint32_t)((data_in[i] - pix_min) * 0xFF) / range);
    }

    return 0;
}

static int gray8_to_yuy2(uint8_t *data_in, uint8_t *data_out, int32_t data_in_len)
{
    if (data_in == NULL || data_out == NULL || data_in_len <= 0)
    {
        return -1;
    }

    for (uint32_t i = 0; i < data_in_len; i++)
    {
        data_out[2 * i] = data_in[i];
        data_out[2 * i + 1] = (uint8_t)128;
    }

    return 0;
}

static int thermal_init()
{
    int status;

#ifdef USE_I2C_FM_PLUS
    uint32_t i2c_speed = 1000000;
    uint8_t thermal_refresh_rate = MLX90642_REF_RATE_32HZ;
    uint8_t mlx90642_i2c_mode = MLX90642_I2C_MODE_FM_PLUS;
#elif defined(USE_I2C_FM)
    uint32_t i2c_speed = 400000;
    uint8_t thermal_refresh_rate = MLX90642_REF_RATE_16HZ;
    uint8_t mlx90642_i2c_mode = MLX90642_I2C_MODE_FM;
#else
    uint32_t i2c_speed = 400000;
    uint8_t thermal_refresh_rate = MLX90642_REF_RATE_16HZ;
    uint8_t mlx90642_i2c_mode = MLX90642_I2C_MODE_FM;
#endif

    status = MLX90642_I2Cinit(0, SA_90642_DEFAULT, I2C_SDA_GPIO, I2C_SCL_GPIO, i2c_speed, 0);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "I2C Init Failure");
        return status;
    }
    status = MLX90642_SetMeasMode(SA_90642_DEFAULT, MLX90642_CONT_MEAS_MODE);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "Thermal Set MEAS Failure");
        return status;
    }
    status = MLX90642_SetOutputFormat(SA_90642_DEFAULT, MLX90642_NORMALIZED_DATA_OUTPUT);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "Thermal Set Output Format Failure");
        return status;
    }
    status = MLX90642_SetRefreshRate(SA_90642_DEFAULT, thermal_refresh_rate);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "Thermal Set Refresh Rate Failure");
        return status;
    }
    status = MLX90642_SetI2CMode(SA_90642_DEFAULT, mlx90642_i2c_mode);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "Set I2C Mode Failure");
        return status;
    }
    status = MLX90642_GetDefect(SA_90642_DEFAULT);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "Thermal Get Defect Failure");
        return status;
    }
    status = MLX90642_Init(SA_90642_DEFAULT);
    if (status != 0)
    {
        ESP_LOGE(TAG_MAIN, "Thermal Start Failure");
        return status;
    }
    return status;
}

static esp_err_t uvc_on_start(uvc_format_t format, int width, int height, int rate, void *ctx)
{
    streaming = 1;
    ESP_LOGI(TAG_MAIN, "UVC start: %dx%d @ %d fps", width, height, rate);
    return ESP_OK;
}

static void uvc_on_stop(void *ctx)
{
    streaming = 0;
    ESP_LOGI(TAG_MAIN, "UVC stop");
}

static uvc_fb_t *uvc_get_frame(void *ctx)
{

    if (xSemaphoreTake(latest_frame_mutex, pdMS_TO_TICKS(50)) == pdTRUE)
    {
        memcpy(tx_frame, latest_frame, latest_frame_len);
        tx_fb.len = latest_frame_len;
        xSemaphoreGive(latest_frame_mutex);
    }

    struct timeval tv;
    gettimeofday(&tv, NULL);

    tx_fb.buf = tx_frame;
    tx_fb.width = SENSOR_WIDTH;
    tx_fb.height = SENSOR_HEIGHT;
    tx_fb.format = UVC_FORMAT_JPEG;
    tx_fb.timestamp = tv;
    return &tx_fb;
}

static void uvc_return_frame(uvc_fb_t *fb, void *ctx)
{
    // nothing to release: the lock is never held across the transfer
}

static void thermal_task(void *arg)
{
    while (true)
    {
        if (!streaming)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        int ready = MLX90642_IsReadWindowOpen(SA_90642_DEFAULT);

        if (ready == MLX90642_YES)
        {

            if (MLX90642_GetImage(SA_90642_DEFAULT, (uint16_t *)thermal_raw) != 0)
            {
                ESP_LOGW(TAG_MAIN, "Thermal Image Acq Failure");
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }

            if (MLX90642_DefectCompensate(thermal_raw) != 0)
            {
                ESP_LOGW(TAG_MAIN, "Thermal Image Defect Compensation Failure");
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }

            if (gray16_to_gray8(thermal_raw, gray8_frame, SENSOR_PIXEL_COUNT) != 0)
            {
                ESP_LOGW(TAG_MAIN, "Grayscale conversion failed");
                continue;
            }

#ifndef CONFIG_FORMAT_UNCOMPR_CAM1

            int enc_len = 0;
            jpeg_error_t enc_status = jpeg_enc_process(jpeg_encoder, gray8_frame, SENSOR_PIXEL_COUNT, encode_buf, sizeof(encode_buf), &enc_len);
            if (enc_status == JPEG_ERR_OK && enc_len > 0 && enc_len <= (int)sizeof(latest_frame))
            {
                xSemaphoreTake(latest_frame_mutex, portMAX_DELAY);
                memcpy(latest_frame, encode_buf, enc_len);
                latest_frame_len = enc_len;
                xSemaphoreGive(latest_frame_mutex);
            }
            else
            {
                ESP_LOGW(TAG_MAIN, "JPEG encoding failed: %d", enc_status);
            }
#else
            xSemaphoreTake(latest_frame_mutex, portMAX_DELAY);
            int enc_status = gray8_to_yuy2(gray8_frame, latest_frame, sizeof(gray8_frame));
            xSemaphoreGive(latest_frame_mutex);

            if (enc_status != 0)
            {
                ESP_LOGW(TAG_MAIN, "YUY2 Encoding Failed");
            }
#endif
        }
        else if (ready == MLX90642_NO)
        {
            MLX90642_Wait_ms(5);
        }
        else
        {
            ESP_LOGW(TAG_MAIN, "Read Window Failure");
            MLX90642_Wait_ms(3);
        }
    }
}

void app_main(void)
{
    esp_log_level_set("MLX90642_depends.c", ESP_LOG_WARN);
    esp_log_level_set("main.c", ESP_LOG_WARN);
    esp_rom_delay_us(500000); // allow the MLX90642 to boot after a power cycle

    if (thermal_init() != 0)
    {
        ESP_LOGE(TAG_MAIN, "Thermal Start Failure");
        esp_restart();
    }

#ifndef CONFIG_FORMAT_UNCOMPR_CAM1
    jpeg_enc_config_t enc_cfg = DEFAULT_JPEG_ENC_CONFIG();
    enc_cfg.width = SENSOR_WIDTH;
    enc_cfg.height = SENSOR_HEIGHT;
    enc_cfg.src_type = JPEG_PIXEL_FORMAT_GRAY;
    enc_cfg.subsampling = JPEG_SUBSAMPLE_GRAY;
    enc_cfg.quality = 100;
    if (jpeg_enc_open(&enc_cfg, &jpeg_encoder) != JPEG_ERR_OK)
    {
        ESP_LOGE(TAG_MAIN, "JPEG encoder open failed");
        esp_restart();
    }

    if (jpeg_enc_process(jpeg_encoder, gray8_frame, SENSOR_PIXEL_COUNT, latest_frame, sizeof(latest_frame), &latest_frame_len) != JPEG_ERR_OK)
    {
        ESP_LOGE(TAG_MAIN, "Initial JPEG frame generation failed");
        esp_restart();
    }
#else
    int enc_status = gray8_to_yuy2(gray8_frame, latest_frame, sizeof(gray8_frame));
    if (enc_status != 0)
    {
        ESP_LOGW(TAG_MAIN, "Initial YUY2 frame generation failed");
        esp_restart();
    }
#endif

    latest_frame_mutex = xSemaphoreCreateMutex();

    if (latest_frame_mutex == NULL)
    {
        ESP_LOGE(TAG_MAIN, "Failed to create frame buffer mutex");
        esp_restart();
    }

    uvc_device_config_t uvc_cfg = {
        .uvc_buffer = uvc_driver_buf,
        .uvc_buffer_size = sizeof(uvc_driver_buf),
        .start_cb = uvc_on_start,
        .fb_get_cb = uvc_get_frame,
        .fb_return_cb = uvc_return_frame,
        .stop_cb = uvc_on_stop,
        .cb_ctx = NULL,
    };
    ESP_ERROR_CHECK(uvc_device_config(0, &uvc_cfg));
    ESP_ERROR_CHECK(uvc_device_init());

    BaseType_t thermal_task_result = xTaskCreate(thermal_task, "thermal_task", 8192, NULL, 5, NULL);

    if (thermal_task_result != pdPASS)
    {
        ESP_LOGE(TAG_MAIN, "Failed to create thermal task");
        esp_restart();
    }

    vTaskDelete(NULL);
}