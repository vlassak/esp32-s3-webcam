/*
 * ESP32-S3 USB webcam for the Goouuu ESP32-S3-CAM v1.5
 *
 * The camera delivers JPEG frames, usb_device_uvc sends them to the PC as a
 * standard UVC webcam over the OTG USB-C port. No drivers needed on the PC.
 * Log output (115200 baud) comes out of the TTL / CH343 USB-C port.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "driver/ledc.h"
#include "esp_camera.h"
#include "usb_device_uvc.h"

static const char *TAG = "webcam";

/* ---------- board: Goouuu ESP32-S3-CAM v1.5 (same pin map as ESP32-S3-EYE) ---------- */
#define PIN_XCLK   15
#define PIN_SIOD    4
#define PIN_SIOC    5
#define PIN_D7     16
#define PIN_D6     17
#define PIN_D5     18
#define PIN_D4     12
#define PIN_D3     10
#define PIN_D2      8
#define PIN_D1      9
#define PIN_D0     11
#define PIN_VSYNC   6
#define PIN_HREF    7
#define PIN_PCLK   13

/* ---------- picture settings ---------- */
#define XCLK_MHZ        16      /* camera master clock */
#define FLIP_VERTICAL    0      /* set to 1 if the picture is upside down */
#define MIRROR           0      /* set to 1 to mirror left/right */

#define IS_HD           (CONFIG_UVC_CAM1_FRAMESIZE_WIDTH >= 1280)
#define JPEG_QUALITY    (IS_HD ? 14 : 12)          /* lower = sharper but bigger frames */
#define UVC_BUF_SIZE    ((IS_HD ? 160 : 80) * 1024) /* largest frame we will send */

typedef struct {
    camera_fb_t *cam;
    uvc_fb_t uvc;
} frame_t;

static frame_t s_frame;
static framesize_t s_size = FRAMESIZE_INVALID;

/*
 * Some OV2640 modules on these boards only answer on the camera bus once
 * their master clock is running. On the ESP32-S3 the camera driver starts
 * that clock too late, so we run it ourselves from the LEDC peripheral and
 * tell the driver the clock is external (pin_xclk = -1).
 */
static void start_xclk(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = XCLK_MHZ * 1000000,
        .duty_resolution = LEDC_TIMER_1_BIT,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    ledc_channel_config_t channel = {
        .gpio_num = PIN_XCLK,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 1,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
    vTaskDelay(pdMS_TO_TICKS(20));
}

static framesize_t size_for(int w)
{
    if (w >= 1920) return FRAMESIZE_FHD;
    if (w >= 1280) return FRAMESIZE_HD;
    if (w >= 1024) return FRAMESIZE_XGA;
    if (w >= 800)  return FRAMESIZE_SVGA;
    if (w >= 640)  return FRAMESIZE_VGA;
    if (w >= 480)  return FRAMESIZE_HVGA;
    if (w >= 352)  return FRAMESIZE_CIF;
    return FRAMESIZE_QVGA;
}

static esp_err_t camera_start(framesize_t size)
{
    if (size == s_size) {
        return ESP_OK;
    }
    if (s_size != FRAMESIZE_INVALID) {
        esp_camera_deinit();
        s_size = FRAMESIZE_INVALID;
    }

    camera_config_t cfg = {
        .pin_pwdn = -1,
        .pin_reset = -1,
        .pin_xclk = -1,                 /* clock comes from start_xclk() */
        .pin_sccb_sda = PIN_SIOD,
        .pin_sccb_scl = PIN_SIOC,
        .pin_d7 = PIN_D7, .pin_d6 = PIN_D6, .pin_d5 = PIN_D5, .pin_d4 = PIN_D4,
        .pin_d3 = PIN_D3, .pin_d2 = PIN_D2, .pin_d1 = PIN_D1, .pin_d0 = PIN_D0,
        .pin_vsync = PIN_VSYNC,
        .pin_href = PIN_HREF,
        .pin_pclk = PIN_PCLK,
        .xclk_freq_hz = XCLK_MHZ * 1000000,
        .ledc_timer = LEDC_TIMER_1,
        .ledc_channel = LEDC_CHANNEL_1,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = size,
        .jpeg_quality = JPEG_QUALITY,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = ESP_FAIL;
    for (int i = 1; i <= 3 && err != ESP_OK; i++) {
        err = esp_camera_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "camera init try %d failed: %s", i, esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
    if (err != ESP_OK) {
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    ESP_LOGI(TAG, "camera found, PID 0x%04x", s->id.PID);
    s->set_vflip(s, FLIP_VERTICAL);
    s->set_hmirror(s, MIRROR);
    s_size = size;
    return ESP_OK;
}

/* ---------- UVC callbacks ---------- */
static esp_err_t on_start(uvc_format_t format, int width, int height, int rate, void *ctx)
{
    ESP_LOGI(TAG, "PC opened the camera: %dx%d @ %d fps", width, height, rate);
    if (format != UVC_FORMAT_JPEG) {
        ESP_LOGE(TAG, "only MJPEG is supported");
        return ESP_ERR_NOT_SUPPORTED;
    }
    return camera_start(size_for(width));
}

static uvc_fb_t *on_get_frame(void *ctx)
{
    s_frame.cam = esp_camera_fb_get();
    if (s_frame.cam == NULL) {
        return NULL;
    }
    if (s_frame.cam->len > UVC_BUF_SIZE) {
        ESP_LOGW(TAG, "frame too big (%u bytes), skipped", (unsigned)s_frame.cam->len);
        esp_camera_fb_return(s_frame.cam);
        s_frame.cam = NULL;
        return NULL;
    }
    s_frame.uvc.buf = s_frame.cam->buf;
    s_frame.uvc.len = s_frame.cam->len;
    s_frame.uvc.width = s_frame.cam->width;
    s_frame.uvc.height = s_frame.cam->height;
    s_frame.uvc.format = UVC_FORMAT_JPEG;
    s_frame.uvc.timestamp = s_frame.cam->timestamp;
    return &s_frame.uvc;
}

static void on_return_frame(uvc_fb_t *fb, void *ctx)
{
    if (s_frame.cam) {
        esp_camera_fb_return(s_frame.cam);
        s_frame.cam = NULL;
    }
}

static void on_stop(void *ctx)
{
    ESP_LOGI(TAG, "PC closed the camera");
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 webcam, %dx%d @ %d fps",
             CONFIG_UVC_CAM1_FRAMESIZE_WIDTH, CONFIG_UVC_CAM1_FRAMESIZE_HEIGT,
             CONFIG_UVC_CAM1_FRAMERATE);

    start_xclk();
    esp_err_t err = camera_start(size_for(CONFIG_UVC_CAM1_FRAMESIZE_WIDTH));
    if (err != ESP_OK) {
        /* keep going: the PC still sees the webcam and we retry when it is opened */
        ESP_LOGE(TAG, "camera not found at boot (%s)", esp_err_to_name(err));
    }

    uint8_t *buf = heap_caps_malloc(UVC_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        ESP_LOGE(TAG, "no memory for the USB frame buffer");
        return;
    }

    uvc_device_config_t uvc = {
        .uvc_buffer = buf,
        .uvc_buffer_size = UVC_BUF_SIZE,
        .start_cb = on_start,
        .fb_get_cb = on_get_frame,
        .fb_return_cb = on_return_frame,
        .stop_cb = on_stop,
    };
    ESP_ERROR_CHECK(uvc_device_config(0, &uvc));
    ESP_ERROR_CHECK(uvc_device_init());
    ESP_LOGI(TAG, "ready - plug the OTG port into the PC");
}
