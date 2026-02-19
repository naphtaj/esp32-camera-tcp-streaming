/*
 * ESP32-P4 Camera TCP Streaming Firmware
 * Camera:   OV5647 (MIPI CSI)
 * Encoding: HEVC (H.265) via V4L2_PIX_FMT_HEVC
 * Network:  Ethernet, DHCP via esp_netif, TCP client over IPv4
 * Target:   Jetson Orin Nano at 192.168.100.1 (DHCP server on br0)
 */

#include <string.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_event.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "example_video_common.h"

// --- CONFIGURATION ---
// Orin's br0 bridge address (DHCP server) — node streams to this host
#define TARGET_IP       "192.168.100.1"
// Each sensor node gets its own port: node 0 = 8554, node 1 = 8555, etc. (TCP PORTS)
#define TARGET_PORT     8554

#define CAM_BUF_COUNT   3 
#define CAM_DEVICE      ESP_VIDEO_MIPI_CSI_DEVICE_NAME

static const char *TAG = "TCP_HEVC_STREAM";

// Event bit set by IP_EVENT_ETH_GOT_IP — TCP task waits on this before connecting
#define ETH_GOT_IP_BIT  BIT0
static EventGroupHandle_t s_eth_event_group;

// ============================================================================
//  CAMERA CONTEXT
// ============================================================================
typedef struct {
    int      fd;
    uint8_t *buffers[CAM_BUF_COUNT];
    uint32_t buf_size;
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;
} camera_ctx_t;

// ============================================================================
//  CAMERA INIT
// ============================================================================
static esp_err_t camera_init(camera_ctx_t *ctx)
{
    // Open V4L2 device (Espressif POSIX shim over FreeRTOS camera driver)
    ctx->fd = open(CAM_DEVICE, O_RDWR);
    if (ctx->fd < 0) {
        ESP_LOGE(TAG, "Failed to open camera device: %s", CAM_DEVICE);
        return ESP_ERR_NOT_FOUND;
    }

    // TODO: Set pixel format to HEVC before requesting buffers
    // struct v4l2_format fmt = {0};
    // fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    // fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_HEVC;
    // fmt.fmt.pix.width       = 800;
    // fmt.fmt.pix.height      = 640;
    // ioctl(ctx->fd, VIDIOC_S_FMT, &fmt);

    // Request mmap buffers from driver
    struct v4l2_requestbuffers req = {0};
    req.count  = CAM_BUF_COUNT;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(ctx->fd, VIDIOC_REQBUFS, &req) != 0) {
        ESP_LOGE(TAG, "VIDIOC_REQBUFS failed");
        return ESP_FAIL;
    }

    // Map each buffer into application address space (no copy — pointer to driver memory)
    for (int i = 0; i < CAM_BUF_COUNT; i++) {
        struct v4l2_buffer buf = {0};
        buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index  = i;
        ioctl(ctx->fd, VIDIOC_QUERYBUF, &buf);

        ctx->buffers[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                               ctx->fd, buf.m.offset);
        ctx->buf_size = buf.length;

        // Hand buffer back to driver to fill
        ioctl(ctx->fd, VIDIOC_QBUF, &buf);
    }

    // Read negotiated format (width/height/pixelformat after driver init)
    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(ctx->fd, VIDIOC_G_FMT, &fmt);
    ctx->width        = fmt.fmt.pix.width;
    ctx->height       = fmt.fmt.pix.height;
    ctx->pixel_format = fmt.fmt.pix.pixelformat;

    // Start the camera stream
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(ctx->fd, VIDIOC_STREAMON, &type);

    ESP_LOGI(TAG, "Camera init OK: %dx%d fmt=0x%08" PRIx32, ctx->width, ctx->height, ctx->pixel_format);
    return ESP_OK;
}

// ============================================================================
//  TCP STREAM TASK
// ============================================================================
static void tcp_stream_task(void *arg)
{
    camera_ctx_t *cam = (camera_ctx_t *)arg;

    // Wait until DHCP has assigned an IP before attempting TCP connect
    xEventGroupWaitBits(s_eth_event_group, ETH_GOT_IP_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "IP acquired, starting TCP stream to %s:%d", TARGET_IP, TARGET_PORT);

    struct sockaddr_in dest = {
        .sin_family      = AF_INET,
        .sin_port        = htons(TARGET_PORT),
        .sin_addr.s_addr = inet_addr(TARGET_IP),
    };

    while (1) {
        // --- Connect ---
        int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(TAG, "socket() failed: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (connect(sock, (struct sockaddr *)&dest, sizeof(dest)) != 0) {
            ESP_LOGE(TAG, "connect() failed: errno %d", errno);
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        ESP_LOGI(TAG, "TCP connected, streaming HEVC...");

        // --- Stream loop ---
        while (1) {
            struct v4l2_buffer buf = {0};
            buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;

            // Dequeue filled frame from camera driver
            if (ioctl(cam->fd, VIDIOC_DQBUF, &buf) != 0) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }

            uint8_t  *frame     = cam->buffers[buf.index];
            uint32_t  frame_len = buf.bytesused;

            // TODO: If camera outputs raw (YUV/RAW8), encode to HEVC here
            // before sending. OV5647 on MIPI may need ISP + hardware encoder step.

            // Send 4-byte length header then HEVC NAL data
            if (send(sock, &frame_len, sizeof(frame_len), 0) < 0 ||
                send(sock, frame, frame_len, 0) < 0) {
                ESP_LOGE(TAG, "send() failed, reconnecting...");
                ioctl(cam->fd, VIDIOC_QBUF, &buf);
                break;
            }

            // Return buffer to driver
            ioctl(cam->fd, VIDIOC_QBUF, &buf);
        }

        close(sock);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    vTaskDelete(NULL);
}

// ============================================================================
//  NETWORKING — DHCP via esp_netif
// ============================================================================
static void eth_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == IP_EVENT && id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "DHCP got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_eth_event_group, ETH_GOT_IP_BIT);
    }
}

static esp_err_t network_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // Create default Ethernet netif — DHCP client enabled by default
    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&cfg);

    // Register for IP event to know when DHCP assigns an address
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &eth_event_handler, NULL);

    // TODO: configure MAC/PHY for your specific board's Ethernet PHY chip
    // (MDC/MDIO GPIO, PHY address, reset GPIO, PHY type)
    eth_mac_config_t mac_config    = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config    = ETH_PHY_DEFAULT_CONFIG();
    // phy_config.phy_addr        = <your PHY addr>;
    // phy_config.reset_gpio_num  = <your RST GPIO>;

    eth_esp32_emac_config_t emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    // emac_config.smi_gpio.mdc_num  = <MDC GPIO>;
    // emac_config.smi_gpio.mdio_num = <MDIO GPIO>;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_config, &mac_config);

    // TODO: select the correct PHY driver for your board
    // esp_eth_phy_t *phy = esp_eth_phy_new_lan87xx(&phy_config);
    esp_eth_phy_t *phy = NULL; // replace with correct PHY

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));

    void *glue = esp_eth_new_netif_glue(eth_handle);
    esp_netif_attach(eth_netif, glue);

    ESP_ERROR_CHECK(esp_eth_start(eth_handle));
    return ESP_OK;
}

// ============================================================================
//  ENTRY POINT
// ============================================================================
void app_main(void)
{
    // NVS required by Ethernet driver
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    s_eth_event_group = xEventGroupCreate();

    // Init camera hardware clock via esp_video board support
    example_video_init();

    // Init Ethernet + DHCP client — TCP task blocks until IP is obtained
    ESP_ERROR_CHECK(network_init());

    // Init OV5647 camera via V4L2 shim
    static camera_ctx_t cam = {0};
    if (camera_init(&cam) != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed, halting.");
        return;
    }

    // Spawn TCP streaming task (stack 8KB, priority 5)
    xTaskCreate(tcp_stream_task, "tcp_stream", 8192, &cam, 5, NULL);
}
