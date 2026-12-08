#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "mqtt_client.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include <cJSON.h>

// #define BROKER_URI "mqtt://192.0.0.2:1883"
#define BROKER_URI "mqtt://192.0.0.2:1883"

#define UART_PORT UART_NUM_2
#define UART_TX_PIN GPIO_NUM_19
#define UART_RX_PIN GPIO_NUM_18
#define UART_BAUD 115200

static volatile float latest_x = 0.0f;
static volatile float latest_y = 0.0f;
static volatile int latest_angle = 0;
static volatile int latest_status = 0;
static volatile char latest_g1 = '0';
static volatile char latest_g2 = '0';
static volatile float latest_slider = 0.0f;

static void uart_mega_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(UART_PORT, 256, 0, 0, NULL, 0);
    uart_param_config(UART_PORT, &uart_config);
    uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void uart_send(void *pvParameters)
{
    char packet[64];
    while (1)
    {
        int len = snprintf(packet, sizeof(packet), "<%.2f,%.2f,%d,%d,%c,%c,%.2f>\n", latest_x, latest_y, latest_angle, latest_status, latest_g1,latest_g2, latest_slider);

        if (len > 0 && len < (int)sizeof(packet))
        {
            uart_write_bytes(UART_PORT, packet, len);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static esp_mqtt_client_handle_t mqtt_client = NULL;
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0

// int value=0;

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        latest_x = 0.0f;
        latest_y = 0.0f;
        latest_angle = 0;
        esp_wifi_connect();
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        printf("ESP32 IP Assigned: " IPSTR "\n", IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;

    switch ((esp_mqtt_event_id_t)event_id)
    {
    case MQTT_EVENT_CONNECTED:
        printf("MQTT Connected to %s\n", BROKER_URI);
        esp_mqtt_client_subscribe(mqtt_client, "robot/control/#", 1);
        break;

    case MQTT_EVENT_DISCONNECTED:
        printf("MQTT Disconnected, retrying...\n");
        break;

    case MQTT_EVENT_DATA:
    {
        char topic[64] = {0};
        char rx_buffer[256] = {0};

        int t_len = event->topic_len < (int)sizeof(topic) - 1 ? event->topic_len : (int)sizeof(topic) - 1;
        int d_len = event->data_len < (int)sizeof(rx_buffer) - 1 ? event->data_len : (int)sizeof(rx_buffer) - 1;

        memcpy(topic, event->topic, t_len);
        memcpy(rx_buffer, event->data, d_len);
        printf("RAW -> topic:[%s] data:[%s]\n", topic, rx_buffer);

        cJSON *root = cJSON_Parse(rx_buffer);

        if (root == NULL)
        {
            printf("JSON parse error\n");
            break;
        }

        if (strcmp(topic, "robot/control/joystick") == 0)
        {
            const cJSON *x_item = cJSON_GetObjectItemCaseSensitive(root, "x");
            const cJSON *y_item = cJSON_GetObjectItemCaseSensitive(root, "y");
            const cJSON *angle_item = cJSON_GetObjectItemCaseSensitive(root, "angle");

            latest_x = cJSON_IsNumber(x_item) ? (float)x_item->valuedouble : 0.0f;
            latest_y = cJSON_IsNumber(y_item) ? (float)y_item->valuedouble : 0.0f;
            latest_angle = cJSON_IsNumber(angle_item) ? angle_item->valueint : 0;
        }
        else if (strcmp(topic, "robot/control/buttons") == 0)
        {

            if (root != NULL)
            {
                const cJSON *g1_item = cJSON_GetObjectItemCaseSensitive(root, "g1");
                const cJSON *g2_item = cJSON_GetObjectItemCaseSensitive(root, "g2");

                char g1 = (cJSON_IsString(g1_item) && g1_item->valuestring[0] != '\0') ? g1_item->valuestring[0] : '0';
                char g2 = (cJSON_IsString(g2_item) && g2_item->valuestring[0] != '\0') ? g2_item->valuestring[0] : '0';

                latest_g1 = (g1 == 'A' || g1 == 'B' || g1 == 'C') ? g1 : '0';
                latest_g2 = (g2 == 'D' || g2 == 'E' || g2 == 'F') ? g2 : '0';

            }
        }
        else if (strcmp(topic, "robot/control/Status") == 0)
        {
            const cJSON *status_item = cJSON_GetObjectItemCaseSensitive(root, "status");
            if (cJSON_IsString(status_item) && (status_item->valuestring != NULL))
            {
                if (strcmp(status_item->valuestring, "ON") == 0)
                {
                    latest_status = 1;
                }
                else if (strcmp(status_item->valuestring, "OFF") == 0)
                {
                    latest_status = 0;
                    latest_x = 0.0f;
                    latest_y = 0.0f;
                    latest_angle = 0;
                    latest_slider = 0.0f;
                }
                else if (strcmp(status_item->valuestring, "RESET") == 0)
                {
                    latest_status = 2;
                    latest_x = 0.0f;
                    latest_y = 0.0f;
                    latest_angle = 0;
                    latest_slider = 0.0f;
                }
            }
        }
        else if (strcmp(topic, "robot/control/slider") == 0)
        {
            const cJSON *slider_item = cJSON_GetObjectItemCaseSensitive(root, "slider");
            latest_slider = cJSON_IsNumber(slider_item) ? (float)slider_item->valuedouble : 0.0f;
        }

        cJSON_Delete(root);
        printf("%f %f %d %d %c %c %f \n", latest_x, latest_y, latest_angle, latest_status, latest_g1,latest_g2, latest_slider);
        break;
    }

    default:
        break;
    }
}

static void start_mqtt_app(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = BROKER_URI,
        .credentials.client_id = "ESP32_Robot_Node",
        .session.keepalive = 30,
        .network.disable_auto_reconnect = false,
    };

    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    uart_mega_init();
    xTaskCreate(uart_send, "uart_tx_task", 3072, NULL, 5, NULL);

    s_wifi_event_group = xEventGroupCreate();

    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t conf = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&conf);

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &instance_any_id);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &instance_got_ip);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = "AirFiber5G",
            .password = "NoInternet1122",
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();

    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);

    esp_wifi_set_ps(WIFI_PS_NONE);

    start_mqtt_app();
}