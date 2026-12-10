#include "wifi_tcp.h"
#include "board.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>
#include <float.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#define TCP_TASK_STACK_SIZE       4096
#define TCP_TASK_PRIORITY         5
#define TCP_RX_BUFFER_SIZE        256
#define TCP_TX_BUFFER_SIZE        512
#define TCP_PORT                  WIFI_TCP_PORT
#define TCP_TELEMETRY_PERIOD_MS   WIFI_TELEMETRY_PERIOD_MS

static portMUX_TYPE tcp_mux = portMUX_INITIALIZER_UNLOCKED;

static WIFI_Telemetry_t telemetry_data = {
    .velocity_mps = 0.0f,
    .payload_mass_kg = 0.0f,
    .wsensor_adc = -1,
    .camera_lamp_on = -1,
    .line_error_mm = 0.0f,
    .line_detected = false,
    .state = WIFI_ROBOT_STATE_IDLE
};

static bool start_requested = false;
static bool reset_requested = false;
static bool manual_command_pending = false;
static bool lamp_command_pending;
static bool lamp_command_on;
static bool gains_pending;
static float pending_k2;
static float pending_k3;
static WIFI_ManualCommand_t manual_command = {0};
static bool client_connected = false;

static void tcp_handle_client(int client_socket);
static void tcp_server_task(void *arg);

static const char *tcp_find_json_value(const char *json, const char *key)
{
    char key_token[32];
    int length = snprintf(key_token, sizeof(key_token), "\"%s\"", key);
    if (length < 0 || (size_t)length >= sizeof(key_token))
    {
        return NULL;
    }

    const char *position = strstr(json, key_token);
    if (position == NULL)
    {
        return NULL;
    }

    position += length;
    while (isspace((unsigned char)*position))
    {
        position++;
    }

    if (*position != ':')
    {
        return NULL;
    }

    position++;
    while (isspace((unsigned char)*position))
    {
        position++;
    }

    return position;
}

static bool tcp_get_json_string(
    const char *json,
    const char *key,
    char *value,
    size_t value_size)
{
    const char *position = tcp_find_json_value(json, key);
    if (position == NULL || *position != '"' || value_size == 0)
    {
        return false;
    }

    position++;
    const char *end = strchr(position, '"');
    if (end == NULL)
    {
        return false;
    }

    size_t length = (size_t)(end - position);
    if (length >= value_size)
    {
        return false;
    }

    memcpy(value, position, length);
    value[length] = '\0';
    return true;
}

static bool tcp_get_json_number(
    const char *json,
    const char *key,
    double *value)
{
    const char *position = tcp_find_json_value(json, key);
    if (position == NULL)
    {
        return false;
    }

    char *end;
    double parsed_value = strtod(position, &end);
    if (end == position || !isfinite(parsed_value))
    {
        return false;
    }

    while (isspace((unsigned char)*end))
    {
        end++;
    }

    if (*end != ',' && *end != '}')
    {
        return false;
    }

    *value = parsed_value;
    return true;
}

static void tcp_process_command(const char *command)
{
    char command_name[16];
    if (!tcp_get_json_string(command, "cmd", command_name,
                             sizeof(command_name)))
    {
        return;
    }

    if (strcmp(command_name, "START") == 0)
    {
        portENTER_CRITICAL(&tcp_mux);
        start_requested = true;
        portEXIT_CRITICAL(&tcp_mux);

    }
    else if (strcmp(command_name, "RESET") == 0)
    {
        portENTER_CRITICAL(&tcp_mux);
        reset_requested = true;
        portEXIT_CRITICAL(&tcp_mux);

    }
    else if (strcmp(command_name, "LAMP") == 0)
    {
        double on;
        if (!tcp_get_json_number(command, "on", &on) || (on != 0.0 && on != 1.0))
        {
            return;
        }
        portENTER_CRITICAL(&tcp_mux);
        lamp_command_on = on == 1.0;
        lamp_command_pending = true;
        portEXIT_CRITICAL(&tcp_mux);
    }
    else if (strcmp(command_name, "TUNE") == 0)
    {
        double k2, k3;
        if (!tcp_get_json_number(command, "k2", &k2) ||
            !tcp_get_json_number(command, "k3", &k3) ||
            k2 < 0.0 || k3 < 0.0 || k2 > FLT_MAX || k3 > FLT_MAX) {
            return;
        }
        portENTER_CRITICAL(&tcp_mux);
        pending_k2 = (float)k2;
        pending_k3 = (float)k3;
        gains_pending = true;
        portEXIT_CRITICAL(&tcp_mux);
    }
    else if (strcmp(command_name, "MANUAL") == 0)
    {
        double velocity;
        double angle;

        if (!tcp_get_json_number(command, "velocity_mps", &velocity) ||
            !tcp_get_json_number(command, "angle_deg", &angle) ||
            velocity < 0.0 ||
            velocity > 1.2 ||
            angle < -90.0 ||
            angle > 90.0)
        {
            return;
        }
        else
        {
            WIFI_ManualCommand_t new_command = {
                .velocity_mps = (float)velocity,
                .angle_ddegrees = (int16_t)(
                    angle * 10.0 + (angle >= 0.0 ? 0.5 : -0.5))
            };

            portENTER_CRITICAL(&tcp_mux);
            manual_command = new_command;
            manual_command_pending = true;
            portEXIT_CRITICAL(&tcp_mux);

        }
    }
}

static const char *tcp_get_state_string(WIFI_RobotState_t state)
{
    switch (state)
    {
        case WIFI_ROBOT_STATE_IDLE:
            return "IDLE";

        case WIFI_ROBOT_STATE_RUNNING:
            return "RUNNING";

        case WIFI_ROBOT_STATE_MANUAL:
            return "MANUAL";

        case WIFI_ROBOT_STATE_MEASURING:
            return "MEASURING";

        case WIFI_ROBOT_STATE_DONE:
            return "DONE";

        case WIFI_ROBOT_STATE_PAUSED:
            return "PAUSED";

        case WIFI_ROBOT_STATE_ERROR:
            return "ERROR";

        default:
            return "UNKNOWN";
    }
}

static esp_err_t tcp_send_telemetry(int client_socket)
{
    WIFI_Telemetry_t data;

    portENTER_CRITICAL(&tcp_mux);
    data = telemetry_data;
    portEXIT_CRITICAL(&tcp_mux);

    char tx_buffer[TCP_TX_BUFFER_SIZE];

    int length = snprintf(
        tx_buffer,
        sizeof(tx_buffer),
        "{\"type\":\"telemetry\","
        "\"velocity_mps\":%.3f,"
        "\"motor_speed_rpm\":%d,"
        "\"displacement_mm\":%u,"
        "\"payload_mass_kg\":%.3f,"
        "\"wsensor_adc\":%d,"
        "\"camera_lamp_on\":%d,"
        "\"line_error_mm\":%.3f,"
        "\"controller_k2\":%.9g,\"controller_k3\":%.9g,"
        "\"line_detected\":%s,"
        "\"line_vector\":{\"valid\":%s,\"units\":\"mm\","
        "\"x0\":%.3f,\"y0\":%.3f,\"x1\":%.3f,\"y1\":%.3f,\"index\":%u},"
        "\"state\":\"%s\"}\n",
        (double)data.velocity_mps,
        (int)data.motor_speed_rpm,
        (unsigned int)data.displacement_mm,
        (double)data.payload_mass_kg,
        (int)data.wsensor_adc,
        (int)data.camera_lamp_on,
        (double)data.line_error_mm,
        (double)data.controller_k2,
        (double)data.controller_k3,
        data.line_detected ? "true" : "false",
        data.line_vector.valid ? "true" : "false",
        (double)data.line_vector.x0,
        (double)data.line_vector.y0,
        (double)data.line_vector.x1,
        (double)data.line_vector.y1,
        (unsigned int)data.line_vector.index,
        tcp_get_state_string(data.state)
    );

    if (length < 0 || length >= sizeof(tx_buffer))
    {
        return ESP_FAIL;
    }

    int sent = send(client_socket, tx_buffer, length, 0);

    if (sent != length)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

static void tcp_handle_client(int client_socket)
{
    char rx_buffer[TCP_RX_BUFFER_SIZE];
    char command_buffer[TCP_RX_BUFFER_SIZE];

    size_t command_length = 0;

    struct timeval timeout = {
        .tv_sec = 0,
        .tv_usec = 20000
    };

    setsockopt(
        client_socket,
        SOL_SOCKET,
        SO_RCVTIMEO,
        &timeout,
        sizeof(timeout)
    );

    portENTER_CRITICAL(&tcp_mux);
    client_connected = true;
    portEXIT_CRITICAL(&tcp_mux);

    TickType_t last_telemetry_time = xTaskGetTickCount();

    while (1)
    {
        int received = recv(
            client_socket,
            rx_buffer,
            sizeof(rx_buffer),
            0
        );

        if (received > 0)
        {
            for (int i = 0; i < received; i++)
            {
                char c = rx_buffer[i];

                if (c == '\n')
                {
                    command_buffer[command_length] = '\0';

                    if (command_length > 0 &&
                        command_buffer[command_length - 1] == '\r')
                    {
                        command_buffer[command_length - 1] = '\0';
                    }

                    tcp_process_command(command_buffer);
                    command_length = 0;
                }
                else if (command_length < sizeof(command_buffer) - 1)
                {
                    command_buffer[command_length++] = c;
                }
                else
                {
                    command_length = 0;
                }
            }
        }
        else if (received == 0)
        {
            break;
        }

        TickType_t current_time = xTaskGetTickCount();

        if ((current_time - last_telemetry_time) >=
            pdMS_TO_TICKS(TCP_TELEMETRY_PERIOD_MS))
        {
            if (tcp_send_telemetry(client_socket) != ESP_OK)
            {
                break;
            }

            last_telemetry_time = current_time;
        }
    }

    shutdown(client_socket, SHUT_RDWR);
    close(client_socket);

    portENTER_CRITICAL(&tcp_mux);
    client_connected = false;
    portEXIT_CRITICAL(&tcp_mux);

}

static void tcp_server_task(void *arg)
{
    struct sockaddr_in server_address = {0};

    int server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);

    if (server_socket < 0)
    {
        vTaskDelete(NULL);
        return;
    }

    int reuse = 1;

    setsockopt(
        server_socket,
        SOL_SOCKET,
        SO_REUSEADDR,
        &reuse,
        sizeof(reuse)
    );

    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(TCP_PORT);
    server_address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(
            server_socket,
            (struct sockaddr *)&server_address,
            sizeof(server_address)
        ) != 0)
    {
        close(server_socket);
        vTaskDelete(NULL);
        return;
    }

    if (listen(server_socket, 1) != 0)
    {
        close(server_socket);
        vTaskDelete(NULL);
        return;
    }

    while (1)
    {
        struct sockaddr_in client_address;
        socklen_t address_length = sizeof(client_address);

        int client_socket = accept(
            server_socket,
            (struct sockaddr *)&client_address,
            &address_length
        );

        if (client_socket < 0)
        {
            continue;
        }

        tcp_handle_client(client_socket);
    }
}

esp_err_t WIFI_TCP_Start(void)
{
    BaseType_t result = xTaskCreate(
        tcp_server_task,
        "wifi_tcp_server",
        TCP_TASK_STACK_SIZE,
        NULL,
        TCP_TASK_PRIORITY,
        NULL
    );

    if (result != pdPASS)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t WIFI_TCP_UpdateTelemetry(const WIFI_Telemetry_t *data)
{
    if (data == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&tcp_mux);
    telemetry_data = *data;
    portEXIT_CRITICAL(&tcp_mux);

    return ESP_OK;
}

bool WIFI_TCP_TakeStartRequest(void)
{
    bool requested;

    portENTER_CRITICAL(&tcp_mux);
    requested = start_requested;
    start_requested = false;
    portEXIT_CRITICAL(&tcp_mux);

    return requested;
}

bool WIFI_TCP_TakeResetRequest(void)
{
    bool requested;

    portENTER_CRITICAL(&tcp_mux);
    requested = reset_requested;
    reset_requested = false;
    portEXIT_CRITICAL(&tcp_mux);

    return requested;
}

bool WIFI_TCP_GetManualCommand(WIFI_ManualCommand_t *command)
{
    if (command == NULL)
    {
        return false;
    }

    bool pending;
    portENTER_CRITICAL(&tcp_mux);
    pending = manual_command_pending;
    if (pending)
    {
        *command = manual_command;
        manual_command_pending = false;
    }
    portEXIT_CRITICAL(&tcp_mux);

    return pending;
}

bool WIFI_TCP_IsClientConnected(void)
{
    bool connected;

    portENTER_CRITICAL(&tcp_mux);
    connected = client_connected;
    portEXIT_CRITICAL(&tcp_mux);

    return connected;
}

bool WIFI_TCP_TakeLampCommand(bool *on)
{
    if (on == NULL)
    {
        return false;
    }
    portENTER_CRITICAL(&tcp_mux);
    const bool pending = lamp_command_pending;
    if (pending)
    {
        *on = lamp_command_on;
        lamp_command_pending = false;
    }
    portEXIT_CRITICAL(&tcp_mux);
    return pending;
}

bool WIFI_TCP_TakeControllerGains(float *k2, float *k3)
{
    if (k2 == NULL || k3 == NULL) return false;
    portENTER_CRITICAL(&tcp_mux);
    const bool pending = gains_pending;
    if (pending) {
        *k2 = pending_k2;
        *k3 = pending_k3;
        gains_pending = false;
    }
    portEXIT_CRITICAL(&tcp_mux);
    return pending;
}
