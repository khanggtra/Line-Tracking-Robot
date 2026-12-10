#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "controller.h"
#include "velocity_ramp.h"

static char sent_telemetry[512];
static int CaptureSend(int socket, const char *bytes, int length, int flags);
// Exercise the production parser and serializer without starting an AP/server.
#define send CaptureSend
#include "../../components/driver/wifi/wifi_tcp/wifi_tcp.c"
#undef send

static int64_t now_us = 1000000;
int64_t esp_timer_get_time(void) { return now_us; }
TickType_t xTaskGetTickCount(void) { return (TickType_t)(now_us / 1000); }
void vTaskDelete(TaskHandle_t task) { (void)task; }
BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack,
                      void *parameters, UBaseType_t priority, TaskHandle_t *handle)
{
    (void)task; (void)name; (void)stack; (void)parameters; (void)priority; (void)handle;
    return pdPASS;
}
static int CaptureSend(int socket, const char *bytes, int length, int flags)
{
    (void)socket; (void)flags;
    assert(length > 0 && (size_t)length < sizeof(sent_telemetry));
    memcpy(sent_telemetry, bytes, (size_t)length);
    sent_telemetry[length] = '\0';
    return length;
}

static void Gains(float k2, float k3)
{
    const ControllerGains_t actual = Controller_GetGains();
    assert(actual.k2 == k2 && actual.k3 == k3);
}

int main(int argc, char **argv)
{
    Controller_Init();
    Gains(CONTROLLER_DEFAULT_K2, CONTROLLER_DEFAULT_K3);
    Controller_SetDVelocity(0.5f);
    now_us += 1000000;
    assert(fabsf(VelocityRamp_GetVelocity() - 0.5f) < 0.00001f);
    assert(Controller_SetGains(0, 0));
    assert(Controller_update(10, 0).angle_c_ddegrees == 0);
    assert(Controller_SetGains(70, 0));
    assert(Controller_update(10, 0).angle_c_ddegrees != 0);
    assert(Controller_SetGains(0, 1));
    assert(Controller_update(0, 0.2f).angle_c_ddegrees != 0);
    assert(fabsf(VelocityRamp_GetVelocity() - 0.5f) < 0.00001f);
    assert(!Controller_SetGains(NAN, 1) && !Controller_SetGains(1, INFINITY));
    assert(!Controller_SetGains(-1, 1) && !Controller_SetGains(1, -1));
    Gains(0, 1);

    float k2 = -1, k3 = -1;
    tcp_process_command("{\"cmd\":\"TUNE\",\"k2\":85.5,\"k3\":0.35}");
    assert(!WIFI_TCP_TakeStartRequest() && !WIFI_TCP_TakeResetRequest());
    assert(!WIFI_TCP_GetManualCommand(&(WIFI_ManualCommand_t){0}));
    assert(WIFI_TCP_TakeControllerGains(&k2, &k3));
    assert(k2 == 85.5f && k3 == 0.35f);
    assert(!WIFI_TCP_TakeControllerGains(&k2, &k3));
    assert(Controller_SetGains(k2, k3));
    Controller_Reset();
    Gains(85.5f, 0.35f);

    const char *invalid[] = {
        "{\"cmd\":\"TUNE\",\"k2\":1}",
        "{\"cmd\":\"TUNE\",\"k3\":1}",
        "{\"cmd\":\"TUNE\",\"k2\":-1,\"k3\":1}",
        "{\"cmd\":\"TUNE\",\"k2\":1,\"k3\":-1}",
        "{\"cmd\":\"TUNE\",\"k2\":NaN,\"k3\":1}",
        "{\"cmd\":\"TUNE\",\"k2\":1,\"k3\":Infinity}",
        "{\"cmd\":\"TUNE\",\"k2\":1e39,\"k3\":1}",
        "{\"cmd\":\"TUNE\",\"k2\":1,\"k3\":1e39}",
        "{\"cmd\":\"TUNE\",\"k2\":\"70\",\"k3\":1}",
        "{\"cmd\":\"TUNE\",\"k2\":null,\"k3\":1}",
        "{\"cmd\":\"TUNE\",\"k2\":70oops,\"k3\":1}"
    };
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        tcp_process_command(invalid[i]);
        assert(!WIFI_TCP_TakeControllerGains(&k2, &k3));
    }
    tcp_process_command("{\"cmd\":\"TUNE\",\"k2\":10,\"k3\":0.1}");
    tcp_process_command(invalid[0]); // A partial command cannot corrupt the pending pair.
    assert(WIFI_TCP_TakeControllerGains(&k2, &k3) && k2 == 10 && k3 == 0.1f);
    tcp_process_command("{\"cmd\":\"TUNE\",\"k2\":10,\"k3\":0.1}");
    tcp_process_command("{\"cmd\":\"TUNE\",\"k2\":20,\"k3\":0.4}");
    assert(!WIFI_TCP_TakeControllerGains(NULL, &k3));
    assert(WIFI_TCP_TakeControllerGains(&k2, &k3) && k2 == 20 && k3 == 0.4f);

    Controller_Init();
    Gains(CONTROLLER_DEFAULT_K2, CONTROLLER_DEFAULT_K3);
    WIFI_Telemetry_t data = {
        .velocity_mps = 0.8f, .motor_speed_rpm = 600,
        .displacement_mm = 65535, .payload_mass_kg = 2,
        .wsensor_adc = 4095, .camera_lamp_on = 1, .line_error_mm = -120.25f,
        .controller_k2 = CONTROLLER_DEFAULT_K2, .controller_k3 = CONTROLLER_DEFAULT_K3,
        .line_detected = true, .state = WIFI_ROBOT_STATE_RUNNING,
        .line_vector = {.valid = true, .x0 = -120, .y0 = -100, .x1 = 120, .y1 = 100, .index = 255}
    };
    assert(WIFI_TCP_UpdateTelemetry(&data) == ESP_OK);
    assert(tcp_send_telemetry(1) == ESP_OK);
    assert(strstr(sent_telemetry, "\"controller_k2\":70,"));
    assert(strstr(sent_telemetry, "\"controller_k3\":"));
    if (argc == 2) {
        FILE *file = fopen(argv[1], "wb");
        assert(file != NULL);
        assert(fputs(sent_telemetry, file) >= 0);
        assert(fclose(file) == 0);
    }
    data.controller_k2 = data.controller_k3 = FLT_MAX;
    assert(WIFI_TCP_UpdateTelemetry(&data) == ESP_OK && tcp_send_telemetry(1) == ESP_OK);
    puts("PASS: live K2/K3 affect steering, preserve ramp/reset, validate complete commands and fit telemetry");
    return 0;
}
