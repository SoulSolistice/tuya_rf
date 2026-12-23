#pragma once
// Host stand-in, see hal.h. Messages are type checked and go to host_log().

__attribute__((format(printf, 2, 3))) void host_log(char level, const char *format, ...);

#define ESP_LOGE(tag, ...) host_log('E', __VA_ARGS__)
#define ESP_LOGW(tag, ...) host_log('W', __VA_ARGS__)
#define ESP_LOGI(tag, ...) host_log('I', __VA_ARGS__)
#define ESP_LOGD(tag, ...) host_log('D', __VA_ARGS__)
#define ESP_LOGV(tag, ...) host_log('V', __VA_ARGS__)
#define ESP_LOGCONFIG(tag, ...) host_log('C', __VA_ARGS__)
#define LOG_PIN(prefix, pin) host_log('C', "%sP%d", prefix, (pin)->get_pin())
#define ONOFF(b) ((b) ? "ON" : "OFF")
