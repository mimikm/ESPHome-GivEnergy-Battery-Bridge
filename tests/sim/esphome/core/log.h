#pragma once
extern bool sim_verbose;
#define SIM_LOG(...) do { if (sim_verbose) { std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
#define ESP_LOGE(tag, ...) SIM_LOG("    [E] " __VA_ARGS__)
#define ESP_LOGW(tag, ...) SIM_LOG("    [W] " __VA_ARGS__)
#define ESP_LOGI(tag, ...) SIM_LOG("    [I] " __VA_ARGS__)
#define ESP_LOGD(tag, ...) do {} while (0)
#define ESP_LOGV(tag, ...) do {} while (0)
#define ESP_LOGCONFIG(tag, ...) do {} while (0)
#define LOG_PIN(...) do {} while (0)
#define LOG_UPDATE_INTERVAL(x) do {} while (0)
#define YESNO(x) ((x) ? "YES" : "NO")
