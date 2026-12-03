#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>
typedef struct {
    float wind_speed;
    float rain_rate;
    float outside_temp;
    float inside_temp;
    uint8_t inside_temp_valid;
    const float *remote_temp;
    const float *remote_humidity;
    const float *remote_pressure;
    const uint32_t *remote_last;
    const uint16_t *remote_battery_mv;
    const uint8_t *remote_ok;
} display_data_t;

void display_init(void);
void display_update_if_idle(void);
void display_show_welcome(void);
void display_show(const display_data_t *data, uint32_t now_ms);
void display_set_view_mode(uint8_t view_mode);
uint8_t display_get_view_mode(void);
uint8_t display_next_view_mode(void);
void display_add_temp_sample(float temperature);

#endif
