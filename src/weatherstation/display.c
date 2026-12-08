#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include "display.h"

#include <stdlib.h>
#include <string.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include "ds18b20.h"
#include "bme280.h"
#include "prediction.h"
#include "ssd1306.h"
#include "uart.h"
#include "lora.h"
#include "scheduler.h"

extern float velocidad;
extern float current_temp;
extern float bme_temp;
extern float bme_hum;
extern float bme_press;
extern uint8_t bme_present;
extern uint8_t bme_data_valid;
extern float rain_rate_mm_h;

#define TEMP_HISTORY_LEN 64
#define TEMP_HIST_EMPTY ((int8_t)-128)

static uint8_t current_view_mode = 0;
static int8_t temp_history[TEMP_HISTORY_LEN];
static uint8_t temp_hist_head = 0;

static float display_temp(void)
{
    uint8_t i;

    if(current_temp != DS18B20_ERROR_TEMP)
        return current_temp;

    for(i = 0; i < LORA_NODE_COUNT; i++)
    {
        const lora_remote_data_t *n = lora_get_node(i);
        if(n && n->ok)
            return n->temp_x10 / 10.0f;
    }

    if(bme_present && bme_data_valid && bme_temp > -50.0f)
        return bme_temp;

    return DS18B20_ERROR_TEMP;
}

static void print_time(uint32_t seconds)
{
    char line[16];
    uint8_t pos;
    uint8_t minutes = (uint8_t)((seconds / 60UL) % 60UL);
    uint8_t secs = (uint8_t)(seconds % 60UL);

    ultoa(seconds / 3600UL, line, 10);
    pos = (uint8_t)strlen(line);
    line[pos++] = ':';
    line[pos++] = (char)('0' + minutes / 10);
    line[pos++] = (char)('0' + minutes % 10);
    line[pos++] = ':';
    line[pos++] = (char)('0' + secs / 10);
    line[pos++] = (char)('0' + secs % 10);
    line[pos] = '\0';

    ssd1306_draw_string(7, 1, line);
}

static void update_graph(void)
{
    char line[24] = {0};
    char tmin[8], tmax[8];
    int8_t vmin = 127, vmax = -128;
    uint8_t i, x;
    uint8_t prev_y = 0, have_prev = 0;
    float tdisp = display_temp();

    ssd1306_clear();
    strcpy_P(line, PSTR("TEMP "));
    if(tdisp == DS18B20_ERROR_TEMP)
        strcat_P(line, PSTR("--.- C"));
    else
    {
        char t[8];
        dtostrf(tdisp, 4, 1, t);
        strcat(line, t);
        strcat_P(line, PSTR(" C"));
    }
    ssd1306_draw_string_centered(0, line);

    for(i = 0; i < TEMP_HISTORY_LEN; i++)
    {
        int8_t v = temp_history[i];
        if(v == TEMP_HIST_EMPTY)
            continue;
        if(v < vmin) vmin = v;
        if(v > vmax) vmax = v;
    }

    if(vmax < vmin)
    {
        ssd1306_draw_string_centered_P(3, PSTR("SIN DATOS"));
        ssd1306_update();
        return;
    }

    if(vmax == vmin)
        vmax = vmin + 1;

    for(x = 0; x < TEMP_HISTORY_LEN; x++)
    {
        uint8_t idx = (uint8_t)((temp_hist_head + x) &
                                (TEMP_HISTORY_LEN - 1));
        int8_t v = temp_history[idx];
        uint8_t px = (uint8_t)(x * 2);
        uint8_t y;

        if(v == TEMP_HIST_EMPTY)
        {
            have_prev = 0;
            continue;
        }

        y = (uint8_t)(8 + (uint16_t)(vmax - v) * 47 / (vmax - vmin));
        if(have_prev)
        {
            uint8_t y0 = prev_y, y1 = y, yy;
            if(y0 > y1)
            {
                uint8_t swap = y0;
                y0 = y1;
                y1 = swap;
            }
            for(yy = y0; yy <= y1; yy++)
            {
                ssd1306_draw_pixel(px, yy);
                ssd1306_draw_pixel((uint8_t)(px + 1), yy);
            }
        }
        else
        {
            ssd1306_draw_pixel(px, y);
            ssd1306_draw_pixel((uint8_t)(px + 1), y);
        }
        prev_y = y;
        have_prev = 1;
    }

    itoa(vmin / 2, tmin, 10);
    itoa(vmax / 2, tmax, 10);
    strcpy(line, tmin);
    strcat_P(line, PSTR(".."));
    strcat(line, tmax);
    strcat_P(line, PSTR(" C"));
    ssd1306_draw_string(7, 34, line);
    ssd1306_update();
}

static void draw_bme_rows(float temp, float hum, float press, char *value)
{
    dtostrf(temp, 5, 1, value);
    strcat_P(value, PSTR(" C"));
    ssd1306_draw_string_P(2, 0, PSTR("TEMP"));
    ssd1306_draw_string(2, 76, value);

    dtostrf(hum, 5, 1, value);
    strcat_P(value, PSTR(" %"));
    ssd1306_draw_string_P(3, 0, PSTR("HUM"));
    ssd1306_draw_string(3, 76, value);

    dtostrf(press, 6, 1, value);
    strcat_P(value, PSTR(" hPa"));
    ssd1306_draw_string_P(4, 0, PSTR("PRES"));
    ssd1306_draw_string(4, 64, value);
}

static void update_remote(uint32_t now_ms)
{
    char value[16];
    const lora_remote_data_t *n = lora_get_node(0);

    ssd1306_clear();
    ssd1306_draw_string_centered_P(0, PSTR("NODO REMOTO 1"));
    if(!n || !n->ok)
    {
        ssd1306_draw_string_centered_P(3, PSTR("SIN ENLACE"));
        ssd1306_update();
        return;
    }

    draw_bme_rows(n->temp_x10 / 10.0f, n->hum_x10 / 10.0f,
                  (float)n->press_hpa, value);

    if(n->battery_mv)
    {
        value[0] = (n->battery_mv / 1000) + '0';
        value[1] = '.';
        value[2] = ((n->battery_mv % 1000) / 100) + '0';
        value[3] = ((n->battery_mv % 100) / 10) + '0';
        value[4] = ' ';
        value[5] = 'V';
        value[6] = '\0';
        ssd1306_draw_string_P(5, 0, PSTR("BATT"));
        ssd1306_draw_string(5, 76, value);
    }
    else
    {
        ssd1306_draw_string_P(5, 0, PSTR("BATT"));
        ssd1306_draw_string_P(5, 76, PSTR("--"));
    }

    ultoa((now_ms - n->last) / 1000, value, 10);
    strcat_P(value, PSTR(" s"));
    ssd1306_draw_string_P(6, 0, PSTR("EDAD"));
    ssd1306_draw_string(6, 76, value);
    ssd1306_update();
}

static void update_local_bme(void)
{
    char value[16];

    ssd1306_clear();
    ssd1306_draw_string_centered_P(0, PSTR("NODO LOCAL"));
    if(!bme_present || !bme_data_valid)
    {
        ssd1306_draw_string_centered_P(3, PSTR("SIN DATOS"));
        ssd1306_update();
        return;
    }

    draw_bme_rows(bme_temp, bme_hum, bme_press, value);
    ssd1306_update();
}

static void update_forecast(void)
{
    const char *p = pred_forecast_P();
    char line[22];
    uint8_t page = 3;

    ssd1306_clear();
    ssd1306_draw_string_centered_P(0, PSTR("PREVISION"));

    // Salta el prefijo "PRED: "
    p += 6;

    // Parte el texto en lineas centradas de hasta 21 caracteres
    while(pgm_read_byte(p) != '\0' && page < 7)
    {
        uint8_t len = 0;
        uint8_t last_space = 0;
        char c;

        while((c = (char)pgm_read_byte(p)) == ' ')
            p++;

        while(len < 21 && (c = (char)pgm_read_byte(p + len)) != '\0')
        {
            line[len] = c;
            if(c == ' ')
                last_space = len;
            len++;
        }

        if(pgm_read_byte(p + len) != '\0' &&
           pgm_read_byte(p + len) != ' ' &&
           last_space > 0)
        {
            len = last_space;
        }

        line[len] = '\0';
        ssd1306_draw_string_centered(page++, line);
        p += len;
    }

    ssd1306_update();
}

static void draw_temp_line(uint8_t page, const char *label,
                           float temperature, uint8_t valid)
{
    char line[24];
    char value[8];

    strcpy_P(line, label);
    if(valid)
    {
        dtostrf(temperature, 4, 1, value);
        strcat(line, value);
    }
    else
        strcat_P(line, PSTR("--.-"));
    strcat_P(line, PSTR(" C"));
    ssd1306_draw_string_centered(page, line);
}

static void update_main(uint32_t now_ms)
{
    char line[24] = {0};

    ssd1306_clear();
    ssd1306_draw_string_centered_P(0, PSTR("WIND SPEED"));
    dtostrf(velocidad, 5, 1, line);
    strcat_P(line, PSTR(" km/h"));
    ssd1306_draw_string_centered(1, line);
    ssd1306_draw_string_centered_P(2, PSTR("RAIN RATE"));
    dtostrf(rain_rate_mm_h, 4, 2, line);
    strcat_P(line, PSTR(" mm/h"));
    ssd1306_draw_string_centered(3, line);
    draw_temp_line(4, PSTR("OUT TEMP: "), current_temp,
                   current_temp != DS18B20_ERROR_TEMP);
    draw_temp_line(5, PSTR("IN TEMP: "), bme_temp,
                   bme_present && bme_data_valid);
    print_time(now_ms / 1000);
    ssd1306_update();
}

void display_init(void)
{
    uint8_t i;
    current_view_mode = 0;
    temp_hist_head = 0;
    for(i = 0; i < TEMP_HISTORY_LEN; i++)
        temp_history[i] = TEMP_HIST_EMPTY;
    ssd1306_init();
}

void display_show_welcome(void)
{
    ssd1306_clear();
    ssd1306_draw_string_centered_P(3, PSTR("Weather Station 1.0"));
    ssd1306_draw_string_centered_P(4, PSTR("TCC 2026(C)"));
    ssd1306_update();
    _delay_ms(2500);
    ssd1306_clear();
    ssd1306_update();
}

void display_show(uint32_t now_ms)
{
    if(current_view_mode == 1)
        update_local_bme();
    else if(current_view_mode == 2)
        update_remote(now_ms);
    else if(current_view_mode == 3)
        update_graph();
    else if(current_view_mode == 4)
        update_forecast();
    else
        update_main(now_ms);
}

void display_set_view_mode(uint8_t view_mode)
{
    current_view_mode = (uint8_t)(view_mode % 5);
}

uint8_t display_get_view_mode(void)
{
    return current_view_mode;
}

uint8_t display_next_view_mode(void)
{
    display_set_view_mode((uint8_t)(current_view_mode + 1));
    return current_view_mode;
}

void display_add_temp_sample(float temperature)
{
    int16_t scaled;

    if(temperature == DS18B20_ERROR_TEMP)
    {
        temp_history[temp_hist_head] = TEMP_HIST_EMPTY;
        temp_hist_head = (uint8_t)((temp_hist_head + 1) &
                                   (TEMP_HISTORY_LEN - 1));
        return;
    }
    scaled = (int16_t)(temperature * 2.0f);
    if(scaled > 127) scaled = 127;
    if(scaled < -127) scaled = -127;
    temp_history[temp_hist_head] = (int8_t)scaled;
    temp_hist_head = (uint8_t)((temp_hist_head + 1) & (TEMP_HISTORY_LEN - 1));
}

void display_update_if_idle(void)
{
    if(uart_rx_available())
        return;

    display_show(sched_get_tick());
}
