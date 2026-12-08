#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <math.h>
#include <string.h>
#include <avr/pgmspace.h>
#include "prediction.h"

#define PRED_HIST 12

static pred_sample_t hist[PRED_HIST];
static uint8_t hist_head = 0;
static uint8_t hist_count = 0;

extern float rain_rate_mm_h;

static void copy_P(char *out, uint16_t len, const char *src)
{
    if(len == 0)
        return;

    strncpy_P(out, src, len);
    out[len - 1] = '\0';
}

void pred_init(void)
{
    hist_head = 0;
    hist_count = 0;
    memset(hist, 0, sizeof(hist));
}

void pred_add_sample(int16_t temp_x10, uint16_t hum_x10,
                     uint16_t press_x10, int16_t wind_x10)
{
    uint8_t idx = hist_head;

    hist[idx].temp_x10 = temp_x10;
    hist[idx].hum_x10 = hum_x10;
    hist[idx].press_x10 = press_x10;
    hist[idx].wind_x10 = wind_x10;

    hist_head = (hist_head + 1) % PRED_HIST;
    if(hist_count < PRED_HIST)
        hist_count++;
}

float pred_dewpoint(float temp, float hum)
{
    if(hum <= 0.0f) return -999.0f;
    if(hum > 100.0f) hum = 100.0f;
    float a = 17.27f;
    float b = 237.7f;
    float gamma = (a * temp) / (b + temp) + logf(hum / 100.0f);
    float dp = (b * gamma) / (a - gamma);
    return dp;
}

float pred_heat_index(float temp, float hum)
{
    // simple approximation for > 27C
    if(temp < 27.0f) return temp;
    float T = temp;
    float R = hum;
    float HI = -8.78469475556f + 1.61139411f*T + 2.33854883889f*R 
             - 0.14611605f*T*R - 0.012308094f*T*T - 0.0164248277778f*R*R 
             + 0.002211732f*T*T*R + 0.00072546f*T*R*R 
             - 0.000003582f*T*T*R*R;
    return HI;
}

pred_state_t pred_get_state(void)
{
    if(hist_count < 3)
        return PRED_STATE_NO_DATA;

    // get last and older samples
    uint8_t last = (hist_head + PRED_HIST - 1) % PRED_HIST;
    uint8_t prev2 = (hist_head + PRED_HIST - 3) % PRED_HIST;

    uint16_t press_now = hist[last].press_x10;
    int16_t dpress_x10 = (int16_t)press_now - (int16_t)hist[prev2].press_x10;

    uint16_t hum_now = hist[last].hum_x10;
    int16_t wind_now = hist[last].wind_x10;
    float temp_now = hist[last].temp_x10 / 10.0f;
    float dp_now = pred_dewpoint(temp_now, hum_now / 10.0f);

    // Zambretti-like simplified logic (valores escalados x10)
    if(rain_rate_mm_h > 0.0f)
    {
        if(dpress_x10 < -5 || wind_now > 250)
            return PRED_STATE_STORM;
        return PRED_STATE_RAINING;
    }
    if(press_now < 10050 && dpress_x10 < -10 && hum_now > 800)
        return PRED_STATE_RAIN_LIKELY;
    if(dpress_x10 < -15 && hum_now > 750)
        return PRED_STATE_RAIN_POSSIBLE;
    if(dpress_x10 > 10 && hum_now < 700 && wind_now < 150)
        return PRED_STATE_SUNNY;
    if(press_now > 10230 && dpress_x10 >= -2 && hum_now < 600)
        return PRED_STATE_ANTICYCLONE;
    if(hum_now > 900 && temp_now - dp_now < 2.0f)
        return PRED_STATE_FOG;
    if(wind_now > 250 && dpress_x10 < -5)
        return PRED_STATE_WINDY;
    if(dpress_x10 > 5)
        return PRED_STATE_IMPROVING;
    if(dpress_x10 < -5)
        return PRED_STATE_WORSENING;

    return PRED_STATE_STABLE;
}

static const char pred_str_no_data[]       PROGMEM = "PRED: INSUFICIENTES DATOS";
static const char pred_str_storm[]         PROGMEM = "PRED: LLUVIA + EMPEORANDO";
static const char pred_str_raining[]       PROGMEM = "PRED: LLOVIENDO ACTUALMENTE";
static const char pred_str_rain_likely[]   PROGMEM = "PRED: LLUVIA PROBABLE/INMINENTE";
static const char pred_str_rain_possible[] PROGMEM = "PRED: POSIBLE LLUVIA (BAJADA PRESION)";
static const char pred_str_sunny[]         PROGMEM = "PRED: MEJORANDO / SOLEADO";
static const char pred_str_anticyclone[]   PROGMEM = "PRED: ESTABLE / ANTICICLON";
static const char pred_str_fog[]           PROGMEM = "PRED: NIEBLA/ROCIO PROBABLE";
static const char pred_str_windy[]         PROGMEM = "PRED: VIENTOS FUERTES + INESTABLE";
static const char pred_str_improving[]     PROGMEM = "PRED: TENDENCIA A MEJORAR";
static const char pred_str_worsening[]     PROGMEM = "PRED: TENDENCIA A EMPEORAR";
static const char pred_str_stable[]        PROGMEM = "PRED: TIEMPO ESTABLE";

static const char * const pred_state_texts[PRED_STATE_COUNT] PROGMEM = {
    pred_str_no_data,
    pred_str_storm,
    pred_str_raining,
    pred_str_rain_likely,
    pred_str_rain_possible,
    pred_str_sunny,
    pred_str_anticyclone,
    pred_str_fog,
    pred_str_windy,
    pred_str_improving,
    pred_str_worsening,
    pred_str_stable
};

const char *pred_state_text_P(pred_state_t state)
{
    if(state >= PRED_STATE_COUNT)
        state = PRED_STATE_STABLE;

    return (const char *)pgm_read_ptr(&pred_state_texts[state]);
}

const char *pred_forecast_P(void)
{
    return pred_state_text_P(pred_get_state());
}

void pred_forecast(char *out, uint16_t len)
{
    copy_P(out, len, pred_forecast_P());
}
