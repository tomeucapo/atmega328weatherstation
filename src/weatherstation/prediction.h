#ifndef PREDICT_H
#define PREDICT_H

#include <stdint.h>

// Muestra compacta (8 B) para no gastar SRAM: los valores se
// guardan escalados x10 en enteros en lugar de float.
typedef struct {
    int16_t temp_x10;     // decimas de grado C
    uint16_t hum_x10;     // decimas de %HR
    uint16_t press_x10;   // decimas de hPa
    int16_t wind_x10;     // decimas de km/h
} pred_sample_t;

// Estados de prediccion meteorologica (ordenados por prioridad).
typedef enum {
    PRED_STATE_NO_DATA = 0,
    PRED_STATE_STORM,
    PRED_STATE_RAINING,
    PRED_STATE_RAIN_LIKELY,
    PRED_STATE_RAIN_POSSIBLE,
    PRED_STATE_SUNNY,
    PRED_STATE_ANTICYCLONE,
    PRED_STATE_FOG,
    PRED_STATE_WINDY,
    PRED_STATE_IMPROVING,
    PRED_STATE_WORSENING,
    PRED_STATE_STABLE,
    PRED_STATE_COUNT
} pred_state_t;

void pred_init(void);
void pred_add_sample(int16_t temp_x10, uint16_t hum_x10,
                     uint16_t press_x10, int16_t wind_x10);

// Devuelve el estado actual de la prediccion o su texto en flash (PROGMEM).
pred_state_t pred_get_state(void);
const char *pred_state_text_P(pred_state_t state);
const char *pred_forecast_P(void);
void pred_forecast(char *out, uint16_t len);
float pred_dewpoint(float temp, float hum);
float pred_heat_index(float temp, float hum);

#endif
