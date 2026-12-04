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

void pred_init(void);
void pred_add_sample(int16_t temp_x10, uint16_t hum_x10,
                     uint16_t press_x10, int16_t wind_x10);

// Devuelve una prediccion de texto almacenada en flash (PROGMEM).
const char *pred_forecast_P(void);
void pred_forecast(char *out, uint16_t len);
float pred_dewpoint(float temp, float hum);
float pred_heat_index(float temp, float hum);

#endif
