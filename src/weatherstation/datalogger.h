#ifndef DATALOGGER_H
#define DATALOGGER_H

#include <stdint.h>

// Datos compactos de una lectura en las mismas unidades que se guardan.
typedef struct {
    uint32_t uptime_s;
    uint16_t wind_x10;
    int16_t temp_x10;
    uint16_t hum_x10;
    uint16_t press_x10;
    uint32_t rain_tips;
} datalogger_record_t;

// Inicializa el almacenamiento y recupera el estado del buffer.
void datalogger_init(void);

// Convierte las medidas, guarda el registro y devuelve sus valores compactos
// para que puedan reutilizarse en el predictor sin mantener otra copia.
void datalogger_write(uint32_t uptime_s,
                      float wind_kmh,
                      float temp_c,
                      float hum_rh,
                      float press_hpa,
                      uint32_t rain_tips,
                      datalogger_record_t *compact_record);

// Vuelca por UART todas las lecturas, de la mas antigua a la mas nueva.
void datalogger_dump(void);

// Numero total de lecturas guardadas desde el inicio del buffer.
uint32_t datalogger_count(void);

#endif
