#include "datalogger.h"
#include "eeprom.h"
#include "uart.h"
#include <avr/pgmspace.h>

#define DATALOGGER_RECORD_SIZE 18

static int16_t scale_temp(float temp_c)
{
    if(temp_c >= 0.0f)
        return (int16_t)(temp_c * 10.0f + 0.5f);

    return (int16_t)(temp_c * 10.0f - 0.5f);
}

static void datalogger_record_set(datalogger_record_t *record,
                                  uint32_t uptime_s,
                                  float wind_kmh,
                                  float temp_c,
                                  float hum_rh,
                                  float press_hpa,
                                  uint32_t rain_tips)
{
    record->uptime_s = uptime_s;
    if(wind_kmh < 0.0f)
        record->wind_x10 = 0;
    else
        record->wind_x10 = (uint16_t)(wind_kmh * 10.0f + 0.5f);

    record->temp_x10 = scale_temp(temp_c);
    if(hum_rh < 0.0f)
        record->hum_x10 = 0;
    else if(hum_rh > 100.0f)
        record->hum_x10 = 1000;
    else
        record->hum_x10 = (uint16_t)(hum_rh * 10.0f + 0.5f);

    if(press_hpa < 800.0f)
        record->press_x10 = 8000;
    else if(press_hpa > 1200.0f)
        record->press_x10 = 12000;
    else
        record->press_x10 = (uint32_t)(press_hpa * 10.0f + 0.5f);

    record->rain_tips = rain_tips;
}

static void serialize_record(const datalogger_record_t *record,
                             uint8_t bytes[DATALOGGER_RECORD_SIZE])
{
    for(uint8_t i = 0; i < DATALOGGER_RECORD_SIZE; i++)
        bytes[i] = 0;

    bytes[0] = (uint8_t)record->uptime_s;
    bytes[1] = (uint8_t)(record->uptime_s >> 8);
    bytes[2] = (uint8_t)(record->uptime_s >> 16);
    bytes[3] = (uint8_t)(record->uptime_s >> 24);
    bytes[4] = (uint8_t)record->wind_x10;
    bytes[5] = (uint8_t)(record->wind_x10 >> 8);
    bytes[6] = (uint8_t)record->temp_x10;
    bytes[7] = (uint8_t)(record->temp_x10 >> 8);
    bytes[8] = (uint8_t)record->rain_tips;
    bytes[9] = (uint8_t)(record->rain_tips >> 8);
    bytes[10] = (uint8_t)(record->rain_tips >> 16);
    bytes[11] = (uint8_t)(record->rain_tips >> 24);
    bytes[12] = (uint8_t)record->hum_x10;
    bytes[13] = (uint8_t)(record->hum_x10 >> 8);
    bytes[14] = (uint8_t)record->press_x10;
    bytes[15] = (uint8_t)(record->press_x10 >> 8);
    bytes[16] = (uint8_t)(record->press_x10 >> 16);
    bytes[17] = (uint8_t)(record->press_x10 >> 24);
}

static void deserialize_record(const uint8_t bytes[DATALOGGER_RECORD_SIZE],
                              datalogger_record_t *record)
{
    record->uptime_s = (uint32_t)bytes[0]
                     | ((uint32_t)bytes[1] << 8)
                     | ((uint32_t)bytes[2] << 16)
                     | ((uint32_t)bytes[3] << 24);
    record->wind_x10 = (uint16_t)(bytes[4] | ((uint16_t)bytes[5] << 8));
    record->temp_x10 = (int16_t)(bytes[6] | ((uint16_t)bytes[7] << 8));
    record->rain_tips = (uint32_t)bytes[8]
                      | ((uint32_t)bytes[9] << 8)
                      | ((uint32_t)bytes[10] << 16)
                      | ((uint32_t)bytes[11] << 24);
    record->hum_x10 = (uint16_t)(bytes[12] | ((uint16_t)bytes[13] << 8));
    record->press_x10 = (uint32_t)bytes[14]
                      | ((uint32_t)bytes[15] << 8)
                      | ((uint32_t)bytes[16] << 16)
                      | ((uint32_t)bytes[17] << 24);
}

void datalogger_init(void)
{
    eeprom_init();
}

void datalogger_write(uint32_t uptime_s,
                      float wind_kmh,
                      float temp_c,
                      float hum_rh,
                      float press_hpa,
                      uint32_t rain_tips,
                      datalogger_record_t *compact_record)
{
    uint8_t bytes[DATALOGGER_RECORD_SIZE];
    datalogger_record_t record;

    datalogger_record_set(&record, uptime_s, wind_kmh, temp_c,
                          hum_rh, press_hpa, rain_tips);
    serialize_record(&record, bytes);
    eeprom_write_record(bytes);

    if(compact_record)
        *compact_record = record;
}

void datalogger_dump(void)
{
    uint8_t bytes[DATALOGGER_RECORD_SIZE];
    uint32_t total;

    if(!eeprom_is_present())
    {
        uart_tx_string_P(PSTR("EEPROM ABSENT\r\n"));
        return;
    }

    if(eeprom_write_failed())
        uart_tx_string_P(PSTR("EEPROM NO_ESCRITURA (revisar WP/GND)\r\n"));

    total = datalogger_count();
    if(total > eeprom_record_capacity())
        total = eeprom_record_capacity();

    uart_tx_string_P(PSTR("LOG_COUNT="));
    uart_tx_uint32(datalogger_count());
    uart_tx_string_P(PSTR("\r\n"));

    for(uint32_t i = 0; i < total; i++)
    {
        if(!eeprom_read_record(i, bytes))
            continue;

        {
            datalogger_record_t record;
            deserialize_record(bytes, &record);

            uart_tx_string_P(PSTR("LOG "));
            uart_tx_time(record.uptime_s);
            uart_tx_char(' ');
            uart_tx_decimal((int16_t)record.wind_x10);
            uart_tx_char(' ');
            uart_tx_decimal(record.temp_x10);
            uart_tx_char(' ');
            uart_tx_uint32(record.rain_tips);
            uart_tx_char(' ');
            uart_tx_decimal((int16_t)record.hum_x10);
            uart_tx_char(' ');
            uart_tx_decimal((int16_t)(record.press_x10 / 10));
            uart_tx_string_P(PSTR("\r\n"));
        }
    }

    uart_tx_string_P(PSTR("LOG_END\r\n"));
}

uint32_t datalogger_count(void)
{
    return eeprom_count();
}
