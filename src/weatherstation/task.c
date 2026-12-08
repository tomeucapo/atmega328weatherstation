#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include "task.h"

#include <avr/interrupt.h>

#include "datalogger.h"
#include "display.h"
#include "ds18b20.h"
#include "lora.h"
#include "mcp23017.h"
#include "bme280.h"
#include "prediction.h"
#include "scheduler.h"
#include "uart.h"
#include "serial_commands.h"

#define RAIN_MM_PER_TIP 0.3f
#define TEMP_SAMPLE_MS 15000UL
#define BTN_MCP_PORT MCP23017_PORTA
#define BTN_MCP_PIN 7

extern volatile uint32_t rain_count;
extern float rain_rate_mm_h;
extern float velocidad;
extern float current_temp;
extern float bme_temp;
extern float bme_hum;
extern float bme_press;
extern uint8_t bme_present;
extern uint8_t bme_data_valid;
extern volatile uint8_t mcp_led_state;
extern uint8_t mcp_present;

extern void calculate_anemo_velocity(void);

static uint32_t rain_rate_last_tick = 0;
static uint32_t rain_rate_last_count = 0;
static uint8_t rain_rate_initialized = 0;

static uint32_t rain_rate_get_count(void)
{
    uint32_t count;
    uint8_t saved_sreg = SREG;
    cli();
    count = rain_count;
    SREG = saved_sreg;
    return count;
}

static void update_rain_rate(void)
{
    uint32_t count = rain_rate_get_count();
    uint32_t now = sched_get_tick();
    uint32_t elapsed_ms;

    if(!rain_rate_initialized)
    {
        rain_rate_last_count = count;
        rain_rate_last_tick = now;
        rain_rate_initialized = 1;
        return;
    }

    elapsed_ms = now - rain_rate_last_tick;
    if(elapsed_ms >= 1000)
    {
        uint32_t tips = count - rain_rate_last_count;
        rain_rate_mm_h = tips ?
            tips * RAIN_MM_PER_TIP * 3600000.0f / elapsed_ms : 0.0f;
        rain_rate_last_count = count;
        rain_rate_last_tick = now;
    }
}

static int8_t preferred_ext_node(void)
{
    if(lora_get_node(0)->ok)
        return 0;
    if(lora_get_node(1)->ok)
        return 1;
    return -1;
}

// Actualiza la velocidad del viento a partir del periodo medido por ICP1.
static void task_anemo(void)
{
    calculate_anemo_velocity();
}

// Recalcula la intensidad de lluvia desde el contador de pulsos.
static void task_rain_rate(void)
{
    update_rain_rate();
}

// Lee los sensores cuando la UART esta libre y guarda muestras para la grafica.
static void task_sensors(void)
{
    static uint32_t last_sample = 0;
    static uint8_t conv_started = 0;
    uint32_t now;
    bme280_data_t bd;

    if(!uart_rx_available())
    {
        if(conv_started)
            current_temp = ds18b20_read_temp();
        conv_started = ds18b20_start_conversion();
        if(!conv_started)
            current_temp = DS18B20_ERROR_TEMP;

        if(bme_present)
        {
            if(bme280_read(&bd) == 0)
            {
                bme_temp = bd.temperature;
                bme_hum = bd.humidity;
                bme_press = bd.pressure;
                bme_data_valid = 1;
            }
            else
                bme_data_valid = 0;
        }
    }

    now = sched_get_tick();
    if((now - last_sample) >= TEMP_SAMPLE_MS)
    {
        float sample = current_temp;
        int8_t remote = preferred_ext_node();

        last_sample = now;
        if(sample == DS18B20_ERROR_TEMP && remote >= 0)
            sample = lora_get_node((uint8_t)remote)->temp_x10 / 10.0f;
        if(sample == DS18B20_ERROR_TEMP && bme_present && bme_data_valid)
            sample = bme_temp;
        display_add_temp_sample(sample);
    }
}

// Escribe una lectura periodica en EEPROM y la agrega al predictor.
// - Presion: prioriza el BME280 local (resolucion 0.1 hPa y sin saltos por
//   desnivel o cortes de enlace respecto al nodo de la finca); fallback al remoto.
// - Humedad: prioriza el nodo remoto (unico sensor de humedad exterior en la
//   finca); fallback al BME280 local interior.
// - Temperatura: prioriza exterior (promedio DS18B20 + nodo remoto si ambos
//   estan disponibles, o el que este activo); fallback al BME280 interior.
static void task_log(void)
{
    uint32_t rain;
    float tlog = DS18B20_ERROR_TEMP;
    float hlog = 0.0f;
    float plog = 0.0f;
    int8_t remote = preferred_ext_node();
    const lora_remote_data_t *node = (remote >= 0) ?
                                     lora_get_node((uint8_t)remote) : 0;
    uint8_t local_bme_ok = (bme_present && bme_data_valid);
    datalogger_record_t record;

    // 1. Temperatura exterior: DS18B20 base + nodo remoto finca
    if(current_temp != DS18B20_ERROR_TEMP && node)
        tlog = (current_temp + (node->temp_x10 / 10.0f)) * 0.5f;
    else if(current_temp != DS18B20_ERROR_TEMP)
        tlog = current_temp;
    else if(node)
        tlog = node->temp_x10 / 10.0f;
    else if(local_bme_ok)
        tlog = bme_temp;

    // 2. Humedad exterior: prioriza el nodo remoto de la finca
    if(node)
        hlog = node->hum_x10 / 10.0f;
    else if(local_bme_ok)
        hlog = bme_hum;

    // 3. Presion barometrica: prioriza el BME280 local (0.1 hPa, continuo)
    if(local_bme_ok)
        plog = bme_press;
    else if(node)
        plog = node->press_hpa;

    cli();
    rain = rain_count;
    sei();

    datalogger_write(sched_get_tick() / 1000, velocidad, tlog, hlog, plog,
                     rain, &record);
    pred_add_sample(record.temp_x10,
                    record.hum_x10,
                    record.press_x10,
                    (int16_t)record.wind_x10);
}

// Lee el boton con antirrebote y cambia el modo de pantalla al pulsarlo.
static void task_button(void)
{
    static uint8_t stable = 1;
    static uint8_t counter = 0;
    uint8_t raw;

    if(!mcp_present)
        return;

    raw = mcp23017_read_pin(BTN_MCP_PORT, BTN_MCP_PIN);
    if(raw == stable)
    {
        counter = 0;
        return;
    }

    if(++counter >= 3)
    {
        stable = raw;
        counter = 0;
        if(stable == 0)
        {
            display_next_view_mode();
            display_update_if_idle();
        }
    }
}

// Replica en el LED MCP el estado periodico del LED local.
static void task_mcp_led(void)
{
    static uint8_t last_state = 0;

    if(!mcp_present || mcp_led_state == last_state)
        return;

    last_state = mcp_led_state;
    mcp23017_write_pin(MCP23017_PORTB, 0, last_state);
}

static const sched_task_t task_list[] PROGMEM = {
    { task_anemo,           50,     0 },
    { task_rain_rate,      250,     0 },
    { task_button,          50,     0 },
    { task_mcp_led,        100,     0 },
    { task_serial,           5,     0 },
    { lora_task,           100,     0 },
    { display_update_if_idle, 1000, 0 },
    { task_sensors,       2000,   100 },
    { task_log,          60000,  3000 }
};

#define TASK_COUNT (uint8_t)(sizeof(task_list) / sizeof(task_list[0]))

static uint32_t task_next_run[TASK_COUNT];

void task_init(void)
{
    sched_init(task_list, task_next_run, TASK_COUNT);
}

void sched_manage(void)
{
    sched_manage_tasks(task_list, task_next_run, TASK_COUNT);
}
