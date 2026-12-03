#include "lora.h"

#include <avr/pgmspace.h>
#include <stdlib.h>
#include <stdlib.h>

#include "sx127x.h"
#include "lora_proto.h"
#include "scheduler.h"
#include "uart.h"

#define LORA_TIMEOUT_MS 180000UL

uint8_t lora_present = 0;
uint16_t lora_bad = 0;
static lora_remote_data_t ext_nodes[LORA_NODE_COUNT];

static void lora_print_status(const char *label, uint8_t status)
{
    uart_tx_string_P(label);
    uart_tx_string_P(status ? PSTR("OK\r\n") : PSTR("FAIL\r\n"));
}

void lora_probe(void)
{
    uint8_t version = sx127x_probe_version();

    lora_present = (version == 0x12);
    uart_tx_string_P(PSTR("LORA_PROBE_VERSION=0x"));
    uart_tx_hex(version);
    uart_tx_string_P(lora_present ? PSTR(" STATUS=OK\r\n") :
                                   PSTR(" STATUS=FAIL\r\n"));
}

void lora_show_config(void)
{
    char frequency[12];

    ultoa(SX127X_FREQ_HZ, frequency, 10);
    uart_tx_string_P(PSTR("SX127X_FREQ_HZ="));
    uart_tx_string(frequency);
    uart_tx_string_P(PSTR("\r\nSPI=MODE0,MSB,F_CPU/16\r\n"));
    uart_tx_string_P(PSTR("PINS: CS=PD5 RESET=PD4 DIO0=PD3 MOSI=PB3 MISO=PB4 SCK=PB5\r\n"));
    uart_tx_string_P(PSTR("REG_OP_MODE=0x"));
    uart_tx_hex(sx127x_read_register(0x01));
    uart_tx_string_P(PSTR("\r\nREG_MODEM_CONFIG1=0x"));
    uart_tx_hex(sx127x_read_register(0x1D));
    uart_tx_string_P(PSTR("\r\nREG_MODEM_CONFIG2=0x"));
    uart_tx_hex(sx127x_read_register(0x1E));
    uart_tx_string_P(PSTR("\r\nREG_MODEM_CONFIG3=0x"));
    uart_tx_hex(sx127x_read_register(0x26));
    uart_tx_string_P(PSTR("\r\nREG_SYNC_WORD=0x"));
    uart_tx_hex(sx127x_read_register(0x39));
    uart_tx_string_P(PSTR("\r\nREG_IRQ_FLAGS=0x"));
    uart_tx_hex(sx127x_read_register(0x12));
    uart_tx_string_P(PSTR("\r\n"));
}

void lora_init(void)
{
    uint8_t version;

    lora_present = sx127x_init();
    version = sx127x_get_version();

    lora_print_status(PSTR("LORA_INIT_STATUS="), lora_present);
    uart_tx_string_P(PSTR("SX127X_VERSION=0x"));
    uart_tx_hex(version);
    uart_tx_string_P(PSTR("\r\n"));
}

const lora_remote_data_t *lora_get_node(uint8_t index)
{
    if(index >= LORA_NODE_COUNT)
        return 0;
    return &ext_nodes[index];
}

// Procesa una trama recibida, actualiza el estado del nodo y expira
// los enlaces que superan el tiempo maximo sin recibir datos.
void lora_task(void)
{
    uint8_t buf[LORA_WEATHER_SIZE];
    uint8_t len = sizeof(buf);
    uint32_t now;

    if(!lora_present)
        return;

    if(sx127x_poll_rx(buf, &len))
    {
        lora_weather_t w;

        if(lora_parse_weather(buf, len, &w))
        {
            if(w.node_id >= 1 && w.node_id <= LORA_NODE_COUNT)
            {
                lora_remote_data_t *node = &ext_nodes[w.node_id - 1];
                node->temp = w.temp_x10 / 10.0f;
                node->hum = w.hum_x10 / 10.0f;
                node->press = w.press_hpa;
                node->last = sched_get_tick();
                node->ok = 1;
                node->seq = w.seq;
                node->battery_mv = (w.version == LORA_VERSION) ?
                                   w.battery_mv : 0;
            }
            else
                lora_bad++;
        }
        else
            lora_bad++;
    }

    now = sched_get_tick();
    for(uint8_t i = 0; i < LORA_NODE_COUNT; i++)
    {
        if(ext_nodes[i].ok &&
           (now - ext_nodes[i].last) > LORA_TIMEOUT_MS)
            ext_nodes[i].ok = 0;
    }
}

void lora_print_ext_status(uint8_t index, uint8_t numbered)
{
    const lora_remote_data_t *node = lora_get_node(index);
    char buffer[16];
    char suffix = (char)('1' + index);

    if(!lora_present)
    {
        uart_tx_string_P(PSTR("LORA_NOT_FOUND\r\n"));
        return;
    }

    uart_tx_string_P(PSTR("EXT"));
    if(numbered)
        uart_tx_char(suffix);
    if(!node || !node->ok)
    {
        uart_tx_string_P(PSTR("_LINK=NO\r\n"));
        return;
    }

    uart_tx_string_P(PSTR("_LINK=OK\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_AGE="));
    ultoa((sched_get_tick() - node->last) / 1000, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" s\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_TEMP="));
    dtostrf(node->temp, 6, 2, buffer);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" C\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_HUM="));
    dtostrf(node->hum, 5, 1, buffer);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" %RH\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_PRESS="));
    dtostrf(node->press, 7, 2, buffer);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" hPa\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_BATTERY="));
    if(node->battery_mv)
    {
        buffer[0] = (node->battery_mv / 1000) + '0';
        buffer[1] = '.';
        buffer[2] = ((node->battery_mv % 1000) / 100) + '0';
        buffer[3] = ((node->battery_mv % 100) / 10) + '0';
        buffer[4] = '\0';
        uart_tx_string(buffer);
        uart_tx_string_P(PSTR(" V\r\nEXT"));
    }
    else
        uart_tx_string_P(PSTR("NO_DATA\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_SEQ="));
    ultoa(node->seq, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR("\r\nEXT_BAD="));
    ultoa(lora_bad, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR("\r\n"));
}
