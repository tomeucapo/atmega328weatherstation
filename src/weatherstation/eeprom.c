#include <stdlib.h>
#include <avr/pgmspace.h>
#include "twi.h"
#include "uart.h"
#include "eeprom.h"

// ======================================================
// EEPROM I2C 24LC64 (64 kbit / 8 KB)
//
// El control byte es 1010 A2 A1 A0 R/W: con A2=VCC, A1=A0=GND
// responde en 0x54 (0x50 + bit A2 = 4). La direccion de palabra
// es de 2 bytes (A12..A0, los bits altos no importan) y la pagina
// de escritura es de 32 B.
//
// Mapa:
//   pagina 0 (64 B)  cabecera, 8 copias de 8 B (wear-leveling)
//   offset 64..      registros en buffer circular
//
// Registro v2 (24 B):
//   [0..3]  uptime en segundos        (uint32 LE)
//   [4..5]  velocidad * 10 (km/h)     (uint16 LE)
//   [6..7]  temperatura * 10 (C)      (int16  LE)
//   [8..11] contador de lluvia        (uint32 LE)
//   [12..13] humedad * 10 (%RH)       (uint16 LE)
//   [14..17] presion * 10 (hPa)       (uint32 LE)
//   [18..23] reservado
// ======================================================

#define EEPROM_BASE_ADDR 0x54  // A2=1, A1=0, A0=0 (1010 A2 A1 A0)
#define EEPROM_SIZE      8192UL

#define EEPROM_HDR_PAGE  64
#define EEPROM_HDR_SLOTS 8
#define EEPROM_HDR_MAGIC 0x5A16

#define EEPROM_REC_SIZE  24
#define EEPROM_REC_MAX   ((EEPROM_SIZE - EEPROM_HDR_PAGE) / EEPROM_REC_SIZE)

// Diagnostico por UART durante la inicializacion. Ponlo a 0 cuando
// ya no lo necesites.
#define EEPROM_DEBUG 1

static uint8_t  eeprom_present = 0;
static uint8_t  eeprom_wr_fail = 0;
static uint8_t  hdr_slot = 0;
static uint32_t rec_count = 0;
static uint8_t  eeprom_slave_addr = EEPROM_BASE_ADDR;

static uint8_t eeprom_slave(uint16_t addr)
{
    (void)addr;
    return eeprom_slave_addr;
}

// El chip no responde durante los hasta 5 ms de programacion;
// se sondea el ACK hasta que vuelve a estar listo.
static void eeprom_wait_ready(uint8_t slave_w)
{
    // La escritura interna tarda como maximo unos 5 ms. Limita el
    // sondeo para que una EEPROM ausente no congele las demas tareas.
    uint8_t guard;

    for(guard = 0; guard < 100; guard++)
    {
        if(twi_start())
            return;

        if(twi_write_byte(slave_w) == 0)
        {
            twi_stop();
            return;
        }

        twi_stop();
    }
}

static void eeprom_write(uint16_t addr, const uint8_t *buf, uint8_t len)
{
    uint8_t slave = eeprom_slave(addr);

    // No atravesar una pagina de 32 bytes en una sola escritura.
    while(len)
    {
        uint8_t page_remaining = (uint8_t)(32 - (addr & 0x1F));
        uint8_t chunk = len < page_remaining ? len : page_remaining;

        twi_start();
        twi_write_byte((uint8_t)((slave << 1) | 0));
        twi_write_byte((uint8_t)((addr >> 8) & 0x7F));
        twi_write_byte((uint8_t)(addr & 0xFF));

        for(uint8_t i = 0; i < chunk; i++)
            twi_write_byte(buf[i]);

        twi_stop();
        eeprom_wait_ready((uint8_t)((slave << 1) | 0));

        addr = (uint16_t)(addr + chunk);
        buf += chunk;
        len = (uint8_t)(len - chunk);
        slave = eeprom_slave(addr);
    }
}

static void eeprom_read(uint16_t addr, uint8_t *buf, uint16_t len)
{
    while(len)
    {
        uint8_t slave = eeprom_slave(addr);
        uint16_t chunk = len;

        twi_start();
        twi_write_byte((uint8_t)((slave << 1) | 0));
        twi_write_byte((uint8_t)((addr >> 8) & 0x7F));
        twi_write_byte((uint8_t)(addr & 0xFF));

        twi_restart();
        twi_write_byte((uint8_t)((slave << 1) | 1));

        while(chunk--)
        {
            if(chunk)
                twi_read_ack(buf);
            else
                twi_read_nack(buf);

            buf++;
            len--;
            addr++;
        }

        twi_stop();
    }
}

// Relee lo escrito y lo compara: detecta chips sin escribir en
// el array (por ejemplo WP activo) donde el ACK si responde.
static uint8_t eeprom_verify(uint16_t addr, const uint8_t *buf, uint8_t len)
{
    if(len > EEPROM_REC_SIZE) len = EEPROM_REC_SIZE;
    while(len--)
    {
        uint8_t value;
        eeprom_read(addr++, &value, 1);
        if(value != *buf++)
            return 1;
    }
    return 0;
}

static uint8_t eeprom_ack(uint8_t addr)
{
    uint8_t nack;

    twi_start();
    nack = twi_write_byte((uint8_t)(addr << 1));
    twi_stop();

    return (uint8_t)(nack == 0);
}

static void eeprom_write_hdr(uint8_t slot, uint32_t count)
{
    uint8_t buf[8];

    buf[0] = (uint8_t)(EEPROM_HDR_MAGIC);
    buf[1] = (uint8_t)(EEPROM_HDR_MAGIC >> 8);
    buf[2] = 0;
    buf[3] = 0;
    buf[4] = (uint8_t)(count);
    buf[5] = (uint8_t)(count >> 8);
    buf[6] = (uint8_t)(count >> 16);
    buf[7] = (uint8_t)(count >> 24);

    eeprom_write((uint16_t)(slot * 8), buf, 8);
}

#if EEPROM_DEBUG
static void eeprom_tx_hex(const uint8_t *b, uint8_t n)
{
    static const char hex[] PROGMEM = "0123456789ABCDEF";

    for(uint8_t i = 0; i < n; i++)
    {
        uart_tx_char(pgm_read_byte(&hex[b[i] >> 4]));
        uart_tx_char(pgm_read_byte(&hex[b[i] & 0x0F]));
        uart_tx_char(' ');
    }

    uart_tx_string_P(PSTR("\r\n"));
}
#endif

void eeprom_init(void)
{
    uint8_t buf[8];
    uint8_t found = 0;

    eeprom_slave_addr = EEPROM_BASE_ADDR;
    eeprom_present = eeprom_ack(eeprom_slave_addr);
    // Si no responde en la direccion esperada, prueba las 8
    // combinaciones de A2..A0 (0x50-0x57) por si cambia el cableado.
    if(!eeprom_present)
    {
        for(uint8_t a = 0x50; a <= 0x57; a++)
        {
            if(eeprom_ack(a))
            {
                eeprom_slave_addr = a;
                eeprom_present = 1;
                break;
            }
        }
    }

    if(!eeprom_present)
        return;

#if EEPROM_DEBUG
    uart_tx_string_P(PSTR("EEPROM addr=0x"));
    {
        static const char hex[] PROGMEM = "0123456789ABCDEF";
        uart_tx_char(pgm_read_byte(&hex[eeprom_slave_addr >> 4]));
        uart_tx_char(pgm_read_byte(&hex[eeprom_slave_addr & 0x0F]));
    }
    uart_tx_string_P(PSTR("\r\n"));
#endif

    for(uint8_t i = 0; i < EEPROM_HDR_SLOTS; i++)
    {
        uint16_t magic;
        uint32_t count;

        eeprom_read((uint16_t)(i * 8), buf, 8);

        magic = (uint16_t)(buf[0] | (buf[1] << 8));

        if(magic != EEPROM_HDR_MAGIC)
            continue;

        count = (uint32_t)buf[4]
              | ((uint32_t)buf[5] << 8)
              | ((uint32_t)buf[6] << 16)
              | ((uint32_t)buf[7] << 24);

        // Se queda con la copia mas reciente.
        if(!found || (int32_t)(count - rec_count) > 0)
        {
            rec_count = count;
            hdr_slot = i;
            found = 1;
        }
    }

    if(!found)
    {
        uint8_t check[8];

        hdr_slot = 0;
        rec_count = 0;
        eeprom_write_hdr(0, 0);

        // El chip ACKa aunque no acepte la escritura (WP); se
        // comprueba releyendo la cabecera recien grabada.
        eeprom_read(0, check, 8);
        if((uint16_t)(check[0] | (check[1] << 8)) != EEPROM_HDR_MAGIC)
        {
            eeprom_wr_fail = 1;

#if EEPROM_DEBUG
            uart_tx_string_P(PSTR("EEPROM hdr read: "));
            eeprom_tx_hex(check, 8);
#endif
        }
    }
}

void eeprom_write_record(const uint8_t *record)
{
    uint16_t slot;
    uint16_t addr;

    if(!eeprom_present || record == 0)
        return;

    slot = (uint16_t)(rec_count % EEPROM_REC_MAX);
    addr = (uint16_t)(EEPROM_HDR_PAGE + (uint32_t)slot * EEPROM_REC_SIZE);

    eeprom_write(addr, record, EEPROM_REC_SIZE);

    if(eeprom_verify(addr, record, EEPROM_REC_SIZE))
    {
        eeprom_wr_fail = 1;
        return;
    }

    rec_count++;
    hdr_slot = (uint8_t)((hdr_slot + 1) % EEPROM_HDR_SLOTS);
    eeprom_write_hdr(hdr_slot, rec_count);
}

uint8_t eeprom_read_record(uint32_t index, uint8_t *record)
{
    uint32_t total;
    uint32_t slot;
    uint16_t addr;

    if(!eeprom_present || record == 0)
        return 0;

    total = rec_count;
    if(total > EEPROM_REC_MAX)
        total = EEPROM_REC_MAX;
    if(index >= total)
        return 0;

    slot = (eeprom_oldest_index() + index) % EEPROM_REC_MAX;
    addr = (uint16_t)(EEPROM_HDR_PAGE + slot * EEPROM_REC_SIZE);
    eeprom_read(addr, record, EEPROM_REC_SIZE);
    return 1;
}

uint32_t eeprom_oldest_index(void)
{
    return (rec_count > EEPROM_REC_MAX) ? (rec_count % EEPROM_REC_MAX) : 0;
}

uint32_t eeprom_count(void)
{
    return rec_count;
}

uint16_t eeprom_record_capacity(void)
{
    return EEPROM_REC_MAX;
}

uint8_t eeprom_is_present(void)
{
    return eeprom_present;
}

uint8_t eeprom_write_failed(void)
{
    return eeprom_wr_fail;
}
