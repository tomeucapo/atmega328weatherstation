#ifndef SX127X_H
#define SX127X_H

#include <stdint.h>

// ======================================================
// SX1276/77/78/79 (RFM95W / Ra-02) en modo LoRa punto a punto.
// SPI: PB3=MOSI, PB4=MISO, PB5=SCK. CS y RESET se definen aqui.
// El modulo debe alimentarse a 3.3 V (el ATmega de 5 V necesita
// level shifting en las lineas SPI o un modulo con regulador).
// ======================================================

#ifndef SX127X_FREQ_HZ
#define SX127X_FREQ_HZ 868000000UL   // RFM95W UE (Ra-02: 433000000UL)
#endif

#define SX127X_MAX_PAYLOAD 64

// Devuelve 1 si el chip responde (RegVersion valido) y queda en RX.
uint8_t sx127x_init(void);

// Ultimo valor leido del registro RegVersion (0x42) durante la inicializacion.
uint8_t sx127x_get_version(void);

// Fuerza una nueva lectura del registro RegVersion (0x42).
uint8_t sx127x_probe_version(void);

// Lee un registro SX127x por SPI (solo para diagnostico).
uint8_t sx127x_read_register(uint8_t reg);

// Deja el radio en recepcion continua.
void sx127x_set_rx(void);

// Habilita o inhibe las transmisiones RF; no afecta a la recepcion.
void sx127x_set_rf_enabled(uint8_t enabled);

// Duerme el radio (bajo consumo entre transmisiones del nodo).
void sx127x_sleep(void);

// Transmite un paquete (max. SX127X_MAX_PAYLOAD) y vuelve a RX.
// Devuelve 1 si se completo el TxDone.
uint8_t sx127x_send(const uint8_t *data, uint8_t len);
uint8_t sx127x_get_send_error(void);
uint8_t sx127x_debug_spi_probe(uint8_t *spcr, uint8_t *spsr,
                               uint8_t *ddrb, uint8_t *portb,
                               uint8_t *version);
void sx127x_debug_spi_clock_test(void);


// Saca un paquete si ya llego. Devuelve 1 y actualiza *len.
uint8_t sx127x_poll_rx(uint8_t *buf, uint8_t *len);

#endif
