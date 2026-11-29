#include <avr/io.h>
#include "spi.h"

#define SPI_TRANSFER_TIMEOUT 60000U

static uint8_t spi_failed;

// ======================================================
// SPI maestro. Los pines PB3/PB4/PB5 son tambien los del ISP:
// al programar, el SX127x debe tener CS en alto (pull-up externo
// recomendado) para no cargar el bus.
// SPI modo 0, MSB primero. Con F_CPU=8 MHz y SPR0=1: SCK=F_CPU/16=500 kHz.
// ======================================================

void spi_init(void)
{
    DDRB |= (1 << DDB3) | (1 << DDB5);  // MOSI y SCK como salida
    DDRB &= ~(1 << DDB4);               // MISO como entrada

    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
    // Escribir cero en SPI2X (SPI2X es el bit 0); no borrar flags reservados.
    SPSR &= (uint8_t)~(1 << SPI2X);
}

uint8_t spi_transfer(uint8_t data)
{
    uint16_t timeout = SPI_TRANSFER_TIMEOUT;

    spi_failed = 0;
    SPDR = data;

    while(!(SPSR & (1 << SPIF)) && timeout)
        timeout--;

    if(!timeout)
    {
        spi_failed = 1;
        return 0xFF;
    }

    return SPDR;
}

uint8_t spi_transfer_failed(void)
{
    return spi_failed;
}
