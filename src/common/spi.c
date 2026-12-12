#include <avr/io.h>
#include "spi.h"

// Un byte a 500 kHz tarda 16 us; el limite es muy holgado y solo evita que
// una condicion de fallo deje el bucle principal esperando para siempre.
#define SPI_TRANSFER_TIMEOUT 4000U

// ======================================================
// SPI maestro. Los pines PB3/PB4/PB5 son tambien los del ISP:
// al programar, el SX127x debe tener CS en alto (pull-up externo
// recomendado) para no cargar el bus.
// SPI modo 0, MSB primero. Con F_CPU=8 MHz y SPR0=1: SCK=F_CPU/16=500 kHz.
// ======================================================

void spi_init(void)
{
    // PB2/SS debe ser salida para que el ATmega328P no abandone el modo maestro.
    DDRB |= (1 << DDB2);
    PORTB |= (1 << PORTB2);
    DDRB |= (1 << DDB3) | (1 << DDB5);  // MOSI y SCK como salida
    DDRB &= ~(1 << DDB4);               // MISO como entrada

    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
    SPSR &= (uint8_t)~(1 << SPI2X);     // SCK = F_CPU/16 = 500 kHz a 8 MHz.
}

uint8_t spi_transfer(uint8_t data)
{
    uint16_t guard;

    // Si SS (PB2, compartido con el DS18B20) bajo mientras el SPI estaba
    // en maestro, el hardware limpio MSTR. Rearma el maestro y descarta el
    // posible SPIF de la condicion de fallo antes de transmitir.
    if(!(SPCR & (1 << MSTR)))
    {
        DDRB |= (1 << DDB2);
        PORTB |= (1 << PORTB2);
        SPCR |= (1 << MSTR) | (1 << SPE);
        (void)SPSR;
        (void)SPDR;
    }

    SPDR = data;

    for(guard = 0; guard < SPI_TRANSFER_TIMEOUT; guard++)
    {
        if(SPSR & (1 << SPIF))
            return SPDR;
    }

    // No llego SPIF: evita colgar el firmware y deja el maestro listo para
    // el siguiente acceso. El byte se descarta.
    DDRB |= (1 << DDB2);
    PORTB |= (1 << PORTB2);
    SPCR |= (1 << MSTR) | (1 << SPE);
    (void)SPSR;
    (void)SPDR;

    return 0xFF;
}
