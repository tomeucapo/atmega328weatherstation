cmake_minimum_required(VERSION 3.16)

# Nodo remoto LoRa: ATmega328P a 3.3 V / 8 MHz.
set(MCU atmega328p)
set(F_CPU 8000000UL)
set(LORA_NODE_ID 1 CACHE STRING "ID base de este nodo LoRa (1..8, sumado al DIP switch PD5..PD7)")
option(LORA_DEBUG_UART "Enviar diagnostico por UART en PD1/TXD" OFF)

if(LORA_NODE_ID LESS 1 OR LORA_NODE_ID GREATER 8)
    message(FATAL_ERROR "LORA_NODE_ID debe estar entre 1 y 8")
endif()

# ==============================
# Toolchain AVR (antes de project())
# ==============================

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR avr)

set(CMAKE_C_COMPILER avr-gcc)
set(CMAKE_ASM_COMPILER avr-gcc)
set(CMAKE_OBJCOPY avr-objcopy)
set(CMAKE_SIZE avr-size)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

project(lora_remote C ASM)

set(TARGET firmware_remote)
set(COMMON ../common)

add_compile_options(
    -mmcu=${MCU}
    -DF_CPU=${F_CPU}
    -DLORA_NODE_ID=${LORA_NODE_ID}
    -Os
    -Wall
    -ffunction-sections
    -fdata-sections
    -std=gnu11
)

if(LORA_DEBUG_UART)
    add_compile_options(-DLORA_DEBUG_UART=1)
else()
    add_compile_options(-DLORA_DEBUG_UART=0)
endif()

add_link_options(
    -mmcu=${MCU}
    -Wl,--gc-sections
)

add_executable(${TARGET}.elf
    main.c
    ${COMMON}/bme280.c
    ${COMMON}/twi.c
    ${COMMON}/spi.c
    ${COMMON}/sx127x.c
    ${COMMON}/lora_proto.c
)

target_include_directories(${TARGET}.elf PRIVATE ${COMMON} ${CMAKE_CURRENT_SOURCE_DIR})

add_custom_command(
    TARGET ${TARGET}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY}
        -O ihex
        -R .eeprom
        ${TARGET}.elf
        ${TARGET}.hex
)

add_custom_command(
    TARGET ${TARGET}.elf POST_BUILD
    COMMAND ${CMAKE_SIZE} --format=avr --mcu=${MCU} ${TARGET}.elf
)

add_custom_target(flash
    COMMAND avrdude
        -p ${MCU}
        -c dragon_isp
        -P usb
        -U flash:w:${TARGET}.hex:i
    DEPENDS ${TARGET}.elf
)
