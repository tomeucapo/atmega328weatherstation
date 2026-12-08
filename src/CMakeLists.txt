cmake_minimum_required(VERSION 3.16)

# MCU y frecuencia
set(MCU atmega328p)
set(F_CPU 8000000UL)

# ==============================
# Toolchain AVR (debe ir antes de project())
# ==============================

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR avr)

set(CMAKE_C_COMPILER avr-gcc)
set(CMAKE_ASM_COMPILER avr-gcc)
set(CMAKE_OBJCOPY avr-objcopy)
set(CMAKE_SIZE avr-size)

# Evita intentar enlazar programas de prueba durante la deteccion
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

project(avr_project C ASM)

# Nombre del ejecutable
set(TARGET firmware)

# ==============================
# Flags de compilación
# ==============================

add_compile_options(
    -mmcu=${MCU}
    -DF_CPU=${F_CPU}
    -Os
    -Wall
    -ffunction-sections
    -fdata-sections
    -std=gnu11
)

add_link_options(
    -mmcu=${MCU}
    -Wl,--gc-sections
)

# ==============================
# Archivos fuente
# ==============================

file(GLOB SRC_FILES
    weatherstation/*.c
    common/*.c
)

add_executable(${TARGET}.elf ${SRC_FILES})
target_include_directories(${TARGET}.elf PRIVATE common weatherstation)

# ==============================
# Generar archivo HEX
# ==============================

add_custom_command(
    TARGET ${TARGET}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY}
        -O ihex
        -R .eeprom
        ${TARGET}.elf
        ${TARGET}.hex
)

# Mostrar tamaño
add_custom_command(
    TARGET ${TARGET}.elf POST_BUILD
    COMMAND ${CMAKE_SIZE} --format=avr --mcu=${MCU} ${TARGET}.elf
)

# ==============================
# Target para flashear (avrdude)
# ==============================

add_custom_target(flash
    COMMAND avrdude
        -p ${MCU}
        -c dragon_isp
        -P usb
        -U flash:w:${TARGET}.hex:i
    DEPENDS ${TARGET}.elf
)
