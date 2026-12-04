#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <math.h>
#include <stdint.h>
#include "twi.h"
#include "bme280.h"

#define BME280_REG_CALIB00 0x88
#define BME280_REG_CALIB25 0xA1
#define BME280_REG_CALIB26 0xE1
#define BME280_REG_ID 0xD0
#define BME280_REG_RESET 0xE0
#define BME280_REG_CTRL_HUM 0xF2
#define BME280_REG_STATUS 0xF3
#define BME280_REG_CTRL_MEAS 0xF4
#define BME280_REG_CONFIG 0xF5
#define BME280_REG_PRESS_MSB 0xF7

// Calibration data
static uint16_t dig_T1;
static int16_t dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static uint8_t dig_H1, dig_H3;
static int16_t dig_H2, dig_H4, dig_H5;
static int8_t dig_H6;

static int32_t t_fine;

static uint8_t bme280_read_regs(uint8_t reg, uint8_t *data, uint8_t len)
{
    if(twi_start()) return 1;
    if(twi_write_byte((BME280_I2C_ADDR << 1) | 0)) { twi_stop(); return 1; }
    if(twi_write_byte(reg)) { twi_stop(); return 1; }
    if(twi_restart()) { twi_stop(); return 1; }
    if(twi_write_byte((BME280_I2C_ADDR << 1) | 1)) { twi_stop(); return 1; }
    for(uint8_t i = 0; i < len; i++)
    {
        if(i == len-1)
        {
            if(twi_read_nack(&data[i])) { twi_stop(); return 1; }
        }
        else
        {
            if(twi_read_ack(&data[i])) { twi_stop(); return 1; }
        }
    }
    twi_stop();
    return 0;
}

static uint8_t bme280_read_reg(uint8_t reg, uint8_t *data)
{
    return bme280_read_regs(reg, data, 1);
}

static uint8_t bme280_write_reg(uint8_t reg, uint8_t val)
{
    if(twi_start()) return 1;
    if(twi_write_byte((BME280_I2C_ADDR << 1) | 0)) { twi_stop(); return 1; }
    if(twi_write_byte(reg)) { twi_stop(); return 1; }
    if(twi_write_byte(val)) { twi_stop(); return 1; }
    twi_stop();
    return 0;
}

static uint16_t bme280_u16_le(uint8_t lsb, uint8_t msb)
{
    return (uint16_t)(((uint16_t)msb << 8) | lsb);
}

static int16_t bme280_s16_le(uint8_t lsb, uint8_t msb)
{
    return (int16_t)bme280_u16_le(lsb, msb);
}

static int16_t bme280_s12(uint16_t value)
{
    if(value & 0x0800)
        value |= 0xF000;
    return (int16_t)value;
}

static uint8_t bme280_read_calibration(void)
{
    uint8_t cal[26];
    uint8_t h1;

    if(bme280_read_regs(BME280_REG_CALIB00, cal, 24))
        return 1;

    dig_T1 = bme280_u16_le(cal[0], cal[1]);
    dig_T2 = bme280_s16_le(cal[2], cal[3]);
    dig_T3 = bme280_s16_le(cal[4], cal[5]);
    dig_P1 = bme280_u16_le(cal[6], cal[7]);
    dig_P2 = bme280_s16_le(cal[8], cal[9]);
    dig_P3 = bme280_s16_le(cal[10], cal[11]);
    dig_P4 = bme280_s16_le(cal[12], cal[13]);
    dig_P5 = bme280_s16_le(cal[14], cal[15]);
    dig_P6 = bme280_s16_le(cal[16], cal[17]);
    dig_P7 = bme280_s16_le(cal[18], cal[19]);
    dig_P8 = bme280_s16_le(cal[20], cal[21]);
    dig_P9 = bme280_s16_le(cal[22], cal[23]);

    if(bme280_read_reg(BME280_REG_CALIB25, &h1))
        return 1;
    dig_H1 = h1;

    if(bme280_read_regs(BME280_REG_CALIB26, cal, 7))
        return 1;
    dig_H2 = bme280_s16_le(cal[0], cal[1]);
    dig_H3 = cal[2];
    dig_H4 = bme280_s12(((uint16_t)cal[3] << 4) | (cal[4] & 0x0F));
    dig_H5 = bme280_s12(((uint16_t)cal[5] << 4) | (cal[4] >> 4));
    dig_H6 = (int8_t)cal[6];

    return 0;
}

static int32_t bme280_compensate_temp(int32_t adc_T)
{
    int32_t var1, var2, T;
    var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    T = (t_fine * 5 + 128) >> 8;
    return T;
}

static uint32_t bme280_compensate_press(int32_t adc_P)
{
    int32_t var1, var2;
    uint32_t p;

    var1 = (t_fine >> 1) - 64000L;
    var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * (int32_t)dig_P6;
    var2 = var2 + ((var1 * (int32_t)dig_P5) << 1);
    var2 = (var2 >> 2) + ((int32_t)dig_P4 << 16);
    var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
            (((int32_t)dig_P2 * var1) >> 1)) >> 18;
    var1 = ((32768L + var1) * (int32_t)dig_P1) >> 15;
    if(var1 == 0)
        return 0;

    p = ((uint32_t)(1048576L - adc_P) - (uint32_t)(var2 >> 12)) * 3125UL;
    if(p < 0x80000000UL)
        p = (p << 1) / (uint32_t)var1;
    else
        p = (p / (uint32_t)var1) * 2UL;

    var1 = ((int32_t)dig_P9 * (int32_t)(((p >> 3) * (p >> 3)) >> 13)) >> 12;
    var2 = ((int32_t)(p >> 2) * (int32_t)dig_P8) >> 13;
    p = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));
    return p;
}

static uint32_t bme280_compensate_hum(int32_t adc_H)
{
    int32_t v_x1_u32r;
    v_x1_u32r = (t_fine - ((int32_t)76800));
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)dig_H4) << 20) - (((int32_t)dig_H5) * v_x1_u32r)) + ((int32_t)16384)) >> 15) * 
                  (((((((v_x1_u32r * ((int32_t)dig_H6)) >> 10) * (((v_x1_u32r * ((int32_t)dig_H3)) >> 11) + ((int32_t)32768))) >> 10) + ((int32_t)2097152)) * 
                  ((int32_t)dig_H2) + 8192) >> 14));
    v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)dig_H1)) >> 4));
    v_x1_u32r = (v_x1_u32r < 0) ? 0 : v_x1_u32r;
    v_x1_u32r = (v_x1_u32r > 419430400) ? 419430400 : v_x1_u32r;
    return (uint32_t)(v_x1_u32r >> 12);
}

uint8_t bme280_init(void)
{
    uint8_t id = 0;
    if(bme280_read_reg(BME280_REG_ID, &id)) return 0;
    if(id != 0x60) return 0;
    
    if(bme280_write_reg(BME280_REG_RESET, 0xB6)) return 0;
    _delay_ms(10);
    
    if(bme280_read_calibration()) return 0;
    
    // humidity oversampling x1
    if(bme280_write_reg(BME280_REG_CTRL_HUM, 0x01)) return 0;
    // temp x1, press x1, normal mode
    if(bme280_write_reg(BME280_REG_CTRL_MEAS, 0x27)) return 0;
    // config
    if(bme280_write_reg(BME280_REG_CONFIG, 0xA0)) return 0;
    
    return 1;
}

// Deja el sensor en sleep (modo normal -> 0). Util para nodos
// alimentados con bateria.
void bme280_sleep(void)
{
    bme280_write_reg(BME280_REG_CTRL_MEAS, 0x00);
}

static uint8_t bme280_read_raw_comp(int32_t *out_T, uint32_t *out_P, uint32_t *out_H)
{
    uint8_t buf[8];
    if(bme280_read_regs(BME280_REG_PRESS_MSB, buf, 8)) return 1;

    int32_t adc_P = (int32_t)(((uint32_t)buf[0] << 12)
                            | ((uint32_t)buf[1] << 4)
                            | ((uint32_t)buf[2] >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)buf[3] << 12)
                            | ((uint32_t)buf[4] << 4)
                            | ((uint32_t)buf[5] >> 4));
    int32_t adc_H = (int32_t)(((uint16_t)buf[6] << 8) | buf[7]);

    int32_t T = bme280_compensate_temp(adc_T);
    if(T < -4000 || T > 8500) return 1;

    *out_T = T;
    *out_P = bme280_compensate_press(adc_P);
    *out_H = bme280_compensate_hum(adc_H);
    return 0;
}

static void bme280_trigger_forced(void)
{
    bme280_write_reg(BME280_REG_CTRL_HUM, 0x01);
    // temp x1, press x1, hum x1, modo forced (01)
    bme280_write_reg(BME280_REG_CTRL_MEAS, 0x25);
    _delay_ms(12);
}

// Dispara una conversion en modo forced y espera a que termine.
uint8_t bme280_forced_read(bme280_data_t *data)
{
    bme280_trigger_forced();
    return bme280_read(data);
}

uint8_t bme280_forced_read_x10(int16_t *temp_x10, uint16_t *hum_x10,
                               uint16_t *press_hpa)
{
    int32_t T;
    uint32_t P, H;

    bme280_trigger_forced();
    if(bme280_read_raw_comp(&T, &P, &H))
        return 1;

    if(T >= 0)
        *temp_x10 = (int16_t)((T + 5) / 10);
    else
        *temp_x10 = (int16_t)((T - 5) / 10);

    *hum_x10 = (uint16_t)((H * 10UL + 512UL) >> 10);
    *press_hpa = (uint16_t)((P + 50UL) / 100UL);
    return 0;
}

uint8_t bme280_read(bme280_data_t *data)
{
    int32_t T;
    uint32_t P, H;

    if(bme280_read_raw_comp(&T, &P, &H))
        return 1;

    data->temperature = T / 100.0f;
    data->pressure = P / 100.0f; // hPa
    data->humidity = H / 1024.0f;

    return 0;
}
