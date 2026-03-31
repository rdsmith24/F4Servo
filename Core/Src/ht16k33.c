#include "ht16k33.h"
#include "main.h"
#include "uart_driver.h"
#include <stdbool.h>
#include <stdio.h>

/* 7-segment font for digits 0–9 (Adafruit HT16K33 backpack, confirmed working).
 * Bit mapping: bit0=A, bit1=B, bit2=C, bit3=D, bit4=E, bit5=F, bit6=G. */
static const uint16_t seg7_font[10u] = {
    0x003Fu, /* 0 */
    0x0006u, /* 1 */
    0x005Bu, /* 2 */
    0x004Fu, /* 3 */
    0x0066u, /* 4 */
    0x006Du, /* 5 */
    0x007Du, /* 6 */
    0x0007u, /* 7 */
    0x007Fu, /* 8 */
    0x006Fu, /* 9 */
};

#define I2C_TIMEOUT_MS  10u

/* Returns true on success, false on timeout at any stage. */
static bool i2c_write(uint8_t dev_addr, const uint8_t *data, uint8_t len)
{
    uint32_t start;

    /* Wait for bus idle before asserting START.
     * F4Servo uses the HAL TIM1 timebase — LL_Init1msTick is never called,
     * so HAL_GetTick() is the correct tick source here. */
    start = HAL_GetTick();
    while (LL_I2C_IsActiveFlag_BUSY(I2C1)) {
        if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
    }

    LL_I2C_GenerateStartCondition(I2C1);
    start = HAL_GetTick();
    while (!LL_I2C_IsActiveFlag_SB(I2C1)) {
        if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
    }

    LL_I2C_TransmitData8(I2C1, (dev_addr << 1u) & 0xFEu);
    start = HAL_GetTick();
    while (!LL_I2C_IsActiveFlag_ADDR(I2C1)) {
        if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
    }
    LL_I2C_ClearFlag_ADDR(I2C1);  /* reads SR1 then SR2 to clear */

    for (uint8_t i = 0u; i < len; i++) {
        start = HAL_GetTick();
        while (!LL_I2C_IsActiveFlag_TXE(I2C1)) {
            if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
        }
        LL_I2C_TransmitData8(I2C1, data[i]);

        /* Wait for BTF after each byte (matches proven working pattern) */
        start = HAL_GetTick();
        while (!LL_I2C_IsActiveFlag_BTF(I2C1)) {
            if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
        }
    }

    LL_I2C_GenerateStopCondition(I2C1);
    return true;
}

void ht16k33_init(void)
{
    uint8_t cmd;

    cmd = 0x21u;                          /* oscillator on */
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u)) {
        uart_printf("HT16K33: osc on failed\r\n");
    }

    cmd = 0x81u;                          /* display on, blink off */
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u)) {
        uart_printf("HT16K33: display on failed\r\n");
    }

    cmd = 0xEFu;                          /* brightness max (0xE0 | 0x0F) */
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u)) {
        uart_printf("HT16K33: brightness failed\r\n");
    }

    ht16k33_clear();
}

void ht16k33_set_brightness(uint8_t level)
{
    if (level > 15u) { level = 15u; }
    uint8_t cmd = 0xE0u | level;
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u)) {
        uart_printf("HT16K33: brightness failed\r\n");
    }
}

void ht16k33_clear(void)
{
    /* 1 register byte + 10 display bytes (4 digits + colon, 2 bytes each) */
    uint8_t frame[11u];
    for (uint8_t i = 0u; i < 11u; i++) { frame[i] = 0x00u; }
    if (!i2c_write(HT16K33_ADDR, frame, 11u)) {
        uart_printf("HT16K33: clear failed\r\n");
    }
}

void ht16k33_display_angle(uint8_t angle_deg)
{
    if (angle_deg > 180u) { angle_deg = 180u; }

    /* Right-justify in 4 digits, space-pad on the left.
     * str[5] holds "%4u" output: "   0".."  90".." 180" plus null. */
    char str[5];
    snprintf(str, sizeof(str), "%4u", (unsigned)angle_deg);

    /* Adafruit 7-segment backpack RAM layout (2 bytes per position):
     *   addr 0-1: digit 1 | addr 2-3: digit 2 | addr 4-5: colon | addr 6-7: digit 3 | addr 8-9: digit 4
     * frame[0] is the register pointer byte (0x00), followed by 10 data bytes. */
    uint8_t frame[11u];
    uint16_t seg;

    frame[0]  = 0x00u;

    seg = (str[0] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[0] - '0')];
    frame[1]  = (uint8_t)(seg & 0xFFu);  /* digit 1 low  (addr 0) */
    frame[2]  = (uint8_t)(seg >> 8u);    /* digit 1 high (addr 1) */

    seg = (str[1] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[1] - '0')];
    frame[3]  = (uint8_t)(seg & 0xFFu);  /* digit 2 low  (addr 2) */
    frame[4]  = (uint8_t)(seg >> 8u);    /* digit 2 high (addr 3) */

    frame[5]  = 0x00u;                   /* colon low    (addr 4) — off */
    frame[6]  = 0x00u;                   /* colon high   (addr 5) — off */

    seg = (str[2] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[2] - '0')];
    frame[7]  = (uint8_t)(seg & 0xFFu);  /* digit 3 low  (addr 6) */
    frame[8]  = (uint8_t)(seg >> 8u);    /* digit 3 high (addr 7) */

    seg = (str[3] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[3] - '0')];
    frame[9]  = (uint8_t)(seg & 0xFFu);  /* digit 4 low  (addr 8) */
    frame[10] = (uint8_t)(seg >> 8u);    /* digit 4 high (addr 9) */

    if (!i2c_write(HT16K33_ADDR, frame, 11u)) {
        uart_printf("HT16K33: display failed\r\n");
    }
}
