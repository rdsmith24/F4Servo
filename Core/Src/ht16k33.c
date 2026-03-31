/*
 * ht16k33.c — Holtek HT16K33 LED driver (Adafruit 7-segment backpack)
 *
 * Drives a 4-digit 7-segment display over I2C1 using a polling driver.
 * No I2C interrupts or DMA are used — all transactions block until complete
 * or until a per-stage millisecond timeout expires.
 *
 * Display RAM layout (Adafruit 4-digit 7-segment backpack with colon):
 *   RAM addr 0–1 : digit 1  (leftmost)
 *   RAM addr 2–3 : digit 2
 *   RAM addr 4–5 : colon LED
 *   RAM addr 6–7 : digit 3
 *   RAM addr 8–9 : digit 4  (rightmost)
 *
 * Each position stores a 16-bit value (low byte then high byte); for a
 * standard 7-segment display only the low byte is used.
 *
 * I2C transaction format used here:
 *   START | addr+W | register_byte | data[0] … data[n-1] | STOP
 * The register byte 0x00 points to the start of display RAM.
 *
 * HT16K33 command bytes:
 *   0x21 — oscillator on
 *   0x81 — display on, blinking off
 *   0xEF — brightness max  (0xE0 base | 0x0F level)
 *   0xE0 | n — set brightness to level n (0 = min, 15 = max)
 *
 * Timeout source: HAL_GetTick() (milliseconds).  F4Servo uses TIM1 as the
 * HAL timebase, so HAL_GetTick is valid as long as TIM1 interrupts are
 * enabled.  LL_GetTick() is NOT used here because LL_Init1msTick() is never
 * called in this project.
 */

#include "ht16k33.h"
#include "main.h"
#include "uart_driver.h"
#include <stdbool.h>
#include <stdio.h>

/* 7-segment font for digits 0–9.
 * Segment bit mapping: bit0=A(top), bit1=B(upper-right), bit2=C(lower-right),
 *   bit3=D(bottom), bit4=E(lower-left), bit5=F(upper-left), bit6=G(middle).
 * Values confirmed against the Adafruit HT16K33 backpack (segmentMap in
 * F4IntTest/Core/Inc/i2c.h). */
static const uint16_t seg7_font[10u] = {
    0x003Fu, /* 0 : A B C D E F     */
    0x0006u, /* 1 :   B C           */
    0x005Bu, /* 2 : A B   D E   G   */
    0x004Fu, /* 3 : A B C D     G   */
    0x0066u, /* 4 :   B C     F G   */
    0x006Du, /* 5 : A   C D   F G   */
    0x007Du, /* 6 : A   C D E F G   */
    0x0007u, /* 7 : A B C           */
    0x007Fu, /* 8 : A B C D E F G   */
    0x006Fu, /* 9 : A B C D   F G   */
};

/* Per-stage I2C timeout in milliseconds.  10 ms is generous for a 100 kHz
 * bus — a full 9-bit byte takes only 0.09 ms. */
#define I2C_TIMEOUT_MS  10u

/* ---- I2C polling helper -------------------------------------------------- */

/* Write 'len' bytes to the device at 7-bit address 'dev_addr'.
 *
 * Sequence:
 *   1. Wait for bus idle (BUSY flag clear)
 *   2. Generate START
 *   3. Send address byte (shifted left 1, R/W bit = 0 for write)
 *   4. Wait for ADDR flag; clear it (reads SR1 then SR2 — required on F4)
 *   5. For each data byte: wait TXE, write byte, wait BTF
 *   6. Generate STOP
 *
 * Waiting for BTF after every byte (not just the last one) matches the
 * pattern used in F4IntTest and ensures the shift register is fully empty
 * before the next byte is loaded.  Returns false on any timeout. */
static bool i2c_write(uint8_t dev_addr, const uint8_t *data, uint8_t len)
{
    uint32_t start;

    /* Step 1 — wait for bus idle before asserting START.  Without this check,
     * generating a START while the bus is already active causes a corrupted
     * transaction or a bus hang. */
    start = HAL_GetTick();
    while (LL_I2C_IsActiveFlag_BUSY(I2C1))
    {
        if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
    }

    /* Step 2 — START condition. */
    LL_I2C_GenerateStartCondition(I2C1);
    start = HAL_GetTick();
    while (!LL_I2C_IsActiveFlag_SB(I2C1))
    {
        if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
    }

    /* Step 3 — send 7-bit address shifted into bits [7:1], R/W bit = 0. */
    LL_I2C_TransmitData8(I2C1, (dev_addr << 1u) & 0xFEu);
    start = HAL_GetTick();
    while (!LL_I2C_IsActiveFlag_ADDR(I2C1))
    {
        if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
    }

    /* Step 4 — clear ADDR by reading SR1 then SR2 (LL handles the sequence).
     * Failing to read both registers leaves ADDR set and stalls the bus. */
    LL_I2C_ClearFlag_ADDR(I2C1);

    /* Step 5 — write each data byte, waiting for the shift register to drain
     * after each one before loading the next. */
    for (uint8_t i = 0u; i < len; i++)
    {
        start = HAL_GetTick();
        while (!LL_I2C_IsActiveFlag_TXE(I2C1))
        {
            if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
        }
        LL_I2C_TransmitData8(I2C1, data[i]);

        /* BTF set when both DR and the shift register are empty — the byte
         * has been fully clocked out and acknowledged. */
        start = HAL_GetTick();
        while (!LL_I2C_IsActiveFlag_BTF(I2C1))
        {
            if ((HAL_GetTick() - start) > I2C_TIMEOUT_MS) { return false; }
        }
    }

    /* Step 6 — release the bus. */
    LL_I2C_GenerateStopCondition(I2C1);
    return true;
}

/* ---- Public API ---------------------------------------------------------- */

/* Send the three HT16K33 startup commands then clear all digit RAM.
 * Any I2C failure is reported over UART; the display may be blank if the
 * bus is not connected. */
void ht16k33_init(void)
{
    uint8_t cmd;

    cmd = 0x21u;    /* oscillator on — must be done before any display writes */
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u))
    {
        uart_printf("HT16K33: osc on failed\r\n");
    }

    cmd = 0x81u;    /* display on, no blinking */
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u))
    {
        uart_printf("HT16K33: display on failed\r\n");
    }

    cmd = 0xEFu;    /* brightness = maximum (0xE0 | 0x0F) */
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u))
    {
        uart_printf("HT16K33: brightness failed\r\n");
    }

    ht16k33_clear();
}

/* Set the display brightness.  level is clamped to 0–15. */
void ht16k33_set_brightness(uint8_t level)
{
    if (level > 15u) { level = 15u; }
    uint8_t cmd = 0xE0u | level;
    if (!i2c_write(HT16K33_ADDR, &cmd, 1u))
    {
        uart_printf("HT16K33: brightness failed\r\n");
    }
}

/* Write all zeros to the 10 display RAM bytes, turning off every segment
 * including the colon. */
void ht16k33_clear(void)
{
    uint8_t frame[11u];
    for (uint8_t i = 0u; i < 11u; i++) { frame[i] = 0x00u; }
    if (!i2c_write(HT16K33_ADDR, frame, 11u))
    {
        uart_printf("HT16K33: clear failed\r\n");
    }
}

/* Display an angle value (0–180) right-justified across the four digits.
 *
 * Examples:
 *   angle =   0 → "   0"  (three blank digits, then 0)
 *   angle =  90 → "  90"
 *   angle = 180 → " 180"
 *
 * The colon (RAM address 4–5) is always written as 0x00 (off) so that
 * a previous ht16k33_display_angle call cannot leave it lit. */
void ht16k33_display_angle(uint8_t angle_deg)
{
    if (angle_deg > 180u) { angle_deg = 180u; }

    /* Format into 4 characters, space-padded on the left.
     * str[4] always holds a valid digit or space; str[4] is the null
     * terminator which the loop never touches. */
    char str[5];
    snprintf(str, sizeof(str), "%4u", (unsigned)angle_deg);

    /* Build the 11-byte I2C frame:
     *   frame[0]     = 0x00 (RAM address pointer)
     *   frame[1–2]   = digit 1 (RAM addr 0–1)
     *   frame[3–4]   = digit 2 (RAM addr 2–3)
     *   frame[5–6]   = colon  (RAM addr 4–5) — always 0
     *   frame[7–8]   = digit 3 (RAM addr 6–7)
     *   frame[9–10]  = digit 4 (RAM addr 8–9) */
    uint8_t  frame[11u];
    uint16_t seg;

    frame[0] = 0x00u;

    seg = (str[0] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[0] - '0')];
    frame[1] = (uint8_t)(seg & 0xFFu);
    frame[2] = (uint8_t)(seg >> 8u);

    seg = (str[1] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[1] - '0')];
    frame[3] = (uint8_t)(seg & 0xFFu);
    frame[4] = (uint8_t)(seg >> 8u);

    frame[5] = 0x00u;   /* colon low  byte — off */
    frame[6] = 0x00u;   /* colon high byte — off */

    seg = (str[2] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[2] - '0')];
    frame[7] = (uint8_t)(seg & 0xFFu);
    frame[8] = (uint8_t)(seg >> 8u);

    seg = (str[3] == ' ') ? 0x0000u : seg7_font[(uint8_t)(str[3] - '0')];
    frame[9]  = (uint8_t)(seg & 0xFFu);
    frame[10] = (uint8_t)(seg >> 8u);

    if (!i2c_write(HT16K33_ADDR, frame, 11u))
    {
        uart_printf("HT16K33: display failed\r\n");
    }
}
