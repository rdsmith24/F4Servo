/*
 * i2c.c — I2C1 hardware initialisation (CubeMX skeleton)
 *
 * Configures I2C1 for standard-mode (100 kHz) master operation.  The driver
 * (ht16k33.c) uses a polling loop with HAL_GetTick() timeouts — no I2C
 * interrupts or DMA are used.
 *
 * Pin assignment:
 *   PB6 — I2C1_SCL (AF4, open-drain, internal pull-up)
 *   PB7 — I2C1_SDA (AF4, open-drain, internal pull-up)
 *
 * Internal pull-ups are sufficient at 100 kHz with short PCB traces.
 * For noisy environments or longer wires add external 4.7 kΩ resistors
 * to 3.3 V and remove the internal pull-up configuration.
 *
 * Clock source: PCLK1 = 50 MHz.  CubeMX calculates the CCR register value
 * for 100 kHz from this clock; the value is baked into the LL init struct.
 */

#include "i2c.h"

void MX_I2C1_Init(void)
{
    LL_I2C_InitTypeDef  I2C_InitStruct = {0};
    LL_GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIOB clock (GPIOB was not enabled in MX_GPIO_Init because
     * it is only needed for I2C1). */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);

    /* PB6 (SCL) and PB7 (SDA) — open-drain with internal pull-ups, AF4. */
    GPIO_InitStruct.Pin        = LL_GPIO_PIN_6 | LL_GPIO_PIN_7;
    GPIO_InitStruct.Mode       = LL_GPIO_MODE_ALTERNATE;
    GPIO_InitStruct.Speed      = LL_GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_OPENDRAIN;
    GPIO_InitStruct.Pull       = LL_GPIO_PULL_UP;
    GPIO_InitStruct.Alternate  = LL_GPIO_AF_4;
    LL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Enable I2C1 peripheral clock (APB1). */
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C1);

    /* Disable secondary own-address and general-call — this device is always
     * master and never needs to respond to broadcast messages. */
    LL_I2C_DisableOwnAddress2(I2C1);
    LL_I2C_DisableGeneralCall(I2C1);

    /* Clock stretching enabled — lets the slave hold SCL low if it needs
     * more time to prepare data (required for HT16K33 compliance). */
    LL_I2C_EnableClockStretching(I2C1);

    /* Standard mode, 100 kHz, duty cycle 2:1 (Tlow/Thigh = 2).
     * OwnAddress1 = 0 because this device only operates as master. */
    I2C_InitStruct.PeripheralMode  = LL_I2C_MODE_I2C;
    I2C_InitStruct.ClockSpeed      = 100000;
    I2C_InitStruct.DutyCycle       = LL_I2C_DUTYCYCLE_2;
    I2C_InitStruct.OwnAddress1     = 0;
    I2C_InitStruct.TypeAcknowledge = LL_I2C_ACK;
    I2C_InitStruct.OwnAddrSize     = LL_I2C_OWNADDRESS1_7BIT;
    LL_I2C_Init(I2C1, &I2C_InitStruct);

    LL_I2C_SetOwnAddress2(I2C1, 0);
}
