/*
 * THE FOLLOWING FIRMWARE IS PROVIDED: (1) "AS IS" WITH NO WARRANTY; AND
 * (2)TO ENABLE ACCESS TO CODING INFORMATION TO GUIDE AND FACILITATE CUSTOMER.
 * CONSEQUENTLY, CMOSTEK SHALL NOT BE HELD LIABLE FOR ANY DIRECT, INDIRECT OR
 * CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING FROM THE CONTENT
 * OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE CODING INFORMATION
 * CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
 *
 * Copyright (C) CMOSTEK SZ.
 */

/*!
 * @file    radio.c
 * @brief   Generic radio handlers
 *
 * @version 1.2
 * @date    Jul 17 2017
 * @author  CMOSTEK R@D
 */

#include "radio.h"
#include "cmt2300a_hal.h"
#include "cmt2300a_params_captured.h"
#include "rf_frequency.h"
#include <stddef.h>
#include <string.h>

/* Frequency bank actually written to the chip, defaults to the captured 433.92 MHz one */
static uint8_t s_frequencyBank[CMT2300A_FREQUENCY_BANK_SIZE] = {
    0x42, 0x71, 0xCE, 0x1C, 0x42, 0x5B, 0x1C, 0x1C,
};

/* PA power (CUS_TX8, CUS_TX9), defaults to the captured 433.92 MHz values */
static uint8_t s_txPower[2] = { 0x37, 0x0A };

/* The frequency bank the chip holds, and whether it was set up at all */
static uint8_t s_chipFrequencyBank[CMT2300A_FREQUENCY_BANK_SIZE];
static bool s_setUp = false;

/* The Data Rate Bank decides how the chip filters and slices what it receives. Values
 * for it that differ from the captured ones, see RF_SetRegister */
static uint8_t s_rxTuning[CMT2300A_DATA_RATE_BANK_SIZE];
static uint32_t s_rxTuned = 0;  /* one bit for each register */

/*! ********************************************************
* @name    RF_SetFrequency
* @desc    Calculates the frequency bank and PA power for the given
*          carrier frequency (rf_frequency.h, AN199).
*          The new values are written at the next StartTx, StartRx
*          or RF_Retune.
* @param   freq_hz: carrier frequency in Hz
* @return  0 on success, -1 if the frequency is out of range
* *********************************************************/
int RF_SetFrequency(uint32_t freq_hz)
{
    return rf_frequency_registers(freq_hz, g_cmt2300aFrequencyBank[7],
                                  g_cmt2300aTxBank[CMT2300A_CUS_TX8 - CMT2300A_TX_BANK_ADDR],
                                  g_cmt2300aTxBank[CMT2300A_CUS_TX9 - CMT2300A_TX_BANK_ADDR],
                                  s_frequencyBank, s_txPower);
}

/*! ********************************************************
* @name    RF_SetRegister
* @desc    For trying out other values than the captured ones, as
*          RFPDK computes them: the Data Rate Bank (0x20-0x37),
*          used in rx only, and the PA power (0x5C, 0x5D), until
*          the next RF_SetFrequency. Written at the next StartTx
*          or StartRx.
* @return  0 on success, -1 for any other register
* *********************************************************/
int RF_SetRegister(uint8_t addr, uint8_t value)
{
    if (addr >= CMT2300A_DATA_RATE_BANK_ADDR && addr < CMT2300A_DATA_RATE_BANK_ADDR + CMT2300A_DATA_RATE_BANK_SIZE) {
        s_rxTuning[addr - CMT2300A_DATA_RATE_BANK_ADDR] = value;
        s_rxTuned |= 1UL << (addr - CMT2300A_DATA_RATE_BANK_ADDR);
        return 0;
    }
    if (addr == CMT2300A_CUS_TX8 || addr == CMT2300A_CUS_TX9) {
        s_txPower[addr - CMT2300A_CUS_TX8] = value;
        return 0;
    }
    return -1;
}

/*! ********************************************************
* @name    RF_SetReceiver
* @desc    The filters of the receiver, from RFPDK 1.45 exports for
*          OOK, demodulation "Middle". The captured registers are its
*          defaults for 2.4 kbps, with 50 kHz.
* @param   bandwidth_khz: 50, 100 or 200
*          short_pulses: made for 4.0 kbps, pulses of 250 us
* @return  0 on success, -1 for another bandwidth
* *********************************************************/
int RF_SetReceiver(uint16_t bandwidth_khz, bool short_pulses)
{
    static const uint8_t SHORT_PULSES[][2] = {
        { 0x20, 0x54 }, { 0x21, 0x28 }, { 0x23, 0xCC }, { 0x2D, 0x64 }, { 0x2E, 0x19 }, { 0x2F, 0x5B }, { 0x30, 0x07 },
    };
    uint8_t i, bandwidth;

    switch (bandwidth_khz) {
        case 50: bandwidth = 0x80; break;
        case 100: bandwidth = 0x90; break;
        case 200: bandwidth = 0xA0; break;
        default: return -1;
    }
    s_rxTuned = 0;
    RF_SetRegister(CMT2300A_CUS_RF11, bandwidth);
    for (i = 0; short_pulses && i < sizeof(SHORT_PULSES) / sizeof(SHORT_PULSES[0]); i++) {
        RF_SetRegister(SHORT_PULSES[i][0], SHORT_PULSES[i][1]);
    }
    return 0;
}

/* In standby: the values of RF_SetRegister for rx, the captured ones for tx */
static void write_data_rate(bool rx)
{
    uint8_t i;

    for (i = 0; i < CMT2300A_DATA_RATE_BANK_SIZE; i++) {
        if (s_rxTuned & (1UL << i)) {
            CMT2300A_WriteReg(CMT2300A_DATA_RATE_BANK_ADDR + i, rx ? s_rxTuning[i] : g_cmt2300aDataRateBank[i]);
        }
    }
}

/* In standby only: the PLL must not run. */
static void write_frequency(void)
{
    CMT2300A_ConfigRegBank(CMT2300A_FREQUENCY_BANK_ADDR, s_frequencyBank, CMT2300A_FREQUENCY_BANK_SIZE);
    CMT2300A_WriteReg(CMT2300A_CUS_TX8, s_txPower[0]);
    CMT2300A_WriteReg(CMT2300A_CUS_TX9, s_txPower[1]);
    memcpy(s_chipFrequencyBank, s_frequencyBank, sizeof(s_chipFrequencyBank));
}

int RF_Init(void)
{
    uint8_t tmp;
    
    s_setUp = false;
    CMT2300A_InitGpio();
	CMT2300A_Init();
    
    /* Config registers */
    CMT2300A_ConfigRegBank(CMT2300A_CMT_BANK_ADDR       , g_cmt2300aCmtBank       , CMT2300A_CMT_BANK_SIZE       );
    CMT2300A_ConfigRegBank(CMT2300A_SYSTEM_BANK_ADDR    , g_cmt2300aSystemBank    , CMT2300A_SYSTEM_BANK_SIZE    );
    CMT2300A_ConfigRegBank(CMT2300A_DATA_RATE_BANK_ADDR , g_cmt2300aDataRateBank  , CMT2300A_DATA_RATE_BANK_SIZE );
    CMT2300A_ConfigRegBank(CMT2300A_BASEBAND_BANK_ADDR  , g_cmt2300aBasebandBank  , CMT2300A_BASEBAND_BANK_SIZE  );
    CMT2300A_ConfigRegBank(CMT2300A_TX_BANK_ADDR        , g_cmt2300aTxBank        , CMT2300A_TX_BANK_SIZE        );
    write_frequency();
    
    // xosc_aac_code[2:0] = 2
    tmp = (~0x07) & CMT2300A_ReadReg(CMT2300A_CUS_CMT10);
    CMT2300A_WriteReg(CMT2300A_CUS_CMT10, tmp|0x02);
    
	if(false==CMT2300A_IsExist()) 
	{
        //CMT2300A not found!
        return -1;
    }
    else
	{
        s_setUp = true;
        return 0;
    }
}

/*! ********************************************************
* @name    RF_SetUpAgain
* @desc    Makes the next StartTx or StartRx reset the chip and
*          write every register, for one that misbehaved.
* *********************************************************/
void RF_SetUpAgain(void)
{
    s_setUp = false;
}

/* Brings a chip that still holds its settings to standby, on the frequency last given
 * to RF_SetFrequency. One that lost its supply has lost its frequency bank as well,
 * and one that is not there reads 0xFF. */
static bool standby_with_settings(void)
{
    uint8_t i;

    if (!s_setUp) {
        return false;
    }
    for (i = 0; i < CMT2300A_FREQUENCY_BANK_SIZE; i++) {
        if (CMT2300A_ReadReg(CMT2300A_FREQUENCY_BANK_ADDR + i) != s_chipFrequencyBank[i]) {
            return false;
        }
    }
    if (!CMT2300A_GoStby()) {
        return false;
    }
    write_frequency();
    return true;
}

/* From standby to tx or rx: 0, or 2 if the chip does not get there */
static int go_tx(void);
static int go_rx(void);

/* A reset and all the registers take about 30 ms, most of it the wait after the reset.
 * That is only needed when the chip has lost them or does not do what it is told. */
static int start(int (*go)(void))
{
    int res;

    if (standby_with_settings() && go() == 0) {
        return 0;
    }
    if (RF_Init() != 0) {
        return 1;
    }
    res = go();
    s_setUp = res == 0;
    return res;
}

int StartTx(void)
{
    return start(go_tx);
}

int StartRx(void)
{
    return start(go_rx);
}

static int go_tx(void) {
    write_data_rate(false);
    /* What go_rx changes goes back to what it is after RF_Init. */
    CMT2300A_EnableInterrupt(0);
    CMT2300A_ConfigInterrupt(CMT2300A_INT_SEL_RX_ACTIVE, CMT2300A_INT_SEL_RX_ACTIVE);
    CMT2300A_EnableFifoMerge(false);
    CMT2300A_WriteReg(CMT2300A_CUS_PKT29, g_cmt2300aBasebandBank[CMT2300A_CUS_PKT29 - CMT2300A_BASEBAND_BANK_ADDR]);

    CMT2300A_WriteReg(CMT2300A_CUS_SYS2,0); //???? 
    CMT2300A_ConfigGpio(CMT2300A_GPIO1_SEL_DOUT | CMT2300A_GPIO3_SEL_DIN | CMT2300A_GPIO2_SEL_INT2);
	CMT2300A_EnableTxDin(true);    
	CMT2300A_ConfigTxDin(CMT2300A_TX_DIN_SEL_GPIO1);
	CMT2300A_EnableTxDinInvert(false); 
	CMT2300A_GoSleep();
	CMT2300A_GoStby();
	if (CMT2300A_GoTx()) {
        return 0;
    } else {
        return 2;
    }
}
 

static int go_rx(void) {
    write_data_rate(true);
    CMT2300A_EnableTxDin(false);  /* GPIO1 is an output again */

    CMT2300A_ConfigGpio (CMT2300A_GPIO1_SEL_INT1 | CMT2300A_GPIO2_SEL_INT2 | CMT2300A_GPIO3_SEL_DOUT);
	CMT2300A_ConfigInterrupt(CMT2300A_INT_SEL_TX_DONE, CMT2300A_INT_SEL_PKT_OK);
	CMT2300A_EnableInterrupt(CMT2300A_MASK_TX_DONE_EN | CMT2300A_MASK_PKT_DONE_EN);

	CMT2300A_WriteReg(CMT2300A_CUS_SYS2 , 0);

	CMT2300A_EnableFifoMerge(true);

	CMT2300A_WriteReg(CMT2300A_CUS_PKT29, 0x20); 

	CMT2300A_GoSleep();
	CMT2300A_GoStby();
	CMT2300A_ConfigGpio (CMT2300A_GPIO1_SEL_DCLK | CMT2300A_GPIO2_SEL_DOUT | CMT2300A_GPIO3_SEL_INT2);
	CMT2300A_ConfigInterrupt(CMT2300A_INT_SEL_SYNC_OK | CMT2300A_INT_SEL_SL_TMO, CMT2300A_INT_SEL_PKT_OK);
    CMT2300A_EnableFifoMerge(true);
	CMT2300A_ClearInterruptFlags();
	CMT2300A_ClearRxFifo();
	
    if (!CMT2300A_GoRx()) {
        return 2;
    }

    (void)CMT2300A_GetRssiDBm();  /* the read is kept; its value was never used */

	CMT2300A_ClearInterruptFlags();
    return 0;
}

/*! ********************************************************
* @name    RF_Detect
* @desc    Whether the CMT2300A answers over SPI: a register
*          write/read-back (CMT2300A_IsExist), no reset.
* @return  1 if found, 0 if not
* *********************************************************/
int RF_Detect(void)
{
    CMT2300A_InitGpio();
    return CMT2300A_IsExist() ? 1 : 0;
}

/*! ********************************************************
* @name    RF_Retune
* @desc    Listens on the frequency last given to RF_SetFrequency
*          without a reset: the frequency bank is written in
*          standby and the PLL locks again on the way to rx, about
*          1 ms instead of 30. Only after a successful StartRx.
* @return  0 on success, 1 if standby, 2 if rx was not reached
* *********************************************************/
int RF_Retune(void)
{
    if (!CMT2300A_GoStby()) {
        return 1;
    }
    write_frequency();
    return CMT2300A_GoRx() ? 0 : 2;
}

/*! ********************************************************
* @name    RF_IsReceiving
* @desc    Whether the chip is in rx mode. One that lost its
*          supply for a moment, or its SPI connection, is not.
* @return  1 if it is, 0 if not
* *********************************************************/
int RF_IsReceiving(void)
{
    return CMT2300A_GetChipStatus() == CMT2300A_STA_RX ? 1 : 0;
}

/*! ********************************************************
* @name    RF_GetRssi
* @desc    Signal strength in rx mode. The captured CUS_SYS11 (0x00)
*          keeps the chip measuring all the time, unfiltered.
* @return  dBm
* *********************************************************/
int RF_GetRssi(void)
{
    return CMT2300A_GetRssiDBm();
}
