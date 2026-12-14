/**************************************************************************************************
  Filename:       zcl_genericapp.h
  Revised:        $Date: 2014-06-19 08:38:22 -0700 (Thu, 19 Jun 2014) $
  Revision:       $Revision: 39101 $

  Description:    This file contains the ZigBee Cluster Library Home
                  Automation Sample Application.


  Copyright 2006-2014 Texas Instruments Incorporated. All rights reserved.

  IMPORTANT: Your use of this Software is limited to those specific rights
  granted under the terms of a software license agreement between the user
  who downloaded the software, his/her employer (which must be your employer)
  and Texas Instruments Incorporated (the "License").  You may not use this
  Software unless you agree to abide by the terms of the License. The License
  limits your use, and you acknowledge, that the Software may not be modified,
  copied or distributed unless embedded on a Texas Instruments microcontroller
  or used solely and exclusively in conjunction with a Texas Instruments radio
  frequency transceiver, which is integrated into your product.  Other than for
  the foregoing purpose, you may not use, reproduce, copy, prepare derivative
  works of, modify, distribute, perform, display or sell this Software and/or
  its documentation for any purpose.

  YOU FURTHER ACKNOWLEDGE AND AGREE THAT THE SOFTWARE AND DOCUMENTATION ARE
  PROVIDED "AS IS" WITHOUT WARRANTY OF ANY KIND, EITHER EXPRESS OR IMPLIED,
  INCLUDING WITHOUT LIMITATION, ANY WARRANTY OF MERCHANTABILITY, TITLE,
  NON-INFRINGEMENT AND FITNESS FOR A PARTICULAR PURPOSE. IN NO EVENT SHALL
  TEXAS INSTRUMENTS OR ITS LICENSORS BE LIABLE OR OBLIGATED UNDER CONTRACT,
  NEGLIGENCE, STRICT LIABILITY, CONTRIBUTION, BREACH OF WARRANTY, OR OTHER
  LEGAL EQUITABLE THEORY ANY DIRECT OR INDIRECT DAMAGES OR EXPENSES
  INCLUDING BUT NOT LIMITED TO ANY INCIDENTAL, SPECIAL, INDIRECT, PUNITIVE
  OR CONSEQUENTIAL DAMAGES, LOST PROFITS OR LOST DATA, COST OF PROCUREMENT
  OF SUBSTITUTE GOODS, TECHNOLOGY, SERVICES, OR ANY CLAIMS BY THIRD PARTIES
  (INCLUDING BUT NOT LIMITED TO ANY DEFENSE THEREOF), OR OTHER SIMILAR COSTS.

  Should you have any questions regarding your right to use this Software,
  contact Texas Instruments Incorporated at www.TI.com.
**************************************************************************************************/

#ifndef ZCL_GENERICAPP_H
#define ZCL_GENERICAPP_H

#ifdef __cplusplus
extern "C"
{
#endif

/*********************************************************************
 * INCLUDES
 */
#include "zcl.h"
#include "zcl_se.h"


// Added to include ZLL Target functionality
#if defined ( BDB_TL_INITIATOR ) || defined ( BDB_TL_TARGET )
  #include "zcl_general.h"
  #include "bdb_tlCommissioning.h"
#endif

/*********************************************************************
 * CONSTANTS
 */

/* Two independent water meter channels. */
#define GENERICAPP_ENDPOINT_COLD       8
#define GENERICAPP_ENDPOINT_HOT        9

/* Compatibility with the original single-endpoint example. */
#define GENERICAPP_ENDPOINT            GENERICAPP_ENDPOINT_COLD

// Added to include ZLL Target functionality
#define GENERICAPP_NUM_GRPS            2


// Application Events
#define GENERICAPP_MAIN_SCREEN_EVT          0x0001
#define GENERICAPP_LEVEL_CTRL_EVT           0x0002
#define GENERICAPP_END_DEVICE_REJOIN_EVT    0x0004

/* Water meter events */
#define WATER_EVT_PULSE_ISR                 0x0010
#define WATER_EVT_PULSE_CHECK               0x0020
#define WATER_EVT_PULSE_RELEASE             0x0040
#define WATER_EVT_SAVE_NV                   0x0080
#define WATER_EVT_REPORT_TICK               0x0100
#define WATER_EVT_ALLOW_SLEEP               0x0200
#define WATER_EVT_BATTERY                   0x0400
#define WATER_EVT_PAIR_BTN                  0x0800
#define WATER_EVT_PAIR_CHECK                0x1000
#define WATER_EVT_PAIR_RELEASE              0x2000
#define WATER_EVT_METER_REPORT              0x4000

/* GENERICAPP_TODO: define app events here */
#define GENERICAPP_EVT_1                    0x8000

// Application Display Modes
#define GENERIC_MAINMODE      0x00
#define GENERIC_HELPMODE      0x01

#define GENERICAPP_END_DEVICE_REJOIN_DELAY 10000

/* Water meter channels */
#define WATER_CH_COLD                       0
#define WATER_CH_HOT                        1
#define WATER_CH_COLD_BIT                   0x01
#define WATER_CH_HOT_BIT                    0x02
#define WATER_NUM_CHANNELS                  2

/* Cold water pulse input: P0.4. Hot water pulse input: P1.4.
 * Pairing button: P0.1, active low (short to GND).
 */
#define WATER_COLD_PIN_BV                   BV(4)
#define WATER_HOT_PIN_BV                    BV(4)
#define WATER_PAIR_PIN_BV                   BV(1)

/* Active-low inputs with internal pull-ups. */
#define WATER_COLD_IS_LOW()                 (((P0 & WATER_COLD_PIN_BV) == 0) ? TRUE : FALSE)
#define WATER_HOT_IS_LOW()                  (((P1 & WATER_HOT_PIN_BV) == 0) ? TRUE : FALSE)
#define WATER_PAIR_IS_LOW()                 (((P0 & WATER_PAIR_PIN_BV) == 0) ? TRUE : FALSE)

/* Non-blocking contact filtering. A pulse is a confirmed close-open
 * cycle: the closing contact must stay low for 16 consecutive 2 ms
 * samples (32 ms), the opening contact must stay high for 5 consecutive
 * 10 ms samples (50 ms).
 *
 * The closure window is bounded, so early contact bounce restarts the
 * 16-sample run instead of rejecting the pulse outright.
 *
 * Release polling backs off while the contact stays closed, but returns
 * to 10 ms as soon as the first HIGH sample is seen, so a normal opening
 * is confirmed in ~50 ms even after a long closure.
 */
#define WATER_CONFIRM_SAMPLE_MS             2
#define WATER_CONFIRM_LOW_SAMPLES           16
#define WATER_CONFIRM_MAX_MS                250
#define WATER_CONFIRM_MAX_SAMPLES           (WATER_CONFIRM_MAX_MS / WATER_CONFIRM_SAMPLE_MS)

#define WATER_RELEASE_POLL_MS               10
#define WATER_RELEASE_HIGH_SAMPLES          5
#define WATER_RELEASE_FAST_MS               WATER_RELEASE_POLL_MS
#define WATER_RELEASE_SLOW_MS               100
#define WATER_RELEASE_IDLE_MS               1000
#define WATER_RELEASE_SLOW_AFTER_MS         2000UL
#define WATER_RELEASE_IDLE_AFTER_MS         30000UL

/* Pairing button only: 20 ms debounce and a 2 s stuck-button timeout. */
#define WATER_DEBOUNCE_MS                   20
#define WATER_RELEASE_TIMEOUT_TICKS         200

/* Persistent pulse counters and volumes. */
#define WATER_LITERS_PER_PULSE_DEFAULT      10.0f
#define WATER_LITERS_PER_PULSE_MIN          0.001f
#define WATER_LITERS_PER_PULSE_MAX          100000.0f

/* Save at most every 15 minutes, or after 30 pulses. */
#define WATER_NV_SAVE_INTERVAL_MS           (15UL * 60UL * 1000UL)
#define WATER_NV_SAVE_PULSE_COUNT           30

/* Report PresentValue when it moves by 0.5 liters, at most every 10 s and
 * at least every hour. A 60 s tick flushes a change that was suppressed by
 * the minimum interval.
 */
#define WATER_REPORT_MIN_INTERVAL_S         10
#define WATER_REPORT_MAX_INTERVAL_S         3600
#define WATER_REPORT_TICK_MS                60000

/* Simple Metering (0x0702) is reported by the application, not by
 * bdb_Reporting: CurrentSummationDelivered is a 48-bit integer and
 * BDBREPORTING_MAX_ANALOG_ATTR_SIZE (4) would truncate its reports.
 *
 * The attribute carries millilitres; Multiplier 1 and Divisor 1000 with
 * UnitOfMeasure 0x07 (litres) turn 12500 into 12.5 L. SummationFormatting
 * 0xFB means three digits right of the decimal point and suppress leading
 * zeros. MeteringDeviceType 0x02 is water.
 */
#define WATER_METER_UOM_LITERS              0x07
#define WATER_METER_DEVICE_TYPE_WATER       0x02
#define WATER_METER_SUMMATION_FORMATTING    0xFB
#define WATER_METER_MULTIPLIER              1UL
#define WATER_METER_DIVISOR                 1000UL
#define WATER_METER_COORD_ENDPOINT          1
#define WATER_METER_REPORT_MIN_MS           10000UL
/* Heartbeat: refresh both totals even when no pulse arrives. Kept short
 * so that Home Assistant recovers the values after a restart or a
 * re-interview without waiting for a full hour.
 */
#define WATER_METER_REPORT_MAX_MS           300000UL

/* End-device poll period. The radio stays off between polls. */
#define WATER_POLL_RATE_MS                  60000

/* During the post-reset diagnostic window and while pairing, poll the
 * parent once per second. A sleeping end device is only reachable while
 * it polls, and ZHA's attribute reads during an interview time out if
 * the first request lands between two 60 s polls.
 */
#define WATER_POLL_RATE_FAST_MS             1000

/* Keep the device awake for a diagnostic window after reset, so it can
 * be re-interviewed or reprogrammed without waiting for a sleep cycle.
 * The window is long enough to start "Reconfigure device" in ZHA.
 * Pairing uses the same non-blocking hold mechanism.
 */
#define WATER_DIAG_AWAKE_MS                 180000UL
#define WATER_PAIR_AWAKE_MS                 180000UL

/* Battery measurement. CC2530 VDD/3 channel, internal 1.15 V reference.
 * HalAdcRead() returns a signed 16-bit ADC value shifted right by 4 for
 * 12-bit resolution, so the positive full scale is 2047, not 4095.
 * VDD(mV) = raw * 3 * 1150 / 2047.
 */
#define WATER_BATTERY_ADC_SAMPLES           4
#define WATER_ADC_VREF_MV                   1150UL
#define WATER_ADC_FULL_SCALE                2047UL
#define WATER_BATTERY_MIN_MV                2000UL
#define WATER_BATTERY_MAX_MV                3000UL
#define WATER_BATTERY_FIRST_MS              5000UL
#define WATER_BATTERY_PERIOD_MS             (6UL * 60UL * 60UL * 1000UL)

/* Measurement scheduling.
 *
 * A measurement is a short OSAL-timer session, never a blocking delay.
 * The device is held awake for the 200 ms settle time so that the ADC
 * really runs 200 ms after the PM2 wake-up instead of being taken right
 * after the wake. Four series of four conversions are averaged one by
 * one, spaced by 50 ms, and the final value is the median of the four
 * series averages: a single disturbed series does not move the result.
 *
 * WATER_BATTERY_DEFER_MAX_MS bounds the postponement caused by recent
 * radio activity or a pending report. It never overrides the mandatory
 * "no measurement during or right after an NV write" rule.
 *
 * WATER_BATTERY_SPREAD_MAX_PCT is an additional sanity threshold, not a
 * CC2530 datasheet limit: if the two middle series differ by more than
 * this percentage, the whole measurement is considered unstable and the
 * attributes keep their previous value.
 */
#define WATER_EVT_BATTERY_STEP              0x0008

#define WATER_BATTERY_SETTLE_MS             200UL
#define WATER_BATTERY_SERIES                4
#define WATER_BATTERY_SERIES_GAP_MS         50UL
#define WATER_BATTERY_DEFER_MAX_MS          2000UL
#define WATER_BATTERY_NV_GUARD_MS           500UL
#define WATER_BATTERY_RADIO_GUARD_MS        300UL
#define WATER_BATTERY_SPREAD_MAX_PCT        15UL
#define WATER_BATTERY_VALID_MIN_MV          1500UL
#define WATER_BATTERY_VALID_MAX_MV          3600UL

#define WATER_BATTERY_REPORT_MIN_S          3600
#define WATER_BATTERY_REPORT_MAX_S          43200

/* Application NV items (range 0x0401 - 0x0FFF).
 * v2 records (0x0413/0x0414) store exact uint48 millilitre sums.
 * v1 records (0x0410/0x0411) are read only for migration and are not deleted.
 */
#define WATER_NV_ID_A                       0x0413
#define WATER_NV_ID_B                       0x0414
#define WATER_NV_V1_ID_A                    0x0410
#define WATER_NV_V1_ID_B                    0x0411
#define WATER_NV_ID_CFG_VER                 0x0412

/* Bump this when the reporting configuration must be rebuilt.
 * 4 = two Analog Input endpoints plus the Power Configuration battery
 * attributes on endpoint 8.
 */
#define WATER_REPORT_CFG_VERSION            4

#define WATER_NV_MAGIC                      0x57415452UL  /* "WATR" */
#define WATER_NV_VERSION                    2
#define WATER_NV_RECORD_SIZE                40

#define WATER_NV_OFF_MAGIC                  0
#define WATER_NV_OFF_VERSION                4
#define WATER_NV_OFF_SEQ                    6
#define WATER_NV_OFF_COLD_PULSES            10
#define WATER_NV_OFF_HOT_PULSES             14
#define WATER_NV_OFF_COLD_SUM               18
#define WATER_NV_OFF_HOT_SUM                24
#define WATER_NV_OFF_COLD_K                 30
#define WATER_NV_OFF_HOT_K                  34
#define WATER_NV_OFF_CRC                    38

/* Legacy v1 layout, read only for migration. seq (6..9) overlapped
 * coldPulses (8..11) in v1; keep the old offsets to read stored records.
 */
#define WATER_NV_V1_VERSION                 1
#define WATER_NV_V1_RECORD_SIZE             34

#define WATER_NV_V1_OFF_MAGIC               0
#define WATER_NV_V1_OFF_VERSION             4
#define WATER_NV_V1_OFF_SEQ                 6
#define WATER_NV_V1_OFF_COLD_PULSES         8
#define WATER_NV_V1_OFF_HOT_PULSES          12
#define WATER_NV_V1_OFF_COLD_TOTAL          16
#define WATER_NV_V1_OFF_HOT_TOTAL           20
#define WATER_NV_V1_OFF_COLD_K              24
#define WATER_NV_V1_OFF_HOT_K               28
#define WATER_NV_V1_OFF_CRC                 32

/*********************************************************************
 * MACROS
 */
/*********************************************************************
 * TYPEDEFS
 */

/*********************************************************************
 * VARIABLES
 */

// Added to include ZLL Target functionality
#if defined ( BDB_TL_INITIATOR ) || defined ( BDB_TL_TARGET )
  extern bdbTLDeviceInfo_t tlGenericApp_DeviceInfo;
#endif

extern SimpleDescriptionFormat_t zclGenericApp_SimpleDescCold;
extern SimpleDescriptionFormat_t zclGenericApp_SimpleDescHot;

extern CONST zclCommandRec_t zclGenericApp_Cmds[];

extern CONST uint8 zclCmdsArraySize;

// attribute lists
extern CONST zclAttrRec_t zclGenericApp_AttrsCold[];
extern CONST zclAttrRec_t zclGenericApp_AttrsHot[];
extern CONST uint8 zclGenericApp_NumAttributesCold;
extern CONST uint8 zclGenericApp_NumAttributesHot;

// Identify attributes
extern uint16 zclGenericApp_IdentifyTimeCold;
extern uint16 zclGenericApp_IdentifyTimeHot;
extern uint8  zclGenericApp_IdentifyCommissionState;

// Analog Input Basic attributes
extern uint8 zclGenericApp_ColdOutOfService;
extern uint8 zclGenericApp_HotOutOfService;
extern uint8 zclGenericApp_ColdStatusFlag;
extern uint8 zclGenericApp_HotStatusFlag;

/* Power Configuration (EP8 only). */
extern uint8 zclGenericApp_BatteryVoltage;
extern uint8 zclGenericApp_BatteryPercentage;

// Persistent water meter state
extern uint32 waterMeter_ColdPulses;
extern uint32 waterMeter_HotPulses;
extern float  waterMeter_ColdTotalLiters;
extern float  waterMeter_HotTotalLiters;
extern float  waterMeter_ColdLitersPerPulse;
extern float  waterMeter_HotLitersPerPulse;

/* Simple Metering cluster attributes. The summation is a little-endian
 * uint48 in millilitres, ready for the ZCL raw 6-byte serialization.
 */
extern uint8  waterMeter_ColdSummation[6];
extern uint8  waterMeter_HotSummation[6];
extern uint8  waterMeter_MeterStatus;
extern uint8  waterMeter_MeterUom;
extern uint32 waterMeter_MeterMultiplier;
extern uint32 waterMeter_MeterDivisor;
extern uint8  waterMeter_MeterSummFmt;
extern uint8  waterMeter_MeterDeviceType;

/*********************************************************************
 * FUNCTIONS
 */

 /*
  * Initialization for the task
  */
extern void zclGenericApp_Init( byte task_id );

/*
 *  Event Process for the task
 */
extern UINT16 zclGenericApp_event_loop( byte task_id, UINT16 events );

/*
 *  Reset all writable attributes to their default values.
 */
extern void zclGenericApp_ResetAttributesToDefaultValues(void);


/*********************************************************************
*********************************************************************/

#ifdef __cplusplus
}
#endif

#endif /* ZCL_GENERICAPP_H */
