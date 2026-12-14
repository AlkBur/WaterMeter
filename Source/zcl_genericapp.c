/**************************************************************************************************
  Filename:       zcl_genericapp.c
  Revised:        $Date: 2014-10-24 16:04:46 -0700 (Fri, 24 Oct 2014) $
  Revision:       $Revision: 40796 $


  Description:    Zigbee Cluster Library - sample device application.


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

/*********************************************************************
  This application is a two-channel pulse water meter.

  Cold water pulse input: P0.4
  Hot  water pulse input: P1.4
*********************************************************************/

/*********************************************************************
 * INCLUDES
 */
#include "ZComDef.h"
#include "OSAL.h"
#include "OSAL_Nv.h"
#include "OSAL_PwrMgr.h"
#include "AF.h"
#include "ZDApp.h"
#include "ZDObject.h"
#include "MT_SYS.h"

#include "nwk_util.h"

#include "zcl.h"
#include "zcl_general.h"
#include "zcl_ha.h"
#include "zcl_genericapp.h"

#include "bdb.h"
#include "bdb_interface.h"
#include "gp_interface.h"

#ifdef BDB_REPORTING
#include "bdb_Reporting.h"
#endif

#if defined ( INTER_PAN )
#if defined ( BDB_TL_INITIATOR )
  #include "bdb_touchlink_initiator.h"
#endif // BDB_TL_INITIATOR
#if defined ( BDB_TL_TARGET )
  #include "bdb_touchlink_target.h"
#endif // BDB_TL_TARGET
#endif // INTER_PAN

#if defined ( BDB_TL_INITIATOR ) || defined ( BDB_TL_TARGET )
  #include "bdb_touchlink.h"
#endif

#include "onboard.h"

/* HAL */
#include "hal_adc.h"
#include "hal_lcd.h"
#include "hal_led.h"
#include "hal_key.h"

/*********************************************************************
 * MACROS
 */


/*********************************************************************
 * CONSTANTS
 */


/*********************************************************************
 * TYPEDEFS
 */

/*********************************************************************
 * GLOBAL VARIABLES
 */
byte zclGenericApp_TaskID;


/*********************************************************************
 * GLOBAL FUNCTIONS
 */

/*********************************************************************
 * LOCAL VARIABLES
 */

uint8 giGenAppScreenMode = GENERIC_MAINMODE;   // display the main screen mode first

uint8 gPermitDuration = 0;    // permit joining default to disabled

devStates_t zclGenericApp_NwkState = DEV_INIT;

/* Persistent water meter state. The exact uint48 millilitre summation is
 * primary; waterMeter_*TotalLiters is the float32 PresentValue representation
 * derived from it.
 */
uint32 waterMeter_ColdPulses;
uint32 waterMeter_HotPulses;
float  waterMeter_ColdTotalLiters;
float  waterMeter_HotTotalLiters;
float  waterMeter_ColdLitersPerPulse;
float  waterMeter_HotLitersPerPulse;

/* Simple Metering (0x0702) attributes. The summation is a little-endian
 * uint48 in millilitres, so 12500 means 12.5 L after the 1/1000 divisor.
 */
uint8  waterMeter_ColdSummation[6];
uint8  waterMeter_HotSummation[6];
uint8  waterMeter_MeterStatus;
uint8  waterMeter_MeterUom;
uint32 waterMeter_MeterMultiplier;
uint32 waterMeter_MeterDivisor;
uint8  waterMeter_MeterSummFmt;
uint8  waterMeter_MeterDeviceType;

static uint32 waterMeter_LastMeterReportMs;
static uint8  waterMeter_MeterReportPending;
static uint8  waterMeter_MeterTransSeq;

/* Pulse capture state. The ISR only sets a per-channel bit in the mask;
 * every state transition happens in the ZCL task.
 */
static volatile uint8 waterMeter_IsrMask;

typedef enum
{
  WATER_STATE_ARMED = 0,   /* interrupt enabled, waiting for a falling edge */
  WATER_STATE_CONFIRM,     /* 2 ms sampling of a closed contact */
  WATER_STATE_RELEASE      /* waiting for the contact to open */
} waterMeter_State_t;

static uint8  waterMeter_State[WATER_NUM_CHANNELS];
static uint16 waterMeter_CloseShift[WATER_NUM_CHANNELS];
static uint16 waterMeter_ConfirmSamples[WATER_NUM_CHANNELS];
static uint8  waterMeter_ReleaseHigh[WATER_NUM_CHANNELS];
static uint32 waterMeter_ReleaseStartMs[WATER_NUM_CHANNELS];
static uint32 waterMeter_ReleaseNextMs[WATER_NUM_CHANNELS];
static uint8  waterMeter_ConfirmTimerActive;
static uint8  waterMeter_PairReleaseTicks;

/* Temporary field diagnostics. RAM only: never written to NV and never
 * reported over Zigbee. Inspect them with the IAR debugger while tuning.
 *
 *   IsrCount[ch]          falling edges seen by the pin ISR
 *   RejectCount[ch]       closures rejected inside the confirm window
 *   ReleaseResetCount[ch] HIGH streaks broken by a LOW sample
 *   BootClosedCount       boots with a closed contact (not counted)
 *   LastConfirmMs[ch]     last confirm window, ms
 *   MaxConfirmMs[ch]      worst confirm window, ms
 */
static volatile uint16 waterMeter_IsrCount[WATER_NUM_CHANNELS];
static volatile uint16 waterMeter_RejectCount[WATER_NUM_CHANNELS];
static volatile uint16 waterMeter_ReleaseResetCount[WATER_NUM_CHANNELS];
static uint16 waterMeter_BootClosedCount;
static uint32 waterMeter_ConfirmStartMs[WATER_NUM_CHANNELS];
static volatile uint16 waterMeter_LastConfirmMs[WATER_NUM_CHANNELS];
static volatile uint16 waterMeter_MaxConfirmMs[WATER_NUM_CHANNELS];

/* NV bookkeeping. */
static uint8  waterMeter_NvDirty;
static uint32 waterMeter_NvSeq;
static uint16 waterMeter_NvNewestId;
static uint32 waterMeter_PulsesSinceSave;
static uint32 waterMeter_LastSaveMs;
static uint8  waterMeter_NvWriteActive;
static uint8  waterMeter_LowVoltSavePending;

/* Non-blocking sleep holds. The device stays awake until both the boot
 * diagnostic window and an active pairing window have expired.
 */
static uint32 waterMeter_DiagUntil;
static uint32 waterMeter_PairUntil;
static uint8  waterMeter_SleepHeld;
static uint8  waterMeter_DiagWindow;
static uint8  waterMeter_PairWindow;

/* Battery measurement session. The measurement is split into OSAL steps
 * so that no blocking delay is used between the settle time and the four
 * conversion series.
 */
#define WATER_BATT_IDLE                     0
#define WATER_BATT_SETTLE                   1
#define WATER_BATT_SAMPLE                   2

static uint8  waterMeter_BattState = WATER_BATT_IDLE;
static uint8  waterMeter_BattSeries;
static uint16 waterMeter_BattAvg[WATER_BATTERY_SERIES];
static uint32 waterMeter_BattStartMs;

/* Activity markers used to keep the ADC away from a busy radio or from
 * a flash write. AF_DATA_CONFIRM_CMD and ZCL_INCOMING_MSG are only
 * application-level hints: they are additional protection, not a
 * guarantee that the MAC is idle. The NV exclusion is mandatory.
 */
static uint32 waterMeter_LastNvMs;
static uint32 waterMeter_LastRadioMs;

static uint8  waterMeter_BatteryPending;

/*********************************************************************
 * LOCAL FUNCTIONS
 */
static void zclGenericApp_HandleKeys( byte shift, byte keys );
static void zclGenericApp_BasicResetCB( void );
static void zclGenericApp_ProcessIdentifyTimeChange( uint8 endpoint );
static void zclGenericApp_BindNotification( bdbBindNotificationData_t *data );
#if ( defined ( BDB_TL_TARGET ) && (BDB_TOUCHLINK_CAPABILITY_ENABLED == TRUE) )
static void zclGenericApp_ProcessTouchlinkTargetEnable( uint8 enable );
#endif

static void zclGenericApp_ProcessCommissioningStatus(bdbCommissioningModeMsg_t *bdbCommissioningModeMsg);

// app display functions
static void zclGenericApp_LcdDisplayUpdate( void );
#ifdef LCD_SUPPORTED
static void zclGenericApp_LcdDisplayMainMode( void );
static void zclGenericApp_LcdDisplayHelpMode( void );
#endif

// Functions to process ZCL Foundation incoming Command/Response messages
static void zclGenericApp_ProcessIncomingMsg( zclIncomingMsg_t *msg );
#ifdef ZCL_READ
static uint8 zclGenericApp_ProcessInReadRspCmd( zclIncomingMsg_t *pInMsg );
#endif
#ifdef ZCL_WRITE
static uint8 zclGenericApp_ProcessInWriteRspCmd( zclIncomingMsg_t *pInMsg );
#endif
static uint8 zclGenericApp_ProcessInDefaultRspCmd( zclIncomingMsg_t *pInMsg );
#ifdef ZCL_DISCOVER
static uint8 zclGenericApp_ProcessInDiscCmdsRspCmd( zclIncomingMsg_t *pInMsg );
static uint8 zclGenericApp_ProcessInDiscAttrsRspCmd( zclIncomingMsg_t *pInMsg );
static uint8 zclGenericApp_ProcessInDiscAttrsExtRspCmd( zclIncomingMsg_t *pInMsg );
#endif

static void zclSampleApp_BatteryWarningCB( uint8 voltLevel);

/* Water meter local functions. */
static void waterMeter_GpioInit( void );
static void waterMeter_SleepHoldInit( void );
static void waterMeter_SleepHoldUpdate( void );
static uint8 waterMeter_DiagWindowActive( uint32 now );
static uint8 waterMeter_PairWindowActive( uint32 now );
static uint8 waterMeter_BatteryGate( uint32 now, uint8 ignoreTemporary );
static void waterMeter_BatteryRequest( void );
static void waterMeter_BatteryStep( void );
static void waterMeter_BatteryFinish( void );
static void waterMeter_CountPulse( uint8 channel );
static uint8 waterMeter_PinIsLow( uint8 channel );
static void waterMeter_EnablePinIrq( uint8 channel );
static void waterMeter_DisablePinIrq( uint8 channel );
static void waterMeter_ClearPinFlag( uint8 channel );
static uint8 waterMeter_TryArmChannel( uint8 channel );
static void waterMeter_StartConfirmTimer( void );
static void waterMeter_ScheduleReleaseTimer( void );
static uint32 waterMeter_ReleasePeriodMs( uint8 channel, uint32 now );
static void waterMeter_ProcessConfirm( void );
static void waterMeter_ProcessRelease( void );
static void waterMeter_ProcessReleaseSample( uint8 channel, uint32 now );
static void waterMeter_ProcessPairButton( void );
static void waterMeter_ProcessPairRelease( void );
static void zclGenericApp_StartPairing( void );
static uint8 zclGenericApp_IsOnNetwork( void );
static void zclGenericApp_EnsureBindings( void );
static void waterMeter_ReportCfgMigrate( void );

static uint16 waterMeter_Crc16( const uint8 *data, uint16 len );
static void   waterMeter_PutU32( uint8 *p, uint32 v );
static uint32 waterMeter_GetU32( const uint8 *p );
static void   waterMeter_PutF32( uint8 *p, float f );
static float  waterMeter_GetF32( const uint8 *p );
static uint8  waterMeter_RecordValidV2( const uint8 *buf, uint32 *seq );
static uint8  waterMeter_RecordValidV1( const uint8 *buf, uint32 *seq );
static void   waterMeter_ApplyV2Record( const uint8 *buf );
static void   waterMeter_ApplyV1Record( const uint8 *buf );
static void   waterMeter_NvLoad( void );
static void   waterMeter_NvSave( uint8 force );
static uint8  waterMeter_FloatFiniteNonNeg( float value );
static float  waterMeter_U48ToFloatLiters( const uint8 *sum );
static void   waterMeter_U48AddSat( uint8 *sum, uint32 addMl );
static uint8  waterMeter_FloatLitersToU48Ml( float value, uint8 *sum );
static void   waterMeter_FloatLitersToU48MlClamped( float value, uint8 *sum );

#ifdef BDB_REPORTING
static uint8  waterMeter_SendMeteringReport( uint8 channel );
#endif
static void   waterMeter_MarkMeterReport( uint8 channel );

/* Resolution read/write callbacks (one per endpoint because the SDK
 * callback signature has no endpoint parameter).
 */
static ZStatus_t zclGenericApp_ColdResolutionCB( uint16 clusterId, uint16 attrId,
                                                 uint8 oper, uint8 *pValue, uint16 *pLen );
static ZStatus_t zclGenericApp_HotResolutionCB( uint16 clusterId, uint16 attrId,
                                                uint8 oper, uint8 *pValue, uint16 *pLen );
static uint8 zclGenericApp_ValidateWrite( zclAttrRec_t *pAttr, zclWriteRec_t *pWriteRec );

/*********************************************************************
 * STATUS STRINGS
 */
#ifdef LCD_SUPPORTED
const char sDeviceName[]   = "  Water Meter";
const char sClearLine[]    = " ";
const char sSwGenericApp[]      = "SW1:WATER";  // GENERICAPP_TODO
const char sSwBDBMode[]     = "SW2: Start BDB";
char sSwHelp[]             = "SW4: Help       ";  // last character is * if NWK open
#endif

/*********************************************************************
 * ZCL General Profile Callback table
 */
static zclGeneral_AppCallbacks_t zclGenericApp_CmdCallbacks =
{
  zclGenericApp_BasicResetCB,             // Basic Cluster Reset command
  NULL,                                   // Identify Trigger Effect command
  NULL,                                   // On/Off cluster commands
  NULL,                                   // On/Off cluster enhanced command Off with Effect
  NULL,                                   // On/Off cluster enhanced command On with Recall Global Scene
  NULL,                                   // On/Off cluster enhanced command On with Timed Off
#ifdef ZCL_LEVEL_CTRL
  NULL,                                   // Level Control Move to Level command
  NULL,                                   // Level Control Move command
  NULL,                                   // Level Control Step command
  NULL,                                   // Level Control Stop command
#endif
#ifdef ZCL_GROUPS
  NULL,                                   // Group Response commands
#endif
#ifdef ZCL_SCENES
  NULL,                                   // Scene Store Request command
  NULL,                                   // Scene Recall Request command
  NULL,                                   // Scene Response command
#endif
#ifdef ZCL_ALARMS
  NULL,                                   // Alarm (Response) commands
#endif
#ifdef SE_UK_EXT
  NULL,                                   // Get Event Log command
  NULL,                                   // Publish Event Log command
#endif
  NULL,                                   // RSSI Location command
  NULL                                    // RSSI Location Response command
};

/*********************************************************************
 * @fn      waterMeter_Crc16
 *
 * @brief   CRC-16/CCITT-FALSE (init 0xFFFF, polynomial 0x1021).
 */
static uint16 waterMeter_Crc16( const uint8 *data, uint16 len )
{
  uint16 crc = 0xFFFF;
  uint16 i;
  uint8  bit;

  for ( i = 0; i < len; i++ )
  {
    crc ^= (uint16)data[i] << 8;

    for ( bit = 0; bit < 8; bit++ )
    {
      if ( crc & 0x8000 )
      {
        crc = (uint16)((crc << 1) ^ 0x1021);
      }
      else
      {
        crc = (uint16)(crc << 1);
      }
    }
  }

  return crc;
}

static void waterMeter_PutU32( uint8 *p, uint32 v )
{
  p[0] = (uint8)(v);
  p[1] = (uint8)(v >> 8);
  p[2] = (uint8)(v >> 16);
  p[3] = (uint8)(v >> 24);
}

static uint32 waterMeter_GetU32( const uint8 *p )
{
  return ((uint32)p[0]) |
         ((uint32)p[1] << 8) |
         ((uint32)p[2] << 16) |
         ((uint32)p[3] << 24);
}

static void waterMeter_PutF32( uint8 *p, float f )
{
  uint32 v;

  osal_memcpy( &v, &f, sizeof(v) );
  waterMeter_PutU32( p, v );
}

static float waterMeter_GetF32( const uint8 *p )
{
  uint32 v;
  float  f;

  v = waterMeter_GetU32( p );
  osal_memcpy( &f, &v, sizeof(f) );
  return f;
}

static uint8 waterMeter_FloatFiniteNonNeg( float value )
{
  union
  {
    float  f;
    uint32 u;
  } v;

  v.f = value;
  if ( (v.u & 0x80000000UL) != 0 )
  {
    return FALSE;   /* negative or -0.0 */
  }
  if ( (v.u & 0x7F800000UL) == 0x7F800000UL )
  {
    return FALSE;   /* NaN or infinity */
  }
  return TRUE;
}

static float waterMeter_U48ToFloatLiters( const uint8 *sum )
{
  uint16 w0, w1, w2;
  float  ml;

  w0 = (uint16)sum[0] | ((uint16)sum[1] << 8);
  w1 = (uint16)sum[2] | ((uint16)sum[3] << 8);
  w2 = (uint16)sum[4] | ((uint16)sum[5] << 8);
  ml = (float)w2 * 4294967296.0f + (float)w1 * 65536.0f + (float)w0;
  return ml / 1000.0f;
}

static void waterMeter_U48AddSat( uint8 *sum, uint32 addMl )
{
  uint32 w0, w1, w2;
  uint32 t, carry;

  w0 = (uint32)sum[0] | ((uint32)sum[1] << 8);
  w1 = (uint32)sum[2] | ((uint32)sum[3] << 8);
  w2 = (uint32)sum[4] | ((uint32)sum[5] << 8);

  t = w0 + (addMl & 0xFFFFUL);
  w0 = t & 0xFFFFUL;
  carry = t >> 16;
  t = w1 + ((addMl >> 16) & 0xFFFFUL) + carry;
  w1 = t & 0xFFFFUL;
  carry = t >> 16;
  t = w2 + carry;
  if ( t > 0xFFFFUL )
  {
    w0 = 0xFFFFUL;
    w1 = 0xFFFFUL;
    w2 = 0xFFFFUL;
  }
  else
  {
    w2 = t;
  }

  sum[0] = (uint8)w0;
  sum[1] = (uint8)(w0 >> 8);
  sum[2] = (uint8)w1;
  sum[3] = (uint8)(w1 >> 8);
  sum[4] = (uint8)w2;
  sum[5] = (uint8)(w2 >> 8);
}

/* Convert float litres to a uint48 millilitre sum.
 * Returns TRUE on success; FALSE for NaN/Inf, negative values or overflow.
 * Rounding is to the nearest millilitre of the float32 value.
 */
static uint8 waterMeter_FloatLitersToU48Ml( float value, uint8 *sum )
{
  float  scaled;
  float  rem;
  float  frac;
  uint32 hi, lo, extra;
  uint32 t0, t1;
  uint32 p0, p1, p2;

  if ( !waterMeter_FloatFiniteNonNeg( value ) )
  {
    return FALSE;
  }

  scaled = value / 4294967296.0f;
  if ( scaled >= 66.0f )
  {
    return FALSE;
  }
  hi = (uint32)scaled;
  rem = value - ((float)hi * 4294967296.0f);
  if ( rem >= 4294967296.0f )
  {
    return FALSE;
  }
  lo = (uint32)rem;
  frac = rem - (float)lo;
  if ( frac < 0.0f )
  {
    frac = 0.0f;
  }
  extra = (uint32)(frac * 1000.0f + 0.5f);

  /* lo * 1000 as three 16-bit limbs */
  t0 = (lo & 0xFFFFUL) * 1000UL;
  t1 = (lo >> 16) * 1000UL;
  p0 = t0 & 0xFFFFUL;
  p1 = (t0 >> 16) + (t1 & 0xFFFFUL);
  p2 = (t1 >> 16) + (p1 >> 16);
  p1 &= 0xFFFFUL;

  /* litres above 2^32 contribute hi * 1000 to the high limb */
  p2 += hi * 1000UL;
  if ( p2 > 0xFFFFUL )
  {
    return FALSE;
  }

  p0 += extra;
  if ( p0 > 0xFFFFUL )
  {
    p0 &= 0xFFFFUL;
    p1++;
    if ( p1 > 0xFFFFUL )
    {
      p1 &= 0xFFFFUL;
      p2++;
      if ( p2 > 0xFFFFUL )
      {
        return FALSE;
      }
    }
  }

  sum[0] = (uint8)p0;
  sum[1] = (uint8)(p0 >> 8);
  sum[2] = (uint8)p1;
  sum[3] = (uint8)(p1 >> 8);
  sum[4] = (uint8)p2;
  sum[5] = (uint8)(p2 >> 8);
  return TRUE;
}

static void waterMeter_FloatLitersToU48MlClamped( float value, uint8 *sum )
{
  if ( !waterMeter_FloatFiniteNonNeg( value ) )
  {
    osal_memset( sum, 0, 6 );
  }
  else if ( !waterMeter_FloatLitersToU48Ml( value, sum ) )
  {
    osal_memset( sum, 0xFF, 6 );
  }
}

static uint8 waterMeter_NvCrcValid( const uint8 *buf, uint16 len )
{
  uint16 crc;

  crc = (uint16)buf[len] | ((uint16)buf[len + 1] << 8);
  return ( crc == waterMeter_Crc16( buf, len ) ) ? TRUE : FALSE;
}

static uint8 waterMeter_NvKValid( const uint8 *buf, uint16 offColdK, uint16 offHotK )
{
  float kCold;
  float kHot;

  kCold = waterMeter_GetF32( buf + offColdK );
  kHot  = waterMeter_GetF32( buf + offHotK );
  if ( !(kCold > 0.0f && kCold <= WATER_LITERS_PER_PULSE_MAX) ||
       !(kHot  > 0.0f && kHot  <= WATER_LITERS_PER_PULSE_MAX) )
  {
    return FALSE;
  }
  return TRUE;
}

static uint8 waterMeter_RecordValidV2( const uint8 *buf, uint32 *seq )
{
  uint16 version;

  if ( waterMeter_GetU32( buf + WATER_NV_OFF_MAGIC ) != WATER_NV_MAGIC )
  {
    return FALSE;
  }
  version = (uint16)buf[WATER_NV_OFF_VERSION] |
            ((uint16)buf[WATER_NV_OFF_VERSION + 1] << 8);
  if ( version != WATER_NV_VERSION )
  {
    return FALSE;
  }
  if ( !waterMeter_NvCrcValid( buf, WATER_NV_OFF_CRC ) )
  {
    return FALSE;
  }
  if ( !waterMeter_NvKValid( buf, WATER_NV_OFF_COLD_K, WATER_NV_OFF_HOT_K ) )
  {
    return FALSE;
  }

  *seq = waterMeter_GetU32( buf + WATER_NV_OFF_SEQ );
  return TRUE;
}

static uint8 waterMeter_RecordValidV1( const uint8 *buf, uint32 *seq )
{
  uint16 version;

  if ( waterMeter_GetU32( buf + WATER_NV_V1_OFF_MAGIC ) != WATER_NV_MAGIC )
  {
    return FALSE;
  }
  version = (uint16)buf[WATER_NV_V1_OFF_VERSION] |
            ((uint16)buf[WATER_NV_V1_OFF_VERSION + 1] << 8);
  if ( version != WATER_NV_V1_VERSION )
  {
    return FALSE;
  }
  if ( !waterMeter_NvCrcValid( buf, WATER_NV_V1_OFF_CRC ) )
  {
    return FALSE;
  }
  if ( !waterMeter_NvKValid( buf, WATER_NV_V1_OFF_COLD_K, WATER_NV_V1_OFF_HOT_K ) )
  {
    return FALSE;
  }

  /* Legacy read at offset 6, including the historical overlap with
   * coldPulses in the upper 16 bits. Kept only for v1 selection. */
  *seq = waterMeter_GetU32( buf + WATER_NV_V1_OFF_SEQ );
  return TRUE;
}

static void waterMeter_ApplyV2Record( const uint8 *buf )
{
  waterMeter_ColdPulses = waterMeter_GetU32( buf + WATER_NV_OFF_COLD_PULSES );
  waterMeter_HotPulses  = waterMeter_GetU32( buf + WATER_NV_OFF_HOT_PULSES );
  osal_memcpy( waterMeter_ColdSummation, buf + WATER_NV_OFF_COLD_SUM, 6 );
  osal_memcpy( waterMeter_HotSummation,  buf + WATER_NV_OFF_HOT_SUM,  6 );
  waterMeter_ColdLitersPerPulse = waterMeter_GetF32( buf + WATER_NV_OFF_COLD_K );
  waterMeter_HotLitersPerPulse  = waterMeter_GetF32( buf + WATER_NV_OFF_HOT_K );
  waterMeter_ColdTotalLiters = waterMeter_U48ToFloatLiters( waterMeter_ColdSummation );
  waterMeter_HotTotalLiters  = waterMeter_U48ToFloatLiters( waterMeter_HotSummation );
}

static void waterMeter_ApplyV1Record( const uint8 *buf )
{
  float coldTotal;
  float hotTotal;

  coldTotal = waterMeter_GetF32( buf + WATER_NV_V1_OFF_COLD_TOTAL );
  hotTotal  = waterMeter_GetF32( buf + WATER_NV_V1_OFF_HOT_TOTAL );

  waterMeter_ColdPulses = waterMeter_GetU32( buf + WATER_NV_V1_OFF_COLD_PULSES );
  waterMeter_HotPulses  = waterMeter_GetU32( buf + WATER_NV_V1_OFF_HOT_PULSES );
  waterMeter_ColdLitersPerPulse = waterMeter_GetF32( buf + WATER_NV_V1_OFF_COLD_K );
  waterMeter_HotLitersPerPulse  = waterMeter_GetF32( buf + WATER_NV_V1_OFF_HOT_K );

  waterMeter_FloatLitersToU48MlClamped( coldTotal, waterMeter_ColdSummation );
  waterMeter_FloatLitersToU48MlClamped( hotTotal,  waterMeter_HotSummation );
  waterMeter_ColdTotalLiters = waterMeter_U48ToFloatLiters( waterMeter_ColdSummation );
  waterMeter_HotTotalLiters  = waterMeter_U48ToFloatLiters( waterMeter_HotSummation );
}

static void waterMeter_NvLoad( void )
{
  uint8  bufA2[WATER_NV_RECORD_SIZE];
  uint8  bufB2[WATER_NV_RECORD_SIZE];
  uint8  bufA1[WATER_NV_V1_RECORD_SIZE];
  uint8  bufB1[WATER_NV_V1_RECORD_SIZE];
  uint8  okA2 = FALSE;
  uint8  okB2 = FALSE;
  uint8  okA1 = FALSE;
  uint8  okB1 = FALSE;
  uint8  applied = FALSE;
  uint8  migratedV1 = FALSE;
  uint32 seqA2 = 0;
  uint32 seqB2 = 0;
  uint32 seqA1 = 0;
  uint32 seqB1 = 0;

  (void)osal_nv_item_init( WATER_NV_ID_A, WATER_NV_RECORD_SIZE, NULL );
  (void)osal_nv_item_init( WATER_NV_ID_B, WATER_NV_RECORD_SIZE, NULL );
  (void)osal_nv_item_init( WATER_NV_V1_ID_A, WATER_NV_V1_RECORD_SIZE, NULL );
  (void)osal_nv_item_init( WATER_NV_V1_ID_B, WATER_NV_V1_RECORD_SIZE, NULL );

  if ( (osal_nv_item_len( WATER_NV_ID_A ) == WATER_NV_RECORD_SIZE) &&
       (osal_nv_read( WATER_NV_ID_A, 0, WATER_NV_RECORD_SIZE, bufA2 ) == SUCCESS) )
  {
    okA2 = waterMeter_RecordValidV2( bufA2, &seqA2 );
  }
  if ( (osal_nv_item_len( WATER_NV_ID_B ) == WATER_NV_RECORD_SIZE) &&
       (osal_nv_read( WATER_NV_ID_B, 0, WATER_NV_RECORD_SIZE, bufB2 ) == SUCCESS) )
  {
    okB2 = waterMeter_RecordValidV2( bufB2, &seqB2 );
  }

  if ( okA2 || okB2 )
  {
    /* v2 records take priority; v1 is never compared with v2. */
    if ( okA2 && okB2 )
    {
      if ( (int32)(seqA2 - seqB2) >= 0 )
      {
        waterMeter_ApplyV2Record( bufA2 );
        waterMeter_NvNewestId = WATER_NV_ID_A;
        waterMeter_NvSeq = seqA2;
      }
      else
      {
        waterMeter_ApplyV2Record( bufB2 );
        waterMeter_NvNewestId = WATER_NV_ID_B;
        waterMeter_NvSeq = seqB2;
      }
    }
    else if ( okA2 )
    {
      waterMeter_ApplyV2Record( bufA2 );
      waterMeter_NvNewestId = WATER_NV_ID_A;
      waterMeter_NvSeq = seqA2;
    }
    else
    {
      waterMeter_ApplyV2Record( bufB2 );
      waterMeter_NvNewestId = WATER_NV_ID_B;
      waterMeter_NvSeq = seqB2;
    }
    applied = TRUE;
  }
  else
  {
    if ( (osal_nv_item_len( WATER_NV_V1_ID_A ) == WATER_NV_V1_RECORD_SIZE) &&
         (osal_nv_read( WATER_NV_V1_ID_A, 0, WATER_NV_V1_RECORD_SIZE, bufA1 ) == SUCCESS) )
    {
      okA1 = waterMeter_RecordValidV1( bufA1, &seqA1 );
    }
    if ( (osal_nv_item_len( WATER_NV_V1_ID_B ) == WATER_NV_V1_RECORD_SIZE) &&
         (osal_nv_read( WATER_NV_V1_ID_B, 0, WATER_NV_V1_RECORD_SIZE, bufB1 ) == SUCCESS) )
    {
      okB1 = waterMeter_RecordValidV1( bufB1, &seqB1 );
    }

    if ( okA1 || okB1 )
    {
      /* Legacy selection rule (seqA >= seqB), only among v1 records. */
      if ( okA1 && (!okB1 || (seqA1 >= seqB1)) )
      {
        waterMeter_ApplyV1Record( bufA1 );
      }
      else
      {
        waterMeter_ApplyV1Record( bufB1 );
      }
      /* v1 seq is not compared with v2; start the v2 sequence fresh. */
      waterMeter_NvSeq = 0;
      waterMeter_NvNewestId = WATER_NV_ID_B; /* first v2 save writes A */
      migratedV1 = TRUE;
      applied = TRUE;
    }
  }

  if ( !applied )
  {
    /* First boot: zero volume and the default 10 litres per pulse. */
    waterMeter_ColdPulses         = 0;
    waterMeter_HotPulses          = 0;
    osal_memset( waterMeter_ColdSummation, 0, 6 );
    osal_memset( waterMeter_HotSummation, 0, 6 );
    waterMeter_ColdTotalLiters    = 0.0f;
    waterMeter_HotTotalLiters     = 0.0f;
    waterMeter_ColdLitersPerPulse = WATER_LITERS_PER_PULSE_DEFAULT;
    waterMeter_HotLitersPerPulse  = WATER_LITERS_PER_PULSE_DEFAULT;
    waterMeter_NvNewestId         = WATER_NV_ID_B;
    waterMeter_NvSeq              = 0;
  }

  waterMeter_NvDirty         = FALSE;
  waterMeter_PulsesSinceSave = 0;
  waterMeter_LastSaveMs      = osal_GetSystemClock();

  if ( migratedV1 )
  {
    waterMeter_NvDirty = TRUE;
    waterMeter_NvSave( TRUE );
  }
}

static void waterMeter_NvSave( uint8 force )
{
  uint8  buf[WATER_NV_RECORD_SIZE];
  uint16 id;
  uint16 crc;
  uint32 now;

  if ( (!waterMeter_NvDirty) && (!force) )
  {
    return;
  }

  now = osal_GetSystemClock();

  if ( !force )
  {
    /* Save at most every 15 minutes, or after 30 pulses. Do not wear the
     * flash on every pulse.
     */
    if ( (waterMeter_PulsesSinceSave < WATER_NV_SAVE_PULSE_COUNT) &&
         ((uint32)(now - waterMeter_LastSaveMs) < WATER_NV_SAVE_INTERVAL_MS) )
    {
      return;
    }
  }

  waterMeter_NvSeq++;

  osal_memset( buf, 0, sizeof(buf) );
  waterMeter_PutU32( buf + WATER_NV_OFF_MAGIC, WATER_NV_MAGIC );
  buf[WATER_NV_OFF_VERSION]     = (uint8)(WATER_NV_VERSION);
  buf[WATER_NV_OFF_VERSION + 1] = (uint8)(WATER_NV_VERSION >> 8);
  waterMeter_PutU32( buf + WATER_NV_OFF_SEQ, waterMeter_NvSeq );
  waterMeter_PutU32( buf + WATER_NV_OFF_COLD_PULSES, waterMeter_ColdPulses );
  waterMeter_PutU32( buf + WATER_NV_OFF_HOT_PULSES, waterMeter_HotPulses );
  osal_memcpy( buf + WATER_NV_OFF_COLD_SUM, waterMeter_ColdSummation, 6 );
  osal_memcpy( buf + WATER_NV_OFF_HOT_SUM, waterMeter_HotSummation, 6 );
  waterMeter_PutF32( buf + WATER_NV_OFF_COLD_K, waterMeter_ColdLitersPerPulse );
  waterMeter_PutF32( buf + WATER_NV_OFF_HOT_K, waterMeter_HotLitersPerPulse );

  crc = waterMeter_Crc16( buf, WATER_NV_OFF_CRC );
  buf[WATER_NV_OFF_CRC]     = (uint8)(crc);
  buf[WATER_NV_OFF_CRC + 1] = (uint8)(crc >> 8);

  /* Alternate A/B v2 slots. The inactive slot holds the older sequence. */
  id = (waterMeter_NvNewestId == WATER_NV_ID_A) ? WATER_NV_ID_B : WATER_NV_ID_A;

  /* osal_nv_write() calls OnBoard_CheckVoltage(), which can invoke the
   * low-voltage callback. Mark the write so that the callback does not
   * request another save from inside this one.
   */
  waterMeter_NvWriteActive = TRUE;

  if ( osal_nv_write( id, 0, WATER_NV_RECORD_SIZE, buf ) == SUCCESS )
  {
    waterMeter_NvNewestId      = id;
    waterMeter_NvDirty         = FALSE;
    waterMeter_PulsesSinceSave = 0;
    waterMeter_LastSaveMs      = now;
  }
  else
  {
    waterMeter_NvSeq--;
  }

  /* Keep the ADC away from the flash write and from the short period
   * right after it. OnBoard_CheckVoltage() inside osal_nv_write() also
   * performs an 8-bit conversion, so the settle time matters.
   */
  waterMeter_LastNvMs      = osal_GetSystemClock();
  waterMeter_NvWriteActive = FALSE;
}

/*********************************************************************
 * @fn      waterMeter_MarkMeterReport
 *
 * @brief   Queue a Metering report for one channel.
 */
static void waterMeter_MarkMeterReport( uint8 channel )
{
  waterMeter_MeterReportPending |=
      (channel == WATER_CH_COLD) ? WATER_CH_COLD_BIT : WATER_CH_HOT_BIT;

  osal_set_event( zclGenericApp_TaskID, WATER_EVT_METER_REPORT );
}

#ifdef BDB_REPORTING
/*********************************************************************
 * @fn      waterMeter_SendMeteringReport
 *
 * @brief   Send CurrentSummationDelivered for one endpoint. This uses
 *          the application report path because the attribute is 48 bits
 *          and does not fit the bdb_Reporting delta buffer.
 *
 * @return  TRUE if the report was handed to AF.
 */
static uint8 waterMeter_SendMeteringReport( uint8 channel )
{
  afAddrType_t    dstAddr;
  zclReportCmd_t *report;

  if ( !zclGenericApp_IsOnNetwork() )
  {
    return FALSE;
  }

  report = (zclReportCmd_t *)osal_mem_alloc( sizeof(zclReportCmd_t) +
                                             sizeof(zclReport_t) );
  if ( report == NULL )
  {
    return FALSE;
  }

  report->numAttr = 1;
  report->attrList[0].attrID   = ATTRID_SE_METERING_CURR_SUMM_DLVD;
  report->attrList[0].dataType = ZCL_DATATYPE_UINT48;
  report->attrList[0].attrData = (uint8 *)((channel == WATER_CH_COLD) ?
                                           waterMeter_ColdSummation :
                                           waterMeter_HotSummation);

  dstAddr.addrMode       = afAddr16Bit;
  dstAddr.addr.shortAddr = 0x0000;
  dstAddr.endPoint       = WATER_METER_COORD_ENDPOINT;
  dstAddr.panId          = 0;

  (void)zcl_SendReportCmd( (channel == WATER_CH_COLD) ?
                               GENERICAPP_ENDPOINT_COLD :
                               GENERICAPP_ENDPOINT_HOT,
                           &dstAddr, ZCL_CLUSTER_ID_SE_METERING, report,
                           ZCL_FRAME_SERVER_CLIENT_DIR, TRUE,
                           waterMeter_MeterTransSeq++ );

  /* The AF frame is queued now. Keep the battery ADC away from the
   * upcoming CSMA/transmission window.
   */
  waterMeter_LastRadioMs = osal_GetSystemClock();

  osal_mem_free( report );
  return TRUE;
}
#endif /* BDB_REPORTING */

/*********************************************************************
 * @fn      zclGenericApp_EnsureBindings
 *
 * @brief   Bind the Analog Input cluster of both endpoints to the
 *          coordinator (destination endpoint 1). bindAddEntry() does
 *          not persist the table, so write NV when a new entry is added.
 */
static void zclGenericApp_EnsureBindings( void )
{
  uint8 coordExt[Z_EXTADDR_LEN];
  uint8 i;
  uint8 added = FALSE;
  uint16 cluster = ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC;
  uint16 powerCluster = ZCL_CLUSTER_ID_GEN_POWER_CFG;
  zAddrType_t dstAddr;

  NLME_GetCoordExtAddr( coordExt );

  /* Not known yet; retry on the next state change. */
  for ( i = 0; i < Z_EXTADDR_LEN; i++ )
  {
    if ( coordExt[i] != 0 )
    {
      break;
    }
  }
  if ( i == Z_EXTADDR_LEN )
  {
    return;
  }

  dstAddr.addrMode = Addr64Bit;
  osal_memcpy( dstAddr.addr.extAddr, coordExt, Z_EXTADDR_LEN );

  if ( bindFind( GENERICAPP_ENDPOINT_COLD, cluster, 0 ) == NULL )
  {
    if ( bindAddEntry( GENERICAPP_ENDPOINT_COLD, &dstAddr, 1, 1, &cluster ) != NULL )
    {
      added = TRUE;
    }
  }

  if ( bindFind( GENERICAPP_ENDPOINT_COLD, powerCluster, 0 ) == NULL )
  {
    if ( bindAddEntry( GENERICAPP_ENDPOINT_COLD, &dstAddr, 1, 1, &powerCluster ) != NULL )
    {
      added = TRUE;
    }
  }

  if ( bindFind( GENERICAPP_ENDPOINT_HOT, cluster, 0 ) == NULL )
  {
    if ( bindAddEntry( GENERICAPP_ENDPOINT_HOT, &dstAddr, 1, 1, &cluster ) != NULL )
    {
      added = TRUE;
    }
  }

  if ( added )
  {
    BindWriteNV();
  }

#ifdef BDB_REPORTING
  /* Activate reporting for the cluster-endpoint entries that now have a
   * binding.
   */
  bdb_RepUpdateMarkBindings();
#endif
}

/*********************************************************************
 * @fn      waterMeter_ReportCfgMigrate
 *
 * @brief   Drop the SDK reporting configuration when its layout version
 *          changes. This is required when a second endpoint is added,
 *          because an existing NV record would otherwise keep only the
 *          old endpoint configuration.
 */
static void waterMeter_ReportCfgMigrate( void )
{
#ifdef BDB_REPORTING
  uint16 stored = 0;
  uint16 wanted = WATER_REPORT_CFG_VERSION;
  uint16 len;

  (void)osal_nv_item_init( WATER_NV_ID_CFG_VER, sizeof(uint16), NULL );

  if ( (osal_nv_read( WATER_NV_ID_CFG_VER, 0, sizeof(uint16), &stored ) != SUCCESS) ||
       (stored != wanted) )
  {
    len = osal_nv_item_len( ZCD_NV_BDBREPORTINGCONFIG );
    if ( len > 0 )
    {
      (void)osal_nv_delete( ZCD_NV_BDBREPORTINGCONFIG, len );
    }

    (void)osal_nv_write( WATER_NV_ID_CFG_VER, 0, sizeof(uint16), &wanted );
  }
#endif
}

/*********************************************************************
 * @fn      zclGenericApp_Init
 *
 * @brief   Initialization function for the zclGeneral layer.
 *
 * @param       none
 *
 * @return      none
 */
void zclGenericApp_Init( byte task_id )
{
  uint8 channel;
  uint8 startConfirm = FALSE;

  zclGenericApp_TaskID = task_id;

  /* Simple Metering attribute defaults. The summation values themselves
   * are derived from the NV totals by waterMeter_NvLoad().
   */
  waterMeter_MeterStatus        = 0;
  waterMeter_MeterUom           = WATER_METER_UOM_LITERS;
  waterMeter_MeterMultiplier    = WATER_METER_MULTIPLIER;
  waterMeter_MeterDivisor       = WATER_METER_DIVISOR;
  waterMeter_MeterSummFmt       = WATER_METER_SUMMATION_FORMATTING;
  waterMeter_MeterDeviceType    = WATER_METER_DEVICE_TYPE_WATER;
  waterMeter_MeterReportPending = 0;
  waterMeter_LastMeterReportMs  = osal_GetSystemClock();

  /* Restore metering state first, then configure the pulse inputs. */
  waterMeter_NvLoad();
  waterMeter_GpioInit();

  /* This app is part of the Home Automation Profile. */
  bdb_RegisterSimpleDescriptor( &zclGenericApp_SimpleDescCold );
  bdb_RegisterSimpleDescriptor( &zclGenericApp_SimpleDescHot );

  /* Register the ZCL General Cluster Library callback functions. */
  zclGeneral_RegisterCmdCallbacks( GENERICAPP_ENDPOINT_COLD, &zclGenericApp_CmdCallbacks );
  zclGeneral_RegisterCmdCallbacks( GENERICAPP_ENDPOINT_HOT,  &zclGenericApp_CmdCallbacks );

  /* Register the application's attribute lists. */
  zcl_registerAttrList( GENERICAPP_ENDPOINT_COLD, zclGenericApp_NumAttributesCold, zclGenericApp_AttrsCold );
  zcl_registerAttrList( GENERICAPP_ENDPOINT_HOT,  zclGenericApp_NumAttributesHot,  zclGenericApp_AttrsHot );

  /* Resolution is stored in a variable, not at a fixed dataPtr. */
  zcl_registerReadWriteCB( GENERICAPP_ENDPOINT_COLD, zclGenericApp_ColdResolutionCB, NULL );
  zcl_registerReadWriteCB( GENERICAPP_ENDPOINT_HOT,  zclGenericApp_HotResolutionCB,  NULL );

  /* PresentValue writes set the installed meter reading; the callback
   * also recomputes the Metering summation and saves NV.
   */
  (void)zcl_registerValidateAttrData( zclGenericApp_ValidateWrite );

  /* Register the Application to receive the unprocessed Foundation command/response messages */
  zcl_registerForMsg( zclGenericApp_TaskID );

#ifdef ZCL_DISCOVER
  /* Register the application's command list */
  zcl_registerCmdList( GENERICAPP_ENDPOINT_COLD, zclCmdsArraySize, zclGenericApp_Cmds );
  zcl_registerCmdList( GENERICAPP_ENDPOINT_HOT,  zclCmdsArraySize, zclGenericApp_Cmds );
#endif

  /* Register low voltage NV memory protection application callback */
  RegisterVoltageWarningCB( zclSampleApp_BatteryWarningCB );

  /* Register for all key events - This app will handle all key events */
  RegisterForKeys( zclGenericApp_TaskID );

  bdb_RegisterCommissioningStatusCB( zclGenericApp_ProcessCommissioningStatus );
  bdb_RegisterIdentifyTimeChangeCB( zclGenericApp_ProcessIdentifyTimeChange );
  bdb_RegisterBindNotificationCB( zclGenericApp_BindNotification );

#if ( defined ( BDB_TL_TARGET ) && (BDB_TOUCHLINK_CAPABILITY_ENABLED == TRUE) )
  bdb_RegisterTouchlinkTargetEnableCB( zclGenericApp_ProcessTouchlinkTargetEnable );
#endif

  /* A contact that is already closed at boot is NOT counted: no falling
   * edge was observed and the same closure may already have been counted
   * before the reset. Enter the release state and arm the channel only
   * after five confirmed HIGH samples.
   */
  for ( channel = 0; channel < WATER_NUM_CHANNELS; channel++ )
  {
    if ( waterMeter_PinIsLow( channel ) )
    {
      waterMeter_BootClosedCount++;
      waterMeter_State[channel] = WATER_STATE_RELEASE;
      waterMeter_ReleaseHigh[channel] = 0;
      waterMeter_ReleaseStartMs[channel] = osal_GetSystemClock();
      waterMeter_ReleaseNextMs[channel] =
        waterMeter_ReleaseStartMs[channel] + WATER_RELEASE_POLL_MS;
    }
    else if ( waterMeter_TryArmChannel( channel ) )
    {
      startConfirm = TRUE;
    }
  }

  if ( startConfirm )
  {
    waterMeter_StartConfirmTimer();
  }

  waterMeter_ScheduleReleaseTimer();

#ifdef BDB_REPORTING
  /* Default reporting for the Analog Input PresentValue of both channels.
   * The reportable change is 0.5 liters in IEEE-754 single precision.
   */
  {
    static const uint8 reportableChange[4] = { 0x00, 0x00, 0x00, 0x3F };

    (void)bdb_RepAddAttrCfgRecordDefaultToList(
        GENERICAPP_ENDPOINT_COLD, ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
        ATTRID_IOV_BASIC_PRESENT_VALUE, WATER_REPORT_MIN_INTERVAL_S,
        WATER_REPORT_MAX_INTERVAL_S, (uint8 *)reportableChange );

    (void)bdb_RepAddAttrCfgRecordDefaultToList(
        GENERICAPP_ENDPOINT_HOT, ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
        ATTRID_IOV_BASIC_PRESENT_VALUE, WATER_REPORT_MIN_INTERVAL_S,
        WATER_REPORT_MAX_INTERVAL_S, (uint8 *)reportableChange );

    /* Battery voltage changes by 0.1 V, percentage by 1 %. The SDK
     * always copies four bytes, so the arrays must be four bytes long
     * even for UINT8 attributes.
     */
    {
      static const uint8 batteryVoltageChange[4] = { 0x01, 0x00, 0x00, 0x00 };
      static const uint8 batteryPercentChange[4] = { 0x02, 0x00, 0x00, 0x00 };

      (void)bdb_RepAddAttrCfgRecordDefaultToList(
          GENERICAPP_ENDPOINT_COLD, ZCL_CLUSTER_ID_GEN_POWER_CFG,
          ATTRID_POWER_CFG_BATTERY_VOLTAGE, WATER_BATTERY_REPORT_MIN_S,
          WATER_BATTERY_REPORT_MAX_S, (uint8 *)batteryVoltageChange );

      (void)bdb_RepAddAttrCfgRecordDefaultToList(
          GENERICAPP_ENDPOINT_COLD, ZCL_CLUSTER_ID_GEN_POWER_CFG,
          ATTRID_POWER_CFG_BATTERY_PERCENTAGE_REMAINING,
          WATER_BATTERY_REPORT_MIN_S, WATER_BATTERY_REPORT_MAX_S,
          (uint8 *)batteryPercentChange );
    }
  }

  osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_REPORT_TICK, WATER_REPORT_TICK_MS );
#endif

  /* First battery measurement after the radio has settled. */
  osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_BATTERY, WATER_BATTERY_FIRST_MS );

  /* Rebuild the SDK reporting configuration if its layout changed. */
  waterMeter_ReportCfgMigrate();

  /* Periodic NV check. Actual writes are gated by time/pulse thresholds. */
  osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_SAVE_NV, WATER_NV_SAVE_INTERVAL_MS );

  /* Do not enter PM2 during the first 60 seconds after reset. */
  waterMeter_SleepHoldInit();

#ifdef LCD_SUPPORTED
  HalLcdWriteString ( (char *)sDeviceName, HAL_LCD_LINE_3 );
#endif  // LCD_SUPPORTED

  /* Initialize and restore an existing network. If there is no network,
   * the device waits for the P0.1 pairing button before steering.
   */
  bdb_StartCommissioning( BDB_COMMISSIONING_REJOIN_EXISTING_NETWORK_ON_STARTUP );
}

/*********************************************************************
 * @fn      waterMeter_GpioInit
 *
 * @brief   Configure P0.4 (cold) and P1.4 (hot) as active-low inputs
 *          with pull-ups and falling-edge interrupts.
 */
static void waterMeter_GpioInit( void )
{
  halIntState_t intState;

  /* P0.4 - cold water pulse input. */
  P0SEL &= (uint8)~WATER_COLD_PIN_BV;
  P0DIR &= (uint8)~WATER_COLD_PIN_BV;
  P0INP &= (uint8)~WATER_COLD_PIN_BV;   /* enable pull-up/pull-down */

  /* P0.1 - pairing button, active low. */
  P0SEL &= (uint8)~WATER_PAIR_PIN_BV;
  P0DIR &= (uint8)~WATER_PAIR_PIN_BV;
  P0INP &= (uint8)~WATER_PAIR_PIN_BV;

  /* P1.4 - hot water pulse input. HAL_BOARD_INIT may have configured
   * this pin as LED3 output, so force it back to input.
   */
  P1SEL &= (uint8)~WATER_HOT_PIN_BV;
  P1DIR &= (uint8)~WATER_HOT_PIN_BV;
  P1INP &= (uint8)~WATER_HOT_PIN_BV;

  /* Select pull-ups (not pull-downs) for ports 0 and 1. */
  P2INP &= (uint8)~(BV(5) | BV(6));

  /* Falling-edge interrupts: P0ICON and P1ICONH (P1.4..P1.7). */
  PICTL |= (uint8)(BV(0) | BV(2));

  HAL_ENTER_CRITICAL_SECTION( intState );

  /* Clear any stale pin/CPU interrupt flags before enabling. */
  P0IFG &= (uint8)~(WATER_COLD_PIN_BV | WATER_PAIR_PIN_BV);
  P1IFG &= (uint8)~WATER_HOT_PIN_BV;
  P0IF = 0;
  P1IF = 0;

  /* The CPU port interrupt masks stay enabled, but the pulse pins are
   * deliberately left disabled. zclGenericApp_Init() arms them after it
   * has examined the contact level: a contact that is already closed at
   * boot is not a confirmed pulse and must not be counted.
   */
  P0IEN |= WATER_PAIR_PIN_BV;
  IEN1 |= BV(5);   /* P0IE */
  IEN2 |= BV(4);   /* P1IE */

  HAL_EXIT_CRITICAL_SECTION( intState );
}

/*********************************************************************
 * @fn      waterMeter_PinIsLow
 *
 * @brief   Read the level of a pulse input channel.
 */
static uint8 waterMeter_PinIsLow( uint8 channel )
{
  if ( channel == WATER_CH_COLD )
  {
    return WATER_COLD_IS_LOW();
  }

  return WATER_HOT_IS_LOW();
}

/*********************************************************************
 * @fn      waterMeter_EnablePinIrq
 *
 * @brief   Enable the falling-edge interrupt of one pulse input.
 */
static void waterMeter_EnablePinIrq( uint8 channel )
{
  if ( channel == WATER_CH_COLD )
  {
    P0IEN |= WATER_COLD_PIN_BV;
  }
  else
  {
    P1IEN |= WATER_HOT_PIN_BV;
  }
}

/*********************************************************************
 * @fn      waterMeter_DisablePinIrq
 *
 * @brief   Disable the falling-edge interrupt of one pulse input.
 */
static void waterMeter_DisablePinIrq( uint8 channel )
{
  if ( channel == WATER_CH_COLD )
  {
    P0IEN &= (uint8)~WATER_COLD_PIN_BV;
  }
  else
  {
    P1IEN &= (uint8)~WATER_HOT_PIN_BV;
  }
}

/*********************************************************************
 * @fn      waterMeter_ClearPinFlag
 *
 * @brief   Clear only this channel's port interrupt flag. Other pins on
 *          the same port are left untouched.
 */
static void waterMeter_ClearPinFlag( uint8 channel )
{
  if ( channel == WATER_CH_COLD )
  {
    P0IFG &= (uint8)~WATER_COLD_PIN_BV;
  }
  else
  {
    P1IFG &= (uint8)~WATER_HOT_PIN_BV;
  }
}

/*********************************************************************
 * @fn      waterMeter_TryArmChannel
 *
 * @brief   Re-arm a channel after five HIGH samples. The whole
 *          clear/check/enable/recheck sequence runs with interrupts
 *          disabled, so an edge cannot slip between the steps and the
 *          channel can enter CONFIRM through exactly one path.
 *
 * @return  TRUE when a new closure was detected and CONFIRM was started.
 */
static uint8 waterMeter_TryArmChannel( uint8 channel )
{
  halIntState_t intState;
  uint8 startConfirm = FALSE;

  HAL_ENTER_CRITICAL_SECTION( intState );

  if ( !waterMeter_PinIsLow( channel ) )
  {
    waterMeter_ClearPinFlag( channel );
    waterMeter_State[channel] = WATER_STATE_ARMED;
    waterMeter_EnablePinIrq( channel );

    /* A falling edge may have happened between the level check and the
     * interrupt enable. Interrupts are still disabled here, so the
     * outcome is unambiguous: if the pin is low now, treat it as a new
     * closure instead of losing the pulse.
     */
    if ( waterMeter_PinIsLow( channel ) )
    {
      waterMeter_DisablePinIrq( channel );
      waterMeter_ClearPinFlag( channel );
      waterMeter_State[channel] = WATER_STATE_CONFIRM;
      waterMeter_CloseShift[channel] = 0;
      waterMeter_ConfirmSamples[channel] = 0;
      waterMeter_ConfirmStartMs[channel] = osal_GetSystemClock();
      startConfirm = TRUE;
    }
    else
    {
      /* Drop an edge that already returned high: it is a glitch, not a
       * pulse, and must not cost a 250 ms confirmation window. */
      waterMeter_ClearPinFlag( channel );
    }
  }

  HAL_EXIT_CRITICAL_SECTION( intState );

  return startConfirm;
}

/*********************************************************************
 * @fn      waterMeter_StartConfirmTimer
 *
 * @brief   Start the 2 ms confirmation timer if any channel needs it.
 *          The timer is never restarted while it is already pending, so
 *          a second channel cannot delay the first one.
 */
static void waterMeter_StartConfirmTimer( void )
{
  uint8 channel;
  uint8 needed = FALSE;

  for ( channel = 0; channel < WATER_NUM_CHANNELS; channel++ )
  {
    if ( waterMeter_State[channel] == WATER_STATE_CONFIRM )
    {
      needed = TRUE;
      break;
    }
  }

  if ( needed && !waterMeter_ConfirmTimerActive )
  {
    waterMeter_ConfirmTimerActive = 1;
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_PULSE_CHECK,
                        WATER_CONFIRM_SAMPLE_MS );
  }
}

/*********************************************************************
 * @fn      waterMeter_ScheduleReleaseTimer
 *
 * @brief   Arm the shared release timer for the earliest next check of
 *          any channel. Per-channel deadlines keep the backoff
 *          independent: a slow channel is sampled only when due, even
 *          if the timer wakes earlier for the other channel.
 */
static void waterMeter_ScheduleReleaseTimer( void )
{
  uint32 now = osal_GetSystemClock();
  uint32 minRemaining = 0;
  uint8 any = FALSE;
  uint8 channel;

  for ( channel = 0; channel < WATER_NUM_CHANNELS; channel++ )
  {
    uint32 remaining;

    if ( waterMeter_State[channel] != WATER_STATE_RELEASE )
    {
      continue;
    }

    remaining = (uint32)( waterMeter_ReleaseNextMs[channel] - now );
    if ( (int32)remaining <= 0 )
    {
      remaining = 1;
    }

    if ( !any || (remaining < minRemaining) )
    {
      minRemaining = remaining;
      any = TRUE;
    }
  }

  if ( any )
  {
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_PULSE_RELEASE,
                        minRemaining );
  }
}

/*********************************************************************
 * @fn      waterMeter_ReleasePeriodMs
 *
 * @brief   Polling period while waiting for the contact to open. The
 *          backoff protects the battery against a stuck contact, and the
 *          first HIGH sample immediately switches back to 10 ms.
 */
static uint32 waterMeter_ReleasePeriodMs( uint8 channel, uint32 now )
{
  uint32 elapsed = (uint32)( now - waterMeter_ReleaseStartMs[channel] );

  if ( waterMeter_ReleaseHigh[channel] > 0 )
  {
    return WATER_RELEASE_FAST_MS;
  }

  if ( elapsed < WATER_RELEASE_SLOW_AFTER_MS )
  {
    return WATER_RELEASE_POLL_MS;
  }

  if ( elapsed < WATER_RELEASE_IDLE_AFTER_MS )
  {
    return WATER_RELEASE_SLOW_MS;
  }

  return WATER_RELEASE_IDLE_MS;
}

/*********************************************************************
 * @fn      zclGenericApp_P0Isr
 *
 * @brief   P0.4 cold water pulse interrupt.
 */
HAL_ISR_FUNCTION( zclGenericApp_P0Isr, P0INT_VECTOR )
{
  HAL_ENTER_ISR();

  if ( P0IFG & WATER_COLD_PIN_BV )
  {
    /* Clear only our own pin flag. */
    P0IFG &= (uint8)~WATER_COLD_PIN_BV;

    /* Disable the pin until this closure has been filtered. */
    P0IEN &= (uint8)~WATER_COLD_PIN_BV;
    waterMeter_IsrCount[WATER_CH_COLD]++;

    waterMeter_IsrMask |= WATER_CH_COLD_BIT;
    osal_set_event( zclGenericApp_TaskID, WATER_EVT_PULSE_ISR );
  }

  if ( P0IFG & WATER_PAIR_PIN_BV )
  {
    /* Pairing button is active low. Disable its edge until release. */
    P0IFG &= (uint8)~WATER_PAIR_PIN_BV;
    P0IEN &= (uint8)~WATER_PAIR_PIN_BV;

    osal_set_event( zclGenericApp_TaskID, WATER_EVT_PAIR_BTN );
  }

  P0IF = 0;
  CLEAR_SLEEP_MODE();
  HAL_EXIT_ISR();
}

/*********************************************************************
 * @fn      zclGenericApp_P1Isr
 *
 * @brief   P1.4 hot water pulse interrupt.
 */
HAL_ISR_FUNCTION( zclGenericApp_P1Isr, P1INT_VECTOR )
{
  HAL_ENTER_ISR();

  if ( P1IFG & WATER_HOT_PIN_BV )
  {
    /* Clear only our own pin flag. */
    P1IFG &= (uint8)~WATER_HOT_PIN_BV;

    /* Disable the pin until this closure has been filtered. */
    P1IEN &= (uint8)~WATER_HOT_PIN_BV;
    waterMeter_IsrCount[WATER_CH_HOT]++;

    waterMeter_IsrMask |= WATER_CH_HOT_BIT;
    osal_set_event( zclGenericApp_TaskID, WATER_EVT_PULSE_ISR );
  }

  P1IF = 0;
  CLEAR_SLEEP_MODE();
  HAL_EXIT_ISR();
}

/*********************************************************************
 * @fn      waterMeter_SleepHoldInit
 *
 * @brief   Start the post-reset diagnostic window during which PM2 is
 *          not entered.
 */
static void waterMeter_SleepHoldInit( void )
{
  waterMeter_DiagUntil = osal_GetSystemClock() + WATER_DIAG_AWAKE_MS;
  waterMeter_DiagWindow = TRUE;
  waterMeter_PairUntil = 0;
  waterMeter_PairWindow = FALSE;
  waterMeter_SleepHeld = FALSE;

  waterMeter_SleepHoldUpdate();
}

/*********************************************************************
 * @fn      waterMeter_DiagWindowActive
 *
 * @brief   Wrap-safe check for the post-reset diagnostic window. The
 *          explicit flag distinguishes "no window" from a zero deadline.
 *          An expired window is cleared, so it cannot become active
 *          again after osal_systemClock wraps.
 */
static uint8 waterMeter_DiagWindowActive( uint32 now )
{
  uint32 delta;

  if ( (waterMeter_DiagWindow == FALSE) || (waterMeter_DiagUntil == 0) )
  {
    waterMeter_DiagWindow = FALSE;
    waterMeter_DiagUntil = 0;
    return FALSE;
  }

  delta = waterMeter_DiagUntil - now;

  /* The window is at most WATER_DIAG_AWAKE_MS long. Bounding the
   * remaining value also rejects a stale deadline that is far in the
   * past: after the 32-bit clock advances by more than the window, the
   * wrapped difference is larger than the window length.
   */
  if ( (delta != 0) && (delta <= WATER_DIAG_AWAKE_MS) )
  {
    return TRUE;
  }

  waterMeter_DiagUntil = 0;
  waterMeter_DiagWindow = FALSE;
  return FALSE;
}

/*********************************************************************
 * @fn      waterMeter_PairWindowActive
 *
 * @brief   Wrap-safe check for the P0.1 pairing window, with the same
 *          clear-on-expiry semantics as the diagnostic window.
 */
static uint8 waterMeter_PairWindowActive( uint32 now )
{
  uint32 delta;

  if ( (waterMeter_PairWindow == FALSE) || (waterMeter_PairUntil == 0) )
  {
    waterMeter_PairWindow = FALSE;
    waterMeter_PairUntil = 0;
    return FALSE;
  }

  delta = waterMeter_PairUntil - now;

  /* Same bound as the diagnostic window: a stale deadline far in the
   * past must not look like an active 180-second window.
   */
  if ( (delta != 0) && (delta <= WATER_PAIR_AWAKE_MS) )
  {
    return TRUE;
  }

  waterMeter_PairUntil = 0;
  waterMeter_PairWindow = FALSE;
  return FALSE;
}

/*********************************************************************
 * @fn      waterMeter_SleepHoldUpdate
 *
 * @brief   Hold PM2 while either the diagnostic or pairing window is
 *          active and poll the parent quickly, so ZHA can reach the
 *          device during an interview. All timing is done with OSAL
 *          timers; this function never blocks.
 */
static void waterMeter_SleepHoldUpdate( void )
{
#if defined ( POWER_SAVING )
  uint32 now = osal_GetSystemClock();
  uint32 remaining = 0;
  uint32 candidate;

  if ( waterMeter_DiagWindowActive( now ) )
  {
    remaining = waterMeter_DiagUntil - now;
  }

  if ( waterMeter_PairWindowActive( now ) )
  {
    candidate = waterMeter_PairUntil - now;
    if ( candidate > remaining )
    {
      remaining = candidate;
    }
  }

  /* A battery session also keeps the device awake: the settle time and
   * the four series must run at full clock, not inside another PM2 nap.
   * waterMeter_BatteryFinish() calls this function to release the hold.
   */
  if ( (remaining > 0) || (waterMeter_BattState != WATER_BATT_IDLE) )
  {
    if ( !waterMeter_SleepHeld )
    {
      (void)osal_pwrmgr_task_state( zclGenericApp_TaskID, PWRMGR_HOLD );
      waterMeter_SleepHeld = TRUE;
    }

    /* Re-arm for the longer of the two diagnostic/pairing deadlines. */
    if ( remaining > 0 )
    {
      osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_ALLOW_SLEEP, remaining );
    }
  }
  else if ( waterMeter_SleepHeld )
  {
    (void)osal_pwrmgr_task_state( zclGenericApp_TaskID, PWRMGR_CONSERVE );
    waterMeter_SleepHeld = FALSE;
  }

  /* While the device is held awake, poll fast enough that queued
   * coordinator requests are not dropped by the parent. Afterwards go
   * back to the slow, power-saving poll period.
   */
  NLME_SetPollRate( (remaining > 0) ? WATER_POLL_RATE_FAST_MS
                                    : WATER_POLL_RATE_MS );
#else
  NLME_SetPollRate( WATER_POLL_RATE_MS );
#endif
}

/*********************************************************************
 * @fn      waterMeter_BatteryGate
 *
 * @brief   Tells whether it is safe to start the next conversion series.
 *
 *          The NV exclusion is mandatory: while an application NV write
 *          is in progress, or within WATER_BATTERY_NV_GUARD_MS after one,
 *          no measurement is taken, even after the deferral deadline.
 *          Both conditions are bounded in time (a write is synchronous
 *          and the guard is 500 ms), so they cannot postpone forever.
 *
 *          Recent radio activity and a pending metering report are only
 *          temporary hints. AF_DATA_CONFIRM_CMD and ZCL_INCOMING_MSG do
 *          not prove that the MAC is idle, so the caller may ignore them
 *          once WATER_BATTERY_DEFER_MAX_MS has expired.
 *
 * @param   now             - current OSAL clock
 * @param   ignoreTemporary - TRUE after the deferral deadline
 *
 * @return  TRUE if a conversion series may be taken.
 */
static uint8 waterMeter_BatteryGate( uint32 now, uint8 ignoreTemporary )
{
  if ( waterMeter_NvWriteActive )
  {
    return FALSE;
  }

  if ( (uint32)(now - waterMeter_LastNvMs) < WATER_BATTERY_NV_GUARD_MS )
  {
    return FALSE;
  }

  if ( !ignoreTemporary )
  {
    if ( (uint32)(now - waterMeter_LastRadioMs) < WATER_BATTERY_RADIO_GUARD_MS )
    {
      return FALSE;
    }

    if ( waterMeter_MeterReportPending )
    {
      return FALSE;
    }
  }

  return TRUE;
}

/*********************************************************************
 * @fn      waterMeter_BatteryRequest
 *
 * @brief   Starts a battery measurement session. The device is kept
 *          awake for the settle time and for the four series; it returns
 *          to PM2 in waterMeter_BatteryFinish().
 */
static void waterMeter_BatteryRequest( void )
{
  /* Coalesce a request that arrives while another measurement owns the
   * ADC. The pending flag is consumed by BatteryFinish(); the request is
   * never silently dropped.
   */
  if ( waterMeter_BattState != WATER_BATT_IDLE )
  {
    waterMeter_BatteryPending = TRUE;
    return;
  }

  waterMeter_BattState   = WATER_BATT_SETTLE;
  waterMeter_BattStartMs = osal_GetSystemClock();

  waterMeter_SleepHoldUpdate();
  osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_BATTERY_STEP,
                      WATER_BATTERY_SETTLE_MS );
}

/*********************************************************************
 * @fn      waterMeter_BatteryStep
 *
 * @brief   OSAL step of the battery session: gate the activity, then
 *          take one series of WATER_BATTERY_ADC_SAMPLES conversions and
 *          store its average. After four series the result is finalised.
 */
static void waterMeter_BatteryStep( void )
{
  uint32 now = osal_GetSystemClock();
  uint32 sum;
  uint8  i;
  uint8  deferTimedOut;

  if ( waterMeter_BattState == WATER_BATT_IDLE )
  {
    return;   /* stale WATER_EVT_BATTERY_STEP */
  }

  deferTimedOut = ((uint32)(now - waterMeter_BattStartMs) >=
                   WATER_BATTERY_DEFER_MAX_MS) ? TRUE : FALSE;

  if ( !waterMeter_BatteryGate( now, deferTimedOut ) )
  {
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_BATTERY_STEP,
                        WATER_BATTERY_SERIES_GAP_MS );
    return;
  }

  if ( waterMeter_BattState == WATER_BATT_SETTLE )
  {
    waterMeter_BattState  = WATER_BATT_SAMPLE;
    waterMeter_BattSeries = 0;
  }

  HalAdcSetReference( HAL_ADC_REF_125V );

  sum = 0;
  for ( i = 0; i < WATER_BATTERY_ADC_SAMPLES; i++ )
  {
    sum += HalAdcRead( HAL_ADC_CHANNEL_VDD, HAL_ADC_RESOLUTION_12 );
  }

  HalAdcSetReference( HAL_ADC_REF_AVDD );

  waterMeter_BattAvg[waterMeter_BattSeries] =
      (uint16)(sum / WATER_BATTERY_ADC_SAMPLES);

  waterMeter_BattSeries++;

  if ( waterMeter_BattSeries < WATER_BATTERY_SERIES )
  {
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_BATTERY_STEP,
                        WATER_BATTERY_SERIES_GAP_MS );
  }
  else
  {
    waterMeter_BatteryFinish();
  }
}

/*********************************************************************
 * @fn      waterMeter_BatteryFinish
 *
 * @brief   Converts the median of the four series averages into the
 *          Power Configuration attributes. The ADC formula, the ZCL
 *          units and the attribute types are unchanged; only the raw
 *          value feeding the formula is the median instead of a single
 *          four-sample average.
 *
 *          HalAdcRead() returns an offset-binary 16-bit value shifted
 *          right by four bits for 12-bit resolution; for the positive
 *          VDD/3 input the usable full scale is 2047. With the internal
 *          1.15 V reference: VDD(mV) = raw * 3 * 1150 / 2047.
 *
 *          A measurement is rejected when it is clearly invalid:
 *          saturated, physically impossible for a running CC2530, or
 *          when the two middle series disagree by more than
 *          WATER_BATTERY_SPREAD_MAX_PCT (an additional sanity threshold,
 *          not a CC2530 datasheet limit). A single outlier does not
 *          affect the median and is not rejected. A stable low voltage
 *          is always written as-is: the percentage is never clamped or
 *          rate-limited to hide a supply problem.
 */
static void waterMeter_BatteryFinish( void )
{
  uint16 v[WATER_BATTERY_SERIES];
  uint16 median;
  uint16 t;
  uint32 raw;
  uint32 mv;
  uint8  voltage;
  uint8  percentage;
  uint8  i;
  uint8  j;
  uint8  valid = TRUE;

  for ( i = 0; i < WATER_BATTERY_SERIES; i++ )
  {
    v[i] = waterMeter_BattAvg[i];
  }

  /* Insertion sort of the four series averages. */
  for ( i = 1; i < WATER_BATTERY_SERIES; i++ )
  {
    t = v[i];
    j = i;

    while ( (j > 0) && (v[j - 1] > t) )
    {
      v[j] = v[j - 1];
      j--;
    }

    v[j] = t;
  }

  /* Median of an even count: mean of the two central values. */
  median = (uint16)(((uint32)v[1] + (uint32)v[2] + 1UL) / 2UL);

  raw = median;
  if ( raw > WATER_ADC_FULL_SCALE )
  {
    raw = WATER_ADC_FULL_SCALE;
  }

  /* raw, the constants and the product are all 32-bit, so the
   * intermediate multiplication cannot overflow 16 bits. Add half of
   * the divisor for rounding.
   */
  mv = ( raw * (3UL * WATER_ADC_VREF_MV) + (WATER_ADC_FULL_SCALE / 2UL) ) /
       WATER_ADC_FULL_SCALE;

  if ( (median == 0) ||
       (median >= WATER_ADC_FULL_SCALE) ||
       (mv < WATER_BATTERY_VALID_MIN_MV) ||
       (mv > WATER_BATTERY_VALID_MAX_MV) ||
       (((uint32)(v[2] - v[1]) * 100UL) >
        ((uint32)median * WATER_BATTERY_SPREAD_MAX_PCT)) )
  {
    valid = FALSE;
  }

  if ( valid )
  {
    voltage = (uint8)((mv + 50UL) / 100UL);

    if ( mv <= WATER_BATTERY_MIN_MV )
    {
      percentage = 0;
    }
    else if ( mv >= WATER_BATTERY_MAX_MV )
    {
      percentage = 200;
    }
    else
    {
      percentage = (uint8)(((mv - WATER_BATTERY_MIN_MV) * 200UL) /
                           (WATER_BATTERY_MAX_MV - WATER_BATTERY_MIN_MV));
    }

    /* Update both attributes from the same final measurement, and ask
     * for a report only when the trustworthy value really changed.
     */
    if ( (voltage != zclGenericApp_BatteryVoltage) ||
         (percentage != zclGenericApp_BatteryPercentage) )
    {
      zclGenericApp_BatteryVoltage    = voltage;
      zclGenericApp_BatteryPercentage = percentage;

#ifdef BDB_REPORTING
      (void)bdb_RepChangedAttrValue( GENERICAPP_ENDPOINT_COLD,
                                     ZCL_CLUSTER_ID_GEN_POWER_CFG,
                                     ATTRID_POWER_CFG_BATTERY_VOLTAGE );
      (void)bdb_RepChangedAttrValue( GENERICAPP_ENDPOINT_COLD,
                                     ZCL_CLUSTER_ID_GEN_POWER_CFG,
                                     ATTRID_POWER_CFG_BATTERY_PERCENTAGE_REMAINING );
#endif
    }
  }

  waterMeter_BattState = WATER_BATT_IDLE;

  if ( waterMeter_BatteryPending )
  {
    waterMeter_BatteryPending = FALSE;
    waterMeter_BatteryRequest();
  }

  waterMeter_SleepHoldUpdate();
}

/*********************************************************************
 * @fn      waterMeter_CountPulse
 *
 * @brief   Apply one confirmed pulse to the channel counters.
 */
static void waterMeter_CountPulse( uint8 channel )
{
  uint8  *pSum;
  float  *pTotal;
  float  *pK;
  uint32  mlPerPulse;

  if ( channel == WATER_CH_COLD )
  {
    waterMeter_ColdPulses++;
    pSum   = waterMeter_ColdSummation;
    pTotal = &waterMeter_ColdTotalLiters;
    pK     = &waterMeter_ColdLitersPerPulse;
  }
  else
  {
    waterMeter_HotPulses++;
    pSum   = waterMeter_HotSummation;
    pTotal = &waterMeter_HotTotalLiters;
    pK     = &waterMeter_HotLitersPerPulse;
  }

  mlPerPulse = (uint32)((*pK) * 1000.0f + 0.5f);
  waterMeter_U48AddSat( pSum, mlPerPulse );
  *pTotal = waterMeter_U48ToFloatLiters( pSum );

#ifdef BDB_REPORTING
  (void)bdb_RepChangedAttrValue(
        (channel == WATER_CH_COLD) ? GENERICAPP_ENDPOINT_COLD : GENERICAPP_ENDPOINT_HOT,
        ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
        ATTRID_IOV_BASIC_PRESENT_VALUE );
#endif

  waterMeter_MarkMeterReport( channel );

  waterMeter_NvDirty = TRUE;
  waterMeter_PulsesSinceSave++;

  if ( waterMeter_PulsesSinceSave >= WATER_NV_SAVE_PULSE_COUNT )
  {
    osal_set_event( zclGenericApp_TaskID, WATER_EVT_SAVE_NV );
  }
}

/*********************************************************************
 * @fn      waterMeter_ProcessConfirm
 *
 * @brief   Sample the contact level every 2 ms after a falling edge.
 *          A pulse is confirmed by 16 consecutive LOW samples. A HIGH
 *          sample restarts the 16-sample run; the whole window is
 *          bounded by WATER_CONFIRM_MAX_SAMPLES.
 */
static void waterMeter_ProcessConfirm( void )
{
  uint8 channel;

  for ( channel = 0; channel < WATER_NUM_CHANNELS; channel++ )
  {
    uint16 windowMs;

    if ( waterMeter_State[channel] != WATER_STATE_CONFIRM )
    {
      continue;
    }

    if ( waterMeter_PinIsLow( channel ) )
    {
      waterMeter_CloseShift[channel] =
        (uint16)( (waterMeter_CloseShift[channel] << 1) | 0x0001 );

      if ( waterMeter_CloseShift[channel] == 0xFFFF )
      {
        uint32 now = osal_GetSystemClock();

        waterMeter_CountPulse( channel );

        windowMs = (uint16)( now - waterMeter_ConfirmStartMs[channel] );
        waterMeter_LastConfirmMs[channel] = windowMs;
        if ( windowMs > waterMeter_MaxConfirmMs[channel] )
        {
          waterMeter_MaxConfirmMs[channel] = windowMs;
        }

        waterMeter_State[channel] = WATER_STATE_RELEASE;
        waterMeter_ReleaseHigh[channel] = 0;
        waterMeter_ReleaseStartMs[channel] = now;
        waterMeter_ReleaseNextMs[channel] = now + WATER_RELEASE_POLL_MS;
        continue;
      }
    }
    else
    {
      /* A HIGH sample breaks the consecutive-LOW sequence. */
      waterMeter_CloseShift[channel] = 0;
    }

    waterMeter_ConfirmSamples[channel]++;

    if ( waterMeter_ConfirmSamples[channel] >= WATER_CONFIRM_MAX_SAMPLES )
    {
      uint32 now = osal_GetSystemClock();

      waterMeter_RejectCount[channel]++;

      windowMs = (uint16)( now - waterMeter_ConfirmStartMs[channel] );
      waterMeter_LastConfirmMs[channel] = windowMs;
      if ( windowMs > waterMeter_MaxConfirmMs[channel] )
      {
        waterMeter_MaxConfirmMs[channel] = windowMs;
      }

      /* The closure was not stable: do not count it, but wait for a
       * confirmed release before arming the channel again.
       */
      waterMeter_State[channel] = WATER_STATE_RELEASE;
      waterMeter_ReleaseHigh[channel] = 0;
      waterMeter_ReleaseStartMs[channel] = now;
      waterMeter_ReleaseNextMs[channel] = now + WATER_RELEASE_POLL_MS;
    }
  }
}

/*********************************************************************
 * @fn      waterMeter_ProcessRelease
 *
 * @brief   Sample every channel whose per-channel deadline is due.
 *          High samples are counted separately for each channel.
 */
static void waterMeter_ProcessRelease( void )
{
  uint32 now = osal_GetSystemClock();
  uint8 channel;

  for ( channel = 0; channel < WATER_NUM_CHANNELS; channel++ )
  {
    if ( waterMeter_State[channel] != WATER_STATE_RELEASE )
    {
      continue;
    }

    if ( (int32)( now - waterMeter_ReleaseNextMs[channel] ) < 0 )
    {
      continue;
    }

    waterMeter_ProcessReleaseSample( channel, now );
  }
}

/*********************************************************************
 * @fn      waterMeter_ProcessReleaseSample
 *
 * @brief   One release sample for one channel. Five consecutive HIGH
 *          samples re-arm the channel; a LOW sample resets the streak.
 */
static void waterMeter_ProcessReleaseSample( uint8 channel, uint32 now )
{
  if ( waterMeter_PinIsLow( channel ) )
  {
    if ( waterMeter_ReleaseHigh[channel] > 0 )
    {
      waterMeter_ReleaseResetCount[channel]++;
    }

    waterMeter_ReleaseHigh[channel] = 0;
    waterMeter_ReleaseNextMs[channel] =
      now + waterMeter_ReleasePeriodMs( channel, now );
    return;
  }

  waterMeter_ReleaseHigh[channel]++;

  if ( waterMeter_ReleaseHigh[channel] < WATER_RELEASE_HIGH_SAMPLES )
  {
    /* First HIGH sample already switches the channel back to 10 ms. */
    waterMeter_ReleaseNextMs[channel] = now + WATER_RELEASE_FAST_MS;
    return;
  }

  if ( !waterMeter_TryArmChannel( channel ) &&
       (waterMeter_State[channel] == WATER_STATE_RELEASE) )
  {
    /* The contact closed again instead of opening. */
    waterMeter_ReleaseHigh[channel] = 0;
    waterMeter_ReleaseNextMs[channel] =
      now + waterMeter_ReleasePeriodMs( channel, now );
  }
}

/*********************************************************************
 * @fn      zclGenericApp_IsOnNetwork
 *
 * @brief   Return TRUE when the device has completed joining.
 */
static uint8 zclGenericApp_IsOnNetwork( void )
{
  return ( (zclGenericApp_NwkState == DEV_ZB_COORD) ||
           (zclGenericApp_NwkState == DEV_ROUTER)   ||
           (zclGenericApp_NwkState == DEV_END_DEVICE) ) ? TRUE : FALSE;
}

/*********************************************************************
 * @fn      zclGenericApp_StartPairing
 *
 * @brief   Start network steering only if the device is not already on
 *          a network. Keep PM2 disabled for the pairing window.
 */
static void zclGenericApp_StartPairing( void )
{
  /* bdb_isDeviceNonFactoryNew() is loaded from NV during initialization.
   * It is TRUE even while the device is still rejoining after a reset.
   * Steering must not be requested in that case: BDB would send a
   * permit-join request instead of joining a new network.
   */
  if ( zclGenericApp_IsOnNetwork() || bdb_isDeviceNonFactoryNew() )
  {
    /* Already joined or has stored network data: do not start steering.
     * Still open a short fast-poll window so ZHA can re-interview the
     * device without a power cycle.
     */
    waterMeter_PairUntil = osal_GetSystemClock() + WATER_PAIR_AWAKE_MS;
    waterMeter_PairWindow = TRUE;
    waterMeter_SleepHoldUpdate();
    return;
  }

  waterMeter_PairUntil = osal_GetSystemClock() + WATER_PAIR_AWAKE_MS;
  waterMeter_PairWindow = TRUE;
  waterMeter_SleepHoldUpdate();

  bdb_StartCommissioning( BDB_COMMISSIONING_MODE_NWK_STEERING );
}

/*********************************************************************
 * @fn      waterMeter_ProcessPairButton
 *
 * @brief   Debounce the pairing button, then start pairing if the pin
 *          is still low. The button is released asynchronously.
 */
static void waterMeter_ProcessPairButton( void )
{
  if ( WATER_PAIR_IS_LOW() )
  {
    waterMeter_PairReleaseTicks = 0;
    zclGenericApp_StartPairing();
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_PAIR_RELEASE, WATER_RELEASE_POLL_MS );
  }
  else
  {
    /* Glitch shorter than the debounce interval. */
    P0IEN |= WATER_PAIR_PIN_BV;
  }
}

/*********************************************************************
 * @fn      waterMeter_ProcessPairRelease
 *
 * @brief   Wait for the pairing button to open, then re-enable its
 *          falling-edge interrupt. A timeout prevents a stuck button
 *          from blocking it forever.
 */
static void waterMeter_ProcessPairRelease( void )
{
  if ( (!WATER_PAIR_IS_LOW()) ||
       (++waterMeter_PairReleaseTicks >= WATER_RELEASE_TIMEOUT_TICKS) )
  {
    P0IEN |= WATER_PAIR_PIN_BV;
  }
  else
  {
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_PAIR_RELEASE, WATER_RELEASE_POLL_MS );
  }
}

/*********************************************************************
 * @fn      zclGenericApp_ResolutionCB
 *
 * @brief   Common handler for the Analog Input Resolution attribute.
 *          Only the coefficient changes; accumulated volume is left
 *          untouched.
 */
static ZStatus_t zclGenericApp_ResolutionCB( uint8 endpoint, uint16 clusterId, uint16 attrId,
                                             uint8 oper, uint8 *pValue, uint16 *pLen )
{
  float *pCoefficient;
  float  value;

  /* Simple Metering CurrentSummationDelivered is writable so the reading
   * already shown by the mechanical meter can be entered once from ZHA.
   * The attribute is stored as uint48 millilitres.
   */
  if ( (clusterId == ZCL_CLUSTER_ID_SE_METERING) &&
       (attrId == ATTRID_SE_METERING_CURR_SUMM_DLVD) )
  {
    uint8  channel;
    uint8 *pSummation;
    float *pTotal;

    if ( endpoint == GENERICAPP_ENDPOINT_HOT )
    {
      channel    = WATER_CH_HOT;
      pSummation = waterMeter_HotSummation;
      pTotal     = &waterMeter_HotTotalLiters;
    }
    else
    {
      channel    = WATER_CH_COLD;
      pSummation = waterMeter_ColdSummation;
      pTotal     = &waterMeter_ColdTotalLiters;
    }

    switch ( oper )
    {
      case ZCL_OPER_LEN:
        if ( pLen != NULL )
        {
          *pLen = 6;
        }
        return ZCL_STATUS_SUCCESS;

      case ZCL_OPER_READ:
        if ( (pValue == NULL) || (pLen == NULL) )
        {
          return ZCL_STATUS_FAILURE;
        }
        osal_memcpy( pValue, pSummation, 6 );
        *pLen = 6;
        return ZCL_STATUS_SUCCESS;

      case ZCL_OPER_WRITE:
      {
        if ( pValue == NULL )
        {
          return ZCL_STATUS_INVALID_VALUE;
        }

        /* Store the exact uint48 millilitre value and derive the float
         * PresentValue from it.
         */
        osal_memcpy( pSummation, pValue, 6 );
        *pTotal = waterMeter_U48ToFloatLiters( pSummation );

        waterMeter_NvDirty = TRUE;
        waterMeter_NvSave( TRUE );
        waterMeter_MarkMeterReport( channel );

#ifdef BDB_REPORTING
        (void)bdb_RepChangedAttrValue(
              (channel == WATER_CH_COLD) ? GENERICAPP_ENDPOINT_COLD : GENERICAPP_ENDPOINT_HOT,
              ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
              ATTRID_IOV_BASIC_PRESENT_VALUE );
#endif

        return ZCL_STATUS_SUCCESS;
      }

      default:
        return ZCL_STATUS_FAILURE;
    }
  }

  if ( attrId != ATTRID_IOV_BASIC_RESOLUTION )
  {
    return ZCL_STATUS_UNSUPPORTED_ATTRIBUTE;
  }

  pCoefficient = (endpoint == GENERICAPP_ENDPOINT_HOT) ?
                 &waterMeter_HotLitersPerPulse :
                 &waterMeter_ColdLitersPerPulse;

  switch ( oper )
  {
    case ZCL_OPER_LEN:
      if ( pLen != NULL )
      {
        *pLen = sizeof(float);
      }
      return ZCL_STATUS_SUCCESS;

    case ZCL_OPER_READ:
      if ( (pValue == NULL) || (pLen == NULL) )
      {
        return ZCL_STATUS_FAILURE;
      }
      osal_memcpy( pValue, pCoefficient, sizeof(float) );
      *pLen = sizeof(float);
      return ZCL_STATUS_SUCCESS;

    case ZCL_OPER_WRITE:
      if ( (pValue == NULL) || (pLen != NULL && *pLen != sizeof(float)) )
      {
        return ZCL_STATUS_INVALID_VALUE;
      }
      osal_memcpy( &value, pValue, sizeof(float) );
      if ( !(value > 0.0f && value <= WATER_LITERS_PER_PULSE_MAX) )
      {
        return ZCL_STATUS_INVALID_VALUE;
      }
      *pCoefficient = value;

      /* Persist the coefficient immediately. Counters and volume are
       * not modified.
       */
      waterMeter_NvDirty = TRUE;
      waterMeter_NvSave( TRUE );
      return ZCL_STATUS_SUCCESS;

    default:
      return ZCL_STATUS_FAILURE;
  }
}

static ZStatus_t zclGenericApp_ColdResolutionCB( uint16 clusterId, uint16 attrId,
                                                 uint8 oper, uint8 *pValue, uint16 *pLen )
{
  return zclGenericApp_ResolutionCB( GENERICAPP_ENDPOINT_COLD, clusterId, attrId, oper, pValue, pLen );
}

static ZStatus_t zclGenericApp_HotResolutionCB( uint16 clusterId, uint16 attrId,
                                                uint8 oper, uint8 *pValue, uint16 *pLen )
{
  return zclGenericApp_ResolutionCB( GENERICAPP_ENDPOINT_HOT, clusterId, attrId, oper, pValue, pLen );
}

/*********************************************************************
 * @fn      zclGenericApp_ValidateWrite
 *
 * @brief   Called by the ZCL layer before a direct attribute write.
 *          AnalogInput PresentValue is writable so the reading already
 *          shown by the mechanical meter can be entered from ZHA in
 *          litres. Convert it into the primary uint48 millilitre sum,
 *          persist it and queue reports; the ZCL layer then copies the
 *          same float into the total.
 */
static uint8 zclGenericApp_ValidateWrite( zclAttrRec_t *pAttr, zclWriteRec_t *pWriteRec )
{
  float  value;
  float *pTotal;
  uint8 *pSummation;
  uint8  channel;

  if ( (pAttr->clusterID != ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC) ||
       (pAttr->attr.attrId != ATTRID_IOV_BASIC_PRESENT_VALUE) )
  {
    return TRUE;
  }

  if ( pWriteRec->attrData == NULL )
  {
    return FALSE;
  }

  osal_memcpy( &value, pWriteRec->attrData, sizeof(float) );

  if ( pAttr->attr.dataPtr == (void *)&waterMeter_ColdTotalLiters )
  {
    channel    = WATER_CH_COLD;
    pTotal     = &waterMeter_ColdTotalLiters;
    pSummation = waterMeter_ColdSummation;
  }
  else if ( pAttr->attr.dataPtr == (void *)&waterMeter_HotTotalLiters )
  {
    channel    = WATER_CH_HOT;
    pTotal     = &waterMeter_HotTotalLiters;
    pSummation = waterMeter_HotSummation;
  }
  else
  {
    return TRUE;
  }

  /* Convert float litres to the exact uint48 millilitre sum. Rejects
   * NaN/infinity, negative values and values beyond 48 bits. The ZCL
   * layer copies the same float into pTotal after this callback.
   */
  if ( !waterMeter_FloatLitersToU48Ml( value, pSummation ) )
  {
    return FALSE;
  }

  *pTotal = value;
  waterMeter_NvDirty = TRUE;
  waterMeter_NvSave( TRUE );
  waterMeter_MarkMeterReport( channel );

#ifdef BDB_REPORTING
  (void)bdb_RepChangedAttrValue(
        (channel == WATER_CH_COLD) ? GENERICAPP_ENDPOINT_COLD : GENERICAPP_ENDPOINT_HOT,
        ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
        ATTRID_IOV_BASIC_PRESENT_VALUE );
#endif

  return TRUE;
}

/*********************************************************************
 * @fn          zclGenericApp_event_loop
 *
 * @brief       Event Loop Processor for zclGeneral.
 *
 * @param       none
 *
 * @return      none
 */
uint16 zclGenericApp_event_loop( uint8 task_id, uint16 events )
{
  afIncomingMSGPacket_t *MSGpkt;

  (void)task_id;  // Intentionally unreferenced parameter

  if ( events & SYS_EVENT_MSG )
  {
    while ( (MSGpkt = (afIncomingMSGPacket_t *)osal_msg_receive( zclGenericApp_TaskID )) )
    {
      switch ( MSGpkt->hdr.event )
      {
        case ZCL_INCOMING_MSG:
          /* Application-level hint only: a received frame keeps the
           * battery ADC away from the following milliseconds.
           */
          waterMeter_LastRadioMs = osal_GetSystemClock();
          // Incoming ZCL Foundation command/response messages
          zclGenericApp_ProcessIncomingMsg( (zclIncomingMsg_t *)MSGpkt );
          break;

        case AF_DATA_CONFIRM_CMD:
          /* Transmission finished. This is a hint, not a proof that the
           * MAC is idle; it is still useful to avoid the ADC right after
           * a report.
           */
          waterMeter_LastRadioMs = osal_GetSystemClock();
          break;

        case KEY_CHANGE:
          zclGenericApp_HandleKeys( ((keyChange_t *)MSGpkt)->state, ((keyChange_t *)MSGpkt)->keys );
          break;

        case ZDO_STATE_CHANGE:
          zclGenericApp_NwkState = (devStates_t)(MSGpkt->hdr.status);

          // now on the network
          if ( (zclGenericApp_NwkState == DEV_ZB_COORD) ||
               (zclGenericApp_NwkState == DEV_ROUTER)   ||
               (zclGenericApp_NwkState == DEV_END_DEVICE) )
          {
            giGenAppScreenMode = GENERIC_MAINMODE;
            zclGenericApp_LcdDisplayUpdate();

            /* Make sure both Analog Input endpoints report to the
             * coordinator.
             */
            zclGenericApp_EnsureBindings();

            /* Publish the accumulated Metering totals after joining. */
            waterMeter_MeterReportPending |= (WATER_CH_COLD_BIT | WATER_CH_HOT_BIT);
            osal_set_event( zclGenericApp_TaskID, WATER_EVT_METER_REPORT );

            /* Keep the radio off as long as possible between polls,
             * unless the diagnostic/pairing window is still active, in
             * which case waterMeter_SleepHoldUpdate() selects the fast
             * poll rate needed for a ZHA interview.
             */
            waterMeter_SleepHoldUpdate();
          }
          break;

        default:
          break;
      }

      // Release the memory
      osal_msg_deallocate( (uint8 *)MSGpkt );
    }

    // return unprocessed events
    return (events ^ SYS_EVENT_MSG);
  }

  if ( events & GENERICAPP_MAIN_SCREEN_EVT )
  {
    giGenAppScreenMode = GENERIC_MAINMODE;
    zclGenericApp_LcdDisplayUpdate();

    return ( events ^ GENERICAPP_MAIN_SCREEN_EVT );
  }

#if ZG_BUILD_ENDDEVICE_TYPE
  if ( events & GENERICAPP_END_DEVICE_REJOIN_EVT )
  {
    bdb_ZedAttemptRecoverNwk();
    return ( events ^ GENERICAPP_END_DEVICE_REJOIN_EVT );
  }
#endif

  /* A falling edge was captured: start the confirmation window. */
  if ( events & WATER_EVT_PULSE_ISR )
  {
    halIntState_t intState;
    uint8 mask;
    uint8 channel;

    HAL_ENTER_CRITICAL_SECTION( intState );
    mask = waterMeter_IsrMask;
    waterMeter_IsrMask = 0;
    HAL_EXIT_CRITICAL_SECTION( intState );

    for ( channel = 0; channel < WATER_NUM_CHANNELS; channel++ )
    {
      uint8 bit = ( channel == WATER_CH_COLD ) ?
                  WATER_CH_COLD_BIT : WATER_CH_HOT_BIT;

      if ( !(mask & bit) || (waterMeter_State[channel] != WATER_STATE_ARMED) )
      {
        continue;
      }

      waterMeter_State[channel] = WATER_STATE_CONFIRM;
      waterMeter_CloseShift[channel] = 0;
      waterMeter_ConfirmSamples[channel] = 0;
      waterMeter_ConfirmStartMs[channel] = osal_GetSystemClock();
    }

    waterMeter_StartConfirmTimer();

    return ( events ^ WATER_EVT_PULSE_ISR );
  }

  /* 2 ms confirmation tick. */
  if ( events & WATER_EVT_PULSE_CHECK )
  {
    waterMeter_ConfirmTimerActive = 0;
    waterMeter_ProcessConfirm();
    waterMeter_StartConfirmTimer();
    waterMeter_ScheduleReleaseTimer();

    return ( events ^ WATER_EVT_PULSE_CHECK );
  }

  /* Release check: per-channel deadlines, shared timer. */
  if ( events & WATER_EVT_PULSE_RELEASE )
  {
    waterMeter_ProcessRelease();
    waterMeter_StartConfirmTimer();
    waterMeter_ScheduleReleaseTimer();

    return ( events ^ WATER_EVT_PULSE_RELEASE );
  }

  /* Pairing button edge captured. */
  if ( events & WATER_EVT_PAIR_BTN )
  {
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_PAIR_CHECK, WATER_DEBOUNCE_MS );
    return ( events ^ WATER_EVT_PAIR_BTN );
  }

  /* Pairing button debounce interval elapsed. */
  if ( events & WATER_EVT_PAIR_CHECK )
  {
    waterMeter_ProcessPairButton();
    return ( events ^ WATER_EVT_PAIR_CHECK );
  }

  /* Wait for the pairing button to be released. */
  if ( events & WATER_EVT_PAIR_RELEASE )
  {
    waterMeter_ProcessPairRelease();
    return ( events ^ WATER_EVT_PAIR_RELEASE );
  }

  /* Periodic, pulse-count or low-voltage driven NV save. */
  if ( events & WATER_EVT_SAVE_NV )
  {
    if ( waterMeter_LowVoltSavePending )
    {
      waterMeter_LowVoltSavePending = FALSE;

      if ( waterMeter_NvDirty )
      {
        waterMeter_NvSave( TRUE );
      }
    }
    else
    {
      waterMeter_NvSave( FALSE );
    }

    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_SAVE_NV, WATER_NV_SAVE_INTERVAL_MS );

    return ( events ^ WATER_EVT_SAVE_NV );
  }

#ifdef BDB_REPORTING
  /* Simple Metering: at most one report burst per 10 seconds. */
  if ( events & WATER_EVT_METER_REPORT )
  {
    uint32 now     = osal_GetSystemClock();
    uint32 elapsed = (uint32)(now - waterMeter_LastMeterReportMs);

    if ( waterMeter_MeterReportPending != 0 )
    {
      if ( elapsed >= WATER_METER_REPORT_MIN_MS )
      {
        uint8 mask = waterMeter_MeterReportPending;

        waterMeter_MeterReportPending = 0;

        if ( (mask & WATER_CH_COLD_BIT) &&
             !waterMeter_SendMeteringReport( WATER_CH_COLD ) )
        {
          waterMeter_MeterReportPending |= WATER_CH_COLD_BIT;
        }

        if ( (mask & WATER_CH_HOT_BIT) &&
             !waterMeter_SendMeteringReport( WATER_CH_HOT ) )
        {
          waterMeter_MeterReportPending |= WATER_CH_HOT_BIT;
        }

        waterMeter_LastMeterReportMs = now;
      }
      else
      {
        osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_METER_REPORT,
                            (uint16)(WATER_METER_REPORT_MIN_MS - elapsed) );
      }
    }

    return ( events ^ WATER_EVT_METER_REPORT );
  }

  /* Flush a change that was suppressed by the minimum report interval. */
  if ( events & WATER_EVT_REPORT_TICK )
  {
    (void)bdb_RepChangedAttrValue( GENERICAPP_ENDPOINT_COLD,
                                   ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
                                   ATTRID_IOV_BASIC_PRESENT_VALUE );
    (void)bdb_RepChangedAttrValue( GENERICAPP_ENDPOINT_HOT,
                                   ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
                                   ATTRID_IOV_BASIC_PRESENT_VALUE );

    /* Flush a queued Metering change, or send the hourly heartbeat. */
    if ( waterMeter_MeterReportPending != 0 )
    {
      osal_set_event( zclGenericApp_TaskID, WATER_EVT_METER_REPORT );
    }
    else if ( (uint32)(osal_GetSystemClock() - waterMeter_LastMeterReportMs) >=
              WATER_METER_REPORT_MAX_MS )
    {
      waterMeter_MeterReportPending = (WATER_CH_COLD_BIT | WATER_CH_HOT_BIT);
      osal_set_event( zclGenericApp_TaskID, WATER_EVT_METER_REPORT );
    }

    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_REPORT_TICK, WATER_REPORT_TICK_MS );

    return ( events ^ WATER_EVT_REPORT_TICK );
  }
#endif

  /* Battery measurement request: periodic (6 h), network events or the
   * low-voltage callback. Start a non-blocking session.
   */
  if ( events & WATER_EVT_BATTERY )
  {
    osal_start_timerEx( zclGenericApp_TaskID, WATER_EVT_BATTERY, WATER_BATTERY_PERIOD_MS );
    waterMeter_BatteryRequest();
    return ( events ^ WATER_EVT_BATTERY );
  }

  /* One conversion series of the battery session. */
  if ( events & WATER_EVT_BATTERY_STEP )
  {
    waterMeter_BatteryStep();
    return ( events ^ WATER_EVT_BATTERY_STEP );
  }

  /* Diagnostic or pairing sleep hold expired. Re-evaluate both windows. */
  if ( events & WATER_EVT_ALLOW_SLEEP )
  {
    waterMeter_SleepHoldUpdate();
    return ( events ^ WATER_EVT_ALLOW_SLEEP );
  }

  // Discard unknown events
  return 0;
}


/*********************************************************************
 * @fn      zclGenericApp_HandleKeys
 *
 * @brief   Handles all key events for this device.
 *
 * @param   shift - true if in shift/alt.
 * @param   keys - bit field for key events.
 *
 * @return  none
 */
static void zclGenericApp_HandleKeys( byte shift, byte keys )
{
  (void)shift;

  if ( keys & HAL_KEY_SW_2 )
  {
    giGenAppScreenMode = GENERIC_MAINMODE;

    /* Join an existing network. Never perform network formation. */
    zclGenericApp_StartPairing();
  }
  if ( keys & HAL_KEY_SW_4 )
  {
    giGenAppScreenMode = giGenAppScreenMode ? GENERIC_MAINMODE : GENERIC_HELPMODE;
#ifdef LCD_SUPPORTED
    HalLcdWriteString( (char *)sClearLine, HAL_LCD_LINE_2 );
#endif
  }

  zclGenericApp_LcdDisplayUpdate();
}

/*********************************************************************
 * @fn      zclGenericApp_LcdDisplayUpdate
 *
 * @brief   Called to update the LCD display.
 *
 * @param   none
 *
 * @return  none
 */
void zclGenericApp_LcdDisplayUpdate( void )
{
#ifdef LCD_SUPPORTED
  if ( giGenAppScreenMode == GENERIC_HELPMODE )
  {
    zclGenericApp_LcdDisplayHelpMode();
  }
  else
  {
    zclGenericApp_LcdDisplayMainMode();
  }
#endif
}

#ifdef LCD_SUPPORTED
/*********************************************************************
 * @fn      zclGenericApp_LcdDisplayMainMode
 *
 * @brief   Called to display the main screen on the LCD.
 *
 * @param   none
 *
 * @return  none
 */
static void zclGenericApp_LcdDisplayMainMode( void )
{
  // display line 1 to indicate NWK status
  if ( zclGenericApp_NwkState == DEV_ZB_COORD )
  {
    zclHA_LcdStatusLine1( ZCL_HA_STATUSLINE_ZC );
  }
  else if ( zclGenericApp_NwkState == DEV_ROUTER )
  {
    zclHA_LcdStatusLine1( ZCL_HA_STATUSLINE_ZR );
  }
  else if ( zclGenericApp_NwkState == DEV_END_DEVICE )
  {
    zclHA_LcdStatusLine1( ZCL_HA_STATUSLINE_ZED );
  }

  // end of line 3 displays permit join status (*)
  if ( gPermitDuration )
  {
    sSwHelp[15] = '*';
  }
  else
  {
    sSwHelp[15] = ' ';
  }
  HalLcdWriteString( (char *)sSwHelp, HAL_LCD_LINE_3 );
}

/*********************************************************************
 * @fn      zclGenericApp_LcdDisplayHelpMode
 *
 * @brief   Called to display the SW options on the LCD.
 *
 * @param   none
 *
 * @return  none
 */
static void zclGenericApp_LcdDisplayHelpMode( void )
{
  HalLcdWriteString( (char *)sSwGenericApp, HAL_LCD_LINE_1 );
  HalLcdWriteString( (char *)sSwBDBMode, HAL_LCD_LINE_2 );
  HalLcdWriteString( (char *)sSwHelp, HAL_LCD_LINE_3 );
}
#endif  // LCD_SUPPORTED

/*********************************************************************
 * @fn      zclGenericApp_ProcessCommissioningStatus
 *
 * @brief   Callback in which the status of the commissioning process are reported
 *
 * @param   bdbCommissioningModeMsg - Context message of the status of a commissioning process
 *
 * @return  none
 */
static void zclGenericApp_ProcessCommissioningStatus(bdbCommissioningModeMsg_t *bdbCommissioningModeMsg)
{
  switch(bdbCommissioningModeMsg->bdbCommissioningMode)
  {
    case BDB_COMMISSIONING_FORMATION:
      if(bdbCommissioningModeMsg->bdbCommissioningStatus == BDB_COMMISSIONING_SUCCESS)
      {
        //After formation, perform nwk steering again plus the remaining commissioning modes that has not been process yet
        bdb_StartCommissioning(BDB_COMMISSIONING_MODE_NWK_STEERING | bdbCommissioningModeMsg->bdbRemainingCommissioningModes);
      }
      else
      {
        //Want to try other channels?
        //try with bdb_setChannelAttribute
      }
    break;
    case BDB_COMMISSIONING_NWK_STEERING:
      if(bdbCommissioningModeMsg->bdbCommissioningStatus == BDB_COMMISSIONING_SUCCESS)
      {
        /* Network found: stop holding the device awake and make sure
         * the reporting bindings exist.
         */
        waterMeter_PairUntil = 0;
        waterMeter_PairWindow = FALSE;
        waterMeter_SleepHoldUpdate();
        zclGenericApp_EnsureBindings();

        /* Refresh the battery value now that reports can be sent. */
        osal_set_event( zclGenericApp_TaskID, WATER_EVT_BATTERY );
      }
      else
      {
        /* Keep the pairing window open until its timeout. */
      }
    break;
    case BDB_COMMISSIONING_FINDING_BINDING:
      if(bdbCommissioningModeMsg->bdbCommissioningStatus == BDB_COMMISSIONING_SUCCESS)
      {
        //YOUR JOB:
      }
      else
      {
        //YOUR JOB:
        //retry?, wait for user interaction?
      }
    break;
    case BDB_COMMISSIONING_INITIALIZATION:
      //Initialization notification can only be successful. Failure on initialization
      //only happens for ZED and is notified as BDB_COMMISSIONING_PARENT_LOST notification

      if ( bdb_isDeviceNonFactoryNew() )
      {
        /* Already on a network: never send a permit-join request. */
        zclGenericApp_EnsureBindings();

        /* Report the battery value early after a reset/rejoin instead of
         * waiting for the next six-hour measurement.
         */
        osal_set_event( zclGenericApp_TaskID, WATER_EVT_BATTERY );
      }
      else
      {
        /* Factory-new device: wait for the pairing button (P0.1).
         * This avoids repeated steering attempts on battery power.
         * Network formation is never requested.
         */
      }

    break;
#if ZG_BUILD_ENDDEVICE_TYPE
    case BDB_COMMISSIONING_PARENT_LOST:
      if(bdbCommissioningModeMsg->bdbCommissioningStatus == BDB_COMMISSIONING_NETWORK_RESTORED)
      {
        /* Report the battery value after recovering the parent. */
        osal_set_event( zclGenericApp_TaskID, WATER_EVT_BATTERY );
      }
      else
      {
        //Parent not found, attempt to rejoin again after a fixed delay
        osal_start_timerEx(zclGenericApp_TaskID, GENERICAPP_END_DEVICE_REJOIN_EVT, GENERICAPP_END_DEVICE_REJOIN_DELAY);
      }
    break;
#endif
  }
}

/*********************************************************************
 * @fn      zclGenericApp_ProcessIdentifyTimeChange
 *
 * @brief   Called to process any change to the IdentifyTime attribute.
 *
 * @param   endpoint - in which the identify has change
 *
 * @return  none
 */
static void zclGenericApp_ProcessIdentifyTimeChange( uint8 endpoint )
{
  (void)endpoint;

  /* There is no dedicated identification LED on this device. The Identify
   * cluster state is still maintained by the BDB layer.
   */
}

/*********************************************************************
 * @fn      zclGenericApp_BindNotification
 *
 * @brief   Called when a new bind is added.
 *
 * @param   data - pointer to new bind data
 *
 * @return  none
 */
static void zclGenericApp_BindNotification( bdbBindNotificationData_t *data )
{
  // GENERICAPP_TODO: process the new bind information
  (void)data;
}


/*********************************************************************
 * @fn      zclGenericApp_ProcessTouchlinkTargetEnable
 *
 * @brief   Called to process when the touchlink target functionality
 *          is enabled or disabled
 *
 * @param   none
 *
 * @return  none
 */
#if ( defined ( BDB_TL_TARGET ) && (BDB_TOUCHLINK_CAPABILITY_ENABLED == TRUE) )
static void zclGenericApp_ProcessTouchlinkTargetEnable( uint8 enable )
{
  (void)enable;
}
#endif

/*********************************************************************
 * @fn      zclGenericApp_BasicResetCB
 *
 * @brief   Callback from the ZCL General Cluster Library
 *          to set all the Basic Cluster attributes to default values.
 *
 * @param   none
 *
 * @return  none
 */
static void zclGenericApp_BasicResetCB( void )
{
  /* Do not reset the water metering state: a Basic Reset command must
   * not destroy pulse counters or accumulated volume.
   */
  zclGenericApp_ResetAttributesToDefaultValues();
}
/*********************************************************************
 * @fn      zclSampleApp_BatteryWarningCB
 *
 * @brief   Called to handle battery-low situation.
 *
 * @param   voltLevel - level of severity
 *
 * @return  none
 */
static void zclSampleApp_BatteryWarningCB( uint8 voltLevel )
{
  if ( voltLevel == VOLT_LEVEL_CAUTIOUS )
  {
    /* Save metering data while the supply is still usable. Do not call
     * waterMeter_NvSave() here: this callback is invoked from
     * OnBoard_CheckVoltage(), which osal_nv_write() calls itself. A
     * direct write would recurse. Ask the app task to flush instead.
     */
    if ( !waterMeter_NvWriteActive )
    {
      waterMeter_LowVoltSavePending = TRUE;
      osal_set_event( zclGenericApp_TaskID, WATER_EVT_SAVE_NV );
    }
  }
  else if ( voltLevel == VOLT_LEVEL_BAD )
  {
    /* Below VDD_MIN_NV the SDK rejects NV writes, so do not request a
     * save that cannot succeed. The last cautious-level flush is used.
     */
  }

  /* Refresh the reported battery value as soon as possible. This
   * callback runs from the ZDApp task, not from an ISR.
   */
  osal_set_event( zclGenericApp_TaskID, WATER_EVT_BATTERY );
}

/******************************************************************************
 *
 *  Functions for processing ZCL Foundation incoming Command/Response messages
 *
 *****************************************************************************/

/*********************************************************************
 * @fn      zclGenericApp_ProcessIncomingMsg
 *
 * @brief   Process ZCL Foundation incoming message
 *
 * @param   pInMsg - pointer to the received message
 *
 * @return  none
 */
static void zclGenericApp_ProcessIncomingMsg( zclIncomingMsg_t *pInMsg )
{
  switch ( pInMsg->zclHdr.commandID )
  {
#ifdef ZCL_READ
    case ZCL_CMD_READ_RSP:
      zclGenericApp_ProcessInReadRspCmd( pInMsg );
      break;
#endif
#ifdef ZCL_WRITE
    case ZCL_CMD_WRITE_RSP:
      zclGenericApp_ProcessInWriteRspCmd( pInMsg );
      break;
#endif
    case ZCL_CMD_CONFIG_REPORT:
    case ZCL_CMD_CONFIG_REPORT_RSP:
    case ZCL_CMD_READ_REPORT_CFG:
    case ZCL_CMD_READ_REPORT_CFG_RSP:
    case ZCL_CMD_REPORT:
      //bdb_ProcessIncomingReportingMsg( pInMsg );
      break;

    case ZCL_CMD_DEFAULT_RSP:
      zclGenericApp_ProcessInDefaultRspCmd( pInMsg );
      break;
#ifdef ZCL_DISCOVER
    case ZCL_CMD_DISCOVER_CMDS_RECEIVED_RSP:
      zclGenericApp_ProcessInDiscCmdsRspCmd( pInMsg );
      break;

    case ZCL_CMD_DISCOVER_CMDS_GEN_RSP:
      zclGenericApp_ProcessInDiscCmdsRspCmd( pInMsg );
      break;

    case ZCL_CMD_DISCOVER_ATTRS_RSP:
      zclGenericApp_ProcessInDiscAttrsRspCmd( pInMsg );
      break;

    case ZCL_CMD_DISCOVER_ATTRS_EXT_RSP:
      zclGenericApp_ProcessInDiscAttrsExtRspCmd( pInMsg );
      break;
#endif
    default:
      break;
  }

  if ( pInMsg->attrCmd )
    osal_mem_free( pInMsg->attrCmd );
}

#ifdef ZCL_READ
/*********************************************************************
 * @fn      zclGenericApp_ProcessInReadRspCmd
 *
 * @brief   Process the "Profile" Read Response Command
 *
 * @param   pInMsg - incoming message to process
 *
 * @return  none
 */
static uint8 zclGenericApp_ProcessInReadRspCmd( zclIncomingMsg_t *pInMsg )
{
  zclReadRspCmd_t *readRspCmd;
  uint8 i;

  readRspCmd = (zclReadRspCmd_t *)pInMsg->attrCmd;
  for (i = 0; i < readRspCmd->numAttr; i++)
  {
    // Notify the originator of the results of the original read attributes
    // attempt and, for each successfull request, the value of the requested
    // attribute
  }

  return ( TRUE );
}
#endif // ZCL_READ

#ifdef ZCL_WRITE
/*********************************************************************
 * @fn      zclGenericApp_ProcessInWriteRspCmd
 *
 * @brief   Process the "Profile" Write Response Command
 *
 * @param   pInMsg - incoming message to process
 *
 * @return  none
 */
static uint8 zclGenericApp_ProcessInWriteRspCmd( zclIncomingMsg_t *pInMsg )
{
  zclWriteRspCmd_t *writeRspCmd;
  uint8 i;

  writeRspCmd = (zclWriteRspCmd_t *)pInMsg->attrCmd;
  for ( i = 0; i < writeRspCmd->numAttr; i++ )
  {
    // Notify the device of the results of the its original write attributes
    // command.
  }

  return ( TRUE );
}
#endif // ZCL_WRITE

/*********************************************************************
 * @fn      zclGenericApp_ProcessInDefaultRspCmd
 *
 * @brief   Process the "Profile" Default Response Command
 *
 * @param   pInMsg - incoming message to process
 *
 * @return  none
 */
static uint8 zclGenericApp_ProcessInDefaultRspCmd( zclIncomingMsg_t *pInMsg )
{
  // zclDefaultRspCmd_t *defaultRspCmd = (zclDefaultRspCmd_t *)pInMsg->attrCmd;

  // Device is notified of the Default Response command.
  (void)pInMsg;

  return ( TRUE );
}

#ifdef ZCL_DISCOVER
/*********************************************************************
 * @fn      zclGenericApp_ProcessInDiscCmdsRspCmd
 *
 * @brief   Process the Discover Commands Response Command
 *
 * @param   pInMsg - incoming message to process
 *
 * @return  none
 */
static uint8 zclGenericApp_ProcessInDiscCmdsRspCmd( zclIncomingMsg_t *pInMsg )
{
  zclDiscoverCmdsCmdRsp_t *discoverRspCmd;
  uint8 i;

  discoverRspCmd = (zclDiscoverCmdsCmdRsp_t *)pInMsg->attrCmd;
  for ( i = 0; i < discoverRspCmd->numCmd; i++ )
  {
    // Device is notified of the result of its attribute discovery command.
  }

  return ( TRUE );
}

/*********************************************************************
 * @fn      zclGenericApp_ProcessInDiscAttrsRspCmd
 *
 * @brief   Process the "Profile" Discover Attributes Response Command
 *
 * @param   pInMsg - incoming message to process
 *
 * @return  none
 */
static uint8 zclGenericApp_ProcessInDiscAttrsRspCmd( zclIncomingMsg_t *pInMsg )
{
  zclDiscoverAttrsRspCmd_t *discoverRspCmd;
  uint8 i;

  discoverRspCmd = (zclDiscoverAttrsRspCmd_t *)pInMsg->attrCmd;
  for ( i = 0; i < discoverRspCmd->numAttr; i++ )
  {
    // Device is notified of the result of its attribute discovery command.
  }

  return ( TRUE );
}

/*********************************************************************
 * @fn      zclGenericApp_ProcessInDiscAttrsExtRspCmd
 *
 * @brief   Process the "Profile" Discover Attributes Extended Response Command
 *
 * @param   pInMsg - incoming message to process
 *
 * @return  none
 */
static uint8 zclGenericApp_ProcessInDiscAttrsExtRspCmd( zclIncomingMsg_t *pInMsg )
{
  zclDiscoverAttrsExtRsp_t *discoverRspCmd;
  uint8 i;

  discoverRspCmd = (zclDiscoverAttrsExtRsp_t *)pInMsg->attrCmd;
  for ( i = 0; i < discoverRspCmd->numAttr; i++ )
  {
    // Device is notified of the result of its attribute discovery command.
  }

  return ( TRUE );
}
#endif // ZCL_DISCOVER

/****************************************************************************
****************************************************************************/
