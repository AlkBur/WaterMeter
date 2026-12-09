/**************************************************************************************************
  Filename:       zcl_genericapp_data.c
  Revised:        $Date: 2014-05-12 13:14:02 -0700 (Mon, 12 May 2014) $
  Revision:       $Revision: 38502 $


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
 * INCLUDES
 */
#include "ZComDef.h"
#include "OSAL.h"
#include "AF.h"
#include "ZDConfig.h"

#include "zcl.h"
#include "zcl_general.h"
#include "zcl_ha.h"

/* GENERICAPP_TODO: Include any of the header files below to access specific cluster data
#include "zcl_poll_control.h"
#include "zcl_electrical_measurement.h"
#include "zcl_diagnostic.h"
#include "zcl_meter_identification.h"
#include "zcl_appliance_identification.h"
#include "zcl_appliance_events_alerts.h"
#include "zcl_power_profile.h"
#include "zcl_appliance_control.h"
#include "zcl_appliance_statistics.h"
#include "zcl_hvac.h"
*/

#include "zcl_genericapp.h"

/*********************************************************************
 * CONSTANTS
 */

#define GENERICAPP_DEVICE_VERSION     0
#define GENERICAPP_FLAGS              0

#define GENERICAPP_HWVERSION          1
#define GENERICAPP_ZCLVERSION         1

/* BACnet EngineeringUnits: Liters = 82 = 0x0052.
 * zcl_general.h only defines ENGINEERING_UNITS_OTHER (0x00FF), so use
 * the standard BACnet value explicitly.
 */
#define GENERICAPP_ENGINEERING_UNITS_LITERS   0x0052

/*********************************************************************
 * TYPEDEFS
 */

/*********************************************************************
 * MACROS
 */

/*********************************************************************
 * GLOBAL VARIABLES
 */

// Global attributes
const uint16 zclGenericApp_clusterRevision_all = 0x0001;

// Basic Cluster
const uint8 zclGenericApp_HWRevision = GENERICAPP_HWVERSION;
const uint8 zclGenericApp_ZCLVersion = GENERICAPP_ZCLVERSION;
const uint8 zclGenericApp_ManufacturerName[] = { 16, 'T','e','x','a','s','I','n','s','t','r','u','m','e','n','t','s' };
const uint8 zclGenericApp_ModelId[] = { 16, 'T','I','0','0','0','1',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ' };
const uint8 zclGenericApp_DateCode[] = { 16, '2','0','0','6','0','8','3','1',' ',' ',' ',' ',' ',' ',' ',' ' };
const uint8 zclGenericApp_PowerSource = POWER_SOURCE_BATTERY;

uint8 zclGenericApp_LocationDescription[17] = { 16, ' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ' };
uint8 zclGenericApp_PhysicalEnvironment = 0;
uint8 zclGenericApp_DeviceEnable = DEVICE_ENABLED;

// Identify Cluster
uint16 zclGenericApp_IdentifyTimeCold;
uint16 zclGenericApp_IdentifyTimeHot;

// Analog Input Basic Cluster constants
const uint16 zclGenericApp_EngineeringUnitsLiters = GENERICAPP_ENGINEERING_UNITS_LITERS;
const uint32 zclGenericApp_AppTypeCount = APP_TYPE_AI_COUNT;

// Analog Input Basic Cluster writable/readonly state
uint8 zclGenericApp_ColdOutOfService = 0;
uint8 zclGenericApp_HotOutOfService = 0;
uint8 zclGenericApp_ColdStatusFlag = 0x00;
uint8 zclGenericApp_HotStatusFlag = 0x00;

// Power Configuration Cluster (EP8). Two AA alkaline cells in series.
uint8 zclGenericApp_BatteryVoltage = 30;       // 3.0 V, units of 100 mV
uint8 zclGenericApp_BatteryPercentage = 200;   // 100 %, units of 0.5 %
const uint8 zclGenericApp_BatterySize = BAT_SIZE_AA;
const uint8 zclGenericApp_BatteryQuantity = 2;
const uint8 zclGenericApp_BatteryRatedVoltage = 30;       // 3.0 V
const uint8 zclGenericApp_BatteryVoltageMinThreshold = 20; // 2.0 V

/* GENERICAPP_TODO: declare attribute variables here. If its value can change,
 * initialize it in zclGenericApp_ResetAttributesToDefaultValues. If its
 * value will not change, initialize it here.
 */

#if ZCL_DISCOVER
CONST zclCommandRec_t zclGenericApp_Cmds[] =
{
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    COMMAND_BASIC_RESET_FACT_DEFAULT,
    CMD_DIR_SERVER_RECEIVED
  },

};

CONST uint8 zclCmdsArraySize = ( sizeof(zclGenericApp_Cmds) / sizeof(zclGenericApp_Cmds[0]) );
#endif // ZCL_DISCOVER

/*********************************************************************
 * ATTRIBUTE DEFINITIONS - Uses REAL cluster IDs
 *
 * Attribute IDs within each cluster must be in ascending order.
 */

CONST zclAttrRec_t zclGenericApp_AttrsCold[] =
{
  // *** General Basic Cluster Attributes ***
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_ZCL_VERSION,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_ZCLVersion
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_HW_VERSION,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_HWRevision
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_MANUFACTURER_NAME,
      ZCL_DATATYPE_CHAR_STR,
      ACCESS_CONTROL_READ,
      (void *)zclGenericApp_ManufacturerName
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_MODEL_ID,
      ZCL_DATATYPE_CHAR_STR,
      ACCESS_CONTROL_READ,
      (void *)zclGenericApp_ModelId
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_DATE_CODE,
      ZCL_DATATYPE_CHAR_STR,
      ACCESS_CONTROL_READ,
      (void *)zclGenericApp_DateCode
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_POWER_SOURCE,
      ZCL_DATATYPE_ENUM8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_PowerSource
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_LOCATION_DESC,
      ZCL_DATATYPE_CHAR_STR,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)zclGenericApp_LocationDescription
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_PHYSICAL_ENV,
      ZCL_DATATYPE_ENUM8,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_PhysicalEnvironment
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_DEVICE_ENABLED,
      ZCL_DATATYPE_BOOLEAN,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_DeviceEnable
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },

  // *** Power Configuration Cluster Attributes (EP8 only) ***
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_POWER_CFG_BATTERY_VOLTAGE,
      ZCL_DATATYPE_UINT8,
      (ACCESS_CONTROL_READ | ACCESS_REPORTABLE),
      (void *)&zclGenericApp_BatteryVoltage
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_POWER_CFG_BATTERY_PERCENTAGE_REMAINING,
      ZCL_DATATYPE_UINT8,
      (ACCESS_CONTROL_READ | ACCESS_REPORTABLE),
      (void *)&zclGenericApp_BatteryPercentage
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_POWER_CFG_BAT_SIZE,
      ZCL_DATATYPE_ENUM8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_BatterySize
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_POWER_CFG_BAT_QUANTITY,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_BatteryQuantity
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_POWER_CFG_BAT_RATED_VOLTAGE,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_BatteryRatedVoltage
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_POWER_CFG_BAT_VOLT_MIN_THRES,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_BatteryVoltageMinThreshold
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_POWER_CFG,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },

#ifdef ZCL_IDENTIFY
  // *** Identify Cluster Attributes ***
  {
    ZCL_CLUSTER_ID_GEN_IDENTIFY,
    {
      ATTRID_IDENTIFY_TIME,
      ZCL_DATATYPE_UINT16,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_IdentifyTimeCold
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_IDENTIFY,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },
#endif

  // *** Analog Input Basic Cluster Attributes ***
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_OUT_OF_SERVICE,
      ZCL_DATATYPE_BOOLEAN,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_ColdOutOfService
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_PRESENT_VALUE,
      ZCL_DATATYPE_SINGLE_PREC,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE | ACCESS_REPORTABLE),
      (void *)&waterMeter_ColdTotalLiters
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_RESOLUTION,
      ZCL_DATATYPE_SINGLE_PREC,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      NULL
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_STATUS_FLAG,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_ColdStatusFlag
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_ENGINEERING_UNITS,
      ZCL_DATATYPE_ENUM16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_EngineeringUnitsLiters
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_APP_TYPE,
      ZCL_DATATYPE_UINT32,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_AppTypeCount
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },

  // *** Simple Metering Cluster Attributes (0x0702) ***
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_CURR_SUMM_DLVD,
      ZCL_DATATYPE_UINT48,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)NULL
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_STATUS,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterStatus
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_UOM,
      ZCL_DATATYPE_ENUM8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterUom
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_MULT,
      ZCL_DATATYPE_UINT24,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterMultiplier
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_DIV,
      ZCL_DATATYPE_UINT24,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterDivisor
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_SUMM_FMTG,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterSummFmt
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_DEVICE_TYPE,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterDeviceType
    }
  },
};

CONST zclAttrRec_t zclGenericApp_AttrsHot[] =
{
  // *** General Basic Cluster Attributes ***
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_ZCL_VERSION,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_ZCLVersion
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_HW_VERSION,
      ZCL_DATATYPE_UINT8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_HWRevision
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_MANUFACTURER_NAME,
      ZCL_DATATYPE_CHAR_STR,
      ACCESS_CONTROL_READ,
      (void *)zclGenericApp_ManufacturerName
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_MODEL_ID,
      ZCL_DATATYPE_CHAR_STR,
      ACCESS_CONTROL_READ,
      (void *)zclGenericApp_ModelId
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_DATE_CODE,
      ZCL_DATATYPE_CHAR_STR,
      ACCESS_CONTROL_READ,
      (void *)zclGenericApp_DateCode
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_POWER_SOURCE,
      ZCL_DATATYPE_ENUM8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_PowerSource
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_LOCATION_DESC,
      ZCL_DATATYPE_CHAR_STR,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)zclGenericApp_LocationDescription
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_PHYSICAL_ENV,
      ZCL_DATATYPE_ENUM8,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_PhysicalEnvironment
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_BASIC_DEVICE_ENABLED,
      ZCL_DATATYPE_BOOLEAN,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_DeviceEnable
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_BASIC,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },

#ifdef ZCL_IDENTIFY
  // *** Identify Cluster Attributes ***
  {
    ZCL_CLUSTER_ID_GEN_IDENTIFY,
    {
      ATTRID_IDENTIFY_TIME,
      ZCL_DATATYPE_UINT16,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_IdentifyTimeHot
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_IDENTIFY,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },
#endif

  // *** Analog Input Basic Cluster Attributes ***
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_OUT_OF_SERVICE,
      ZCL_DATATYPE_BOOLEAN,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)&zclGenericApp_HotOutOfService
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_PRESENT_VALUE,
      ZCL_DATATYPE_SINGLE_PREC,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE | ACCESS_REPORTABLE),
      (void *)&waterMeter_HotTotalLiters
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_RESOLUTION,
      ZCL_DATATYPE_SINGLE_PREC,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      NULL
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_STATUS_FLAG,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_HotStatusFlag
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_ENGINEERING_UNITS,
      ZCL_DATATYPE_ENUM16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_EngineeringUnitsLiters
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_IOV_BASIC_APP_TYPE,
      ZCL_DATATYPE_UINT32,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_AppTypeCount
    }
  },
  {
    ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
    {
      ATTRID_CLUSTER_REVISION,
      ZCL_DATATYPE_UINT16,
      ACCESS_CONTROL_READ,
      (void *)&zclGenericApp_clusterRevision_all
    }
  },

  // *** Simple Metering Cluster Attributes (0x0702) ***
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_CURR_SUMM_DLVD,
      ZCL_DATATYPE_UINT48,
      (ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE),
      (void *)NULL
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_STATUS,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterStatus
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_UOM,
      ZCL_DATATYPE_ENUM8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterUom
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_MULT,
      ZCL_DATATYPE_UINT24,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterMultiplier
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_DIV,
      ZCL_DATATYPE_UINT24,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterDivisor
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_SUMM_FMTG,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterSummFmt
    }
  },
  {
    ZCL_CLUSTER_ID_SE_METERING,
    {
      ATTRID_SE_METERING_DEVICE_TYPE,
      ZCL_DATATYPE_BITMAP8,
      ACCESS_CONTROL_READ,
      (void *)&waterMeter_MeterDeviceType
    }
  },
};

uint8 CONST zclGenericApp_NumAttributesCold = ( sizeof(zclGenericApp_AttrsCold) / sizeof(zclGenericApp_AttrsCold[0]) );
uint8 CONST zclGenericApp_NumAttributesHot  = ( sizeof(zclGenericApp_AttrsHot)  / sizeof(zclGenericApp_AttrsHot[0]) );

/*********************************************************************
 * SIMPLE DESCRIPTOR
 */
// This is the Cluster ID List and should be filled with Application
// specific cluster IDs.
const cId_t zclGenericApp_InClusterListCold[] =
{
  ZCL_CLUSTER_ID_GEN_BASIC,
  ZCL_CLUSTER_ID_GEN_POWER_CFG,
  ZCL_CLUSTER_ID_GEN_IDENTIFY,
  ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
  ZCL_CLUSTER_ID_SE_METERING
};
#define ZCLGENERICAPP_MAX_INCLUSTERS_COLD   (sizeof(zclGenericApp_InClusterListCold) / sizeof(zclGenericApp_InClusterListCold[0]))

const cId_t zclGenericApp_InClusterListHot[] =
{
  ZCL_CLUSTER_ID_GEN_BASIC,
  ZCL_CLUSTER_ID_GEN_IDENTIFY,
  ZCL_CLUSTER_ID_GEN_ANALOG_INPUT_BASIC,
  ZCL_CLUSTER_ID_SE_METERING
};
#define ZCLGENERICAPP_MAX_INCLUSTERS_HOT    (sizeof(zclGenericApp_InClusterListHot) / sizeof(zclGenericApp_InClusterListHot[0]))


const cId_t zclGenericApp_OutClusterList[] =
{
  ZCL_CLUSTER_ID_GEN_BASIC,
};
#define ZCLGENERICAPP_MAX_OUTCLUSTERS  (sizeof(zclGenericApp_OutClusterList) / sizeof(zclGenericApp_OutClusterList[0]))


SimpleDescriptionFormat_t zclGenericApp_SimpleDescCold =
{
  GENERICAPP_ENDPOINT_COLD,                  //  int Endpoint;
  ZCL_HA_PROFILE_ID,                         //  uint16 AppProfId;
  ZCL_HA_DEVICEID_SIMPLE_SENSOR,             //  uint16 AppDeviceId;
  GENERICAPP_DEVICE_VERSION,                 //  int   AppDevVer:4;
  GENERICAPP_FLAGS,                          //  int   AppFlags:4;
  ZCLGENERICAPP_MAX_INCLUSTERS_COLD,         //  byte  AppNumInClusters;
  (cId_t *)zclGenericApp_InClusterListCold,  //  byte *pAppInClusterList;
  ZCLGENERICAPP_MAX_OUTCLUSTERS,             //  byte  AppNumInClusters;
  (cId_t *)zclGenericApp_OutClusterList      //  byte *pAppInClusterList;
};

SimpleDescriptionFormat_t zclGenericApp_SimpleDescHot =
{
  GENERICAPP_ENDPOINT_HOT,                   //  int Endpoint;
  ZCL_HA_PROFILE_ID,                         //  uint16 AppProfId;
  ZCL_HA_DEVICEID_SIMPLE_SENSOR,             //  uint16 AppDeviceId;
  GENERICAPP_DEVICE_VERSION,                 //  int   AppDevVer:4;
  GENERICAPP_FLAGS,                          //  int   AppFlags:4;
  ZCLGENERICAPP_MAX_INCLUSTERS_HOT,          //  byte  AppNumInClusters;
  (cId_t *)zclGenericApp_InClusterListHot,   //  byte *pAppInClusterList;
  ZCLGENERICAPP_MAX_OUTCLUSTERS,             //  byte  AppNumInClusters;
  (cId_t *)zclGenericApp_OutClusterList      //  byte *pAppInClusterList;
};

// Added to include ZLL Target functionality
#if defined ( BDB_TL_INITIATOR ) || defined ( BDB_TL_TARGET )
bdbTLDeviceInfo_t tlGenericApp_DeviceInfo =
{
  GENERICAPP_ENDPOINT_COLD,             //uint8 endpoint;
  ZCL_HA_PROFILE_ID,                    //uint16 profileID;
  ZCL_HA_DEVICEID_SIMPLE_SENSOR,        //uint16 deviceID;
  GENERICAPP_DEVICE_VERSION,            //uint8 version;
  GENERICAPP_NUM_GRPS                   //uint8 grpIdCnt;
};
#endif

/*********************************************************************
 * GLOBAL FUNCTIONS
 */

/*********************************************************************
 * LOCAL FUNCTIONS
 */

void zclGenericApp_ResetAttributesToDefaultValues(void)
{
  int i;

  zclGenericApp_LocationDescription[0] = 16;
  for (i = 1; i <= 16; i++)
  {
    zclGenericApp_LocationDescription[i] = ' ';
  }

  zclGenericApp_PhysicalEnvironment = PHY_UNSPECIFIED_ENV;
  zclGenericApp_DeviceEnable = DEVICE_ENABLED;

#ifdef ZCL_IDENTIFY
  zclGenericApp_IdentifyTimeCold = 0;
  zclGenericApp_IdentifyTimeHot = 0;
#endif

  /* Do not reset the water pulse counters or accumulated volumes here:
   * a Basic Reset command must not destroy metering data.
   */
}

/****************************************************************************
****************************************************************************/
