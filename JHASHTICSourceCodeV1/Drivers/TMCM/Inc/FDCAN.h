#ifndef FDCAN_FDCAN_H_
#define FDCAN_FDCAN_H_

#include "stm32g4xx_hal.h"
#include "CustomErrors.h"
#include "MotorController.h"
#include "TMCM_Controller.h"

//SPSC Ring Buffer for RX -> because we may get multiple msgs quickly from the (segment indication,continuous CAN + stop msgs)
#define FDCAN_RX_RING_SIZE 8

#define PRIMARY_TMCM_CAN_ADDRESS 0x20
#define SECONDARY_TMCM_CAN_ADDRESS 0x21
#define PCM_CAN_ADDRESS 0x10

#define STOP_COMMANDS			        0x32 
#define RESET_ALL_VARS			        0x33 
#define CONTINUOUS_DATA                         0x34
#define SEGMENT_INDICATION                      0x35
//MotorActions for one shot Ramp input

#define STOP_COASTING 1  
#define MOTORON 2
#define SS_STOP_REGEN 3
#define SS_STOP_COAST_MECH_BRAKE 4
#define SS_DISENGAGE_MECHBRAKE 5
#define SS_ENGAGE_MECHBRAKE 6
#define SS_RESET_MECHBRAKE 7
#define PCM_ENDOF_TRAJECTORY 0x0A

#define RESET_TMCM 8

#define CC_DATA_IP 3


typedef struct{
  uint8_t motorAction;
  uint16_t targetRPM;
  uint16_t rampupTime;
  uint8_t direction;
  uint16_t steadyStateTime;
  uint8_t stopCommand;
}CAN_SS_Input; //single shot input

typedef struct{
  uint8_t motorAction;
  uint8_t direction;
  uint16_t controlQty;
  uint16_t indexID;
}CAN_Continuous_Input; //single shot input

extern CAN_SS_Input canSSIp;
extern CAN_Continuous_Input canContIp;

void FDCAN_parseForMotor(void);

void FDCAN_CC_TMCM_sendRunTimeData(TMCMController *tm,inverter *inv);
void FDCAN_CC_TMCM_sendStatusData(TMCMController *tm,inverter *inv);

void FDCAN_SendBrakeMsg(uint8_t breakEnable);
void FDCAN_SendPCMAckMsg(uint8_t msgType);

void FDCAN_SendStartSeqAckMsg(uint8_t msgType,uint16_t currentRPM);
uint8_t CheckCanInputsContinuous(CAN_Continuous_Input *s);
//CustomErrors CheckCanInputsContinuous_wErrors(CAN_Continuous_Input *s);
CustomErrors CheckCanInputsContinuous_wErrors(CAN_Continuous_Input *s,uint16_t firstSegmentRPM);

void ProcessRxCANQueue(void);


void FDCAN_CC_TMCM_log(void);
void FDCAN_CC_TMCM_sendRPM_To_CCM(void);

void FDCAN_SendStopBrakeMsg(void);
void FDCAN_SendControlledBrakeMsg(void);
void FDCAN_SendSlamBrakeMsg(void);
void FDCan_SendStopLoggingMsg(void);
void FDCAN_SendResetBrakeMsg(void);
void FDCAN_TMCM_StopFrame(TMCMController *tm);

uint32_t generateCANID(uint8_t priority, uint8_t functionId, uint8_t dest, uint8_t src);
void sendSecondaryInverterInitCheck(void);

extern FDCAN_HandleTypeDef hfdcan2;


#endif /* FDCAN_FDCAN_H_ */
