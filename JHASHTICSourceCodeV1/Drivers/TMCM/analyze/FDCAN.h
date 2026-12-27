#ifndef FDCAN_FDCAN_H_
#define FDCAN_FDCAN_H_


#include <stdbool.h>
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

// RING BUFFER FOR SLOW transmissions 
typedef struct { 
  uint32_t identifier;
  uint8_t data[8]; 
  uint8_t dlc; 
}SlowCANData_t;


typedef struct { 
  SlowCANData_t slots[FDCAN_RX_RING_SIZE]; 
  volatile uint8_t head; // Written by ISR
  volatile uint8_t tail; // Written by Main Loop
  volatile uint16_t overflowCount; 
  uint8_t rxRingBufferFlushRequested;
  uint8_t msgLost;
} FDCAN_RxRing_t;

//ping pong overwriting buffer for primary -secondary link

typedef struct {
    uint32_t identifier;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t rxTickMs;      // HAL_GetTick() at reception (for comms-timeout check)
} FastCANData_t;

typedef struct {
    FastCANData_t       buf[2];
    volatile uint8_t  activeIdx;     // 0 or 1 — index of the latest complete slot
    volatile uint32_t rxSeq;         // Increments on every new frame written
    volatile uint32_t msgLost;       // Hardware RX_FIFO0 message-lost counter
    volatile uint32_t lastFaultSeen; // Optional: sticky latch if a fault arrives mid-ms
    uint16_t overwriteCount;
} SecRxPingPong_t;

bool NewDataInPingPongBuffer(FastCANData_t *outSlot);
void ProcessSPSCMailBoxQueue(void);


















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
