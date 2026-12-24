 /*
* FDCAN.c
*
*  Created on: Mar 5, 2023
*      Author: Jonathan
*/

#include "FDCAN.h"
#include "mc_type.h"
#include "motorcontrol.h"
#include "StateMachine.h"
#include "TemperatureLogic.h"
#include "Configuration.h"
#include "EncFaults.h"
#include "StartSequence.h"
#include "StopController.h"

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>


extern FDCAN_HandleTypeDef hfdcan2;
extern FOCVars_t FOCVars[1];
extern continousControlTimer ccT;
extern Temp t;
extern logController logC;
extern stopController stopC;
extern accelControl accel;
extern CustomPI pi;
extern segmentLimits segL;
extern SecInverter secInverter;
extern TMCMController tmcmCntrllr;

//CAN variables here
uint32_t functionID,source_address, dst_address;
FDCAN_RxHeaderTypeDef   RxHeader;
uint8_t RxData[8];

extern int16_t hTargetSpeedUserDefined;
extern FOCVars_t FOCVars[1];
extern uint8_t CircleLimitationState;

void Parse_PCM_Commands(uint8_t functionID);
void Parse_SecondaryInverter_Frames(SecInverter *sI, uint8_t functionID);

/*-----Ring Buffer for FD CAN so that everything can move to the while loop ----*/
//MOVE THIS TO FDCAN.h
typedef struct { 
  uint32_t identifier;
  uint8_t data[8]; 
  uint8_t dlc; 
}FDCAN_RxSlot_t;


typedef struct { 
  FDCAN_RxSlot_t slots[FDCAN_RX_RING_SIZE]; 
  volatile uint8_t head; // Written by ISR
  volatile uint8_t tail; // Written by Main Loop
  volatile uint16_t overflowCount; 
  uint8_t rxRingBufferFlushRequested;
  uint8_t msgLost;
} FDCAN_RxRing_t;

static FDCAN_RxRing_t rxRing = {0}; // static


/* this ISR only gets data from the CAN and puts it into the rxRing. Idea is processing that data in the rxRing is in the
while loop. This is so that modification of some of the structs dont happen parallely, but only sequentially in the while loop
This is a single producer, single consumer ring buffer. producer is CAN ISR, consumer is while loop*/
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if (hfdcan->Instance != FDCAN2) { return; } // this interrupt can be used by FDCAN1 also - which we re not using now
  
  if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET)
  {
    /* Retreive Rx messages from RX FIFO0 */
    FDCAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8]={0};
    
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U){
      if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &rxHeader, rxData) == HAL_OK){
        uint8_t head=0,tail=0,nextSlot=0;
        
        head = rxRing.head; // head is next free slot. 
        tail = rxRing.tail;
        nextSlot = head + 1;
        
        if (nextSlot > (FDCAN_RX_RING_SIZE - 1)){nextSlot = 0;}
        
        if (nextSlot != tail){
          rxRing.slots[head].identifier = rxHeader.Identifier;
          uint8_t dlc = (uint8_t)(rxHeader.DataLength & 0x0FU);
          if (dlc > 8U) { dlc = 8U; }
          rxRing.slots[head].dlc = dlc;
          memcpy(rxRing.slots[head].data,rxData,8); // dest,source,no of bytes
          __iar_builtin_DMB(); // to ensure that the copy above finishes before the next line is called.
          rxRing.head = nextSlot;
        }
        else{
          /* Ring full: drain hardware FIFO into dummy header/buffer so IRQ clears */
          rxRing.overflowCount++;
        }
        memset(rxData, 0, 8U); // zero rxdata if incase the next data in the while loop is shorter.
      }   
    }
    
  }
  
  if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U) {
        rxRing.msgLost++;
    }
}


/* this function sits in the while Loop */
void ProcessRxCANQueue(void){
    uint8_t head=0,tail = 0;
    head = rxRing.head; // head is next free slot. 
    tail = rxRing.tail;
    while (tail != head){      
      // DMBS here makes sure head is read before tail is used below.
      __iar_builtin_DMB(); // thi
      RxHeader.Identifier = rxRing.slots[tail].identifier; 
      RxHeader.DataLength = rxRing.slots[tail].dlc;
      memcpy(RxData, rxRing.slots[tail].data, 8U);
      __iar_builtin_DMB(); // this is so that memcpy is done before tail in incremented.
      
      tail ++;
      if (tail > (FDCAN_RX_RING_SIZE - 1)){tail = 0;}
      rxRing.tail = tail;
      //Now Rx Header and Rx Data length is setup, we can process and parse it.
      //FDCAN_parseForMotor();
      
      if (rxRing.rxRingBufferFlushRequested){ // if reset vars is pressed, inside parseForMotor, this var gets set. We throw away all other msgs queued.
        rxRing.rxRingBufferFlushRequested = 0;
        __iar_builtin_DMB();
        rxRing.tail = rxRing.head;
        break;
      }
    }
}

/*------Recieivng fast on Rx FIFO0------------------*/
// Two buffers which we keep writing one after another into, and we also seperately keep draining in the while loop*/

typedef struct {
    uint32_t identifier;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t rxTickMs;      // HAL_GetTick() at reception (for comms-timeout check)
} CanRxSlot_t;

typedef struct {
    CanRxSlot_t       buf[2];
    volatile uint8_t  activeIdx;     // 0 or 1 — index of the latest complete slot
    volatile uint32_t rxSeq;         // Increments on every new frame written
    volatile uint32_t msgLost;       // Hardware RX_FIFO0 message-lost counter
    volatile uint32_t lastFaultSeen; // Optional: sticky latch if a fault arrives mid-ms
    uint16_t overwriteCount;
} SecRxPingPong_t;

static SecRxPingPong_t pingPongRxBuffer = {0};


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (hfdcan->Instance != FDCAN2) {  // Match your Primary FDCAN instance
        return;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef rxHeader;
        uint8_t rxData[8] = {0};

        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
        {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK)
            {
                uint8_t writeIdx = (uint8_t)(1U - pingPongRxBuffer.activeIdx); // choose the other idx, from the one you last wrote.
                CanRxSlot_t *slot = &pingPongRxBuffer.buf[writeIdx];

                uint8_t dlc = (uint8_t)(rxHeader.DataLength & 0x0FU);
                if (dlc > 8U) { dlc = 8U; }

                slot->identifier = rxHeader.Identifier;
                slot->dlc        = dlc;
                memcpy(slot->data, rxData, 8U);
                slot->rxTickMs   = HAL_GetTick();

                __iar_builtin_DMB();          // Ensure entire slot is written before flipping index
                pingPongRxBuffer.activeIdx = writeIdx;
                pingPongRxBuffer.rxSeq++; //new data recieved

                memset(rxData, 0, 8U);
            }
        }
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        pingPongRxBuffer.msgLost++; // since rxFIFO0 is in overwrite mode, the earliest,or oldest msg gets overwritten
    }
}

//HERE the reading should be faster than writing, so that you can always read before you get overwritten.
// since there are two buffers though, reading needs to only be more than half as fast as writing.
bool Primary_ReadSecPingPong(CanRxSlot_t *outSlot)
{
    static uint32_t lastSeq = 0U;

    uint32_t currentSeq = pingPongRxBuffer.rxSeq;
    if (currentSeq == lastSeq) {
        return false; // No new frame since last check
    }
    // 1. Track skipped intermediate frames (diagnostic only)
    uint32_t delta = currentSeq - lastSeq; // Unsigned wrap-safe
    if (delta > 1U) {
        pingPongRxBuffer.overwriteCount += (delta - 1U);
    }

    // 2. Retry copy if ISR wrote a new frame while we were copying
    uint32_t seqAfter;
    do {
        currentSeq = pingPongRxBuffer.rxSeq;
        uint8_t readIdx = pingPongRxBuffer.activeIdx;
        __iar_builtin_DMB();

        *outSlot = pingPongRxBuffer.buf[readIdx];

        __iar_builtin_DMB();
        seqAfter = pingPongRxBuffer.rxSeq;
    } while (seqAfter != currentSeq);
    
    lastSeq  = currentSeq;
    return true;
}



















static HAL_StatusTypeDef FDCAN_QueueTxFrame(uint32_t id, uint32_t dlc, uint8_t *data,uint8_t isCritical)
{
  
  /* Reserve 1 of the 3 hardware TX FIFO slots so telemetry never blocks brake/stop frames */
  if (!isCritical && (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) < 2U)) {
    return HAL_BUSY;
  }

  /* If all 3 TX slots are full when a critical brake frame arrives, abort queued non-active buffers */
  if (isCritical && (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0U)) {
    HAL_FDCAN_AbortTxRequest(&hfdcan2, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2);
  }
  
  FDCAN_TxHeaderTypeDef txHeader = {0};
  txHeader.Identifier = id;
  txHeader.IdType = FDCAN_EXTENDED_ID;
  txHeader.TxFrameType = FDCAN_DATA_FRAME;
  txHeader.DataLength = dlc;
  txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  txHeader.BitRateSwitch = FDCAN_BRS_OFF;
  txHeader.FDFormat = FDCAN_CLASSIC_CAN;
  txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  txHeader.MessageMarker = 0;

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &txHeader, data);
}


void FDCAN_CC_TMCM_sendRunTimeData(TMCMController *tmcm, inverter *inv)
{
  uint8_t txData[8];
  txData[0] = tmcm->inputs.indexID >> 8;
  txData[1] = tmcm->inputs.indexID;
  txData[2] = hTargetSpeedUserDefined >> 8;
  txData[3] = hTargetSpeedUserDefined;
  txData[4] = inv->invParams.currentRPM >> 8;
  txData[5] = inv->invParams.currentRPM;
  txData[6] = FOCVars[0].Iqdref.q >> 8;
  txData[7] = FOCVars[0].Iqdref.q;

  uint8_t isCritical = 0;
  FDCAN_QueueTxFrame(0x7801020, FDCAN_DLC_BYTES_8, txData,isCritical);
}

void FDCAN_CC_TMCM_sendStatusData(TMCMController *tmcm, inverter *inv)
{
  uint8_t txData[8];
  uint16_t travelDist = (uint16_t)(tmcm->trajectory.travelledDist * 100.0f);

  txData[0] = inv->invParams.motorTemp;
  txData[1] = inv->invParams.mosfetTemp;
  txData[2] = inv->invParams.DC_VOLTAGE / 2;
  txData[3] = tmcm->errs.canSendData.errReason;
  txData[4] = travelDist >> 8;
  txData[5] = travelDist;
  txData[6] = inv->invParams.phaseVoltageRMS >> 8;
  txData[7] = inv->invParams.phaseVoltageRMS;

  uint8_t isCritical = 0;
  FDCAN_QueueTxFrame(0x7811020, FDCAN_DLC_BYTES_8, txData,isCritical);
}

void FDCAN_SendStopBrakeMsg(void)  // disengage brake
{
  uint8_t txData[4] = {0, 0, 0, 0};
  uint8_t isCritical = 0;
  FDCAN_QueueTxFrame(0x18343020, FDCAN_DLC_BYTES_4, txData,isCritical);
}

void FDCAN_SendControlledBrakeMsg(void)
{
  uint8_t txData[4] = {0, 0, 1, 40}; // braking strength: 30, 40, or 50
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x18343020, FDCAN_DLC_BYTES_4, txData,isCritical);
}
void FDCAN_SendSlamBrakeMsg(void)
{

  uint16_t rpm = 300;
  uint8_t txData[4] = {(uint8_t)(rpm >> 8), (uint8_t)rpm, 1, 0};
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x18343020, FDCAN_DLC_BYTES_4, txData,isCritical);
}
void FDCAN_SendResetBrakeMsg(void)
{
  uint8_t txData[3] = {1,0,0};
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x18363020, FDCAN_DLC_BYTES_3, txData,isCritical);
}

void FDCAN_SendStartSeqAckMsg(uint8_t msgType, uint16_t currentRPM)
{
  uint8_t txData[8] = {msgType, (uint8_t)(currentRPM >> 8), (uint8_t)currentRPM, 0, 0, 0, 0, 0};
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x7841020, FDCAN_DLC_BYTES_8, txData,isCritical);
}


void FDCAN_SendPCMAckMsg(uint8_t msgType)
{
  uint8_t txData[8] = {msgType, 0, 0, 0, 0, 0, 0, 0};
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x7791020, FDCAN_DLC_BYTES_8, txData,isCritical);
}

void FDCan_SendStopLoggingMsg(void)
{
  uint8_t txData[8] = {0};
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x7831020, FDCAN_DLC_BYTES_8, txData,isCritical);
}

void FDCAN_TMCM_StopFrame(TMCMController *tm) 
{
  uint8_t txData[8] = {
      tm->errs.canSendData.errReason,
      (uint8_t)(tm->errs.canSendData.errValue >> 8),
      (uint8_t)tm->errs.canSendData.errValue,
      tm->errs.canSendData.errLoc,
      0, 0, 0, 0
  };
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(0x7821020, FDCAN_DLC_BYTES_8, txData,isCritical);
}

uint32_t generateCANID(uint8_t priority, uint8_t functionId, uint8_t dest, uint8_t src)
{
  return ((uint32_t)priority << 24) |
         ((uint32_t)functionId << 16) |
         ((uint32_t)dest << 8) |
         ((uint32_t)src);
}

void sendSecondaryInverterInitCheck(void)
{
  uint32_t frame = generateCANID(PRIORITY_TWOMOTOR_CTRL, INIT_CHECK_SECONDARY, SECONDARY_TMCM_CAN_ADDRESS, PRIMARY_TMCM_CAN_ADDRESS);
  uint8_t txData[1] = {INIT_CHECK};
  uint8_t isCritical = 1;
  FDCAN_QueueTxFrame(frame, FDCAN_DLC_BYTES_1, txData,isCritical);
}

/*
CustomErrors CheckCanInputsContinuous_wErrors(CAN_Continuous_Input *s,uint16_t firstSegmentRPM){
    
    if ((s->direction != 0xFF) && (s->direction != 0xAA)){
      return STARTMSG_ERR_POD_DIR_CMD_BAD;
    }
    
    if (firstSegmentRPM <= 400){
      return STARTMSG_ERR_POD_FIRSTSEGMENT_RPM_LESSTHAN_400;
    }
    
    return NO_FAULTS;
}
*/

uint16_t deltaID=0 ;
int16_t dRPM=0;
CustomErrors podError,inputError = NO_FAULTS;

// THIS FUNCTION NOW IS CALLED IN THE WHILE LOOP
void FDCAN_parseForMotor(void){ // This gets toggled inside the interrupt. Whenever a reception happened on the CAN

  functionID=((RxHeader.Identifier)&0xFF0000)>>16;
  source_address=(RxHeader.Identifier)&0xFF;
  dst_address = ((RxHeader.Identifier)&0xFF00) >> 8;
    
  if (dst_address != PRIMARY_TMCM_CAN_ADDRESS){
    return;
  }
  
  if (source_address == PCM_CAN_ADDRESS){
      Parse_PCM_Commands(functionID);
  }
  
  if (source_address == SECONDARY_TMCM_CAN_ADDRESS){
      Parse_SecondaryInverter_Frames(&secInverter,functionID);
  }
  
}

void Parse_PCM_Commands(uint8_t functionID){
  
  switch (functionID) {
    
  case STOP_COMMANDS:
    
    canSSIp.motorAction = RxData[0];
    
    if (canSSIp.motorAction == SS_RESET_MECHBRAKE){ // has to be checked early bcos we dont want to go to traj over.
      if (thisInverter.invParams.currentAbsRpm > 5){
        tmcmCntrllr.pendingPCM_NACK = 1;
      }else{
        tmcmCntrllr.sendBrakeResetMsg = 1;
        tmcmCntrllr.pendingPCM_ACK = 1;
      }
      break;
    }
    
    else if (canSSIp.motorAction == PCM_ENDOF_TRAJECTORY){
      break;
    }
    
    else if(canSSIp.motorAction == STOP_COASTING){ 
      setStopAction(&stopC,COASTING,NO_ACTION,NOTEVER);        //coasting all the way till stop
    }
        
    else if (canSSIp.motorAction == SS_STOP_REGEN){
      if ((thisInverter.state == INV_ERROR) ||  // dont allow regen when we have a health error, when encoder is gone, or when a mech brake is being planned.
          (thisInverter.invErrs.encoderErr == 1) ||
          (tmcmCntrllr.overallControllerState == TMCM_ERROR) ||
          (stopC.stop_bool == 1)){
        tmcmCntrllr.pendingPCM_NACK = 1;
        break;
      }
      setStopAction(&stopC,REGEN,MECHBRAKE,AT_300);            // regen till low speed and then mech brake
    }
    
    else if (canSSIp.motorAction == SS_STOP_COAST_MECH_BRAKE){                    
      setStopAction(&stopC,COASTING,MECHBRAKE,AT_300);        // coasting and then mech braking 
    }
    
    else if (canSSIp.motorAction == SS_DISENGAGE_MECHBRAKE){
      if (thisInverter.invParams.currentAbsRpm >= 5){ // dont release the brake unless we ve come to a stop
        tmcmCntrllr.pendingPCM_NACK = 1;
        return;
      }
      setStopAction(&stopC,DISENGAGE_BRAKE,NO_ACTION,NOTEVER);  // disengage brake,for manual control
      
    }
    else if (canSSIp.motorAction == SS_ENGAGE_MECHBRAKE){
       setStopAction(&stopC,MECHBRAKE,NO_ACTION,NOTEVER); // engage mech Brake immediately, for manual control
    }
    else{ // theres a 0x0a coming at end of trajectory from PcM which needs to be removed.
      chooseStopActionBasedOnRPM(thisInverter.invParams.currentAbsRpm); // any random msg also stops the pod
    }
    
    tmcmCntrllr.overallControllerState = TMCM_TRAJ_OVER;
    tmcmCntrllr.pendingPCM_ACK = 1;
    
    break;
        
  case RESET_ALL_VARS: 
      
    if (thisInverter.invParams.currentAbsRpm > 5){
      //Raise a NACK and dont do anything?
      tmcmCntrllr.pendingPCM_NACK = 1;
    }else{
      MC_StopMotor1();   // incase you press precharge when running
      MC_AcknowledgeFaultMotor1(); // MCSDK faults are cleared
      
      hTargetSpeedUserDefined = 0;
      CircleLimitationState = 0;
      
      ccT.timerOnBool = 0;
      ccT.PCM_timer = 0;
      
      DisableEncoderFltChking(&encFlts);
      ResetEncFaults(&encFlts);
      abispi.spi_FailCount = 0;
      abispi.encFaultCounter = 0;
      abispi.triggerChk = 0;
      
      resetLogController(&logC);    
      zeroAccelerationFFVars(&accel);
     
      resetStartSeqParams( &ssq);
      resetStartSeqErrorState( &ssq);
               
      PID_HandleInit(&PIDSpeedHandle_M1);   
      PID_HandleInit(&PIDIqHandle_M1);
      PID_HandleInit(&PIDIdHandle_M1);
      setCustomPIValues(&pi);
      
      resetSegmentEmergencyLimits(&segL);
      resetStopController(&stopC);
            
      //do we want to trigger a secondary inverter check? Yes, when we are doing DUAL.
      resetSecInverterVars(&secInverter);
      checkIfSecondaryInverterIsReady(1, 0);
      
      // But we dont want to cycle through the inv1 epprom loading
      if (thisInverter.invStateMc.startupOK == 1) {
        thisInverter.invErrs.errorReason = NO_FAULTS;
        thisInverter.invErrs.errorVal = 0;
        thisInverter.invErrs.encoderErr = 0;
        thisInverter.state = INV_IDLE;
        
        resetTMCMController(&tmcmCntrllr); // dont reset if startupOK ==0, cos it has the fault status.
        
        // only if we re doing DUAL will we do another CHK of inverter 2
        tmcmCntrllr.overallControllerState = (tmcmCntrllr.prefRunMode == DUAL_ONLY) ? CHK_INV2 : TMCM_IDLE;
      } else {
        thisInverter.state = INV_ERROR;
        tmcmCntrllr.overallControllerState = TMCM_ERROR;
      }
      
      thisInverter.invStateMc.resetFired = 1;
      tmcmCntrllr.pendingPCM_ACK = 1;
      rxRing.rxRingBufferFlushRequested = 1;
    }
  
    break;
    
  case SEGMENT_INDICATION:
    if (stopC.stop_bool == 0){
        uint8_t segmentid =  ((RxData[1]<<8)|(RxData[0]));
        if (segmentid != segL.segmentid){  // no duplicate segmentIDs will get processed.
          segL.segmentid = segmentid;
          segL.maxSegmentLength =  ((RxData[3]<<8)|(RxData[2]));
          segL.maxSegmentRPM =  ((RxData[5]<<8)|(RxData[4]));
          segL.bool_newSegment = 1;
          if (segL.segmentid == 1){          // so that we have the info we need to check segment breach.
                segL.firstSegmentReceived = 1;
          }
        }
    }
    
    break;
  
    
  case CONTINUOUS_DATA:
    
    canContIp.motorAction = RxData[0];
    canContIp.direction = RxData[1];
    canContIp.controlQty = ((RxData[3]<<8)|(RxData[2]));
    canContIp.indexID =  ((RxData[5]<<8)|(RxData[4]));
    
    // if we re stopping we dont need to follow data.
    if (stopC.stop_bool == 1){
      tmcmCntrllr.pendingPCM_NACK = 1;
      return;
    }
        
    if (canContIp.motorAction == MOTORON){ 
      /*check pod state, and inputs, and if both ok, check direction and start torque start seq*/
        podError = CheckPodState_wErrs(&thisInverter);
        uint16_t firstSegmentRPM = canContIp.controlQty;
        inputError = CheckCanInputsContinuous_wErrors(&canContIp,firstSegmentRPM);
        
        if (podError == NO_FAULTS && inputError==NO_FAULTS){
          
          // decide what direction you need to move based on the msg from the PCM.Here CW rotation is +1, and CCW is -1.
          //You view the pod from the back and decide the sides.
          if(canContIp.direction==0xFF){ // REVERSE FROM APP     
            if (c.positionInPod == LEFT_SIDE){tmcmCntrllr.inputs.motorRotationDir_logical = -1;} // For signFor CW = 1,left side motor needs to rotate counter clockwise.
            if (c.positionInPod == RIGHT_SIDE){tmcmCntrllr.inputs.motorRotationDir_logical = 1;} // For signFor CW = 1,right side motor needs to rotate clockwise.
          }
          else if(canContIp.direction==0xAA){ // FORWARD FROM APP
            if (c.positionInPod == LEFT_SIDE){tmcmCntrllr.inputs.motorRotationDir_logical = 1;}  // opposite for above
            if (c.positionInPod == RIGHT_SIDE){tmcmCntrllr.inputs.motorRotationDir_logical = -1;}
          }
          
          tmcmCntrllr.inputs.rampstate = RAMPUP;
          
          EnableEncoderFltChking(&encFlts);   

          tmcmCntrllr.pendingPCM_ACK = 1;
                    
          //start the StartSeq
          ssq.PCM_startCommand = 1;
          tmcmCntrllr.overallControllerState = TMCM_START_SEQ;
          tmcmCntrllr.trajectory.trajectoryRunning = 1 ; // is made zero only when we come to a complete halt.
          thisInverter.invStateMc.resetFired = 0; // is this better in tmcmController?
            
        }else{
          tmcmCntrllr.overallControllerState = TMCM_ERROR;
          if (podError == NO_FAULTS){
             setControllerErr(&tmcmCntrllr,inputError,0);
          }else{
             setControllerErr(&tmcmCntrllr,podError,0);
          }
          update_ControllerErr_TypeAndLocation(&tmcmCntrllr,PRIMARY_CONTROLLER,CNTRLLR_CAN_ERR);
                   
          //send ack with fault
          tmcmCntrllr.pendingPCM_NACK = 1;
          thisInverter.invStateMc.resetFired = 0;
        }        
    }
       
    else if (canContIp.motorAction == CC_DATA_IP){ 
      // When we first come in, we have to transition from the start seq mode, and we also need to start 
      // the timer to keep checking if the intervals btw data is 100ms.
      // after that first time, we keep checking if inde is incrementing properly and change in rpm requested is within bounds.
      
      //gemini pointed out that if you go into tmcmErr and stopC get set in the next loop, and at that time you
      //get a bad PCM msg, u will loose the orig error and get PCM BAD MSG. instead. so to protect against that
      if ((tmcmCntrllr.overallControllerState != TMCM_START_SEQ) &&
          (tmcmCntrllr.overallControllerState != TMCM_RUNNING_SINGLE) &&
          (tmcmCntrllr.overallControllerState != TMCM_RUNNING_DUAL)){
            return;}
    
      if (ssq.currentState == WAIT_PCM){
        int16_t dRPM = abs(canContIp.controlQty - thisInverter.invParams.currentAbsRpm);
        if (dRPM >= 0 && dRPM < 50){ 
          ssq.PCM_ContinousConnectionMade = 1;
          
          //start can interval Timers
          ccT.PCM_timer = 0;
          ccT.timerOnBool = 1;
          
          tmcmCntrllr.inputs.targetRPM = canContIp.controlQty;
          tmcmCntrllr.inputs.indexID = canContIp.indexID;
          
          int16_t finalTargetSpeed = (tmcmCntrllr.inputs.targetRPM / 6) * tmcmCntrllr.inputs.motorRotationDir_logical;
          
          //calculate the acceleration FF we want to apply for the first PCM command
          calculateAccelerationVars(&tmcmCntrllr, &accel,1); //here idx is always one.
  
          //and then make FF active!
          accel.ffActive = 1;
          accel.ff_newValue = 1;
          
          MC_ProgramSpeedRampMotor1(finalTargetSpeed, 90); //slightly less than 100ms 
          
        }else{
          ssq.PCM_ContinousConnectionMade = -1; // will stop the start sequence with PCM_HANDOVER_BAD_RPM fault 
        }   
      } // closes WAIT_PCM
 
      else if (ssq.currentState == TRANSITION_DONE){
        // check if values are good before doing any variable processing
        uint16_t prevIndexID = tmcmCntrllr.inputs.indexID;
        uint16_t prevTargetRPM = tmcmCntrllr.inputs.targetRPM;
        deltaID = (uint16_t)(canContIp.indexID - prevIndexID);
        
        dRPM = abs(canContIp.controlQty - prevTargetRPM);
                        
        if (deltaID == 0){ 
            tmcmCntrllr.inputs.staleFrameCount++;
            if (tmcmCntrllr.inputs.staleFrameCount >= 3){
               tmcmCntrllr.overallControllerState = TMCM_ERROR;
               setControllerErr(&tmcmCntrllr,CAN_STALE_FRAMES_WHEN_RUNNING,0);
               update_ControllerErr_TypeAndLocation(&tmcmCntrllr,PRIMARY_CONTROLLER,CNTRLLR_CAN_ERR);
               return;
            }
            return;
        }
        tmcmCntrllr.inputs.staleFrameCount = 0;       
        if ((deltaID > 0 && deltaID <= 10) && (dRPM>= 0 && dRPM < 75)){ //tried dRPM < 50, and it failed at 1200 rpm @2m/s2
          
          ccT.PCM_timer = 0; //reset Timer
          
          if (canContIp.controlQty < prevTargetRPM){ //in ramp up till we see a msg where the new value is less than the old value. MOVE THIS elsewhere?
            tmcmCntrllr.inputs.rampstate = RAMPDOWN;
          }else if (canContIp.controlQty > prevTargetRPM){
            tmcmCntrllr.inputs.rampstate = RAMPUP;
          }else if (canContIp.controlQty == prevTargetRPM){
            tmcmCntrllr.inputs.rampstate = RAMPSTEADY;
          }
          
          tmcmCntrllr.inputs.targetRPM = canContIp.controlQty;
          tmcmCntrllr.inputs.indexID = canContIp.indexID;
          int16_t finalTargetSpeed = (tmcmCntrllr.inputs.targetRPM / 6) * tmcmCntrllr.inputs.motorRotationDir_logical;
          
          //calculate the acceleration FF we want to apply for the first PCM command
          calculateAccelerationVars(&tmcmCntrllr, &accel,deltaID); //here idx is whatever the deltaID is so that acceleration remains within limits even if we skip a msg
          accel.rampupTime_ms = (uint16_t)(accel.rampupTime_secF * 1000.0f * 0.90f);//if 0.90f is 1.0 then we get no of deltaID*100ms
          accel.ff_newValue = 1;
          
          MC_ProgramSpeedRampMotor1(finalTargetSpeed, accel.rampupTime_ms);
        }else{   
          tmcmCntrllr.overallControllerState = TMCM_ERROR;
          setControllerErr(&tmcmCntrllr,PCM_BAD_CAN_MSG,0);
          update_ControllerErr_TypeAndLocation(&tmcmCntrllr,PRIMARY_CONTROLLER,CNTRLLR_CAN_ERR);
        }
      } // closes else ssq_     
    } // if data is contIP data
    
    break;
    

  default:
    break;
  }
}


void Parse_SecondaryInverter_Frames(SecInverter *sI, uint8_t functionID){
  
  switch (functionID) {
    
      case INIT_CHECK_RESPONSE:

          sI->initOK = RxData[0];
          sI->errorReason = RxData[1];
          sI->inverterRole = RxData[2];
          sI->positionInPod = RxData[3];
          sI->signForCW = RxData[4];
          sI->startDC_Voltage = RxData[5] * 2;
          sI->receievedSecondFrame = 1; 
             
          break;

      default:
        break;
  }
  
}

