#include "TMCM_Controller_Fns.h"

#include "CustomErrors.h"
#include "StateMachine.h"
#include "FDCAN.h"


void resetSecInverterVars(SecInverter *sI){
  
  sI->initOK = 0;
  sI->receievedSecondFrame = 0;
  sI->inverterRole = 0;
  sI->positionInPod = 0;
  sI->signForCW = 0;
  sI->startDC_Voltage = 0;
  sI->errorReason = 0;
}

CustomErrors CheckSecondarySetup(SecInverter *sI,Config *c){
  uint8_t positionInPodsOK = 0;
  
  if (sI->initOK == 1){ 
    
     if ((sI->inverterRole != SECONDARY_INVERTER) || (c->thisInverter != PRIMARY_INVERTER)) { // works because we know we re sitting in the primary inverter
      return TWOPODS_BOTH_ROLES_NOT_PRESENT;
     }
    
     if (sI->positionInPod == LEFT_SIDE){
        if (c->positionInPod == RIGHT_SIDE){
          positionInPodsOK = 1;
        }
      }
     
      if (sI->positionInPod == RIGHT_SIDE){
        if (c->positionInPod == LEFT_SIDE){
          positionInPodsOK = 1;
        }
      }
     
      if (positionInPodsOK == 0){
         return TWOPODS_BOTH_MOTORPOSITIONS_NOT_PRESENT;
      }
     
     if ((sI->signForCW != 1) && (sI->signForCW != -1)){
       return TWOPODS_BAD_SIGN_FOR_CW;
     }
     
     return NO_FAULTS;      
  }else{
    if (sI->errorReason != NO_FAULTS){
      return (CustomErrors)sI->errorReason;
    }else{
      return TWOPODS_INITFAIL_WO_REASON; 
    }
  }
}


uint8_t checkIfSecondaryInverterIsReady(uint8_t reset,uint8_t secondInvResponse){
  static uint8_t canMsgSent = 0, retryCount = 0;
  static uint32_t msgTickms = 0;

  if (reset){
    canMsgSent = 0;
    retryCount = 0;
    msgTickms = 0;
    return CHECK_BUSY;
  }
 
  if (retryCount >= 3){
      return CHECK_FAILED;
  }
    
  if (canMsgSent == 0){
    sendSecondaryInverterInitCheck();
    msgTickms = HAL_GetTick();
    canMsgSent = 1;
    return CHECK_BUSY;
  }
  
  if (secondInvResponse){
    return CHECK_SUCCESS;
  }
    
  if ((HAL_GetTick() - msgTickms) >= 50){
      canMsgSent = 0;
      retryCount += 1;
      if (retryCount >= 3){
        return CHECK_FAILED;
      }
    }
  
   return CHECK_BUSY;
}




void calculateSegmentEmergencyLimits(segmentLimits *segL){
    if (segL->segmentid == 1){segL->emergencySegmentLength = SEGMENT1_EMERGENCY_LENGTH;}
    else if (segL->segmentid == 2){segL->emergencySegmentLength = 120;}//unsused
    else if (segL->segmentid == 3){segL->emergencySegmentLength = SEGMENT3_EMERGENCY_LENGTH;} 
    
    segL->currentSegmentEnd += segL->maxSegmentLength; // unused, but could be used if we have more than 3 segments.
    
    if (segL->maxSegmentRPM > LONGSEGMENT_EMERGENCY_RPM){
      segL->emergencyStopThreshRPM = LONGSEGMENT_EMERGENCY_RPM;
    }else{
      //for those segments wich are not long segments, and max RPM is low.
      segL->emergencyStopThreshRPM = 10000; // will not thresh at all since maxRpm is < 600 and threshRPM = 10000
    }
}

uint8_t monitorSegmentLimitBreach(segmentLimits *segL,uint16_t travelledDist,uint16_t currentAbsRPM){
    if ((travelledDist > segL->emergencySegmentLength) && (currentAbsRPM > segL->emergencyStopThreshRPM)){
      return 1;}
     return 0;
}


void resetSegmentEmergencyLimits(segmentLimits *segL){
    segL->segmentid = 0;
    segL->maxSegmentLength = 0;
    segL->maxSegmentRPM = 0;
    segL->currentSegmentEnd = 0;
    segL->emergencySegmentLength = OUTER_EMERGENCY_TURNOFF_DIST; //so that it doesnt fire if we dont get a semgent can frame
    segL->emergencyStopThreshRPM = 10000;
    segL->bool_newSegment = 0;
    segL->firstSegmentReceived = 0;
}



      


