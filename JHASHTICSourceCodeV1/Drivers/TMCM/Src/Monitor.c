#include "Monitor.h"
#include "SensorSnapshot.h"
#include "FaultRegister.h"
#include "CustomErrors.h"


CustomErrors mapMCSDKFaultToCustomErrors(uint16_t mcsdkFault){
  if (mcsdkFault == MC_FOC_DURATION){
    return MCSDK_MC_FOC_DURATION;
  }else if (mcsdkFault == MC_OVER_VOLT){
     return MCSDK_MC_OVER_VOLT;
  }else if (mcsdkFault == MC_UNDER_VOLT){
     return MCSDK_MC_UNDER_VOLT;
  }else if (mcsdkFault == MC_SPEED_FDBK){
     return MCSDK_MC_SPEED_FDBK;
  }else if (mcsdkFault == MC_BREAK_IN){
     return MCSDK_MC_BREAK_IN;
  }else{
    return MCSDK_OTHER_FAULTS;
  }
}

CustomErrors CheckMCSDKHealth(SensorSnapshot_t *snap){
  CustomErrors mcsdkFlt;
  if (snap->mcsdkState == FAULT_NOW){
    mcsdkFlt = mapMCSDKFaultToCustomErrors(snap->mcsdkCurrentFaults);
  }else if (snap->mcsdkState == FAULT_OVER){
    mcsdkFlt = mapMCSDKFaultToCustomErrors(snap->mcsdkOccurredFaults);
  }else{
    mcsdkFlt = NO_FAULTS;
  }
  return mcsdkFlt;
}


CustomErrors CheckTemperatureLimits(SensorSnapshot_t *snap){
  if (snap->newTempSample){
    if (snap->motorTempSensorInvalid){
      return MOTOR_THERMISTOR_CONNECTION_ERR;
    }
    else if (snap->mosfetTempSensorInvalid){
      return MOSFET_THERMISTOR_CONNECTION_ERR;
    }
    else if (snap->motorTempC > SEC_MOTOR_TEMP_LIMIT_C){
      return MOTOR_OVERTEMP_ERROR;
    }
    else if (snap->mosfetTempC > SEC_MOSFET_TEMP_LIMIT_C){
      return MOSFET_OVERTEMP_ERROR;
    }      
    else return NO_FAULTS;
  }
  
  return NO_FAULTS;
}
/*
CustomErrors Encoder_CheckDirAndIndexError(void){

}
*/

void monitorHealthVariables(SensorSnapshot_t *snap,SecMonitorCtx_t *ctx,FaultRegister_t *flt){
    
    CustomErrors occuredFlt;
    occuredFlt = CheckMCSDKHealth(snap);
    if (occuredFlt != NO_FAULTS){FaultReg_Raise(flt, occuredFlt);}
    
    occuredFlt = CheckTemperatureLimits(snap);
    if (occuredFlt != NO_FAULTS){FaultReg_Raise(flt, occuredFlt);}
    
// 4. Direction / index / transition check: stays armed even if speed dips below 10 RPM
   /* if (ctx->encoderChkArmed && (snap->absRPM >= 10U)) {
        if (Encoder_CheckDirAndIndexError(snap->signedRPM)) {
            SecFault_Raise(faults, SFLT_ENC_DIR_IDX_TRANS);
        }
    }
*/
}


void monitorSpeedCurrentRelationship_Secondary(SensorSnapshot_t *snap,SecMonitorCtx_t *ctx,FaultRegister_t *flt){

  //1. Hard overspeed backstop (protects Secondary even in open-loop torque mode)
    if (snap->absRPM > SEC_HARD_OVERSPEED_RPM) {
        FaultReg_Raise(flt, HARD_OVERSPEED_LIMIT_CROSSED);
    }
    
  //2.monitor Stall
  uint32_t absIqRef = abs(snap->iqRef);
  if (snap->absRPM <= 5U && absIqRef >=SEC_STALL_IQ_THRESH){
    if (ctx->stallTimerActive == 0){
      ctx->stallStartMs = HAL_GetTick();
      ctx->stallTimerActive = 1;
    }else{
      uint32_t now = HAL_GetTick();
      if (now - ctx->stallStartMs >= SEC_STALL_TIME_MS){
        FaultReg_Raise(flt,CC_OVC_STALL);
      }
    }
  }else{
    ctx->stallTimerActive = 0;
  }
  
}


void monitorFastCanLink_Secondary(PriSecCANLink *fastCanLink,SecMonitorCtx_t *ctx,FaultRegister_t *flt){
  if (fastCanLink->sessionActive){
    
    if (fastCanLink->badFrameFlag == 1){
      FaultReg_Raise(flt,PRI_SEC_CAN_BAD_MSG);
    }
  
  
    if ((HAL_GetTick() - fastCanLink->lastValidRxMs) > SEC_PRI_LINK_TIMEOUT_MS){
      FaultReg_Raise(flt,PRI_SEC_CAN_TIMEOUT);
    }
      
    if(fastCanLink->staleSeqCount >= SEC_STALE_SEQ_LIMIT){
      FaultReg_Raise(flt,PRI_SEC_CAN_STALEMSG_THRESH);
    }
  }
    

}

