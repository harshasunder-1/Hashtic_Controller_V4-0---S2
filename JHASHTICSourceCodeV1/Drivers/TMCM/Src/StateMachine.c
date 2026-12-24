//State Machine

#include "StateMachine.h"
#include "state_machine.h" //this is mcsdk state machine
#include "motorcontrol.h"

extern MCI_Handle_t * pMCI[NBR_OF_MOTORS];

extern accelControl accel;

/*
CustomErrors CheckPodState_wErrs(inverter *inv){
                      
    // whether pod is moving or not, it is already in a run state. so we dont use another start command, go to stop
    if (inv->invParams.MCSDK_STATE != IDLE){  
      return STARTMSG_ERR_MCSDK_NOT_IDLE;
    }

    if(inv->invParams.currentAbsRpm > 5){return STARTMSG_ERR_POD_NOT_STOPPED;} // only allow start if pod is stopped.
    if(inv->invErrs.errorReason != NO_FAULTS){return inv->invErrs.errorReason;} //
    
    if(inv->invStateMc.resetFired != 1){return STARTMSG_ERR_RESET_NOT_PRESSED;}
    if(inv->invStateMc.brakeState != 0){return STARTMSG_ERR_BRAKE_NOT_DISENGAGED;}
    
    return NO_FAULTS;
}
*/

uint8_t TMCM_SpeedLoop_TurnOff(void){   
    accel.ffActive = 0;
    accel.accelFF_PK_s16 = 0;
    PID_SetIntegralTerm(&PIDSpeedHandle_M1, 0);

    pMCI[0]->pSTC->TargetFinal = 0;
    pMCI[0]->pSTC->SpeedRefUnitExt = 0;
    pMCI[0]->pSTC->TorqueRef = 0;
    MC_Clear_IqdrefMotor1();
        
    MC_StopMotor1();  
    return 1;
}

uint16_t Calculate_CLDeltaRPMThreshold(uint16_t targetRpm){  //closed loop threshold scales with RPM.
  uint16_t out = 0;
  if (targetRpm <=300){
      out = targetRpm/2;
    }else{
      out  = RPM_CLOSED_LOOP_THRESHOLD_CC;
    }
  return out;
}
      

void updateClosedLoopThresholds(inverter *inv,systemState *ss){
  if (inv->invParams.currentAbsRpm > 900){ //TODO> for high acceleration we need more delta than at lower acc..so this needs to be adaptable
      ss->CL_DeltaRPMThreshold = RPM_CLOSED_LOOP_THRESHOLD_CC_HIGH;
    }else{
      ss->CL_DeltaRPMThreshold = RPM_CLOSED_LOOP_THRESHOLD_CC;
    }

}
    

//MotorControl Functions
void applyRegen(int currentDirection){
  if(currentDirection == 1){  //change this later..make it cleaner, direction from outside?
      MC_ProgramTorqueRampMotor1(-ONE_SHOT_REGEN_FIXED_IQ,300 ); 
    }else if (currentDirection == -1){
      MC_ProgramTorqueRampMotor1(ONE_SHOT_REGEN_FIXED_IQ,300 );
    }else{
      TMCM_SpeedLoop_TurnOff(); // TODO: pass error upwards 
    }
}

void incrementBrakeState(inverter *inv){
  inv->invStateMc.brakeState ++;
}

void decrementBrakeState(inverter *inv){
  inv->invStateMc.brakeState --;
}
     
uint8_t WaitmSecForStopping(logController *lc,uint16_t msec){
  // setting the lc->startTickForDelayedStop to zero resets the counter.
  
  if (lc->startTickForDelayedStop == 0){
    lc->startTickForDelayedStop = HAL_GetTick();
    if (lc->startTickForDelayedStop == 0){
      lc->startTickForDelayedStop = 1;
    }
  }
  else{
    if (HAL_GetTick() - lc->startTickForDelayedStop >= msec){
      lc->startTickForDelayedStop =0; // reset the counter after we ve successfully passed the time.
      return 1;
    }
  }
  return 0;
}

void resetLogController(logController *lc){
    lc->startTickForDelayedStop = 0; // will reset timer in WaitmSecForStopping
    lc->logStopMsgSent = 0;
}

void zeroAccelerationFFVars(accelControl *a){
  a->absTargetRPM = 0;
  a->absPrevTargetRPM = 0;
  a->deltaTargetRPM = 0;
  a->rampupTime_secF = 0;
  a->rampupTime_ms = 0;
    
  a->deltaTargetRadsec = 0;
  a->accel_Radsec2F = 0;
  a->accelTorqueEstimated = 0;
  a->accelARMS = 0;
  a->accelFF_PK_s16 = 0;
  a->prev_accelFF_PK_s16 = 0;
  a->delta_accelFF_PK_s16 = 0;
  
  a->ffActive  = 0;
  a->ff_newValue = 0;
}

void calculateAccelerationVars(TMCMController *tm, accelControl *a,uint8_t deltaIdx){
  a->absTargetRPM = tm->inputs.targetRPM; 
  a->deltaTargetRPM = a->absTargetRPM - a->absPrevTargetRPM;
  
  a->rampupTime_secF = deltaIdx*0.100f;
  
  a->deltaTargetRadsec = a->deltaTargetRPM * 0.104719755f; //2*PI / 60
  a->accel_Radsec2F = a->deltaTargetRadsec/a->rampupTime_secF; //acceleration in rad/sec2
    
  //torque = J * acceleration 
  a->accelTorqueEstimated = a->accel_Radsec2F * ESTIMATED_J_KGM2;
  a->accelARMS = a->accelTorqueEstimated/KT;
 
  // this is the accel FF, it has a sign based on the direction.
  // Convert to s16 using 32-bit int to prevent overflow before clamping
  int32_t ff_calculated = (int32_t)(a->accelARMS * ARMS_TO_S16_CONVERSION_FACTOR * (float)tm->inputs.motorRotationDir_logical);
  
  if (ff_calculated > MAX_ACCEL_FF_S16){
    ff_calculated = MAX_ACCEL_FF_S16;
  }else if (ff_calculated < -MAX_ACCEL_FF_S16){
    ff_calculated = -MAX_ACCEL_FF_S16;
  }
  a->accelFF_PK_s16 = (int16_t)ff_calculated ;
  
  //now calculate from the prev ff Value, what the new addition or subtraction to the FF should be.
  a->delta_accelFF_PK_s16 = a->accelFF_PK_s16 - a->prev_accelFF_PK_s16;
  
  a->absPrevTargetRPM = a->absTargetRPM;
  a->prev_accelFF_PK_s16 = a->accelFF_PK_s16;
}


void setCustomPIValues(CustomPI *pi){
  PID_SetKP(&PIDSpeedHandle_M1, pi->Kp);
  PID_SetKPDivisorPOW2(&PIDSpeedHandle_M1, pi->KpPow2);

  PID_SetKI(&PIDSpeedHandle_M1, pi->Ki);
  PID_SetKIDivisorPOW2(&PIDSpeedHandle_M1, pi->KiPow2); 
}

void resetInvFaults(inverter *inv){
  inv->invErrs.errorReason = NO_FAULTS;
  inv->invErrs.errorVal = 0;
}



