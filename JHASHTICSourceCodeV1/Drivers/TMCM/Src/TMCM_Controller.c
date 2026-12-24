#include "TMCM_Controller.h"
#include "MotorController.h"
#include "StartSequence.h"
#include "StopController.h"
#include "EncFaults.h"
#include "FDCAN.h"

extern accelControl accel; // TODO: move this cleanly somewhere else.
extern logController logC;
extern continousControlTimer ccT;
extern segmentLimits segL;
extern int16_t hTargetSpeedUserDefined;

void update_ControllerErr_TypeAndLocation(TMCMController *tm,errLocation errL,errType errT){
  tm->errs.errLoc = errL;
  tm->errs.errType = errT;
}

void setControllerErr(TMCMController *tm,CustomErrors errReason, uint16_t errValue){
  tm->errs.errorBool = 1;
  tm->errs.errorReason = errReason;
  tm->errs.errorVal = errValue;
}
       
//sits only in primary inverter
void Exec_TMCM_Controller_Startup(TMCMController *tm,inverter *inv1, inverter *inv2){
  
  if (tm->overallControllerState == CHK_INV2){ 
    /* send msgs to secondary inverter and decides what to do based on response
    if primary itself has failed, and secondary is successful, we can run in single motor mode with secondary, though primary is where the speed loop sits
    if primary is successful and secondary is not, we can run single motor mode with primary
    if both are successful, run dual motor mode. 
    Send this mode info to the PCM. PCM should set the max acceleration in the trajectory based on this. 
    */
    uint8_t result = checkIfSecondaryInverterIsReady(0,secInverter.receievedSecondFrame);
    if (result == CHECK_FAILED){
      inv2->state = INV_ERROR;
      inv2->invErrs.errorReason = TWOPODS_NO_RESPONSE_SEC_INVERTER;
      tm->overallControllerState = DECIDE_CONTROL_MODE;
      }else if (result == CHECK_SUCCESS){
          CustomErrors secResponseOK;
          secResponseOK = CheckSecondarySetup(&secInverter,&c); //check the CAN response
          if (secResponseOK != NO_FAULTS){
              inv2->state = INV_ERROR;
              inv2->invErrs.errorReason = secResponseOK;
              tm->overallControllerState = DECIDE_CONTROL_MODE;
          }else{
            inv2->state = INV_IDLE;
            tm->overallControllerState = DECIDE_CONTROL_MODE;
          }
      }
    }
  
    if (tm->overallControllerState == DECIDE_CONTROL_MODE){ 
      
      if (tm->prefRunMode == SINGLE_PRIMARY){
        if (inv1->state == INV_IDLE){
            //single motor with primary only.
            tm->controlType = SINGLE;
            tm->mainInverter = PRIMARY;
            tm->overallControllerState = TMCM_IDLE;
        }else{
          tm->controlType = NO_RUNNING;
          tm->mainInverter = NEITHER;
          if (inv1->state == INV_ERROR){
            tm->overallControllerState = TMCM_ERROR;
            setControllerErr(tm,inv1->invErrs.errorReason,0);
            update_ControllerErr_TypeAndLocation(tm,PRIMARY_INV,INV_STARTUP_ERR);
          }
        }
      }
      else if (tm->prefRunMode == DUAL_ONLY){
        if ((inv2->state == INV_IDLE) && (inv1->state == INV_IDLE)){
            //dual motor control with speed loop in primary
            tm->controlType = DUAL;
            tm->mainInverter = PRIMARY;
            tm->overallControllerState = TMCM_IDLE;       
        }else{
          tm->controlType = NO_RUNNING;
          tm->mainInverter = NEITHER;
          if (inv1->state == INV_ERROR){
            tm->overallControllerState = TMCM_ERROR;
            setControllerErr(tm,inv1->invErrs.errorReason,0);
            update_ControllerErr_TypeAndLocation(tm,PRIMARY_INV,INV_STARTUP_ERR);}
          else{
            tm->overallControllerState = TMCM_ERROR;
            setControllerErr(tm,inv2->invErrs.errorReason,0);
            update_ControllerErr_TypeAndLocation(tm,SECONDARY_INV,INV_STARTUP_ERR);}
        }
      } // DUAL ONLY
      
    } // decide control mode.
}


void Exec_TMCM_Controller_StartSeq(TMCMController *tm,inverter *inv){
    //if dual, during startup with both motors if we run into an issue, will become hard to handle. so always start with one motor and then
    // go to dual 
      if (tm->controlType == SINGLE && tm->mainInverter == PRIMARY){  
        
         inv->state = INV_START_SEQ; 
         CustomErrors ssqError =  ExecStartSeqWithPCMAndAccelFF(&ssq,tm,inv,&accel); // In this feature, motor is turned off from within only
         if (ssqError != NO_FAULTS){
              tm->overallControllerState = TMCM_ERROR;
              setControllerErr(tm,ssqError,0);
              update_ControllerErr_TypeAndLocation(tm,PRIMARY_CONTROLLER,CNTRLLR_STSEQ_ERR);      
              ssq.globalStartSeqTimer = 0;
              return;
          }
         if (ssq.currentState == TRANSITION_DONE){
           /* PCM must have sent valid segment limits before handing over closed-loop control */
            if (segL.firstSegmentReceived == 0)
            {
              tm->overallControllerState = TMCM_ERROR;
              setControllerErr(tm, SS_SEGMENT_DATA_MISSING_AT_HANDOVER, 0);
              update_ControllerErr_TypeAndLocation(tm, PRIMARY_CONTROLLER, CNTRLLR_CAN_ERR);
              ssq.globalStartSeqTimer = 0;
              return;
            }
             tm->overallControllerState = TMCM_RUNNING_SINGLE;
             inv->state = INV_PCM_SPEED_LOOP;
             return;
          }
      }
      
      else if (tm->controlType == SINGLE && tm->mainInverter == SECONDARY){
        // send CAN MSGS
        tm->overallControllerState = TMCM_RUNNING_SINGLE; 
        return;
      }
      
      else if (tm->controlType == DUAL && tm->mainInverter == PRIMARY){
        //do something else.
        tm->overallControllerState = TMCM_RUNNING_DUAL; 
        return;
      }          
}
              
   
void Exec_TMCM_Controller_Run(TMCMController *tm,inverter *inv){
            
    if (tm->controlType == SINGLE && tm->mainInverter == PRIMARY){ 
        //1. This is only the turn off case for a full run without errs, and when we are in INV PCM SPEED LOOP
          if (tm->inputs.rampstate == RAMPDOWN){ // this is turn off signal at end of operation of all segments.Doesnt fire when we press the ui button for manual regen and brake
            if (inv->invParams.currentAbsRpm < REGEN_TURNOFF_RPM){
                setStopAction(&stopC,MECHBRAKE,NO_ACTION,NOTEVER);
                tm->overallControllerState = TMCM_TRAJ_OVER;
              }
          }
      }
}
    

void Exec_TMCM_Controller_TrajectoryChecks(TMCMController *tm,inverter *inv,segmentLimits *segL){   
    //TRAJECTORY CONTROL
    if (tm->trajectory.trajectoryRunning == 1){
      
      //1. sets a hard limit on how far we can travel in a run.whatever the state, brake - will fire even when in error
      // fire only once
       if ((tm->errs.errorReason != TRAJECTORY_OUTER_LIMIT_BREACHED) && 
            (tm->trajectory.travelledDist >= OUTER_EMERGENCY_TURNOFF_DIST)){ 
              tm->overallControllerState = TMCM_TRAJ_STOP;
              setControllerErr(tm,TRAJECTORY_OUTER_LIMIT_BREACHED,0);
              update_ControllerErr_TypeAndLocation(tm,PRIMARY_CONTROLLER,CNTRLLR_TRAJ_ERR);  
              setCanData(tm,tm->errs.errorReason,tm->errs.errorVal, tm->errs.errLoc);
         } // SLAMBRAKE HERE
       
       //2. calculate segment limits
       if (segL->bool_newSegment){
          calculateSegmentEmergencyLimits(segL);
          segL->bool_newSegment = 0;
        }
       
       /* 3. Segment end + 5 m overrun (MECHBRAKE):
          Fires if outer limit hasn't latched; escalates an active segment-speed
          breach (still waiting >300 RPM) or coasting/regen fault stop to MECHBRAKE. */
       
       //this is there because if there is an inv health check fault after a trajectory error, the err Reason gets over written
       // and this part may run again. so over there we make the mech brake active, and here check if it is active, and only if its not do the
       //the check.(confusing!!) for check 3 also
       uint8_t mechBrakeQueuedOrActive = (stopC.action1 == SLAMBRAKE) ||
                                  (stopC.action1 == MECHBRAKE) ||
                                  (stopC.action2 == MECHBRAKE);
       
        if ((segL->currentSegmentEnd > 0) && (!mechBrakeQueuedOrActive) &&
            (tm->errs.errorReason != TRAJECTORY_OUTER_LIMIT_BREACHED) &&
            (tm->errs.errorReason != TRAJECTORY_SEGMENT_END_BREACHED) &&
            (tm->trajectory.travelledDist > ((float)segL->currentSegmentEnd + 5.0f)))
          {
            tm->overallControllerState = TMCM_TRAJ_STOP;
            setControllerErr(tm, TRAJECTORY_SEGMENT_END_BREACHED, (uint16_t)segL->currentSegmentEnd);
            update_ControllerErr_TypeAndLocation(tm, PRIMARY_CONTROLLER, CNTRLLR_TRAJ_ERR);
            setCanData(tm, tm->errs.errorReason, tm->errs.errorVal, tm->errs.errLoc);
          }
      
       //4.segment stopping! whatever the state, error or running. only check if outer limit check hasnt passed, or this ones
      // own check is not passed.dont keep checking.
        if ((tm->errs.errorReason != TRAJECTORY_OUTER_LIMIT_BREACHED) &&
            (tm->errs.errorReason != TRAJECTORY_SEGMENT_END_BREACHED) &&
            (tm->errs.errorReason != TRAJECTORY_SEGMENT_LIMIT_BREACHED) &&
            (!mechBrakeQueuedOrActive)){ 
               uint8_t breachState = monitorSegmentLimitBreach(segL,(uint16_t)tm->trajectory.travelledDist,inv->invParams.currentAbsRpm);
               if (breachState==1){
                    tm->overallControllerState = TMCM_TRAJ_STOP;
                    setControllerErr(tm,TRAJECTORY_SEGMENT_LIMIT_BREACHED,0);
                    update_ControllerErr_TypeAndLocation(tm,PRIMARY_CONTROLLER,CNTRLLR_TRAJ_ERR);
                    setCanData(tm,tm->errs.errorReason,tm->errs.errorVal, tm->errs.errLoc);
               }
          }
                      
    } // closes if trajectory == 1
}
         


void chooseStopActionBasedOnRPM(uint16_t currentAbsRPM){
  uint8_t regenForbidden = (thisInverter.state == INV_ERROR) ||
                           (thisInverter.invErrs.encoderErr == 1);
  if ((currentAbsRPM > 500) && (!regenForbidden)){
    setStopAction(&stopC, REGEN, MECHBRAKE, AT_150);
  } else if (currentAbsRPM >= AT_150){
    setStopAction(&stopC, COASTING, MECHBRAKE, AT_150);
  } else {
    setStopAction(&stopC, MECHBRAKE, NO_ACTION, NOTEVER);
  }
}

void setCanData(TMCMController *tm,CustomErrors errReason, uint16_t errValue, errLocation errLoc){
  tm->errs.canSendData.errReason = errReason;
  tm->errs.canSendData.errValue = errValue;
  tm->errs.canSendData.errLoc = errLoc;
}

void resetTMCM_CAN_ErrorSignal(TMCMController *tm){
  setCanData(tm,NO_FAULTS,0,NOWHERE);
}
     
void Exec_TMCM_Controller_Errors(TMCMController *tm,inverter *inv){
  
  // if you come into TMCM_Error, you run through once, and set the stop action.
  // then turn off the monitoring of closed loop operation, and stop looking at continuous CAN msgs also, and the OVF.
  // TMCM controller moves to a stopping state, where only trajectory checking runs, for emergency stop.  
    
    if (tm->controlType == NO_RUNNING){
      // go to TRAJ_OVER, but 
      setStopAction(&stopC,NO_ACTION,NO_ACTION,NOTEVER);
      setCanData(tm,tm->errs.errorReason,tm->errs.errorVal, tm->errs.errLoc);
      tm->overallControllerState = TMCM_TRAJ_OVER;
    } 
    if (tm->controlType == SINGLE && tm->mainInverter == PRIMARY){ 
      
        if (tm->errs.errLoc == PRIMARY_CONTROLLER){   
            // these errors run only once.
            if (tm->errs.stopActionTriggered == 0){          
                if (tm->errs.errType == CNTRLLR_STSEQ_ERR){             //2.Start Seq Errs
                  setStopAction(&stopC,COASTING,NO_ACTION,NOTEVER);     // MC/Stop already commanded. So nothing to do here.
                }               
                else if (tm->errs.errType == CNTRLLR_CAN_ERR){               //3. PCM_CAN Errors
                  if (tm->trajectory.trajectoryRunning == 1){
                    chooseStopActionBasedOnRPM(inv->invParams.currentAbsRpm);
                  }else{
                    setStopAction(&stopC,COASTING,NO_ACTION,NOTEVER);  // starting CAN msg errors
                  }
                }
                setCanData(tm,tm->errs.errorReason,tm->errs.errorVal, tm->errs.errLoc);
                tm->errs.stopActionTriggered  = 1;      //this var is there so that if theres a segment traj breach, we slam brake immeiately.
                
              }       
        }                                                                     // closes primary controller
    
        if (tm->errs.errLoc == PRIMARY_INV){            
            if (tm->errs.stopActionTriggered == 0){
              if (inv->invErrs.encoderErr == 1){ // ABI-SPI,and ENCODER ERRS
                  setStopAction(&stopC,COASTING, MECHBRAKE, AT_300);        //coasting all the way till stop
              }
              else if ((inv->invErrs.errorReason == MCSDK_MC_OVER_VOLT) ||(inv->invErrs.errorReason == MCSDK_MC_BREAK_IN)) {
                  setStopAction(&stopC, COASTING, MECHBRAKE, AT_300);
              }
              else if ((inv->invErrs.errorReason >= MCSDK_MC_FOC_DURATION) && (inv->invErrs.errorReason <= MCSDK_OTHER_FAULTS)) {
                  setStopAction(&stopC, COASTING, MECHBRAKE, AT_300); // undervolt, speed feedback,and break in ->MCSDK makes PWM off, so no other option.
              }
              else if ((inv->invErrs.errorReason == MOSFET_OVERTEMP_ERROR) || (inv->invErrs.errorReason == MOTOR_OVERTEMP_ERROR)){
                  setStopAction(&stopC, COASTING, MECHBRAKE, AT_300); // so we can cool a bit and slow down a bit before breaking
                }
              else{
                  chooseStopActionBasedOnRPM(inv->invParams.currentAbsRpm);// only closed loop, stall
              }
                setCanData(tm,inv->invErrs.errorReason,inv->invErrs.errorVal, tm->errs.errLoc);
                tm->errs.stopActionTriggered = 1;
            }
        } // closes primary inv
        
        
        tm->overallControllerState = TMCM_TRAJ_OVER;
    }   //closes in single and primary
  
} // closes fn
    

void Exec_TMCM_Controller_TrajStop(TMCMController *tm,inverter *inv){
    
    if (tm->controlType == SINGLE && tm->mainInverter == PRIMARY){ 
    // these errors can run even if other errors have been triggered.
        if (tm->errs.errType == CNTRLLR_TRAJ_ERR){
            // 1 - outer limit 
            if (tm->errs.errorReason == TRAJECTORY_OUTER_LIMIT_BREACHED){
                setStopAction(&stopC,SLAMBRAKE,NO_ACTION,NOTEVER);
                tm->errs.stopActionTriggered = 1;
            }
            // 2 - segment end. Here we might have fired an err, and that err might be encoder err, so we have to chk before we do regen.
            // Also we might have fired mech brake already in whch case we dont need to do anything.Calling choose Action based on RPM,might then release it back to coasting!
            else if (tm->errs.errorReason == TRAJECTORY_SEGMENT_END_BREACHED){
                uint8_t brakeAlreadyActive = (stopC.action1 == SLAMBRAKE) || (stopC.action1 == MECHBRAKE) ||
                                               ((stopC.action2 == MECHBRAKE) && (stopC.action2_Done == FINISHED));
                if (!brakeAlreadyActive){
                  // prior segment limit breached hasnt stopped the pod fully, and it hasnt fired the mech brake also.
                  if (tm->errs.stopActionTriggered ==1){ // REGEN/COASTING
                     setStopAction(&stopC, MECHBRAKE, NO_ACTION, NOTEVER);
                  }
                  else if ((inv->state == INV_ERROR) || (inv->invErrs.encoderErr == 1)){  
                    setStopAction(&stopC, COASTING, MECHBRAKE, AT_150);   /* Cannot regenerate if PWM/encoder is already faulted; coast to brake */
                  }else{
                    chooseStopActionBasedOnRPM(inv->invParams.currentAbsRpm);
                  }
                  tm->errs.stopActionTriggered = 1;
                }
            }// closes traj segment end chk
            // 3. we fail a speed check at one of the long segments.
            else if (tm->errs.errorReason == TRAJECTORY_SEGMENT_LIMIT_BREACHED){
              if (tm->errs.stopActionTriggered == 1){  //if weve already triggered a stop action
                  setStopAction(&stopC,SLAMBRAKE,NO_ACTION,NOTEVER);
              }else{  // but if not for some reason, and if we re running,(command from user is such), we apply regen and then brake as soon as possible
                  setStopAction(&stopC,REGEN,MECHBRAKE,AT_300);
                  tm->errs.stopActionTriggered = 1;
              }
            }
            tm->overallControllerState = TMCM_TRAJ_OVER;
        } // closes if controller Traj Error
    }
}
        
          
void Exec_TMCM_Controller_TrajOver(TMCMController *tm,inverter *inv){
       
      // we always end over here.
      if (stopC.stop_bool == 1){
        
        if (inv->state != INV_ERROR){
          inv->state = INV_OPEN_LOOP;  // turning OFF is always open loop
        }
        
        ccT.timerOnBool = 0;
        DisableEncoderFltChking(&encFlts);
        hTargetSpeedUserDefined=0; 
        resetStartSeqParams(&ssq); // incase a fault hits during a start seq.
        accel.ffActive = 0;
        
        
        applyStopAction1(&stopC,tm);
        applyStopAction2(&stopC,inv->invParams.currentAbsRpm);
        
        
        if (tm->trajectory.trajectoryRunning == 1){             //handles case where we have a fault during startup and nothing runs
          if (stopC.action1_Done==FINISHED && stopC.action2_Done==FINISHED){
              if (inv->invParams.currentAbsRpm < 50){
                  if (logC.logStopMsgSent == 0){
                    if(WaitmSecForStopping(&logC,2000) == 1){  //start a X sec timer, and then send the stop logging msg
                      FDCan_SendStopLoggingMsg();
                      logC.logStopMsgSent = 1;                   
                      tm->trajectory.trajectoryRunning = 0;
                    }
                  }
             }else{
                // will make the timer overflow only when speed is below 50 continuously for 2 sec
                logC.startTickForDelayedStop = 0; // will reset timer in WaitmSecForStopping
             }
          } // closes both actions are finished
        }
      } //closes if stopC bool == 1
  
      
}
            
         
void resetTMCMController(TMCMController *tm)
{
  tm->inputs.motorRotationDir_logical = 0;
  tm->inputs.targetRPM = 0;
  tm->inputs.indexID = 0;
  tm->inputs.rampstate = RAMPOFF;
  tm->inputs.staleFrameCount = 0;

  tm->errs.errType = NO_ERROR;
  tm->errs.errLoc = NOWHERE;
  tm->errs.errorBool = 0;
  tm->errs.errorReason = NO_FAULTS;
  tm->errs.errorVal = 0;
  tm->errs.stopActionTriggered = 0;
  resetTMCM_CAN_ErrorSignal(tm);

  tm->trajectory.trajectoryRunning = 0;
  tm->trajectory.travelledDist = 0.0f;
  
  tm->pendingPCM_ACK = 0;
  tm->pendingPCM_NACK = 0;
  tm->sendPCMTelemetry = 0;
  tm->sendBrakeResetMsg = 0;
}
          
            
void TMCM_Controller_LatchInverterFault(TMCMController *tm,inverter *inv, errType faultCategory)
{
  inv->state = INV_ERROR;

  if ((tm->overallControllerState != TMCM_TRAJ_STOP) &&  // if we re not already in an error,
      (tm->overallControllerState != TMCM_TRAJ_OVER))
  {
    if ((faultCategory == INV_HEALTH_ERR) || (inv->invErrs.encoderErr == 1)) {
      TMCM_SpeedLoop_TurnOff();
    }
    
    tm->overallControllerState = TMCM_ERROR;
    update_ControllerErr_TypeAndLocation(tm, PRIMARY_INV, faultCategory);
  }
  else  // if we re already in a trajectory stopping condition and an error has come,
  { 
    if (tm->errs.errType == INV_HEALTH_ERR){
      // if previously we already had an INV_HEALTH ERROR we dont need to do anything, its already being handled.
      return;
    }
    uint8_t stopOverridden = 0;
    uint8_t mechBrakeAlreadyActive = (stopC.action1 == SLAMBRAKE) ||
                                     (stopC.action1 == MECHBRAKE) ||
                                     ((stopC.action2 == MECHBRAKE) && (stopC.action2_Done == FINISHED));
    
    /* for any health error, we need to just go into  COASTING and mech Brake.
       For ENCODER_SPI_READ_FAIL & ENCODER_ABI_SPI_DELTA, we cant do REGEN anymore.
       For MOTOR_OVERTEMP_ERROR & MOSFET_OVERTEMP_ERROR, we cant do regen anymore
       For any MCSDK fault, PWM will cut, so we cant do regen there also.
    */
    if (!mechBrakeAlreadyActive) { // PWM is cut do cant do REGEN.
      TMCM_SpeedLoop_TurnOff(); // fixes a bug where if u get a traj stop and in the same cycle a inv health error,code cycles btw the traj stop error and the  inv health error without ever coming to a stop.
      setStopAction(&stopC, COASTING, MECHBRAKE, AT_300);
      stopOverridden = 1;
    }
    
    // Log the second fault transition (even if SLAMBRAKE was preserved)
    if (stopOverridden || (stopC.action1 != SLAMBRAKE)) {
      setControllerErr(tm, inv->invErrs.errorReason, inv->invErrs.errorVal);
      update_ControllerErr_TypeAndLocation(tm, PRIMARY_INV, faultCategory);
      tm->errs.stopActionTriggered = 1; // needed for trajectory error to not apply regen.
      setCanData(tm,inv->invErrs.errorReason,inv->invErrs.errorVal, tm->errs.errLoc);
    }
    
    // Advance out of TMCM_TRAJ_STOP so Exec_TMCM_Controller_TrajOver() sends the CAN brake frame
    // fixes a bug where if u get a traj stop and in the same cycle a inv health error,code cycles btw the traj stop error and
    if (tm->overallControllerState == TMCM_TRAJ_STOP) {
      TMCM_SpeedLoop_TurnOff();
      tm->overallControllerState = TMCM_TRAJ_OVER;
    }
    
  } // closes else section
  
}
            
     
          
          
           
         
