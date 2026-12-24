#include "MotorController.h"
#include "StateMachine.h"
#include "EncFaults.h"
#include "motorcontrol.h"
#include "stdlib.h"


extern FOCVars_t FOCVars[1];
extern int16_t hTargetSpeedUserDefined;
extern TMCMController tmcmCntrllr;
/*updateInverterSensorReadings()
updateCLparameters()
errors_continuous = MonitorInverterParamsContinuously()
errors_CL = MonitorClosedLoopRunning()
errors_trajectory = MonitorTrajectoryLimits()
*/


void MonitorClosedLoopRunning(inverter *inv){
  
      /* while running closed loop, if you detect motion in the opp direction , turn off.*/
       startEncoderChecking(&encFlts,inv->invParams.currentAbsRpm);
       stopEncoderChecking(&encFlts,inv->invParams.currentAbsRpm);
       if (encFlts.encoderCheckingOn){
         if (encFlts.EncoderErrFlag == 1){
            inv->invErrs.encoderErr = 1;
            inv->invErrs.errorReason = ENCODER_DIR_ERROR;
            inv->invErrs.errorVal = 0;
            return;
          }
         else if (encFlts.indexErrFlag){
            inv->invErrs.encoderErr = 1;
            inv->invErrs.errorReason = ENCODER_INDEX_ERROR;
            inv->invErrs.errorVal = 0;
             return;
         }
         else if (encFlts.transitionErrFlag){
            inv->invErrs.encoderErr = 1;
            inv->invErrs.errorReason = ENCODER_TRANSITION_ERROR;
            inv->invErrs.errorVal = 0;
            return;
         }
         else{}
        }
       
      // if we re giving large current and not moving , stop.
        uint16_t absIqRef = abs(FOCVars[0].Iqdref.q);
        if ((absIqRef > 4000) && (inv->invParams.currentAbsRpm < 5)){  //requires about 1300 to start.even with metal bed if we re giving so much and not moving,stop
          inv->invErrs.errorReason = CC_OVC_STALL;
          inv->invErrs.errorVal = 0;
          return;
        }
        
      //closed loop error condition
      uint16_t absTarget = abs(hTargetSpeedUserDefined);
      int16_t deltaRPM = 0;
      if ( absTarget > 220){ //was 100, made 150 for vinayaks pod
        deltaRPM = absTarget - inv->invParams.currentAbsRpm;
        if (deltaRPM < 0){deltaRPM = -deltaRPM;} // safe becuuse deltaRPM < 32000 always
        if(deltaRPM > ss.CL_DeltaRPMThreshold){
            inv->invErrs.errorReason = CC_CLOSED_LOOP_FAIL;
            inv->invErrs.errorVal = deltaRPM;
            return;
        }
      }    
                                  
          
             
 }   
  





/*
if controlMode == SINGLE:
  processErrorsSingle()
else:
  processErrorsDual()  
  
sotoppingLogic.


*/