 #include "stdint.h"
#include "StartSequence.h"
#include "FDCAN.h"
#include "motorcontrol.h"
#include "Configuration.h"

#include "MotorController.h"
#include "TMCM_Controller.h"


extern FOCVars_t FOCVars[1];

void initializeStartSeqParams( startSeq *ssq_){
  ssq_->currentState = IDLE_WAITING;  
  ssq_->errorState = NO_FAULTS;
  
  ssq_->globalStartSeqTimer = 0;
  ssq_->PCM_startCommand = 0;
  ssq_->PCM_ContinousConnectionMade = 0;
  ssq_->PCM_startRPM = 0;
}

void resetStartSeqParams( startSeq *ssq_){
  ssq_->currentState = IDLE_WAITING;  
  ssq_->globalStartSeqTimer = 0;
  ssq_->PCM_startCommand = 0;
  ssq_->PCM_ContinousConnectionMade = 0;
  ssq_->PCM_startRPM = 0;
}

void resetStartSeqErrorState( startSeq *ssq_){
  ssq_->errorState = NO_FAULTS;
}

int16_t currentTorque;

CustomErrors ExecStartSeqWithPCMAndAccelFF(startSeq *ssq_,TMCMController *tmcm,inverter *inv, accelControl *a){
   
  switch (ssq_->currentState) {
    
    case IDLE_WAITING:
        if (ssq_->PCM_startCommand == 1) { 
            //Whenever we apply either a torque ramp or speed ramp, inside the calcCurrRef function we will 
            // see signForCW and apply the correct Iq. But here we dont need to do anything.
            int16_t startingTorque = START_TORQUE_IQ * tmcm->inputs.motorRotationDir_logical;
            MC_ProgramTorqueRampMotor1(startingTorque,T_RAMP_DONE);
            MC_StartMotor1();
            ssq_->globalStartSeqTimer = 0;
            ssq_->currentState = START_SEQUENCE;
        }
        break;

    case START_SEQUENCE:
      
        // 1. SUCCESS CONDITION (With Noise Debouncing)
        if (inv->invParams.currentAbsRpm >= RPM_HANDOVER) {

          // Bumpless transfer with clamping
            PID_SetUpperOutputLimit(&PIDSpeedHandle_M1, IQMAX);
            PID_SetLowerOutputLimit(&PIDSpeedHandle_M1, -IQMAX);
            
            uint16_t kiDivisor= PID_GetKIDivisor(&PIDSpeedHandle_M1);
            
            //Here current torque is electrical torque with a sign, but the the integral term in the PI loop needs to be 'logical' torque.
            //ie: it has to be +ve current for +ve speed. multiplying like below changes electrical torque back to logical torque
            //if needed because the winding is opposite.
            int16_t kickTorque=0,scaledKickTorque=0;
            kickTorque = FOCVars[0].Iqdref.q; // this has a -ve sign for FWD motion if winding is -1
            scaledKickTorque = kickTorque * 8 / 10; // 80% scaling 
            int32_t logicalTorque = (int32_t)scaledKickTorque * c.signForCWRotation; // here the torque becomes positive if moving FWD, whatever the winding direction.
            ssq_->logicalTorque = logicalTorque ; //save for usage in the next sequence.
            
            //accelerationFF term comes with the direction correctly set.            
            int32_t integralTerm = 0 ;            
            // acceleration ff subtraction for bumpless transfer
            integralTerm = kiDivisor * logicalTorque;
        
            // Directional clamping (prevent negative windup in forward direction)
            if (logicalTorque > 0 && integralTerm < 0) {
                integralTerm = 0;
            } else if (logicalTorque < 0 && integralTerm > 0) {
                integralTerm = 0;
            }
           
            PID_SetIntegralTerm(&PIDSpeedHandle_M1,integralTerm);
            
            //MC_StopMotor1();
            
            //set the internal ramp of the ST speed loop code to the current RPM.
            int16_t currentSpeed_STunits = (int16_t)((inv->invParams.currentAbsRpm * tmcm->inputs.motorRotationDir_logical)/6);  // this is also logic units.
            MC_ProgramSpeedRampMotor1(currentSpeed_STunits, 1 );
            
            //send the CAN msg to the PCM to indicate that we ve started moving and can handover
            ssq_->PCM_startRPM = inv->invParams.currentAbsRpm;
            
            //put this starting RPM into the accel so that we can get accel FF for the first msg 
            a->absPrevTargetRPM = ssq_->PCM_startRPM;
            FDCAN_SendStartSeqAckMsg(1,ssq_->PCM_startRPM);
            
            ssq_->currentState = WAIT_PCM; 
            break;
        }               

        // 2. EARLY STALL CHECK
        if (ssq_->globalStartSeqTimer >= T_STALL_CHECK) {
            if (inv->invParams.currentAbsRpm < RPM_STALL_MIN) {
                MC_StopMotor1();
                ssq_->errorState = SS_START_STALL;
                ssq_->currentState = IDLE_WAITING; 
                break;
            }
        }

        // 3. FINAL TIMEOUT
        if (ssq_->globalStartSeqTimer >= T_HANDOVER_MAX) {
            MC_StopMotor1();
            ssq_->errorState = SS_SPEED_HANDOVER_TIMEOUT;
            ssq_->currentState = IDLE_WAITING;
            break;
        }
        break;
    
    case WAIT_PCM:
        // Safety: Ensure we don't get stuck here forever if the interrupt hangs or pcm doesnt respond
        if (ssq_->globalStartSeqTimer >= T_PCM_HANDOVER) {
            MC_StopMotor1();
            ssq_->errorState = SS_PCM_HANDOVER_TIMEOUT;
            ssq_->currentState = IDLE_WAITING;
            break;
        }

        // Successful Handover Flag is set in the FDCAN interrupt
        if (ssq_->PCM_ContinousConnectionMade == 1) {
            ssq_->currentState = TRANSITION_DONE;
            break;
        }
        
        // Fail Handover Flag also set in the FDCAN interrupt
        if (ssq_->PCM_ContinousConnectionMade == -1) {
            MC_StopMotor1();
            ssq_->errorState = SS_PCM_HANDOVER_BAD_RPM;
            ssq_->currentState = IDLE_WAITING;
            break;
        }
        
        break;
      
  } // closes switch statements
  
  return ssq_->errorState;
}