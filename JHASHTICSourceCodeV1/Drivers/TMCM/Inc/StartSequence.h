#ifndef START_SEQ_H_
#define START_SEQ_H_

#include "StateMachine.h"
#include "TMCM_Controller.h"
#include "MotorController.h"
#include "CustomErrors.h"

//ON GROUND(1000,2000,3500,4000,10000,5,50,600)
//LIFTED (500,800,1000,1200,1000,5,50,200)

#define T_RAMP_DONE 1000 //time to ramp up the Torque
#define T_STALL_CHECK 2000 // time before which we should see RPM_MIN movement
#define T_HANDOVER_MAX 3500 // time in which we should see RPM_HANDOVER movement
#define T_PCM_HANDOVER  4000 // time in which PCM should respond and take over

#define START_TORQUE_IQ 10000//command to start the torque
#define RPM_STALL_MIN 5 // RPM below which we consider it a stall
#define RPM_HANDOVER 50 
#define RPM_STEADYSTATE 600

enum StartState { IDLE_WAITING, START_SEQUENCE, SPEED_LOOP_SYNC,WAIT_PCM,TRANSITION_DONE };

typedef struct{
  uint8_t currentState;
  CustomErrors errorState;
  
  uint16_t globalStartSeqTimer;
  
  uint8_t PCM_startCommand;
  uint16_t PCM_startRPM;
  int8_t PCM_ContinousConnectionMade;
  
  int32_t logicalTorque;
  uint8_t speedRampStarted;
 
}startSeq;

extern startSeq ssq;

void initializeStartSeqParams( startSeq *ssq_);
CustomErrors ExecStartSeqWithPCMAndAccelFF(startSeq *ssq_,TMCMController *tmcm,inverter *inv, accelControl *a);

void resetStartSeqParams( startSeq *ssq);
void resetStartSeqErrorState( startSeq *ssq);


#endif
