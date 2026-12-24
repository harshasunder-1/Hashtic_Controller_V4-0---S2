#ifndef TWOMOTOR_H_
#define TWOMOTOR_H_

#include "stdint.h"
#include "CustomErrors.h"
#include "Configuration.h"

#define PRIORITY_TWOMOTOR_CTRL 0x50
// function ID information within the frame
#define	INIT_CHECK_SECONDARY 0x70
#define	INIT_CHECK_RESPONSE 0x71
#define	TORQUE_COMMAND 0x12
#define	TORQUE_RESPONSE 0x11

//data constants
#define INIT_CHECK 01

//constants for secondary inverter setup check
#define CHECK_FAILED  0 
#define CHECK_SUCCESS 1
#define CHECK_BUSY 2

typedef struct {
  uint8_t initOK;
  uint8_t errorReason;
  uint8_t inverterRole;
  uint8_t positionInPod;
  int8_t signForCW;
  uint16_t startDC_Voltage;
  volatile uint8_t receievedSecondFrame;
}SecInverter;


typedef struct {
  uint8_t segmentid;
  uint16_t maxSegmentLength;
  uint16_t maxSegmentRPM;
  uint8_t bool_newSegment;
  uint8_t firstSegmentReceived;
  
  uint16_t currentSegmentEnd;
  
  uint16_t emergencySegmentLength;
  uint16_t emergencyStopThreshRPM;  
}segmentLimits;

extern SecInverter secInverter;

void resetSecInverterVars(SecInverter *sI);
CustomErrors CheckSecondarySetup(SecInverter *sI,Config *c);
uint8_t checkIfSecondaryInverterIsReady(uint8_t reset,uint8_t secondInvResponse);

void calculateSegmentEmergencyLimits(segmentLimits *segL);
void resetSegmentEmergencyLimits(segmentLimits *segL);
uint8_t monitorSegmentLimitBreach(segmentLimits *segL,uint16_t travelledDist,uint16_t currentAbsRPM);

#endif