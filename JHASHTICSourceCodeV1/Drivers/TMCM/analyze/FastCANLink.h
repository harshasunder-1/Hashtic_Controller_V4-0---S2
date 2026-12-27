#ifndef FASTCANLINK_H_
#define FASTCANLINK_H_

#include "stdint.h"

typedef enum {
    IDLE_POD,       //0
    ARM_TORQUE, // 1
    RUN_TORQUE, // 2
    FALLBACK_SPEED, //3
    STOP_REGEN, // 4
    STOP_COAST, //5
    RESET_FAULTS // 6
} PriCmdMode_t;



typedef struct {
    // Decoded cyclic fields from PRI_TO_SEC_FAST_CMD
    //cmdMode,iq(1),iq(2),dir,stopLevel,seq
    uint8_t  cmdMode;       // PriCmdMode_t
    int16_t  iqCmd_pod;          // Signed Pod-frame torque command
    int8_t   dir_pod;            // +1 fwd, -1 rev, 0 neutral/unknown
    uint8_t  stopLevel;          // Monotonic StopLevel_t from Primary
    uint8_t  seq;                // 4-bit rolling sequence counter

    // Link-health & freshness tracking consumed by Stage 2 (SecMonitor_PrimaryLink)
    uint8_t  newFrameThisPass;   // 1 for one loop pass when a fresh fast frame arrives
    uint8_t  sessionActive;      // 1 while a run or stop is active; 0 only when parked in IDLE
    uint8_t  hasFirstSeq;
    uint8_t  lastSeq;
    uint8_t  staleSeqCount;
    uint8_t  badFrameFlag;       // Set if DLC, enum, or |iqCmd_pod| is invalid
    uint32_t lastValidRxMs;
    
    //events from the primary
    uint8_t initInfoReq;
    uint8_t resetVarsReq;
} PriSecCANLink;



void GetFastCANLinkData(PriSecCANLink *fastCanLink);

















#endif
