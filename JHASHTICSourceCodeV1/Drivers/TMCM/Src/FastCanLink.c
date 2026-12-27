#include "FastCANLink.h"
#include "FDCAN.h"
#include "drive_parameters.h"

#define INIT_CHECK_FROM_PRIMARY   0x70
#define INIT_CHECK_RESPONSE_FROM_SEC  0x71
#define RESET_CMD_FROM_PRIMARY  0x72

#define TORQUE_CMD_FROM_PRIMARY  0x12
#define TORQUE_RESP_FROM_SEC  0x11

void GetFastCANLinkData(PriSecCANLink *fastCanLink){

  FastCANData_t newData;
  bool newDataPresent = NewDataInPingPongBuffer(&newData);
  
  if (newDataPresent){
    uint32_t identifier = newData.identifier;
    uint8_t functionID = (identifier >> 16) & 0xFF;
    uint32_t rxTime = newData.rxTickMs;
    
    uint8_t badCMD = 0,badIqCMD=0,badDirCMD = 0;
    switch (functionID){
      
        case TORQUE_CMD_FROM_PRIMARY:{
         
            uint8_t cmdMode = newData.data[0];
            int16_t iqCmd_pod = (( newData.data[2]<<8)|( newData.data[1]));
            int8_t dir_pod = newData.data[3];
            uint8_t stopLevel = newData.data[4];
            uint8_t rxSeq = newData.data[5];
            
            if (cmdMode > RESET_FAULTS){badCMD = 1;}
            if ((iqCmd_pod > IQMAX) || (iqCmd_pod < -IQMAX)){badIqCMD = 1;}
            if ((dir_pod != 1) && (dir_pod != -1)){badDirCMD = 1;}
            
            if (badCMD || badIqCMD || badDirCMD){
              fastCanLink->badFrameFlag = 1;
            }else{
              fastCanLink->cmdMode = cmdMode;
              fastCanLink->iqCmd_pod = iqCmd_pod;
              fastCanLink->dir_pod = dir_pod;
              fastCanLink->stopLevel = stopLevel;
              fastCanLink->seq = rxSeq;
             
              // track seq counters, so that you can catch frozen sequences
              if (!fastCanLink->hasFirstSeq) {
                    fastCanLink->lastSeq       = rxSeq;
                    fastCanLink->hasFirstSeq   = 1U;
                    fastCanLink->staleSeqCount = 0U;
                } else if (rxSeq == fastCanLink->lastSeq) {
                    if (fastCanLink->staleSeqCount < 255U) {
                        fastCanLink->staleSeqCount++;
                    }
                } else {
                    fastCanLink->lastSeq       = rxSeq;
                    fastCanLink->staleSeqCount = 0U;
                }
              
                fastCanLink->lastValidRxMs = rxTime;
                fastCanLink->newFrameThisPass = 1;
              }
            } 
            break;
        
        case INIT_CHECK_FROM_PRIMARY:
          fastCanLink->initInfoReq = 1;
          break;
         
        case RESET_CMD_FROM_PRIMARY:
          fastCanLink->resetVarsReq = 1;
          
        default:
          break;
      } //closes function ID
  }
  
}