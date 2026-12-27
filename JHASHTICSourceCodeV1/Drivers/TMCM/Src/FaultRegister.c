#include "FaultRegister.h"


void FaultReg_Raise(FaultRegister_t *fr, CustomErrors code) {
    if ((code == NO_FAULTS) || (code > 63U)) {  //== 0 or  > 63
        return;
    }

    uint64_t bit = ERR_BIT(code);

    fr->activeMask  |= bit;
    fr->latchedMask |= bit;

    if (fr->firstFaultCode == NO_FAULTS) {
        fr->firstFaultCode = code;
    }
}

void FaultReg_RaiseNack(FaultRegister_t *fr, NACK_Codes code){
  fr->lastNackCode = code;
}

