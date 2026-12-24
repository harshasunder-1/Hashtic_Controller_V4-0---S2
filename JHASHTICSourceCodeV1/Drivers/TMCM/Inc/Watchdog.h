#ifndef WATCHDOG_H_
#define WATCHDOG_H_


#define WDG_CHK_STATE_MACHINE   (1U << 0)
#define WDG_CHK_TRAJ            (1U << 1)
#define WDG_CHK_PARAMS          (1U << 2)
#define WDG_CHK_HEALTH          (1U << 3)
#define WDG_CHK_CLOSED_LOOP     (1U << 4)


uint8_t checkifWarmReset(void);



#endif