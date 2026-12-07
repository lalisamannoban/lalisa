#ifndef FUSANG_BOARD_STATE_H
#define FUSANG_BOARD_STATE_H

#include "../protocol/rpc.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BOARD_READY = 0,
    BOARD_BUSY = 1,
    BOARD_STOPPING = 2,
    BOARD_STOPPED = 3,
    BOARD_FAULT = 4
} BoardStatus;

typedef struct {
    BoardStatus state;
    uint8_t busy_mask;
    uint8_t homed_mask;
    uint8_t sw_mask;
    uint8_t fault;
    bool slave_online;
} BoardState;

void BoardState_Init(BoardState *board);
void BoardState_SetBusyMask(BoardState *board, uint8_t mask);
void BoardState_SetHomedMask(BoardState *board, uint8_t mask);
void BoardState_SetSwitchMask(BoardState *board, uint8_t mask);
void BoardState_BeginStop(BoardState *board);
void BoardState_EndStop(BoardState *board);
void BoardState_LatchFault(BoardState *board, uint8_t reason);
void BoardState_Recover(BoardState *board, uint8_t invalidate_homed);
RpcResult BoardState_CheckCommand(const BoardState *board, uint8_t command);

#ifdef __cplusplus
}
#endif
#endif
