#include "board_state.h"
#include <string.h>

void BoardState_Init(BoardState *board)
{
    memset(board, 0, sizeof(*board));
}

void BoardState_SetBusyMask(BoardState *board, uint8_t mask)
{
    board->busy_mask = mask & RPC_BUSY_MASK_ALL;
    if (board->state == BOARD_READY || board->state == BOARD_BUSY)
        board->state = board->busy_mask != 0U ? BOARD_BUSY : BOARD_READY;
}

void BoardState_SetHomedMask(BoardState *board, uint8_t mask)
{
    board->homed_mask = mask & RPC_HOMED_MASK_ALL;
}

void BoardState_SetSwitchMask(BoardState *board, uint8_t mask)
{
    board->sw_mask = mask & RPC_SW_MASK_ALL;
}

void BoardState_BeginStop(BoardState *board)
{
    if (board->state != BOARD_FAULT) board->state = BOARD_STOPPING;
}

void BoardState_EndStop(BoardState *board)
{
    if (board->state == BOARD_STOPPING) board->state = BOARD_STOPPED;
}

void BoardState_LatchFault(BoardState *board, uint8_t reason)
{
    board->fault = reason;
    board->state = BOARD_FAULT;
}

void BoardState_Recover(BoardState *board, uint8_t invalidate_homed)
{
    board->fault = 0U;
    board->homed_mask &= (uint8_t)~invalidate_homed;
    board->state = BOARD_READY;
    BoardState_SetBusyMask(board, board->busy_mask);
}

RpcResult BoardState_CheckCommand(const BoardState *board, uint8_t command)
{
    if (!Cmd_IsValid(command)) return RPC_BAD_COMMAND;
    if (board->state == BOARD_STOPPING || board->state == BOARD_STOPPED ||
        board->state == BOARD_FAULT) {
        if (!Cmd_IsControl(command) && command != CMD_X_GET_POS &&
            command != CMD_Y_GET_POS && command != CMD_Z_GET_POS)
            return RPC_FAULT_LOCKED;
    }
    return RPC_OK;
}
