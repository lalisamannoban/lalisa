#include "../Shared/control/board_state.h"
#include <assert.h>

int main(void)
{
    BoardState board;
    BoardState_Init(&board);
    assert(board.state == BOARD_READY && !board.slave_online);
    assert(BoardState_CheckCommand(&board, CMD_X_MOVE_REL) == RPC_OK);
    assert(BoardState_CheckCommand(&board, 0x48U) == RPC_BAD_COMMAND);
    BoardState_SetBusyMask(&board, RPC_MASK_Z | RPC_MASK_GRIP | 0x80U);
    assert(board.state == BOARD_BUSY && board.busy_mask == (RPC_MASK_Z | RPC_MASK_GRIP));
    BoardState_SetBusyMask(&board, RPC_MASK_GRIP);
    assert(board.state == BOARD_BUSY);
    BoardState_SetBusyMask(&board, 0U);
    assert(board.state == BOARD_READY);

    BoardState_SetHomedMask(&board, 0xFFU);
    BoardState_SetSwitchMask(&board, RPC_MASK_X | RPC_MASK_GRIP);
    assert(board.homed_mask == 0x0FU && board.sw_mask == RPC_MASK_X);
    BoardState_BeginStop(&board);
    assert(board.state == BOARD_STOPPING);
    assert(BoardState_CheckCommand(&board, CMD_GRIP_ROTATE_REL) == RPC_FAULT_LOCKED);
    BoardState_EndStop(&board);
    assert(board.state == BOARD_STOPPED);
    assert(BoardState_CheckCommand(&board, CMD_Y_HOME) == RPC_FAULT_LOCKED);
    assert(BoardState_CheckCommand(&board, CMD_STATUS) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_STOP) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_RECOVER) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_VERSION) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_LED_SET) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_X_GET_POS) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_Y_GET_POS) == RPC_OK);
    assert(BoardState_CheckCommand(&board, CMD_Z_GET_POS) == RPC_OK);
    BoardState_Recover(&board, 0U);
    assert(board.state == BOARD_READY && board.homed_mask == 0x0FU);

    BoardState_LatchFault(&board, RPC_DRIVE_ERROR);
    BoardState_BeginStop(&board);
    BoardState_EndStop(&board);
    BoardState_SetBusyMask(&board, RPC_MASK_Y);
    BoardState_SetBusyMask(&board, 0U);
    assert(board.state == BOARD_FAULT && board.fault == RPC_DRIVE_ERROR);
    assert(BoardState_CheckCommand(&board, CMD_Z_SET_ZERO) == RPC_FAULT_LOCKED);
    BoardState_Recover(&board, RPC_MASK_Z | RPC_MASK_X);
    assert(board.state == BOARD_READY && board.fault == 0U);
    assert(board.homed_mask == (RPC_MASK_Y | RPC_MASK_GRIP));
    return 0;
}
