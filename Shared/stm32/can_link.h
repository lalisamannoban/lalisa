#ifndef FUSANG_CAN_LINK_H
#define FUSANG_CAN_LINK_H

#include "stm32f4xx_hal.h"
#include "../control/board_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The caller configures and starts both HAL CAN handles, including their RX
 * filters. CanLink owns their TX mailboxes. Initialize before enabling RX. */
bool CanLink_Init(uint8_t board, CAN_HandleTypeDef *upstream, CAN_HandleTypeDef *downstream);
bool CanLink_OnFrame(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *header,
                     const uint8_t payload[RPC_PAYLOAD_SIZE]);
/* Call periodically even when neither bus receives frames. */
void CanLink_Tick(void);

void CanLink_GetBoardState(BoardState *state);
/* Use global X/Y/Z/GRIP bit positions for local hardware. */
void CanLink_SetLocalMasks(uint8_t busy_mask, uint8_t homed_mask, uint8_t sw_mask);

RpcResult CanLink_PeerRequest(RpcChannel channel, const uint8_t payload[RPC_PAYLOAD_SIZE],
                              uint16_t *downstream_sequence);
/* Zero and 0x0F stop the whole peer. A nonzero reason on a full stop sends
 * CMD_FAULT_STOP. A selective stop uses CMD_STOP and its channel mask. */
RpcResult CanLink_StopPeer(uint8_t ch_mask, uint8_t reason);
RpcResult CanLink_RecoverPeer(void);
bool CanLink_PeerConnected(void);
uint8_t CanLink_PeerBusyMask(void);

/* A motion callback can complete synchronously, or return RPC_OK after
 * posting work. Pass the dispatch token with deferred reports so a worker
 * from a stopped or replaced session cannot complete another request. */
bool CanLink_CompleteDispatch(const uint8_t payload[RPC_PAYLOAD_SIZE]);
uint32_t CanLink_DispatchToken(void);
bool CanLink_PublishChannel(RpcChannel channel, uint32_t token,
                            const uint8_t payload[RPC_PAYLOAD_SIZE], RpcPhase phase);

/* Call from OnRecover to defer its reply until the hardware is checked.
 * A STOP, timeout or session replacement invalidates the token. */
uint32_t CanLink_DeferRecovery(void);
bool CanLink_PublishRecovery(uint32_t token, RpcResult result);

/* Board-supplied callbacks run in a serialized IRQ-masked section. Return
 * promptly and use nonblocking handoffs to drivers. Callbacks must not
 * reenter OnFrame or Tick. OnStop commands an immediate halt on local
 * hardware. The master forwards peer motion, STOP and RECOVER itself.
 * LED_SET is synchronous and receives the clamped request.
 * Peer completion payloads use reply layout. */
RpcResult CanLink_OnCommand(RpcChannel channel, const uint8_t payload[RPC_PAYLOAD_SIZE]);
void CanLink_OnStop(uint8_t ch_mask, uint8_t reason);
RpcResult CanLink_OnRecover(void);
void CanLink_OnPeerCompleted(RpcChannel channel, const uint8_t payload[RPC_PAYLOAD_SIZE],
                             RpcResult result);
void CanLink_OnPeerStatus(uint8_t state, uint8_t fault, uint8_t busy_mask,
                          uint8_t homed_mask, uint8_t sw_mask);

#ifdef __cplusplus
}
#endif
#endif
