#ifndef FUSANG_MOTION_AXIS_H
#define FUSANG_MOTION_AXIS_H

#include "rpc.h"

#define MOTION_PARAM_COUNT 8U

typedef struct {
    /* Indexed by the V5 motion parameter ID minus one. */
    int32_t value[MOTION_PARAM_COUNT];
} MotionParams;

bool MotionAxis_Units(const MotionParams *params, int32_t um, int32_t *units);
bool MotionAxis_Micrometres(const MotionParams *params, int32_t units, int32_t *um);
RpcResult MotionAxis_Target(const MotionParams *params, bool homed, bool relative,
                            int32_t requested_um, int32_t current_units, int32_t *target_units);

void MotionAxis_LoadParams(MotionParams *params, uint16_t address, uint32_t magic,
                           uint16_t max_rpm, int32_t max_ramp);
RpcResult MotionAxis_ParamCommand(MotionParams *params, uint16_t address, uint32_t magic,
                                  uint16_t max_rpm, int32_t max_ramp,
                                  const uint8_t request[RPC_PAYLOAD_SIZE],
                                  uint8_t reply[RPC_PAYLOAD_SIZE]);

void MotionAxis_PositionReply(uint8_t reply[RPC_PAYLOAD_SIZE], int32_t um, uint8_t flags);
RpcResult MotionAxis_CheckRequest(const uint8_t request[RPC_PAYLOAD_SIZE], uint16_t max_rpm);

#endif
