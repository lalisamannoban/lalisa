#include "../Shared/protocol/commands.h"
#include <assert.h>

int main(void)
{
    static const uint8_t control[] = {
        CMD_HEARTBEAT, CMD_STATUS, CMD_STOP, CMD_FAULT_STOP,
        CMD_RECOVER, CMD_RELEASE, CMD_VERSION, CMD_LED_SET
    };
    static const uint8_t bases[] = {CMD_X_HOME, CMD_Y_HOME, CMD_Z_HOME, CMD_GRIP_INIT};
    unsigned cmd, index, valid_count = 0U;
    uint8_t data[5] = {0xAA};

    assert(RPC_BOARD_MASTER == 1U && RPC_BOARD_SLAVE == 2U);
    assert(FW_VERSION_MAJOR == 5U && FW_VERSION_MINOR == 0U && FW_VERSION_PATCH == 0U);
    assert(RPC_CH_X == 0 && RPC_CH_Y == 1 && RPC_CH_Z == 2 && RPC_CH_GRIP == 3);
    assert(RPC_CH_CONTROL == 4 && RPC_MOTION_CHANNELS == 4);
    assert(RPC_BUSY_MASK_ALL == 0x0FU && RPC_HOMED_MASK_ALL == 0x0FU && RPC_SW_MASK_ALL == 7U);
    assert(MOTION_PARAM_SPEED_RPM == 1 && MOTION_PARAM_SCALE_DEN == 8);
    assert(GRIP_PARAM_CLAMP_SPEED == 1 && GRIP_PARAM_MOTOR_ENABLE == 10);

    for (index = 0U; index < sizeof(control); ++index) {
        assert(Cmd_ChannelOf(control[index]) == RPC_CH_CONTROL);
        assert(Cmd_IsControl(control[index]) && !Cmd_IsSlaveCommand(control[index]));
    }
    for (index = 0U; index < sizeof(bases); ++index) {
        assert(bases[index] == (index + 1U) * 0x10U);
        for (cmd = bases[index]; cmd < bases[index] + 8U; ++cmd) {
            assert(Cmd_ChannelOf((uint8_t)cmd) == (RpcChannel)index);
            assert(!Cmd_IsControl((uint8_t)cmd));
            assert(Cmd_IsSlaveCommand((uint8_t)cmd) == (index != 0U));
        }
    }
    for (cmd = 0U; cmd <= UINT8_MAX; ++cmd) {
        if (Cmd_IsValid((uint8_t)cmd)) ++valid_count;
    }
    assert(valid_count == 40U);
    assert(!Cmd_IsValid(0x18U) && !Cmd_IsValid(0x38U) && !Cmd_IsValid(0x48U));

    Cmd_WriteBe16(&data[1], 0x80FFU);
    assert(data[0] == 0xAAU && data[1] == 0x80U && data[2] == 0xFFU && data[3] == 0U);
    assert(Cmd_ReadBe16(&data[1]) == 0x80FFU);
    Cmd_WriteBe32(&data[1], 0x89ABCDEFUL);
    assert(data[1] == 0x89U && data[2] == 0xABU && data[3] == 0xCDU && data[4] == 0xEFU);
    assert(Cmd_ReadBe32(&data[1]) == 0x89ABCDEFUL);
    Cmd_WriteBe32(&data[1], (uint32_t)INT32_MIN);
    assert(Cmd_ReadBeI32(&data[1]) == INT32_MIN);
    Cmd_WriteBe32(&data[1], (uint32_t)-7200);
    assert(Cmd_ReadBeI32(&data[1]) == -7200);
    Cmd_WriteBe32(&data[1], (uint32_t)INT32_MAX);
    assert(Cmd_ReadBeI32(&data[1]) == INT32_MAX);
    return 0;
}
