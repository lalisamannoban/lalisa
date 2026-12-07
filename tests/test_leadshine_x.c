#include "leadshine_x.h"
#include "rs485_master.h"
#include "eeprom_io.h"
#include "main.h"
#include <assert.h>

struct GPIO_TypeDef { unsigned unused; };
GPIO_TypeDef test_gpio;
RTC_TypeDef test_rtc;
static bool switch_active, stick_on_retreat, cancelled;
static uint32_t now;
static int16_t speed;
static int16_t jogs[4];
static unsigned jog_count, stops, zeroes, driver_homes;
static uint16_t status_word = 0x0013U; /* iSV2-RS enabled idle: RDY | RUN | INP */
static uint16_t velocity_word = 0xFFFFU; /* -1 rpm idle noise */
static uint16_t di_regs[6] = {0x83U, 0U, 0U, 0U, 0U, 0U};
static int32_t drive_position;
static uint16_t last_pr_mode;
static int32_t last_pr_target;

uint32_t HAL_GetTick(void) { return now; }
void osDelay(uint32_t ticks) { now += ticks; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == SW1_GPIO_Port && pin == SW1_Pin);
    return switch_active ? GPIO_PIN_RESET : GPIO_PIN_SET;
}

void ModbusRtu_Cancel(void) { cancelled = true; }
bool ModbusRtu_Cancelled(void) { return cancelled; }

uint16_t ModbusRtu_Crc16(const uint8_t *data, unsigned size)
{
    (void)data;
    (void)size;
    assert(false); /* The EEPROM in this fixture has no saved record. */
    return 0U;
}

bool M24C64_Read(uint16_t address, uint8_t *data, uint16_t size)
{
    (void)address;
    (void)data;
    (void)size;
    return false;
}

bool M24C64_Write(uint16_t address, uint8_t *data, uint16_t size)
{
    (void)address;
    (void)data;
    (void)size;
    assert(false);
    return false;
}

RpcResult Rs485Master_ReadRegs(uint8_t addr, uint16_t reg, uint16_t count, uint16_t *out,
                              uint32_t timeout)
{
    assert(addr == 1U && timeout == 25U);
    if (reg == 0x602CU) {
        uint32_t bits = (uint32_t)drive_position;
        assert(count == 2U);
        out[0] = (uint16_t)(bits >> 16);
        out[1] = (uint16_t)bits;
    } else if (reg >= 0x0401U && reg <= 0x040BU && ((reg - 0x0401U) & 1U) == 0U) {
        assert(count == 1U);
        *out = di_regs[(reg - 0x0401U) / 2U];
    } else {
        assert(count == 1U && (reg == 0x0B05U || reg == 0x0B09U));
        *out = reg == 0x0B05U ? status_word : velocity_word;
    }
    return RPC_OK;
}

RpcResult ModbusRtu_ReadGuarded(uint8_t addr, uint16_t reg, uint16_t *out, uint32_t timeout,
                               bool (*switch_hit)(void))
{
    return switch_hit() ? RPC_LIMIT_HIT : Rs485Master_ReadRegs(addr, reg, 1U, out, timeout);
}

RpcResult Rs485Master_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *values,
                               uint16_t count, uint32_t timeout)
{
    assert(addr == 1U && timeout == 25U);
    if (reg == 0x6208U) {
        assert(count == 6U);
        last_pr_mode = values[0];
        last_pr_target = (int32_t)(((uint32_t)values[1] << 16) | values[2]);
        speed = (int16_t)values[3];
    } else {
        assert(reg == 0x600FU && count == 4U);
    }
    return RPC_OK;
}

RpcResult ModbusRtu_WriteReg(uint8_t addr, uint16_t reg, uint16_t value, uint32_t timeout,
                            bool retry)
{
    assert(addr == 1U && reg == 0x6002U && timeout == 25U && !retry);
    if (value == 0x0011U) {
        if (last_pr_mode == 2U) {
            assert(jog_count < sizeof(jogs) / sizeof(jogs[0]));
            jogs[jog_count++] = speed;
            if (speed > 0) switch_active = true;
            else if (!stick_on_retreat) switch_active = false;
        } else {
            assert(last_pr_mode == 1U);
            drive_position = last_pr_target;
        }
    } else if (value == 0x0020U) {
        ++driver_homes;
        drive_position = 0;
        status_word |= 0x0008U; /* HOME_OK with RUN still set */
    } else {
        assert(value == 0x0021U && !switch_active && stops >= jog_count);
        drive_position = 0;
        ++zeroes;
    }
    return RPC_OK;
}

RpcResult Rs485Master_WriteReg(uint8_t addr, uint16_t reg, uint16_t value, uint32_t timeout)
{
    assert(addr == 1U && timeout == 25U);
    if (reg == 0x6002U) {
        assert(value == 0x0040U);
        ++stops;
    } else {
        assert(reg >= 0x0401U && reg <= 0x040BU && ((reg - 0x0401U) & 1U) == 0U);
        di_regs[(reg - 0x0401U) / 2U] = value;
        if (value == 0U) status_word &= (uint16_t)~0x0002U; /* Drop RUN (iSV2-RS Servo OFF) */
        else status_word |= 0x0002U; /* Restore RUN (Servo ON) */
    }
    return RPC_OK;
}

static void check_home(bool initially_active)
{
    uint8_t home[RPC_PAYLOAD_SIZE] = {CMD_X_HOME}, reply[RPC_PAYLOAD_SIZE] = {0};
    const uint8_t position[RPC_PAYLOAD_SIZE] = {CMD_X_GET_POS};
    unsigned approach = initially_active ? 1U : 0U;
    now = jog_count = stops = zeroes = 0U;
    switch_active = initially_active;
    assert(LeadshineX_Execute(home, reply) == RPC_OK);
    assert(LeadshineX_Homed() && !LeadshineX_SwitchActive());
    assert(jog_count == approach + 2U && zeroes == 1U);
    if (initially_active) assert(jogs[0] == -200);
    assert(jogs[approach] == 200 && jogs[approach + 1U] == -100);
    assert(LeadshineX_Execute(position, reply) == RPC_OK);
    assert(Cmd_ReadBeI32(&reply[2]) == 0 && reply[6] == CMD_POS_HOMED);
}

int main(void)
{
    uint8_t home[RPC_PAYLOAD_SIZE] = {CMD_X_HOME}, reply[RPC_PAYLOAD_SIZE] = {0};
    uint8_t driver_home[RPC_PAYLOAD_SIZE] = {CMD_X_HOME, 1U, 0U, 200U};
    uint8_t set_zero[RPC_PAYLOAD_SIZE] = {CMD_X_SET_ZERO};
    uint8_t move_abs[RPC_PAYLOAD_SIZE] = {CMD_X_MOVE_ABS};
    uint8_t disable_cmd[RPC_PAYLOAD_SIZE] = {CMD_X_ENABLE, 0U};
    uint8_t enable_cmd[RPC_PAYLOAD_SIZE] = {CMD_X_ENABLE, 1U};
    const uint8_t bad_home[RPC_PAYLOAD_SIZE] = {CMD_X_HOME, 2, 0, 0, 1};
    LeadshineX_LoadParams();
    check_home(false);
    check_home(true);

    /* Move, driver-native home, SET_ZERO and disable/enable must work when
     * iSV2-RS keeps 0x0B05 bit1 (RUN) = 1 while enabled and 0x0B09 jitters +/-2 rpm. */
    Cmd_WriteBe32(&move_abs[1], 12500U); /* 12.5 mm */
    assert(LeadshineX_Execute(move_abs, reply) == RPC_OK);
    assert(Cmd_ReadBeI32(&reply[2]) == 12500 && reply[6] == CMD_POS_HOMED);
    assert(LeadshineX_Execute(set_zero, reply) == RPC_OK);
    assert(Cmd_ReadBeI32(&reply[2]) == 0 && reply[6] == CMD_POS_HOMED);
    assert(LeadshineX_Execute(driver_home, reply) == RPC_OK);
    assert(driver_homes == 1U && LeadshineX_Homed());
    assert(LeadshineX_Execute(disable_cmd, reply) == RPC_OK);
    assert(reply[2] == 0U && reply[3] == 0U && di_regs[0] == 0U);
    /* Second disable must remain idempotent when RDY stays 1 and RUN is already 0. */
    assert(LeadshineX_Execute(disable_cmd, reply) == RPC_OK);
    assert(reply[2] == 0U && reply[3] == 0U);
    assert(LeadshineX_Execute(enable_cmd, reply) == RPC_OK);
    assert(reply[2] == 1U && reply[3] == 1U && di_regs[0] == 0x83U);

    assert(LeadshineX_CheckRequest(bad_home) == RPC_BAD_COMMAND);
    now = jog_count = stops = zeroes = 0U;
    stick_on_retreat = true;
    assert(LeadshineX_Execute(home, reply) == RPC_TIMEOUT);
    assert(!LeadshineX_Homed() && zeroes == 0U && stops == 2U);
    return 0;
}
