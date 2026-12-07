#include "M24C64.h"

/* XAxisTask is the only I2C1 EEPROM caller. */
bool M24C64_Read(uint16_t address, uint8_t *data, uint16_t size)
{
    return Eeprom_ReadRaw(address, data, size);
}

bool M24C64_Write(uint16_t address, uint8_t *data, uint16_t size)
{
    return Eeprom_WriteRaw(address, data, size);
}
