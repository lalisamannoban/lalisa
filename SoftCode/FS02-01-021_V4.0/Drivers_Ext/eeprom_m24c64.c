#include "eeprom_m24c64.h"

static osMutexId_t eeprom_mutex;

void M24C64_Init(void)
{
    static const osMutexAttr_t attributes = { .name = "I2C1", .attr_bits = osMutexPrioInherit };
    eeprom_mutex = osMutexNew(&attributes);
    if (eeprom_mutex == NULL) Error_Handler();
}

bool M24C64_Read(uint16_t address, uint8_t *data, uint16_t size)
{
    bool ok;
    if (osMutexAcquire(eeprom_mutex, 100U) != osOK) return false;
    ok = Eeprom_ReadRaw(address, data, size);
    (void)osMutexRelease(eeprom_mutex);
    return ok;
}

bool M24C64_Write(uint16_t address, uint8_t *data, uint16_t size)
{
    bool ok;
    if (osMutexAcquire(eeprom_mutex, 100U) != osOK) return false;
    ok = Eeprom_WriteRaw(address, data, size);
    (void)osMutexRelease(eeprom_mutex);
    return ok;
}
