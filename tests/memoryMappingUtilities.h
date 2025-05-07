#include <stdint.h>

// Memory mapping (way more optimized)

#define REG_WRITE8(addr, data)   (*((volatile uint8_t *)(addr)) = (data))
#define REG_READ8(addr)          (*((volatile uint8_t *)(addr)))

#define REG_WRITE16(addr, data)  (*((volatile uint16_t *)(addr)) = (data))
#define REG_READ16(addr)         (*((volatile uint16_t *)(addr)))

#define REG_WRITE32(addr, data)  (*((volatile uint32_t *)(addr)) = (data))
#define REG_READ32(addr)         (*((volatile uint32_t *)(addr)))

#define REG_WRITE64(addr, data)  (*((volatile uint64_t *)(addr)) = (data))
#define REG_READ64(addr)         (*((volatile uint64_t *)(addr)))

