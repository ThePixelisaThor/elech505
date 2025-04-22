#include "mmio.h"

#define ORIGINX 0x4000
#define ORIGINY 0x4008
#define ORIGINZ 0x4010

#define DIRX 0x4018
#define DIRY 0x4020
#define DIRZ 0x4028

#define MINX 0x4030
#define MINY 0x4038
#define MINZ 0x4040

#define MAXX 0x4048
#define MAXY 0x4050
#define MAXZ 0x4058

#define HIT 0x4060

int main(void)
{
    reg_write64(ORIGINX, 0);
    reg_write64(ORIGINY, 0);
    reg_write64(ORIGINZ, 0);

    reg_write64(DIRX, 1 << 18);
    reg_write64(DIRY, 0);
    reg_write64(DIRZ, 0);

    reg_write64(MINX, -1 * (1 << 18));
    reg_write64(MINY, -1 * (1 << 18));
    reg_write64(MINZ, -1 * (1 << 18));

    reg_write64(MAXX, 2 * (1 << 18));
    reg_write64(MAXY, 1 << 18);
    reg_write64(MAXZ, 1 << 18);

    for (int i = 0; i < 100; i++) {
        if (i%10 == 0) printf("%d/100\n", i);
    }

    uint8_t hit = reg_read8(HIT);
    printf("hit : %d\n", hit);
    if (hit) {
        printf("Result is correct !\n");
    } else {
        printf("Result is wrong fuck\n");
    }

    return 0;
}