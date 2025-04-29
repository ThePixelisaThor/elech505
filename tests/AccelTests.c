#include <riscv-pk/encoding.h>
#include <stdio.h>
#include "marchid.h"

#include "mmio.h"
#include <stdint.h>
#include <stdlib.h>

#define HIT 0x5078
#define TOUT 0x5080

#define TRIV0X 0x5030
#define TRIV0Y 0x5038
#define TRIV0Z 0x5040

#define TRIV1X 0x5048
#define TRIV1Y 0x5050
#define TRIV1Z 0x5058

#define TRIV2X 0x5060
#define TRIV2Y 0x5068
#define TRIV2Z 0x5070

#define ORIGINX 0x5000
#define ORIGINY 0x5008
#define ORIGINZ 0x5010

#define DIRX 0x5018
#define DIRY 0x5020
#define DIRZ 0x5028

static size_t n_cores = 3;

int core0_main(void)
{
    reg_write64(ORIGINX, 0);
    reg_write64(ORIGINY, 0);
    reg_write64(ORIGINZ, -5 * (1 << 18));

    reg_write64(DIRX, 0);
    reg_write64(DIRY, 0);
    reg_write64(DIRZ, 1 << 18);

    reg_write64(TRIV0X, -1 * (1 << 18));
    reg_write64(TRIV0Y, -1 * (1 << 18));
    reg_write64(TRIV0Z, 0 * (1 << 18));

    reg_write64(TRIV1X, 1 * (1 << 18));
    reg_write64(TRIV1Y, -1 * (1 << 18));
    reg_write64(TRIV1Z, 0 * (1 << 18));

    reg_write64(TRIV2X, 0 * (1 << 18));
    reg_write64(TRIV2Y, 1 * (1 << 18));
    reg_write64(TRIV2Z, 0 * (1 << 18));

    uint8_t hit = reg_read8(HIT);
    long tout = reg_read64(TOUT);
    printf("hit from main : %d\n", hit);
    printf("tout from main : %d\n", tout / (1 << 18));

    return 0;
}

int core1_main(void)
{
    reg_write64(ORIGINX, 0);
    reg_write64(ORIGINY, 0);
    reg_write64(ORIGINZ, -50 * (1 << 18));

    reg_write64(DIRX, 0);
    reg_write64(DIRY, 0);
    reg_write64(DIRZ, 1 << 18);

    reg_write64(TRIV0X, -1 * (1 << 18));
    reg_write64(TRIV0Y, -1 * (1 << 18));
    reg_write64(TRIV0Z, 0 * (1 << 18));

    reg_write64(TRIV1X, 1 * (1 << 18));
    reg_write64(TRIV1Y, -1 * (1 << 18));
    reg_write64(TRIV1Z, 0 * (1 << 18));

    reg_write64(TRIV2X, 0 * (1 << 18));
    reg_write64(TRIV2Y, 1 * (1 << 18));
    reg_write64(TRIV2Z, 0 * (1 << 18));

    uint8_t hit = reg_read8(HIT);
    long tout = reg_read64(TOUT);
    printf("hit from 1 : %d\n", hit);
    printf("tout from 1 : %d\n", tout / (1 << 18));

    return 0;
}

int core2_main(void)
{
    reg_write64(ORIGINX, 0);
    reg_write64(ORIGINY, 0);
    reg_write64(ORIGINZ, -5 * (1 << 18));

    reg_write64(DIRX, 0);
    reg_write64(DIRY, 0);
    reg_write64(DIRZ, -1 * (1 << 18));

    reg_write64(TRIV0X, -1 * (1 << 18));
    reg_write64(TRIV0Y, -1 * (1 << 18));
    reg_write64(TRIV0Z, 0 * (1 << 18));

    reg_write64(TRIV1X, 1 * (1 << 18));
    reg_write64(TRIV1Y, -1 * (1 << 18));
    reg_write64(TRIV1Z, 0 * (1 << 18));

    reg_write64(TRIV2X, 0 * (1 << 18));
    reg_write64(TRIV2Y, 1 * (1 << 18));
    reg_write64(TRIV2Z, 0 * (1 << 18));

    uint8_t hit = reg_read8(HIT);
    long tout = reg_read64(TOUT);
    printf("hit from 2 : %d\n", hit);
    printf("tout from 2 : %d\n", tout / (1 << 18));

    return 0;
}

int __main() {
    size_t mhartid = read_csr(mhartid);

    if (mhartid >= n_cores) while(1);

    if (mhartid == 0) {
        core0_main();
        
    } else if (mhartid == 1) {
        core1_main();
    } else {
        core2_main();
    }

    return 0;
}

int main(void) {
    __main();

    return 0;
}