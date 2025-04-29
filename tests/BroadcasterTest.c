#include <riscv-pk/encoding.h>
#include <stdio.h>
#include "marchid.h"

#include "mmio.h"
#include <stdint.h>
#include <stdlib.h>

#define BROADCAST_W 0x5000
#define BROADCAST_R 0x5008
#define BROADCAST_VALID 0x5010

static size_t n_cores = 3;

void core0_main() {
    reg_write64(BROADCAST_W, 0);
    reg_write64(BROADCAST_W, 1);
    reg_write64(BROADCAST_W, 2);
    reg_write64(BROADCAST_W, 3);

    int64_t r = reg_read64(BROADCAST_R);
    printf("Read : %d\n", r);
    r = reg_read64(BROADCAST_R);
    printf("Read : %d\n", r);

    r = reg_read64(BROADCAST_R);
    printf("Read : %d\n", r);

    uint8_t valid = reg_read8(BROADCAST_VALID);
    printf("valid : %d\n", valid);

    r = reg_read64(BROADCAST_R);
    printf("Read : %d\n", r);

    valid = reg_read8(BROADCAST_VALID);
    printf("valid : %d\n", valid);

    r = reg_read64(BROADCAST_R); // crash
    printf("Read : %d\n", r);
}

void rtcore_main() {
    while(1);
}

int __main() {
    size_t mhartid = read_csr(mhartid);

    if (mhartid >= n_cores) while(1);

    if (mhartid == 0) {
        core0_main();
        
    } else {
        rtcore_main();
    }

    return 0;
}

int main(void) {
    __main();

    return 0;
}