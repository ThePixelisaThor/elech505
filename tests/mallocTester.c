#include <riscv-pk/encoding.h>
#include <stdio.h>
#include <stdint.h>
#include "marchid.h"
#include <stdlib.h>
#include <math.h>
#include "mmio.h"

#define n_cores 3

typedef int64_t fixed;
#define SHIFT_BITS 18
#define FIXED_ONE ((fixed)1 << SHIFT_BITS)

#define TO_FIXED(x) ((fixed)((x) * (int64_t)(1LL << SHIFT_BITS)))
#define FROM_FIXED(x) ((int64_t)(x) / (int64_t)(1LL << SHIFT_BITS))

#define FIXED_ADD(a, b) ((fixed) (a) + (fixed) (b))
#define FIXED_SUB(a, b) ((fixed) (a) - (fixed) (b))
#define FIXED_MUL(a, b) (((fixed)(a) * (fixed)(b)) >> SHIFT_BITS)
#define FIXED_DIV(a, b) (((fixed)(a) << SHIFT_BITS) / (fixed)(b))
#define FIXED_ABS(x) ((x) < 0 ? -(x) : (x))
#ifndef pi
#define M_PI 3.1415926525
#endif
#define PI M_PI
#define TWO_PI 2.0 * M_PI

static inline fixed fixed_abs(fixed a) {
    return a < 0 ? -a : a;
}

static inline fixed fixed_min(fixed a, fixed b) {
    return a < b ? a : b;
}

static inline fixed fixed_max(fixed a, fixed b) {
    return a > b ? a : b;
}

static inline fixed fixed_sqrt(fixed x) {
    if (x == 0) return 0;

    int rescale = x > TO_FIXED(10000);

    if (rescale)
        x = FIXED_DIV(x, TO_FIXED(10000));

    fixed left = 0;
    fixed right = x;
    fixed mid;

    while (left <= right) {
        mid = FIXED_DIV(FIXED_ADD(left, right), TO_FIXED(2));
        fixed mid_squared = FIXED_MUL(mid, mid);

        if (mid_squared == x) {
            if (rescale) 
                return FIXED_MUL(mid, TO_FIXED(100));

            return mid;
        } else if (mid_squared < x) {
            left = mid + 1;
        } else {
            right = mid - 1;
        }
    }
    if (rescale) 
        return FIXED_MUL(right, TO_FIXED(100));

    return right;
}

static inline fixed fixed_pow(fixed base, int64_t exp) {
    if (exp == 0) return FIXED_ONE;
    fixed result = FIXED_ONE;
    while (exp > 0) {
        if (exp & 1) result = FIXED_MUL(result, base);
        base = FIXED_MUL(base, base);
        exp >>= 1;
    }
    return result;
}

typedef struct {
    fixed x, y, z;
} Vec3;

typedef struct {
    fixed r, g, b;
} Color;

typedef struct {
    fixed d, s, r; // diffusion, specular, reflection
} Coefs;

typedef struct {
    Vec3 v0, v1, v2;
    Color c;
    Coefs k;
} Triangle;

typedef struct {
    Vec3 pos;
    Color c;
} Light;

typedef struct BVHNode {
    struct BVHNode* left;
    struct BVHNode* right;
    Triangle* triangles;
    int triangle_count;
    Vec3 bbox_min;
    Vec3 bbox_max;
} BVHNode;

void core0_main() {
    for (int i = 0; i < 1000; i++) {
        BVHNode** stack = malloc(sizeof(BVHNode*) * 512);
        if (!stack) {
            printf("Malloc failed for core\n");
            while(1);
        }
        BVHNode* current_node = stack[512];

        BVHNode* left = current_node->left;
        BVHNode* right = current_node->right;
        free(stack);
    }
}

void rtcore_main(size_t rtcoreid) {
    for (int i = 0; i < 1000; i++) {
        BVHNode** stack = malloc(sizeof(BVHNode*) * 512);
        if (!stack) {
            printf("Malloc failed for core\n");
            while(1);
        }
        BVHNode* current_node = stack[512];

        BVHNode* left = current_node->left;
        BVHNode* right = current_node->right;
        free(stack);
    }
    while(1);
}

int __main() {
    size_t mhartid = read_csr(mhartid);

    size_t rtcoreid = mhartid - 1;

    if (mhartid >= n_cores) while(1);

    if (mhartid == 0) {
        core0_main();
        
    } else {
        rtcore_main(rtcoreid);
    }

    return 0;
}

int main(void) {
    __main();

    return 0;
}