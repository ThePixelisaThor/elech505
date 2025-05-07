#include <stdint.h>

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

#define fixed_min(a, b) ((a) < (b) ? (a) : (b))
#define fixed_max(a, b) ((a) > (b) ? (a) : (b))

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