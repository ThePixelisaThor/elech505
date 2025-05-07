#include <stdlib.h> // malloc, but should remove eventually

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

#define BLACK (Color) {0, 0, 0}
#define WHITE (Color) {FIXED_ONE, FIXED_ONE, FIXED_ONE}
#define COEF0 (Coefs) {0, 0, 0}
#define VEC0 vec3(0, 0, 0)
#define TRI0 (Triangle) {VEC0, VEC0, VEC0, BLACK, COEF0}

static inline Vec3 vec3(fixed x, fixed y, fixed z) {
    Vec3 v = {x, y, z};
    return v;
}

static inline Vec3 add(Vec3 a, Vec3 b) {
    return vec3(FIXED_ADD(a.x, b.x), FIXED_ADD(a.y, b.y), FIXED_ADD(a.z, b.z));
}

static inline Vec3 scale_by_fixed(Vec3 v, fixed s) {
    return vec3(FIXED_MUL(v.x, s), FIXED_MUL(v.y, s), FIXED_MUL(v.z, s));
}

static inline Vec3 divide_by_fixed(Vec3 v, fixed s) {
    return vec3(FIXED_DIV(v.x, s), FIXED_DIV(v.y, s), FIXED_DIV(v.z, s));
}

static inline fixed dot(Vec3 a, Vec3 b) {
    return FIXED_ADD(FIXED_ADD(FIXED_MUL(a.x, b.x), FIXED_MUL(a.y, b.y)), FIXED_MUL(a.z, b.z));
}

static inline Color add_c(Color a, Color b) {
    return (Color) {FIXED_ADD(a.r, b.r), FIXED_ADD(a.g, b.g), FIXED_ADD(a.b, b.b)};
}

static inline Vec3 sub(Vec3 a, Vec3 b) {
    return vec3(FIXED_SUB(a.x, b.x), FIXED_SUB(a.y, b.y), FIXED_SUB(a.z, b.z));
}

static inline Color scale_c_by_fixed(Color v, fixed s) {
    return (Color) { FIXED_MUL(v.r, s), FIXED_MUL(v.g, s), FIXED_MUL(v.b, s) };
}

static inline Color clip(Color c) {
    return (Color) {
        fixed_min(fixed_max(c.r, 0), FIXED_ONE),
        fixed_min(fixed_max(c.g, 0), FIXED_ONE),
        fixed_min(fixed_max(c.b, 0), FIXED_ONE)
    };
}

static inline Vec3 mul_vec(Vec3 a, Vec3 b) {
    return vec3(FIXED_MUL(a.x, b.x), FIXED_MUL(a.y, b.y), FIXED_MUL(a.z, b.z));
}

static inline Vec3 cross(Vec3 a, Vec3 b) {
    return vec3(
        FIXED_SUB(FIXED_MUL(a.y, b.z), FIXED_MUL(a.z, b.y)),
        FIXED_SUB(FIXED_MUL(a.z, b.x), FIXED_MUL(a.x, b.z)),
        FIXED_SUB(FIXED_MUL(a.x, b.y), FIXED_MUL(a.y, b.x))
    );
}

static inline Vec3 normalize(Vec3 v) {

    fixed mag = fixed_sqrt(dot(v, v));

    return divide_by_fixed(v, mag);
}

static inline Vec3 reflect(Vec3 ray_dir, Vec3 normal) {
    return sub(ray_dir, scale_by_fixed(scale_by_fixed(normal, TO_FIXED(2)), dot(ray_dir, normal)));
}

static inline Vec3 vec3_min(Vec3 a, Vec3 b) {
    return (Vec3){fixed_min(a.x, b.x), fixed_min(a.y, b.y), fixed_min(a.z, b.z)};
}

static inline Vec3 vec3_max(Vec3 a, Vec3 b) {
    return (Vec3){fixed_max(a.x, b.x), fixed_max(a.y, b.y), fixed_max(a.z, b.z)};
}

static inline fixed max3(fixed a, fixed b, fixed c) {
    return fixed_max(fixed_max(a, b), c);
}

static inline fixed min3(fixed a, fixed b, fixed c) {
    return fixed_min(fixed_min(a, b), c);
}

static inline fixed get_triangle_centroid_axis(const Triangle* tri, int axis) {
    if (axis == 0) {
        return FIXED_DIV(FIXED_ADD(FIXED_ADD(tri->v0.x, tri->v1.x), tri->v2.x), TO_FIXED(3));
    } else if (axis == 1) {
        return FIXED_DIV(FIXED_ADD(FIXED_ADD(tri->v0.y, tri->v1.y), tri->v2.y), TO_FIXED(3));
    } else {
        return FIXED_DIV(FIXED_ADD(FIXED_ADD(tri->v0.z, tri->v1.z), tri->v2.z), TO_FIXED(3));
    }
}

static inline void swap_triangles(Triangle* a, Triangle* b) {
    Triangle temp = *a;
    *a = *b;
    *b = temp;
}

static inline int partition(Triangle* tris, int low, int high, int axis) {
    fixed pivot = get_triangle_centroid_axis(&tris[high], axis);
    int i = low - 1;

    for (int j = low; j < high; j++) {
        if (get_triangle_centroid_axis(&tris[j], axis) < pivot) {
            i++;
            swap_triangles(&tris[i], &tris[j]);
        }
    }

    swap_triangles(&tris[i + 1], &tris[high]);
    return i + 1;
}

static inline void quicksort_triangles(Triangle* tris, int low, int high, int axis) {
    if (low < high) {
        int pi = partition(tris, low, high, axis);
        quicksort_triangles(tris, low, pi - 1, axis);
        quicksort_triangles(tris, pi + 1, high, axis);
    }
}

static inline int64_t pack_data(uint16_t x, uint16_t y, uint8_t red, uint8_t green, uint8_t blue) {
    int64_t data = 0;
    data |= (int64_t)x << 48;
    data |= (int64_t)y << 32;
    data |= (int64_t)red << 24;
    data |= (int64_t)green << 16;
    data |= (int64_t)blue << 8;

    return data;
}

static inline BVHNode* build_bvh(Triangle* triangles, int total_triangle_count, int depth) {
    BVHNode* node = malloc(sizeof(BVHNode));
    node->left = node->right = NULL;
    node->triangles = NULL;
    node->triangle_count = 0;

    Vec3 bbox_min = (Vec3){TO_FIXED(100000), TO_FIXED(100000), TO_FIXED(100000)};
    Vec3 bbox_max = (Vec3){TO_FIXED(-100000), TO_FIXED(-100000), TO_FIXED(-100000)};

    for (int i = 0; i < total_triangle_count; i++) {
        Triangle t = triangles[i];
        bbox_min = vec3_min(bbox_min, vec3_min(vec3_min(t.v0, t.v1), t.v2));
        bbox_max = vec3_max(bbox_max, vec3_max(vec3_max(t.v0, t.v1), t.v2));
    }

    node->bbox_min = bbox_min;
    node->bbox_max = bbox_max;

    if (total_triangle_count <= 4 || depth > 32) {
        node->triangles = triangles;
        node->triangle_count = total_triangle_count;
        return node;
    }

    Vec3 extent = sub(bbox_max, bbox_min);
    int axis = (extent.x > extent.y && extent.x > extent.z) ? 0 : // what axis is the longest
               (extent.y > extent.z) ? 1 : 2;

    quicksort_triangles(triangles, 0, total_triangle_count - 1, axis);
    int mid = total_triangle_count / 2;

    node->left = build_bvh(triangles, mid, depth + 1);
    node->right = build_bvh(triangles + mid, total_triangle_count - mid, depth + 1);

    return node;
}