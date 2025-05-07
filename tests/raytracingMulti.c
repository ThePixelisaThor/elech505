#include <riscv-pk/encoding.h>
#include <stdio.h>
#include <stdint.h>
#include "marchid.h"
#include <stdlib.h>
#include <math.h>
#include "mmio.h"

#define FB_OUTPUT 0x7000
#define FB_OUTPUT_VALID 0x7008
#define FB_INPUT 0x7010 // + 0x8 for every core

#define B_T_V0X_IN 0x6000
#define B_T_V0Y_IN 0x6008 
#define B_T_V0Z_IN 0x6010 
#define B_T_V1X_IN 0x6018 
#define B_T_V1Y_IN 0x6020 
#define B_T_V1Z_IN 0x6028 
#define B_T_V2X_IN 0x6030 
#define B_T_V2Y_IN 0x6038 
#define B_T_V2Z_IN 0x6040 
#define B_T_DONE_IN 0x6048

#define B_T_V0X_OUT 0x6050 // + 0x58 for every core
#define B_T_V0Y_OUT 0x6058 
#define B_T_V0Z_OUT 0x6060 
#define B_T_V1X_OUT 0x6068 
#define B_T_V1Y_OUT 0x6070 
#define B_T_V1Z_OUT 0x6078 
#define B_T_V2X_OUT 0x6080 
#define B_T_V2Y_OUT 0x6088 
#define B_T_V2Z_OUT 0x6090 
#define B_T_DONE_OUT 0x6098
#define B_T_VALID_ALL 0x60A0

// RayAABB

#define ORIGINX_AABB 0x4000
#define ORIGINY_AABB 0x4008
#define ORIGINZ_AABB 0x4010

#define DIRX_AABB 0x4018
#define DIRY_AABB 0x4020
#define DIRZ_AABB 0x4028

#define MINX_AABB 0x4030
#define MINY_AABB 0x4038
#define MINZ_AABB 0x4040

#define MAXX_AABB 0x4048
#define MAXY_AABB 0x4050
#define MAXZ_AABB 0x4058

#define HIT_AABB 0x4060

// RayIntersect
#define HIT_INTERSECT 0x5078
#define TOUT_INTERSECT 0x5080

#define TRIV0X_INTERSECT 0x5030
#define TRIV0Y_INTERSECT 0x5038
#define TRIV0Z_INTERSECT 0x5040

#define TRIV1X_INTERSECT 0x5048
#define TRIV1Y_INTERSECT 0x5050
#define TRIV1Z_INTERSECT 0x5058

#define TRIV2X_INTERSECT 0x5060
#define TRIV2Y_INTERSECT 0x5068
#define TRIV2Z_INTERSECT 0x5070

#define ORIGINX_INTERSECT 0x5000
#define ORIGINY_INTERSECT 0x5008
#define ORIGINZ_INTERSECT 0x5010

#define DIRX_INTERSECT 0x5018
#define DIRY_INTERSECT 0x5020
#define DIRZ_INTERSECT 0x5028

#define n_cores 3

#define WIDTH 40
#define HEIGHT 40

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

#define BLACK (Color) {0, 0, 0}
#define WHITE (Color) {FIXED_ONE, FIXED_ONE, FIXED_ONE}
#define COEF0 (Coefs) {0, 0, 0}
#define VEC0 vec3(0, 0, 0)
#define TRI0 (Triangle) {VEC0, VEC0, VEC0, BLACK, COEF0}

Vec3 vec3(fixed x, fixed y, fixed z) {
    Vec3 v = {x, y, z};
    return v;
}

Vec3 add(Vec3 a, Vec3 b) {
    return vec3(FIXED_ADD(a.x, b.x), FIXED_ADD(a.y, b.y), FIXED_ADD(a.z, b.z));
}

Vec3 scale_by_fixed(Vec3 v, fixed s) {
    return vec3(FIXED_MUL(v.x, s), FIXED_MUL(v.y, s), FIXED_MUL(v.z, s));
}

Vec3 divide_by_fixed(Vec3 v, fixed s) {
    return vec3(FIXED_DIV(v.x, s), FIXED_DIV(v.y, s), FIXED_DIV(v.z, s));
}

fixed dot(Vec3 a, Vec3 b) {
    return FIXED_ADD(FIXED_ADD(FIXED_MUL(a.x, b.x), FIXED_MUL(a.y, b.y)), FIXED_MUL(a.z, b.z));
}

Color add_c(Color a, Color b) {
    return (Color) {FIXED_ADD(a.r, b.r), FIXED_ADD(a.g, b.g), FIXED_ADD(a.b, b.b)};
}

Vec3 sub(Vec3 a, Vec3 b) {
    return vec3(FIXED_SUB(a.x, b.x), FIXED_SUB(a.y, b.y), FIXED_SUB(a.z, b.z));
}

Color scale_c_by_fixed(Color v, fixed s) {
    return (Color) { FIXED_MUL(v.r, s), FIXED_MUL(v.g, s), FIXED_MUL(v.b, s) };
}

Color clip(Color c) {
    return (Color) {
        fixed_min(fixed_max(c.r, 0), FIXED_ONE),
        fixed_min(fixed_max(c.g, 0), FIXED_ONE),
        fixed_min(fixed_max(c.b, 0), FIXED_ONE)
    };
}

Vec3 mul_vec(Vec3 a, Vec3 b) {
    return vec3(FIXED_MUL(a.x, b.x), FIXED_MUL(a.y, b.y), FIXED_MUL(a.z, b.z));
}

Vec3 cross(Vec3 a, Vec3 b) {
    return vec3(
        FIXED_SUB(FIXED_MUL(a.y, b.z), FIXED_MUL(a.z, b.y)),
        FIXED_SUB(FIXED_MUL(a.z, b.x), FIXED_MUL(a.x, b.z)),
        FIXED_SUB(FIXED_MUL(a.x, b.y), FIXED_MUL(a.y, b.x))
    );
}

Vec3 normalize(Vec3 v) {

    fixed mag = fixed_sqrt(dot(v, v));

    return divide_by_fixed(v, mag);
}

Vec3 reflect(Vec3 ray_dir, Vec3 normal) {
    return sub(ray_dir, scale_by_fixed(scale_by_fixed(normal, TO_FIXED(2)), dot(ray_dir, normal)));
}

Vec3 vec3_min(Vec3 a, Vec3 b) {
    return (Vec3){fixed_min(a.x, b.x), fixed_min(a.y, b.y), fixed_min(a.z, b.z)};
}

Vec3 vec3_max(Vec3 a, Vec3 b) {
    return (Vec3){fixed_max(a.x, b.x), fixed_max(a.y, b.y), fixed_max(a.z, b.z)};
}

fixed max3(fixed a, fixed b, fixed c) {
    return fixed_max(fixed_max(a, b), c);
}

fixed min3(fixed a, fixed b, fixed c) {
    return fixed_min(fixed_min(a, b), c);
}

fixed get_triangle_centroid_axis(const Triangle* tri, int axis) {
    if (axis == 0) {
        return FIXED_DIV(FIXED_ADD(FIXED_ADD(tri->v0.x, tri->v1.x), tri->v2.x), TO_FIXED(3));
    } else if (axis == 1) {
        return FIXED_DIV(FIXED_ADD(FIXED_ADD(tri->v0.y, tri->v1.y), tri->v2.y), TO_FIXED(3));
    } else {
        return FIXED_DIV(FIXED_ADD(FIXED_ADD(tri->v0.z, tri->v1.z), tri->v2.z), TO_FIXED(3));
    }
}

void swap_triangles(Triangle* a, Triangle* b) {
    Triangle temp = *a;
    *a = *b;
    *b = temp;
}

int partition(Triangle* tris, int low, int high, int axis) {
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

void quicksort_triangles(Triangle* tris, int low, int high, int axis) {
    if (low < high) {
        int pi = partition(tris, low, high, axis);
        quicksort_triangles(tris, low, pi - 1, axis);
        quicksort_triangles(tris, pi + 1, high, axis);
    }
}

int64_t pack_data(uint16_t x, uint16_t y, uint8_t red, uint8_t green, uint8_t blue) {
    int64_t data = 0;
    data |= (int64_t)x << 48;
    data |= (int64_t)y << 32;
    data |= (int64_t)red << 24;
    data |= (int64_t)green << 16;
    data |= (int64_t)blue << 8;

    return data;
}

BVHNode* build_bvh(Triangle* triangles, int total_triangle_count, int depth) {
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

int traverse_bvh(Vec3 origin, Vec3 dir, BVHNode* node, 
                 fixed* hit_t, Vec3* hit_point, Vec3* hit_normal, Triangle* hit_triangle, size_t rtcoreid) {

    fixed min_dist = TO_FIXED(100000);
    
    
    BVHNode** stack = malloc(sizeof(BVHNode*) * 512);
    if (stack == NULL) {
        printf("Malloc failed for core %lu\n", rtcoreid);
        while(1);
    }

    // BVHNode* stack[20];

    int top = 0;
    stack[top++] = node;

    int hit = 0;
                    
    uint8_t hit_local = 1;
    
    reg_write64(ORIGINX_AABB + rtcoreid * 0x100, origin.x);
    reg_write64(ORIGINY_AABB + rtcoreid * 0x100, origin.y);
    reg_write64(ORIGINZ_AABB + rtcoreid * 0x100, origin.z);

    reg_write64(DIRX_AABB + rtcoreid * 0x100, dir.x);
    reg_write64(DIRY_AABB + rtcoreid * 0x100, dir.y);
    reg_write64(DIRZ_AABB + rtcoreid * 0x100, dir.z);

    reg_write64(ORIGINX_INTERSECT + rtcoreid * 0x100, origin.x);
    reg_write64(ORIGINY_INTERSECT + rtcoreid * 0x100, origin.y);
    reg_write64(ORIGINZ_INTERSECT + rtcoreid * 0x100, origin.z);

    reg_write64(DIRX_INTERSECT + rtcoreid * 0x100, dir.x);
    reg_write64(DIRY_INTERSECT + rtcoreid * 0x100, dir.y);
    reg_write64(DIRZ_INTERSECT + rtcoreid * 0x100, dir.z);

    while (top > 0) {
        BVHNode* current_node = stack[--top];

        // RayAABB start
        // printf("About to RA %d\n", rtcoreid);
        
        reg_write64(MINX_AABB + rtcoreid * 0x100, current_node->bbox_min.x);
        reg_write64(MINY_AABB + rtcoreid * 0x100, current_node->bbox_min.y);
        reg_write64(MINZ_AABB + rtcoreid * 0x100, current_node->bbox_min.z);

        reg_write64(MAXX_AABB + rtcoreid * 0x100, current_node->bbox_max.x);
        reg_write64(MAXY_AABB + rtcoreid * 0x100, current_node->bbox_max.y);
        reg_write64(MAXZ_AABB + rtcoreid * 0x100, current_node->bbox_max.z);

        hit_local = reg_read8(HIT_AABB + rtcoreid * 0x100);
        
        if (!hit_local)
            continue;

        // RayAABB end

        
        if (current_node->triangle_count > 0) {
            /*
            for (int i = 0; i < current_node->triangle_count; i++) {
                Triangle tri = current_node->triangles[i];
                
                // RayIntersect start
                // printf("About to RI %d\n", rtcoreid);
                
                reg_write64(TRIV0X_INTERSECT + rtcoreid * 0x100, tri.v0.x);
                reg_write64(TRIV0Y_INTERSECT + rtcoreid * 0x100, tri.v0.y);
                reg_write64(TRIV0Z_INTERSECT + rtcoreid * 0x100, tri.v0.z);
            
                reg_write64(TRIV1X_INTERSECT + rtcoreid * 0x100, tri.v1.x);
                reg_write64(TRIV1Y_INTERSECT + rtcoreid * 0x100, tri.v1.y);
                reg_write64(TRIV1Z_INTERSECT + rtcoreid * 0x100, tri.v1.z);
            
                reg_write64(TRIV2X_INTERSECT + rtcoreid * 0x100, tri.v2.x);
                reg_write64(TRIV2Y_INTERSECT + rtcoreid * 0x100, tri.v2.y);
                reg_write64(TRIV2Z_INTERSECT + rtcoreid * 0x100, tri.v2.z);
                

                hit_local = reg_read8(HIT_INTERSECT + rtcoreid * 0x100);
                fixed t = reg_read64(TOUT_INTERSECT + rtcoreid * 0x100);

                // RayIntersect end

                if (hit_local && t > TO_FIXED(0.001f) && t < min_dist) {
                    min_dist = t;
                    hit = 1;
                    *hit_t = t;
                    *hit_point = add(origin, scale_by_fixed(dir, t));
                    *hit_normal = normalize(cross(sub(tri.v1, tri.v0), sub(tri.v2, tri.v0)));
                    *hit_triangle = tri;
                }
            }
            */
        } else {
            if (current_node->left) stack[top++] = current_node->left;
            if (current_node->right) stack[top++] = current_node->right;
        }
        // if (top > 64) printf("Stack overflow\n");
    }

    free(stack);
    return hit;
}

int trace_ray(int light_count, Light* lights, int specular_k,
              Vec3 ray_origin, Vec3 ray_direction, Vec3 camera_pos,
              Coefs* hit_coefs, Vec3* hit_point, Vec3* hit_normal, Color* ray_color, BVHNode* main_node, size_t rtcoreid) {
    Triangle triangle_hit = TRI0;

    fixed t = TO_FIXED(0);
    if (!traverse_bvh(ray_origin, ray_direction, main_node, &t, hit_point, hit_normal, &triangle_hit, rtcoreid))
        return 0;

    for (int i = 0; i < light_count; i++) {
        Vec3 light_direction = normalize(sub(lights[i].pos, *hit_point));
        Vec3 camera_direction = normalize(sub(camera_pos, *hit_point));
        Color light_color = lights[i].c;
        // is it hitting anything
        fixed t2 = TO_FIXED(0);
        
        Vec3 useless_hitpoint = VEC0;
        Vec3 useless_hitnormal = VEC0;
        Triangle useless_triangle_hit = TRI0;
        
        if (!traverse_bvh(*hit_point, light_direction, main_node, &t2, &useless_hitpoint, &useless_hitnormal, &useless_triangle_hit, rtcoreid)) {
            *ray_color = add_c(*ray_color, scale_c_by_fixed(triangle_hit.c, FIXED_MUL(fixed_abs(dot(*hit_normal, light_direction)), triangle_hit.k.d)));
            *ray_color = add_c(*ray_color, scale_c_by_fixed(light_color, fixed_pow(fixed_abs(dot(*hit_normal, normalize(add(light_direction, camera_direction)))), specular_k)));
        }
    }
    *hit_coefs = triangle_hit.k;
    return 1;
}

void core0_main() {
    reg_write8(B_T_DONE_IN, 0);

    // This core generates trianges, then fetches pixels
    // Color image[HEIGHT][WIDTH];

    int max_tris = 64;
    Triangle triangles[max_tris];

    int triangle_count = 0;

    Color sphere_color = WHITE;
    Coefs sphere_coefs = (Coefs) {TO_FIXED(1.0), TO_FIXED(1.0), TO_FIXED(0.5)};

    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)),                      vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(1.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(1.000000)), vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(1.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)),                      vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(1.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(1.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(1.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)),                      vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)), vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(1.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(0.000000)),                      vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(1.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(1.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(1.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(1.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(3.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(1.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(3.000000)), vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(3.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(1.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(1.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(3.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(1.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(3.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(3.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(1.000000)),                      vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(1.000000)), vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(3.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(1.000000)),                      vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(3.000000)), vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(3.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(3.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(3.000000)), vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(3.000000)),                      vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(3.000000)),                      vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(3.000000)), vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(1.510000), TO_FIXED(3.000000)),                      vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(3.000000)),                      vec3(TO_FIXED(5.732051), TO_FIXED(0.010000), TO_FIXED(3.000000)), vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), sphere_color, sphere_coefs};
    triangles[triangle_count++] = (Triangle) {vec3(TO_FIXED(3.133975), TO_FIXED(-1.490000), TO_FIXED(3.000000)),                      vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), vec3(TO_FIXED(4.000000), TO_FIXED(0.010000), TO_FIXED(4.000000)), sphere_color, sphere_coefs};

    fixed floor_z = TO_FIXED(0.02);
    fixed floor_size = TO_FIXED(10);
    fixed floor_length = TO_FIXED(100);
    Color floor_color = (Color) {TO_FIXED(1.0), TO_FIXED(0.0), TO_FIXED(0.0)};
    Coefs floor_coefs = (Coefs) {TO_FIXED(0.75), TO_FIXED(0.5), TO_FIXED(0.5)};

    Triangle floor1 = (Triangle) {vec3(TO_FIXED(0), floor_size, floor_z), vec3(floor_length, floor_size, floor_z), vec3(floor_length, -floor_size, floor_z), floor_color, floor_coefs};
    Triangle floor2 = (Triangle) {vec3(TO_FIXED(0), floor_size, floor_z), vec3(floor_length, -floor_size, floor_z), vec3(TO_FIXED(0), -floor_size, floor_z), floor_color, floor_coefs};

    triangles[triangle_count++] = floor1;
    triangles[triangle_count++] = floor2;

    // Send triangles
    printf("Will start sending triangles\n");
    for (int i = 0; i < triangle_count; i ++) {
        reg_write64(B_T_V0X_IN, triangles[i].v0.x);
        reg_write64(B_T_V0Y_IN, triangles[i].v0.y);
        reg_write64(B_T_V0Z_IN, triangles[i].v0.z);
        reg_write64(B_T_V1X_IN, triangles[i].v1.x);
        reg_write64(B_T_V1Y_IN, triangles[i].v1.y);
        reg_write64(B_T_V1Z_IN, triangles[i].v1.z);
        reg_write64(B_T_V2X_IN, triangles[i].v2.x);
        reg_write64(B_T_V2Y_IN, triangles[i].v2.y);
        reg_write64(B_T_V2Z_IN, triangles[i].v2.z);
    }

    reg_write8(B_T_DONE_IN, 1);
    printf("Triangles were sent\n");

    // Fetch pixels
    int pixel_received = 0;
    int total_pixels = WIDTH * HEIGHT;

    int64_t data;
    uint16_t x;
    uint16_t y;
    uint8_t reds[HEIGHT][WIDTH];
    uint8_t greens[HEIGHT][WIDTH];
    uint8_t blues[HEIGHT][WIDTH];

    uint8_t valid;
    
    while (pixel_received < total_pixels) {
        valid = reg_read8(FB_OUTPUT_VALID);
        if (valid) {
            pixel_received++;
            data = reg_read64(FB_OUTPUT);
            x = (data >> 48) & 0xFFFF;
            y = (data >> 32) & 0xFFFF;

            if (x >= WIDTH || y >= HEIGHT) {
                printf("Invalid pixel coords %d,%d (count=%d)\n", x, y, pixel_received);
                continue;
            }

            reds[y][x] = (data >> 24) & 0xFF;
            greens[y][x] = (data >> 16) & 0xFF;
            blues[y][x] = (data >> 8) & 0xFF;

            // printf("%d %d %d %d %d\n", x, y, red, green, blue);
            if (pixel_received % 64 == 0)
                printf("Pixel %d/%d received\n", pixel_received, WIDTH * HEIGHT);
        }
        
    }

    printf("Received whole image\n");

    for (int y = 0; y < HEIGHT; y ++) {
        for (int x = 0; x < WIDTH; x ++) {
            printf("%d %d %d ", reds[y][x], greens[y][x], blues[y][x]);
        }
        printf("\n");
    }
    
}

void rtcore_main(size_t rtcoreid) {
    Vec3 camera = vec3(TO_FIXED(-5), TO_FIXED(0.01), TO_FIXED(4));
    fixed viewport_y0 = TO_FIXED(4);
    fixed viewport_z0 = TO_FIXED(8);
    fixed viewport_size = TO_FIXED(8);
 
    // 18 first triangles are from the sphere (might change behaviour later)
    Color sphere_color = WHITE;
    Coefs sphere_coefs = (Coefs) {TO_FIXED(1.0), TO_FIXED(1.0), TO_FIXED(0.5)};

    // 2 triangles are floor
    Color floor_color = (Color) {TO_FIXED(1.0), TO_FIXED(0.0), TO_FIXED(0.0)};
    Coefs floor_coefs = (Coefs) {TO_FIXED(0.75), TO_FIXED(0.5), TO_FIXED(0.5)};

    // Fetching triangles
    int max_tris = 64;
    Triangle triangles[max_tris];
    int triangle_count = 0;

    while (triangle_count < max_tris) {
        uint8_t valid = reg_read8(B_T_VALID_ALL + rtcoreid * 0x58);
        uint8_t done = reg_read8(B_T_DONE_OUT + rtcoreid * 0x58);
        if (valid) {
            int64_t a = reg_read64(B_T_V0X_OUT + rtcoreid * 0x58);
            int64_t b = reg_read64(B_T_V0Y_OUT + rtcoreid * 0x58);
            int64_t c = reg_read64(B_T_V0Z_OUT + rtcoreid * 0x58);
            int64_t d = reg_read64(B_T_V1X_OUT + rtcoreid * 0x58);
            int64_t e = reg_read64(B_T_V1Y_OUT + rtcoreid * 0x58);
            int64_t f = reg_read64(B_T_V1Z_OUT + rtcoreid * 0x58);
            int64_t g = reg_read64(B_T_V2X_OUT + rtcoreid * 0x58);
            int64_t h = reg_read64(B_T_V2Y_OUT + rtcoreid * 0x58);
            int64_t i = reg_read64(B_T_V2Z_OUT + rtcoreid * 0x58);

            if (triangle_count < 18) {
                triangles[triangle_count] = (Triangle) {vec3(a, b, c), vec3(d, e, f),
                     vec3(g, h, i), sphere_color, sphere_coefs};
            } else {
                triangles[triangle_count] = (Triangle) {vec3(a, b, c), vec3(d, e, f),
                    vec3(g, h, i), floor_color, floor_coefs};
            }
            triangle_count ++;
        }
        if (!valid && done)
            break;
    }
    // printf("Core %lu received all %d triangles\n", rtcoreid, triangle_count);

    // Finished fetching triangles

    int max_lights = 10;
    int light_count = 0;
    Light* lights = (Light*)malloc(sizeof(Light) * max_lights);

    Light light1 = (Light) {vec3(TO_FIXED(-5.0), TO_FIXED(-5.01), TO_FIXED(4.0)), WHITE};
    lights[light_count++] = light1;

    int max_recursion = 1;
    int specular_k = 20;
    
    BVHNode* main_node =  build_bvh(triangles, triangle_count, 0);

    // each core renders a part of the picture
    int rtcore_count = n_cores - 1;
    int y_begin = rtcoreid * HEIGHT / rtcore_count;
    int y_end = y_begin + HEIGHT / rtcore_count;
    for (int y = y_begin; y < y_end; y++) {
        for (int x = 0; x < WIDTH; x++) {
            fixed u = FIXED_SUB(viewport_y0, FIXED_MUL(viewport_size, FIXED_DIV(TO_FIXED(x), TO_FIXED(WIDTH))));
            fixed v = FIXED_SUB(viewport_z0, FIXED_MUL(viewport_size, FIXED_DIV(TO_FIXED(y), TO_FIXED(HEIGHT))));
            Vec3 target = vec3(0, u, v);
            Vec3 current_direction = normalize(sub(target, camera));
            Vec3 current_origin = camera;

            Color total_ray_color = BLACK;
            
            fixed reflection_coef = FIXED_ONE;
            int current_depth = 0;
            
            while (current_depth < max_recursion) {
                Coefs traced_hit_coefs = COEF0;
                Vec3 traced_hit_point = VEC0;
                Vec3 traced_hit_normal = VEC0;
                Color traced_ray_color = BLACK;

                if (!trace_ray(light_count, lights, specular_k, current_origin, current_direction, camera,
                &traced_hit_coefs, &traced_hit_point, &traced_hit_normal, &traced_ray_color, main_node, rtcoreid))
                    break;

                current_origin = traced_hit_point;
                current_direction = reflect(current_direction, traced_hit_normal);
                current_depth ++;
                total_ray_color = add_c(total_ray_color, scale_c_by_fixed(traced_ray_color, reflection_coef));
                reflection_coef = FIXED_MUL(reflection_coef, traced_hit_coefs.r);

            }

            Color pixel = clip(total_ray_color);
            // Send pixel
            // printf("About to write %d\n", rtcoreid);
            reg_write64(FB_INPUT + rtcoreid * 0x8, pack_data((uint16_t) x, (uint16_t) y, (uint8_t) FROM_FIXED(FIXED_MUL(pixel.r, TO_FIXED(255))),
            (uint8_t) FROM_FIXED(FIXED_MUL(pixel.g, TO_FIXED(255))), (uint8_t) FROM_FIXED(FIXED_MUL(pixel.b, TO_FIXED(255)))));
        }
        // printf("%d compelted\n", y);
    }

    free(lights);
    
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