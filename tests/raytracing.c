// chipyard-start
// in tests : cmake --build ./build --target all
// in sims/verilator : make run-binary-debug CONFIG=MyCustomHeteroConfig BINARY=../../tests/build/raytracing.riscv LOADMEM=1

#include <riscv-pk/encoding.h>
#include <stdio.h>
#include "marchid.h"
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <stdbool.h> 

static size_t n_cores = 3;

#define WIDTH 10
#define HEIGHT 10

typedef struct {
    float x, y, z;
} Vec3;

typedef struct {
    float r, g, b;
} Color;

typedef struct {
    float d, s, r; // diffusion, specular, reflection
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

Vec3 vec3(float x, float y, float z) {
    Vec3 v = {x, y, z};
    return v;
}

Vec3 add(Vec3 a, Vec3 b) {
    return vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

Color add_c(Color a, Color b) {
    return (Color) {a.r + b.r, a.g + b.g, a.b + b.b};
}

Vec3 sub(Vec3 a, Vec3 b) {
    return vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

Vec3 scale(Vec3 v, float s) {
    return vec3(v.x * s, v.y * s, v.z * s);
}

Color scale_c(Color v, float s) {
    return (Color) {v.r * s, v.g * s, v.b * s};
}

Color clip(Color c) {
    return (Color) {
        fmin(fmax(c.r, 0.0), 1.0),
        fmin(fmax(c.g, 0.0), 1.0),
        fmin(fmax(c.b, 0.0), 1.0)
    };
}

float dot(Vec3 a, Vec3 b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

Vec3 cross(Vec3 a, Vec3 b) {
    return vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

Vec3 normalize(Vec3 v) {
    float mag = sqrtf(dot(v, v));
    return scale(v, 1.0f / mag);
}

Vec3 reflect(Vec3 ray_dir, Vec3 normal) {
    return sub(ray_dir, scale(scale(normal, 2), dot(ray_dir, normal)));
}

Vec3 vec3_min(Vec3 a, Vec3 b) {
    return (Vec3){fminf(a.x, b.x), fminf(a.y, b.y), fminf(a.z, b.z)};
}

Vec3 mul_vec(Vec3 a, Vec3 b) {
    return vec3(a.x*b.x, a.y*b.y, a.z*b.z);
}

Vec3 vec3_max(Vec3 a, Vec3 b) {
    return (Vec3){fmaxf(a.x, b.x), fmaxf(a.y, b.y), fmaxf(a.z, b.z)};
}

float max3(float a, float b, float c) {
    return fmaxf(fmaxf(a, b), c);
}

float min3(float a, float b, float c) {
    return fminf(fminf(a, b), c);
}

int ray_triangle_intersect(Vec3 orig, Vec3 dir, Triangle tri, float *out_t) {
    /*
    printf("%d %d %d, %d %d %d, %d %d %d, %d %d %d, %d %d %d\n", (int) orig.x * 100, (int) orig.y * 100, (int) orig.z * 100,
             (int) dir.x * 100, (int) dir.y * 100, (int) dir.z * 100,
              (int) tri.v0.x * 100, (int) tri.v0.y * 100, (int) tri.v0.z * 100,
              (int) tri.v1.x * 100, (int) tri.v1.y * 100, (int) tri.v1.z * 100,
              (int) tri.v2.x * 100, (int) tri.v2.y * 100, (int) tri.v2.z * 100);
              */
    const float EPSILON = 1e-3;
    Vec3 edge1 = sub(tri.v1, tri.v0);
    Vec3 edge2 = sub(tri.v2, tri.v0);
    Vec3 h = cross(dir, edge2);
    float a = dot(edge1, h);
    if (fabs(a) < EPSILON) return 0;

    float f = 1.0f / a;
    Vec3 s = sub(orig, tri.v0);
    float u = f * dot(s, h);
    if (u < 0.0f || u > 1.0f) return 0;

    Vec3 q = cross(s, edge1);
    float v = f * dot(dir, q);
    if (v < 0.0f || u + v > 1.0f) return 0;

    float t = f * dot(edge2, q);
    if (t > EPSILON) {
        *out_t = t;
        return 1;
    }
    return 0;
}

void save_ppm(const char *filename, Color img[HEIGHT][WIDTH]) {
    FILE *f = fopen(filename, "w");
    fprintf(f, "P3\n%d %d\n255\n", WIDTH, HEIGHT);
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            int r = (int)(255 * fminf(1.0f, img[y][x].r));
            int g = (int)(255 * fminf(1.0f, img[y][x].g));
            int b = (int)(255 * fminf(1.0f, img[y][x].b));
            fprintf(f, "%d %d %d ", r, g, b);
        }
        fprintf(f, "\n");
    }
    fclose(f);
}

#define TWO_PI (2.0f * M_PI)
#define HALF_PI (M_PI / 2.0f)

typedef struct BVHNode {
    struct BVHNode* left;
    struct BVHNode* right;
    Triangle* triangles;
    int triangle_count;
    Vec3 bbox_min;
    Vec3 bbox_max;
} BVHNode;

#define BLACK (Color) {0.0, 0.0, 0.0}
#define COEF0 (Coefs) {0.0, 0.0, 0.0}
#define VEC0 vec3(0.0, 0.0, 0.0)
#define TRI0 (Triangle) {VEC0, VEC0, VEC0, BLACK, COEF0}

float wrap_angle(float x) {
    while (x < - M_PI) x += TWO_PI;
    while (x > M_PI) x -= TWO_PI;
    return x;
}

float sinf_approx(float x) {
    x = wrap_angle(x);
    float x2 = x*x;

    return x * (0.99940307f - 0.1652461f * x2 + 0.007547f * x2 * x2);
}

float cosf_approx (float x) {
    return sinf_approx(HALF_PI - x);
}

float pow_approx(float base, int exponent) {
    float result = 1.0f;
    for (int i = 0; i < exponent; i ++) {
        result *= base;
    }

    return result;
}

float get_triangle_centroid_axis(const Triangle* tri, int axis) {
    float c = 0.0f;
    if (axis == 0) {
        c = (tri->v0.x + tri->v1.x + tri->v2.x) / 3.0f;
    } else if (axis == 1) {
        c = (tri->v0.y + tri->v1.y + tri->v2.y) / 3.0f;
    } else {
        c = (tri->v0.z + tri->v1.z + tri->v2.z) / 3.0f;
    }
    return c;
}

void swap_triangles(Triangle* a, Triangle* b) {
    Triangle temp = *a;
    *a = *b;
    *b = temp;
}

int partition(Triangle* tris, int low, int high, int axis) {
    float pivot = get_triangle_centroid_axis(&tris[high], axis);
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

BVHNode* build_bvh(Triangle* triangles, int total_triangle_count, int depth) {
    BVHNode* node = malloc(sizeof(BVHNode));
    node->left = node->right = NULL;
    node->triangles = NULL;
    node->triangle_count = 0;

    Vec3 bbox_min = (Vec3){FLT_MAX, FLT_MAX, FLT_MAX};
    Vec3 bbox_max = (Vec3){-FLT_MAX, -FLT_MAX, -FLT_MAX};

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


int ray_aabb_intersect(Vec3 origin, Vec3 dir, Vec3 min, Vec3 max) {
    Vec3 inv_dir = {1.0f / (dir.x + 1e-8f), 1.0f / (dir.y + 1e-8f), 1.0f / (dir.z + 1e-8f)};
    Vec3 tmin = mul_vec(sub(min, origin), inv_dir);
    Vec3 tmax = mul_vec(sub(max, origin), inv_dir);

    float t1x = fminf(tmin.x, tmax.x);
    float t2x = fmaxf(tmin.x, tmax.x);
    float t1y = fminf(tmin.y, tmax.y);
    float t2y = fmaxf(tmin.y, tmax.y);
    float t1z = fminf(tmin.z, tmax.z);
    float t2z = fmaxf(tmin.z, tmax.z);

    float t_near = max3(t1x, t1y, t1z);
    float t_far = min3(t2x, t2y, t2z);

    return (t_far >= t_near) && (t_far >= 0);
}

int traverse_bvh(Vec3 origin, Vec3 dir, BVHNode* node, 
                 float* hit_t, Vec3* hit_point, Vec3* hit_normal, Triangle* hit_triangle) {

    float min_dist = FLT_MAX;

    BVHNode** stack = malloc(sizeof(BVHNode*) * 64);
    int top = 0;
    stack[top++] = node;

    int hit = 0;

    while (top > 0) {
        BVHNode* current_node = stack[--top];
        if (!ray_aabb_intersect(origin, dir, current_node->bbox_min, current_node->bbox_max))
            continue;

        if (current_node->triangle_count > 0) {
            for (int i = 0; i < current_node->triangle_count; i++) {
                Triangle tri = current_node->triangles[i];
                float t = 0.0f; // was it really just this guy
                ray_triangle_intersect(origin, dir, tri, &t);
                if (t > 0.001f && t < min_dist) {
                    min_dist = t;
                    hit = 1;
                    *hit_t = t;
                    *hit_point = add(origin, scale(dir, t));
                    *hit_normal = normalize(cross(sub(tri.v1, tri.v0), sub(tri.v2, tri.v0)));
                    *hit_triangle = tri;
                }
            }
        } else {
            if (current_node->left) stack[top++] = current_node->left;
            if (current_node->right) stack[top++] = current_node->right;
        }
        if (top > 64) printf("Stack overflow\n");
    }

    free(stack);
    return hit;
}

int generate_sphere_triangles(Vec3 center, float radius, int segments, int rings, Color color, Coefs coefs, Triangle* triangles, int triangle_count) {
    int tri_index = 0;

    float cx = center.x;
    float cy = center.y;
    float cz = center.z;

    for (int i = 0; i < rings; i++) {
        printf("Ring %d\n", i);
        float lat0 = M_PI * (-0.5f + (float)i / rings);
        float lat1 = M_PI * (-0.5f + (float)(i + 1) / rings);
        float z0 = sinf_approx(lat0);
        float zr0 = cosf_approx(lat0);
        float z1 = sinf_approx(lat1);
        float zr1 = cosf_approx(lat1);

        for (int j = 0; j < segments; j++) {
            printf("Segment %d\n", j);
            float lng0 = 2 * M_PI * (float)j / segments;
            float lng1 = 2 * M_PI * (float)(j + 1) / segments;

            float x0 = cosf_approx(lng0), y0 = sinf_approx(lng0);
            float x1 = cosf_approx(lng1), y1 = sinf_approx(lng1);

            Vec3 p1 = (Vec3){cx + radius * x0 * zr0, cy + radius * y0 * zr0, cz + radius * z0};
            Vec3 p2 = (Vec3){cx + radius * x1 * zr0, cy + radius * y1 * zr0, cz + radius * z0};
            Vec3 p3 = (Vec3){cx + radius * x1 * zr1, cy + radius * y1 * zr1, cz + radius * z1};
            Vec3 p4 = (Vec3){cx + radius * x0 * zr1, cy + radius * y0 * zr1, cz + radius * z1};

            triangles[triangle_count + tri_index++] = (Triangle){p1, p2, p3, color, coefs};
            triangles[triangle_count + tri_index++] = (Triangle){p1, p3, p4, color, coefs};
        }
    }
    printf("Finished generating sphere\n");
    return tri_index;
}


int trace_ray(int light_count, Light* lights, float specular_k,
    Vec3 ray_origin, Vec3 ray_direction, Vec3 camera_pos,
    Coefs* hit_coefs, Vec3* hit_point, Vec3* hit_normal, Color* ray_color, BVHNode* main_node) {

    Triangle triangle_hit = TRI0;

    float t = 0.0f;
    if (!traverse_bvh(ray_origin, ray_direction, main_node, &t, hit_point, hit_normal, &triangle_hit))
        return 0;

    for (int i = 0; i < light_count; i++) {
        Vec3 light_direction = normalize(sub(lights[i].pos, *hit_point));
        Vec3 camera_direction = normalize(sub(camera_pos, *hit_point));
        Color light_color = lights[i].c;
        // is it hitting anything
        float t2 = 0.0f;

        Vec3 useless_hitpoint = VEC0;
        Vec3 useless_hitnormal = VEC0;
        Triangle useless_triangle_hit = TRI0;

        if (!traverse_bvh(*hit_point, light_direction, main_node, &t2, &useless_hitpoint, &useless_hitnormal, &useless_triangle_hit)) {
            *ray_color = add_c(*ray_color, scale_c(triangle_hit.c, fabs(dot(*hit_normal, light_direction)) * triangle_hit.k.d));
            *ray_color = add_c(*ray_color, scale_c(light_color, pow_approx(fabs(dot(*hit_normal, normalize(add(light_direction, camera_direction)))), specular_k)));
        }
    }
    *hit_coefs = triangle_hit.k;
    return 1;
}
    
void core0_main() {
    printf("Core 0 has started\n");
    Color image[HEIGHT][WIDTH];
    printf("a\n");
    Vec3 camera = vec3(-5, 0, 4);
    float viewport_y0 = 4;
    float viewport_z0 = 8;
    float viewport_size = 8;

    int max_tris = 1000;
    // Triangle* triangles = (Triangle*)malloc(sizeof(Triangle) * max_tris);
    Triangle triangles[max_tris];

    int triangle_count = 0;
    printf("b\n");
    Vec3 sphere_center = vec3(4, 0.01, 2);
    float sphere_radius = 2.0;
    Color sphere_color = (Color) {1.0, 1.0, 1.0};
    Coefs sphere_coefs = (Coefs) {1.0, 1.0, 0.5};
    int sphere_segments = 3;
    int sphere_rings = 3;

    triangle_count += generate_sphere_triangles(sphere_center, sphere_radius, sphere_segments, sphere_rings, sphere_color, sphere_coefs, triangles, triangle_count);
    printf("c\n");
    float floor_z = 0;
    float floor_size = 10;
    float floor_length = 1000;
    Color floor_color = (Color) {1.0, 0.0, 0.0};
    Coefs floor_coefs = (Coefs) {0.75, 0.5, 0.5};

    Triangle floor1 = (Triangle) {vec3(0, floor_size, floor_z), vec3(floor_length, floor_size, floor_z), vec3(floor_length, -floor_size, floor_z), floor_color, floor_coefs};
    Triangle floor2 = (Triangle) {vec3(0, floor_size, floor_z), vec3(floor_length, -floor_size, floor_z), vec3(0, -floor_size, floor_z), floor_color, floor_coefs};

    triangles[triangle_count++] = floor1;
    triangles[triangle_count++] = floor2;

    int max_lights = 10;
    int light_count = 0;
    Light* lights = (Light*)malloc(sizeof(Light) * max_lights);
    printf("d\n");
    Light light1 = (Light) {vec3(-5.0, -5.01, 4.0), (Color) {1.0, 1.0, 1.0}};
    lights[light_count++] = light1;

    int max_recursion = 1;
    float specular_k = 20;
    
    BVHNode* main_node =  build_bvh(triangles, triangle_count, 0);

    for (int y = 6; y < HEIGHT; y++) {
        printf("%d/%d\n", y, HEIGHT);
        for (int x = 0; x < WIDTH; x++) {
            float u = viewport_y0 - viewport_size * (float)x / WIDTH;
            float v = viewport_z0 - viewport_size * (float)y / HEIGHT;
            Vec3 target = vec3(0, u, v);
            Vec3 current_direction = normalize(sub(target, camera));
            Vec3 current_origin = camera;

            Color total_ray_color = (Color) {0.0, 0.0, 0.0};
            
            float reflection_coef = 1.0;
            int current_depth = 0;
            
            while (current_depth < max_recursion) {
                Coefs traced_hit_coefs = (Coefs) {0.0, 0.0, 0.0};
                Vec3 traced_hit_point = vec3(0.0, 0.0, 0.0);
                Vec3 traced_hit_normal = vec3(0.0, 0.0, 0.0);
                Color traced_ray_color = (Color) {0.0, 0.0, 0.0};

                if (!trace_ray(light_count, lights, specular_k, current_origin, current_direction, camera,
                    &traced_hit_coefs, &traced_hit_point, &traced_hit_normal, &traced_ray_color, main_node))
                        break;

                current_origin = traced_hit_point;
                current_direction = reflect(current_direction, traced_hit_normal);
                current_depth ++;
                total_ray_color = add_c(total_ray_color, scale_c(traced_ray_color, reflection_coef));
                reflection_coef *= traced_hit_coefs.r;

            }

            Color pixel = clip(total_ray_color);
            image[y][x] = pixel;
            printf("%d %d %d ", (int) (pixel.r * 255), (int) (pixel.g * 255), (int) (pixel.b * 255));
        }
        printf("\n");
    }

    // save_ppm("output.ppm", image);
    // printf("Image saved as output.ppm\n");
    free(triangles);
    printf("Finished image");
    while(1);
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