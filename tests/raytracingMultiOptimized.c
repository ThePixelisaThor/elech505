#include "fixedPoints.h"
#include "raytracingAddresses.h"
#include "memoryMappingUtilities.h"
#include "raytracingUtilities.h"

#include <riscv-pk/encoding.h>
#include <stdio.h>
#include <stdint.h>
#include "marchid.h"
#include <math.h>

#define BVH_STACK 20

#define n_cores 3

#define WIDTH 40
#define HEIGHT 40

int traverse_bvh(Vec3 origin, Vec3 dir, BVHNode* node, 
                 fixed* hit_t, Vec3* hit_point, Vec3* hit_normal, Triangle* hit_triangle, size_t rtcoreid) {

    fixed min_dist = TO_FIXED(100000);
    
    BVHNode* stack[BVH_STACK];

    int top = 0;
    stack[top++] = node;

    int hit = 0;
                    
    uint8_t hit_local = 1;
    
    REG_WRITE64(ORIGINX_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, origin.x);
    REG_WRITE64(ORIGINY_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, origin.y);
    REG_WRITE64(ORIGINZ_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, origin.z);

    REG_WRITE64(DIRX_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, dir.x);
    REG_WRITE64(DIRY_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, dir.y);
    REG_WRITE64(DIRZ_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, dir.z);

    REG_WRITE64(ORIGINX_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, origin.x);
    REG_WRITE64(ORIGINY_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, origin.y);
    REG_WRITE64(ORIGINZ_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, origin.z);

    REG_WRITE64(DIRX_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, dir.x);
    REG_WRITE64(DIRY_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, dir.y);
    REG_WRITE64(DIRZ_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, dir.z);

    while (top > 0) {
        BVHNode* current_node = stack[--top];

        // RayAABB start
  
        REG_WRITE64(MINX_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, current_node->bbox_min.x);
        REG_WRITE64(MINY_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, current_node->bbox_min.y);
        REG_WRITE64(MINZ_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, current_node->bbox_min.z);

        REG_WRITE64(MAXX_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, current_node->bbox_max.x);
        REG_WRITE64(MAXY_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, current_node->bbox_max.y);
        REG_WRITE64(MAXZ_AABB + rtcoreid * MEMORY_ACCEL_OFFSET, current_node->bbox_max.z);

        hit_local = REG_READ8(HIT_AABB + rtcoreid * MEMORY_ACCEL_OFFSET);
        
        if (!hit_local)
            continue;

        // RayAABB end

        if (current_node->triangle_count > 0) {
            for (int i = 0; i < current_node->triangle_count; i++) {
                Triangle tri = current_node->triangles[i];
                
                // RayIntersect start

                REG_WRITE64(TRIV0X_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v0.x);
                REG_WRITE64(TRIV0Y_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v0.y);
                REG_WRITE64(TRIV0Z_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v0.z);
            
                REG_WRITE64(TRIV1X_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v1.x);
                REG_WRITE64(TRIV1Y_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v1.y);
                REG_WRITE64(TRIV1Z_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v1.z);
            
                REG_WRITE64(TRIV2X_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v2.x);
                REG_WRITE64(TRIV2Y_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v2.y);
                REG_WRITE64(TRIV2Z_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET, tri.v2.z);
                

                hit_local = REG_READ8(HIT_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET);
                fixed t = REG_READ64(TOUT_INTERSECT + rtcoreid * MEMORY_ACCEL_OFFSET);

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
        } else {
            if (current_node->left) stack[top++] = current_node->left;
            if (current_node->right) stack[top++] = current_node->right;
        }
        if (top >= BVH_STACK) {
            printf("Stack overflow\n");
            top--;
        }
    }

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
            *ray_color = add_c(*ray_color, scale_c_by_fixed(triangle_hit.c, FIXED_MUL(FIXED_ABS(dot(*hit_normal, light_direction)), triangle_hit.k.d)));
            *ray_color = add_c(*ray_color, scale_c_by_fixed(light_color, fixed_pow(FIXED_ABS(dot(*hit_normal, normalize(add(light_direction, camera_direction)))), specular_k)));
        }
    }
    *hit_coefs = triangle_hit.k;
    return 1;
}

void core0_main() {
    REG_WRITE8(B_T_DONE_IN, 0);

    // This core generates trianges, then fetches pixels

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
        REG_WRITE64(B_T_V0X_IN, triangles[i].v0.x);
        REG_WRITE64(B_T_V0Y_IN, triangles[i].v0.y);
        REG_WRITE64(B_T_V0Z_IN, triangles[i].v0.z);
        REG_WRITE64(B_T_V1X_IN, triangles[i].v1.x);
        REG_WRITE64(B_T_V1Y_IN, triangles[i].v1.y);
        REG_WRITE64(B_T_V1Z_IN, triangles[i].v1.z);
        REG_WRITE64(B_T_V2X_IN, triangles[i].v2.x);
        REG_WRITE64(B_T_V2Y_IN, triangles[i].v2.y);
        REG_WRITE64(B_T_V2Z_IN, triangles[i].v2.z);
    }

    REG_WRITE8(B_T_DONE_IN, 1);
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
        valid = REG_READ8(FB_OUTPUT_VALID);
        if (valid) {
            pixel_received++;
            data = REG_READ64(FB_OUTPUT);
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
        uint8_t valid = REG_READ8(B_T_VALID_ALL + rtcoreid * B_T_OFFSET);
        uint8_t done = REG_READ8(B_T_DONE_OUT + rtcoreid * B_T_OFFSET);
        if (valid) {
            int64_t a = REG_READ64(B_T_V0X_OUT + rtcoreid * B_T_OFFSET);
            int64_t b = REG_READ64(B_T_V0Y_OUT + rtcoreid * B_T_OFFSET);
            int64_t c = REG_READ64(B_T_V0Z_OUT + rtcoreid * B_T_OFFSET);
            int64_t d = REG_READ64(B_T_V1X_OUT + rtcoreid * B_T_OFFSET);
            int64_t e = REG_READ64(B_T_V1Y_OUT + rtcoreid * B_T_OFFSET);
            int64_t f = REG_READ64(B_T_V1Z_OUT + rtcoreid * B_T_OFFSET);
            int64_t g = REG_READ64(B_T_V2X_OUT + rtcoreid * B_T_OFFSET);
            int64_t h = REG_READ64(B_T_V2Y_OUT + rtcoreid * B_T_OFFSET);
            int64_t i = REG_READ64(B_T_V2Z_OUT + rtcoreid * B_T_OFFSET);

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
            REG_WRITE64(FB_INPUT + rtcoreid * FB_OFFSET, pack_data((uint16_t) x, (uint16_t) y, (uint8_t) FROM_FIXED(FIXED_MUL(pixel.r, TO_FIXED(255))),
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