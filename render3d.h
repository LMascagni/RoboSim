#ifndef RENDER3D_H
#define RENDER3D_H

#include <SDL3/SDL.h>
#include "arm.h"

typedef struct {
    float x, y, z;
} vec3;

typedef struct {
    float yaw, pitch, roll;
    vec3 position;
    float fov;
    float aspect;
    float near_plane;
    float far_plane;
} Camera;

void renderArm3D(SDL_Renderer* renderer, const roboticArm* arm, const Camera* cam, int screen_w, int screen_h, int selected);
vec3 worldToCamera(vec3 point, const Camera* cam);
/* Projects a 3D point to screen coordinates.
    Returns 1 and fills out if projection is valid (in front of near plane),
    otherwise returns 0 and out is undefined. */
int projectToScreen(vec3 point, const Camera* cam, int screen_w, int screen_h, SDL_FPoint *out);

/* Compute screen positions for each joint (base and joint ends).
   out must have space for at least (arm->num_segments + 1) elements.
   Returns the number of positions written (<= max_out). */
int computeJointScreenPositions(const roboticArm* arm, const Camera* cam, int screen_w, int screen_h, SDL_FPoint *out, int max_out);

#endif
