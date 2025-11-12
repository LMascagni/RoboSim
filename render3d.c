#include <math.h>
#include "render3d.h"

/* Rotate vector v around axis (unit or non-unit) by angle (radians) using Rodrigues' rotation formula */
static vec3 rotate_around_axis(vec3 v, vec3 axis, float angle) {
    /* normalize axis */
    float ax = axis.x, ay = axis.y, az = axis.z;
    float alen = sqrtf(ax*ax + ay*ay + az*az);
    if (alen <= 1e-8f) return v;
    ax /= alen; ay /= alen; az /= alen;
    float c = cosf(angle);
    float s = sinf(angle);
    /* v*c + (axis x v)*s + axis*(axis . v)*(1-c) */
    vec3 cross = { ay * v.z - az * v.y,
                   az * v.x - ax * v.z,
                   ax * v.y - ay * v.x };
    float dot = ax * v.x + ay * v.y + az * v.z;
    vec3 out;
    out.x = v.x * c + cross.x * s + ax * dot * (1.0f - c);
    out.y = v.y * c + cross.y * s + ay * dot * (1.0f - c);
    out.z = v.z * c + cross.z * s + az * dot * (1.0f - c);
    return out;
}

/* Convert a world-space point into camera-space using yaw/pitch (look-at style).
   Camera's yaw rotates around Y (up) and pitch around local X (right). We compute
   the camera basis (right, up, forward) from yaw/pitch and return coordinates
   in that basis: x = dot(diff, right), y = dot(diff, up), z = dot(diff, forward).
   This is clearer and avoids ambiguity with previous rotatePoint ordering. */
vec3 worldToCamera(vec3 p, const Camera* cam) {
    vec3 diff = { p.x - cam->position.x, p.y - cam->position.y, p.z - cam->position.z };

    float cy = cosf(cam->yaw);
    float sy = sinf(cam->yaw);
    float cp = cosf(cam->pitch);
    float sp = sinf(cam->pitch);

    /* Forward vector (camera looks along +Z in camera space) */
    vec3 forward = { sy * cp, sp, cy * cp };
    /* Right vector = normalize(cross(forward, world_up)) where world_up = (0,1,0) */
    vec3 right = { forward.z * 0.0f - forward.y * 0.0f, forward.x * 0.0f - forward.z * 1.0f, forward.y * 1.0f - forward.x * 0.0f };
    /* The above expands to cross(forward, up) = (forward.z*0 - forward.y*0, forward.x*0 - forward.z*1, forward.y*1 - forward.x*0)
       which simplifies to (-forward.z, 0 - forward.z*1?, etc). Simpler: compute right = (cy, 0, -sy) rotated by yaw only.
       We'll compute right directly from yaw: */
    right.x = cy;
    right.y = 0.0f;
    right.z = -sy;
    /* normalize right (should already be unit) */
    float rlen = sqrtf(right.x*right.x + right.y*right.y + right.z*right.z);
    if (rlen > 0.000001f) { right.x/=rlen; right.y/=rlen; right.z/=rlen; }

    /* Up vector = cross(right, forward) */
    vec3 up = { right.y * forward.z - right.z * forward.y,
                right.z * forward.x - right.x * forward.z,
                right.x * forward.y - right.y * forward.x };

    vec3 outv;
    outv.x = diff.x * right.x + diff.y * right.y + diff.z * right.z;
    outv.y = diff.x * up.x + diff.y * up.y + diff.z * up.z;
    outv.z = diff.x * forward.x + diff.y * forward.y + diff.z * forward.z;
    return outv;
}

int projectToScreen(vec3 p, const Camera* cam, int screen_w, int screen_h, SDL_FPoint *out) {
    if (!out) return 0;
    
    /* Point must be in front of near plane */
    if (p.z < cam->near_plane) return 0;

    /* Pinhole projection to NDC */
    float f = 1.0f / tanf(cam->fov * 0.5f);
    float ndc_x = (p.x * f) / (p.z * cam->aspect);
    float ndc_y = (p.y * f) / p.z;
    
    /* Convert NDC to screen coordinates */
    out->x = (ndc_x * 0.5f + 0.5f) * (float)screen_w;
    out->y = (ndc_y * 0.5f + 0.5f) * (float)screen_h;
    return 1;
}

/* Clip segment endpoints against the near plane. Returns 1 if any portion remains visible. */
static int clip_segment_to_near_plane(vec3 *a, vec3 *b, float near_plane) {
    const float epsilon = fmaxf(near_plane * 0.001f, 1e-4f);
    const float min_z = near_plane + epsilon;

    vec3 A = *a;
    vec3 B = *b;

    if (A.z <= near_plane && B.z <= near_plane) {
        return 0;
    }

    if (A.z <= near_plane) {
        float denom = B.z - A.z;
        if (fabsf(denom) < 1e-6f) {
            return 0;
        }
        float t = (min_z - A.z) / denom;
        A.x += (B.x - A.x) * t;
        A.y += (B.y - A.y) * t;
        A.z = min_z;
    } else if (A.z < min_z) {
        A.z = min_z;
    }

    if (B.z <= near_plane) {
        float denom = A.z - B.z;
        if (fabsf(denom) < 1e-6f) {
            return 0;
        }
        float t = (min_z - B.z) / denom;
        B.x += (A.x - B.x) * t;
        B.y += (A.y - B.y) * t;
        B.z = min_z;
    } else if (B.z < min_z) {
        B.z = min_z;
    }

    *a = A;
    *b = B;
    return 1;
}

/* Helper: linear interpolate between two RGB colors (blue -> orange) */
static void lerp_color(float t, Uint8 *r, Uint8 *g, Uint8 *b) {
    Uint8 r0 = 0, g0 = 128, b0 = 255; /* start */
    Uint8 r1 = 255, g1 = 128, b1 = 0; /* end */
    *r = (Uint8)((1.0f - t) * r0 + t * r1);
    *g = (Uint8)((1.0f - t) * g0 + t * g1);
    *b = (Uint8)((1.0f - t) * b0 + t * b1);
}

/* Draw a filled circle by horizontal scanlines */
static void draw_filled_circle(SDL_Renderer *renderer, float cx, float cy, int radius) {
    if (radius <= 0) return;
    for (int dy = -radius; dy <= radius; ++dy) {
        int dx = (int)(sqrtf((float)(radius*radius - dy*dy)) + 0.5f);
        float x0 = cx - dx;
        float x1 = cx + dx;
        float y = cy + dy;
        SDL_RenderLine(renderer, x0, y, x1, y);
    }
}

/* Draw a line with approximate thickness by drawing parallel offset lines */
static void draw_thick_line(SDL_Renderer* renderer, float x0, float y0, float x1, float y1, float thickness) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = sqrtf(dx*dx + dy*dy);
    if (len <= 0.0001f) {
        draw_filled_circle(renderer, x0, y0, (int)(thickness/2.0f));
        return;
    }
    float nx = -dy / len;
    float ny = dx / len;
    int half = (int)ceilf(thickness / 2.0f);
    for (int i = -half; i <= half; ++i) {
        float ox = nx * i;
        float oy = ny * i;
        SDL_RenderLine(renderer, x0 + ox, y0 + oy, x1 + ox, y1 + oy);
    }
}

void renderArm3D(SDL_Renderer* renderer, const roboticArm* arm, const Camera* cam, int screen_w, int screen_h, int selected) {
    if (!arm) return;

    vec3 origin = { arm->base_pose.pos.x, arm->base_pose.pos.y, arm->base_pose.pos.z };
    vec3 current = origin;

    /* improved ground grid: lines fade with depth, thicker major lines, and central axes
       also draw simple projected shadows under joints for depth cue */
    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);
    const int grid_size = 12; /* larger grid */
    const float step = 0.5f;
    /* place ground plane at world Y = 0.0 so it passes through origin */
    const float ground_y = 0.0f;

    /* draw lines parallel to Z (varying X) */
    for (int gx = -grid_size; gx <= grid_size; ++gx) {
        vec3 p1 = { (float)gx * step, ground_y, (float)(-grid_size) * step };
        vec3 p2 = { (float)gx * step, ground_y, (float)( grid_size) * step };
        vec3 cam1 = worldToCamera(p1, cam);
        vec3 cam2 = worldToCamera(p2, cam);
        SDL_FPoint s1, s2;
        int v1 = projectToScreen(cam1, cam, screen_w, screen_h, &s1);
        int v2 = projectToScreen(cam2, cam, screen_w, screen_h, &s2);
        if (v1 && v2) {
            /* depth cue: use average camera-space distance to modulate alpha */
            float dist = (cam1.z + cam2.z) * 0.5f;
            float alpha_f = 1.0f / (1.0f + dist * 0.12f);
            if (alpha_f < 0.08f) continue; /* too faint */
            int alpha = (int)(alpha_f * 180.0f);
            /* major lines every 4 steps */
            if ((gx % 4) == 0) {
                SDL_SetRenderDrawColor(renderer, 70, 70, 70, alpha);
                draw_thick_line(renderer, s1.x, s1.y, s2.x, s2.y, 2.5f);
            } else {
                SDL_SetRenderDrawColor(renderer, 40, 40, 40, alpha);
                SDL_RenderLine(renderer, s1.x, s1.y, s2.x, s2.y);
            }
        }
    }

    /* draw lines parallel to X (varying Z) */
    for (int gz = -grid_size; gz <= grid_size; ++gz) {
        vec3 p1 = { (float)(-grid_size) * step, ground_y, (float)gz * step };
        vec3 p2 = { (float)( grid_size) * step, ground_y, (float)gz * step };
        vec3 cam1 = worldToCamera(p1, cam);
        vec3 cam2 = worldToCamera(p2, cam);
        SDL_FPoint s1, s2;
        int v1 = projectToScreen(cam1, cam, screen_w, screen_h, &s1);
        int v2 = projectToScreen(cam2, cam, screen_w, screen_h, &s2);
        if (v1 && v2) {
            float dist = (cam1.z + cam2.z) * 0.5f;
            float alpha_f = 1.0f / (1.0f + dist * 0.12f);
            if (alpha_f < 0.08f) continue;
            int alpha = (int)(alpha_f * 180.0f);
            if ((gz % 4) == 0) {
                SDL_SetRenderDrawColor(renderer, 70, 70, 70, alpha);
                draw_thick_line(renderer, s1.x, s1.y, s2.x, s2.y, 2.5f);
            } else {
                SDL_SetRenderDrawColor(renderer, 40, 40, 40, alpha);
                SDL_RenderLine(renderer, s1.x, s1.y, s2.x, s2.y);
            }
        }
    }

    /* central axes for orientation (X and Z) */
    {
        vec3 ax1 = { -grid_size * step, ground_y, 0.0f };
        vec3 ax2 = {  grid_size * step, ground_y, 0.0f };
        vec3 az1 = { 0.0f, ground_y, -grid_size * step };
        vec3 az2 = { 0.0f, ground_y,  grid_size * step };
        SDL_FPoint s_ax1, s_ax2, s_az1, s_az2;
        if (projectToScreen(worldToCamera(ax1, cam), cam, screen_w, screen_h, &s_ax1) &&
            projectToScreen(worldToCamera(ax2, cam), cam, screen_w, screen_h, &s_ax2)) {
            SDL_SetRenderDrawColor(renderer, 200, 80, 80, 220);
            draw_thick_line(renderer, s_ax1.x, s_ax1.y, s_ax2.x, s_ax2.y, 3.5f);
        }
        if (projectToScreen(worldToCamera(az1, cam), cam, screen_w, screen_h, &s_az1) &&
            projectToScreen(worldToCamera(az2, cam), cam, screen_w, screen_h, &s_az2)) {
            SDL_SetRenderDrawColor(renderer, 100, 160, 240, 220);
            draw_thick_line(renderer, s_az1.x, s_az1.y, s_az2.x, s_az2.y, 3.5f);
        }
    }

    /* Draw a distinct marker for the world origin (0,0,0) so it's visible in the scene. */
    {
        vec3 worg = {0.0f, 0.0f, 0.0f};
        vec3 camO = worldToCamera(worg, cam);
        SDL_FPoint so;
        if (projectToScreen(camO, cam, screen_w, screen_h, &so)) {
            /* small halo + center */
            SDL_SetRenderDrawColor(renderer, 255, 255, 0, 200);
            draw_filled_circle(renderer, so.x, so.y, 6);
            SDL_SetRenderDrawColor(renderer, 40, 40, 40, 255);
            draw_filled_circle(renderer, so.x, so.y, 3);
        }
    }

    /* Draw an indicator for the positive world Y axis (up) starting at origin */
    {
        vec3 oy1 = {0.0f, 0.0f, 0.0f};
        vec3 oy2 = {0.0f, 1.0f, 0.0f}; /* one unit up */
        vec3 cam1 = worldToCamera(oy1, cam);
        vec3 cam2 = worldToCamera(oy2, cam);
        SDL_FPoint s1, s2;
        int v1 = projectToScreen(cam1, cam, screen_w, screen_h, &s1);
        int v2 = projectToScreen(cam2, cam, screen_w, screen_h, &s2);
        if (v1 && v2) {
            SDL_SetRenderDrawColor(renderer, 120, 220, 120, 220); /* green for +Y */
            draw_thick_line(renderer, s1.x, s1.y, s2.x, s2.y, 3.0f);
            /* small arrow head */
            float ax = s2.x, ay = s2.y;
            SDL_SetRenderDrawColor(renderer, 120, 220, 120, 220);
            draw_filled_circle(renderer, ax, ay, 4);
        }
    }

    /* Maintain a local coordinate frame (right, up, forward) and apply yaw/pitch/roll
       in the local frame for each segment so that a parent's roll affects children. */
    vec3 forward = { 0.0f, 0.0f, 1.0f };
    vec3 right = { 1.0f, 0.0f, 0.0f };
    vec3 up = { 0.0f, 1.0f, 0.0f };
    for (int i = 0; i < arm->num_segments; ++i) {
        /* read local Euler angles (degrees) and convert to radians */
        float pitch_r = arm->segments[i].orient.pitch * (M_PI / 180.0f);
        float yaw_r   = arm->segments[i].orient.yaw   * (M_PI / 180.0f);
        float roll_r  = arm->segments[i].orient.roll  * (M_PI / 180.0f);

        /* Apply yaw about the current up axis (turn left/right) */
        if (fabsf(yaw_r) > 1e-6f) {
            forward = rotate_around_axis(forward, up, yaw_r);
            right   = rotate_around_axis(right,  up, yaw_r);
        }
        /* Apply pitch about the current right axis (look up/down) */
        if (fabsf(pitch_r) > 1e-6f) {
            forward = rotate_around_axis(forward, right, pitch_r);
            up      = rotate_around_axis(up,      right, pitch_r);
        }
        /* Apply roll about the current forward axis (tilt) */
        if (fabsf(roll_r) > 1e-6f) {
            right = rotate_around_axis(right, forward, roll_r);
            up    = rotate_around_axis(up,    forward, roll_r);
        }

        /* ensure forward is normalized before using as direction */
        float flen = sqrtf(forward.x*forward.x + forward.y*forward.y + forward.z*forward.z);
        vec3 dir = forward;
        if (flen > 1e-8f) { dir.x /= flen; dir.y /= flen; dir.z /= flen; }

        vec3 next = {
            current.x + arm->segments[i].length * dir.x,
            current.y + arm->segments[i].length * dir.y,
            current.z + arm->segments[i].length * dir.z
        };

        /* Transform segment endpoints to camera space */
        vec3 camA = worldToCamera(current, cam);
        vec3 camB = worldToCamera(next, cam);

        /* Simple clipping: if both points are behind near plane, skip segment.
           If one point crosses near plane, clip it to near plane. */
        int skip = 0;
        float safe_near = cam->near_plane; /* slightly beyond near plane to pass projection test */
        
        if (camA.z < cam->near_plane && camB.z < cam->near_plane) {
            /* Both points behind near plane - skip segment */
            skip = 1;
        } else {
            /* At least one point is visible - clip if needed */
            if (camA.z < cam->near_plane) {
                /* Clip A to near plane */
                float t = (safe_near - camA.z) / (camB.z - camA.z);
                camA.x = camA.x + t * (camB.x - camA.x);
                camA.y = camA.y + t * (camB.y - camA.y);
                camA.z = safe_near;
            }
            if (camB.z < cam->near_plane) {
                /* Clip B to near plane */
                float t = (safe_near - camB.z) / (camA.z - camB.z);
                camB.x = camB.x + t * (camA.x - camB.x);
                camB.y = camB.y + t * (camA.y - camB.y);
                camB.z = safe_near;
            }
        }

        if (skip) {
            current = next;
            continue;
        }

        /* Project the segment endpoints; draw full segment if both endpoints project, otherwise draw a stub. */
        SDL_FPoint a2d, b2d;
        int a_ok = projectToScreen(camA, cam, screen_w, screen_h, &a2d);
        int b_ok = projectToScreen(camB, cam, screen_w, screen_h, &b2d);

        /* color for this segment */
        float tcol = (arm->num_segments > 1) ? ((float)i / (float)(arm->num_segments - 1)) : 0.0f;
        Uint8 rcol,gcol,bcol;
        lerp_color(tcol, &rcol, &gcol, &bcol);
        SDL_SetRenderDrawColor(renderer, rcol, gcol, bcol, 255);

        if (a_ok && b_ok) {
            draw_thick_line(renderer, a2d.x, a2d.y, b2d.x, b2d.y, 6.0f);
        } else if (a_ok && !b_ok) {
            /* draw stub from a2d toward b2d direction */
            float stub_len = 15.0f;
            float dx = b2d.x - a2d.x;
            float dy = b2d.y - a2d.y;
            float len = sqrtf(dx*dx + dy*dy);
            if (len > 0.0001f) {
                float nx = dx / len;
                float ny = dy / len;
                draw_thick_line(renderer, a2d.x, a2d.y, a2d.x + nx*stub_len, a2d.y + ny*stub_len, 6.0f);
            }
        } else if (!a_ok && b_ok) {
            /* draw stub ending at b2d */
            float stub_len = 15.0f;
            float dx = a2d.x - b2d.x;
            float dy = a2d.y - b2d.y;
            float len = sqrtf(dx*dx + dy*dy);
            if (len > 0.0001f) {
                float nx = dx / len;
                float ny = dy / len;
                draw_thick_line(renderer, b2d.x, b2d.y, b2d.x + nx*stub_len, b2d.y + ny*stub_len, 6.0f);
            }
        }

        /* draw joint at start - use original camA for joint position */
        SDL_FPoint jointA;
        if (projectToScreen(camA, cam, screen_w, screen_h, &jointA)) {
            SDL_SetRenderDrawColor(renderer, 20, 20, 20, 255);
            draw_filled_circle(renderer, jointA.x, jointA.y, 6);
            SDL_SetRenderDrawColor(renderer, rcol, gcol, bcol, 255);
            draw_filled_circle(renderer, jointA.x, jointA.y, 4);
            if (i == selected) {
                SDL_SetRenderDrawColor(renderer, 255, 255, 255, 200);
                draw_filled_circle(renderer, jointA.x, jointA.y, 8);
                SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
                draw_filled_circle(renderer, jointA.x, jointA.y, 3);
            }
        }

        current = next;
    }

    vec3 camEnd = worldToCamera(current, cam);
    SDL_FPoint end2d;
    if (projectToScreen(camEnd, cam, screen_w, screen_h, &end2d)) {
        SDL_SetRenderDrawColor(renderer, 200, 200, 200, 255);
        draw_filled_circle(renderer, end2d.x, end2d.y, 6);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        draw_filled_circle(renderer, end2d.x, end2d.y, 3);
    }
}

int computeJointScreenPositions(const roboticArm* arm, const Camera* cam, int screen_w, int screen_h, SDL_FPoint *out, int max_out) {
    if (!arm || !cam || !out || max_out <= 0) return 0;
    int written = 0;

    vec3 current = { arm->base_pose.pos.x, arm->base_pose.pos.y, arm->base_pose.pos.z };
    /* include base as joint 0 */
    vec3 camBase = worldToCamera(current, cam);
    SDL_FPoint p;
    if (projectToScreen(camBase, cam, screen_w, screen_h, &p)) {
        if (written < max_out) out[written++] = p;
    } else {
        /* still store something? skip if not visible */
        if (written < max_out) { /* store an invalid point with negative coords */ out[written].x = -1.0f; out[written].y = -1.0f; written++; }
    }

    /* Use same local-frame FK as the renderer so roll affects children */
    vec3 forward = { 0.0f, 0.0f, 1.0f };
    vec3 right = { 1.0f, 0.0f, 0.0f };
    vec3 up = { 0.0f, 1.0f, 0.0f };
    for (int i = 0; i < arm->num_segments; ++i) {
        float pitch_r = arm->segments[i].orient.pitch * (M_PI / 180.0f);
        float yaw_r   = arm->segments[i].orient.yaw   * (M_PI / 180.0f);
        float roll_r  = arm->segments[i].orient.roll  * (M_PI / 180.0f);

        if (fabsf(yaw_r) > 1e-6f) {
            forward = rotate_around_axis(forward, up, yaw_r);
            right   = rotate_around_axis(right,  up, yaw_r);
        }
        if (fabsf(pitch_r) > 1e-6f) {
            forward = rotate_around_axis(forward, right, pitch_r);
            up      = rotate_around_axis(up,      right, pitch_r);
        }
        if (fabsf(roll_r) > 1e-6f) {
            right = rotate_around_axis(right, forward, roll_r);
            up    = rotate_around_axis(up,    forward, roll_r);
        }

        float flen = sqrtf(forward.x*forward.x + forward.y*forward.y + forward.z*forward.z);
        vec3 dir = forward;
        if (flen > 1e-8f) { dir.x /= flen; dir.y /= flen; dir.z /= flen; }

        vec3 next = {
            current.x + arm->segments[i].length * dir.x,
            current.y + arm->segments[i].length * dir.y,
            current.z + arm->segments[i].length * dir.z
        };

        vec3 camP = worldToCamera(next, cam);
        SDL_FPoint spoint;
        if (projectToScreen(camP, cam, screen_w, screen_h, &spoint)) {
            if (written < max_out) out[written++] = spoint;
        } else {
            if (written < max_out) { out[written].x = -1.0f; out[written].y = -1.0f; written++; }
        }

        current = next;
    }

    /* Append the world origin (0,0,0) as a labeled point at the end */
    if (written < max_out) {
        vec3 worg = {0.0f, 0.0f, 0.0f};
        vec3 camO = worldToCamera(worg, cam);
        SDL_FPoint so;
        if (projectToScreen(camO, cam, screen_w, screen_h, &so)) {
            out[written++] = so;
        } else {
            out[written].x = -1.0f; out[written].y = -1.0f; written++;
        }
    }
    return written;
}
