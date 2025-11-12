#include <SDL3/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <SDL3_ttf/SDL_ttf.h>

#include "arm.h"
#include "render3d.h"

int main(int argc, char* argv[]) {
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        printf("SDL_Init Error: %s\n", SDL_GetError());
        return 1;
    }

    const int screen_w = 800, screen_h = 600;
    SDL_Window* win = SDL_CreateWindow("Robotic Arm 3D SDL3", screen_w, screen_h, SDL_WINDOW_RESIZABLE);
    if (!win) { printf("SDL_CreateWindow Error: %s\n", SDL_GetError()); SDL_Quit(); return 1; }

    SDL_Renderer* renderer = SDL_CreateRenderer(win, NULL);
    if (!renderer) { printf("SDL_CreateRenderer Error: %s\n", SDL_GetError()); SDL_DestroyWindow(win); SDL_Quit(); return 1; }

    /* Create a second window with simple clickable controls */
    SDL_Window* ctrl_win = SDL_CreateWindow("Controls", 300, 360, 0);
    if (!ctrl_win) { printf("SDL_CreateWindow (controls) Error: %s\n", SDL_GetError()); }
    SDL_Renderer* ctrl_renderer = NULL;
    Uint32 ctrl_win_id = 0;
    if (ctrl_win) {
        ctrl_renderer = SDL_CreateRenderer(ctrl_win, NULL);
        if (!ctrl_renderer) { printf("SDL_CreateRenderer (controls) Error: %s\n", SDL_GetError()); SDL_DestroyWindow(ctrl_win); ctrl_win = NULL; }
        else {
            ctrl_win_id = SDL_GetWindowID(ctrl_win);
        }
    }

    /* Initialize SDL_ttf and try to open a system font for UI text labels */
    TTF_Font *font = NULL;
    int ttf_available = 0;
    if (TTF_Init()) {
        /* try a few common Windows fonts, fallback to NULL if none found */
        const char *font_candidates[] = {"C:\\Windows\\Fonts\\arial.ttf", "C:\\Windows\\Fonts\\segoeui.ttf", "C:\\Windows\\Fonts\\verdana.ttf"};
        for (int i = 0; i < (int)(sizeof(font_candidates)/sizeof(font_candidates[0])); ++i) {
            font = TTF_OpenFont(font_candidates[i], 14.0f);
            if (font) { ttf_available = 1; break; }
        }
        if (!font) {
            printf("TTF: no system font found; button labels will be disabled\n");
        }
    } else {
        printf("TTF_Init failed: %s\n", SDL_GetError());
    }

    /* Create a robotic arm using the arm module */
    roboticArm* arm = create_robotic_arm(1, "arm", 3);
    if (!arm) { printf("Failed to create arm\n"); SDL_DestroyRenderer(renderer); SDL_DestroyWindow(win); SDL_Quit(); return 1; }

    /* Place the arm base at (3,3,3) as requested */
    arm->base_pose.pos.x = 3.0f;
    arm->base_pose.pos.y = 3.0f;
    arm->base_pose.pos.z = 3.0f;

    int selected = 0;
    int running = 1;
    int show_labels = 0; /* whether to draw joint/segment labels on main view */

    /* Camera: we'll use an orbit camera around the arm base (spherical coords)
       cam.yaw and cam.pitch store orientation; cam_distance is radius. */
    Camera cam = {0};
    cam.fov = 60.0f * (M_PI/180.0f);
    cam.aspect = (float)screen_w / (float)screen_h;
    cam.near_plane = 0.1f; cam.far_plane = 100.0f;
    cam.yaw = (float)M_PI; /* look toward negative Z initially */
    cam.pitch = 0.0f;
    cam.roll = 0.0f;

    /* FPS-style camera: position and orientation. Start behind the arm. */
    /* Start behind the arm looking toward the origin (+Z is forward in our camera space) */
    cam.position.x = 0.0f;
    cam.position.y = 1.0f;
    cam.position.z = -5.0f;
    cam.yaw = 0.0f; /* look toward +Z initially */
    cam.pitch = 0.0f;

    const float mouse_sensitivity = 0.0025f; /* radians per pixel */
    const float move_speed = 0.12f; /* units per frame */

    /* Window id for main window so we can distinguish events coming from the controls window */
    Uint32 main_win_id = SDL_GetWindowID(win);

    /* Mouse camera control flag and initial relative-mouse mode. When false, mouse motion won't change camera. */
    int mouse_controls_enabled = 1;
    SDL_SetWindowRelativeMouseMode(win, mouse_controls_enabled);

    while (running) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_EVENT_QUIT) running = 0;
            /* handle clicks in control window */
            else if (e.type == SDL_EVENT_MOUSE_BUTTON_DOWN && ctrl_win) {
                if (e.button.windowID == ctrl_win_id && e.button.button == 1 && e.button.down) {
                    int mx = e.button.x;
                    int my = e.button.y;
                    /* Labels toggle quick check (area placed above the segment info) */
                    if (my >= 330 && my <= 355 && mx >= 10 && mx <= 150) {
                        show_labels = !show_labels;
                        printf("Show labels: %s\n", show_labels ? "ON" : "OFF");
                    } else
                    /* Define simple button zones (x,y,width,height) */
                    /* Row 0: Select 1/2/3 */
                    if (my >= 10 && my <= 60) {
                        if (mx >= 10 && mx <= 90) selected = 0;
                        else if (mx >= 105 && mx <= 185) selected = 1;
                        else if (mx >= 200 && mx <= 280) selected = 2;
                        printf("Selected segment: %d\n", selected+1);
                    }
                    /* Row 1: Yaw +/- */
                    else if (my >= 80 && my <= 130) {
                        if (mx >= 10 && mx <= 140) { arm->segments[selected].orient.yaw += 5.0f; printf("Yaw+ -> %f\n", arm->segments[selected].orient.yaw); }
                        else if (mx >= 160 && mx <= 280) { arm->segments[selected].orient.yaw -= 5.0f; printf("Yaw- -> %f\n", arm->segments[selected].orient.yaw); }
                    }
                    /* Row 2: Pitch +/- */
                    else if (my >= 150 && my <= 200) {
                        if (mx >= 10 && mx <= 140) { arm->segments[selected].orient.pitch += 5.0f; printf("Pitch+ -> %f\n", arm->segments[selected].orient.pitch); }
                        else if (mx >= 160 && mx <= 280) { arm->segments[selected].orient.pitch -= 5.0f; printf("Pitch- -> %f\n", arm->segments[selected].orient.pitch); }
                    }
                    /* Row 3: Roll +/- */
                    else if (my >= 220 && my <= 270) {
                        if (mx >= 10 && mx <= 140) { arm->segments[selected].orient.roll += 5.0f; printf("Roll+ -> %f\n", arm->segments[selected].orient.roll); }
                        else if (mx >= 160 && mx <= 280) { arm->segments[selected].orient.roll -= 5.0f; printf("Roll- -> %f\n", arm->segments[selected].orient.roll); }
                    }
                    /* Row 4: Mouse toggle / Quit */
                    else if (my >= 290 && my <= 340) {
                        if (mx >= 10 && mx <= 140) {
                            /* Toggle whether mouse motion controls the camera. When disabled, release relative mouse mode so cursor is usable. */
                            mouse_controls_enabled = !mouse_controls_enabled;
                            SDL_SetWindowRelativeMouseMode(win, mouse_controls_enabled);
                            printf("Mouse camera control: %s\n", mouse_controls_enabled ? "ENABLED" : "DISABLED");
                        } else if (mx >= 160 && mx <= 280) {
                            running = 0;
                        }
                    }
                }
            }
            else if (e.type == SDL_EVENT_KEY_DOWN) {
                switch (e.key.scancode) {
                    /* segment controls (degrees) */
                    case SDL_SCANCODE_Q: arm->segments[selected].orient.yaw += 5.0f; break;
                    case SDL_SCANCODE_E: arm->segments[selected].orient.yaw -= 5.0f; break;
                    case SDL_SCANCODE_R: arm->segments[selected].orient.pitch += 5.0f; break;
                    case SDL_SCANCODE_F: arm->segments[selected].orient.pitch -= 5.0f; break;
                    case SDL_SCANCODE_T: arm->segments[selected].orient.roll += 5.0f; break;
                    case SDL_SCANCODE_G: arm->segments[selected].orient.roll -= 5.0f; break;
                    case SDL_SCANCODE_1: selected = 0; break;
                    case SDL_SCANCODE_2: if (arm->num_segments>1) selected = 1; break;
                    case SDL_SCANCODE_3: if (arm->num_segments>2) selected = 2; break;
                    case SDL_SCANCODE_ESCAPE: running = 0; break;

                    /* toggle mouse control even when mouse is captured (useful to release relative mode) */
                    case SDL_SCANCODE_M:
                        mouse_controls_enabled = !mouse_controls_enabled;
                        SDL_SetWindowRelativeMouseMode(win, mouse_controls_enabled);
                        printf("Mouse camera control (keyboard): %s\n", mouse_controls_enabled ? "ENABLED" : "DISABLED");
                        break;

                    /* toggle labels overlay */
                    case SDL_SCANCODE_L:
                        show_labels = !show_labels;
                        printf("Show labels (keyboard): %s\n", show_labels ? "ON" : "OFF");
                        break;

                    /* arrow keys rotate camera a bit; movement handled per-frame */
                    case SDL_SCANCODE_UP: cam.pitch += 0.05f; break;
                    case SDL_SCANCODE_DOWN: cam.pitch -= 0.05f; break;
                    case SDL_SCANCODE_LEFT: cam.yaw -= 0.05f; break;
                    case SDL_SCANCODE_RIGHT: cam.yaw += 0.05f; break;
                }
                /* ensure no roll from keyboard input */
                cam.roll = 0.0f;
            }
            else if (e.type == SDL_EVENT_MOUSE_MOTION) {
                /* Only apply relative mouse motion to the camera when enabled and coming from the main window. */
                if (e.motion.windowID == main_win_id && mouse_controls_enabled) {
                    float dx = e.motion.xrel;
                    float dy = e.motion.yrel;
                    cam.yaw += dx * mouse_sensitivity;
                    /* Make mouse Y non-inverted: moving the mouse up increases pitch (look up) */
                    cam.pitch -= dy * mouse_sensitivity;
                    const float pitch_limit = (float)(M_PI_2 - 0.01);
                    if (cam.pitch > pitch_limit) cam.pitch = pitch_limit;
                    if (cam.pitch < -pitch_limit) cam.pitch = -pitch_limit;
                    /* ensure mouse only affects yaw and pitch */
                    cam.roll = 0.0f;
                }
            } else if (e.type == SDL_EVENT_MOUSE_WHEEL) {
                /* Mouse wheel moves forward/back along camera forward vector */
                float wheel = e.wheel.y;
                /* compute forward on horizontal plane */
                float fx = sinf(cam.yaw);
                float fz = cosf(cam.yaw);
                cam.position.x += fx * (-wheel) * move_speed * 4.0f;
                cam.position.z += fz * (-wheel) * move_speed * 4.0f;
            }
        }

        /* Per-frame movement using keyboard state for smooth FPS movement */
        const bool *keystate = SDL_GetKeyboardState(NULL);
        float move_x = 0.0f, move_z = 0.0f;
        float fx = sinf(cam.yaw);
        float fz = cosf(cam.yaw);
        float rx = cosf(cam.yaw);
        float rz = -sinf(cam.yaw);
        if (keystate[SDL_SCANCODE_W]) { move_x += fx * move_speed; move_z += fz * move_speed; }
        if (keystate[SDL_SCANCODE_S]) { move_x -= fx * move_speed; move_z -= fz * move_speed; }
        if (keystate[SDL_SCANCODE_A]) { move_x -= rx * move_speed; move_z -= rz * move_speed; }
        if (keystate[SDL_SCANCODE_D]) { move_x += rx * move_speed; move_z += rz * move_speed; }
        /* vertical movement (optional): space up, LCTRL down */
        if (keystate[SDL_SCANCODE_SPACE]) cam.position.y += move_speed;
        if (keystate[SDL_SCANCODE_LCTRL]) cam.position.y -= move_speed;

        cam.position.x += move_x;
        cam.position.z += move_z;

        SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
        SDL_RenderClear(renderer);

        /* Render using the 3D helper (pass selected segment for highlighting) */
        renderArm3D(renderer, arm, &cam, screen_w, screen_h, selected);

        /* If labels overlay is enabled, compute joint screen positions and draw text labels */
        if (show_labels && ttf_available && font) {
            int maxj = arm->num_segments + 2; /* base + segments + origin */
            SDL_FPoint *joints = (SDL_FPoint*)malloc(sizeof(SDL_FPoint) * maxj);
            if (joints) {
                int got = computeJointScreenPositions(arm, &cam, screen_w, screen_h, joints, maxj);
                SDL_Color white = {255,255,255,255};
                char buf[512];
                for (int ji = 0; ji < got; ++ji) {
                    if (joints[ji].x < 0.0f) continue; /* skipped/invalid */

                    /* Build multiline lines for each joint */
                    const int MAX_LINES = 5;
                    char lines[MAX_LINES][256];
                    int nlines = 0;
                    /* If this is the last returned point and equals the extra origin entry, label it as world origin */
                    if (ji == 0) {
                        snprintf(lines[nlines++], sizeof(lines[0]), "Base");
                        snprintf(lines[nlines++], sizeof(lines[0]), "pos=(%.2f, %.2f, %.2f)", arm->base_pose.pos.x, arm->base_pose.pos.y, arm->base_pose.pos.z);
                    } else if (ji == got - 1) {
                        /* world origin */
                        snprintf(lines[nlines++], sizeof(lines[0]), "World Origin");
                        snprintf(lines[nlines++], sizeof(lines[0]), "pos=(0.00, 0.00, 0.00)");
                    } else {
                        int si = ji - 1;
                        armSegment *seg = &arm->segments[si];
                        const char *ctype = (seg->control_type == CONTROL_SLIDER) ? "SLIDER" : "BUTTON";
                        const char *jtype;
                        switch (seg->joint_type) { case JOINT_REVOLUTE: jtype = "REVOLUTE"; break; case JOINT_PRISMATIC: jtype = "PRISMATIC"; break; default: jtype = "FIXED"; break; }
                        const char *status_s = (seg->status == SEGMENT_OK) ? "OK" : (seg->status == SEGMENT_DISABLED) ? "DISABLED" : "ERROR";
                        const char *rel = seg->is_relative ? "REL" : "ABS";

                        snprintf(lines[nlines++], sizeof(lines[0]), "Seg %d id=%d name=%s len=%.2f", si+1, seg->id, seg->name, seg->length);
                        snprintf(lines[nlines++], sizeof(lines[0]), "orient: yaw=%.1f pitch=%.1f roll=%.1f", seg->orient.yaw, seg->orient.pitch, seg->orient.roll);
                        snprintf(lines[nlines++], sizeof(lines[0]), "min=(%.1f,%.1f,%.1f) max=(%.1f,%.1f,%.1f)", seg->min_orient.yaw, seg->min_orient.pitch, seg->min_orient.roll, seg->max_orient.yaw, seg->max_orient.pitch, seg->max_orient.roll);
                        snprintf(lines[nlines++], sizeof(lines[0]), "ctrl=%s joint=%s rel=%s status=%s", ctype, jtype, rel, status_s);
                    }

                    /* Measure lines to determine background rect */
                    int maxw = 0;
                    int total_h = 0;
                    SDL_Surface *surf_arr[MAX_LINES];
                    for (int li = 0; li < nlines; ++li) {
                        surf_arr[li] = TTF_RenderText_Solid(font, lines[li], strlen(lines[li]), white);
                        if (surf_arr[li]) {
                            if ((int)surf_arr[li]->w > maxw) maxw = surf_arr[li]->w;
                            total_h += surf_arr[li]->h;
                        }
                    }
                    if (nlines > 0) total_h += (nlines - 1) * 2; /* small spacing */

                    float pad = 6.0f;
                    float bx = joints[ji].x + 6.0f;
                    float by = joints[ji].y - (float)total_h / 2.0f - pad;
                    float bw = (float)maxw + pad * 2.0f;
                    float bh = (float)total_h + pad * 2.0f;

                    /* Draw semi-transparent background */
                    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);
                    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 180);
                    SDL_FRect bg = { bx, by, bw, bh };
                    SDL_RenderFillRect(renderer, &bg);

                    /* Render each line */
                    float ly = by + pad;
                    for (int li = 0; li < nlines; ++li) {
                        if (!surf_arr[li]) continue;
                        SDL_Texture *tex = SDL_CreateTextureFromSurface(renderer, surf_arr[li]);
                        if (tex) {
                            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);
                            SDL_FRect dst = { bx + pad, ly, (float)surf_arr[li]->w, (float)surf_arr[li]->h };
                            SDL_RenderTexture(renderer, tex, NULL, &dst);
                            SDL_DestroyTexture(tex);
                        }
                        ly += (float)surf_arr[li]->h + 2.0f;
                        SDL_DestroySurface(surf_arr[li]);
                    }
                }
                free(joints);
            }
        }

        SDL_RenderPresent(renderer);

        /* Draw control window UI if available */
        if (ctrl_renderer) {
            SDL_SetRenderDrawColor(ctrl_renderer, 60, 60, 60, 255);
            SDL_RenderClear(ctrl_renderer);

            SDL_FRect r1 = {10.0f, 10.0f, 80.0f, 50.0f};
            if (selected == 0) SDL_SetRenderDrawColor(ctrl_renderer, 200, 200, 255, 255);
            else SDL_SetRenderDrawColor(ctrl_renderer, 180, 180, 180, 255);
            SDL_RenderFillRect(ctrl_renderer, &r1);

            SDL_FRect r2 = {105.0f, 10.0f, 80.0f, 50.0f};
            if (selected == 1) SDL_SetRenderDrawColor(ctrl_renderer, 200, 200, 255, 255);
            else SDL_SetRenderDrawColor(ctrl_renderer, 180, 180, 180, 255);
            SDL_RenderFillRect(ctrl_renderer, &r2);

            SDL_FRect r3 = {200.0f, 10.0f, 80.0f, 50.0f};
            if (selected == 2) SDL_SetRenderDrawColor(ctrl_renderer, 200, 200, 255, 255);
            else SDL_SetRenderDrawColor(ctrl_renderer, 180, 180, 180, 255);
            SDL_RenderFillRect(ctrl_renderer, &r3);

            SDL_FRect y1 = {10.0f, 80.0f, 140.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 200,100,100,255); SDL_RenderFillRect(ctrl_renderer, &y1);
            SDL_FRect y2 = {160.0f, 80.0f, 120.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 100,200,100,255); SDL_RenderFillRect(ctrl_renderer, &y2);

            SDL_FRect p1 = {10.0f, 150.0f, 140.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 200,100,200,255); SDL_RenderFillRect(ctrl_renderer, &p1);
            SDL_FRect p2 = {160.0f, 150.0f, 120.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 100,100,200,255); SDL_RenderFillRect(ctrl_renderer, &p2);

            SDL_FRect ro1 = {10.0f, 220.0f, 140.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 200,180,100,255); SDL_RenderFillRect(ctrl_renderer, &ro1);
            SDL_FRect ro2 = {160.0f, 220.0f, 120.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 100,180,200,255); SDL_RenderFillRect(ctrl_renderer, &ro2);

            SDL_FRect c1 = {10.0f, 290.0f, 140.0f, 50.0f};
            if (mouse_controls_enabled) SDL_SetRenderDrawColor(ctrl_renderer, 100,200,100,255); /* enabled - green */
            else SDL_SetRenderDrawColor(ctrl_renderer, 120,120,120,255); /* disabled - dim */
            SDL_RenderFillRect(ctrl_renderer, &c1);
            SDL_FRect c2 = {160.0f, 290.0f, 120.0f, 50.0f}; SDL_SetRenderDrawColor(ctrl_renderer, 150,80,80,255); SDL_RenderFillRect(ctrl_renderer, &c2);

            /* Labels toggle button (above segment info) */
            SDL_FRect lbl_btn = {10.0f, 330.0f, 150.0f, 24.0f};
            if (show_labels) SDL_SetRenderDrawColor(ctrl_renderer, 80,180,80,255);
            else SDL_SetRenderDrawColor(ctrl_renderer, 100,100,100,255);
            SDL_RenderFillRect(ctrl_renderer, &lbl_btn);

            /* Render simple text labels for buttons and segment info if TTF is available */
            if (ttf_available && font) {
                SDL_Color white = {255,255,255,255};
                SDL_Surface *s = NULL; SDL_Texture *t = NULL;

                /* Helper macro to render blended text with alpha on ctrl_renderer */
#define RENDER_CTRL_TEXT(text, dstrect) \
    do { \
        s = TTF_RenderText_Blended(font, text, strlen(text), white); \
        if (s) { \
            t = SDL_CreateTextureFromSurface(ctrl_renderer, s); \
            if (t) { SDL_SetTextureBlendMode(t, SDL_BLENDMODE_BLEND); SDL_FRect __tmp = dstrect; __tmp.w = (float)s->w; __tmp.h = (float)s->h; SDL_RenderTexture(ctrl_renderer, t, NULL, &__tmp); SDL_DestroyTexture(t); } \
            SDL_DestroySurface(s); \
        } \
    } while(0)

                /* Top row */
                SDL_FRect dst;
                dst.x = r1.x + (r1.w - (float)10)/2.0f; dst.y = r1.y + (r1.h - 10)/2.0f; dst.w = 10; dst.h = 10; /* placeholder size, texture will set actual size */
                RENDER_CTRL_TEXT("1", dst);
                dst.x = r2.x + (r2.w - (float)10)/2.0f; dst.y = r2.y + (r2.h - 10)/2.0f; RENDER_CTRL_TEXT("2", dst);
                dst.x = r3.x + (r3.w - (float)10)/2.0f; dst.y = r3.y + (r3.h - 10)/2.0f; RENDER_CTRL_TEXT("3", dst);

                /* Yaw/Pitch/Roll labels */
                dst.x = y1.x + 8.0f; dst.y = y1.y + (y1.h - 14.0f)/2.0f; dst.w = 0; dst.h = 0; RENDER_CTRL_TEXT("Yaw+", dst);
                dst.x = y2.x + 8.0f; dst.y = y2.y + (y2.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Yaw-", dst);
                dst.x = p1.x + 8.0f; dst.y = p1.y + (p1.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Pitch+", dst);
                dst.x = p2.x + 8.0f; dst.y = p2.y + (p2.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Pitch-", dst);
                dst.x = ro1.x + 8.0f; dst.y = ro1.y + (ro1.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Roll+", dst);
                dst.x = ro2.x + 8.0f; dst.y = ro2.y + (ro2.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Roll-", dst);

                /* Toggle / Quit labels */
                dst.x = c1.x + 6.0f; dst.y = c1.y + (c1.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Mouse:", dst);
                dst.x = c1.x + 60.0f; dst.y = c1.y + (c1.h - 14.0f)/2.0f; RENDER_CTRL_TEXT(mouse_controls_enabled ? "ON" : "OFF", dst);
                dst.x = c2.x + (c2.w - 30.0f)/2.0f; dst.y = c2.y + (c2.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Quit", dst);

                /* Labels toggle text */
                dst.x = lbl_btn.x + 4.0f; dst.y = lbl_btn.y + (lbl_btn.h - 14.0f)/2.0f; RENDER_CTRL_TEXT("Labels:", dst);
                dst.x = lbl_btn.x + 70.0f; dst.y = lbl_btn.y + (lbl_btn.h - 14.0f)/2.0f; RENDER_CTRL_TEXT(show_labels ? "ON" : "OFF", dst);

                /* Segment info lines below the buttons (detailed) */
                char buf[512];
                for (int i = 0; i < arm->num_segments; ++i) {
                    armSegment *seg = &arm->segments[i];
                    const char *ctype = (seg->control_type == CONTROL_SLIDER) ? "SLIDER" : "BUTTON";
                    const char *jtype;
                    switch (seg->joint_type) { case JOINT_REVOLUTE: jtype = "REVOLUTE"; break; case JOINT_PRISMATIC: jtype = "PRISMATIC"; break; default: jtype = "FIXED"; break; }
                    const char *status_s = (seg->status == SEGMENT_OK) ? "OK" : (seg->status == SEGMENT_DISABLED) ? "DISABLED" : "ERROR";
                    const char *rel = seg->is_relative ? "REL" : "ABS";
                    snprintf(buf, sizeof(buf), "Seg %d id=%d name=%s len=%.2f yaw=%.1f pitch=%.1f roll=%.1f min=(%.1f,%.1f,%.1f) max=(%.1f,%.1f,%.1f) ctrl=%s joint=%s rel=%s status=%s",
                             i+1, seg->id, seg->name, seg->length,
                             seg->orient.yaw, seg->orient.pitch, seg->orient.roll,
                             seg->min_orient.yaw, seg->min_orient.pitch, seg->min_orient.roll,
                             seg->max_orient.yaw, seg->max_orient.pitch, seg->max_orient.roll,
                             ctype, jtype, rel, status_s);
                    dst.x = 10.0f; dst.y = 360.0f + i*22.0f; dst.w = 0; dst.h = 0; 
                    s = TTF_RenderText_Blended(font, buf, strlen(buf), white);
                    if (s) { t = SDL_CreateTextureFromSurface(ctrl_renderer, s); if (t) { SDL_SetTextureBlendMode(t, SDL_BLENDMODE_BLEND); SDL_RenderTexture(ctrl_renderer, t, NULL, &dst); SDL_DestroyTexture(t); } SDL_DestroySurface(s); }
                }
                /* Present once after all text overlays */
                SDL_RenderPresent(ctrl_renderer);
                /* undef helper */
#undef RENDER_CTRL_TEXT
            }
        }

        SDL_Delay(16);
    }

    destroy_robotic_arm(arm);
    if (font) TTF_CloseFont(font);
    if (ttf_available) TTF_Quit();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
