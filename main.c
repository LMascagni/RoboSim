#include <SDL3/SDL.h>
#include <SDL3_ttf/SDL_ttf.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "arm.h"

#define WINDOW_WIDTH 1000
#define WINDOW_HEIGHT 600
#define ANGLE_STEP 5.0f

static inline float deg2rad(float deg) { return deg * (float)M_PI / 180.0f; }

void drawText(SDL_Renderer* renderer, TTF_Font* font, const char* text,
              int x, int y, SDL_Color color) {
    SDL_Surface* surface = TTF_RenderText_Solid(font, text, strlen(text), color);
    if (!surface) return;
    SDL_Texture* texture = SDL_CreateTextureFromSurface(renderer, surface);
    SDL_FRect dst = {x, y, surface->w, surface->h};
    SDL_RenderTexture(renderer, texture, NULL, &dst);
    SDL_DestroySurface(surface);
    SDL_DestroyTexture(texture);
}

void renderArm(SDL_Renderer* renderer, TTF_Font* font, const roboticArm* arm, int selectedSegment) {
    if (!arm) return;

    float x = WINDOW_WIDTH / 3.0f;
    float y = WINDOW_HEIGHT / 2.0f;
    float angle = arm->base_pose.orient.yaw;

    SDL_Color white = {255, 255, 255, 255};
    SDL_Color yellow = {255, 255, 0, 255};

    char text[128];

    for (int i = 0; i < arm->num_segments; i++) {
        const armSegment* seg = &arm->segments[i];

        // Colori per stato
        if (i == selectedSegment)
            SDL_SetRenderDrawColor(renderer, 255, 255, 0, 255);
        else if (seg->status == SEGMENT_OK)
            SDL_SetRenderDrawColor(renderer, 50, 200, 80, 255);
        else if (seg->status == SEGMENT_DISABLED)
            SDL_SetRenderDrawColor(renderer, 120, 120, 120, 255);
        else
            SDL_SetRenderDrawColor(renderer, 200, 60, 60, 255);

        float endX = x + cosf(deg2rad(angle + seg->orient.yaw)) * seg->length * 100.0f;
        float endY = y + sinf(deg2rad(angle + seg->orient.yaw)) * seg->length * 100.0f;

        SDL_RenderLine(renderer, (int)x, (int)y, (int)endX, (int)endY);

        SDL_FRect joint = {x - 4, y - 4, 8, 8};
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        SDL_RenderFillRect(renderer, &joint);

        snprintf(text, sizeof(text), "Seg%d | Len %.1f | Yaw %.1f°", seg->id, seg->length, seg->orient.yaw);
        drawText(renderer, font, text, (int)(endX + 10), (int)(endY - 10),
                 i == selectedSegment ? yellow : white);

        x = endX;
        y = endY;
        angle += seg->orient.yaw;
    }

    SDL_FRect endJoint = {x - 4, y - 4, 8, 8};
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    SDL_RenderFillRect(renderer, &endJoint);
}

void renderInfoPanel(SDL_Renderer* renderer, TTF_Font* font, const armSegment* seg) {
    SDL_FRect panel = {700, 50, 270, 500};
    SDL_SetRenderDrawColor(renderer, 30, 30, 30, 220);
    SDL_RenderFillRect(renderer, &panel);

    SDL_Color white = {255, 255, 255, 255};
    SDL_Color title = {180, 200, 255, 255};
    char buf[128];
    float baseY = 80;

    drawText(renderer, font, "== Segment Info ==", 710, 60, title);

    snprintf(buf, sizeof(buf), "ID: %d", seg->id);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    snprintf(buf, sizeof(buf), "Length: %.2f", seg->length);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    snprintf(buf, sizeof(buf), "Yaw: %.2f", seg->orient.yaw);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    snprintf(buf, sizeof(buf), "Pitch: %.2f", seg->orient.pitch);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    snprintf(buf, sizeof(buf), "Roll: %.2f", seg->orient.roll);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    const char* statusStr =
        seg->status == SEGMENT_OK ? "OK" :
        seg->status == SEGMENT_DISABLED ? "DISABLED" : "ERROR";
    snprintf(buf, sizeof(buf), "Status: %s", statusStr);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    const char* ctrlStr =
        seg->control_type == CONTROL_SLIDER ? "SLIDER" : "BUTTON";
    snprintf(buf, sizeof(buf), "Control: %s", ctrlStr);
    drawText(renderer, font, buf, 710, baseY, white); baseY += 22;

    snprintf(buf, sizeof(buf), "Relative: %s", seg->is_relative ? "true" : "false");
    drawText(renderer, font, buf, 710, baseY, white);
}

int main(void) {
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        printf("Errore SDL_Init: %s\n", SDL_GetError());
        return 1;
    }

    if (TTF_Init() < 0) {
        printf("Errore TTF_Init: %s\n", SDL_GetError());
        return 1;
    }

    SDL_Window* window = SDL_CreateWindow("Robotic Arm Control (SDL3 + TTF)",
                                          WINDOW_WIDTH, WINDOW_HEIGHT, 0);
    SDL_Renderer* renderer = SDL_CreateRenderer(window, NULL);

    TTF_Font* font = TTF_OpenFont("font.ttf", 16);
    if (!font) {
        printf("Errore caricamento font: %s\n", SDL_GetError());
        return 1;
    }

    roboticArm* arm = create_robotic_arm(1, "Arm2D", 3);
    set_segment_orientation(&arm->segments[0], (orientation){0, 0, 20});
    set_segment_orientation(&arm->segments[1], (orientation){0, 0, -35});
    set_segment_orientation(&arm->segments[2], (orientation){0, 0, 15});

    int selectedSegment = 0;
    bool running = true;

    while (running) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_EVENT_QUIT)
                running = false;
            else if (e.type == SDL_EVENT_KEY_DOWN) {
                switch (e.key.key) {
                    case SDLK_ESCAPE: running = false; break;
                    case SDLK_UP:
                        selectedSegment = (selectedSegment - 1 + arm->num_segments) % arm->num_segments;
                        break;
                    case SDLK_DOWN:
                        selectedSegment = (selectedSegment + 1) % arm->num_segments;
                        break;
                    case SDLK_LEFT:
                        arm->segments[selectedSegment].orient.yaw -= ANGLE_STEP;
                        break;
                    case SDLK_RIGHT:
                        arm->segments[selectedSegment].orient.yaw += ANGLE_STEP;
                        break;
                    case SDLK_SPACE:
                        if (arm->segments[selectedSegment].status == SEGMENT_OK)
                            arm->segments[selectedSegment].status = SEGMENT_DISABLED;
                        else if (arm->segments[selectedSegment].status == SEGMENT_DISABLED)
                            arm->segments[selectedSegment].status = SEGMENT_OK;
                        break;
                }
            }
        }

        SDL_SetRenderDrawColor(renderer, 15, 15, 15, 255);
        SDL_RenderClear(renderer);

        renderArm(renderer, font, arm, selectedSegment);
        renderInfoPanel(renderer, font, &arm->segments[selectedSegment]);

        SDL_RenderPresent(renderer);
        SDL_Delay(16);
    }

    destroy_robotic_arm(arm);
    TTF_CloseFont(font);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    TTF_Quit();
    SDL_Quit();
    return 0;
}
