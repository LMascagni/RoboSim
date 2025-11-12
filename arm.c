#include "arm.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

//
// ────────────────────────────────
//   FUNZIONI DI BASE
// ────────────────────────────────
//

// Inizializza un singolo segmento
static void init_segment(armSegment* segment, int id, const char* name, float length, JointType joint_type) {
    if (!segment) return;

    segment->id = id;
    strncpy(segment->name, name, sizeof(segment->name));
    segment->length = length;
    segment->joint_type = joint_type;

    segment->orient = (orientation){0.0f, 0.0f, 0.0f};
    segment->min_orient = (orientation){-180.0f, -180.0f, -180.0f};
    segment->max_orient = (orientation){180.0f, 180.0f, 180.0f};
    segment->control_type = CONTROL_SLIDER;
    segment->is_relative = true;
    segment->status = SEGMENT_OK;
}

// Crea un nuovo braccio robotico con N segmenti
roboticArm* create_robotic_arm(int id, const char* name, int num_segments) {
    if (num_segments <= 0) return NULL;

    roboticArm* arm = (roboticArm*)malloc(sizeof(roboticArm));
    if (!arm) return NULL;

    arm->id = id;
    strncpy(arm->name, name, sizeof(arm->name));
    arm->num_segments = num_segments;
    arm->segments = (armSegment*)malloc(sizeof(armSegment) * num_segments);

    if (!arm->segments) {
        free(arm);
        return NULL;
    }

    // Inizializza i segmenti
    for (int i = 0; i < num_segments; i++) {
        char seg_name[32];
        snprintf(seg_name, sizeof(seg_name), "segment_%d", i);
        init_segment(&arm->segments[i], i, seg_name, 1.0f, JOINT_REVOLUTE);
    }

    arm->base_pose = (pose){
        .pos = {0.0f, 0.0f, 0.0f},
        .orient = {0.0f, 0.0f, 0.0f},
        .reference_frame = "base_link"
    };

    return arm;
}

// Libera la memoria associata a un braccio robotico
void destroy_robotic_arm(roboticArm* arm) {
    if (!arm) return;
    if (arm->segments) free(arm->segments);
    free(arm);
}

// Reset di un singolo segmento
void reset_segment(armSegment* segment) {
    if (!segment) return;
    segment->orient = (orientation){0.0f, 0.0f, 0.0f};
    segment->status = SEGMENT_OK;
}

//
// ────────────────────────────────
//   FUNZIONI DI CONTROLLO E STATO
// ────────────────────────────────
//

// Imposta l'orientamento di un segmento (verifica i limiti)
bool set_segment_orientation(armSegment* segment, orientation new_orient) {
    if (!segment || segment->status != SEGMENT_OK) return false;

    // Controllo limiti
    if (new_orient.roll < segment->min_orient.roll || new_orient.roll > segment->max_orient.roll)
        return false;
    if (new_orient.pitch < segment->min_orient.pitch || new_orient.pitch > segment->max_orient.pitch)
        return false;
    if (new_orient.yaw < segment->min_orient.yaw || new_orient.yaw > segment->max_orient.yaw)
        return false;

    segment->orient = new_orient;
    return true;
}

// Imposta la posa base del braccio
void set_base_pose(roboticArm* arm, pose new_pose) {
    if (!arm) return;
    arm->base_pose = new_pose;
}

// Abilita/disabilita un segmento
void set_segment_status(armSegment* segment, SegmentStatus status) {
    if (!segment) return;
    segment->status = status;
}

// Aggiorna lo stato del braccio (placeholder per logiche avanzate)
void update_arm_state(roboticArm* arm) {
    if (!arm) return;
    for (int i = 0; i < arm->num_segments; i++) {
        if (arm->segments[i].status == SEGMENT_ERROR) {
            printf("[WARN] Segment %d in errore!\n", arm->segments[i].id);
        }
    }
}

// Calcola la posa dell'end effector (semplificata)
pose compute_end_effector_pose(const roboticArm* arm) {
    pose end = arm->base_pose;

    for (int i = 0; i < arm->num_segments; i++) {
        const armSegment* s = &arm->segments[i];
        // Cinematica 2D semplificata
        end.pos.x += s->length * cosf(s->orient.yaw * M_PI / 180.0f);
        end.pos.y += s->length * sinf(s->orient.yaw * M_PI / 180.0f);
        end.orient.yaw += s->orient.yaw;
        end.orient.pitch += s->orient.pitch;
        end.orient.roll += s->orient.roll;
    }

    return end;
}

//
// ────────────────────────────────
//   GESTORE MULTIPLO DI BRACCI
// ────────────────────────────────
//

roboticArmManager* create_manager(void) {
    roboticArmManager* m = (roboticArmManager*)malloc(sizeof(roboticArmManager));
    if (!m) return NULL;
    m->arms = NULL;
    m->num_arms = 0;
    return m;
}

bool add_robotic_arm(roboticArmManager* manager, roboticArm* arm) {
    if (!manager || !arm) return false;
    manager->arms = (roboticArm**)realloc(manager->arms, sizeof(roboticArm*) * (manager->num_arms + 1));
    if (!manager->arms) return false;
    manager->arms[manager->num_arms++] = arm;
    return true;
}

bool remove_robotic_arm(roboticArmManager* manager, int id) {
    if (!manager || manager->num_arms == 0) return false;

    for (int i = 0; i < manager->num_arms; i++) {
        if (manager->arms[i]->id == id) {
            destroy_robotic_arm(manager->arms[i]);
            for (int j = i; j < manager->num_arms - 1; j++)
                manager->arms[j] = manager->arms[j + 1];
            manager->num_arms--;
            manager->arms = (roboticArm**)realloc(manager->arms, sizeof(roboticArm*) * manager->num_arms);
            return true;
        }
    }
    return false;
}

roboticArm* get_robotic_arm(roboticArmManager* manager, int id) {
    if (!manager) return NULL;
    for (int i = 0; i < manager->num_arms; i++) {
        if (manager->arms[i]->id == id)
            return manager->arms[i];
    }
    return NULL;
}

void destroy_manager(roboticArmManager* manager) {
    if (!manager) return;
    for (int i = 0; i < manager->num_arms; i++)
        destroy_robotic_arm(manager->arms[i]);
    free(manager->arms);
    free(manager);
}

//
// ────────────────────────────────
//   FUNZIONI INLINE DI UTILITÀ
// ────────────────────────────────
//

bool is_segment_active(const armSegment* s) {
    return s && s->status == SEGMENT_OK;
}

bool is_arm_operational(const roboticArm* arm) {
    if (!arm) return false;
    for (int i = 0; i < arm->num_segments; i++) {
        if (arm->segments[i].status != SEGMENT_OK)
            return false;
    }
    return true;
}
