#ifndef ARM_H
#define ARM_H

#include <stdbool.h>

// ───────────────────────────────
// ENUMERAZIONI
// ───────────────────────────────
typedef enum {
    CONTROL_SLIDER,
    CONTROL_BUTTON
} ControlType;

typedef enum {
    JOINT_REVOLUTE,
    JOINT_PRISMATIC,
    JOINT_FIXED
} JointType;

typedef enum {
    SEGMENT_OK,
    SEGMENT_DISABLED,
    SEGMENT_ERROR
} SegmentStatus;

// ───────────────────────────────
// STRUTTURE DATI
// ───────────────────────────────
typedef struct {
    float x, y, z;
} position;

typedef struct {
    float roll, pitch, yaw;
} orientation;

typedef struct {
    position pos;
    orientation orient;
    char reference_frame[32]; // frame di riferimento
} pose;

typedef struct {
    int id;
    char name[32];
    float length;
    orientation orient;
    orientation min_orient;
    orientation max_orient;
    ControlType control_type;
    JointType joint_type;
    bool is_relative;
    SegmentStatus status;
} armSegment;

typedef struct {
    int id;
    char name[32];
    pose base_pose;
    armSegment* segments;
    int num_segments;
} roboticArm;

// ───────────────────────────────
// MANAGER DI PIÙ BRACCI
// ───────────────────────────────
typedef struct {
    roboticArm** arms;
    int num_arms;
} roboticArmManager;

// ───────────────────────────────
// DICHIARAZIONE FUNZIONI PUBBLICHE
// ───────────────────────────────

// Base
roboticArm* create_robotic_arm(int id, const char* name, int num_segments);
void destroy_robotic_arm(roboticArm* arm);
void reset_segment(armSegment* segment);

// Controllo
bool set_segment_orientation(armSegment* segment, orientation new_orient);
void set_segment_status(armSegment* segment, SegmentStatus status);
pose compute_end_effector_pose(const roboticArm* arm);
bool is_segment_active(const armSegment* s);
bool is_arm_operational(const roboticArm* arm);
void update_arm_state(roboticArm* arm);
void set_base_pose(roboticArm* arm, pose new_pose);

// Manager
roboticArmManager* create_manager(void);
bool add_robotic_arm(roboticArmManager* manager, roboticArm* arm);
bool remove_robotic_arm(roboticArmManager* manager, int id);
roboticArm* get_robotic_arm(roboticArmManager* manager, int id);
void destroy_manager(roboticArmManager* manager);

#endif // ARM_H
