/*
 * bevy_physx5 bridge: a small C ABI over the NVIDIA PhysX SDK.
 *
 * Design rules (see docs/architecture.md and docs/adr/0001-own-physx-bindings.md):
 *  - Only POD structs, fixed-width integers and opaque pointers cross this boundary.
 *  - Enumerations are plain uint32_t values with #define-style constants, so the
 *    Rust side never has to trust an out-of-range C enum.
 *  - No C++ exception and no Rust callback crosses this boundary. Every PhysX
 *    callback interface is implemented in C++ and buffers its data for Rust to drain.
 *  - Functions that can fail return a BpxStatus; out-parameters are written only on
 *    BPX_OK.
 *  - Thread safety: a BpxScene and the objects inside it must not be mutated
 *    concurrently with any other access to the same scene. Concurrent read-only
 *    access is allowed. BpxPhysics functions are thread-safe.
 *
 * SPDX-License-Identifier: MIT OR Apache-2.0
 */
#ifndef BPX_BRIDGE_H
#define BPX_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Incremented on every incompatible change of this header. */
#define BPX_BRIDGE_ABI_VERSION 27u

/* ------------------------------------------------------------------------- */
/* Basic types                                                               */
/* ------------------------------------------------------------------------- */

typedef struct BpxVec3 {
    float x;
    float y;
    float z;
} BpxVec3;

/* Unit quaternion, (x, y, z) imaginary part, w real part. */
typedef struct BpxQuat {
    float x;
    float y;
    float z;
    float w;
} BpxQuat;

/* Rigid transform without scale. */
typedef struct BpxTransform {
    BpxQuat rotation;
    BpxVec3 translation;
} BpxTransform;

typedef uint32_t BpxStatus;
#define BPX_OK 0u
/* An argument was null, out of range or not finite. */
#define BPX_ERR_INVALID_ARGUMENT 1u
/* PhysX refused to create the object; details are in the error queue. */
#define BPX_ERR_CREATION_FAILED 2u
/* A shared object already exists with incompatible settings. */
#define BPX_ERR_INCOMPATIBLE 3u
/* simulate() or fetchResults() failed; details are in the error queue. */
#define BPX_ERR_SIMULATION 4u
/* GPU dynamics were required and could not be enabled. */
#define BPX_ERR_GPU_UNAVAILABLE 5u
/* A Direct GPU API transfer failed. */
#define BPX_ERR_GPU_TRANSFER 6u
/* The operation is unavailable in a Direct GPU API scene. */
#define BPX_ERR_DIRECT_GPU_UNSUPPORTED 7u
/* The linked SDK was built without OmniPVD. */
#define BPX_ERR_OMNI_PVD_UNAVAILABLE 8u
/* Capture was requested after the shared SDK was initialized. */
#define BPX_ERR_OMNI_PVD_BUSY 9u
/* The capture file could not be created or written. */
#define BPX_ERR_OMNI_PVD_IO 10u

/* ------------------------------------------------------------------------- */
/* Versions                                                                  */
/* ------------------------------------------------------------------------- */

/* BPX_BRIDGE_ABI_VERSION of the compiled bridge. */
uint32_t bpx_bridge_abi_version(void);

/* PX_PHYSICS_VERSION of the linked SDK: (major << 24) | (minor << 16) | (bugfix << 8). */
uint32_t bpx_physx_version(void);

/* ------------------------------------------------------------------------- */
/* Physics (process-wide foundation + PxPhysics)                             */
/* ------------------------------------------------------------------------- */

/*
 * PhysX allows a single foundation per process, so BpxPhysics is a reference-counted
 * process-wide object. Every bpx_physics_acquire() that returns BPX_OK must be
 * matched by exactly one bpx_physics_release().
 */
typedef struct BpxPhysics BpxPhysics;

typedef struct BpxPhysicsDesc {
    /* PxTolerancesScale::length: typical object size in simulation units. > 0. */
    float length_scale;
    /* PxTolerancesScale::speed: typical object speed in units per second. > 0. */
    float speed_scale;
} BpxPhysicsDesc;

/*
 * Returns the shared physics object, creating it on first use. Fails with
 * BPX_ERR_INCOMPATIBLE if it already exists with different tolerances.
 */
BpxStatus bpx_physics_acquire(const BpxPhysicsDesc* desc, BpxPhysics** out_physics);

/*
 * Requests a process-wide .ovd capture on the first acquire. capture_path is a
 * NUL-terminated native path (bytes on Linux, UTF-16 on Windows). The file must
 * be new. On BPX_OK, out_capture_status reports whether recording started;
 * a capture failure does not prevent ordinary physics initialization.
 */
BpxStatus bpx_physics_acquire_with_omni_pvd(const BpxPhysicsDesc* desc, const void* capture_path,
                                          BpxPhysics** out_physics, BpxStatus* out_capture_status);

/* Reports whether this process-wide instance is currently recording. */
bool bpx_physics_omni_pvd_active(const BpxPhysics* physics);

/* Drops one reference. The last release destroys PhysX; all scenes, actors,
 * shapes and materials must have been released before that. */
void bpx_physics_release(BpxPhysics* physics);

/* Counts of SDK-level objects that are still alive, for leak checks. */
typedef struct BpxObjectCounts {
    uint32_t scenes;
    uint32_t shapes;
    uint32_t materials;
    uint32_t convex_meshes;
    uint32_t triangle_meshes;
    uint32_t height_fields;
    uint32_t constraints;
    uint32_t articulations;
    /* Mimic joints of all articulations. */
    uint32_t mimic_joints;
    uint32_t aggregates;
    /* Cloths, their pins and their materials. */
    uint32_t cloths;
    uint32_t cloth_pins;
    uint32_t cloth_materials;
    /* Particle systems and their materials. */
    uint32_t particle_systems;
    uint32_t particle_materials;
    /* Soft bodies (each owns its tetrahedron meshes), their pins and materials. */
    uint32_t soft_bodies;
    uint32_t soft_body_pins;
    uint32_t soft_body_materials;
} BpxObjectCounts;

void bpx_physics_object_counts(const BpxPhysics* physics, BpxObjectCounts* out_counts);

/* ------------------------------------------------------------------------- */
/* Error reports                                                             */
/* ------------------------------------------------------------------------- */

/* PxErrorCode values (bit flags in PhysX; a report carries exactly one). */
#define BPX_ERROR_DEBUG_INFO 1u
#define BPX_ERROR_DEBUG_WARNING 2u
#define BPX_ERROR_INVALID_PARAMETER 4u
#define BPX_ERROR_INVALID_OPERATION 8u
#define BPX_ERROR_OUT_OF_MEMORY 16u
#define BPX_ERROR_INTERNAL_ERROR 32u
#define BPX_ERROR_ABORT 64u
#define BPX_ERROR_PERF_WARNING 128u

#define BPX_ERROR_MESSAGE_CAPACITY 512u
#define BPX_ERROR_FILE_CAPACITY 192u

typedef struct BpxErrorReport {
    uint32_t code;
    uint32_t line;
    /* Number of reports dropped before this one because the queue was full. */
    uint32_t dropped_before;
    /* NUL-terminated, truncated to capacity. */
    char message[BPX_ERROR_MESSAGE_CAPACITY];
    char file[BPX_ERROR_FILE_CAPACITY];
} BpxErrorReport;

/*
 * PhysX reports errors from any thread; the bridge queues them (bounded). Pops the
 * oldest report into out_report and returns true, or returns false if the queue is
 * empty.
 */
bool bpx_physics_pop_error(BpxPhysics* physics, BpxErrorReport* out_report);

/* ------------------------------------------------------------------------- */
/* Materials                                                                 */
/* ------------------------------------------------------------------------- */

typedef struct BpxMaterial BpxMaterial;

/* How the values of two touching materials are combined. */
#define BPX_COMBINE_AVERAGE 0u
#define BPX_COMBINE_MIN 1u
#define BPX_COMBINE_MULTIPLY 2u
#define BPX_COMBINE_MAX 3u

typedef struct BpxMaterialDesc {
    float static_friction;        /* >= 0 */
    float dynamic_friction;       /* >= 0 */
    float restitution;            /* [0, 1] */
    uint32_t friction_combine;    /* BPX_COMBINE_* */
    uint32_t restitution_combine; /* BPX_COMBINE_* */
} BpxMaterialDesc;

BpxStatus bpx_material_create(BpxPhysics* physics, const BpxMaterialDesc* desc,
                              BpxMaterial** out_material);

/* Drops the caller's reference. Shapes using the material keep it alive. */
void bpx_material_release(BpxMaterial* material);

/* ------------------------------------------------------------------------- */
/* Scenes                                                                    */
/* ------------------------------------------------------------------------- */

typedef struct BpxScene BpxScene;

#define BPX_SOLVER_PGS 0u
#define BPX_SOLVER_TGS 1u

#define BPX_BROAD_PHASE_PABP 0u
#define BPX_BROAD_PHASE_ABP 1u
#define BPX_BROAD_PHASE_SAP 2u

#define BPX_SCENE_FLAG_ENHANCED_DETERMINISM (1u << 0)
#define BPX_SCENE_FLAG_DIRECT_GPU (1u << 1)
/* Use the classic contact generation instead of persistent contact manifolds. */
#define BPX_SCENE_FLAG_DISABLE_PCM (1u << 2)

#define BPX_GPU_OFF 0u
#define BPX_GPU_AUTO 1u
#define BPX_GPU_REQUIRED 2u

typedef struct BpxSceneDesc {
    BpxVec3 gravity;
    /* Worker threads of the scene's CPU dispatcher. 0 runs all simulation tasks on
     * the thread that calls bpx_scene_step(). */
    uint32_t worker_threads;
    uint32_t solver;      /* BPX_SOLVER_* */
    uint32_t broad_phase; /* BPX_BROAD_PHASE_* */
    uint32_t flags;       /* BPX_SCENE_FLAG_* */
    /* Size of the simulation scratch block in 16 KiB units; 0 disables it. */
    uint32_t scratch_blocks;
    uint32_t gpu_mode;    /* BPX_GPU_* */
    /* Relative normal speed below which contacts do not bounce; <= 0 keeps the
     * PhysX default (0.2 times the speed scale). */
    float bounce_threshold_velocity;
} BpxSceneDesc;

/* Active-actor reporting, sleep notifications, and swept CCD are enabled for standard
 * scenes. Direct GPU scenes use bpx_scene_read_direct_gpu and disable sleeping and
 * swept CCD. */
BpxStatus bpx_scene_create(BpxPhysics* physics, const BpxSceneDesc* desc, BpxScene** out_scene);
/* True only if PhysX enabled GPU dynamics and the GPU broad phase. */
bool bpx_scene_uses_gpu(const BpxScene* scene);
bool bpx_scene_uses_direct_gpu(const BpxScene* scene);

/* Releases the scene. All actors created in it must have been released first. */
void bpx_scene_release(BpxScene* scene);

/* Runs simulate(dt) followed by a blocking fetchResults(). dt must be finite and > 0. */
BpxStatus bpx_scene_step(BpxScene* scene, float dt);

/* Number of rigid actors (static and dynamic) in the scene. */
uint32_t bpx_scene_rigid_actor_count(const BpxScene* scene);

void bpx_scene_set_gravity(BpxScene* scene, BpxVec3 gravity);
BpxVec3 bpx_scene_get_gravity(const BpxScene* scene);

/* Character controller, upright along `up`. The center and displacement are in world
 * space. The proxy actor is managed by the scene and excluded from rigid-body readback.
 * PhysX controllers do not collide with convex-core geometry, so every cylinder and
 * cone scene-query shape gets a hidden query-only convex companion (32-sided) that
 * only controllers see. Companions add to the shape count, not to the convex mesh count. */
typedef struct BpxController BpxController;

#define BPX_CONTROLLER_CAPSULE 0u
#define BPX_CONTROLLER_BOX 1u

typedef struct BpxControllerDesc {
    BpxVec3 center;
    /* Unit length. */
    BpxVec3 up;
    /* BPX_CONTROLLER_*. */
    uint32_t shape;
    /* Capsule: [radius, cylinder height, unused]. Box: half extents [side, height
     * (along up), forward]; side and forward are world X and Z when up is +Y. */
    float size[3];
    float step_offset;
    float contact_offset;
    float slope_cosine;
    uint32_t memberships;
    uint32_t filters;
    /* Reported as the collider and body of this controller in other controllers' hits. */
    uint64_t user_data;
} BpxControllerDesc;

#define BPX_CONTROLLER_HIT_SIDE 1u
#define BPX_CONTROLLER_HIT_ABOVE 2u
#define BPX_CONTROLLER_HIT_BELOW 4u

#define BPX_NO_GROUND 0xFFFFFFFFu

typedef struct BpxControllerMove {
    BpxVec3 center;
    uint32_t collisions;
    /* Hits of this move, readable with bpx_controller_hits. */
    uint32_t hit_count;
    /* Index of the hit the controller stands on, or BPX_NO_GROUND. */
    uint32_t ground;
} BpxControllerMove;

/* The hit is another controller; collider and body are its user data. */
#define BPX_CONTROLLER_HIT_CONTROLLER 1u

/* A shape or controller touched during a move, once per shape or controller, in the
 * order PhysX reported them. Filled by PhysX's hit report and read after the move. */
typedef struct BpxControllerHit {
    uint64_t collider;
    uint64_t body;
    BpxVec3 point;
    BpxVec3 normal;
    /* The direction of the motion that hit. */
    BpxVec3 direction;
    /* BPX_NO_FACE unless a triangle mesh (original order) or height field. */
    uint32_t face_index;
    uint32_t flags;
} BpxControllerHit;

BpxStatus bpx_controller_create(BpxScene* scene, const BpxControllerDesc* desc, BpxController** out_controller);
void bpx_controller_release(BpxController* controller);
void bpx_controller_set_layers(BpxController* controller, uint32_t memberships, uint32_t filters);
BpxStatus bpx_controller_set_center(BpxController* controller, BpxVec3 center);
/* Moves are skipped when shorter than min_distance (>= 0). */
BpxStatus bpx_controller_move(BpxController* controller, BpxVec3 displacement, float min_distance, float dt,
                              BpxControllerMove* out_move);
/* Copies up to `capacity` hits of the last move; returns their total number. */
uint32_t bpx_controller_hits(const BpxController* controller, BpxControllerHit* out, uint32_t capacity);

typedef struct BpxActiveActor {
    uint64_t user_data;
    BpxTransform pose;
    BpxVec3 linear_velocity;
    BpxVec3 angular_velocity;
} BpxActiveActor;

/*
 * Copies the actors that moved during the last step (at most `capacity` entries)
 * into `out`, and returns the total number of active actors. If the return value is
 * greater than `capacity`, call again with a larger buffer. Valid until the next step.
 * Direct GPU scenes use bpx_scene_read_direct_gpu instead.
 */
uint32_t bpx_scene_active_actors(BpxScene* scene, BpxActiveActor* out, uint32_t capacity);

/* Direct GPU readback after a successful step, before adding any more actors. If the
 * buffer is too small or null, only the required count is returned. Otherwise all
 * rigid dynamic states are copied, including kinematics. */
BpxStatus bpx_scene_read_direct_gpu(BpxScene* scene, BpxActiveActor* out, uint32_t capacity,
                                    uint32_t* out_count);

typedef struct BpxSleepEvent {
    uint64_t user_data;
    uint32_t asleep; /* 1: fell asleep, 0: woke up */
} BpxSleepEvent;

/*
 * Copies the sleep state changes of the last step, in the order PhysX reported them,
 * with the same buffer contract as bpx_scene_active_actors. Changes requested through
 * bpx_actor_wake_up / bpx_actor_put_to_sleep are reported by the following step.
 */
uint32_t bpx_scene_sleep_events(BpxScene* scene, BpxSleepEvent* out, uint32_t capacity);

#define BPX_CONTACT_STARTED (1u << 0)
#define BPX_CONTACT_PERSISTED (1u << 1)
#define BPX_CONTACT_ENDED (1u << 2)

/*
 * A change in the contact between two shapes during the last step, reported for pairs
 * where a shape has BPX_FILTER_EVENTS or BPX_FILTER_CONTACT_POINTS. `collider*` are the
 * shapes' user data and `body*` their actors' user data, valid even if a shape was
 * removed since the previous step. A pair can start and end in the same step.
 */
typedef struct BpxContactEvent {
    uint64_t collider0;
    uint64_t collider1;
    uint64_t body0;
    uint64_t body1;
    uint32_t events; /* BPX_CONTACT_* */
    /* Range of this pair's points in bpx_scene_contact_points (BPX_FILTER_CONTACT_POINTS). */
    uint32_t point_start;
    uint32_t point_count;
} BpxContactEvent;

typedef struct BpxContactPoint {
    BpxVec3 position;
    /* Negative when the shapes penetrate. */
    float separation;
    /* Points from shape 1 towards shape 0. */
    BpxVec3 normal;
    /* Impulse the solver applied along the normal in the last step. */
    float impulse;
} BpxContactPoint;

/* A shape entered (`entered` 1) or left (0) a trigger shape during the last step. */
typedef struct BpxTriggerEvent {
    uint64_t trigger;
    uint64_t trigger_body;
    uint64_t other;
    uint64_t other_body;
    uint32_t entered;
} BpxTriggerEvent;

/* Each copies the events of the last step with the same buffer contract as
 * bpx_scene_active_actors. Collider events are unavailable with Direct GPU. */
uint32_t bpx_scene_contact_events(BpxScene* scene, BpxContactEvent* out, uint32_t capacity);
uint32_t bpx_scene_contact_points(BpxScene* scene, BpxContactPoint* out, uint32_t capacity);
uint32_t bpx_scene_trigger_events(BpxScene* scene, BpxTriggerEvent* out, uint32_t capacity);
/* User data of joints that broke in the last step; same buffer contract. */
uint32_t bpx_scene_joint_breaks(BpxScene* scene, uint64_t* out, uint32_t capacity);

/* What the debug visualization draws. */
#define BPX_DEBUG_COLLISION_SHAPES (1u << 0)
#define BPX_DEBUG_COLLISION_AABBS (1u << 1)
#define BPX_DEBUG_ACTOR_AXES (1u << 2)
#define BPX_DEBUG_MASS_AXES (1u << 3)
#define BPX_DEBUG_LINEAR_VELOCITY (1u << 4)
#define BPX_DEBUG_ANGULAR_VELOCITY (1u << 5)
#define BPX_DEBUG_CONTACT_POINTS (1u << 6)
#define BPX_DEBUG_CONTACT_NORMALS (1u << 7)

/*
 * Enables debug visualization from the next step on. `scale` (finite, >= 0) sizes
 * axes, normals and velocities; 0 turns visualization off, which costs nothing.
 * Shapes are drawn only if they were created with BPX_SHAPE_FLAG_VISUALIZATION.
 */
BpxStatus bpx_scene_set_debug_visualization(BpxScene* scene, float scale, uint32_t flags);

/* Colors are 0xAARRGGBB. */
typedef struct BpxDebugLine {
    BpxVec3 start;
    uint32_t start_color;
    BpxVec3 end;
    uint32_t end_color;
} BpxDebugLine;

/*
 * Returns the number of debug lines of the last step, with triangles counted as three
 * edges each, and copies them all if `capacity` is large enough (otherwise nothing).
 * Valid until the next step.
 */
uint32_t bpx_scene_debug_lines(BpxScene* scene, BpxDebugLine* out, uint32_t capacity);

/* ------------------------------------------------------------------------- */
/* Rigid actors and shapes                                                   */
/* ------------------------------------------------------------------------- */

typedef struct BpxActor BpxActor;
typedef struct BpxShape BpxShape;
/* A PxConvexMesh, PxTriangleMesh or PxHeightField. */
typedef struct BpxMesh BpxMesh;

#define BPX_BODY_STATIC 0u
#define BPX_BODY_DYNAMIC 1u
#define BPX_BODY_KINEMATIC 2u

typedef struct BpxActorDesc {
    uint32_t body_type; /* BPX_BODY_* */
    BpxTransform pose;
    /* Opaque value returned in events and queries (the ECS entity). */
    uint64_t user_data;
    /* Initial velocities for BPX_BODY_DYNAMIC, applied before insertion. */
    BpxVec3 linear_velocity;
    BpxVec3 angular_velocity;
} BpxActorDesc;

/* Four-wheel Vehicle2 direct drive, using an existing dynamic rigid actor.
 * The chassis axes are +Z forward, +X right and +Y up. */
#define BPX_VEHICLE_WHEEL_COUNT 4u
#define BPX_VEHICLE_WHEEL_DRIVEN 1u
#define BPX_VEHICLE_WHEEL_STEERED 2u

typedef struct BpxVehicleWheelDesc {
    BpxVec3 mount;
    float radius;
    float width;
    float mass;
    uint32_t flags;
} BpxVehicleWheelDesc;

typedef struct BpxVehicleDesc {
    BpxVehicleWheelDesc wheels[BPX_VEHICLE_WHEEL_COUNT];
    float suspension_travel;
    float spring_stiffness;
    float damping;
    float tire_friction;
    float drive_torque;
    float brake_torque;
    float steering_angle;
    uint32_t road_layers;
} BpxVehicleDesc;

typedef struct BpxVehicleInput {
    float throttle; /* -1 to 1 */
    float brakes;   /* 0 to 1 */
    float steering; /* -1 to 1 */
    BpxVec3 gravity;
} BpxVehicleInput;

typedef struct BpxVehicleWheelState {
    BpxTransform local_pose;
    float rotation_speed;
    float rotation_angle;
    float suspension_compression;
    uint32_t grounded;
} BpxVehicleWheelState;

typedef struct BpxVehicleState {
    BpxVehicleWheelState wheels[BPX_VEHICLE_WHEEL_COUNT];
} BpxVehicleState;

/* Updates the wheel state and adds suspension and tire forces for the next scene
 * step. Pass an all-zero state on the first call. The state is unchanged on error. */
BpxStatus bpx_actor_step_vehicle(BpxActor* actor, const BpxVehicleDesc* desc, const BpxVehicleInput* input,
                                 float dt, BpxVehicleState* state);

/* Creates the actor and inserts it into the scene. Bodies start without damping. */
BpxStatus bpx_actor_create(BpxScene* scene, const BpxActorDesc* desc, BpxActor** out_actor);

/* Removes the actor from its scene and releases it together with its shapes. */
void bpx_actor_release(BpxActor* actor);

/* In Direct GPU mode, the CPU copy of nonstatic poses is not updated. Use
 * bpx_scene_read_direct_gpu() for current simulated poses and velocities. */
BpxTransform bpx_actor_get_pose(const BpxActor* actor);
uint64_t bpx_actor_get_user_data(const BpxActor* actor);

/* Teleports the actor. For kinematic bodies use bpx_actor_set_kinematic_target.
 * Direct GPU dynamic uploads apply at the next step; newly added actors must
 * first complete a step before their creation pose can be changed. */
BpxStatus bpx_actor_set_global_pose(BpxActor* actor, BpxTransform pose, bool wake);

/* Kinematic bodies only: the body moves to `pose` during the next step. */
BpxStatus bpx_actor_set_kinematic_target(BpxActor* actor, BpxTransform pose);

/* Switches a dynamic body between BPX_BODY_DYNAMIC and BPX_BODY_KINEMATIC. Static
 * actors cannot change type; recreate them instead. */
BpxStatus bpx_actor_set_body_type(BpxActor* actor, uint32_t body_type);

/* Dynamic (non-kinematic) bodies only. With Direct GPU, set creation velocities in
 * BpxActorDesc and change them here after the actor's first step. */
BpxStatus bpx_actor_set_velocities(BpxActor* actor, BpxVec3 linear, BpxVec3 angular, bool wake);

/* Dynamic and kinematic bodies only. */
BpxStatus bpx_actor_get_velocities(const BpxActor* actor, BpxVec3* out_linear, BpxVec3* out_angular);

#define BPX_MASS_OVERRIDE_MASS (1u << 0)
#define BPX_MASS_OVERRIDE_CENTER (1u << 1)
#define BPX_MASS_OVERRIDE_INERTIA (1u << 2)

/* Values that replace the computed mass properties, selected by `flags`. */
typedef struct BpxMassOverride {
    uint32_t flags; /* BPX_MASS_OVERRIDE_* */
    /* > 0. The computed inertia is scaled by mass / computed mass. */
    float mass;
    /* Center of mass in the actor frame. Inertia is not shifted. */
    BpxVec3 center;
    /* Principal moments (> 0) along the actor's axes. */
    BpxVec3 inertia;
} BpxMassOverride;

/*
 * Recomputes mass, center of mass and inertia from the actor's simulation shapes,
 * then applies `mass_override` if not null. `shapes[i]` has density `densities[i]`
 * (> 0); shapes not listed use density 1. A body without simulation shapes gets mass 1
 * and unit inertia before the override. Dynamic and kinematic bodies only.
 */
BpxStatus bpx_actor_update_mass(BpxActor* actor, const BpxShape* const* shapes, const float* densities,
                                uint32_t count, const BpxMassOverride* mass_override);
BpxStatus bpx_actor_get_mass(const BpxActor* actor, float* out_mass);

/* The mass properties the actor simulates with, including overrides. */
typedef struct BpxMassProperties {
    float mass;
    /* Center of mass and principal inertia axes, in the actor frame. */
    BpxTransform center_frame;
    /* Principal moments of inertia along the axes of `center_frame`. */
    BpxVec3 inertia;
} BpxMassProperties;

/* Dynamic and kinematic bodies and articulation links only. */
BpxStatus bpx_actor_get_mass_properties(const BpxActor* actor, BpxMassProperties* out_properties);

/* Values equal to PxRigidDynamicLockFlag. */
#define BPX_LOCK_LINEAR_X (1u << 0)
#define BPX_LOCK_LINEAR_Y (1u << 1)
#define BPX_LOCK_LINEAR_Z (1u << 2)
#define BPX_LOCK_ANGULAR_X (1u << 3)
#define BPX_LOCK_ANGULAR_Y (1u << 4)
#define BPX_LOCK_ANGULAR_Z (1u << 5)

/* Swept continuous collision detection. Ignored for kinematic bodies. */
#define BPX_BODY_FLAG_CCD (1u << 0)
#define BPX_BODY_FLAG_DISABLE_GRAVITY (1u << 1)
/* Speculative contacts against fast motion; also works for kinematic bodies. */
#define BPX_BODY_FLAG_SPECULATIVE_CCD (1u << 2)

typedef struct BpxBodyProperties {
    float linear_damping;       /* >= 0 */
    float angular_damping;      /* >= 0 */
    float max_linear_velocity;  /* [0, 1e16] */
    float max_angular_velocity; /* [0, 1e16] */
    /* Mass-normalized kinetic energy below which the body may sleep; >= 0. */
    float sleep_threshold;
    uint32_t lock_flags; /* BPX_LOCK_* */
    uint32_t flags;      /* BPX_BODY_FLAG_* */
    uint32_t position_iterations; /* [1, 255] */
    uint32_t velocity_iterations; /* [0, 255] */
    /* Maximum speed at which the solver pushes overlapping bodies apart; > 0. */
    float max_depenetration_velocity;
    /* Maximum impulse of any contact on the body; >= 0. */
    float max_contact_impulse;
} BpxBodyProperties;

/* Applies damping and speed limits to dynamic and kinematic bodies and articulation
 * links. Sleep threshold, lock flags, actor flags, solver iterations and contact
 * limits apply only to standalone bodies. The applicable values are validated before
 * any are applied. */
BpxStatus bpx_actor_set_properties(BpxActor* actor, const BpxBodyProperties* properties);

#define BPX_FORCE_MODE_FORCE 0u
#define BPX_FORCE_MODE_IMPULSE 1u
#define BPX_FORCE_MODE_VELOCITY_CHANGE 2u
#define BPX_FORCE_MODE_ACCELERATION 3u

/* Adds a world-space force and torque at the center of mass, applied in the next step.
 * Dynamic (non-kinematic) bodies only. With `wake` false, a sleeping body ignores it. */
BpxStatus bpx_actor_add_force(BpxActor* actor, BpxVec3 force, BpxVec3 torque, uint32_t mode, bool wake);

/* Adds a world-space force at a world-space point, which also adds the torque about the
 * center of mass. Same requirements as bpx_actor_add_force. */
BpxStatus bpx_actor_add_force_at_point(BpxActor* actor, BpxVec3 force, BpxVec3 point, uint32_t mode, bool wake);

/* Dynamic (non-kinematic) bodies only. */
BpxStatus bpx_actor_wake_up(BpxActor* actor);
BpxStatus bpx_actor_put_to_sleep(BpxActor* actor);
BpxStatus bpx_actor_is_sleeping(const BpxActor* actor, bool* out_sleeping);

/*
 * Removes a standalone actor from `scene`, or adds it back. A removed actor keeps its
 * shapes, pose and velocities, but takes no part in the simulation, scene queries or
 * events, and touching pairs report their end in the next step. While removed, forces,
 * wake-up, sleep and kinematic targets are rejected. Articulation links and Direct GPU
 * scenes are rejected.
 */
BpxStatus bpx_scene_set_actor_enabled(BpxScene* scene, BpxActor* actor, bool enabled);

/* ------------------------------------------------------------------------- */
/* Aggregates                                                                */
/* ------------------------------------------------------------------------- */

/*
 * A group of actors that the broad phase treats as one bound. Without self-collision,
 * its actors never collide with each other, which is cheaper than filtering their
 * pairs. Its capacity grows as actors and shapes are added; growing moves the actors
 * to a new PhysX aggregate, so their touching pairs report an end and a new start.
 * An actor removed from the scene (bpx_scene_set_actor_enabled) leaves its aggregate.
 * Direct GPU scenes are rejected.
 */
typedef struct BpxAggregate BpxAggregate;

/* `capacity` is the expected number of actors, a hint. */
BpxStatus bpx_aggregate_create(BpxScene* scene, bool self_collision, uint32_t capacity, BpxAggregate** out);

/* Adds a rigid actor that is in the aggregate's scene and in no other aggregate. Adding
 * a member again does nothing. Articulation links are rejected. Adding an actor moves
 * it out of the scene and back, so its touching pairs report an end and a new start. */
BpxStatus bpx_aggregate_add_actor(BpxAggregate* aggregate, BpxActor* actor);

/* Removes a member, which stays in the scene. Removing a non-member does nothing. */
BpxStatus bpx_aggregate_remove_actor(BpxAggregate* aggregate, BpxActor* actor);

/* Releases the aggregate; its members stay in the scene. Release it before the scene. */
void bpx_aggregate_release(BpxAggregate* aggregate);

/* ------------------------------------------------------------------------- */
/* Joints                                                                    */
/* ------------------------------------------------------------------------- */

typedef struct BpxJoint BpxJoint;

typedef struct BpxFixedJointDesc {
    BpxTransform local_frame0;
    BpxTransform local_frame1;
    float break_force;
    float break_torque;
    uint64_t user_data;
    uint32_t flags; /* BPX_JOINT_FLAG_* */
} BpxFixedJointDesc;

/* The two bodies of the joint collide with each other. */
#define BPX_JOINT_FLAG_COLLISION 1u

/* Both actors must be distinct and in this scene, or removed from it with
 * bpx_scene_set_actor_enabled, with at least one rigid dynamic actor (which may be
 * kinematic). Frames are relative to the corresponding actor. The joint is simulated
 * while both actors are in the scene. */
BpxStatus bpx_fixed_joint_create(BpxScene* scene, BpxActor* actor0, BpxActor* actor1,
                                 const BpxFixedJointDesc* desc, BpxJoint** out_joint);

#define BPX_JOINT_FIXED 0u
#define BPX_JOINT_REVOLUTE 1u
#define BPX_JOINT_PRISMATIC 2u
#define BPX_JOINT_SPHERICAL 3u
#define BPX_JOINT_DISTANCE 4u
#define BPX_JOINT_D6 5u

/* A spring that makes a joint limit soft: past the limit, it pulls the joint back
 * instead of stopping it. Both zero is a hard limit; otherwise the stiffness is
 * positive and the damping non-negative. Limit restitution is not exposed: PhysX
 * bounces only limits that are already violated, so a joint that its limit stops
 * exactly never bounces. */
typedef struct BpxLimitSpring {
    float stiffness;
    float damping;
} BpxLimitSpring;

typedef struct BpxJointRange {
    float min;
    float max;
    BpxLimitSpring spring;
    bool enabled;
} BpxJointRange;

typedef struct BpxRevoluteJointOptions {
    BpxJointRange limit;
    float target_velocity;
    float torque_limit;
    bool drive_enabled;
    bool free_spin;
} BpxRevoluteJointOptions;

typedef struct BpxSphericalJointOptions {
    float y_angle;
    float z_angle;
    bool cone_enabled;
} BpxSphericalJointOptions;

typedef struct BpxDistanceJointOptions {
    float min_distance;
    float max_distance;
    float tolerance;
    float stiffness;
    float damping;
    bool min_enabled;
    bool max_enabled;
    bool spring_enabled;
} BpxDistanceJointOptions;

#define BPX_D6_LOCKED 0u
#define BPX_D6_LIMITED 1u
#define BPX_D6_FREE 2u
#define BPX_D6_AXIS_COUNT 6u

/* The two swing axes share one PhysX limit: when both are limited, their springs must
 * be equal. Articulation limits are always hard, with a zero spring. */
typedef struct BpxD6AxisMotion {
    uint32_t mode; /* BPX_D6_LOCKED, BPX_D6_LIMITED or BPX_D6_FREE */
    float min;
    float max;
    BpxLimitSpring spring;
} BpxD6AxisMotion;

typedef struct BpxD6Drive {
    float stiffness;
    float damping;
    float force_limit;
    bool enabled;
    bool acceleration;
} BpxD6Drive;

typedef struct BpxD6JointOptions {
    /* X, Y, Z, twist around X, swing around Y, swing around Z. */
    BpxD6AxisMotion motion[BPX_D6_AXIS_COUNT];
    BpxD6Drive drives[BPX_D6_AXIS_COUNT];
    BpxD6Drive slerp_drive;
    BpxTransform drive_pose;
    BpxVec3 drive_linear_velocity;
    BpxVec3 drive_angular_velocity;
} BpxD6JointOptions;

typedef union BpxJointOptions {
    BpxRevoluteJointOptions revolute;
    BpxJointRange prismatic;
    BpxSphericalJointOptions spherical;
    BpxDistanceJointOptions distance;
    BpxD6JointOptions d6;
} BpxJointOptions;

typedef struct BpxJointDesc {
    BpxFixedJointDesc base;
    uint32_t kind; /* BPX_JOINT_* */
    /* Initialize the option matching kind. Fixed joints ignore this field. */
    BpxJointOptions options;
} BpxJointDesc;

/* Actor and frame requirements are the same as for bpx_fixed_joint_create. */
BpxStatus bpx_joint_create(BpxScene* scene, BpxActor* actor0, BpxActor* actor1,
                           const BpxJointDesc* desc, BpxJoint** out_joint);

/* Release the joint before releasing either of its actors or the scene. */
void bpx_joint_release(BpxJoint* joint);

/* The force and torque the joint applied to its first actor in the last step, in
 * world space; the torque is about the origin of the first joint frame. Only while
 * the scene is not simulating. */
BpxStatus bpx_joint_force(const BpxJoint* joint, BpxVec3* out_force, BpxVec3* out_torque);

/* Reduced-coordinate articulations own their links and inbound joints. */
typedef struct BpxArticulation BpxArticulation;

#define BPX_ARTICULATION_FIXED 0u
#define BPX_ARTICULATION_REVOLUTE 1u
#define BPX_ARTICULATION_PRISMATIC 2u
#define BPX_ARTICULATION_SPHERICAL 3u

/* Properties of one articulation joint axis. Locked axes ignore them. */
typedef struct BpxArticulationAxis {
    /* Extra inertia on the axis; non-negative. */
    float armature;
    /* Joint speed limit; positive, or 0 for the PhysX default of 100. */
    float max_velocity;
    /* Coulomb friction efforts and the viscous coefficient; non-negative, with the
     * dynamic effort at most the static one. */
    float static_friction;
    float dynamic_friction;
    float viscous_friction;
} BpxArticulationAxis;

typedef struct BpxArticulationJointDesc {
    uint32_t kind; /* BPX_ARTICULATION_* */
    BpxTransform parent_frame;
    BpxTransform child_frame;
    BpxD6AxisMotion motion[BPX_D6_AXIS_COUNT];
    BpxArticulationAxis axes[BPX_D6_AXIS_COUNT];
} BpxArticulationJointDesc;

typedef struct BpxArticulationDrive {
    BpxD6Drive drive;
    float position;
    float velocity;
} BpxArticulationDrive;

typedef struct BpxArticulationJointState {
    uint64_t link;
    float position[BPX_D6_AXIS_COUNT];
    float velocity[BPX_D6_AXIS_COUNT];
    /* The force and torque the parent link transmitted to this link in the last
     * step, in the child joint frame. */
    BpxVec3 force;
    BpxVec3 torque;
} BpxArticulationJointState;

BpxStatus bpx_articulation_create(BpxScene* scene, bool fixed_base, bool self_collision,
                                 BpxArticulation** out);
void bpx_articulation_release(BpxArticulation* articulation);

/* Adds a populated articulation to the scene, waking it, or removes it for topology
 * edits. */
BpxStatus bpx_articulation_set_active(BpxScene* scene, BpxArticulation* articulation, bool active);

/* Links may only be added while off-scene. For the root, parent and joint are null.
 * For other links, joint frames determine the pose when the articulation is added. */
BpxStatus bpx_articulation_link_create(BpxArticulation* articulation, BpxActor* parent,
                                      BpxTransform pose, uint64_t user_data,
                                      const BpxArticulationJointDesc* joint, BpxActor** out);

/* Only an off-scene leaf link can be released individually. */
BpxStatus bpx_articulation_link_release(BpxActor* link);
BpxStatus bpx_articulation_set_drives(BpxActor* link, const BpxArticulationDrive* drives);

/* Reads one state per non-root link, with the same count/copy contract as active actors. */
uint32_t bpx_articulation_joint_states(BpxArticulation* articulation,
                                         BpxArticulationJointState* out, uint32_t capacity);

/* Couples axis_a of link_a's inbound joint to axis_b of link_b's: without
 * compliance, position_a + gear_ratio * position_b + offset = 0. Both links are
 * child links of this articulation, the axes are BPX_D6_* indices of unlocked
 * angular or linear axes, and gear_ratio is non-zero. A natural frequency and damping
 * ratio that are both positive make the coupling compliant. The articulation must
 * be off-scene to create or release one, and the mimic joints of a link must be
 * released before the link; releasing the articulation releases the rest. */
typedef struct BpxArticulationMimic BpxArticulationMimic;

typedef struct BpxArticulationMimicDesc {
    BpxActor* link_a;
    uint32_t axis_a;
    BpxActor* link_b;
    uint32_t axis_b;
    float gear_ratio;
    float offset;
    float natural_frequency;
    float damping_ratio;
} BpxArticulationMimicDesc;

BpxStatus bpx_articulation_mimic_create(BpxArticulation* articulation, const BpxArticulationMimicDesc* desc,
                                        BpxArticulationMimic** out);
BpxStatus bpx_articulation_mimic_release(BpxArticulationMimic* mimic);

#define BPX_GEOMETRY_SPHERE 0u  /* params[0] = radius */
#define BPX_GEOMETRY_BOX 1u     /* params[0..3] = half extents */
#define BPX_GEOMETRY_CAPSULE 2u /* params[0] = radius, params[1] = half height (along X) */
#define BPX_GEOMETRY_PLANE 3u   /* plane x = 0 with normal +X; static actors only */
/* `mesh` is a convex mesh; params[0..3] = scale */
#define BPX_GEOMETRY_CONVEX 4u
/* `mesh` is a triangle mesh; params[0..3] = scale; static and kinematic actors only, unless the mesh has a signed distance field */
#define BPX_GEOMETRY_TRIANGLE_MESH 5u
/* `mesh` is a height field; params[0..3] = row (X), height (Y) and column (Z) scale;
 * static and kinematic actors only */
#define BPX_GEOMETRY_HEIGHT_FIELD 6u
/* params[0] = radius, params[1] = height (along X); a convex core geometry */
#define BPX_GEOMETRY_CYLINDER 7u
/* params[0] = base radius, params[1] = height (along X, apex at +X); centered halfway
 * between apex and base; a convex core geometry */
#define BPX_GEOMETRY_CONE 8u

typedef struct BpxGeometry {
    uint32_t kind; /* BPX_GEOMETRY_* */
    float params[3];
    const BpxMesh* mesh; /* for the mesh kinds, else null */
} BpxGeometry;

#define BPX_SHAPE_FLAG_SIMULATION (1u << 0)
#define BPX_SHAPE_FLAG_SCENE_QUERY (1u << 1)
#define BPX_SHAPE_FLAG_TRIGGER (1u << 2)
#define BPX_SHAPE_FLAG_VISUALIZATION (1u << 3)

/* Report contact starts and ends for pairs with this shape. */
#define BPX_FILTER_EVENTS (1u << 0)
/* Also report contact points and impulses, in every step the shapes touch. */
#define BPX_FILTER_CONTACT_POINTS (1u << 1)
#define BPX_FILTER_EXCLUSIONS (1u << 2)
#define BPX_FILTER_MODIFY_CONTACTS (1u << 3)

#define BPX_CONTACT_RULE_FRICTION (1u << 0)
#define BPX_CONTACT_RULE_RESTITUTION (1u << 1)
#define BPX_CONTACT_RULE_ONE_WAY (1u << 2)

typedef struct BpxColliderRule {
    uint64_t collider;
    uint32_t exclusion_start;
    uint32_t exclusion_count;
    uint32_t flags; /* BPX_CONTACT_RULE_* */
    float static_friction;
    float dynamic_friction;
    float restitution;
    BpxVec3 normal;
    float min_alignment;
} BpxColliderRule;

typedef struct BpxShapeIdentity {
    uint64_t collider;
    uint64_t body;
    uint32_t filter_id;
} BpxShapeIdentity;

/* Copies all arrays before returning. Call between simulation steps. */
BpxStatus bpx_scene_set_pair_rules(BpxScene* scene, const BpxColliderRule* rules,
                                   uint32_t rule_count, const uint64_t* exclusions,
                                   uint32_t exclusion_count, const BpxShapeIdentity* identities,
                                   uint32_t identity_count);

/*
 * Collision filtering. Two shapes interact only if each one's `memberships` intersect
 * the other's `filters`. Scene queries see a shape's `memberships`.
 */
typedef struct BpxFilter {
    uint32_t memberships;
    uint32_t filters;
    uint32_t flags; /* BPX_FILTER_* */
} BpxFilter;

typedef struct BpxShapeDesc {
    BpxGeometry geometry;
    BpxTransform local_pose;
    const BpxMaterial* material;
    uint32_t flags; /* BPX_SHAPE_FLAG_* */
    BpxFilter filter;
    uint64_t user_data;
    uint32_t filter_id; /* Per-scene identity for pair filtering. Zero opts out. */
    /* Distance at which contacts are generated (>= 0), and at which bodies come to
     * rest (negative: inside). NaN keeps the PhysX default; the resulting contact
     * offset must exceed the rest offset. */
    float contact_offset;
    float rest_offset;
    /* Material slots 1 and up; `material` is slot 0. Only triangle meshes and height
     * fields may have more than one slot; their material indices select the slot, and
     * must be below the slot count unless there is only one. */
    const BpxMaterial* const* extra_materials;
    uint32_t extra_material_count;
} BpxShapeDesc;

/* Creates a shape owned exclusively by `actor`. The returned pointer stays valid until
 * the shape is detached or the actor is released. */
BpxStatus bpx_actor_attach_shape(BpxActor* actor, const BpxShapeDesc* desc, BpxShape** out_shape);

/* Detaches `shape` from `actor` and releases it. Mass is not recomputed. */
void bpx_actor_detach_shape(BpxActor* actor, BpxShape* shape);

BpxStatus bpx_shape_set_local_pose(BpxShape* shape, BpxTransform local_pose);
BpxStatus bpx_shape_set_material(BpxShape* shape, const BpxMaterial* material);
/* Pairs are filtered again in the next step. */
BpxStatus bpx_shape_set_filter(BpxShape* shape, BpxFilter filter);

/*
 * Scene queries. They see the scene as of the last bpx_scene_step and may run
 * concurrently with each other, but not with any call that changes the scene.
 * Sensors (trigger shapes) are never hit.
 */

#define BPX_QUERY_STATIC (1u << 0)  /* hit static bodies */
#define BPX_QUERY_DYNAMIC (1u << 1) /* hit dynamic and kinematic bodies */
/* Raycasts and sweeps return any hit along the way instead of the closest one, which
 * is cheaper; use it for line-of-sight tests. */
#define BPX_QUERY_ANY_HIT (1u << 2)

typedef struct BpxQueryFilter {
    /* Hits shapes whose memberships intersect the mask. */
    uint32_t mask;
    uint32_t flags; /* BPX_QUERY_* */
    /* User data of shapes or actors to skip, sorted ascending. May be null if
     * exclude_count is 0. */
    const uint64_t* exclude;
    uint32_t exclude_count;
} BpxQueryFilter;

#define BPX_HIT_FOUND (1u << 0)
/* The query started inside the shape; position and normal are not meaningful. */
#define BPX_HIT_INITIAL_OVERLAP (1u << 1)

#define BPX_NO_FACE 0xFFFFFFFFu

typedef struct BpxQueryHit {
    uint64_t collider; /* shape user data */
    uint64_t body;     /* actor user data */
    BpxVec3 position;
    float distance;
    BpxVec3 normal;
    uint32_t flags; /* BPX_HIT_* */
    /* Triangle hit on a triangle mesh (in the order given to cooking) or height field,
     * else BPX_NO_FACE. */
    uint32_t face_index;
    /* Barycentric coordinates of a ray hit on that triangle: the point is
     * (1 - u - v) * v0 + u * v1 + v * v2. Zero otherwise. */
    float u;
    float v;
    /* The material index of that triangle (0 if the mesh has none), else BPX_NO_FACE. */
    uint32_t material_index;
} BpxQueryHit;

typedef struct BpxRay {
    BpxVec3 origin;
    /* Unit length. */
    BpxVec3 direction;
    float max_distance;
} BpxRay;

/* Closest hit of each of `count` rays: `out[i].flags` has BPX_HIT_FOUND if ray `i` hit
 * something. Returns the number of rays that hit. */
uint32_t bpx_scene_raycast(const BpxScene* scene, const BpxRay* rays, uint32_t count, const BpxQueryFilter* filter,
                           BpxQueryHit* out);

/* Every shape the ray hits, in no particular order. Copies at most `capacity` hits
 * and returns the total. */
uint32_t bpx_scene_raycast_all(const BpxScene* scene, const BpxRay* ray, const BpxQueryFilter* filter,
                               BpxQueryHit* out, uint32_t capacity);

/* Closest hit of `geometry` at `pose` moved along the unit vector `direction`. Planes
 * cannot be swept. Returns false if nothing is hit or the arguments are invalid. */
bool bpx_scene_sweep(const BpxScene* scene, const BpxGeometry* geometry, BpxTransform pose, BpxVec3 direction,
                     float max_distance, const BpxQueryFilter* filter, BpxQueryHit* out);

/* Every shape overlapping `geometry` at `pose`; only `collider`, `body` and `flags` are
 * set. Planes cannot be used. Copies at most `capacity` hits and returns the total. */
uint32_t bpx_scene_overlap(const BpxScene* scene, const BpxGeometry* geometry, BpxTransform pose,
                           const BpxQueryFilter* filter, BpxQueryHit* out, uint32_t capacity);

typedef struct BpxShapeCast {
    BpxGeometry geometry;
    BpxTransform pose;
    BpxVec3 direction; /* unit length */
    float max_distance;
} BpxShapeCast;

/* Closest hit of each of `count` sweeps, with the same contract as bpx_scene_raycast.
 * An invalid sweep has no hit. */
uint32_t bpx_scene_sweep_batch(const BpxScene* scene, const BpxShapeCast* casts, uint32_t count,
                               const BpxQueryFilter* filter, BpxQueryHit* out);

typedef struct BpxShapeOverlap {
    BpxGeometry geometry;
    BpxTransform pose;
} BpxShapeOverlap;

/* The overlaps of each of `count` shapes, like bpx_scene_overlap, concatenated in query
 * order. `out_ends[i]` (count elements, always written) is the end of query i's hits
 * in the concatenation. Copies at most `capacity` hits and returns the total. */
uint32_t bpx_scene_overlap_batch(const BpxScene* scene, const BpxShapeOverlap* queries, uint32_t count,
                                 const BpxQueryFilter* filter, BpxQueryHit* out, uint32_t capacity,
                                 uint32_t* out_ends);

/* Every solid shape (not a triangle mesh, height field or plane) that contains `point`,
 * with the buffer contract of bpx_scene_overlap. */
uint32_t bpx_scene_point_overlap(const BpxScene* scene, BpxVec3 point, const BpxQueryFilter* filter,
                                 BpxQueryHit* out, uint32_t capacity);

/* The point of `shape` closest to the world-space `point`, and their distance; a point
 * inside the shape is its own closest point at distance 0. Height fields are not
 * supported. The shape's actor must not be simulating. */
BpxStatus bpx_shape_closest_point(const BpxShape* shape, BpxVec3 point, BpxVec3* out_point, float* out_distance);

/* Whether `geometry` at `pose` penetrates `shape`; if so, the unit direction and depth
 * that would move `geometry` out of it. Pairs of triangle meshes, height fields and
 * planes are not supported. */
bool bpx_shape_penetration(const BpxShape* shape, const BpxGeometry* geometry, BpxTransform pose,
                           BpxVec3* out_direction, float* out_depth);

/* ------------------------------------------------------------------------- */
/* Meshes                                                                     */
/* ------------------------------------------------------------------------- */

/* Bytes allocated by the bridge; release them with bpx_bytes_free. */
typedef struct BpxBytes {
    uint8_t* data;
    size_t len;
} BpxBytes;

void bpx_bytes_free(BpxBytes bytes);

/*
 * Cooking turns input data into PhysX's binary format. It only computes, may run on
 * any thread, concurrently with anything but the release of `physics`, and reports
 * problems as PhysX errors.
 */

/* Cooks the convex hull of `count` points. */
BpxStatus bpx_cook_convex(const BpxPhysics* physics, const BpxVec3* points, uint32_t count, bool gpu,
                         BpxBytes* out);

/* Cooks a triangle mesh; `indices` holds three vertex indices per triangle. */
/* `material_indices`, if not null, holds one material index per triangle. */
/* A positive `sdf_spacing` also cooks a signed distance field with cells of that size,
 * which lets dynamic bodies use the mesh. It takes no material indices, and the field
 * may have at most BPX_SDF_MAX_CELLS cells along each axis of the mesh bounds. */
BpxStatus bpx_cook_triangle_mesh(const BpxPhysics* physics, const BpxVec3* vertices, uint32_t vertex_count,
                                const uint32_t* indices, uint32_t triangle_count,
                                const uint16_t* material_indices, float sdf_spacing, bool gpu, BpxBytes* out);

#define BPX_SDF_MAX_CELLS 256u

/* Whether `mesh` is a triangle mesh with a signed distance field. */
bool bpx_mesh_has_sdf(const BpxMesh* mesh);

#define BPX_MESH_CONVEX 0u
#define BPX_MESH_TRIANGLES 1u

/* Creates a mesh from cooked bytes of the given BPX_MESH_* kind. The caller owns one
 * reference; shapes using the mesh hold their own. */
BpxStatus bpx_mesh_create(BpxPhysics* physics, uint32_t kind, const uint8_t* data, size_t len, BpxMesh** out);

/* A height-field cell without collision. */
#define BPX_HEIGHT_FIELD_HOLE 127u

/* Creates a height field from `rows * columns` samples in row-major order. Rows run
 * along X and columns along Z. `materials`, if not null, holds the material index of
 * each of the `(rows - 1) * (columns - 1)` cells in row-major order: below
 * BPX_HEIGHT_FIELD_HOLE, or BPX_HEIGHT_FIELD_HOLE. */
BpxStatus bpx_height_field_create(BpxPhysics* physics, uint32_t rows, uint32_t columns, const int16_t* heights,
                                  const uint8_t* materials, BpxMesh** out);

/* The highest material index of a triangle mesh or height field (0 if it has none),
 * ignoring holes. */
uint32_t bpx_mesh_max_material_index(const BpxMesh* mesh);

/* Releases the caller's reference. */
void bpx_mesh_release(BpxMesh* mesh);

/*
 * Cloth: a deformable surface simulated on the GPU. Cloth exists only in CUDA scenes
 * of builds with GPU support; elsewhere bpx_cloth_create returns
 * BPX_ERR_GPU_UNAVAILABLE. Like actors, cloth may only change between steps.
 */
typedef struct BpxCloth BpxCloth;
typedef struct BpxClothPin BpxClothPin;

typedef struct BpxClothDesc {
    /* World-space vertices; triangles share vertices, so the surface is connected. */
    const BpxVec3* vertices;
    uint32_t vertex_count;
    /* Three vertex indices per triangle. Every vertex must belong to a triangle with
     * three distinct vertices. */
    const uint32_t* indices;
    uint32_t triangle_count;
    /* Total mass, spread over the vertices by the area around them. */
    float mass;
    /* Resistance to stretching and shearing (Young's modulus) and Poisson's ratio,
     * in [0, 0.5). */
    float stretch_stiffness;
    float poissons_ratio;
    float friction;
    /* Collision thickness of the surface. */
    float thickness;
    float bending_stiffness;
    /* Damping of stretching and of bending. */
    float stretch_damping;
    float bending_damping;
    /* Damping of the vertices' velocity. */
    float linear_damping;
    uint32_t solver_iterations;
    bool self_collision;
    BpxFilter filter;
} BpxClothDesc;

BpxStatus bpx_cloth_create(BpxScene* scene, const BpxClothDesc* desc, BpxCloth** out_cloth);

/* Pins `count` vertices where they were last read (or created): to `body` in its
 * local frame, or, if `body` is null, to the world. `body_pose` is the body's current
 * pose; if null, its CPU pose is used, which Direct GPU scenes do not update. A pin
 * must be released before its body. */
BpxStatus bpx_cloth_pin(BpxCloth* cloth, const uint32_t* vertices, uint32_t count, BpxActor* body,
                        const BpxTransform* body_pose, BpxClothPin** out_pin);

void bpx_cloth_pin_release(BpxClothPin* pin);

/* Copies the vertex positions of the last step from the GPU; `count` must equal the
 * vertex count of the cloth. */
BpxStatus bpx_cloth_read_positions(BpxCloth* cloth, BpxVec3* out_positions, uint32_t count);

/* Releases the cloth and any pins it still has. */
void bpx_cloth_release(BpxCloth* cloth);

/*
 * Particles: a PBD particle system with one buffer of fluid or granular particles,
 * simulated on the GPU. Like cloth, they exist only in CUDA scenes of builds with GPU
 * support; elsewhere bpx_particles_create returns BPX_ERR_GPU_UNAVAILABLE.
 */
typedef struct BpxParticles BpxParticles;

typedef struct BpxParticlesDesc {
    /* Maximum number of particles. */
    uint32_t capacity;
    /* Distance between neighboring particles at rest. */
    float spacing;
    float particle_mass;
    /* Fluid particles keep a density; granular ones only collide. */
    bool fluid;
    float friction;
    float damping;
    float adhesion;
    float viscosity;
    float vorticity_confinement;
    float surface_tension;
    float cohesion;
    uint32_t solver_iterations;
    BpxFilter filter;
} BpxParticlesDesc;

BpxStatus bpx_particles_create(BpxScene* scene, const BpxParticlesDesc* desc, BpxParticles** out_particles);

/* Replaces the particles with `count` (at most the capacity) new ones. `velocities`
 * may be null for particles at rest. */
BpxStatus bpx_particles_set(BpxParticles* particles, const BpxVec3* positions, const BpxVec3* velocities,
                            uint32_t count);

/* Copies the positions and velocities of the particles after the last step into
 * arrays of `capacity` elements; `velocities` may be null. */
BpxStatus bpx_particles_read(BpxParticles* particles, BpxVec3* positions, BpxVec3* velocities, uint32_t capacity,
                             uint32_t* out_count);

void bpx_particles_release(BpxParticles* particles);

/*
 * Soft bodies: deformable volumes simulated with FEM on the GPU. Like cloth, they
 * exist only in CUDA scenes of builds with GPU support; elsewhere
 * bpx_soft_body_create returns BPX_ERR_GPU_UNAVAILABLE.
 */
typedef struct BpxSoftBody BpxSoftBody;
typedef struct BpxSoftBodyPin BpxSoftBodyPin;

/* Cooks the tetrahedron meshes of a soft body from a closed surface: a collision mesh
 * that follows the surface and a simulation mesh of `resolution` voxels along the
 * longest axis of its bounds. The surface is first subdivided to edges no longer than
 * one voxel. Like the other cooking functions it may run on any thread, and it works
 * in builds without GPU support. Fails with BPX_ERR_CREATION_FAILED when the surface
 * is not closed. */
BpxStatus bpx_cook_soft_body(const BpxPhysics* physics, const BpxVec3* vertices, uint32_t vertex_count,
                             const uint32_t* indices, uint32_t triangle_count, uint32_t resolution, BpxBytes* out);

typedef struct BpxSoftBodyDesc {
    /* Bytes from bpx_cook_soft_body. */
    const uint8_t* cooked;
    size_t cooked_len;
    /* World-space points that follow the simulation, such as the vertices of the
     * cooked surface; each is bound to the closest tetrahedron. */
    const BpxVec3* vertices;
    uint32_t vertex_count;
    float density;
    /* Young's modulus, Poisson's ratio in [0, 0.5), friction and damping of the
     * elastic motion. */
    float stiffness;
    float poissons_ratio;
    float friction;
    float damping;
    float linear_damping;
    uint32_t solver_iterations;
    bool self_collision;
    BpxFilter filter;
} BpxSoftBodyDesc;

BpxStatus bpx_soft_body_create(BpxScene* scene, const BpxSoftBodyDesc* desc, BpxSoftBody** out_body);

/* Pins `count` vertices (indices into the vertices it was created with) where
 * they were last read: to `body` in its local frame, or, if `body` is null, to the
 * world. `body_pose` is as for bpx_cloth_pin. A pin must be released before its
 * body. */
BpxStatus bpx_soft_body_pin(BpxSoftBody* soft_body, const uint32_t* vertices, uint32_t count, BpxActor* body,
                            const BpxTransform* body_pose, BpxSoftBodyPin** out_pin);

void bpx_soft_body_pin_release(BpxSoftBodyPin* pin);

/* Copies the positions of its vertices after the last step from the GPU;
 * `count` must equal the vertex count it was created with. */
BpxStatus bpx_soft_body_read(BpxSoftBody* soft_body, BpxVec3* out_positions, uint32_t count);

/* Releases the soft body and any pins it still has. */
void bpx_soft_body_release(BpxSoftBody* soft_body);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BPX_BRIDGE_H */
