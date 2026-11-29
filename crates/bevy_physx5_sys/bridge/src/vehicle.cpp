// SPDX-License-Identifier: MIT OR Apache-2.0

#include "bpx_bridge.h"
#include "PxPhysicsAPI.h"
#include "vehicle/PxVehicleAPI.h"

#include <cmath>

using namespace physx;

namespace {

PxVec3 vector(BpxVec3 v) { return PxVec3(v.x, v.y, v.z); }

bool positive(float value) { return std::isfinite(value) && value > 0.0f; }
bool nonnegative(float value) { return std::isfinite(value) && value >= 0.0f; }

bool valid(const BpxVehicleDesc& desc, const BpxVehicleInput& input) {
    if (!positive(desc.suspension_travel) || !positive(desc.spring_stiffness) ||
        !nonnegative(desc.damping) || !nonnegative(desc.tire_friction) ||
        !nonnegative(desc.drive_torque) || !nonnegative(desc.brake_torque) ||
        !nonnegative(desc.steering_angle) || desc.steering_angle > PxHalfPi ||
        !std::isfinite(input.throttle) || PxAbs(input.throttle) > 1.0f ||
        !nonnegative(input.brakes) || input.brakes > 1.0f ||
        !std::isfinite(input.steering) || PxAbs(input.steering) > 1.0f ||
        !vector(input.gravity).isFinite()) return false;
    for (const BpxVehicleWheelDesc& wheel : desc.wheels) {
        if (!vector(wheel.mount).isFinite() || !positive(wheel.radius) || !positive(wheel.width) ||
            !positive(wheel.mass) || (wheel.flags & ~(BPX_VEHICLE_WHEEL_DRIVEN | BPX_VEHICLE_WHEEL_STEERED)) != 0) {
            return false;
        }
    }
    return true;
}

PxVehicleTireForceParams tireParams(float restLoad) {
    PxVehicleTireForceParams tire{};
    tire.latStiffX = 2.0f;
    tire.latStiffY = 3.0f * restLoad;
    tire.longStiff = 3.0f * restLoad;
    tire.restLoad = restLoad;
    tire.frictionVsSlip[0][1] = 1.0f;
    tire.frictionVsSlip[1][0] = 0.1f;
    tire.frictionVsSlip[1][1] = 1.0f;
    tire.frictionVsSlip[2][0] = 1.0f;
    tire.frictionVsSlip[2][1] = 1.0f;
    tire.loadFilter[1][0] = 4.0f;
    tire.loadFilter[1][1] = 4.0f;
    return tire;
}

// Evaluate wheel motion at shorter intervals than the scene step. Average the
// resulting tire forces so the existing chassis solver integrates them once.
void integrateTire(const PxVehicleFrame& frame, const PxVehicleRigidBodyState& body,
                   const PxVehicleWheelParams& wheel, const PxVehicleSuspensionParams& suspension,
                   const PxVehicleSuspensionState& compression, const PxVehicleSuspensionComplianceState& compliance,
                   const PxVehicleSuspensionForce& spring, const PxVehicleRoadGeometryState& road,
                   const PxVehicleTireForceParams& tire, float steer, float drive, float brake,
                   float dt, PxVehicleWheelRigidBody1dState& spin, PxVec3& force, PxVec3& torque) {
    const bool grounded = PxVehicleIsWheelOnGround(compression);
    const PxVehicleWheelActuationState actuation{brake > 0.0f, drive != 0.0f};
    PxVehicleTireDirectionState directions;
    PxVehicleTireSpeedState speed;
    PxVehicleTireCamberAngleState camber;
    PxVehicleTireSlipParams slipParams;
    slipParams.setToDefault();
    slipParams.minActiveLongSlipDenominator = 2.0f;
    PxVehicleTireDirsUpdate(suspension, steer, road.plane.n, grounded, compliance, body, frame, directions);
    PxVehicleTireSlipSpeedsUpdate(wheel, suspension, steer, compression, directions, body, road, frame, speed);
    PxVehicleTireCamberAnglesUpdate(suspension, steer, road.plane.n, grounded, compliance, body, frame, camber);

    constexpr int substeps = 4;
    for (int i = 0; i < substeps; ++i) {
        PxVehicleTireSlipState slip;
        PxVehicleTireGripState grip;
        PxVehicleTireForce result;
        PxVehicleTireSlipsUpdate(wheel, slipParams, actuation, speed, spin, slip);
        PxVehicleTireGripUpdate(tire, road.friction, grounded, spring, slip, grip);
        PxVehicleTireForcesUpdate(wheel, suspension, tire, compliance, grip, directions, slip, camber, body, result);
        PxVehicleDirectDriveUpdate(wheel, actuation, brake, drive, result, dt / substeps, spin);
        force += (result.forces[0] + result.forces[1]) / substeps;
        torque += (result.torques[0] + result.torques[1]) / substeps;
    }
    PxVehicleWheelRotationAngleUpdate(wheel, actuation, compression, speed, 5.0f, dt, spin);
}

} // namespace

extern "C" BpxStatus bpx_actor_step_vehicle(BpxActor* actor, const BpxVehicleDesc* desc, const BpxVehicleInput* input,
                                           float dt, BpxVehicleState* state) {
    if (actor == nullptr || desc == nullptr || input == nullptr || state == nullptr ||
        !positive(dt) || !valid(*desc, *input)) return BPX_ERR_INVALID_ARGUMENT;

    PxRigidDynamic* body = reinterpret_cast<PxRigidActor*>(actor)->is<PxRigidDynamic>();
    if (body == nullptr || body->getScene() == nullptr || body->getRigidBodyFlags().isSet(PxRigidBodyFlag::eKINEMATIC)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    const PxScene& scene = *body->getScene();
    if (scene.getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;

    const PxVehicleFrame frame{PxVehicleAxes::ePosZ, PxVehicleAxes::ePosX, PxVehicleAxes::ePosY};
    const PxTransform chassis = body->getGlobalPose();
    const PxVec3 centerOfMass = body->getCMassLocalPose().p;
    PxVehicleRigidBodyState rigid{};
    rigid.setToDefault();
    // Vehicle axes follow the actor's frame. The solver applies torque around its
    // center of mass, including when the chassis has asymmetric mass properties.
    rigid.pose = PxTransform(chassis.transform(centerOfMass), chassis.q);
    rigid.linearVelocity = body->getLinearVelocity();
    rigid.angularVelocity = body->getAngularVelocity();
    if (!rigid.pose.isSane() || !rigid.linearVelocity.isFinite() || !rigid.angularVelocity.isFinite()) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    const PxVec3 gravity = vector(input->gravity);
    const float mass = body->getMass();
    const float quarterMass = mass / BPX_VEHICLE_WHEEL_COUNT;
    const float restLoad = quarterMass * PxMax(gravity.magnitude(), 1.0f);
    if (!positive(quarterMass) || !positive(restLoad * 3.0f)) return BPX_ERR_INVALID_ARGUMENT;
    const PxVehicleSuspensionForceParams springParams{desc->spring_stiffness, desc->damping, quarterMass};
    const PxVehicleSuspensionStateCalculationParams jounceParams{PxVehicleSuspensionJounceCalculationType::eRAYCAST, false};
    const PxVehicleTireForceParams tire = tireParams(restLoad);
    const PxQueryFilterData roadFilter(PxFilterData(desc->road_layers, 0, 0, 0), PxQueryFlag::eSTATIC);
    const PxVehiclePhysXMaterialFrictionParams friction{nullptr, 0, desc->tire_friction};

    PxVec3 force(PxZero);
    PxVec3 torque(PxZero);
    BpxVehicleState next{};
    for (uint32_t i = 0; i < BPX_VEHICLE_WHEEL_COUNT; ++i) {
        const BpxVehicleWheelDesc& settings = desc->wheels[i];
        const BpxVehicleWheelState& previous = state->wheels[i];
        const float moi = 0.5f * settings.mass * settings.radius * settings.radius;
        const PxVec3 mount = vector(settings.mount) - centerOfMass;
        if (!mount.isFinite() || !positive(moi) || !positive(settings.width / 2.0f) ||
            !positive(desc->suspension_travel + 2.0f * settings.radius) || !std::isfinite(previous.rotation_speed) ||
            !std::isfinite(previous.rotation_angle) || !nonnegative(previous.suspension_compression)) {
            return BPX_ERR_INVALID_ARGUMENT;
        }
        const PxVehicleWheelParams wheel{settings.radius, settings.width / 2.0f, settings.mass, moi, 0.25f};
        const PxVehicleSuspensionParams suspension{
            PxTransform(mount), PxVec3(0.0f, -1.0f, 0.0f),
            desc->suspension_travel, PxTransform(PxIdentity)};
        const float steer = (settings.flags & BPX_VEHICLE_WHEEL_STEERED) ? input->steering * desc->steering_angle : 0.0f;
        const float drive = (settings.flags & BPX_VEHICLE_WHEEL_DRIVEN) ? input->throttle * desc->drive_torque : 0.0f;
        const float brake = input->brakes * desc->brake_torque;
        PxVehicleRoadGeometryState road;
        road.setToDefault();
        if (desc->road_layers != 0) {
            PxVehiclePhysXRoadGeometryQueryUpdate(wheel, suspension, PxVehiclePhysXRoadGeometryQueryType::eRAYCAST,
                nullptr, roadFilter, friction, steer, rigid, scene, nullptr, frame, road, nullptr);
        }

        PxVehicleSuspensionState compression;
        compression.setToDefault(previous.grounded != 0 ? previous.suspension_compression : PX_VEHICLE_UNSPECIFIED_JOUNCE);
        PxVehicleSuspensionStateUpdate(wheel, suspension, jounceParams, desc->spring_stiffness, desc->damping,
            steer, road, rigid, dt, frame, gravity, compression);
        PxVehicleSuspensionComplianceState compliance;
        compliance.setToDefault();
        PxVehicleSuspensionForce spring;
        PxVehicleSuspensionForceUpdate(suspension, springParams, road, compression, compliance, rigid,
            gravity, mass, spring);
        force += spring.force;
        torque += spring.torque;

        PxVehicleWheelRigidBody1dState spin;
        spin.setToDefault();
        spin.rotationSpeed = previous.rotation_speed;
        spin.rotationAngle = previous.rotation_angle;
        integrateTire(frame, rigid, wheel, suspension, compression, compliance, spring, road, tire,
                      steer, drive, brake, dt, spin, force, torque);

        const bool grounded = PxVehicleIsWheelOnGround(compression);
        if (compression.jounce == PX_VEHICLE_UNSPECIFIED_JOUNCE) compression.jounce = 0.0f;
        PxTransform wheelPose = PxVehicleComputeWheelLocalPose(frame, suspension, compression, compliance, steer, spin);
        wheelPose.p += centerOfMass;
        if (!wheelPose.isSane() || !std::isfinite(spin.rotationSpeed) ||
            !std::isfinite(spin.rotationAngle) || !nonnegative(compression.jounce)) return BPX_ERR_INVALID_ARGUMENT;
        next.wheels[i] = BpxVehicleWheelState{
            BpxTransform{BpxQuat{wheelPose.q.x, wheelPose.q.y, wheelPose.q.z, wheelPose.q.w},
                         BpxVec3{wheelPose.p.x, wheelPose.p.y, wheelPose.p.z}},
            spin.rotationSpeed, spin.rotationAngle, compression.jounce, grounded ? 1u : 0u};
    }

    if (!force.isFinite() || !torque.isFinite()) return BPX_ERR_INVALID_ARGUMENT;
    // The chassis has no contact pair supporting its weight or preventing sleep
    // at very low speed. Active suspension and tire forces keep it awake.
    if (!force.isZero()) body->addForce(force, PxForceMode::eFORCE, true);
    if (!torque.isZero()) body->addTorque(torque, PxForceMode::eFORCE, true);
    *state = next;
    return BPX_OK;
}
