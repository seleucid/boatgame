#include "BoatPhysics/BoatWaterVfx.h"

#include "BoatPhysics/BowImpactVisual.h"
#include "BoatPhysics/PropWashVisual.h"

#include <algorithm>
#include <cmath>

namespace BoatPhysics {
namespace {

constexpr float kTiny = 1.0e-4f;

Vec3 HorizontalForward(const RigidBodyState& body) {
    return NormalizeOr(
        ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
        Vec3::Forward());
}

Vec3 HorizontalRight(const RigidBodyState& body) {
    return NormalizeOr(
        ProjectOnPlane(body.orientation.Rotate(Vec3::Right()), Vec3::Up()),
        Vec3::Right());
}

Vec3 TransformPoint(const RigidBodyState& body, const Vec3& localPoint) {
    return body.position + body.orientation.Rotate(localPoint);
}

float FeatureBlend(const BoatWaterVfxFeatureProfile& feature, float value) {
    if (!feature.enabled || feature.scale <= 0.0f) {
        return 0.0f;
    }

    const float range = feature.evolutionMax - feature.evolutionMin;
    const float blend = std::abs(range) > kTiny
        ? SmoothStep(feature.evolutionMin, feature.evolutionMax, value)
        : Saturate(value);
    return Saturate(blend * feature.scale);
}

bool FeatureInRange(const BoatWaterVfxFeatureProfile& feature, float distanceToCamera) {
    return feature.enabled && feature.scale > 0.0f && distanceToCamera <= std::max(feature.range, 0.0f);
}

float DistanceToCamera(const BoatWaterVfxInput& input) {
    if (!input.body) {
        return 0.0f;
    }
    return Length(input.cameraPosition - input.body->position);
}

float SafeDt(float dt) {
    return Clamp(dt, 0.0f, 0.10f);
}

std::size_t FrameCommandCount(
    const std::vector<BoatWaterFoamSplat>& foamSplats,
    const std::vector<BoatWaterDisturbanceImpulse>& disturbances,
    const std::vector<BoatWaterEffectEvent>& events) {
    return foamSplats.size() + disturbances.size() + events.size();
}

float BudgetPressure(std::size_t count, std::size_t budget) {
    return budget > 0 ? static_cast<float>(count) / static_cast<float>(budget) : 1.0f;
}

float RunningSpeed(const HydroDebugState& hydro) {
    return std::max(hydro.speedThroughWater, hydro.speed);
}

float HullContact(const BoatWaterVfxInput& input) {
    return input.hullContact.valid
        ? Saturate(input.hullContact.total)
        : (input.hydro->submergedArea > kTiny ? 1.0f : 0.0f);
}

float AftContact(const BoatWaterVfxInput& input) {
    return input.hullContact.valid ? Saturate(input.hullContact.aft) : HullContact(input);
}

float SideContact(const BoatWaterVfxInput& input, float side) {
    return input.hullContact.valid
        ? Saturate(side < 0.0f ? input.hullContact.port : input.hullContact.starboard)
        : HullContact(input);
}

Vec3 SideRoot(const BoatWaterVfxInput& input, float side) {
    return side < 0.0f ? input.hullContact.portRootWorld : input.hullContact.starboardRootWorld;
}

Vec3 WaterSurfacePoint(
    const IWaterSurface& water,
    const Vec3& position,
    std::size_t& waterSampleCount,
    float lift = 0.025f) {
    WaterSample sample = water.Sample(position);
    ++waterSampleCount;
    Vec3 p = position;
    if (std::isfinite(sample.height)) {
        p.y = sample.height + lift;
    }
    return p;
}

Vec3 HorizontalWaterVelocity(
    const IWaterSurface& water,
    const Vec3& position,
    std::size_t& waterSampleCount) {
    const WaterSample sample = water.Sample(position);
    ++waterSampleCount;
    return ProjectOnPlane(sample.velocity, Vec3::Up());
}

} // namespace

BoatWaterVfxSystem::BoatWaterVfxSystem(const BoatWaterVfxProfile& profile)
    : profile_(profile) {
    ReserveForProfile();
}

void BoatWaterVfxSystem::SetProfile(const BoatWaterVfxProfile& profile) {
    if (profile_.runningFoamEmissionHz != profile.runningFoamEmissionHz) {
        runningFoamEmissionRemainder_ = 0.0f;
    }
    profile_ = profile;
    ReserveForProfile();

    if (foamPatches_.size() > profile_.maxFoamPatches) {
        foamPatches_.erase(
            foamPatches_.begin(),
            foamPatches_.begin() + static_cast<std::ptrdiff_t>(foamPatches_.size() - profile_.maxFoamPatches));
    }
    if (sprayParticles_.size() > profile_.maxSprayParticles) {
        sprayParticles_.erase(
            sprayParticles_.begin(),
            sprayParticles_.begin() +
                static_cast<std::ptrdiff_t>(sprayParticles_.size() - profile_.maxSprayParticles));
    }
    if (ripplePatches_.size() > profile_.maxRipplePatches) {
        ripplePatches_.erase(
            ripplePatches_.begin(),
            ripplePatches_.begin() +
                static_cast<std::ptrdiff_t>(ripplePatches_.size() - profile_.maxRipplePatches));
    }
}

void BoatWaterVfxSystem::Reset() {
    foamPatches_.clear();
    sprayParticles_.clear();
    ripplePatches_.clear();
    ClearFrameCommands();
    lowLodWake_ = BoatLowLodWakeState{};
    stats_ = BoatWaterVfxStats{};
    previousProbeDepths_.fill(0.0f);
    previousProbeValid_.fill(0u);
    previousProbePositions_.fill(Vec3::Zero());
    hasLastFallbackRippleStern_ = false;
    lastFallbackRippleStern_ = Vec3::Zero();
    previousSlammingMagnitude_ = 0.0f;
    previousSlammingWetnessRate_ = 0.0f;
    smoothedImpactContact01_ = 0.36f;
    portImpactBurstEnergy_ = 0.0f;
    starboardImpactBurstEnergy_ = 0.0f;
    forcedImpactBurstTimer_ = 0.0f;
    forcedImpactBurstIntensity_ = 0.0f;
    runningFoamEmissionRemainder_ = 0.0f;
    rngState_ = 0xA511E9B3u;
}

void BoatWaterVfxSystem::Update(const BoatWaterVfxInput& input) {
    ClearFrameCommands();
    lowLodWake_ = BoatLowLodWakeState{};
    stats_ = BoatWaterVfxStats{};

    const float dt = SafeDt(input.fixedDt);
    if (input.water) {
        AgePersistentState(input, dt);
    }

    if (!input.body || !input.hydro || !input.params || !input.water || !input.visible) {
        stats_.lod = BoatWaterVfxLod::Disabled;
        UpdateStats();
        return;
    }

    stats_.distanceToCamera = DistanceToCamera(input);
    stats_.lod = ResolveLod(input);
    if (stats_.lod == BoatWaterVfxLod::Far || stats_.lod == BoatWaterVfxLod::Disabled) {
        UpdateStats();
        return;
    }

    if (stats_.lod == BoatWaterVfxLod::Low) {
        EmitLowLodWake(input);
        UpdateStats();
        return;
    }

    EmitEntryExitEvents(input, stats_.lod);
    EmitRunningSurface(input, stats_.lod);
    EmitImpactBurst(input, stats_.lod);
    EmitBowImpact(input, stats_.lod);
    EmitPropWash(input, stats_.lod);
    EmitWakeRipples(input, stats_.lod);
    UpdateStats();
}

void BoatWaterVfxSystem::ReserveForProfile() {
    foamPatches_.reserve(profile_.maxFoamPatches);
    sprayParticles_.reserve(profile_.maxSprayParticles);
    ripplePatches_.reserve(profile_.maxRipplePatches);
    foamSplats_.reserve(profile_.maxFrameCommands);
    disturbances_.reserve(profile_.maxFrameCommands);
    events_.reserve(profile_.maxFrameCommands);
}

void BoatWaterVfxSystem::ClearFrameCommands() {
    foamSplats_.clear();
    disturbances_.clear();
    events_.clear();
}

void BoatWaterVfxSystem::AgePersistentState(const BoatWaterVfxInput& input, float dt) {
    if (!input.water) {
        return;
    }

    for (BoatFoamPatch& patch : foamPatches_) {
        const float previousAge = patch.age;
        patch.age += dt;
        const Vec3 waterVelocity = HorizontalWaterVelocity(*input.water, patch.position, stats_.waterSampleCount);
        // Deposited foam belongs to the water. Retain the initial ejection
        // briefly, then follow the local current rather than a frozen birth
        // velocity or the boat's current pose.
        constexpr float relaxationRate = 1.8f;
        const float velocityDecay = std::exp(-relaxationRate * dt);
        const Vec3 relativeVelocity = patch.velocity - waterVelocity;
        patch.position += waterVelocity * dt + relativeVelocity * ((1.0f - velocityDecay) / relaxationRate);
        patch.velocity = waterVelocity + relativeVelocity * velocityDecay;
        patch.position = WaterSurfacePoint(*input.water, patch.position, stats_.waterSampleCount);

        // A finite 24 cm spread over the patch's life opens the dense birth
        // footprint. Dilute its density as its area grows instead of making
        // an ever larger patch with unchanged white opacity.
        const float previousRadius = std::max(patch.radius, 0.01f);
        patch.radius = previousRadius + 0.24f *
            (std::exp(-previousAge * 0.9f) - std::exp(-patch.age * 0.9f));
        patch.intensity *= (previousRadius * previousRadius) / (patch.radius * patch.radius);
    }
    foamPatches_.erase(
        std::remove_if(
            foamPatches_.begin(),
            foamPatches_.end(),
            [](const BoatFoamPatch& patch) {
                return patch.age >= patch.lifetime || patch.lifetime <= 0.0f;
            }),
        foamPatches_.end());

    for (BoatSprayParticle& particle : sprayParticles_) {
        particle.age += dt;
        particle.velocity.y -= 11.8f * dt;
        const bool impactMist =
            particle.kind == BoatWaterEffectKind::Chine ||
            particle.kind == BoatWaterEffectKind::Entry;
        const float dragRate =
            impactMist
                ? (particle.kind == BoatWaterEffectKind::Entry ? 7.5f : 5.4f)
                : 1.10f;
        const Vec3 airVelocity =
            input.hydro ? input.hydro->airReferenceVelocity : Vec3::Zero();
        particle.velocity += (airVelocity - particle.velocity) * (1.0f - std::exp(-dragRate * dt));
        particle.position += particle.velocity * dt;
    }
    sprayParticles_.erase(
        std::remove_if(
            sprayParticles_.begin(),
            sprayParticles_.end(),
            [](const BoatSprayParticle& particle) {
                return particle.age >= particle.lifetime || particle.lifetime <= 0.0f;
            }),
        sprayParticles_.end());

    for (BoatRipplePatch& ripple : ripplePatches_) {
        ripple.age += dt;
        ripple.position += ripple.velocity * dt;
        ripple.radius += dt * (0.24f + ripple.intensity * 0.34f);
        ripple.position = WaterSurfacePoint(*input.water, ripple.position, stats_.waterSampleCount, 0.018f);
    }
    ripplePatches_.erase(
        std::remove_if(
            ripplePatches_.begin(),
            ripplePatches_.end(),
            [](const BoatRipplePatch& ripple) {
                return ripple.age >= ripple.lifetime || ripple.lifetime <= 0.0f;
            }),
        ripplePatches_.end());
}

BoatWaterVfxLod BoatWaterVfxSystem::ResolveLod(const BoatWaterVfxInput& input) const {
    if (!input.visible || !input.body || !input.water) {
        return BoatWaterVfxLod::Disabled;
    }

    const float distance = DistanceToCamera(input);
    if (distance > std::max(profile_.farRange, 0.0f)) {
        return BoatWaterVfxLod::Far;
    }
    if (distance <= std::max(profile_.nearDetailedRange, 0.0f)) {
        return BoatWaterVfxLod::Near;
    }
    if (distance <= std::max(profile_.midDetailedRange, profile_.nearDetailedRange)) {
        return BoatWaterVfxLod::Mid;
    }
    return BoatWaterVfxLod::Low;
}

float BoatWaterVfxSystem::Random01() {
    rngState_ = rngState_ * 1664525u + 1013904223u;
    return static_cast<float>((rngState_ >> 8) & 0x00FFFFFFu) / 16777215.0f;
}

float BoatWaterVfxSystem::RandomSigned() {
    return Random01() * 2.0f - 1.0f;
}

void BoatWaterVfxSystem::AddFoamPatch(const BoatFoamPatch& patch) {
    if (profile_.gridOwnsWakeFoam &&
        (patch.kind == BoatWaterEffectKind::RunningSurface ||
         patch.kind == BoatWaterEffectKind::WakeArm ||
         patch.kind == BoatWaterEffectKind::SternWave ||
         patch.kind == BoatWaterEffectKind::Propeller)) {
        return;
    }
    if (profile_.maxFoamPatches == 0 || foamPatches_.size() >= profile_.maxFoamPatches) {
        ++stats_.droppedFoamPatches;
        return;
    }
    foamPatches_.push_back(patch);
    ++stats_.emittedFoamPatches;
}

void BoatWaterVfxSystem::AddSprayParticle(const BoatSprayParticle& particle) {
    if (profile_.maxSprayParticles == 0 || sprayParticles_.size() >= profile_.maxSprayParticles) {
        ++stats_.droppedSprayParticles;
        return;
    }
    BoatSprayParticle clean = particle;
    if (clean.kind == BoatWaterEffectKind::Chine || clean.kind == BoatWaterEffectKind::Entry) {
        clean.lifetime = Clamp(clean.lifetime * 0.86f, 0.045f, 0.95f);
        const float maxRadius = clean.kind == BoatWaterEffectKind::Chine ? 0.78f : 0.56f;
        clean.radius = Clamp(clean.radius * 0.95f, 0.035f, maxRadius);
    } else {
        clean.lifetime = Clamp(clean.lifetime * 0.72f, 0.035f, 0.72f);
        clean.radius = Clamp(clean.radius * 0.72f, 0.025f, 0.42f);
    }
    sprayParticles_.push_back(clean);
    ++stats_.emittedSprayParticles;
}

void BoatWaterVfxSystem::EmitExternalSpray(const BoatSprayParticle& particle) {
    AddSprayParticle(particle);
    UpdateStats();
}

void BoatWaterVfxSystem::TriggerDebugImpactBurst(float intensity, float durationSeconds) {
    forcedImpactBurstIntensity_ = Clamp(intensity, 0.0f, 1.0f);
    forcedImpactBurstTimer_ = std::max(durationSeconds, 0.0f);
}

void BoatWaterVfxSystem::AddRipplePatch(const BoatRipplePatch& patch) {
    if (profile_.maxRipplePatches == 0 || ripplePatches_.size() >= profile_.maxRipplePatches) {
        ++stats_.droppedRipplePatches;
        return;
    }
    ripplePatches_.push_back(patch);
    ++stats_.emittedRipplePatches;
}

void BoatWaterVfxSystem::AddFoamSplat(const BoatWaterFoamSplat& splat) {
    if (FrameCommandCount(foamSplats_, disturbances_, events_) >= profile_.maxFrameCommands) {
        ++stats_.droppedFrameCommands;
        return;
    }
    foamSplats_.push_back(splat);
    ++stats_.emittedFoamSplats;
}

void BoatWaterVfxSystem::AddDisturbance(const BoatWaterDisturbanceImpulse& impulse) {
    if (FrameCommandCount(foamSplats_, disturbances_, events_) >= profile_.maxFrameCommands) {
        ++stats_.droppedFrameCommands;
        return;
    }
    disturbances_.push_back(impulse);
    ++stats_.emittedDisturbances;
}

void BoatWaterVfxSystem::AddEvent(const BoatWaterEffectEvent& event) {
    if (FrameCommandCount(foamSplats_, disturbances_, events_) >= profile_.maxFrameCommands) {
        ++stats_.droppedFrameCommands;
        return;
    }
    events_.push_back(event);
    ++stats_.emittedEvents;
}

void BoatWaterVfxSystem::EmitRunningSurface(const BoatWaterVfxInput& input, BoatWaterVfxLod lod) {
    const RigidBodyState& body = *input.body;
    const HydroDebugState& hydro = *input.hydro;
    const IWaterSurface& water = *input.water;
    if (!FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera) || HullContact(input) <= 0.01f) {
        runningFoamEmissionRemainder_ = 0.0f;
        return;
    }

    const Vec3 forward = HorizontalForward(body);
    const Vec3 right = HorizontalRight(body);
    const Vec3 pathDirection = NormalizeOr(
        ProjectOnPlane(hydro.horizontalThroughWaterVelocity, Vec3::Up()),
        forward);
    const Vec3 pathRight = NormalizeOr(Cross(Vec3::Up(), pathDirection), right);
    const float speedFoam = SmoothStep(2.4f, 16.0f, hydro.speedThroughWater);
    const float froudeForPlaning = hydro.planingLengthFroude > 0.0f
        ? hydro.planingLengthFroude
        : hydro.lengthFroude;
    const float planingBlend = Saturate(std::max(
        SmoothStep(input.params->planingStartFroude, input.params->planingFullFroude, froudeForPlaning),
        hydro.planingAreaRatio * 1.65f));
    const float displacementBlend = 1.0f - planingBlend;
    const float planingFoam = Saturate(hydro.planingAreaRatio * 1.4f + hydro.planingVentilation * 0.45f);
    const float turnFoam = SmoothStep(5.0f, 22.0f, std::abs(hydro.slipAngleDegrees));
    const float slamFoam = Saturate(Length(hydro.slammingForce) / 24000.0f);
    const float railFoam = Saturate(hydro.chineRailEngagement * 0.65f);
    const float foamIntensity = Saturate(
        (speedFoam * 0.62f + planingFoam * 0.48f + turnFoam * 0.24f + slamFoam * 0.38f + railFoam * 0.34f) *
        profile_.dynamicFoam.scale);
    if (foamIntensity <= 0.035f) {
        runningFoamEmissionRemainder_ = 0.0f;
        return;
    }

    int foamBirthSteps = 1;
    float foamBirthPeriod = 0.0f;
    if (profile_.runningFoamEmissionHz > 0.0f) {
        const float frequency = Clamp(profile_.runningFoamEmissionHz, 0.1f, 120.0f);
        foamBirthPeriod = 1.0f / frequency;
        runningFoamEmissionRemainder_ += SafeDt(input.fixedDt);
        foamBirthSteps = std::min(16, static_cast<int>(
            std::floor(runningFoamEmissionRemainder_ * frequency + 1.0e-5f)));
        runningFoamEmissionRemainder_ = std::max(
            runningFoamEmissionRemainder_ - static_cast<float>(foamBirthSteps) * foamBirthPeriod,
            0.0f);
    }
    const auto addRunningFoam = [&](const BoatFoamPatch& source) {
        for (int birth = 0; birth < foamBirthSteps; ++birth) {
            BoatFoamPatch patch = source;
            // Keep the remaining fraction across steps. Catch-up births are
            // distributed along the source's within-step travel, bounded by
            // SafeDt, instead of piling all of them at the current hull pose.
            const float birthAge = foamBirthPeriod > 0.0f
                ? runningFoamEmissionRemainder_ +
                    static_cast<float>(foamBirthSteps - 1 - birth) * foamBirthPeriod
                : 0.0f;
            patch.position += (patch.velocity - body.linearVelocity) * birthAge;
            if (birthAge > 0.0f) {
                patch.position = WaterSurfacePoint(water, patch.position, stats_.waterSampleCount);
            }
            patch.age = birthAge;
            AddFoamPatch(patch);
        }
    };

    const float hullLength = std::max(input.hullLength, 0.1f);
    const float halfBeam = std::max(input.beam * 0.5f, 0.1f);
    const float hullScale = Clamp(hullLength / 6.5f, 0.65f, 2.20f);
    const float beamLengthRatio = Clamp(input.beam / hullLength, 0.12f, 0.62f);
    const float broadHullBlend = SmoothStep(0.28f, 0.46f, beamLengthRatio);
    const float deepVBlend = SmoothStep(12.0f, 26.0f, input.params->deadriseDegrees);
    const Vec3 waterVelocity = HorizontalWaterVelocity(water, body.position, stats_.waterSampleCount);
    const Vec3 foamVelocity = waterVelocity - pathDirection * (0.18f + 0.34f * speedFoam);
    const float aftContact = AftContact(input);
    Vec3 transom = input.hullContact.valid
        ? input.hullContact.sternPositionWorld
        : body.position - forward * (hullLength * 0.58f);
    transom = WaterSurfacePoint(water, transom, stats_.waterSampleCount);

    const int transomCount = aftContact <= 0.01f ? 0 : (lod == BoatWaterVfxLod::Near ? 3 : 1);
    for (int i = 0; i < transomCount; ++i) {
        const float side = i == 0
            ? RandomSigned() * 0.18f
            : (i == 1 ? -1.0f : 1.0f) * (0.42f + 0.34f * Random01());
        if (input.hullContact.valid && i != 0 && SideContact(input, side) <= 0.01f) {
            continue;
        }
        const float sequence = static_cast<float>(i);
        Vec3 p =
            transom +
            pathRight * (side * halfBeam) -
            pathDirection * (0.22f + sequence * 0.34f + Random01() * (0.70f + speedFoam * 0.65f));
        p = WaterSurfacePoint(water, p, stats_.waterSampleCount);

        const bool centerPatch = i == 0;

        BoatFoamPatch patch;
        patch.position = p;
        patch.velocity = foamVelocity + pathRight * side * (centerPatch ? 0.06f : 0.24f + turnFoam * 0.18f);
        patch.direction = centerPatch
            ? -pathDirection
            : NormalizeOr(-pathDirection + pathRight * side * (0.28f + speedFoam * 0.12f), -pathDirection);
        patch.intensity = foamIntensity * aftContact *
            (centerPatch ? (0.26f + 0.08f * Random01()) : (0.70f + 0.20f * Random01()));
        patch.radius = Clamp(
            input.beam *
                (centerPatch
                    ? (0.14f + foamIntensity * 0.14f)
                    : (0.24f + foamIntensity * 0.28f + displacementBlend * broadHullBlend * 0.10f)),
            0.34f,
            centerPatch ? 1.05f : 1.70f);
        patch.stretch =
            ((centerPatch ? 1.35f : 1.95f) + speedFoam * (2.05f + planingBlend * 0.42f) + Random01() * 0.50f) *
            (0.82f + hullScale * 0.18f);
        patch.lifetime = 1.45f + 2.05f * patch.intensity;
        patch.kind = (!centerPatch && (planingBlend > 0.32f || railFoam > 0.08f))
            ? BoatWaterEffectKind::Chine
            : BoatWaterEffectKind::RunningSurface;
        addRunningFoam(patch);

        if (FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera)) {
            AddFoamSplat(BoatWaterFoamSplat{
                p,
                patch.direction,
                patch.radius * (1.18f + foamIntensity * 0.34f),
                patch.stretch,
                patch.intensity * (centerPatch ? 0.45f : 0.76f),
                patch.lifetime,
                BoatWaterEffectKind::RunningSurface});
        }
    }

    if (lod == BoatWaterVfxLod::Near && (speedFoam > 0.25f || turnFoam > 0.10f) && planingBlend > 0.14f) {
        for (int sideIndex = 0; sideIndex < 2; ++sideIndex) {
            const float side = sideIndex == 0 ? -1.0f : 1.0f;
            const float sideContact = SideContact(input, side);
            if (sideContact <= 0.01f) {
                continue;
            }
            const int chineCount = 1 + static_cast<int>(foamIntensity * (0.65f + planingBlend * 0.75f));
            for (int i = 0; i < chineCount; ++i) {
                Vec3 p = input.hullContact.valid
                    ? SideRoot(input, side)
                    :
                    transom +
                    forward * ((0.45f + static_cast<float>(i) * 0.48f + Random01() * 0.36f) * hullScale) -
                    pathDirection * (0.16f + Random01() * 0.42f) +
                    right * side * (halfBeam * (0.76f + 0.12f * Random01()));
                p = WaterSurfacePoint(water, p, stats_.waterSampleCount);

                BoatFoamPatch patch;
                patch.position = p;
                patch.velocity = foamVelocity + right * side * (0.18f + turnFoam * 0.48f + deepVBlend * 0.16f);
                patch.direction = NormalizeOr(-pathDirection + right * side * (0.34f + turnFoam * 0.26f), -pathDirection);
                patch.intensity = Saturate(foamIntensity * sideContact * (0.42f + planingBlend * 0.28f + turnFoam * 0.52f + speedFoam * 0.14f));
                patch.radius = Clamp(input.beam * (0.07f + foamIntensity * 0.13f + deepVBlend * 0.025f), 0.16f, 0.62f);
                patch.stretch =
                    (1.35f + speedFoam * (1.85f + planingBlend * 0.58f) + Random01() * 0.50f) *
                    (0.84f + hullScale * 0.16f);
                patch.lifetime = 1.10f + 1.45f * patch.intensity;
                patch.kind = BoatWaterEffectKind::Chine;
                if (input.hullContact.valid) {
                    // Birth at a compact wet chine root. The footprint's
                    // leading edge stays at that root rather than extending
                    // a long symmetric white ellipse under the dry bow.
                    patch.radius *= 0.55f;
                    patch.stretch = 1.15f + speedFoam * 0.75f;
                    p += patch.direction * (patch.radius * patch.stretch * 1.20f);
                    p = WaterSurfacePoint(water, p, stats_.waterSampleCount);
                    patch.position = p;
                }
                addRunningFoam(patch);

                AddFoamSplat(BoatWaterFoamSplat{
                    p,
                    patch.direction,
                    patch.radius * 1.15f,
                    patch.stretch,
                    patch.intensity,
                    patch.lifetime,
                    BoatWaterEffectKind::Chine});
            }
        }
    }

    if (aftContact > 0.01f && speedFoam > 0.28f && (lod == BoatWaterVfxLod::Near || lod == BoatWaterVfxLod::Mid)) {
        const float kelvinAngle = std::asin(1.0f / 3.0f);
        const int armCount = lod == BoatWaterVfxLod::Near ? 2 : 1;
        for (int sideIndex = 0; sideIndex < 2; ++sideIndex) {
            const float side = sideIndex == 0 ? -1.0f : 1.0f;
            const Vec3 diverging = NormalizeOr(
                -pathDirection * std::cos(kelvinAngle) +
                    right * (side * std::sin(kelvinAngle)),
                -pathDirection);
            for (int i = 0; i < armCount; ++i) {
                const float along =
                    (2.3f + static_cast<float>(i) * (2.2f + speedFoam * 1.2f) + Random01() * 0.8f) *
                    hullScale;
                Vec3 p =
                    transom +
                    diverging * along +
                    right * (side * halfBeam * (0.30f + Random01() * 0.20f));
                p = WaterSurfacePoint(water, p, stats_.waterSampleCount);

                BoatFoamPatch patch;
                patch.position = p;
                patch.velocity = waterVelocity + diverging * (0.08f + speedFoam * 0.16f);
                patch.direction = diverging;
                patch.intensity = Saturate(foamIntensity * aftContact * (0.34f + speedFoam * 0.34f + planingFoam * 0.22f + displacementBlend * 0.08f));
                patch.radius = Clamp(input.beam * (0.09f + patch.intensity * 0.16f), 0.20f, 0.76f);
                patch.stretch = (4.2f + speedFoam * 3.2f + Random01() * 1.0f) * (0.82f + hullScale * 0.18f);
                patch.lifetime = 2.60f + speedFoam * 2.00f + patch.intensity * 1.00f + (hullScale - 1.0f) * 0.55f;
                patch.kind = BoatWaterEffectKind::WakeArm;
                addRunningFoam(patch);

                AddFoamSplat(BoatWaterFoamSplat{
                    p,
                    diverging,
                    patch.radius * 1.10f,
                    patch.stretch,
                    patch.intensity,
                    patch.lifetime,
                    BoatWaterEffectKind::WakeArm});
            }
        }
    }

    if (aftContact > 0.01f && speedFoam > 0.18f && (lod == BoatWaterVfxLod::Near || lod == BoatWaterVfxLod::Mid)) {
        const float sternWaveBlend = Saturate((0.45f + displacementBlend * 0.55f + planingBlend * 0.08f) * (0.78f + broadHullBlend * 0.40f));
        if (sternWaveBlend > 0.18f) {
            const int waveCount = 1;
            for (int i = 0; i < waveCount; ++i) {
                Vec3 p =
                    transom -
                    pathDirection * ((0.9f + static_cast<float>(i) * 1.15f + Random01() * 0.40f) * hullScale) +
                    pathRight * (RandomSigned() * halfBeam * 0.16f);
                p = WaterSurfacePoint(water, p, stats_.waterSampleCount);

                BoatFoamPatch patch;
                patch.position = p;
                patch.velocity = waterVelocity - pathDirection * (0.05f + speedFoam * 0.10f);
                patch.direction = pathRight;
                patch.intensity = Saturate(foamIntensity * aftContact * sternWaveBlend * (0.30f + 0.22f * Random01()));
                patch.radius = Clamp(input.beam * (0.24f + sternWaveBlend * 0.24f), 0.36f, 1.70f);
                patch.stretch = Clamp(1.7f + hullScale * 0.92f + broadHullBlend * 1.35f, 1.6f, 4.8f);
                patch.lifetime = 1.80f + hullScale * 0.65f + displacementBlend * 0.95f + planingBlend * 0.35f;
                patch.kind = BoatWaterEffectKind::SternWave;
                addRunningFoam(patch);

                AddFoamSplat(BoatWaterFoamSplat{
                    p,
                    -pathDirection,
                    patch.radius * patch.stretch,
                    1.0f / patch.stretch,
                    patch.intensity,
                    patch.lifetime,
                    BoatWaterEffectKind::SternWave});
            }
        }
    }

    const float sprayIntensity = Saturate(
        SmoothStep(4.0f, 18.0f, hydro.speedThroughWater) * (0.54f + planingBlend * 0.34f) +
        slamFoam * 0.76f +
        railFoam * (0.34f + planingBlend * 0.48f) +
        turnFoam * 0.22f);
    if (lod == BoatWaterVfxLod::Near && sprayIntensity > 0.04f && FeatureInRange(profile_.wash, stats_.distanceToCamera)) {
        const int count = std::min(7, 2 + static_cast<int>(sprayIntensity * 5.0f));
        for (int i = 0; i < count; ++i) {
            const float side = (i % 2 == 0 ? -1.0f : 1.0f);
            const float sideContact = SideContact(input, side);
            if (sideContact <= 0.01f) {
                continue;
            }
            Vec3 p = input.hullContact.valid
                ? SideRoot(input, side)
                :
                transom +
                forward * ((0.20f + Random01() * 1.35f) * hullScale) -
                pathDirection * (0.08f + Random01() * 0.55f) +
                pathRight * side * (halfBeam * (0.62f + Random01() * 0.34f));
            p = WaterSurfacePoint(water, p, stats_.waterSampleCount, 0.08f);

            BoatSprayParticle particle;
            particle.position = p;
            particle.velocity =
                waterVelocity -
                pathDirection * (0.74f + hydro.speedThroughWater * 0.055f) +
                pathRight * side * (1.35f + turnFoam * 2.05f + planingBlend * 0.75f + Random01() * 0.70f) +
                Vec3::Up() * (0.34f + Random01() * 1.05f * sprayIntensity);
            particle.lifetime = 0.34f + 0.52f * Random01();
            particle.radius = 0.20f + 0.46f * sprayIntensity;
            particle.intensity = sprayIntensity * sideContact * 0.62f;
            particle.kind = BoatWaterEffectKind::RunningSurface;
            AddSprayParticle(particle);
        }
    }

    if (FeatureInRange(profile_.dynamicDisturbance, stats_.distanceToCamera)) {
        if (aftContact > 0.01f) {
            AddDisturbance(BoatWaterDisturbanceImpulse{
                transom,
                std::max(input.beam * (0.72f + foamIntensity * 0.45f), 0.55f),
                (0.032f + foamIntensity * 0.085f) * aftContact,
                BoatWaterEffectKind::RunningSurface});
        }
        if (lod == BoatWaterVfxLod::Near) {
            for (int sideIndex = 0; sideIndex < 2; ++sideIndex) {
                const float side = sideIndex == 0 ? -1.0f : 1.0f;
                const float sideContact = SideContact(input, side);
                if (sideContact <= 0.01f) {
                    continue;
                }
                AddDisturbance(BoatWaterDisturbanceImpulse{
                    input.hullContact.valid ? SideRoot(input, side) : transom + right * side * (halfBeam * 0.64f) + forward * 0.55f,
                    std::max(input.beam * (0.38f + foamIntensity * 0.25f), 0.40f),
                    (0.020f + foamIntensity * 0.050f) * sideContact,
                    BoatWaterEffectKind::RunningSurface});
            }
        }
    }
}

void BoatWaterVfxSystem::EmitImpactBurst(const BoatWaterVfxInput& input, BoatWaterVfxLod lod) {
    if (lod != BoatWaterVfxLod::Near && lod != BoatWaterVfxLod::Mid) {
        return;
    }
    if (!FeatureInRange(profile_.entry, stats_.distanceToCamera)) {
        return;
    }

    const RigidBodyState& body = *input.body;
    const HydroDebugState& hydro = *input.hydro;
    const IWaterSurface& water = *input.water;
    const float dt = SafeDt(input.fixedDt);
    const Vec3 forward = HorizontalForward(body);
    const Vec3 right = HorizontalRight(body);
    const Vec3 pathDirection = NormalizeOr(
        ProjectOnPlane(hydro.horizontalThroughWaterVelocity, Vec3::Up()),
        forward);
    const float speed = RunningSpeed(hydro);
    const float hullLength = std::max(input.hullLength, 0.1f);
    const float beam = std::max(input.beam, 0.1f);

    const float slamMagnitude = Length(hydro.slammingForce);
    const float slamRise = std::max(slamMagnitude - previousSlammingMagnitude_, 0.0f);
    const float wetnessRise = std::max(hydro.slammingWetnessRate - previousSlammingWetnessRate_, 0.0f);
    previousSlammingMagnitude_ = slamMagnitude;
    previousSlammingWetnessRate_ = hydro.slammingWetnessRate;

    const float speedGate = SmoothStep(8.0f, 24.0f, speed);
    const float forceEnergy = SmoothStep(900.0f, 6200.0f, slamMagnitude);
    const float wetnessEnergy = SmoothStep(0.045f, 0.26f, hydro.slammingWetnessRate);
    const float riseEnergy = std::max(
        SmoothStep(450.0f, 2800.0f, slamRise),
        SmoothStep(0.020f, 0.14f, wetnessRise));
    float impactEnergy =
        Saturate((std::max(forceEnergy * 0.82f, wetnessEnergy * 0.68f) + riseEnergy * 0.38f) * speedGate);

    forcedImpactBurstTimer_ = std::max(forcedImpactBurstTimer_ - dt, 0.0f);
    const bool forcedBurst = forcedImpactBurstTimer_ > 0.0f && forcedImpactBurstIntensity_ > 0.0f;
    if (forcedBurst) {
        impactEnergy = std::max(impactEnergy, forcedImpactBurstIntensity_);
    }

    const float planingFroude = std::max(hydro.planingLengthFroude, hydro.lengthFroude);
    const float planing = SmoothStep(0.8f, 1.2f, planingFroude);
    const float trimLoad = SmoothStep(2.0f, 7.0f, hydro.trimDegrees);
    float contact01 = 0.48f + (0.28f - 0.48f) * planing;
    const float impactContactBlend = SmoothStep(0.14f, 0.58f, impactEnergy);
    contact01 += (0.72f - contact01) * impactContactBlend;
    contact01 += 0.06f * trimLoad;
    contact01 = Clamp(contact01, 0.18f, 0.78f);
    if (input.hullContact.valid) {
        const float sideWeight = input.hullContact.port + input.hullContact.starboard;
        if (sideWeight > 0.01f) {
            const Vec3 root =
                (input.hullContact.portRootWorld * input.hullContact.port +
                 input.hullContact.starboardRootWorld * input.hullContact.starboard) / sideWeight;
            contact01 = Saturate(0.5f + Dot(root - body.position, forward) / hullLength);
        }
    }
    smoothedImpactContact01_ +=
        (contact01 - smoothedImpactContact01_) * (1.0f - std::exp(-10.0f * dt));

    const float sideBias = Clamp(
        hydro.waveLateralSlope * 2.6f + hydro.slipAngleDegrees / 24.0f,
        -0.55f,
        0.55f);
    const float incomingPort = Saturate(impactEnergy * (1.0f - sideBias * 0.85f) * SideContact(input, -1.0f));
    const float incomingStarboard = Saturate(impactEnergy * (1.0f + sideBias * 0.85f) * SideContact(input, 1.0f));
    const float decay = std::exp(-9.0f * dt);
    portImpactBurstEnergy_ = std::max(portImpactBurstEnergy_ * decay, incomingPort);
    starboardImpactBurstEnergy_ = std::max(starboardImpactBurstEnergy_ * decay, incomingStarboard);

    const float maxEnergy = std::max(portImpactBurstEnergy_, starboardImpactBurstEnergy_);
    if (maxEnergy <= 0.035f) {
        return;
    }

    const Vec3 stationCenter =
        body.position -
        forward * (hullLength * 0.50f) +
        forward * (hullLength * smoothedImpactContact01_);
    const float lodScale = lod == BoatWaterVfxLod::Near ? 1.0f : 0.42f;

    const auto emitSide = [&](float sideSign, float sideEnergy) {
        if (sideEnergy <= 0.04f || SideContact(input, sideSign) <= 0.01f) {
            return;
        }

        const Vec3 sideOut = right * sideSign;
        const Vec3 sourceRoot = input.hullContact.valid
            ? SideRoot(input, sideSign)
            : stationCenter + sideOut * (beam * (0.43f + sideEnergy * 0.06f));
        const int chineCount = std::min(24, std::max(2, static_cast<int>((4.0f + sideEnergy * 18.0f) * lodScale)));
        const int entryCount = std::min(16, std::max(1, static_cast<int>((2.0f + sideEnergy * 11.0f) * lodScale)));
        const float sheetRadius = 0.16f + sideEnergy * 0.44f;
        const float mistRadius = 0.08f + sideEnergy * 0.22f;
        const float forwardJitter = hullLength * (0.025f + sideEnergy * 0.060f);
        const float lateralBase = beam * (0.43f + sideEnergy * 0.06f);

        for (int i = 0; i < chineCount; ++i) {
            Vec3 p = input.hullContact.valid
                ? sourceRoot + sideOut * (Random01() * beam * 0.025f) - pathDirection * (Random01() * 0.12f)
                :
                stationCenter +
                sideOut * (lateralBase + Random01() * beam * 0.10f) +
                forward * (RandomSigned() * forwardJitter) -
                pathDirection * (0.08f + Random01() * 0.28f);
            p = WaterSurfacePoint(water, p, stats_.waterSampleCount, 0.055f);
            const Vec3 waterVelocity = HorizontalWaterVelocity(water, p, stats_.waterSampleCount);

            BoatSprayParticle particle;
            particle.position = p + Vec3::Up() * (0.06f + Random01() * 0.12f);
            particle.velocity =
                waterVelocity +
                sideOut * (speed * (0.24f + sideEnergy * 0.13f) + 4.0f + sideEnergy * 8.0f) +
                pathDirection * (speed * (0.035f + sideEnergy * 0.045f)) +
                Vec3::Up() * (1.25f + sideEnergy * 5.4f + Random01() * 1.2f);
            particle.lifetime = 0.42f + sideEnergy * 0.42f + Random01() * 0.18f;
            particle.radius = sheetRadius * (0.72f + Random01() * 0.54f);
            particle.intensity = Saturate(sideEnergy * (0.74f + Random01() * 0.36f));
            particle.kind = BoatWaterEffectKind::Chine;
            AddSprayParticle(particle);
        }

        for (int i = 0; i < entryCount; ++i) {
            Vec3 p = input.hullContact.valid
                ? sourceRoot + sideOut * (Random01() * beam * 0.04f) - pathDirection * (Random01() * 0.18f)
                :
                stationCenter +
                sideOut * (lateralBase * (0.90f + Random01() * 0.32f)) +
                forward * (RandomSigned() * forwardJitter * 1.25f) -
                pathDirection * (0.12f + Random01() * 0.42f);
            p = WaterSurfacePoint(water, p, stats_.waterSampleCount, 0.075f);
            const Vec3 waterVelocity = HorizontalWaterVelocity(water, p, stats_.waterSampleCount);

            BoatSprayParticle particle;
            particle.position = p + Vec3::Up() * (0.10f + Random01() * 0.22f);
            particle.velocity =
                waterVelocity +
                sideOut * (speed * (0.14f + sideEnergy * 0.08f) + 2.2f + sideEnergy * 4.2f) +
                pathDirection * (speed * 0.018f) +
                Vec3::Up() * (2.0f + sideEnergy * 6.4f + Random01() * 1.8f);
            particle.lifetime = 0.30f + sideEnergy * 0.34f + Random01() * 0.16f;
            particle.radius = mistRadius * (0.70f + Random01() * 0.60f);
            particle.intensity = Saturate(sideEnergy * (0.54f + Random01() * 0.34f));
            particle.kind = BoatWaterEffectKind::Entry;
            AddSprayParticle(particle);
        }

        if (FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera)) {
            const Vec3 foamPoint = WaterSurfacePoint(
                water,
                sourceRoot - pathDirection * (0.18f + sideEnergy * 0.42f),
                stats_.waterSampleCount,
                0.030f);
            AddFoamSplat(BoatWaterFoamSplat{
                foamPoint,
                NormalizeOr(sideOut * 0.72f + pathDirection * 0.28f, sideOut),
                beam * (0.10f + sideEnergy * 0.16f),
                1.2f + sideEnergy * 2.2f,
                sideEnergy * 0.52f,
                1.0f + sideEnergy * 1.2f,
                BoatWaterEffectKind::Chine});
        }
        if (FeatureInRange(profile_.dynamicDisturbance, stats_.distanceToCamera)) {
            const Vec3 disturbancePoint = WaterSurfacePoint(
                water,
                sourceRoot,
                stats_.waterSampleCount,
                0.0f);
            AddDisturbance(BoatWaterDisturbanceImpulse{
                disturbancePoint,
                beam * (0.18f + sideEnergy * 0.24f),
                0.020f + sideEnergy * 0.080f,
                BoatWaterEffectKind::Entry});
        }
    };

    emitSide(-1.0f, portImpactBurstEnergy_);
    emitSide(1.0f, starboardImpactBurstEnergy_);
}

void BoatWaterVfxSystem::EmitBowImpact(const BoatWaterVfxInput& input, BoatWaterVfxLod lod) {
    if (!FeatureInRange(profile_.bow, stats_.distanceToCamera)) {
        return;
    }

    const RigidBodyState& body = *input.body;
    const HydroDebugState& hydro = *input.hydro;
    const BoatHydroParams& params = *input.params;
    const IWaterSurface& water = *input.water;
    BowImpactVisualCue cue =
        ComputeBowImpactVisualCue(body, hydro, params, input.hullLength);
    const float foreContact = input.hullContact.valid ? Saturate(input.hullContact.fore) : HullContact(input);
    cue.intensity *= foreContact;
    cue.surfaceFoamIntensity *= foreContact;
    cue.airborneSprayIntensity *= foreContact;
    if (input.hullContact.valid) {
        cue.originWorld = input.hullContact.bowPositionWorld;
    }
    const float intensity = Saturate(cue.intensity * profile_.bow.scale);
    if (intensity <= 0.025f) {
        return;
    }

    Vec3 origin = WaterSurfacePoint(water, cue.originWorld, stats_.waterSampleCount, 0.055f);
    const Vec3 waterVelocity = HorizontalWaterVelocity(water, origin, stats_.waterSampleCount);
    const Vec3 baseVelocity =
        waterVelocity -
        cue.directionWorld * (1.0f + hydro.speedThroughWater * 0.14f) +
        Vec3::Up() * (0.35f + cue.airborneSprayIntensity * 0.85f);

    AddEvent(BoatWaterEffectEvent{BoatWaterEffectKind::Bow, origin, cue.directionWorld, intensity});

    if (cue.surfaceFoamIntensity > 0.04f) {
        const int foamCount = lod == BoatWaterVfxLod::Near
            ? std::min(4, 1 + static_cast<int>(cue.surfaceFoamIntensity * 3.0f))
            : 1;
        for (int i = 0; i < foamCount; ++i) {
            const float side = RandomSigned();
            Vec3 p =
                origin -
                cue.directionWorld * (0.10f + Random01() * 0.95f) +
                cue.rightWorld * side * cue.plumeWidth * (0.18f + 0.65f * Random01());
            p = WaterSurfacePoint(water, p, stats_.waterSampleCount);

            BoatFoamPatch patch;
            patch.position = p;
            patch.velocity = waterVelocity - cue.directionWorld * (0.08f + hydro.speedThroughWater * 0.035f);
            patch.direction = cue.directionWorld + cue.rightWorld * side * 0.25f;
            patch.intensity = Saturate(cue.surfaceFoamIntensity * profile_.bow.scale);
            patch.radius = cue.foamRadius;
            patch.stretch = cue.foamStretch;
            patch.lifetime = 1.8f + 2.2f * patch.intensity;
            patch.kind = BoatWaterEffectKind::Bow;
            AddFoamPatch(patch);
            if (FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera)) {
                AddFoamSplat(BoatWaterFoamSplat{
                    p,
                    patch.direction,
                    patch.radius,
                    patch.stretch,
                    patch.intensity,
                    patch.lifetime,
                    BoatWaterEffectKind::Bow});
            }
        }
    }

    if (lod == BoatWaterVfxLod::Near && cue.airborneSprayIntensity > 0.04f) {
        const int sprayCount = std::min(9, 1 + static_cast<int>(cue.airborneSprayIntensity * 8.0f));
        for (int i = 0; i < sprayCount; ++i) {
            const float side = (i % 2 == 0 ? -1.0f : 1.0f);
            Vec3 p = input.hullContact.valid
                ? origin - cue.directionWorld * (Random01() * 0.12f) + cue.rightWorld * side * (Random01() * 0.08f)
                : origin + cue.directionWorld * (0.15f + Random01() * 1.05f) +
                    cue.rightWorld * side * (0.18f + Random01() * cue.plumeWidth);
            p = WaterSurfacePoint(water, p, stats_.waterSampleCount, 0.06f);

            BoatSprayParticle particle;
            particle.position = p;
            particle.velocity =
                baseVelocity +
                cue.rightWorld * side * (0.55f + cue.airborneSprayIntensity * 2.20f) +
                cue.directionWorld * (0.25f + intensity * 0.40f);
            particle.lifetime = 0.48f + 0.70f * Random01();
            particle.radius = 0.16f + 0.34f * cue.airborneSprayIntensity;
            particle.intensity = cue.airborneSprayIntensity;
            particle.kind = BoatWaterEffectKind::Bow;
            AddSprayParticle(particle);
        }
    }

    if (FeatureInRange(profile_.dynamicDisturbance, stats_.distanceToCamera)) {
        AddDisturbance(BoatWaterDisturbanceImpulse{
            origin,
            std::max(params.beam * (0.55f + intensity * 0.55f), 0.45f),
            0.025f + intensity * 0.10f,
            BoatWaterEffectKind::Bow});
    }
}

void BoatWaterVfxSystem::EmitPropWash(const BoatWaterVfxInput& input, BoatWaterVfxLod lod) {
    if (!FeatureInRange(profile_.propeller, stats_.distanceToCamera) || input.hydro->propellerSubmersion <= 0.01f) {
        return;
    }

    const RigidBodyState& body = *input.body;
    const HydroDebugState& hydro = *input.hydro;
    const BoatHydroParams& params = *input.params;
    const IWaterSurface& water = *input.water;
    const PropWashVisualCue cue =
        ComputePropWashVisualCue(body, hydro, params, input.hullLength);
    const float intensity = Saturate(cue.intensity * profile_.propeller.scale);
    if (intensity <= 0.025f) {
        return;
    }

    AddEvent(BoatWaterEffectEvent{BoatWaterEffectKind::Propeller, cue.originWorld, cue.directionWorld, intensity});
    const std::size_t driveCount = std::max<std::size_t>(cue.driveCount, 1u);
    for (std::size_t driveIndex = 0; driveIndex < driveCount; ++driveIndex) {
        const float driveSide =
            driveCount == 2
                ? (driveIndex == 0 ? -0.5f : 0.5f)
                : 0.0f;
        Vec3 propOrigin = cue.originWorld + cue.rightWorld * (driveSide * cue.driveSeparation);
        propOrigin = WaterSurfacePoint(water, propOrigin, stats_.waterSampleCount, 0.035f);
        const Vec3 waterVelocity = HorizontalWaterVelocity(water, propOrigin, stats_.waterSampleCount);

        if (cue.surfaceFoamIntensity > 0.03f) {
            Vec3 p =
                propOrigin +
                cue.directionWorld * (0.18f + Random01() * (0.70f + intensity * 0.75f)) +
                cue.rightWorld * (RandomSigned() * cue.jetRadius * 0.48f);
            p = WaterSurfacePoint(water, p, stats_.waterSampleCount);

            BoatFoamPatch patch;
            patch.position = p;
            patch.velocity = waterVelocity + cue.directionWorld * (0.16f + cue.washSpeed * 0.08f);
            patch.direction = cue.directionWorld;
            patch.intensity = Saturate(cue.surfaceFoamIntensity * profile_.propeller.scale);
            patch.radius = cue.jetRadius * (0.22f + cue.surfaceFoamIntensity * 0.36f);
            patch.stretch = cue.foamStretch;
            patch.lifetime = 1.6f + 2.0f * patch.intensity;
            patch.kind = BoatWaterEffectKind::Propeller;
            AddFoamPatch(patch);
            if (FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera)) {
                AddFoamSplat(BoatWaterFoamSplat{
                    p,
                    patch.direction,
                    patch.radius,
                    patch.stretch,
                    patch.intensity,
                    patch.lifetime,
                    BoatWaterEffectKind::Propeller});
            }
        }

        if (lod == BoatWaterVfxLod::Near && cue.airborneSprayIntensity > 0.04f) {
            const int count = std::min(3, 1 + static_cast<int>(cue.airborneSprayIntensity * 3.0f));
            for (int i = 0; i < count; ++i) {
                Vec3 p =
                    propOrigin +
                    cue.directionWorld * (0.35f + Random01() * 0.95f) +
                    cue.rightWorld * (RandomSigned() * cue.jetRadius * 0.34f);
                p = WaterSurfacePoint(water, p, stats_.waterSampleCount, 0.08f);

                BoatSprayParticle particle;
                particle.position = p;
                particle.velocity =
                    waterVelocity +
                    cue.directionWorld * (1.8f + cue.washSpeed * 0.35f) +
                    cue.rightWorld * (RandomSigned() * cue.washSpeed * 0.08f) +
                    Vec3::Up() * (0.65f + cue.airborneSprayIntensity * 2.20f);
                particle.lifetime = 0.45f + 0.70f * Random01();
                particle.radius = 0.13f + 0.32f * cue.airborneSprayIntensity;
                particle.intensity = cue.airborneSprayIntensity;
                particle.kind = BoatWaterEffectKind::Propeller;
                AddSprayParticle(particle);
            }
        }

        if (FeatureInRange(profile_.dynamicDisturbance, stats_.distanceToCamera)) {
            AddDisturbance(BoatWaterDisturbanceImpulse{
                propOrigin,
                std::max(cue.jetRadius * (0.9f + intensity), 0.35f),
                0.018f + intensity * 0.060f,
                BoatWaterEffectKind::Propeller});
        }
    }
}

void BoatWaterVfxSystem::EmitEntryExitEvents(const BoatWaterVfxInput& input, BoatWaterVfxLod lod) {
    const RigidBodyState& body = *input.body;
    const BoatHydroParams& params = *input.params;
    const IWaterSurface& water = *input.water;
    const Vec3 forward = HorizontalForward(body);
    const Vec3 right = HorizontalRight(body);
    const float length = std::max(input.hullLength, 0.1f);
    const float beam = std::max(input.beam, 0.1f);
    const float speedBlend = SmoothStep(1.5f, 14.0f, RunningSpeed(*input.hydro));

    const std::array<Vec3, kProbeCount> localProbes{{
        Vec3(-beam * 0.42f, 0.0f, length * 0.46f),
        Vec3(beam * 0.42f, 0.0f, length * 0.46f),
        Vec3(-beam * 0.38f, 0.0f, -length * 0.46f),
        Vec3(beam * 0.38f, 0.0f, -length * 0.46f),
        params.propellerLocalPosition,
        Vec3(0.0f, 0.0f, length * 0.04f),
    }};

    const std::array<Vec3, 4> contactPoints{{
        input.hullContact.portRootWorld,
        input.hullContact.starboardRootWorld,
        input.hullContact.sternPositionWorld,
        input.hullContact.bowPositionWorld,
    }};
    const std::array<float, 4> contactWeights{{
        input.hullContact.port,
        input.hullContact.starboard,
        input.hullContact.aft,
        input.hullContact.fore,
    }};
    const std::size_t probeCount = input.hullContact.valid ? contactPoints.size() : localProbes.size();
    for (std::size_t i = 0; i < probeCount; ++i) {
        Vec3 p = input.hullContact.valid ? contactPoints[i] : TransformPoint(body, localProbes[i]);
        WaterSample sample = water.Sample(p);
        ++stats_.waterSampleCount;
        const float depth = input.hullContact.valid ? Saturate(contactWeights[i]) : sample.height - p.y;
        const bool hadPrevious = previousProbeValid_[i] != 0u;
        const bool wasWet = (previousProbeValid_[i] & 2u) != 0u;
        const float previousDepth = previousProbeDepths_[i];
        const float enterThreshold = input.hullContact.valid ? 0.12f : 0.08f;
        const float exitThreshold = input.hullContact.valid ? 0.04f : 0.02f;
        const bool isWet = depth > (wasWet ? exitThreshold : enterThreshold);
        const Vec3 previousPosition = previousProbePositions_[i];
        previousProbeDepths_[i] = depth;
        previousProbeValid_[i] = 1u | (isWet ? 2u : 0u);
        if (isWet || !hadPrevious) {
            previousProbePositions_[i] = p;
        }
        if (!hadPrevious) {
            continue;
        }

        const bool entered = !wasWet && isWet;
        const bool exited = wasWet && !isWet;
        if (!entered && !exited) {
            continue;
        }
        if (input.hullContact.valid && exited) {
            // A dry root has no valid current position. Release at the last
            // wet location rather than projecting the root's zero value.
            p = previousPosition;
            sample = water.Sample(p);
            ++stats_.waterSampleCount;
        }

        const BoatWaterEffectKind kind = entered ? BoatWaterEffectKind::Entry : BoatWaterEffectKind::Exit;
        const BoatWaterVfxFeatureProfile& feature = entered ? profile_.entry : profile_.exit;
        if (!FeatureInRange(feature, stats_.distanceToCamera)) {
            continue;
        }

        p.y = sample.height + 0.045f;
        const float intensity = Saturate((0.35f + std::abs(depth - previousDepth) * 1.8f + speedBlend * 0.45f) * feature.scale);
        const Vec3 direction = entered ? forward : -forward;
        AddEvent(BoatWaterEffectEvent{kind, p, direction, intensity});

        if (FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera)) {
            AddFoamSplat(BoatWaterFoamSplat{
                p,
                direction + right * (i % 2 == 0 ? -0.18f : 0.18f),
                0.20f + intensity * beam * 0.22f,
                1.0f + intensity * 1.4f,
                intensity,
                1.6f + intensity * 1.8f,
                kind});
        }
        if (FeatureInRange(profile_.dynamicDisturbance, stats_.distanceToCamera)) {
            AddDisturbance(BoatWaterDisturbanceImpulse{
                p,
                0.35f + intensity * beam * 0.35f,
                (entered ? 0.025f : -0.018f) + intensity * (entered ? 0.070f : -0.025f),
                kind});
        }

        BoatFoamPatch patch;
        patch.position = p;
        patch.velocity = ProjectOnPlane(sample.velocity, Vec3::Up()) - direction * (0.05f + speedBlend * 0.25f);
        patch.direction = direction;
        patch.intensity = intensity;
        patch.radius = 0.14f + intensity * 0.28f;
        patch.stretch = 1.0f + intensity * 1.6f;
        patch.lifetime = 1.3f + intensity * 2.0f;
        patch.kind = kind;
        AddFoamPatch(patch);

        if (lod == BoatWaterVfxLod::Near && entered && intensity > 0.35f) {
            BoatSprayParticle particle;
            particle.position = p + Vec3::Up() * 0.08f;
            particle.velocity =
                ProjectOnPlane(sample.velocity, Vec3::Up()) -
                direction * (0.7f + speedBlend * 1.6f) +
                Vec3::Up() * (1.1f + intensity * 2.2f);
            particle.lifetime = 0.5f + intensity * 0.5f;
            particle.radius = 0.14f + intensity * 0.22f;
            particle.intensity = intensity;
            particle.kind = kind;
            AddSprayParticle(particle);
        }
    }
}

void BoatWaterVfxSystem::EmitWakeRipples(const BoatWaterVfxInput& input, BoatWaterVfxLod lod) {
    if (!FeatureInRange(profile_.ripple, stats_.distanceToCamera)) {
        return;
    }

    const RigidBodyState& body = *input.body;
    const HydroDebugState& hydro = *input.hydro;
    const IWaterSurface& water = *input.water;
    const Vec3 forward = HorizontalForward(body);
    const Vec3 stern = input.hullContact.valid
        ? input.hullContact.sternPositionWorld
        : body.position - forward * (std::max(input.hullLength, 0.1f) * 0.50f);
    const float speed = RunningSpeed(hydro);
    int emitted = 0;

    if (input.wakeSurface) {
        for (const WakePulse& wake : input.wakeSurface->GetWakePulses()) {
            if (emitted >= (lod == BoatWaterVfxLod::Near ? 8 : 4)) {
                break;
            }
            if (wake.age > std::max(input.fixedDt * 1.6f, 0.08f) ||
                wake.amplitude <= 0.008f ||
                wake.lifetime <= 0.0f) {
                continue;
            }

            const float intensity = Saturate(
                SmoothStep(0.012f, 0.100f, wake.amplitude) *
                profile_.ripple.scale *
                (1.0f - SmoothStep(wake.lifetime * 0.65f, wake.lifetime, wake.age)));
            if (intensity <= 0.02f) {
                continue;
            }

            Vec3 p = WaterSurfacePoint(water, wake.origin, stats_.waterSampleCount, 0.018f);
            BoatRipplePatch ripple;
            ripple.position = p;
            ripple.velocity = HorizontalWaterVelocity(water, p, stats_.waterSampleCount) * 0.24f;
            ripple.direction = NormalizeOr(ProjectOnPlane(wake.direction, Vec3::Up()), -forward);
            ripple.intensity = intensity;
            ripple.radius = std::max(wake.halfWidth * 0.58f, 0.38f);
            ripple.lifetime = Clamp(wake.lifetime * 0.34f, 1.8f, 5.2f);
            ripple.rotationRadians = Random01() * 2.0f * Pi;
            ripple.kind = BoatWaterEffectKind::WakeRipple;
            AddRipplePatch(ripple);
            AddEvent(BoatWaterEffectEvent{BoatWaterEffectKind::WakeRipple, p, ripple.direction, intensity});
            if (FeatureInRange(profile_.dynamicFoam, stats_.distanceToCamera)) {
                AddFoamSplat(BoatWaterFoamSplat{
                    p,
                    ripple.direction,
                    ripple.radius * 0.40f,
                    1.7f + intensity * 1.05f,
                    intensity * 0.42f,
                    ripple.lifetime,
                    BoatWaterEffectKind::WakeRipple});
            }
            if (FeatureInRange(profile_.dynamicDisturbance, stats_.distanceToCamera)) {
                AddDisturbance(BoatWaterDisturbanceImpulse{
                    p,
                    std::max(ripple.radius * 1.00f, 0.38f),
                    wake.amplitude * (0.32f + intensity * 0.30f),
                    BoatWaterEffectKind::WakeRipple});
            }
            ++emitted;
        }
    }

    if (emitted == 0 && speed > 2.0f && AftContact(input) > 0.01f) {
        const float spacing = lod == BoatWaterVfxLod::Near ? 1.7f : 2.8f;
        if (!hasLastFallbackRippleStern_ ||
            Length(ProjectOnPlane(stern - lastFallbackRippleStern_, Vec3::Up())) >= spacing) {
            Vec3 p = WaterSurfacePoint(water, stern, stats_.waterSampleCount, 0.018f);
            BoatRipplePatch ripple;
            ripple.position = p;
            ripple.velocity = HorizontalWaterVelocity(water, p, stats_.waterSampleCount) * 0.22f;
            ripple.direction = -forward;
            ripple.intensity = Saturate(SmoothStep(2.0f, 18.0f, speed) * profile_.ripple.scale);
            ripple.radius = std::max(input.beam * 0.42f, 0.42f);
            ripple.lifetime = 2.8f + ripple.intensity * 2.6f;
            ripple.rotationRadians = Random01() * 2.0f * Pi;
            ripple.kind = BoatWaterEffectKind::WakeRipple;
            AddRipplePatch(ripple);
            AddEvent(BoatWaterEffectEvent{BoatWaterEffectKind::WakeRipple, p, -forward, ripple.intensity});
            lastFallbackRippleStern_ = stern;
            hasLastFallbackRippleStern_ = true;
        }
    } else if (speed <= 2.0f || AftContact(input) <= 0.01f) {
        hasLastFallbackRippleStern_ = false;
    }
}

void BoatWaterVfxSystem::EmitLowLodWake(const BoatWaterVfxInput& input) {
    if (!FeatureInRange(profile_.lowLodWake, stats_.distanceToCamera) ||
        stats_.distanceToCamera < std::max(profile_.lowLodWakeStartRange, 0.0f)) {
        return;
    }

    const RigidBodyState& body = *input.body;
    const HydroDebugState& hydro = *input.hydro;
    const Vec3 forward = HorizontalForward(body);
    const float speed = RunningSpeed(hydro);
    const float speedBlend = FeatureBlend(profile_.lowLodWake, speed);
    const float wetBlend = input.hullContact.valid
        ? AftContact(input)
        : SmoothStep(0.10f, 1.2f, hydro.submergedArea);
    const float intensity = Saturate(speedBlend * wetBlend);
    if (intensity <= 0.02f) {
        return;
    }

    lowLodWake_.active = true;
    lowLodWake_.origin = input.hullContact.valid
        ? input.hullContact.sternPositionWorld
        : body.position - forward * (std::max(input.hullLength, 0.1f) * 0.50f);
    lowLodWake_.direction = -forward;
    lowLodWake_.intensity = intensity;
    lowLodWake_.speed = speed;
    lowLodWake_.distanceToCamera = stats_.distanceToCamera;
    AddEvent(BoatWaterEffectEvent{
        BoatWaterEffectKind::LowLodWake,
        lowLodWake_.origin,
        lowLodWake_.direction,
        intensity});
}

void BoatWaterVfxSystem::UpdateStats() {
    stats_.activeFoamPatchCount = foamPatches_.size();
    stats_.activeSprayParticleCount = sprayParticles_.size();
    stats_.activeRipplePatchCount = ripplePatches_.size();
    stats_.activeChineSprayParticleCount = static_cast<std::size_t>(std::count_if(
        sprayParticles_.begin(),
        sprayParticles_.end(),
        [](const BoatSprayParticle& particle) {
            return particle.kind == BoatWaterEffectKind::Chine;
        }));
    stats_.activeEntrySprayParticleCount = static_cast<std::size_t>(std::count_if(
        sprayParticles_.begin(),
        sprayParticles_.end(),
        [](const BoatSprayParticle& particle) {
            return particle.kind == BoatWaterEffectKind::Entry;
        }));
    stats_.foamSplatCommandCount = foamSplats_.size();
    stats_.disturbanceCommandCount = disturbances_.size();
    stats_.eventCommandCount = events_.size();
    stats_.commandCount = FrameCommandCount(foamSplats_, disturbances_, events_);
    stats_.portImpactBurstEnergy = portImpactBurstEnergy_;
    stats_.starboardImpactBurstEnergy = starboardImpactBurstEnergy_;
    stats_.impactContact01 = smoothedImpactContact01_;
    stats_.forcedImpactBurstActive = forcedImpactBurstTimer_ > 0.0f;
    stats_.budgetPressure = std::max({
        BudgetPressure(stats_.activeFoamPatchCount, profile_.maxFoamPatches),
        BudgetPressure(stats_.activeSprayParticleCount, profile_.maxSprayParticles),
        BudgetPressure(stats_.activeRipplePatchCount, profile_.maxRipplePatches),
        BudgetPressure(stats_.commandCount, profile_.maxFrameCommands),
    });
}

} // namespace BoatPhysics
