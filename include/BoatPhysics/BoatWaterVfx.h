#pragma once

#include "BoatPhysics/BoatHydroController.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace BoatPhysics {

enum class BoatWaterSurfaceKind {
    Unknown,
    OpenOcean,
    River,
    Lake,
    Pool,
};

enum class BoatWaterVfxLod {
    Disabled,
    Near,
    Mid,
    Low,
    Far,
};

enum class BoatWaterEffectKind {
    Bow,
    Wash,
    Propeller,
    Entry,
    Exit,
    WakeRipple,
    LowLodWake,
    RunningSurface,
    Chine,
    WakeArm,
    SternWave,
    WaveCrest,
};

struct BoatWaterSurfaceContext {
    BoatWaterSurfaceKind kind = BoatWaterSurfaceKind::Unknown;
    Vec3 flowVelocity = Vec3::Zero();
};

struct BoatWaterVfxFeatureProfile {
    bool enabled = true;
    float range = 90.0f;
    float scale = 1.0f;
    float evolutionMin = 0.0f;
    float evolutionMax = 1.0f;
};

struct BoatWaterVfxProfile {
    float nearDetailedRange = 90.0f;
    float midDetailedRange = 220.0f;
    float farRange = 400.0f;
    float lowLodWakeStartRange = 40.0f;

    std::size_t maxFoamPatches = 384;
    std::size_t maxSprayParticles = 512;
    std::size_t maxSpraySheets = 48;
    std::size_t maxRipplePatches = 192;
    std::size_t maxFrameCommands = 256;

    BoatWaterVfxFeatureProfile bow{true, 90.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile wash{true, 90.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile propeller{true, 90.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile entry{true, 90.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile exit{true, 90.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile ripple{true, 220.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile dynamicFoam{true, 220.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile dynamicDisturbance{true, 220.0f, 1.0f, 0.0f, 1.0f};
    BoatWaterVfxFeatureProfile lowLodWake{true, 400.0f, 1.0f, 0.0f, 10.0f};
};

struct BoatFoamPatch {
    Vec3 position = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
    Vec3 direction = Vec3::Forward();
    float age = 0.0f;
    float lifetime = 3.0f;
    float radius = 0.6f;
    float stretch = 1.0f;
    float intensity = 1.0f;
    BoatWaterEffectKind kind = BoatWaterEffectKind::RunningSurface;
};

struct BoatSprayParticle {
    Vec3 position = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
    float age = 0.0f;
    float lifetime = 1.0f;
    float radius = 0.18f;
    float intensity = 1.0f;
    BoatWaterEffectKind kind = BoatWaterEffectKind::RunningSurface;
};

struct BoatSpraySheet {
    Vec3 position = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
    Vec3 pathDirection = Vec3::Forward();
    Vec3 sideDirection = Vec3::Right();
    float age = 0.0f;
    float lifetime = 0.65f;
    float length = 2.0f;
    float width = 1.0f;
    float height = 1.0f;
    float intensity = 1.0f;
    BoatWaterEffectKind kind = BoatWaterEffectKind::Entry;
};

struct BoatRipplePatch {
    Vec3 position = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
    Vec3 direction = Vec3::Forward();
    float age = 0.0f;
    float lifetime = 3.5f;
    float radius = 1.0f;
    float intensity = 1.0f;
    float rotationRadians = 0.0f;
    BoatWaterEffectKind kind = BoatWaterEffectKind::WakeRipple;
};

struct BoatLowLodWakeState {
    bool active = false;
    Vec3 origin = Vec3::Zero();
    Vec3 direction = Vec3::Forward();
    float intensity = 0.0f;
    float speed = 0.0f;
    float distanceToCamera = 0.0f;
};

struct BoatWaterFoamSplat {
    Vec3 position = Vec3::Zero();
    Vec3 direction = Vec3::Forward();
    float radius = 0.5f;
    float stretch = 1.0f;
    float intensity = 1.0f;
    float lifetimeHint = 2.0f;
    BoatWaterEffectKind kind = BoatWaterEffectKind::RunningSurface;
};

struct BoatWaterDisturbanceImpulse {
    Vec3 position = Vec3::Zero();
    float radius = 0.8f;
    float strength = 0.05f;
    BoatWaterEffectKind kind = BoatWaterEffectKind::RunningSurface;
};

struct BoatWaterEffectEvent {
    BoatWaterEffectKind kind = BoatWaterEffectKind::RunningSurface;
    Vec3 position = Vec3::Zero();
    Vec3 direction = Vec3::Forward();
    float intensity = 0.0f;
};

struct BoatWaterVfxStats {
    BoatWaterVfxLod lod = BoatWaterVfxLod::Disabled;
    std::size_t activeFoamPatchCount = 0;
    std::size_t activeSprayParticleCount = 0;
    std::size_t activeSpraySheetCount = 0;
    std::size_t activeRipplePatchCount = 0;
    std::size_t foamSplatCommandCount = 0;
    std::size_t disturbanceCommandCount = 0;
    std::size_t eventCommandCount = 0;
    std::size_t commandCount = 0;
    std::size_t waterSampleCount = 0;
    std::size_t emittedFoamPatches = 0;
    std::size_t emittedSprayParticles = 0;
    std::size_t emittedSpraySheets = 0;
    std::size_t emittedRipplePatches = 0;
    std::size_t emittedFoamSplats = 0;
    std::size_t emittedDisturbances = 0;
    std::size_t emittedEvents = 0;
    std::size_t activeChineSprayParticleCount = 0;
    std::size_t activeEntrySprayParticleCount = 0;
    std::size_t droppedFoamPatches = 0;
    std::size_t droppedSprayParticles = 0;
    std::size_t droppedSpraySheets = 0;
    std::size_t droppedRipplePatches = 0;
    std::size_t droppedFrameCommands = 0;
    float budgetPressure = 0.0f;
    float distanceToCamera = 0.0f;
    float portImpactBurstEnergy = 0.0f;
    float starboardImpactBurstEnergy = 0.0f;
    float impactContact01 = 0.0f;
    bool forcedImpactBurstActive = false;
};

struct BoatWaterVfxInput {
    const RigidBodyState* body = nullptr;
    const HydroDebugState* hydro = nullptr;
    const BoatHydroParams* params = nullptr;
    const IWaterSurface* water = nullptr;
    const OpenWaterWaveSurface* wakeSurface = nullptr;
    Vec3 cameraPosition = Vec3::Zero();
    float fixedDt = 1.0f / 60.0f;
    float timeSeconds = 0.0f;
    float hullLength = 6.0f;
    float beam = 2.2f;
    bool visible = true;
    BoatWaterSurfaceContext surfaceContext;
};

class BoatWaterVfxSystem {
public:
    explicit BoatWaterVfxSystem(const BoatWaterVfxProfile& profile = BoatWaterVfxProfile());

    void SetProfile(const BoatWaterVfxProfile& profile);
    const BoatWaterVfxProfile& GetProfile() const { return profile_; }

    void Reset();
    void Update(const BoatWaterVfxInput& input);

    const std::vector<BoatFoamPatch>& GetFoamPatches() const { return foamPatches_; }
    const std::vector<BoatSprayParticle>& GetSprayParticles() const { return sprayParticles_; }
    const std::vector<BoatSpraySheet>& GetSpraySheets() const { return spraySheets_; }
    const std::vector<BoatRipplePatch>& GetRipplePatches() const { return ripplePatches_; }
    const std::vector<BoatWaterFoamSplat>& GetFoamSplats() const { return foamSplats_; }
    const std::vector<BoatWaterDisturbanceImpulse>& GetDisturbanceImpulses() const { return disturbances_; }
    const std::vector<BoatWaterEffectEvent>& GetEvents() const { return events_; }
    const BoatLowLodWakeState& GetLowLodWakeState() const { return lowLodWake_; }
    const BoatWaterVfxStats& GetStats() const { return stats_; }

    void EmitExternalSpray(const BoatSprayParticle& particle);
    void TriggerDebugImpactBurst(float intensity = 1.0f, float durationSeconds = 0.35f);

private:
    static constexpr std::size_t kProbeCount = 6;

    void ReserveForProfile();
    void ClearFrameCommands();
    void AgePersistentState(const BoatWaterVfxInput& input, float dt);
    BoatWaterVfxLod ResolveLod(const BoatWaterVfxInput& input) const;

    float Random01();
    float RandomSigned();

    void AddFoamPatch(const BoatFoamPatch& patch);
    void AddSprayParticle(const BoatSprayParticle& particle);
    void AddSpraySheet(const BoatSpraySheet& sheet);
    void AddRipplePatch(const BoatRipplePatch& patch);
    void AddFoamSplat(const BoatWaterFoamSplat& splat);
    void AddDisturbance(const BoatWaterDisturbanceImpulse& impulse);
    void AddEvent(const BoatWaterEffectEvent& event);

    void EmitRunningSurface(const BoatWaterVfxInput& input, BoatWaterVfxLod lod);
    void EmitImpactBurst(const BoatWaterVfxInput& input, BoatWaterVfxLod lod);
    void EmitBowImpact(const BoatWaterVfxInput& input, BoatWaterVfxLod lod);
    void EmitPropWash(const BoatWaterVfxInput& input, BoatWaterVfxLod lod);
    void EmitEntryExitEvents(const BoatWaterVfxInput& input, BoatWaterVfxLod lod);
    void EmitWakeRipples(const BoatWaterVfxInput& input, BoatWaterVfxLod lod);
    void EmitLowLodWake(const BoatWaterVfxInput& input);
    void UpdateStats();

    BoatWaterVfxProfile profile_;
    std::vector<BoatFoamPatch> foamPatches_;
    std::vector<BoatSprayParticle> sprayParticles_;
    std::vector<BoatSpraySheet> spraySheets_;
    std::vector<BoatRipplePatch> ripplePatches_;
    std::vector<BoatWaterFoamSplat> foamSplats_;
    std::vector<BoatWaterDisturbanceImpulse> disturbances_;
    std::vector<BoatWaterEffectEvent> events_;
    BoatLowLodWakeState lowLodWake_;
    BoatWaterVfxStats stats_;
    std::array<float, kProbeCount> previousProbeDepths_{};
    std::array<std::uint8_t, kProbeCount> previousProbeValid_{};
    Vec3 lastFallbackRippleStern_ = Vec3::Zero();
    bool hasLastFallbackRippleStern_ = false;
    float previousSlammingMagnitude_ = 0.0f;
    float previousSlammingWetnessRate_ = 0.0f;
    float smoothedImpactContact01_ = 0.36f;
    float portImpactBurstEnergy_ = 0.0f;
    float starboardImpactBurstEnergy_ = 0.0f;
    float forcedImpactBurstTimer_ = 0.0f;
    float forcedImpactBurstIntensity_ = 0.0f;
    std::uint32_t rngState_ = 0xA511E9B3u;
};

} // namespace BoatPhysics
