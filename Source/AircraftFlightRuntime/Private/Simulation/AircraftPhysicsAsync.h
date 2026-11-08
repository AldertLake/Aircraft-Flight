// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/AircraftControlLawRecreation.h"
#include "Controls/AircraftControlLawLifetime.h"

#include <atomic>

#include "Simulation/AircraftPhysicsTypes.h"
#include "Controls/AircraftControlLawHost.h"
#include "LandingGear/AircraftGearSimulation.h"
#include "Damage/AircraftDamageTransport.h"
#include "Chaos/SimCallbackObject.h"
#include "Chaos/PBDRigidParticles.h"
#include "Chaos/PhysicsObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Simulation/PhysicsSceneQueries.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Diagnostics/AircraftFlightBalanceTrace.h"
#include "Aircraft/AircraftBodyActivation.h"


/* Data sent to the physics thread from game thread */
struct FAircraftAsyncInput : public Chaos::FSimCallbackInput {

    uint64 InputSequence=0, SimulationEpoch=0, OverspeedAcknowledgedSequence=0;
    uint32 RequestedTelemetryMask=1;
    bool bHasConfiguration=false;
#if WITH_DEV_AUTOMATION_TESTS
    bool bCaptureGroundBalance=false;
#endif
    void Reset()
    {
        InputSequence=0; SimulationEpoch=0;OverspeedAcknowledgedSequence=0; RequestedTelemetryMask=1; bHasConfiguration=false;
#if WITH_DEV_AUTOMATION_TESTS
        bCaptureGroundBalance=false;
#endif
        Events_Internal.Reset();FuelCommands_Internal.Reset();FuelRestore_Internal={};TrimCommands_Internal={};TrimRestore_Internal={};
        RawAircraftInput_Internal = FAircraftInput{};ControlLawRequest_Internal={};bHasControlLawBank=false;
        ControlLawRevision_Internal=ControlLawLayout_Internal=0;ControlLawSetpoints_Internal={};
        GearFBWCommand = FGearFBWCommand{};
        bGearSystemEnabled = false;
        GearControlSettings_Internal = FGearControlSettings{};
        bExternalGroundContact = false;
        Environment_Internal = {};
    }

    FAircraftEventCommands Events_Internal; // Bounded transport; unsupported physical transitions are rejected.
    FAircraftTrimCommands TrimCommands_Internal;
    FAircraftTrimCheckpoint TrimRestore_Internal;
    FAircraftFuelCommands FuelCommands_Internal;
    FAircraftFuelCheckpoint FuelRestore_Internal;
    FAircraftInput RawAircraftInput_Internal;
    FAircraftControlLawRequest ControlLawRequest_Internal;
    uint64 ControlLawRevision_Internal=0,ControlLawLayout_Internal=0;
    FAircraftControlLawSetpointBank ControlLawSetpoints_Internal;
    bool bHasControlLawBank=false;
    FAircraftControlLawBankSnapshot ControlLawBank_Internal;
    FAircraftEnvironmentInput Environment_Internal;
    FAircraftPhysicsConfig FlightConfiguration_Internal; // Valid only when bHasConfiguration is true

    // Gear system input — only used when bGearSystemEnabled = true
    FGearFBWCommand GearFBWCommand;
    bool bGearSystemEnabled = false;
    FGearControlSettings GearControlSettings_Internal;
    bool bExternalGroundContact = false;
};

/* Data sent from the physics thread to the game thread */
struct FAircraftAsyncOutput : public Chaos::FSimCallbackOutput {

    uint64 SimulationEpoch=0, SimulationStep=0, AppliedConfigurationRevision=0;
    double SimulationTimeSeconds=0;
    uint32 PublishedFieldMask=0;
    uint64 AcknowledgedDamageSequence=0;
    FAircraftOverspeedDamageRequest OverspeedDamageRequest;
    EAircraftNumericalFault NumericalFault=EAircraftNumericalFault::None;
    FAircraftDamageReceipt DamageReceipt;
    FAircraftDamageState AppliedDamage;
    FAircraftFuelCheckpoint FuelCheckpoint;
    FAircraftTrimCheckpoint TrimCheckpoint;
    bool bValid=false;
#if WITH_DEV_AUTOMATION_TESTS
    bool bHasActivationFailure=false;
    FAircraftBodyActivation ActivationFailure;
    bool bHasGroundBalance=false;
    FAircraftFlightBalanceSample GroundBalance;
#endif
    void Reset()
    {
        SimulationEpoch=SimulationStep=AppliedConfigurationRevision=0; SimulationTimeSeconds=0; PublishedFieldMask=0; bValid=false;
        AcknowledgedDamageSequence=0;
        DamageReceipt={}; AppliedDamage={};FuelCheckpoint={};TrimCheckpoint={};OverspeedDamageRequest={};NumericalFault=EAircraftNumericalFault::None;
#if WITH_DEV_AUTOMATION_TESTS
        bHasActivationFailure=false;ActivationFailure={};
        bHasGroundBalance=false;
#endif
        ResultAircraftInput={};ControlLawPublication={};
        AircraftSystemsOutput_Internal.Reset();
        GearResultOutput_Internal.Reset();
    }

    FAircraftControlLawPublication ControlLawPublication;
    FAircraftInput ResultAircraftInput;
    FAircraftSystemsPhysicsOutput AircraftSystemsOutput_Internal;

    // Gear system output — only populated when bGearSystemEnabled = true
    FGearPhysicsOutputPacket GearResultOutput_Internal;
};

static_assert(sizeof(FAircraftAsyncOutput)<=256*1024,"Async output exceeds reviewed transport budget");

/* Physics thread class that apply & calculate flight forces using game thread data. */
class FAircraftPhysicsAsync : public Chaos::TSimCallbackObject<FAircraftAsyncInput, FAircraftAsyncOutput,
(Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PostSolve | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)> {
    FAircraftControlLawRetirementSignal HostRetirement;
public:
    FAircraftPhysicsAsync() = default;
    FAircraftPhysicsAsync(uint64 Epoch, Chaos::FConstPhysicsObjectHandle Object, TUniquePtr<FAircraftGearSimulation> Gear)
        : SimulationEpoch(Epoch), PhysicsObject(Object), GearSimulation(MoveTemp(Gear)) {}
    FAircraftPhysicsAsync(uint64 Epoch, Chaos::FConstPhysicsObjectHandle Object,
        TUniquePtr<FAircraftGearSimulation> Gear, const FAircraftGroundQueryFilter& QueryFilter)
        : SimulationEpoch(Epoch), PhysicsObject(Object), GearSimulation(MoveTemp(Gear)),
          FlightGroundQueryFilter(QueryFilter) {}

    /** GT-owned host must outlive registration and synchronized callback retirement.
     * Dispatch is prepared before this constructor; no PT allocation or UObject access. */
    FAircraftPhysicsAsync(uint64 Epoch, Chaos::FConstPhysicsObjectHandle Object,
        TUniquePtr<FAircraftGearSimulation> Gear,const FAircraftGroundQueryFilter& QueryFilter,
        FAircraftControlLawHost* PreparedHost,const FAircraftControlLawPhysicalCheckpoint* PhysicalCheckpoint=nullptr,
        FAircraftControlLawRetirementToken* RetirementToken=nullptr)
        : SimulationEpoch(Epoch),PhysicsObject(Object),GearSimulation(MoveTemp(Gear)),
          ControlLawHost(PreparedHost),FlightGroundQueryFilter(QueryFilter)
    {
        HostRetirement.Token=RetirementToken;
        if(PhysicalCheckpoint)
        {ControlLawPhysicalRestore=*PhysicalCheckpoint;SimulationStep=PhysicalCheckpoint->SimulationStep;SimulationTimeSeconds=PhysicalCheckpoint->SimulationTimeSeconds;}
    }

    uint64 SimulationEpoch=0; // Set before first publication; never modified while registered.
    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr; // filled in game thread in PostInitializeComponents Btw

    virtual void OnPostInitialize_Internal() override;

    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;

    /** Main physics tick — applies all aerodynamic forces and torques. */
    virtual void OnPreSimulate_Internal() override;
    virtual void OnPostSolve_Internal() override;
    virtual void OnPreShutdown_External() override;



    /** GT may call only after solver synchronization, before unregistering this callback. */
    FAircraftFuelCheckpoint CaptureFuelCheckpoint_External() const;
    FAircraftTrimCheckpoint CaptureTrimCheckpoint_External() const;
    void CaptureControlLawPhysicalCheckpoint_External(FAircraftControlLawPhysicalCheckpoint& Out) const;
    /** Call only after UnregisterAndFree and solver synchronization. Future callbacks
     * are retired no-ops; detach native references before releasing GT ownership. */
    void CompleteControlLawRetirement_External();
    FAircraftOverspeedDamageRequest CaptureOverspeedDamage_External() const;

    /** Gear system simulation — owned by this callback, created on game thread. */
    TUniquePtr<FAircraftGearSimulation> GearSimulation;



private:
    // GT retirement can precede queued PT initialization, including during deferred world teardown.
    std::atomic<bool> bRetired{false};
    FAircraftBodyActivation BodyActivation;
    EAircraftNumericalFault LatchedNumericalFault=EAircraftNumericalFault::None;
    uint64 OverspeedAcknowledgedSequence=0;
    void RejectFlightStep_Internal(EAircraftNumericalFault Fault,float Dt);
    FAircraftAsyncOutput PendingOutput;
    bool bPendingPublication = false, bPendingGearSolve = false;
    void PublishPendingOutput_Internal();
    friend class FAircraftSnapshotInstallationTest;
#if WITH_DEV_AUTOMATION_TESTS
    friend class FAircraftAirborneHandlingFixture;
    friend class FAircraftGroundAcceptanceFixture;
    FAircraftFlightBalanceTrace BalanceTrace;
    friend class FAircraftAutothrottleDisableInvestigationTest;
    friend class FAircraftGearRepairFixture;
#endif
    FAircraftControlLawHost* ControlLawHost=nullptr;
    FAircraftControlLawPhysicalCheckpoint ControlLawPhysicalRestore;
    FAircraftControlLawRequest LastControlLawRequest;
    FAircraftControlLawExecutionStatus LastPublishedControlLawStatus;
    FAircraftControlLawInput LastControlLawObservation;
    bool bHasControlLawObservation=false;
    FAircraftTrimCommands LastTrimCommands;
    FAircraftInput LastControls;
    FGearControlSettings LastGroundControls;
    FGearFBWCommand LastGearCommand;
    FAircraftEnvironmentInput LastEnvironment;
    bool bLastGearEnabled=false, bLastExternalGroundContact=false;
    uint32 LastRequestedTelemetryMask=AircraftTelemetryFields::BasicRequest;
    uint64 LastInputSequence=0;
    double LastInputTimeSeconds=0;

    /** Handle to the Chaos rigid particle being simulated. Acquired in OnPostInitialize_Internal(). */
    Chaos::FPBDRigidParticleHandle* RigidParticle = nullptr;

    FAircraftPhysicsConfig ActiveConfiguration;
    FAircraftPhysicsState State;
    uint64 SimulationStep=0;
    double SimulationTimeSeconds=0;
    bool InstallConfiguration_Internal(const FAircraftAsyncInput& Input);


    /** Scale applied only to the flight controller's yaw-rate feedback term. */
    float GroundYawDamperScale = 1.f;

    /** Shaped steering intent and persistent hydraulic pressures owned by the authoritative callback. */
    float AppliedSteeringCommand = 0.f;
    float AppliedLeftBrakePressure = 0.f;
    float AppliedRightBrakePressure = 0.f;

    /** Keeps fallback chassis contact stable across a brief collision-manifold gap. */
    float FallbackGroundContactGraceRemaining = 0.f;

    /** Completed-solve COM acceleration history for contact-inclusive G telemetry. */
    AircraftPhysicsMath::FSpecificForceHistory SpecificForceHistory;

    FAircraftGroundQueryFilter FlightGroundQueryFilter;
    FAircraftWingGroundCache WingGroundCache;

    bool HasSupportingChaosContact(const FVector& GravityDirectionWorld) const;


};



static_assert(sizeof(FAircraftAsyncInput)<=512*1024,"Complete aircraft/control async input exceeds reviewed 512 KiB budget");
