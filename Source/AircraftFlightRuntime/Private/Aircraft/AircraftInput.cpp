// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

// Component input validation and authoritative server routing.
// Authoritative setters route client requests through server RPCs.

#include "Aircraft/AircraftComponent.h"
#include "Controls/AircraftTrimTransport.h"
#include "MassBalance/AircraftFuelTransport.h"

namespace
{
bool IsValidEngineSelector(int32 Index)
{
    return Index == AircraftEngineSelection::AllEngines ||
        (Index >= 0 && Index < AircraftInputLimits::MaxEngines);
}

template <typename FApply>
void ForEachSelectedEngine_GameThread(int32 Index, const FAircraftPhysicsConfig* Config, FApply&& Apply)
{
    check(IsInGameThread());
    if (Index == AircraftEngineSelection::AllEngines)
    {
        // Only validated installed engines participate. Never infer topology from raw input metadata.
        if (!Config || Config->EngineCount > AircraftInputLimits::MaxEngines) return;
        for (int32 EngineIndex = 0; EngineIndex < Config->EngineCount; ++EngineIndex)
        {
            Apply(EngineIndex);
        }
    }
    else
    {
        Apply(Index);
    }
}
}

bool UAircraftComponent::SetEnvironmentWindOffsetWorldMps(FVector WindOffsetWorldMps)
{
    check(IsInGameThread());
    // Weather belongs to the authoritative environment, never a client pilot RPC.
    if ((GetOwner() && !GetOwner()->HasAuthority()) || WindOffsetWorldMps.ContainsNaN()) return false;
    EnvironmentWindOffsetWorldMps=WindOffsetWorldMps;
    return true;
}

void UAircraftComponent::SetThrottleInput(float Throttle, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetThrottleInput(Throttle, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        EngineThrottleCommanded[EngineIndex] = true;
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.Throttle = Throttle;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetThrottleInput_Implementation(float Throttle, int32 Index) { SetThrottleInput(Throttle, Index); }

void UAircraftComponent::SetEngineAfterburner(float Afterburner, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetEngineAfterburner(Afterburner, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.AugmentationFraction = Afterburner;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetEngineAfterburner_Implementation(float Afterburner, int32 Index) { SetEngineAfterburner(Afterburner, Index); }

void UAircraftComponent::SetEnginePowerState(bool bStarter, bool bIgnition, bool bCutoff, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetEnginePowerState(bStarter, bIgnition, bCutoff, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        EnginePowerStateCommanded[EngineIndex] = true;
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.bStarter = bStarter; Engine.bIgnition = bIgnition; Engine.bCutoff = bCutoff;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetEnginePowerState_Implementation(bool bStarter, bool bIgnition, bool bCutoff, int32 Index) { SetEnginePowerState(bStarter, bIgnition, bCutoff, Index); }

void UAircraftComponent::SetThrustVector(float Pitch, float Yaw, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetThrustVector(Pitch, Yaw, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.ThrustVectorPitch = Pitch; Engine.ThrustVectorYaw = Yaw;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetThrustVector_Implementation(float Pitch, float Yaw, int32 Index) { SetThrustVector(Pitch, Yaw, Index); }

void UAircraftComponent::SetEngineMixture(float Mixture, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetEngineMixture(Mixture, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.Mixture = Mixture;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetEngineMixture_Implementation(float Mixture, int32 Index) { SetEngineMixture(Mixture, Index); }

void UAircraftComponent::SetPropellerControl(int32 Index, float TargetRPM, float ManualPitch, bool bFeather)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPropellerControl(Index, TargetRPM, ManualPitch, bFeather); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.PropellerRPM = TargetRPM; Engine.PropellerPitch = ManualPitch; Engine.bFeather = bFeather;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetPropellerControl_Implementation(int32 Index, float TargetRPM, float ManualPitch, bool bFeather) { SetPropellerControl(Index, TargetRPM, ManualPitch, bFeather); }

void UAircraftComponent::SetPropellerRPM(float TargetRPM, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPropellerRPM(TargetRPM, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.PropellerRPM = TargetRPM;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetPropellerRPM_Implementation(float TargetRPM, int32 Index) { SetPropellerRPM(TargetRPM, Index); }

void UAircraftComponent::SetPropellerPitch(float ManualPitch, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPropellerPitch(ManualPitch, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.PropellerPitch = ManualPitch;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetPropellerPitch_Implementation(float ManualPitch, int32 Index) { SetPropellerPitch(ManualPitch, Index); }

void UAircraftComponent::SetPropellerFeather(bool bFeather, int32 Index)
{
    if (!IsValidEngineSelector(Index)) return;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPropellerFeather(bFeather, Index); return; }
    ForEachSelectedEngine_GameThread(Index, CachedPhysicsConfiguration.Get(), [&](int32 EngineIndex)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[EngineIndex];
        Engine.bFeather = bFeather;
        Engine = Engine.Sanitized();
    });
}
void UAircraftComponent::Server_SetPropellerFeather_Implementation(bool bFeather, int32 Index) { SetPropellerFeather(bFeather, Index); }

bool UAircraftComponent::IsConfiguredFuelTank_GameThread(int32 Index) const
{
    if(Index<0 || Index>=int32(AircraftLimits::MaxTanks))return false;
    if(CachedPhysicsConfiguration)return Index<CachedPhysicsConfiguration->MassBalance.TanksCount;
    return FlightConfiguration && FlightConfiguration->FlightConfiguration.MassBalance.Tanks.IsValidIndex(Index);
}

bool UAircraftComponent::QueueFuelOperation_GameThread(EAircraftFuelOperation Operation,int32 Index,float Value)
{
    check(IsInGameThread());
    if(!FlightConfiguration || !FMath::IsFinite(Value) ||
        (Operation!=EAircraftFuelOperation::RefuelAll && !IsConfiguredFuelTank_GameThread(Index)))return false;
    if(!CachedPhysicsConfiguration)
    {
        FText Error;
        if(!RebuildPhysicsConfiguration_GameThread(Error))
        { UE_LOG(LogTemp,Warning,TEXT("Fuel operation rejected: %s"),*Error.ToString());return false; }
    }
    if(!FuelLedger || !FuelLedger->Enqueue(Operation,Index,Value))
    { UE_LOG(LogTemp,Warning,TEXT("Fuel command outbox full (64 pending); operation rejected."));return false; }
    return true;
}

void UAircraftComponent::SetFuelTankMass(int32 Index,float Mass)
{
    if(Index<0 || Index>=16 || !FMath::IsFinite(Mass))return;
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_SetFuelTankMass(Index,Mass);return;}
    if(!IsConfiguredFuelTank_GameThread(Index))return;
    QueueFuelOperation_GameThread(EAircraftFuelOperation::SetMass,Index,
        FMath::Clamp(Mass,0.f,CachedPhysicsConfiguration?CachedPhysicsConfiguration->MassBalance.Tanks[Index].CapacityKg:
            FlightConfiguration->FlightConfiguration.MassBalance.Tanks[Index].CapacityKg));
}
void UAircraftComponent::Server_SetFuelTankMass_Implementation(int32 Index,float Mass){SetFuelTankMass(Index,Mass);}

void UAircraftComponent::RefuelAllTanks(float Level)
{
    if(!FMath::IsFinite(Level))return;
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_RefuelAllTanks(Level);return;}
    QueueFuelOperation_GameThread(EAircraftFuelOperation::RefuelAll,0,FMath::Clamp(Level,0.f,1.f));
}
void UAircraftComponent::Server_RefuelAllTanks_Implementation(float Level){RefuelAllTanks(Level);}

void UAircraftComponent::JettisonFuelTank(int32 Index)
{
    if(Index<0 || Index>=16)return;
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_JettisonFuelTank(Index);return;}
    QueueFuelOperation_GameThread(EAircraftFuelOperation::Jettison,Index,0);
}
void UAircraftComponent::Server_JettisonFuelTank_Implementation(int32 Index){JettisonFuelTank(Index);}

void UAircraftComponent::AttachFuelTank(int32 Index)
{
    if(Index<0 || Index>=16)return;
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_AttachFuelTank(Index);return;}
    QueueFuelOperation_GameThread(EAircraftFuelOperation::Attach,Index,0);
}
void UAircraftComponent::Server_AttachFuelTank_Implementation(int32 Index){AttachFuelTank(Index);}

void UAircraftComponent::SetTankFeedValve(int32 TankIndex,bool bOpen)
{
    if(TankIndex<0 || TankIndex>=16)return;
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_SetTankFeedValve(TankIndex,bOpen);return;}
    if(!IsConfiguredFuelTank_GameThread(TankIndex))return;
    const uint32 Bit=1u<<TankIndex;
    if(bOpen)RawAircraftInput.FuelCommandInput.TankFeedOpenMask|=Bit;else RawAircraftInput.FuelCommandInput.TankFeedOpenMask&=~Bit;
}
void UAircraftComponent::Server_SetTankFeedValve_Implementation(int32 TankIndex,bool bOpen){SetTankFeedValve(TankIndex,bOpen);}

void UAircraftComponent::SetCrossfeedValve(bool bOpen)
{
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_SetCrossfeedValve(bOpen);return;}
    RawAircraftInput.FuelCommandInput.bCrossfeedOpen=bOpen;
}
void UAircraftComponent::Server_SetCrossfeedValve_Implementation(bool bOpen){SetCrossfeedValve(bOpen);}

void UAircraftComponent::SetFuelTransfer(int32 SourceTankIndex,int32 DestTankIndex,bool bActive)
{
    if(SourceTankIndex<0 || SourceTankIndex>=16 || DestTankIndex<0 || DestTankIndex>=16 || SourceTankIndex==DestTankIndex)return;
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_SetFuelTransfer(SourceTankIndex,DestTankIndex,bActive);return;}
    if(!FlightConfiguration)return;
    if(!CachedPhysicsConfiguration)
    {
        FText Error;
        if(!RebuildPhysicsConfiguration_GameThread(Error))
        {UE_LOG(LogTemp,Warning,TEXT("Fuel transfer rejected: %s"),*Error.ToString());return;}
    }
    int32 Route=INDEX_NONE;
    for(uint8 I=0;I<CachedPhysicsConfiguration->MassBalance.TransfersCount;++I)
    {
        const auto& R=CachedPhysicsConfiguration->MassBalance.Transfers[I];
        if(R.SourceTankIndex==SourceTankIndex && R.DestinationTankIndex==DestTankIndex){Route=I;break;}
    }
    if(Route<0 || Route>=32)
    {UE_LOG(LogTemp,Warning,TEXT("Fuel transfer rejected: no authored route %d -> %d."),SourceTankIndex,DestTankIndex);return;}
    if(!IsConfiguredFuelTank_GameThread(SourceTankIndex) || !IsConfiguredFuelTank_GameThread(DestTankIndex))return;
    const uint32 Bit=1u<<Route;
    if(bActive)RawAircraftInput.FuelCommandInput.FuelTransferEnabledMask|=Bit;else RawAircraftInput.FuelCommandInput.FuelTransferEnabledMask&=~Bit;
}
void UAircraftComponent::Server_SetFuelTransfer_Implementation(int32 SourceTankIndex,int32 DestTankIndex,bool bActive){SetFuelTransfer(SourceTankIndex,DestTankIndex,bActive);}

void UAircraftComponent::SetFuelDump(bool bDumping)
{
    if(GetOwner() && !GetOwner()->HasAuthority()){Server_SetFuelDump(bDumping);return;}
    RawAircraftInput.FuelCommandInput.bFuelDumping=bDumping;
}
void UAircraftComponent::Server_SetFuelDump_Implementation(bool bDumping){SetFuelDump(bDumping);}

void UAircraftComponent::SetPitchInput(float Pitch)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPitchInput(Pitch); return; }
    RawAircraftInput.FlightControlInput.PitchInput = FMath::IsFinite(Pitch) ? FMath::Clamp(Pitch, -1.0f, 1.0f) : 0.0f;
}
void UAircraftComponent::Server_SetPitchInput_Implementation(float Pitch) { SetPitchInput(Pitch); }


void UAircraftComponent::SetRollInput(float Roll)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetRollInput(Roll); return; }
    RawAircraftInput.FlightControlInput.RollInput = FMath::IsFinite(Roll) ? FMath::Clamp(Roll, -1.0f, 1.0f) : 0.0f;
}
void UAircraftComponent::Server_SetRollInput_Implementation(float Roll) { SetRollInput(Roll); }


void UAircraftComponent::SetYawInput(float Yaw)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetYawInput(Yaw); return; }
    RawAircraftInput.FlightControlInput.YawInput = FMath::IsFinite(Yaw) ? FMath::Clamp(Yaw, -1.0f, 1.0f) : 0.0f;
}
void UAircraftComponent::Server_SetYawInput_Implementation(float Yaw) { SetYawInput(Yaw); }

void UAircraftComponent::SetWheelBrakeInput(float Brake, EGearBrakeSide Side)
{
    if (Side != EGearBrakeSide::Both && Side != EGearBrakeSide::Left && Side != EGearBrakeSide::Right) return;
    Brake = FMath::IsFinite(Brake) ? FMath::Clamp(Brake, 0.f, 1.f) : 0.f;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetWheelBrakeInput(Brake, Side); return; }
    if (Side != EGearBrakeSide::Right) RawAircraftInput.GroundControlInput.LeftChannelBrake = Brake;
    if (Side != EGearBrakeSide::Left) RawAircraftInput.GroundControlInput.RightChannelBrake = Brake;
}
void UAircraftComponent::Server_SetWheelBrakeInput_Implementation(float Brake, EGearBrakeSide Side)
{
    SetWheelBrakeInput(Brake, Side);
}

void UAircraftComponent::SetParkingBrakeInput(bool bEnabled)
{
    if (GetOwner() && !GetOwner()->HasAuthority())
    {
        Server_SetParkingBrakeInput(bEnabled);
        return;
    }
    RawAircraftInput.GroundControlInput.bParkingBrakeEngaged = bEnabled;
}
void UAircraftComponent::Server_SetParkingBrakeInput_Implementation(bool bEnabled)
{
    SetParkingBrakeInput(bEnabled);
}

void UAircraftComponent::SetExternalGroundContact(bool bInGroundContact)
{
    if (GetOwner() && !GetOwner()->HasAuthority())
    {
        return;
    }
    bExternalGroundContact = bInGroundContact;
}


void UAircraftComponent::SetFlapInput(float Flap)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetFlapInput(Flap); return; }
    RawAircraftInput.FlightControlInput.FlapInput = FMath::IsFinite(Flap) ? FMath::Clamp(Flap, 0.0f, 1.0f) : 0.0f;
}
void UAircraftComponent::Server_SetFlapInput_Implementation(float Flap) { SetFlapInput(Flap); }


void UAircraftComponent::SetAirBrakeInput(float AirBrake)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetAirBrakeInput(AirBrake); return; }
    RawAircraftInput.FlightControlInput.AirBrakeInput = FMath::IsFinite(AirBrake) ? FMath::Clamp(AirBrake, 0.0f, 1.0f) : 0.0f;
}
void UAircraftComponent::Server_SetAirBrakeInput_Implementation(float AirBrake) { SetAirBrakeInput(AirBrake); }



void UAircraftComponent::SetGearRetraction(bool bRetracted)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetGearRetraction(bRetracted); return; }
    RawAircraftInput.GroundControlInput.bGearRetractionInput = bRetracted;
}
void UAircraftComponent::Server_SetGearRetraction_Implementation(bool bRetracted) { SetGearRetraction(bRetracted); }


void UAircraftComponent::SetSteeringInput(float Steering)
{
    Steering = FMath::IsFinite(Steering) ? FMath::Clamp(Steering, -1.0f, 1.0f) : 0.0f;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetSteeringInput(Steering); return; }
    RawAircraftInput.GroundControlInput.SteeringInput = Steering;
}
void UAircraftComponent::Server_SetSteeringInput_Implementation(float Steering) { SetSteeringInput(Steering); }

bool UAircraftComponent::SubmitTrimCommand(EAircraftTrimAxis Axis,EAircraftTrimOperation Operation,float Value)
{
    check(IsInGameThread());
    if(uint8(Axis)>2||uint8(Operation)>uint8(EAircraftTrimOperation::Reset)||!FMath::IsFinite(Value))return false;
    Value=FMath::Clamp(Value,Operation==EAircraftTrimOperation::Adjust?-2.f:-1.f,Operation==EAircraftTrimOperation::Adjust?2.f:1.f);
    if(GetOwner()&&!GetOwner()->HasAuthority())
    {
        // Local submission cache suppresses unchanged analog samples without changing replicated raw intent.
        auto& Last=LastSubmittedTrim.Axis(int32(Axis));
        if((Operation==EAircraftTrimOperation::Position||Operation==EAircraftTrimOperation::Rate)&&Last.Sequence>0&&Last.Operation==Operation&&Last.Value==Value)return true;
        const bool Analog=(Operation==EAircraftTrimOperation::Position||Operation==EAircraftTrimOperation::Rate)&&!(Operation==EAircraftTrimOperation::Rate&&Value==0);
        if(!Analog|| (PendingTrimAnalogAxes[int32(Axis)]&&PendingTrimAnalog.Axis(int32(Axis)).Operation!=Operation))FlushTrimAnalog_GameThread();
        Last.Operation=Operation;Last.Value=Value;++Last.Sequence;
        if(Analog){PendingTrimAnalog.Axis(int32(Axis))=Last;PendingTrimAnalogAxes[int32(Axis)]=true;}
        else Server_SubmitTrimCommand(Axis,Operation,Value);
        return true;
    }
    if(!TrimLedger)TrimLedger=MakeShared<FAircraftTrimLedger>();
    auto& Previous=RawAircraftInput.FlightControlInput.Trim.Axis(int32(Axis));
    const auto& Checkpoint=TrimLedger->Checkpoint;
    // Ownership retirement can stop a restored held rate while raw presentation still describes the old request.
    if(Checkpoint.bValid&&Checkpoint.State.Accepted.Axis(int32(Axis)).Sequence==Previous.Sequence&&
        Previous.Operation==EAircraftTrimOperation::Rate&&Checkpoint.State.Output.Axis(int32(Axis)).RateInput!=Previous.Value)
        Previous.Sequence=0;
    const bool Accepted=TrimLedger->Enqueue(Axis,Operation,Value,RawAircraftInput.FlightControlInput.Trim);
    TrimTransportRejectedOperations=TrimLedger->Pending.RejectedOperations;
    return Accepted;
}
void UAircraftComponent::FlushTrimAnalog_GameThread()
{
    for(int32 I=0;I<3;++I)if(PendingTrimAnalogAxes[I])
    {
        const auto Command=PendingTrimAnalog.Axis(I);PendingTrimAnalogAxes[I]=false;
        Server_SubmitTrimCommand(EAircraftTrimAxis(I),Command.Operation,Command.Value);
    }
}
void UAircraftComponent::Server_SubmitTrimCommand_Implementation(EAircraftTrimAxis Axis,EAircraftTrimOperation Operation,float Value){SubmitTrimCommand(Axis,Operation,Value);}
bool UAircraftComponent::SetTrimPosition(EAircraftTrimAxis Axis,float Value){return SubmitTrimCommand(Axis,EAircraftTrimOperation::Position,Value);}
bool UAircraftComponent::SetTrimRate(EAircraftTrimAxis Axis,float Value){return SubmitTrimCommand(Axis,EAircraftTrimOperation::Rate,Value);}
bool UAircraftComponent::AdjustTrim(EAircraftTrimAxis Axis,float Value){return SubmitTrimCommand(Axis,EAircraftTrimOperation::Adjust,Value);}
bool UAircraftComponent::StepTrim(EAircraftTrimAxis Axis,float Value){return SubmitTrimCommand(Axis,EAircraftTrimOperation::Step,Value);}
bool UAircraftComponent::ResetTrim(EAircraftTrimAxis Axis){return SubmitTrimCommand(Axis,EAircraftTrimOperation::Reset,0);}
void UAircraftComponent::StopAllTrimInputs()
{
    // Stop held rate intent only; an absolute wheel target is allowed to finish normal travel.
    const auto Latest=(GetOwner()&&!GetOwner()->HasAuthority())?LastSubmittedTrim:RawAircraftInput.FlightControlInput.Trim;
    for(int32 I=0;I<3;++I)if(Latest.Axis(I).Operation==EAircraftTrimOperation::Rate&&Latest.Axis(I).Value!=0)
        SetTrimRate(EAircraftTrimAxis(I),0);
}
