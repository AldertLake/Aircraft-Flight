// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftControlLawExecution.h"
#include "Controls/AircraftBuiltInControlLaw.h"

FAircraftControlLawInput MakeAircraftControlLawInput_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& C,const FAircraftInput& P,const FAircraftBodyState& B,
    const FAircraftControlSensorState& Sensors,const FAircraftPhysicsState& S,
    const FAircraftControlLawSampleContext& Samples)
{
    FAircraftControlLawInput I;
    I.DeltaSeconds=Step.DtSeconds;
    I.SimulationTimeSeconds=Step.SolverTimeSeconds>=0?Step.SolverTimeSeconds:Step.SimulationTimeSeconds;
    I.SimulationStep=Step.Step;I.ConfigurationRevision=Step.Revision;
    I.PilotCommandAgeSeconds=Samples.PilotAgeSeconds;I.CompletedSolveAgeSeconds=Samples.CompletedSolveAgeSeconds;
    I.PilotAxes=FVector(P.FlightControlInput.RollInput,P.FlightControlInput.PitchInput,P.FlightControlInput.YawInput);
    I.ShapedPilotAxes=FVector(ShapeInput_Internal(float(I.PilotAxes.X),C.Controls.RollInputExponent),
        ShapeInput_Internal(float(I.PilotAxes.Y),C.Controls.PitchInputExponent),ShapeInput_Internal(float(I.PilotAxes.Z),C.Controls.YawInputExponent));
    for(int32 J=0;J<3;++J)I.PilotTrimPosition[J]=S.PilotTrim.Output.Axis(J).Position;
    I.PreviousAutomaticTrimPitchRadians=S.AutoTrimPitchRadians;
    I.PilotFlaps=P.FlightControlInput.FlapInput;I.PilotAirbrake=P.FlightControlInput.AirBrakeInput;
    I.AchievedFlaps=S.FlapFraction;I.AchievedAirbrake=S.AirbrakeFraction;
    I.PositionWorldM=B.PositionWorldM;I.VelocityWorldMps=B.VelocityWorldMps;I.BodyToWorldUE=B.Orientation;
    I.AngularVelocityFRDRadPerSecond=B.AngularVelocityFRD;
    I.RelativeVelocityFRDMps=Sensors.AirData.RelativeVelocityFRD;
    I.SpecificForceFRDMps2=Samples.SpecificForceFRDMps2;
    const auto& A=Sensors.AirData;
    I.TAS=A.TAS;I.CAS=A.CAS;I.EAS=A.EAS;I.Mach=A.Mach;I.DynamicPressurePa=A.DynamicPressure;
    I.DensityKgPerM3=A.Density;I.AlphaRadians=A.AlphaRadians;I.BetaRadians=A.BetaRadians;
    I.AltitudeM=A.GeometricAltitudeM;I.AGLM=A.AGLM;
    I.PreviousNormalLoadG=Sensors.PreviousNormalLoadG;I.PreviousPropulsionYawMomentNm=Sensors.PreviousPropulsionYawMomentNm;
    I.GroundSupportRatio=Sensors.GroundSupportRatio;I.GroundYawDamperScale=Sensors.GroundYawDamperScale;
    I.bHasGroundContact=Sensors.bHasGroundContact;
    I.MassKg=B.Mass.MassKg;I.COMDatumFRDM=B.COMDatumFRDM;
    if(S.Mass.Applied.bValid)
    {
        I.InertiaDiagonalFRDKgM2=S.Mass.Applied.InertiaDiagonalKgM2;
        const auto& Off=S.Mass.Applied.InertiaOffDiagonalKgM2;
        I.InertiaOffDiagonalFRDKgM2=FVector(Off.X,-Off.Y,-Off.Z);
        I.ValidSensors|=AircraftControlLawSensors::Mass;
    }
    I.AchievedVirtualControl=S.AchievedVirtualControl;
    I.AllocationTrackingReference=S.AllocationTrackingReference;I.ActuatorAuthorityLoss=S.ActuatorAuthorityLoss;
    I.SurfaceCount=C.Controls.ActuatorsCount;I.EngineCount=C.EngineCount;
    const uint32 Lost=ObserveAircraftControlDamage_Internal(C,S.Damage,I.bHasAppliedSurfaceDamage);
    for(uint8 J=0;J<I.SurfaceCount;++J)
    {
        const auto& Hardware=C.Controls.Actuators[J];auto& F=I.Surfaces[J];
        F.SurfaceId=Hardware.SurfaceId;F.AngleRadians=S.Actuators[J].AngleRadians;
        F.PreviousTargetRadians=S.Actuators[J].DesiredRadians;
        F.MinimumRadians=Hardware.MinRadians;F.MaximumRadians=Hardware.MaxRadians;
        F.AvailableTorqueNm=Hardware.TorqueLimitNm*Hardware.PoweredTorqueFraction*S.Actuators[J].RemainingAuthority;
        F.Status=S.Actuators[J].Status;F.bAvailable=(Lost&(uint32(1)<<J))==0;
    }
    for(uint8 J=0;J<I.EngineCount;++J)
    {
        auto& F=I.Engines[J];F.PilotThrottle=P.EngineCommandInput[J].Throttle;
        F.PilotVectorPitch=P.EngineCommandInput[J].ThrustVectorPitch;F.PilotVectorYaw=P.EngineCommandInput[J].ThrustVectorYaw;
        F.AppliedThrottle=S.Engines[J].AppliedThrottle;F.NetThrustN=S.Engines[J].NetThrustN;
        F.Status=S.Engines[J].StatusFlags;
        for(int32 K=0;K<3;++K)F.SpoolRadiansPerSecond[K]=S.Engines[J].SpoolRadiansPerSecond[K];
    }
    if(A.Has(EAircraftAirDataField::Atmosphere)&&A.Has(EAircraftAirDataField::RelativeWind))I.ValidSensors|=AircraftControlLawSensors::AirData;
    if(A.Has(EAircraftAirDataField::SurfaceAGL))I.ValidSensors|=AircraftControlLawSensors::AGL;
    if(A.Has(EAircraftAirDataField::PressureAirspeed))I.ValidSensors|=AircraftControlLawSensors::PressureAirspeed;
    I.ValidSensors|=AircraftControlLawSensors::Body|AircraftControlLawSensors::Ground|
        AircraftControlLawSensors::Surfaces|AircraftControlLawSensors::Engines;
    if(Samples.bHasCompletedSolve)I.ValidSensors|=AircraftControlLawSensors::CompletedSolve;
    return I;
}

bool StepAircraftControlLaw_Internal(FAircraftControlLawHost& Host,const FAircraftControlLawInput& I,
    const FAircraftControlLawRequest& Request,const FAircraftPhysicsConfig& C,
    const FAircraftInput& Pilot,FAircraftPhysicsState& State,FAircraftControlStepResult& Result,
    FAircraftInput& Resolved,FAircraftControlDiagnostics* Diagnostics)
{
    if(I.SurfaceCount!=C.Controls.ActuatorsCount || I.EngineCount!=C.EngineCount ||
        I.SurfaceCount>AircraftControlLawLimits::MaxSurfaces || I.EngineCount>AircraftControlLawLimits::MaxEngines)return false;
    for(uint8 J=0;J<I.SurfaceCount;++J)if(!FMath::IsFinite(I.Surfaces[J].AngleRadians))return false;
    if(!Host.Step(I,Request))return false;
    const auto& O=Host.GetCommand();
    FAircraftControlStepResult Candidate;
    FAircraftBuiltInLawState BuiltIn;
    const bool bBuiltIn=Host.TryGetBuiltInState(BuiltIn);
    FAircraftResolvedControlTrim Trim;Trim.FixedRadians=O.SurfaceTrimRadians;Trim.AutoPitchRadians=float(O.AutoTrimPitchRadians);
    FVector Command=O.VirtualDemand,Tracking=Command;
    if(bBuiltIn)
    {
        Candidate=BuiltIn.Result;Trim=BuiltIn.Controller.AppliedControlTrim;
        Command=BuiltIn.Controller.ControllerCommand;Tracking=BuiltIn.Controller.AllocationTrackingReference;
    }
    else if(O.Mode==EAircraftControlLawCommandMode::VirtualAxes)
    {
        FAircraftControlLawSurfaceAngles Current,Desired;FAircraftAllocationDiagnostics Allocation;
        for(uint8 J=0;J<I.SurfaceCount;++J)Current.Radians[J]=float(I.Surfaces[J].AngleRadians);
        if(!AllocateAircraftControl(C.Controls,O.VirtualDemand,Trim,Current,Desired,Tracking,Allocation))return false;
        Candidate.SurfaceCommands.Count=I.SurfaceCount;
        for(uint8 J=0;J<I.SurfaceCount;++J)Candidate.SurfaceCommands.DesiredRadians[J]=Desired.Radians[J];
    }
    else
    {
        Candidate.SurfaceCommands.Count=I.SurfaceCount;
        for(uint8 J=0;J<I.SurfaceCount;++J)Candidate.SurfaceCommands.DesiredRadians[J]=float(O.SurfaceTargetsRadians[J]);
        Command=ReconstructControl_Internal(C.Controls,Candidate.SurfaceCommands.DesiredRadians,Trim);
        Tracking=Command;
    }
    for(uint8 J=0;J<Candidate.SurfaceCommands.Count;++J)
        if(!FMath::IsFinite(Candidate.SurfaceCommands.DesiredRadians[J]))return false;
    FAircraftInput Commands=Pilot;
    if(O.bOwnFlaps)Commands.FlightControlInput.FlapInput=float(O.Flaps);
    if(O.bOwnAirbrake)Commands.FlightControlInput.AirBrakeInput=float(O.Airbrake);
    for(uint8 J=0;J<I.EngineCount;++J)
    {
        if(O.ThrottleMask&(uint8(1)<<J))Commands.EngineCommandInput[J].Throttle=float(O.Throttle[J]);
        if(O.ThrustVectorMask&(uint8(1)<<J))
        {
            Commands.EngineCommandInput[J].ThrustVectorPitch=float(O.VectorPitch[J]);
            Commands.EngineCommandInput[J].ThrustVectorYaw=float(O.VectorYaw[J]);
        }
    }
    State.bUsesArcadeControl=Candidate.bUseArcadeLoads;
    if(bBuiltIn)
    {
        static_cast<FAircraftBuiltInControlState&>(State)=BuiltIn.Controller;
        auto& HostTrim=State.PilotTrim.Output;HostTrim.AppliedSurfaceRadians=BuiltIn.Trim.AppliedSurfaceRadians;
        HostTrim.ReferenceOffsets=BuiltIn.Trim.ReferenceOffsets;HostTrim.TrimCASMps=BuiltIn.Trim.TrimCASMps;
        constexpr int32 Interpretation=AircraftTrimStatus::Disabled|AircraftTrimStatus::ProtectionLimited|AircraftTrimStatus::AutoTransferLimited;
        for(int32 J=0;J<3;++J)HostTrim.Axis(J).Status=(HostTrim.Axis(J).Status&~Interpretation)|(BuiltIn.Trim.Axis(J).Status&Interpretation);
        if(Diagnostics)*Diagnostics=BuiltIn.Diagnostics;
    }
    else
    {
        // These are built-in diagnostic histories, not generic provider state. Never
        // present a previous built-in controller's integrals/protections as custom data.
        State.ControllerIntegral=State.PreviousControlError=State.FilteredControlMeasurement=FVector::ZeroVector;
        State.ControlStatus=State.FCSTickCount=State.LawTransitionCounter=0;
        State.MeasuredCStar=State.DemandedCStar=State.GroundControlBlend=0;
        State.ControllerCommand=Command;State.AppliedControlTrim=Trim;State.AutoTrimPitchRadians=Trim.AutoPitchRadians;
        State.AllocationTrackingReference=Tracking;
        State.AllocatedVirtualControl=ReconstructControl_Internal(C.Controls,Candidate.SurfaceCommands.DesiredRadians,Trim);
        State.AutothrottleMinimum=0;State.bAlphaFloorActive=false;State.bAlphaProtectionActive=false;
        auto& HostTrim=State.PilotTrim.Output;
        HostTrim.AppliedSurfaceRadians=O.SurfaceTrimRadians;HostTrim.AutoPitchRadians=float(O.AutoTrimPitchRadians);
        HostTrim.ReferenceOffsets=FVector::ZeroVector;HostTrim.TrimCASMps=0;
        for(int32 J=0;J<3;++J)
        {
            HostTrim.Axis(J).Status&=~(AircraftTrimStatus::Disabled|AircraftTrimStatus::ProtectionLimited|AircraftTrimStatus::AutoTransferLimited);
            if(!C.Controls.PilotTrim.Axis(J).bEnabled)HostTrim.Axis(J).Status|=AircraftTrimStatus::Disabled;
        }
        if(Diagnostics)*Diagnostics={};
    }
    for(uint8 J=0;J<Candidate.SurfaceCommands.Count;++J)State.Actuators[J].DesiredRadians=Candidate.SurfaceCommands.DesiredRadians[J];
    Result=Candidate;Resolved=Commands;return true;
}
