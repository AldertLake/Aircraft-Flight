// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Diagnostics/AircraftGroundBalanceTrace.h"
#include "Diagnostics/AircraftFlightBalanceTrace.h"

#if WITH_DEV_AUTOMATION_TESTS
FString FormatAircraftGroundBalance(const FAircraftFlightBalanceSample& S)
{
    FString Out;Out.Reserve(24000);
    auto V=[&](const TCHAR* Name,const FVector& Value)
    {Out.Appendf(TEXT(" %s=(%.9f,%.9f,%.9f)"),Name,Value.X,Value.Y,Value.Z);};
    auto Q=[&](const TCHAR* Name,const FQuat& Value)
    {Out.Appendf(TEXT(" %s=(%.9f,%.9f,%.9f,%.9f)"),Name,Value.X,Value.Y,Value.Z,Value.W);};
    const auto& G=S.Ground;
    Out.Appendf(TEXT("GROUND_BALANCE_V1 epoch=%llu revision=%llu step=%llu input=%llu time=%.9f dt=%.9f mass=%.9f gyro=%d ground=%d wheels=%u hull=%u overflow=%u equilibrium=%d previous=%llu\n"),
        S.Epoch,S.Revision,S.Step,S.InputSequence,S.Time,S.Dt,S.MassKg,int(S.bGyroEnabled),int(S.bContact),G.WheelCount,G.HullCount,G.HullOverflow,int(G.bSprungEquilibriumValid),G.bPreviousValid?G.PreviousStep:0);
    Out.Appendf(TEXT("ACTIVATION pre_state=%u pre_policy=%u prepared_state=%u prepared_policy=%u post_state=%u post_policy=%u reason=%u attempted=%d prepared=%d failure=%u solve_observed=%d\n"),
        S.Activation.BeforeState,S.Activation.BeforePolicy,S.Activation.AfterState,S.Activation.AfterPolicy,
        S.PostObjectState,S.PostSleepPolicy,uint8(S.Activation.Reason),int(S.Activation.bAttempted),int(S.Activation.bPrepared),uint8(S.Activation.Failure),int(S.bSolveObserved));
    Out+=TEXT("STATE");V(TEXT("preCOM_m"),S.PreCOM);V(TEXT("postCOM_m"),S.PostCOM);V(TEXT("preV_mps"),S.PreV);V(TEXT("postV_mps"),S.PostV);
    V(TEXT("preW_radps"),S.PreW);V(TEXT("postW_radps"),S.PostW);Q(TEXT("preQ"),S.PreQ);Q(TEXT("postQ"),S.PostQ);Q(TEXT("massQ"),S.MassOrientation);V(TEXT("I_kgm2"),S.PrincipalKgM2);Out+=TEXT("\nPREVIOUS");
    V(TEXT("COM_m"),G.PreviousPostCOM);V(TEXT("V_mps"),G.PreviousPostV);V(TEXT("W_radps"),G.PreviousPostW);Q(TEXT("Q"),G.PreviousPostQ);
    Out+=TEXT("\nLOADS_FRD");V(TEXT("flight_N"),S.Total.ForceBodyN);V(TEXT("flight_Nm"),S.Total.MomentBodyNm);V(TEXT("aero_Nm"),S.Aero.MomentBodyNm);V(TEXT("prop_Nm"),S.Propulsion.MomentBodyNm);
    V(TEXT("rotor_gyro_Nm"),S.PropulsionTerms.GyroNm);V(TEXT("rotor_dH_Nm"),S.PropulsionTerms.MomentumChangeNm);V(TEXT("shaft_Nm"),S.PropulsionTerms.PropellerReactionNm);V(TEXT("mount_Nm"),S.PropulsionTerms.ForceArmNm);
    Out+=TEXT("\nHULL_AGGREGATE");V(TEXT("net_Ns"),G.HullNetImpulseNs);
    Out+=TEXT("\nGEAR_WORLD");V(TEXT("direct_N"),G.DirectForceWorldN);V(TEXT("direct_Nm"),G.DirectMomentWorldNm);
    const auto& R=S.RawInput.GroundControlInput;const auto& A=S.Input.GroundControlInput;
    Out.Appendf(TEXT("\nINPUT raw_rudder=%.9f accepted_rudder=%.9f raw_steering=%.9f steering=%.9f raw_left=%.9f raw_right=%.9f left=%.9f right=%.9f park=%d retracted=%d\n"),
        S.RawInput.FlightControlInput.YawInput,S.Input.FlightControlInput.YawInput,R.SteeringInput,A.SteeringInput,R.LeftChannelBrake,R.RightChannelBrake,A.LeftChannelBrake,A.RightChannelBrake,int(A.bParkingBrakeEngaged),int(A.bGearRetractionInput));
    for(uint8 I=0;I<S.Surfaces.Count;++I)
        Out.Appendf(TEXT("SURFACE id=%u desired_rad=%.9f achieved_rad=%.9f hinge_Nm=%.9f authority=%.9f flags=%u\n"),I,S.Targets.DesiredRadians[I],S.Actuators[I].AngleRadians,S.Actuators[I].HingeMomentNm,S.Actuators[I].RemainingAuthority,S.Actuators[I].Status);
    for(uint8 I=0;I<S.EngineCount;++I)
        Out.Appendf(TEXT("ENGINE id=%u throttle=%.9f cutoff=%d fuel_kgps=%.9f power_W=%.9f crank_RPM=%.9f prop_RPM=%.9f signed_H=%.9f\n"),I,S.Input.EngineCommandInput[I].Throttle,int(S.Input.EngineCommandInput[I].bCutoff),S.EngineFuelFlow[I],S.EnginePowerW[I],S.CrankRPM[I],S.PropellerRPM[I],S.PropulsionTerms.SignedMomentum[I]);
    for(uint32 I=0;I<G.WheelCount;++I)
    {
        const auto& W=G.Wheels[I];
        Out.Appendf(TEXT("WHEEL id=%u contact=%d recovery=%d lost=%d suspension=%d brake=%d fallback=%d failed=%d reference_N=%.9f spring_reference_N=%.9f target_deg=%.9f actual_deg=%.9f pressure=%.9f"),I,int(W.bContact),int(W.bRecovery),int(W.bLost),int(W.bNativeSuspension),int(W.bNativeBrake),int(W.bFallback),int(W.bSolveFailed),W.ReferenceLoadN,W.SpringReferenceN,W.SteeringTarget,W.SteeringActual,W.Pressure);
        V(TEXT("mount_m"),W.MountWorldM);V(TEXT("contact_m"),W.ContactWorldM);V(TEXT("normal"),W.Normal);V(TEXT("relative_mps"),W.RelativeVelocityMps);
        Out.Appendf(TEXT(" grip_N=%.9f material_mu=%.9f radius_m=%.9f"),W.GripN,W.MaterialFriction,W.RadiusM);
        V(TEXT("tire_N"),W.TireForceWorldN);V(TEXT("tire_Nm"),W.TireMomentWorldNm);V(TEXT("suspension_N"),W.SuspensionForceWorldN);V(TEXT("suspension_Nm"),W.SuspensionMomentWorldNm);
        V(TEXT("tangent_Ns"),W.TangentialImpulseNs);V(TEXT("tangent_Nms"),W.TangentialAngularImpulseNms);
        V(TEXT("spring_pushout_kgcm"),W.SpringPushOut);V(TEXT("hardstop_pushout_kgcm"),W.HardStopPushOut);V(TEXT("hardstop_impulse_kgcmps"),W.HardStopImpulse);
        Out.Appendf(TEXT(" requested_suspension=%u native_spring_prepared=%d native_stop_prepared=%d native_spring_solved=%d direct_spring=%d direct_stop=%d suspension_fallback=%u projection=%.9f applied_normal_N=%.9f"),
            W.RequestedSuspensionMode,int(W.bNativeSpringPrepared),int(W.bNativeHardstopPrepared),int(W.bNativeSpringSolved),
            int(W.bDirectSpring),int(W.bDirectHardstop),W.SuspensionFallbackReason,W.SuspensionProjection,W.AppliedNormalForceN);
        V(TEXT("reaction_point_m"),W.ReactionPointM);Out+=TEXT("\n");
    }
    for(uint32 I=0;I<G.HullCount;++I)
    {
        const auto& H=G.Hull[I];Out.Appendf(TEXT("HULL id=%u other=%u valid=%d probe=%d supporting=%d"),I,H.OtherParticle,int(H.bValid),int(H.bProbe),int(H.bSupporting));
        V(TEXT("point_m"),H.PointWorldM);V(TEXT("normal"),H.Normal);V(TEXT("pushout_Ns"),H.PushOutImpulseNs);V(TEXT("velocity_Ns"),H.VelocityImpulseNs);V(TEXT("angular_Nms"),H.AngularImpulseNms);Out+=TEXT("\n");
    }
    Out+=TEXT("END_GROUND_BALANCE_V1");return Out;
}
#endif
