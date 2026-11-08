// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/PhysicsControls.h"

void StepPilotTrim_Internal(double Dt,const FAircraftControlPhysicsConfig& C,const FAircraftTrimCommands& Commands,FAircraftTrimState& S)
{
    if(!FMath::IsFinite(Dt)||Dt<=0)return;
    if(!S.bInitialized)
    {
        for(int32 I=0;I<3;++I){auto& A=S.Output.Axis(I);A.Position=A.Target=C.PilotTrim.Axis(I).InitialPosition;}
        S.bInitialized=true;
    }
    S.Output.RejectedOperations=Commands.RejectedOperations;
    for(uint8 J=0;J<FMath::Min<uint8>(Commands.Count,64);++J)
    {
        const auto& Q=Commands.Commands[J];const auto& R=Q.Command;const int32 I=int32(Q.Axis);
        if(R.Sequence<=S.AcknowledgedSequence)continue;
        if(I<0||I>2||!FMath::IsFinite(R.Value)||uint8(R.Operation)>uint8(EAircraftTrimOperation::Reset))continue;
        S.AcknowledgedSequence=R.Sequence;
        auto& A=S.Output.Axis(I);const auto& T=C.PilotTrim.Axis(I);
        const float Value=FMath::Clamp(R.Value,R.Operation==EAircraftTrimOperation::Adjust?-2.f:-1.f,R.Operation==EAircraftTrimOperation::Adjust?2.f:1.f);
        S.Accepted.Axis(I)=R;S.Accepted.Axis(I).Value=Value;A.AcknowledgedSequence=R.Sequence;
        if(R.Operation==EAircraftTrimOperation::Rate)
        {A.Mode=EAircraftTrimMode::Rate;A.RateInput=Value;A.Target=A.Position;}
        else
        {
            const float Base=A.Mode==EAircraftTrimMode::Position?A.Target:A.Position;
            A.Target=R.Operation==EAircraftTrimOperation::Position?Value:
                (R.Operation==EAircraftTrimOperation::Reset?T.InitialPosition:Base+
                (R.Operation==EAircraftTrimOperation::Step?FMath::Sign(Value)*T.ClickStep:Value));
            A.Target=FMath::Clamp(A.Target,-1.f,1.f);A.Mode=EAircraftTrimMode::Position;A.RateInput=0;
        }
    }
    for(int32 I=0;I<3;++I)
    {
        auto& A=S.Output.Axis(I);const auto& T=C.PilotTrim.Axis(I);
        A.Status&=AircraftTrimStatus::Disabled|AircraftTrimStatus::ProtectionLimited|AircraftTrimStatus::AutoTransferLimited;
        if(Commands.RejectedOperations>0)A.Status|=AircraftTrimStatus::TransportRejected;
        if(!T.bEnabled){A.Status|=AircraftTrimStatus::Disabled;continue;}
        const double Delta=A.Mode==EAircraftTrimMode::Rate?double(A.RateInput)*Dt*(A.RateInput>=0?T.PositiveRatePerSecond:T.NegativeRatePerSecond):
            FMath::Clamp(double(A.Target)-A.Position,-double(T.NegativeRatePerSecond)*Dt,double(T.PositiveRatePerSecond)*Dt);
        const float Old=A.Position;
        A.Position=float(FMath::Clamp(double(A.Position)+Delta,-1.0,1.0));
        if(A.Mode==EAircraftTrimMode::Rate)A.Target=A.Position;
        if(A.Position!=Old)A.Status|=AircraftTrimStatus::Moving;
        if(FMath::Abs(A.Position)>=1)A.Status|=AircraftTrimStatus::Endpoint;
    }
}
