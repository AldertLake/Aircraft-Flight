// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/PhysicsControls.h"
#include "Aerodynamics/AircraftAeroCoefficientMath.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Configuration/AircraftConfigSnapshot.h"
#include "Atmosphere/PhysicsAtmosphere.h"

float StepNormalizedActuator_Internal(double DtSeconds,float CommandFraction,
    double ExtensionSeconds,double RetractionSeconds,double& AchievedFraction)
{
    const double Target=FMath::IsFinite(CommandFraction)?FMath::Clamp(double(CommandFraction),0.0,1.0):0.0;
    const double TravelSeconds=Target>AchievedFraction ? ExtensionSeconds:RetractionSeconds;
    if(FMath::IsFinite(DtSeconds)&&DtSeconds>0 && FMath::IsFinite(TravelSeconds)&&TravelSeconds>0)
    {
        // Mechanical stroke and authored drive speed, not an aerodynamic force filter.
        const double Travel=DtSeconds/TravelSeconds;
        AchievedFraction+=FMath::Clamp(Target-AchievedFraction,-Travel,Travel);
    }
    return float(AchievedFraction);
}

float StepFlapActuator_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    float CommandFraction,FAircraftPhysicsState& State)
{
    return StepNormalizedActuator_Internal(Step.DtSeconds,CommandFraction,
        Config.Aerodynamics.FlapExtensionTimeSeconds,Config.Aerodynamics.FlapRetractionTimeSeconds,State.FlapFraction);
}

float StepAirbrakeActuator_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    float CommandFraction,FAircraftPhysicsState& State)
{
    return StepNormalizedActuator_Internal(Step.DtSeconds,CommandFraction,
        Config.Aerodynamics.AirbrakeExtensionTimeSeconds,Config.Aerodynamics.AirbrakeRetractionTimeSeconds,State.AirbrakeFraction);
}

float ShapeInput_Internal(float Input, float Exponent)
{
    Input=FMath::IsFinite(Input)?FMath::Clamp(Input,-1.f,1.f):0.f;
    return FMath::Sign(Input) * FMath::Pow(FMath::Abs(Input), Exponent);
}

float ComputeAxisAuthority_Internal(const FAircraftCurveTablePoolPhysics& Pool, FAircraftCurveHandle Curve, float Airspeed,
    float DynPressure, float RefDynPressure,
    float SpeedFactor)
{
    const float Auth = Curve.IsValid()
        ? EvaluateCurve_Internal(Pool, Curve, Airspeed, 1.f)
        : FMath::Clamp(DynPressure / FMath::Max(RefDynPressure, 1.f), 0.f, 2.5f);
    return Auth * SpeedFactor;
}


namespace
{
double AxisComponent(const FVector& V,int32 Axis){return Axis==0?V.X:(Axis==1?V.Y:V.Z);}
void SetAxisComponent(FVector& V,int32 Axis,float Value){if(Axis==0)V.X=Value;else if(Axis==1)V.Y=Value;else V.Z=Value;}

bool SolveSymmetric3(const double M[3][3],const FVector& R,FVector& Out)
{
    // The free DLS matrix is SPD for lambda > 0, including rank-deficient
    // installations. Cholesky avoids an absolute determinant cutoff whose
    // units/scale incorrectly reject otherwise well-conditioned reduced solves.
    double L[3][3]{};
    for(int32 I=0;I<3;++I)for(int32 J=0;J<=I;++J)
    {
        double V=M[I][J];
        for(int32 K=0;K<J;++K)V-=L[I][K]*L[J][K];
        if(!FMath::IsFinite(V)||(I==J&&V<=0))return false;
        L[I][J]=I==J?FMath::Sqrt(V):V/L[J][J];
    }
    double Y[3]{},X[3]{};
    const double RHS[3]={R.X,R.Y,R.Z};
    for(int32 I=0;I<3;++I)
    {
        double V=RHS[I];for(int32 J=0;J<I;++J)V-=L[I][J]*Y[J];
        Y[I]=V/L[I][I];
    }
    for(int32 I=2;I>=0;--I)
    {
        double V=Y[I];for(int32 J=I+1;J<3;++J)V-=L[J][I]*X[J];
        X[I]=V/L[I][I];
    }
    Out=FVector(X[0],X[1],X[2]);
    return !Out.ContainsNaN();
}

const FAircraftDamageTargetPhysics* SurfaceDamageTarget(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage,int32 SurfaceIndex,const FAircraftDamageTargetState*& OutState,
    bool& bOutParentSuppressed)
{
    OutState=nullptr;bOutParentSuppressed=false;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Target=Config.Damage.Targets[I];
        if(Target.TargetType!=EAircraftDamageTargetType::ControlSurface||Target.DomainIndex!=SurfaceIndex)continue;
        OutState=&Damage.Targets[I];
        int32 Parent=Target.ParentTargetIndex;
        for(uint8 Depth=0;Parent>=0&&Depth<Config.Damage.TargetCount;++Depth)
        {
            if(Parent>=Config.Damage.TargetCount)break;
            if(Damage.Targets[Parent].bSevered){bOutParentSuppressed=true;break;}
            Parent=Config.Damage.Targets[Parent].ParentTargetIndex;
        }
        return &Target;
    }
    return nullptr;
}

// Invert the surface travel convention used by AllocateControl. Neutral includes
// fixed/automatic trim and is clamped to the same mechanical stops.
float TrimMap(float P,float Minimum,float Maximum){return P>=0?P*Maximum:-P*Minimum;}
void ResolvePilotTrim(const FAircraftControlPhysicsConfig& C,FAircraftBuiltInControlState& S,FAircraftTrimOutput& O)
{
    O.AppliedSurfaceRadians=O.ReferenceOffsets=FVector::ZeroVector;O.TrimCASMps=C.TrimCalibratedAirspeedMps;
    const bool FBW=!C.NativePolicy.bDirectSurface && !C.NativePolicy.bArcadeRate;
    for(int32 I=0;I<3;++I)
    {
        const auto& T=C.PilotTrim.Axis(I);auto& A=O.Axis(I);
        A.Status&=~(AircraftTrimStatus::ProtectionLimited|AircraftTrimStatus::AutoTransferLimited);
        if(!T.bEnabled){A.Status|=AircraftTrimStatus::Disabled;continue;}
        A.Status&=~AircraftTrimStatus::Disabled;
        if(C.NativePolicy.bArcadeRate)
            O.ReferenceOffsets[I]=TrimMap(A.Position,T.ArcadeMinimumRateRadiansPerSecond,T.ArcadeMaximumRateRadiansPerSecond);
        else
        {
            O.AppliedSurfaceRadians[I]=TrimMap(A.Position,T.SurfaceMinimumRadians,T.SurfaceMaximumRadians)*(FBW?S.GroundControlBlend:1.f);
            if(FBW)
            {
                if(I==1&&C.NativePolicy.bSpeedReference)
                {
                    const float Delta=A.Position>=0?A.Position*(C.TrimCalibratedAirspeedMps-C.PilotTrim.MinimumCASMps):
                        A.Position*(C.PilotTrim.MaximumCASMps-C.TrimCalibratedAirspeedMps);
                    O.TrimCASMps=C.TrimCalibratedAirspeedMps-(1.f-S.GroundControlBlend)*Delta;
                }
                else O.ReferenceOffsets[I]=(1.f-S.GroundControlBlend)*TrimMap(A.Position,T.ReferenceMinimum,T.ReferenceMaximum);
            }
        }
    }
}
float SurfaceNeutral(const FAircraftActuatorPhysics& A,const FVector& FixedTrim,float AutoTrim)
{
    return FMath::Clamp(float(FVector::DotProduct(A.Allocation,FixedTrim))+float(A.Allocation.Y)*AutoTrim,A.MinRadians,A.MaxRadians);
}

float SurfaceControlCoordinate(const FAircraftActuatorPhysics& A,float Angle,float Neutral)
{
    const float Delta=Angle-Neutral;
    const float Travel=Delta>=0.f?FMath::Max(A.MaxRadians,0.001f):FMath::Max(-A.MinRadians,0.001f);
    return Delta/Travel;
}

void UpdateGroundControl(const FAircraftControlPhysicsConfig& C,const FAircraftControlSensorState& Sensors,
    double Dt,FAircraftBuiltInControlState& State)
{
    if(!State.bGroundControlInitialized)
    {
        State.bGroundControlInitialized=true;
        State.bGroundControlTarget=Sensors.bHasGroundContact;
        State.GroundControlBlend=Sensors.bHasGroundContact?1.f:0.f;
        State.LastAirborneNormalLoadG=Sensors.bHasGroundContact?C.TrimNormalLoadG:Sensors.PreviousNormalLoadG;
    }
    if(Sensors.bHasGroundContact)
    {
        State.GroundContactFreeSeconds=0;
        State.bGroundControlTarget=true;
    }
    else
    {
        State.GroundContactFreeSeconds+=Dt;
        if(State.GroundContactFreeSeconds>=C.GroundContactReleaseSeconds)State.bGroundControlTarget=false;
        if(!State.bGroundControlTarget)State.LastAirborneNormalLoadG=Sensors.PreviousNormalLoadG;
    }
    // Observe contact at solver cadence, even when a brief contact/release
    // falls entirely between scheduled FCS samples. Consume on airborne reentry.
    if(State.bGroundControlTarget)State.bPrimeControlDerivativeAfterGround=true;
    State.GroundControlBlend=FMath::FInterpConstantTo(State.GroundControlBlend,
        State.bGroundControlTarget?1.f:0.f,float(Dt),1.f/FMath::Max(C.GroundTransitionSeconds,0.001f));
}

bool HasAppliedSurfaceDamage(const FAircraftPhysicsConfig& Config,const FAircraftDamageState& Damage)
{
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
        if(Config.Damage.Targets[I].TargetType==EAircraftDamageTargetType::ControlSurface&&
            Damage.Targets[I].AppliedDamage>0)return true;
    return false;
}

FVector ApplyInertiaFRD(const FAircraftBuiltInControlObservations& Input,const FVector& A)
{
    const FVector D=Input.InertiaDiagonalKgM2;
    const FVector O=Input.InertiaOffDiagonalKgM2;
    // Polar UE -> FRD tensor flips the XZ and YZ entries; axial vectors remain FRD here.
    return FVector(D.X*A.X+O.X*A.Y-O.Y*A.Z,
        O.X*A.X+D.Y*A.Y-O.Z*A.Z,
        -O.Y*A.X-O.Z*A.Y+D.Z*A.Z);
}
}

FAircraftHingeInterval ComputeHingeInterval_Internal(const FAircraftActuatorPhysics& A,
    float Q,float Alpha,float TrimTab,float AvailableTorque,float CurrentAngle)
{
    FAircraftHingeInterval R{A.MinRadians,A.MaxRadians,0,false};
    const float Scale=FMath::Max(0.f,Q)*FMath::Max(0.f,A.HingeAreaM2)*FMath::Max(0.f,A.HingeChordM);
    const float Base=A.HingeCh0+A.HingeChAlpha*Alpha+A.TrimTabInfluence*TrimTab;
    R.HingeMomentNm=Scale*(Base+A.HingeChDelta*CurrentAngle);
    if(Scale<=UE_SMALL_NUMBER)return R;
    if(FMath::Abs(A.HingeChDelta)<=UE_SMALL_NUMBER)
    {
        if(FMath::Abs(R.HingeMomentNm)>AvailableTorque)
        {
            R.MinimumRadians=R.MaximumRadians=R.HingeMomentNm>0?A.MaxRadians:A.MinRadians;
            R.bBlowbackLimited=true;
        }
        return R;
    }
    // A positive hinge slope is destabilizing. Outside its holdable interval,
    // passive motion follows H away from equilibrium, not back toward it.
    if(A.HingeChDelta>0.f&&FMath::Abs(R.HingeMomentNm)>FMath::Max(0.f,AvailableTorque))
    {
        R.MinimumRadians=R.MaximumRadians=R.HingeMomentNm>0?A.MaxRadians:A.MinRadians;
        R.bBlowbackLimited=true;return R;
    }
    const float CoefficientLimit=FMath::Max(0.f,AvailableTorque)/Scale;
    float First=(-CoefficientLimit-Base)/A.HingeChDelta;
    float Second=(CoefficientLimit-Base)/A.HingeChDelta;
    if(First>Second)Swap(First,Second);
    R.MinimumRadians=FMath::Max(A.MinRadians,First);
    R.MaximumRadians=FMath::Min(A.MaxRadians,Second);
    if(R.MinimumRadians>R.MaximumRadians)
    {
        // H is the aerodynamic torque in the positive deflection direction.
        // No holdable angle exists: a uniformly signed overpowering load drives
        // the surface to that signed mechanical stop, regardless of slope.
        R.MinimumRadians=R.MaximumRadians=R.HingeMomentNm>0?A.MaxRadians:A.MinRadians;
    }
    R.bBlowbackLimited=R.MinimumRadians>A.MinRadians+KINDA_SMALL_NUMBER||R.MaximumRadians<A.MaxRadians-KINDA_SMALL_NUMBER;
    return R;
}

static bool ReconstructControlCoordinates(const FAircraftControlAllocationConfig& C,const float* Angles,
    const FAircraftResolvedControlTrim& Trim,uint32 UnavailableMask,bool bInvertAllocator,FVector& Out)
{
    Out=FVector::ZeroVector;
    FVector Sum=FVector::ZeroVector;
    double Gram[3][3]{};
    FVector Basis[3];int32 Rank=0;
    for(uint8 I=0;I<C.ActuatorsCount;++I)
    {
        const auto& A=C.Actuators[I];const FVector& B=A.Allocation;
        if(bInvertAllocator && A.MaxRadians-A.MinRadians<1.e-5f)continue;
        const float Neutral=SurfaceNeutral(A,Trim.FixedRadians,Trim.AutoPitchRadians);
        if((UnavailableMask&(uint32(1)<<I))==0)
        {
            if(!FMath::IsFinite(Angles[I])||!FMath::IsFinite(Neutral)||B.ContainsNaN())return false;
            Sum+=B*SurfaceControlCoordinate(A,Angles[I],Neutral);
        }
        if(C.AllocationMode==EAircraftControlAllocationMode::DampedLeastSquares && !bInvertAllocator)continue;
        // Preserve the installed mixer when an actuator is lost. Renormalizing
        // surviving surfaces would hide the authority that disappeared.
        for(int32 J=0;J<3;++J)for(int32 K=0;K<3;++K)
            Gram[J][K]+=double(AxisComponent(B,J))*AxisComponent(B,K);
        FVector Candidate=B;
        for(int32 J=0;J<Rank;++J)Candidate-=Basis[J]*FVector::DotProduct(Candidate,Basis[J]);
        if(Candidate.SizeSquared()>1.e-10&&Rank<3)Basis[Rank++]=Candidate.GetSafeNormal();
    }
    if(Sum.ContainsNaN())return false;
    if(C.AllocationMode==EAircraftControlAllocationMode::DampedLeastSquares && !bInvertAllocator)
    {Out=Sum;return true;}
    // Authored mixer is n=B^T u. Recover u with the full Gram matrix, not
    // independent axis denominators (which fail for coupled surfaces).
    if(Rank==0)return true;
    double Augmented[3][4]{};
    for(int32 J=0;J<Rank;++J)
    {
        Augmented[J][Rank]=FVector::DotProduct(Basis[J],Sum);
        for(int32 K=0;K<Rank;++K)
            for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B)
                Augmented[J][K]+=AxisComponent(Basis[J],A)*Gram[A][B]*AxisComponent(Basis[K],B);
    }
    for(int32 J=0;J<Rank;++J)
    {
        int32 Pivot=J;
        for(int32 K=J+1;K<Rank;++K)if(FMath::Abs(Augmented[K][J])>FMath::Abs(Augmented[Pivot][J]))Pivot=K;
        if(!FMath::IsFinite(Augmented[Pivot][J])||FMath::Abs(Augmented[Pivot][J])<1.e-12)return false;
        for(int32 K=J;K<=Rank;++K)Swap(Augmented[J][K],Augmented[Pivot][K]);
        const double Divisor=Augmented[J][J];
        for(int32 K=J;K<=Rank;++K)Augmented[J][K]/=Divisor;
        for(int32 Row=0;Row<Rank;++Row)if(Row!=J)
        {
            const double Factor=Augmented[Row][J];
            for(int32 K=J;K<=Rank;++K)Augmented[Row][K]-=Factor*Augmented[J][K];
        }
    }
    FVector Result=FVector::ZeroVector;
    for(int32 J=0;J<Rank;++J)Result+=Basis[J]*Augmented[J][Rank];
    if(bInvertAllocator && C.AllocationMode==EAircraftControlAllocationMode::DampedLeastSquares)
        Result=Sum+FMath::Max(C.AllocationDamping,1.e-5f)*Result;
    if(Result.ContainsNaN())return false;
    Out=Result;return true;
}

FVector ReconstructControl_Internal(const FAircraftControlAllocationConfig& C,const float* Angles,
    const FAircraftResolvedControlTrim& Trim,uint32 UnavailableMask)
{
    FVector Result;
    ReconstructControlCoordinates(C,Angles,Trim,UnavailableMask,false,Result);
    return Result;
}

static uint32 UnavailableControlSurfaces(const FAircraftPhysicsConfig& Config,const FAircraftDamageState& Damage)
{
    uint32 UnavailableMask=0;
    for(uint8 I=0;I<Config.Controls.ActuatorsCount;++I)
    {
        const auto& A=Config.Controls.Actuators[I];
        const FAircraftDamageTargetState* DamageState=nullptr;bool bParentSuppressed=false;
        SurfaceDamageTarget(Config,Damage,I,DamageState,bParentSuppressed);
        if(A.StationIndex<0||A.StationIndex>=Config.Geometry.StationsCount||
            A.StationIndex>=AircraftLimits::MaxAeroStations||bParentSuppressed||
            (DamageState&&DamageState->bSevered))UnavailableMask|=uint32(1)<<I;
    }
    return UnavailableMask;
}

FAircraftResolvedControlTrim ResolveControlTrim_Internal(const FAircraftControlPhysicsConfig& C,
    float GroundBlend,float AirborneAutoTrimPitchRadians)
{
    const float Weight=FMath::Clamp(GroundBlend,0.f,1.f);
    return {FMath::Lerp(C.TrimRadians,C.GroundTrimRadians,Weight),
        (1.f-Weight)*AirborneAutoTrimPitchRadians};
}

bool AllocateControl_Internal(const FAircraftControlAllocationConfig& C,const FVector& Demand,
    const FAircraftResolvedControlTrim& Trim,const float* CurrentAngles,float* OutDesired,bool& bOutFault,
    FVector* OutTrackingReference,FAircraftAllocationDiagnostics* Diagnostics)
{
    if(Diagnostics)*Diagnostics={};
    bOutFault=false;
    if(OutTrackingReference)*OutTrackingReference=Demand;
    if(!OutDesired||C.ActuatorsCount==0||C.ActuatorsCount>AircraftLimits::MaxActuators)
    {bOutFault=true;return false;}
    float Normalized[AircraftLimits::MaxActuators]{};
    float Lower[AircraftLimits::MaxActuators]{},Upper[AircraftLimits::MaxActuators]{};
    for(uint8 I=0;I<C.ActuatorsCount;++I)
    {
        Lower[I]=C.Actuators[I].MinRadians<0.f?-1.f:0.f;
        Upper[I]=C.Actuators[I].MaxRadians>0.f?1.f:0.f;
    }
    if(C.AllocationMode==EAircraftControlAllocationMode::AuthoredMixer)
    {
        if(Diagnostics)Diagnostics->Termination=EAircraftAllocationTermination::AuthoredMixer;
        for(uint8 I=0;I<C.ActuatorsCount;++I)
            Normalized[I]=FMath::Clamp(float(FVector::DotProduct(C.Actuators[I].Allocation,Demand)),Lower[I],Upper[I]);
    }
    else
    {
        // Feasible primal active-set solve of
        // min ||B*n-Demand||^2 + lambda*||n||^2 subject to Lower <= n <= Upper.
        // A bound is added at the first blocking step and released if its KKT
        // multiplier has the wrong sign. Every intermediate iterate is feasible.
        const double Lambda=FMath::Max(C.AllocationDamping,1.e-5f);
        double N[AircraftLimits::MaxActuators]{},FreeOptimum[AircraftLimits::MaxActuators]{};
        int8 Active[AircraftLimits::MaxActuators]{}; // -1 lower, +1 upper, 2 pinned
        for(uint8 I=0;I<C.ActuatorsCount;++I)
            if(Upper[I]==Lower[I]){Active[I]=2;N[I]=Lower[I];}
        FVector UnconstrainedControl=FVector::ZeroVector;
        bool bSolvedUnconstrained=false,bOptimal=false,bNumericalFailure=false;
        // Fixed cap protects PT scheduling. Exhaustion is an explicit fault,
        // never a claimed optimum. Strict convexity and first-blocker pivots
        // normally terminate in only a few passes for this bounded installation.
        constexpr int32 MaximumPasses=16;
        for(int32 Pass=0;Pass<MaximumPasses;++Pass)
        {
            if(Diagnostics)Diagnostics->Passes=Pass+1;
            FVector Residual=Demand;double Matrix[3][3]{};
            for(int32 Axis=0;Axis<3;++Axis)Matrix[Axis][Axis]=Lambda;
            for(uint8 I=0;I<C.ActuatorsCount;++I)
            {
                const FVector& B=C.Actuators[I].Allocation;
                if(Active[I])Residual-=B*N[I];
                else for(int32 A=0;A<3;++A)for(int32 K=0;K<3;++K)
                    Matrix[A][K]+=double(AxisComponent(B,A))*AxisComponent(B,K);
            }
            FVector Dual;
            if(!SolveSymmetric3(Matrix,Residual,Dual)){bNumericalFailure=true;break;}
            for(uint8 I=0;I<C.ActuatorsCount;++I)
            {
                FreeOptimum[I]=Active[I]?N[I]:FVector::DotProduct(C.Actuators[I].Allocation,Dual);
                bNumericalFailure|=!FMath::IsFinite(FreeOptimum[I]);
            }
            if(bNumericalFailure)break;
            if(Pass==0)
            {
                bSolvedUnconstrained=true;
                for(uint8 I=0;I<C.ActuatorsCount;++I)
                    UnconstrainedControl+=C.Actuators[I].Allocation*FreeOptimum[I];
            }
            double Fraction=1;int32 Blocking=INDEX_NONE;int8 BlockingSide=0;
            for(uint8 I=0;I<C.ActuatorsCount;++I)if(!Active[I])
            {
                const double Direction=FreeOptimum[I]-N[I];
                const int8 Side=FreeOptimum[I]<Lower[I]?-1:(FreeOptimum[I]>Upper[I]?1:0);
                if(!Side)continue;
                const double Step=(double(Side<0?Lower[I]:Upper[I])-N[I])/Direction;
                if(Step<Fraction){Fraction=Step;Blocking=I;BlockingSide=Side;}
            }
            double Candidate[AircraftLimits::MaxActuators]{};
            for(uint8 I=0;I<C.ActuatorsCount;++I)
            {
                Candidate[I]=Active[I]?N[I]:N[I]+Fraction*(FreeOptimum[I]-N[I]);
                bNumericalFailure|=!FMath::IsFinite(Candidate[I]);
            }
            // Keep the preceding finite feasible iterate on numerical failure.
            if(bNumericalFailure)break;
            for(uint8 I=0;I<C.ActuatorsCount;++I)N[I]=Candidate[I];
            if(Blocking!=INDEX_NONE)
            {N[Blocking]=BlockingSide<0?Lower[Blocking]:Upper[Blocking];Active[Blocking]=BlockingSide;continue;}
            FVector Error=-Demand;
            for(uint8 I=0;I<C.ActuatorsCount;++I)Error+=C.Actuators[I].Allocation*N[I];
            int32 Release=INDEX_NONE;double Worst=1.e-10*(1+Demand.Size());
            for(uint8 I=0;I<C.ActuatorsCount;++I)if(Active[I]==-1||Active[I]==1)
            {
                const double Gradient=FVector::DotProduct(C.Actuators[I].Allocation,Error)+Lambda*N[I];
                const double Violation=Active[I]==-1?-Gradient:Gradient;
                if(Violation>Worst){Worst=Violation;Release=I;}
            }
            if(Release==INDEX_NONE){bOptimal=true;break;}
            Active[Release]=0;
        }
        if(Diagnostics)
        {
            Diagnostics->bOptimal=bOptimal;
            Diagnostics->bCeilingExhausted=!bOptimal&&!bNumericalFailure&&Diagnostics->Passes==MaximumPasses;
            Diagnostics->Termination=bNumericalFailure?EAircraftAllocationTermination::NumericalFailure:
                (bOptimal?EAircraftAllocationTermination::Converged:EAircraftAllocationTermination::PassCeiling);
        }
        bOutFault|=!bOptimal;
        for(uint8 I=0;I<C.ActuatorsCount;++I)Normalized[I]=float(N[I]);
        // Detect demand outside the installed allocation span. Magnitude beyond
        // the mechanical stops is ordinary saturation, not a matrix fault.
        FVector Basis[3];int32 Rank=0;
        for(uint8 I=0;I<C.ActuatorsCount;++I)
        {
            if(Upper[I]-Lower[I]<1.e-5f)continue;
            FVector Candidate=C.Actuators[I].Allocation;
            for(int32 J=0;J<Rank;++J)Candidate-=Basis[J]*FVector::DotProduct(Candidate,Basis[J]);
            if(Candidate.SizeSquared()>1.e-6f&&Rank<3)Basis[Rank++]=Candidate.GetSafeNormal();
        }
        FVector Unreachable=Demand;
        for(int32 J=0;J<Rank;++J)Unreachable-=Basis[J]*FVector::DotProduct(Demand,Basis[J]);
        if(Unreachable.Size()>0.15f)bOutFault=true;
        // Regularization is an allocation preference, not lost authority.
        // Compare stops against the unconstrained regularized result, while
        // retaining out-of-span demand so missing axes still back-calculate.
        if(OutTrackingReference&&bSolvedUnconstrained && !(UnconstrainedControl+Unreachable).ContainsNaN())*OutTrackingReference=UnconstrainedControl+Unreachable;
    }
    for(uint8 I=0;I<C.ActuatorsCount;++I)
    {
        const auto& A=C.Actuators[I];
        const float Deflection=Normalized[I]>=0?Normalized[I]*A.MaxRadians:-Normalized[I]*A.MinRadians;
        const float Neutral=SurfaceNeutral(A,Trim.FixedRadians,Trim.AutoPitchRadians);
        OutDesired[I]=FMath::Clamp(Deflection+Neutral,A.MinRadians,A.MaxRadians);
        if(!FMath::IsFinite(OutDesired[I])){OutDesired[I]=CurrentAngles?CurrentAngles[I]:0;bOutFault=true;}
    }
    return true;
}

void StepBuiltInControlCore_Internal(const FAircraftStepContext& Step,const FAircraftControlPhysicsConfig& C,
    const FAircraftCurveTablePoolPhysics& Tables,const FFlightControlInput& Pilot,
    const FAircraftBuiltInControlObservations& Observations,FAircraftTrimOutput& TrimOutput,
    FAircraftBuiltInControlState& State,FAircraftControlStepResult& Out,FAircraftControlDiagnostics* Diagnostics,bool bActivationSample)
{
    const auto& Sensors=Observations.Sensors;
    Out={};
    if(!State.bControlInitialized)
    {
        State.bControlInitialized=true;
        for(uint8 I=0;I<C.ActuatorsCount;++I)State.DesiredRadians[I]=Observations.AnglesRadians[I];
    }
    uint32 TransitionStatus=0;
    const FVector Shaped(ShapeInput_Internal(Pilot.RollInput,C.RollInputExponent),
        ShapeInput_Internal(Pilot.PitchInput,C.PitchInputExponent),ShapeInput_Internal(Pilot.YawInput,C.YawInputExponent));
    if(C.NativePolicy.bArcadeRate)
    {
        ResolvePilotTrim(C,State,TrimOutput);
        State.ControlStatus=TransitionStatus;
        const float SpeedFactor=FMath::Clamp(Sensors.AirData.TAS/FMath::Max(C.MinControllableAirspeed,1.f),0.f,1.f);
        const float RefQ=0.5f*Sensors.AirData.Density*FMath::Square(C.ReferenceAuthoritySpeed);
        float PitchAuthority=ComputeAxisAuthority_Internal(Tables,C.PitchAuthorityCurve,Sensors.AirData.TAS,
            Sensors.AirData.DynamicPressure,RefQ,SpeedFactor);
        const float RollAuthority=ComputeAxisAuthority_Internal(Tables,C.RollAuthorityCurve,Sensors.AirData.TAS,
            Sensors.AirData.DynamicPressure,RefQ,SpeedFactor);
        const float YawAuthority=ComputeAxisAuthority_Internal(Tables,C.YawAuthorityCurve,Sensors.AirData.TAS,
            Sensors.AirData.DynamicPressure,RefQ,SpeedFactor);
        if(C.bGLoadControlReduction)
        {
            const float G=FMath::Abs(Sensors.PreviousNormalLoadG);
            const float Limit=Sensors.PreviousNormalLoadG>=0.f?Observations.PositiveStructuralG:Observations.NegativeStructuralG;
            const float Fraction=FMath::Clamp((G-C.GLoadAuthorityReductionOnset)/
                FMath::Max(Limit-C.GLoadAuthorityReductionOnset,0.1f),0.f,1.f);
            PitchAuthority*=FMath::Lerp(1.f,C.GLoadAuthorityMinFraction,Fraction);
        }
        const FVector Desired((FMath::DegreesToRadians(C.MaxRollRate)*Shaped.X+TrimOutput.ReferenceOffsets.X)*RollAuthority,
            (FMath::DegreesToRadians(C.MaxPitchRate)*Shaped.Y+TrimOutput.ReferenceOffsets.Y)*PitchAuthority,
            (FMath::DegreesToRadians(C.MaxYawRate)*Shaped.Z+TrimOutput.ReferenceOffsets.Z)*YawAuthority);
        FVector Measured=Sensors.AngularVelocityFRD;
        Measured.Z*=Sensors.GroundYawDamperScale;
        const float MaxGain=0.8f/FMath::Max(float(Step.DtSeconds),JetPhysics::kMaxSubstepDt);
        const FVector Accel((Desired.X-Measured.X)*FMath::Clamp(C.ControlResponseGain*C.RollMomentScale,0.f,MaxGain),
            (Desired.Y-Measured.Y)*FMath::Clamp(C.ControlResponseGain*C.PitchMomentScale,0.f,MaxGain),
            (Desired.Z-Measured.Z)*FMath::Clamp(C.ControlResponseGain*C.YawMomentScale,0.f,MaxGain));
        Out.ArcadeLoads.MomentBodyNm=ApplyInertiaFRD(Observations,Accel);
        Out.bUseArcadeLoads=true;
        State.ControllerCommand=Shaped;
        State.AchievedVirtualControl=FVector::ZeroVector;
        State.AllocatedVirtualControl=FVector::ZeroVector;
        State.AllocationTrackingReference=FVector::ZeroVector;
        State.ActuatorAuthorityLoss=FVector::ZeroVector;
        State.AutothrottleMinimum=0;
        State.bAlphaFloorActive=false;
        return;
    }

    // Compatible live disable takes effect even between scheduled FCS samples.
    // Detection retains its own hysteresis; only enabled autothrottle owns a floor.
    if(!C.bEnableAutothrottle)
    {State.AutothrottleMinimum=0;State.ControlStatus&=~uint32(EAircraftControlStatus::Autothrottle);}
    if(C.ActuatorsCount==0)
    {TransitionStatus|=uint32(EAircraftControlStatus::AllocationFault);State.ControlStatus|=uint32(EAircraftControlStatus::AllocationFault);}
    UpdateGroundControl(C,Sensors,Step.DtSeconds,State);
    if(State.FCSTickCount==0)
    {
        ResolvePilotTrim(C,State,TrimOutput);
        State.AppliedControlTrim=ResolveControlTrim_Internal(C,State.GroundControlBlend,State.AutoTrimPitchRadians);
        State.AppliedControlTrim.FixedRadians+=TrimOutput.AppliedSurfaceRadians;
    }
    State.ControlElapsed+=Step.DtSeconds;
    // Limit catch-up work without accumulating a time debt when the solver is
    // coarser than 16 authored FCS periods. Integrate the elapsed time at the
    // achievable cadence and expose the degraded schedule in telemetry.
    constexpr int32 MaximumTicksPerStep=16;
    const double AuthoredPeriod=FMath::Max(double(C.PeriodSeconds),.001);
    const double Period=FMath::Max(AuthoredPeriod,Step.DtSeconds/MaximumTicksPerStep);
    if(Period>AuthoredPeriod)TransitionStatus|=uint32(EAircraftControlStatus::ScheduleLimited);
    // Activation must publish one command and consume this step's evaluation.
    // The ordinary scheduler is unchanged for all subsequent solver steps.
    if(bActivationSample)State.ControlElapsed=Period;
    int32 Ticks=0;
    while(State.ControlElapsed+1.e-9>=Period&&Ticks++<MaximumTicksPerStep)
    {
        State.ControlElapsed-=Period;++State.FCSTickCount;
        State.ControlStatus=TransitionStatus;
        ResolvePilotTrim(C,State,TrimOutput);
        auto& PilotTrim=TrimOutput;
        FVector Demand=Shaped;
        FVector DirectAllocationDemand=Demand;
        FVector Error=FVector::ZeroVector;
        const FVector GravityFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(
            Observations.BodyToWorldUE.UnrotateVector(FVector(0,0,-9.80665f)));
        // Body down includes cos(pitch). Normalize its Y/Z projection so a
        // wings-level climb cannot be mistaken for bank compensation.
        const float BankPlaneGravity=FMath::Sqrt(FMath::Square(GravityFRD.Y)+FMath::Square(GravityFRD.Z));
        const float BankCosine=GravityFRD.Z/FMath::Max(BankPlaneGravity,0.001f);
        const float BankWeight=FMath::Clamp((BankCosine-0.173648f)/0.168372f,0.f,1.f);
        const float PitchWeight=FMath::Clamp((0.5f-FMath::Abs(GravityFRD.X)/9.80665f)/0.2f,0.f,1.f);
        const float SpeedWeight=FMath::Clamp((Sensors.AirData.TAS-FMath::Max(C.MinControllableAirspeed,1.f))/10.f,0.f,1.f);
        const float AirborneTurnWeight=BankWeight*PitchWeight*SpeedWeight;
        const float AirborneTurnYawRate=AirborneTurnWeight*GravityFRD.Y/FMath::Max(Sensors.AirData.TAS,1.f);
        const float AirborneTurnPitchRate=AirborneTurnWeight*FMath::Square(GravityFRD.Y)/
            (FMath::Max(Sensors.AirData.TAS,1.f)*FMath::Max(GravityFRD.Z,1.7f));
        const float TurnWeight=(1.f-State.GroundControlBlend)*BankWeight*PitchWeight*SpeedWeight;
        const float TurnYawRate=TurnWeight*GravityFRD.Y/FMath::Max(Sensors.AirData.TAS,1.f);
        const float TurnPitchRate=TurnWeight*FMath::Square(GravityFRD.Y)/
            (FMath::Max(Sensors.AirData.TAS,1.f)*FMath::Max(GravityFRD.Z,1.7f));
        const float BankTrimLoad=FMath::Min(C.TrimNormalLoadG/FMath::Max(BankCosine,0.173648f),C.PositiveGLimit);
        const float BaseTrimLoad=FMath::Lerp(C.TrimNormalLoadG,BankTrimLoad,TurnWeight);
        const float TrimLoad=FMath::Clamp(BaseTrimLoad+float(PilotTrim.ReferenceOffsets.Y),C.NegativeGLimit,C.PositiveGLimit);
        const FVector RateNormalized(Sensors.AngularVelocityFRD.X/FMath::Max(FMath::DegreesToRadians(C.MaxRollRate),0.01f),0,
            (Sensors.AngularVelocityFRD.Z-TurnYawRate)*Sensors.GroundYawDamperScale/
            FMath::Max(FMath::DegreesToRadians(C.MaxYawRate),0.01f));
        Error.X=Demand.X+float(PilotTrim.ReferenceOffsets.X)/FMath::Max(FMath::DegreesToRadians(C.MaxRollRate),0.01f)-(1.f-State.GroundControlBlend)*RateNormalized.X;
        Error.Z=Demand.Z-RateNormalized.Z;
        // Beta is numerically arbitrary at rest. Use the same reliable-airflow
        // onset as turn feedback and the ground handoff for both P and I paths.
        const float SideslipCorrection=(1.f-State.GroundControlBlend)*SpeedWeight*
            FMath::Clamp((Sensors.AirData.BetaRadians+float(PilotTrim.ReferenceOffsets.Z)/FMath::Max(1.f-State.GroundControlBlend,SMALL_NUMBER))/0.35f,-1.f,1.f);
        Error.Z+=0.5f*SideslipCorrection;
        float MeasuredCStar=Sensors.PreviousNormalLoadG+(C.CStarCrossoverSpeedMps/9.80665f)*
            (Sensors.AngularVelocityFRD.Y-TurnPitchRate);
        float DemandedCStar=TrimLoad+(Demand.Y>=0?Demand.Y*(C.PositiveGLimit-TrimLoad):
            Demand.Y*(TrimLoad-C.NegativeGLimit));
        if(C.NativePolicy.bSpeedReference)
            DemandedCStar+=C.CStarUSpeedGainPerMps*(Sensors.AirData.CAS-PilotTrim.TrimCASMps);
        const float UnprotectedDemand=DemandedCStar;
        DemandedCStar=FMath::Clamp(DemandedCStar,C.NegativeGLimit,C.PositiveGLimit);
        if(!FMath::IsNearlyEqual(DemandedCStar,UnprotectedDemand))
            State.ControlStatus|=uint32(EAircraftControlStatus::GLimited);
        float AlphaRecovery=0.f;
        if(C.bEnableAlphaProtection && Sensors.AirData.TAS>=FMath::Max(C.MinControllableAirspeed,1.f))
        {
            const float Alpha=Sensors.AirData.AlphaRadians;
            if(State.bAlphaProtectionActive)
                State.bAlphaProtectionActive=Alpha>C.AlphaProtectionRadians-C.AlphaProtectionHysteresisRadians;
            else State.bAlphaProtectionActive=Alpha>C.AlphaProtectionRadians;
            if(State.bAlphaProtectionActive)
            {
                const float Remaining=1.f-FMath::Clamp((Alpha-C.AlphaProtectionRadians)/
                    FMath::Max(C.AlphaMaximumRadians-C.AlphaProtectionRadians,0.001f),0.f,1.f);
                AlphaRecovery=1.f-Remaining;
                DemandedCStar=FMath::Min(DemandedCStar,TrimLoad+
                    FMath::Max(0.f,DemandedCStar-TrimLoad)*Remaining);
                if(C.NativePolicy.bDirectSurface && DirectAllocationDemand.Y>0.f)
                    DirectAllocationDemand.Y*=Remaining;
                State.ControlStatus|=uint32(EAircraftControlStatus::AlphaProtection);
            }
            if(Sensors.bHasGroundContact||!C.bEnableAlphaFloor)
                State.bAlphaFloorActive=false;
            else if(Alpha>=C.AlphaMaximumRadians)State.bAlphaFloorActive=true;
            else if(Alpha<=C.AlphaProtectionRadians-C.AlphaProtectionHysteresisRadians)
                State.bAlphaFloorActive=false;
            State.AutothrottleMinimum=0;
            if(State.bAlphaFloorActive)
            {
                State.ControlStatus|=uint32(EAircraftControlStatus::AlphaFloor);
                if(C.bEnableAutothrottle){State.AutothrottleMinimum=FMath::Clamp(C.AlphaFloorThrottle,0.f,1.f);State.ControlStatus|=uint32(EAircraftControlStatus::Autothrottle);}
            }
            else State.AutothrottleMinimum=0;
        }
        else
        {
            State.bAlphaProtectionActive=false;
            State.bAlphaFloorActive=false;
            State.AutothrottleMinimum=0;
        }
        if(AlphaRecovery>0&&(PilotTrim.ReferenceOffsets.Y>0||PilotTrim.TrimCASMps<C.TrimCalibratedAirspeedMps))PilotTrim.Pitch.Status|=AircraftTrimStatus::ProtectionLimited;
        State.MeasuredCStar=MeasuredCStar;State.DemandedCStar=DemandedCStar;
        const float FeedbackCStar=State.LastAirborneNormalLoadG+(C.CStarCrossoverSpeedMps/9.80665f)*
            (Sensors.AngularVelocityFRD.Y-TurnPitchRate);
        const float PitchRange=DemandedCStar>=FeedbackCStar?
            FMath::Max(C.PositiveGLimit-TrimLoad,1.f):FMath::Max(TrimLoad-C.NegativeGLimit,1.f);
        Error.Y=FMath::Lerp((DemandedCStar-FeedbackCStar)/PitchRange,float(Demand.Y),State.GroundControlBlend);
        if(AlphaRecovery>0.f&&!C.NativePolicy.bDirectSurface)
        {
            Error.Y=FMath::Min(Error.Y,-0.25f*AlphaRecovery);
            State.ControllerIntegral.Y=FMath::Min(State.ControllerIntegral.Y,0.f);
        }
        if(DemandedCStar>=C.PositiveGLimit||DemandedCStar<=C.NegativeGLimit)
            State.ControlStatus|=uint32(EAircraftControlStatus::GLimited);
        if(State.bGroundControlTarget)State.ControlStatus|=uint32(EAircraftControlStatus::GroundMode);
        if(State.GroundControlBlend>0.f&&State.GroundControlBlend<1.f)
            State.ControlStatus|=uint32(EAircraftControlStatus::GroundTransition);
        float TACFeedforward=0.f;
        if(C.bEnableThrustAsymmetryCompensation&&C.ThrustAsymmetryCompensationGain>0)
        {
            const float Den=FMath::Max(Sensors.AirData.DynamicPressure*Observations.WingAreaM2*Observations.WingspanM,1.f);
            TACFeedforward=FMath::Clamp(-Sensors.PreviousPropulsionYawMomentNm/Den*C.ThrustAsymmetryCompensationGain,-1.f,1.f);
            State.ControlStatus|=uint32(EAircraftControlStatus::TAC);
        }
        const float DerivativePitchSpan=FMath::Max(FMath::Max(C.PositiveGLimit-C.TrimNormalLoadG,
            C.TrimNormalLoadG-C.NegativeGLimit),1.f);
        // Ground authority and ground-blended turn references belong outside
        // derivative history: varying a controller weight is not acceleration.
        const float DerivativeCStar=State.LastAirborneNormalLoadG+(C.CStarCrossoverSpeedMps/9.80665f)*
            (Sensors.AngularVelocityFRD.Y-AirborneTurnPitchRate);
        const FVector Measurement(RateNormalized.X,DerivativeCStar/DerivativePitchSpan,
            (Sensors.AngularVelocityFRD.Z-AirborneTurnYawRate)/
                FMath::Max(FMath::DegreesToRadians(C.MaxYawRate),0.01f));
        const FVector PreviousFiltered=State.FilteredControlMeasurement;
        const float ControlDt=static_cast<float>(Period);
        const float FilterAlpha=1.f-FMath::Exp(-ControlDt/0.04f);
        const bool bPrimeMeasurement=!State.bControlMeasurementInitialized ||
            (!State.bGroundControlTarget&&State.bPrimeControlDerivativeAfterGround);
        if(bPrimeMeasurement)
        {
            State.FilteredControlMeasurement=Measurement;
            State.bControlMeasurementInitialized=true;
        }
        else State.FilteredControlMeasurement=FMath::Lerp(PreviousFiltered,Measurement,FilterAlpha);
        FVector MeasurementRate=bPrimeMeasurement?FVector::ZeroVector:
            (State.FilteredControlMeasurement-PreviousFiltered)/ControlDt;
        if(!State.bGroundControlTarget)State.bPrimeControlDerivativeAfterGround=false;
        // Supporting contact owns acceleration impulses immediately, including
        // partial touchdown and release hysteresis. Restore D only after the
        // history is primed, using the existing airborne handoff fraction.
        const float DerivativeAuthority=State.bGroundControlTarget?0.f:1.f-State.GroundControlBlend;
        MeasurementRate*=DerivativeAuthority;
        MeasurementRate.Z*=Sensors.GroundYawDamperScale;
        const float ScheduledGain=FMath::Clamp(EvaluateTable_Internal(Tables,C.GainSchedule,
            FVector(Sensors.AirData.DynamicPressure,Sensors.AirData.Mach,0),1.f),0.f,4.f);
        float Current[AircraftLimits::MaxActuators]{};
        for(uint8 I=0;I<C.ActuatorsCount;++I)Current[I]=Observations.AnglesRadians[I];
        FAircraftResolvedControlTrim EffectiveTrim=ResolveControlTrim_Internal(
            C,State.GroundControlBlend,State.AutoTrimPitchRadians);
        if(C.NativePolicy.bDirectSurface&&AlphaRecovery>0&&PilotTrim.AppliedSurfaceRadians.Y>0)
        {PilotTrim.AppliedSurfaceRadians.Y*=1.f-AlphaRecovery;PilotTrim.Pitch.Status|=AircraftTrimStatus::ProtectionLimited;}
        EffectiveTrim.FixedRadians+=PilotTrim.AppliedSurfaceRadians;
        // Rebase both members of the old allocator tracking difference through the same neutral.
        // Their difference remains a real actuator/allocator deficit, never a neutral-coordinate shift.
        if(!EffectiveTrim.FixedRadians.Equals(State.AppliedControlTrim.FixedRadians)||EffectiveTrim.AutoPitchRadians!=State.AppliedControlTrim.AutoPitchRadians)
        {
            float OldTargets[AircraftLimits::MaxActuators]{};bool RebaseFault=false;
            if(AllocateControl_Internal(C,State.ControllerCommand,State.AppliedControlTrim,Current,OldTargets,RebaseFault))
            {
                const FVector Shift=ReconstructControl_Internal(C,OldTargets,EffectiveTrim)-ReconstructControl_Internal(C,OldTargets,State.AppliedControlTrim);
                State.AllocatedVirtualControl+=Shift;State.AllocationTrackingReference+=Shift;
            }
        }
        const bool bHandoff=State.bPendingControlHandoff;
        FVector HandoffCommand=FVector::ZeroVector;
        if(bHandoff)
        {
            if(!ReconstructControlCoordinates(C,Current,EffectiveTrim,Observations.UnavailableSurfaceMask,true,HandoffCommand))
                State.ControlStatus|=uint32(EAircraftControlStatus::AllocationFault);
            State.bPendingControlHandoff=false;
        }
        for(int32 Axis=0;Axis<3;++Axis)
        {
            const float IntegralError=Axis==2?(FMath::Abs(Demand.Z)<0.05f?SideslipCorrection:0.f):AxisComponent(Error,Axis);
            const float Tracking=AxisComponent(State.AllocatedVirtualControl-State.AllocationTrackingReference+
                State.ActuatorAuthorityLoss,Axis);
            const float IntegralWeight=C.bResetIntegratorsOnGround?1.f-State.GroundControlBlend:1.f;
            const float Decay=C.bResetIntegratorsOnGround?
                FMath::Exp(-State.GroundControlBlend*ControlDt/FMath::Max(C.GroundTransitionSeconds,0.001f)):1.f;
            const float DeltaIntegral=IntegralWeight*(AxisComponent(C.ControllerKi,Axis)*IntegralError+
                AxisComponent(C.TrackingAntiWindupGain,Axis)*Tracking)*ControlDt;
            const float NonIntegral=ScheduledGain*(AxisComponent(C.ControllerKp,Axis)*AxisComponent(Error,Axis)-
                AxisComponent(C.ControllerKd,Axis)*AxisComponent(MeasurementRate,Axis))+
                (Axis==2?TACFeedforward:0.f);
            // Seed after the new law's error, scheduled P/D and feedforward are
            // known. Neither ordinary integration nor ground decay belongs to
            // this first sample; protections and controller limits still do.
            float Integral=FMath::Clamp(bHandoff?AxisComponent(HandoffCommand,Axis)-NonIntegral:
                AxisComponent(State.ControllerIntegral,Axis)*Decay+DeltaIntegral,-1.5f,1.5f);
            if(bHandoff&&Axis==1&&AlphaRecovery>0.f)Integral=FMath::Min(Integral,0.f);
            const float V=NonIntegral+Integral;
            const float Command=FMath::Clamp(V,-1.f,1.f);
            Integral=FMath::Clamp(Integral+IntegralWeight*AxisComponent(C.TrackingAntiWindupGain,Axis)*(Command-V)*ControlDt,-1.5f,1.5f);
            SetAxisComponent(State.ControllerIntegral,Axis,Integral);
            SetAxisComponent(State.ControllerCommand,Axis,Command);
        }
        State.PreviousControlError=Error;
        bool bFault=false;float Desired[AircraftLimits::MaxActuators]{};
        if(C.NativePolicy.bDirectSurface)
            State.ControllerCommand=DirectAllocationDemand;
        if(Diagnostics)
        {
            Diagnostics->P=ScheduledGain*C.ControllerKp*Error;
            Diagnostics->D=-ScheduledGain*C.ControllerKd*MeasurementRate;
            Diagnostics->I=State.ControllerIntegral;
            Diagnostics->Feedforward=FVector(0,0,TACFeedforward);
            Diagnostics->SideslipCorrection=SideslipCorrection;Diagnostics->TurnYawRate=TurnYawRate;
            Diagnostics->Tick=State.FCSTickCount;
        }
        if(AlphaRecovery>0.f&&!C.NativePolicy.bDirectSurface)
            State.ControllerCommand.Y=FMath::Min(float(State.ControllerCommand.Y),-0.25f*AlphaRecovery);
        if(C.bEnableAutoTrim && C.AutoTrimRateRadiansPerSecond>0.f && !bHandoff && AlphaRecovery==0.f && State.GroundControlBlend==0.f && !C.NativePolicy.bDirectSurface)
        {
            const float DeltaTrim=FMath::Clamp(float(State.ControllerIntegral.Y)*ControlDt,
                -C.AutoTrimRateRadiansPerSecond*ControlDt,C.AutoTrimRateRadiansPerSecond*ControlDt);
            const float NewTrim=FMath::Clamp(State.AutoTrimPitchRadians+DeltaTrim,C.AutoTrimMinimumRadians,C.AutoTrimMaximumRadians);
            FAircraftResolvedControlTrim CandidateTrim=EffectiveTrim;CandidateTrim.AutoPitchRadians=NewTrim;
            float Before[AircraftLimits::MaxActuators]{},After[AircraftLimits::MaxActuators]{};
            bool bBeforeFault=false,bAfterFault=false;
            FVector OldCoordinates=FVector::ZeroVector,NewCoordinates=FVector::ZeroVector;
            const bool bReconstructed=AllocateControl_Internal(C,State.ControllerCommand,EffectiveTrim,Current,Before,bBeforeFault)&&
                ReconstructControlCoordinates(C,Before,EffectiveTrim,0,true,OldCoordinates)&&
                ReconstructControlCoordinates(C,Before,CandidateTrim,0,true,NewCoordinates);
            const FVector Transfer=OldCoordinates-NewCoordinates;
            const FVector CandidateCommand=State.ControllerCommand-Transfer;
            const FVector CandidateIntegral=State.ControllerIntegral-Transfer;
            bool bPreserved=bReconstructed&&!bBeforeFault&&CandidateCommand.GetAbsMax()<=1.f&&CandidateIntegral.GetAbsMax()<=1.5f;
            if(bPreserved)
            {
                bPreserved=AllocateControl_Internal(C,CandidateCommand,CandidateTrim,Current,After,bAfterFault)&&!bAfterFault;
                for(uint8 I=0;I<C.ActuatorsCount;++I)
                    bPreserved&=FMath::Abs(After[I]-Before[I])<=1.e-7f;
            }
            // Coupled/asymmetric or saturated installations may not represent a
            // uniform trim shift. Commit only a target-preserving transfer; the
            // integral retains ownership when the installed allocator cannot.
            if(!bPreserved)PilotTrim.Pitch.Status|=AircraftTrimStatus::AutoTransferLimited;
            if(bPreserved)
            {
                State.ControllerIntegral=CandidateIntegral;State.ControllerCommand=CandidateCommand;
                State.AutoTrimPitchRadians=NewTrim;EffectiveTrim=CandidateTrim;
            }
        }
        AllocateControl_Internal(C,State.ControllerCommand,EffectiveTrim,Current,Desired,bFault,
            &State.AllocationTrackingReference);
        State.AppliedControlTrim=EffectiveTrim;
        State.AllocatedVirtualControl=ReconstructControl_Internal(C,Desired,State.AppliedControlTrim);
        for(uint8 I=0;I<C.ActuatorsCount;++I)State.DesiredRadians[I]=Desired[I];
        if(bFault)State.ControlStatus|=uint32(EAircraftControlStatus::AllocationFault);
    }
    Out.SurfaceCommands.Count=C.ActuatorsCount;
    Out.AutothrottleMinimum=State.AutothrottleMinimum;
    for(uint8 I=0;I<C.ActuatorsCount;++I)Out.SurfaceCommands.DesiredRadians[I]=State.DesiredRadians[I];
}

#if WITH_DEV_AUTOMATION_TESTS
void StepFlightControls_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    const FFlightControlInput& Pilot,const FAircraftBodyState& Body,const FAircraftControlSensorState& Sensors,
    const FAircraftDamageState& Damage,FAircraftPhysicsState& State,FAircraftControlStepResult& Out,FAircraftControlDiagnostics* Diagnostics)
{
    FAircraftBuiltInControlObservations Observations;
    Observations.Sensors=Sensors;Observations.BodyToWorldUE=Body.Orientation;
    Observations.WingAreaM2=Config.Geometry.WingArea;Observations.WingspanM=Config.Geometry.Wingspan_m;
    Observations.PositiveStructuralG=Config.Safety.MaxStructuralG_Positive;
    Observations.NegativeStructuralG=Config.Safety.MaxStructuralG_Negative;
    Observations.bHasAppliedSurfaceDamage=HasAppliedSurfaceDamage(Config,Damage);
    Observations.UnavailableSurfaceMask=UnavailableControlSurfaces(Config,Damage);
    Observations.InertiaDiagonalKgM2=State.Mass.Applied.bValid?State.Mass.Applied.InertiaDiagonalKgM2:
        FVector(Config.MassBalance.MomentOfInertia_Roll,Config.MassBalance.MomentOfInertia_Pitch,Config.MassBalance.MomentOfInertia_Yaw);
    Observations.InertiaOffDiagonalKgM2=State.Mass.Applied.bValid?State.Mass.Applied.InertiaOffDiagonalKgM2:FVector::ZeroVector;
    for(uint8 I=0;I<Config.Controls.ActuatorsCount;++I)
    {
        Observations.AnglesRadians[I]=State.Actuators[I].AngleRadians;
        State.DesiredRadians[I]=State.Actuators[I].DesiredRadians;
    }
    // Legacy direct-equation oracle used by low-level development fixtures. Production
    // callbacks require a prepared host; native providers never enter this selector.
    const auto& C=Config.Controls;
    if(!State.bControlInitialized)
    {
        State.ActiveControlLaw=C.Law;State.bControlInitialized=true;
        for(uint8 I=0;I<C.ActuatorsCount;++I)State.DesiredRadians[I]=Observations.AnglesRadians[I];
    }
    uint32 TransitionStatus=0;
    const EAircraftControlLaw RequestedLaw=Pilot.bControlLawRequestPresent?Pilot.RequestedControlLaw:C.Law;
    if(RequestedLaw!=State.ActiveControlLaw)
    {
        const bool bPhysical=RequestedLaw!=EAircraftControlLaw::SimpleRateDemand;
        const bool bAllowed=(bPhysical&&C.ActuatorsCount>0)||(!bPhysical&&!Observations.bHasAppliedSurfaceDamage);
        if(bAllowed)
        {
            State.ActiveControlLaw=RequestedLaw;
            State.ControllerIntegral=State.AchievedVirtualControl;
            State.bPendingControlHandoff=RequestedLaw==EAircraftControlLaw::CStar||RequestedLaw==EAircraftControlLaw::CStarU;
            State.AllocatedVirtualControl=State.AchievedVirtualControl;
            State.AllocationTrackingReference=State.AchievedVirtualControl;
            State.ActuatorAuthorityLoss=FVector::ZeroVector;
            State.PreviousControlError=FVector::ZeroVector;
            State.bControlMeasurementInitialized=false;
            State.bAlphaFloorActive=false;
            State.ControlElapsed=0;
            ++State.LawTransitionCounter;
        }
        else TransitionStatus|=uint32(EAircraftControlStatus::LawChangeRejected);
    }

    auto Effective=Config.Controls;Effective.NativePolicy=AircraftBuiltInPolicyFromLegacy(State.ActiveControlLaw);
    StepBuiltInControlCore_Internal(Step,Effective,Config.Tables,Pilot,Observations,
        State.PilotTrim.Output,State,Out,Diagnostics);
    State.ControlStatus|=TransitionStatus;State.bUsesArcadeControl=Out.bUseArcadeLoads;
    for(uint8 I=0;I<Config.Controls.ActuatorsCount;++I)State.Actuators[I].DesiredRadians=State.DesiredRadians[I];
}

#endif // WITH_DEV_AUTOMATION_TESTS: legacy equation oracle

void StepActuators_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    const FAircraftBodyState& Body,const FAircraftAtmosphereField& Atmosphere,const FAircraftAirData& AirData,
    const FAircraftDamageState& Damage,const FAircraftSurfaceCommands& Commands,FAircraftPhysicsState& State,
    FAircraftSurfaceState& Out)
{
    Out={};Out.Count=Config.Controls.ActuatorsCount;
    uint32 UnavailableMask=0;
    float FeasibleTargets[AircraftLimits::MaxActuators]{},AllocatedTargets[AircraftLimits::MaxActuators]{};
    for(uint8 I=0;I<Config.Controls.ActuatorsCount;++I)
    {
        const auto& A=Config.Controls.Actuators[I];auto& S=State.Actuators[I];S.Status=0;
        AllocatedTargets[I]=Commands.DesiredRadians[I];
        if(A.StationIndex<0||A.StationIndex>=Config.Geometry.StationsCount||
            A.StationIndex>=AircraftLimits::MaxAeroStations)
        {
            S.Status|=uint32(EAircraftSurfaceStatus::ParentSuppressed);
            UnavailableMask|=uint32(1)<<I;
            S.HingeMomentNm=0.f;
            continue;
        }
        const FAircraftDamageTargetState* DamageState=nullptr;bool bParentSuppressed=false;
        const auto* Target=SurfaceDamageTarget(Config,Damage,I,DamageState,bParentSuppressed);
        const float Severity=DamageState?DamageState->AppliedDamage:0.f;
        const bool bLost=DamageState&&DamageState->bSevered;
        const bool bJammed=DamageState&&DamageState->bJammed&&!bLost;
        S.RemainingAuthority=Target&&Target->SurfaceMode==EAircraftSurfaceDamageMode::DegradeAuthority?1.f-Severity:1.f;
        if(Severity>0)S.Status|=uint32(EAircraftSurfaceStatus::Damaged);
        if(bLost)S.Status|=uint32(EAircraftSurfaceStatus::Lost);
        if(bParentSuppressed)S.Status|=uint32(EAircraftSurfaceStatus::ParentSuppressed);
        if(bJammed)S.AngleRadians=DamageState->JammedAngleRadians;
        if(!bLost&&!bParentSuppressed)
        {
            const auto& Station=Config.Geometry.Stations[A.StationIndex];
            const FVector PositionWorld=Body.DatumWorldM+Body.Orientation.RotateVector(
                AircraftPhysicsMath::PolarUEToFRD_Internal(Station.PositionDatumFRDM));
            const FVector AirDeltaWorld=SampleAtmosphericVelocityDifference_Internal(Atmosphere,PositionWorld,Body.COMWorldM);
            FVector Relative=AirData.RelativeVelocityFRD+FVector::CrossProduct(Body.AngularVelocityFRD,
                Station.PositionDatumFRDM-Body.COMDatumFRDM)-AircraftPhysicsMath::PolarUEToFRD_Internal(
                    Body.Orientation.UnrotateVector(AirDeltaWorld))+State.LastPropwash.VelocityAtStationFRDMps[A.StationIndex];
            const float U=FVector::DotProduct(Relative,Station.ChordFRD),W=-FVector::DotProduct(Relative,Station.LiftNormalFRD);
            const float Alpha=FMath::Atan2(W,U),Q=0.5f*AirData.Density*float(Relative.SizeSquared());
            const float Torque=A.TorqueLimitNm*A.PoweredTorqueFraction*S.RemainingAuthority;
            const auto Interval=ComputeHingeInterval_Internal(A,Q,Alpha,0,Torque,S.AngleRadians);
            S.HingeMomentNm=Interval.HingeMomentNm;
            if(bJammed)
            {
                FeasibleTargets[I]=S.AngleRadians;
                S.Status|=uint32(EAircraftSurfaceStatus::Jammed);
            }
            else
            {
                float TargetAngle=FMath::Clamp(Commands.DesiredRadians[I],A.MinRadians*S.RemainingAuthority,A.MaxRadians*S.RemainingAuthority);
                if(TargetAngle!=Commands.DesiredRadians[I])S.Status|=uint32(EAircraftSurfaceStatus::PositionLimited);
                TargetAngle=FMath::Clamp(TargetAngle,Interval.MinimumRadians,Interval.MaximumRadians);
                if(Interval.bBlowbackLimited)S.Status|=uint32(EAircraftSurfaceStatus::BlowbackLimited);
                FeasibleTargets[I]=TargetAngle;
                const float LagTarget=TargetAngle+(S.AngleRadians-TargetAngle)*FMath::Exp(-float(Step.DtSeconds)/FMath::Max(A.LagSeconds,0.001f));
                float Delta=LagTarget-S.AngleRadians;
                const float Rate=Delta>=0?A.RateUpRadiansPerSecond:A.RateDownRadiansPerSecond;
                const float MaxStep=FMath::Max(Rate,0.f)*float(Step.DtSeconds);
                if(FMath::Abs(Delta)>MaxStep){Delta=FMath::Clamp(Delta,-MaxStep,MaxStep);S.Status|=uint32(EAircraftSurfaceStatus::RateLimited);}
                if(S.AngleRadians<Interval.MinimumRadians||S.AngleRadians>Interval.MaximumRadians)
                {
                    const float PassiveTarget=FMath::Clamp(S.AngleRadians,Interval.MinimumRadians,Interval.MaximumRadians);
                    Delta=FMath::Clamp(PassiveTarget-S.AngleRadians,-A.PassiveReturnRateRadiansPerSecond*float(Step.DtSeconds),
                        A.PassiveReturnRateRadiansPerSecond*float(Step.DtSeconds));
                }
                S.AngleRadians=FMath::Clamp(S.AngleRadians+Delta,A.MinRadians,A.MaxRadians);
            }
        }
        Out.AchievedRadians[I]=(bLost||bParentSuppressed)?0.f:S.AngleRadians;
        if(!bLost&&!bParentSuppressed)
            Out.StationIncidenceRadians[A.StationIndex]+=S.AngleRadians*A.StationIncidenceScale;
        if(bLost||bParentSuppressed)UnavailableMask|=uint32(1)<<I;
    }
    Out.AchievedVirtualControl=ReconstructControl_Internal(Config.Controls,Out.AchievedRadians,
        State.AppliedControlTrim,UnavailableMask);
    State.AchievedVirtualControl=Out.AchievedVirtualControl;
    State.ActuatorAuthorityLoss=ReconstructControl_Internal(Config.Controls,FeasibleTargets,
        State.AppliedControlTrim,UnavailableMask)-ReconstructControl_Internal(Config.Controls,AllocatedTargets,
        State.AppliedControlTrim);
}

void EvaluateLumpedPhysicalControlLoads_Internal(const FAircraftPhysicsConfig& C,const FAircraftAirData& Air,
    const FAircraftSurfaceState& S,FAircraftForceMoment& Out)
{
    Out={};const float Q=Air.DynamicPressure,Area=C.Geometry.WingArea,Span=C.Geometry.Wingspan_m,Chord=C.Geometry.MeanAerodynamicChord_m;
    FVector Deflection=FVector::ZeroVector,Weights=FVector::ZeroVector;
    for(uint8 I=0;I<FMath::Min(S.Count,C.Controls.ActuatorsCount);++I)
    {
        const FVector& B=C.Controls.Actuators[I].Allocation;
        for(int32 Axis=0;Axis<3;++Axis)
        {
            const float Coefficient=AxisComponent(B,Axis);
            SetAxisComponent(Deflection,Axis,AxisComponent(Deflection,Axis)+Coefficient*S.AchievedRadians[I]);
            SetAxisComponent(Weights,Axis,AxisComponent(Weights,Axis)+Coefficient*Coefficient);
        }
    }
    const float Roll=Deflection.X/FMath::Max(Weights.X,0.001f);
    const float Pitch=Deflection.Y/FMath::Max(Weights.Y,0.001f);
    const float Yaw=Deflection.Z/FMath::Max(Weights.Z,0.001f);
    float ControlProfileCD[AircraftLimits::MaxAeroStations];
    ComputeAircraftControlProfileDrag_Internal(C,S,ControlProfileCD);
    float DragAreaM2=0.f;
    for(uint8 I=0;I<C.Geometry.StationsCount;++I)
        if(C.Geometry.Stations[I].bEnabled)DragAreaM2+=C.Geometry.Stations[I].AreaM2*ControlProfileCD[I];
    // Drag follows relative airflow at any alpha/beta; body-X alone would create artificial work.
    const FVector DragDirection=-Air.RelativeVelocityFRD.GetSafeNormal();
    Out.ForceBodyN=DragDirection*(Q*DragAreaM2);
    Out.ForceBodyN.Y+=Q*Area*C.Controls.CYDeltaYawPerRadian*Yaw;
    Out.MomentBodyNm.X=Q*Area*Span*(C.Controls.ClDeltaRollPerRadian*Roll+C.Controls.ClDeltaYawPerRadian*Yaw);
    Out.MomentBodyNm.Y=Q*Area*Chord*C.Controls.CmDeltaPitchPerRadian*Pitch;
    Out.MomentBodyNm.Z=Q*Area*Span*(C.Controls.CnDeltaYawPerRadian*Yaw+C.Controls.CnDeltaRollPerRadian*Roll);
    Out.ForceBodyN*=C.Aerodynamics.GlobalAeroScale;
    Out.MomentBodyNm*=C.Aerodynamics.GlobalAeroScale;
}

void WriteControlTelemetry_Internal(const FAircraftPhysicsConfig& C,const FAircraftControlSensorState& Sensors,
    const FAircraftPhysicsState& State,FAircraftSystemsPhysicsOutput& Packet,bool bIncludeSurfaces)
{
    Packet.Controls.Trim=State.PilotTrim.Output;
    Packet.Controls.Trim.AutoPitchRadians=State.AutoTrimPitchRadians;
    Packet.Controls.bUsesArcadeLoads=State.bUsesArcadeControl;Packet.Controls.VirtualDemand=State.ControllerCommand;
    Packet.Controls.AchievedVirtualControl=State.AchievedVirtualControl;Packet.Controls.TrackingIntegrator=State.ControllerIntegral;
    Packet.Controls.MeasuredNormalLoadG=Sensors.PreviousNormalLoadG;
    Packet.Controls.GroundControlBlend=State.GroundControlBlend;
    Packet.Controls.MeasuredCStar=State.MeasuredCStar;
    Packet.Controls.DemandedCStar=State.DemandedCStar;
    Packet.Controls.StatusFlags=int32(State.ControlStatus);Packet.Controls.FCSTickCount=int32(State.FCSTickCount);
    Packet.Controls.LawTransitionCounter=int32(State.LawTransitionCounter);
    Packet.SurfaceCount=bIncludeSurfaces?C.Controls.ActuatorsCount:0;
    for(uint8 I=0;I<Packet.SurfaceCount;++I)
    {
        auto& O=Packet.Surfaces[I];const auto& A=State.Actuators[I];O={};
        O.SurfaceId=C.Controls.Actuators[I].SurfaceId;O.ValidFields=int32(EAircraftSurfaceTelemetryField::Desired)|
            int32(EAircraftSurfaceTelemetryField::Achieved)|int32(EAircraftSurfaceTelemetryField::HingeMoment)|
            int32(EAircraftSurfaceTelemetryField::Authority)|int32(EAircraftSurfaceTelemetryField::Status);
        O.DesiredAngleRadians=A.DesiredRadians;O.AchievedAngleRadians=A.AngleRadians;
        O.AerodynamicHingeMomentNm=A.HingeMomentNm;O.RemainingAuthority=A.RemainingAuthority;O.StatusFlags=int32(A.Status);
    }
}

void StepOverspeed_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    const FAircraftAirData& Air,FAircraftPhysicsState& State,FAircraftForceMoment& Loads)
{
    Loads={};State.Overspeed={};
    const auto& C=Config.Safety;auto& O=State.Overspeed;
    O.AirspeedBasis=C.VNEAirspeedBasis;
    O.SelectedAirspeedMps=C.VNEAirspeedBasis==EAircraftVNEAirspeedBasis::CAS?Air.CAS:
        (C.VNEAirspeedBasis==EAircraftVNEAirspeedBasis::EAS?Air.EAS:Air.TAS);
    O.LimitRatio=O.SelectedAirspeedMps/C.VNE_Speed;O.bOverspeed=O.LimitRatio>1.f;
    if(!O.bOverspeed || !(Step.DtSeconds>0))return;
    O.BuffetAmplitude=EvaluateCurve_Internal(Config.Tables,C.OverspeedBuffetAmplitudeCurve,O.LimitRatio,0.f);
    const double Advance=2.0*UE_DOUBLE_PI*C.OverspeedBuffetFrequencyHz*Step.DtSeconds;
    const double Half=Advance*.5;
    // Exact step-average sine, evaluated stably for a short step. Same phase on
    // each authored moment axis; signs/correlation are explicit calibration.
    const double Sinc=FMath::Abs(Half)<1.e-8?1.0-Half*Half/6.0:FMath::Sin(Half)/Half;
    const double Wave=FMath::Sin(State.OverspeedBuffetPhase+Half)*Sinc;
    State.OverspeedBuffetPhase=FMath::Fmod(State.OverspeedBuffetPhase+Advance,2.0*UE_DOUBLE_PI);
    Loads.MomentBodyNm=C.OverspeedBuffetMomentCoefficients*FVector(Config.Geometry.Wingspan_m,
        Config.Geometry.MeanAerodynamicChord_m,Config.Geometry.Wingspan_m)*
        (Air.DynamicPressure*Config.Geometry.WingArea*O.BuffetAmplitude*Wave);
    if(!Config.Damage.bSupportSurfacesDamage)return;
    bool Changed=false;State.OverspeedDamage.Count=Config.Damage.TargetCount;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        if(State.Damage.Targets[I].bSevered)continue;
        const float Rate=EvaluateCurve_Internal(Config.Tables,Config.Damage.Targets[I].OverspeedDamageRateCurve,O.LimitRatio,0.f);
        O.bDamageThresholdExceeded|=Rate>0;
        const double Next=FMath::Min(1.0,State.OverspeedDamage.TotalDose[I]+double(Rate)*Step.DtSeconds);
        Changed|=Next>State.OverspeedDamage.TotalDose[I];State.OverspeedDamage.TotalDose[I]=Next;
    }
    if(Changed)++State.OverspeedDamage.Sequence;
}


namespace
{
bool ValidPublicAllocationInput(const FAircraftControlAllocationConfig& C,
    const FAircraftControlLawSurfaceAngles& Angles, const FAircraftResolvedControlTrim& Trim)
{
    if (!ValidateAircraftControlAllocation(C) || Trim.FixedRadians.ContainsNaN() ||
        !FMath::IsFinite(Trim.AutoPitchRadians)) return false;
    for (uint8 I = 0; I < C.ActuatorsCount; ++I)
        if (!FMath::IsFinite(Angles.Radians[I])) return false;
    return true;
}
}

bool ValidateAircraftControlAllocation(const FAircraftControlAllocationConfig& C)
{
    if (C.ActuatorsCount == 0 || C.ActuatorsCount > AircraftControlLawLimits::MaxSurfaces ||
        !FMath::IsFinite(C.AllocationDamping) || C.AllocationDamping < 0 ||
        uint8(C.AllocationMode) > uint8(EAircraftControlAllocationMode::DampedLeastSquares)) return false;
    for (uint8 I = 0; I < C.ActuatorsCount; ++I)
    {
        const auto& A = C.Actuators[I];
        if (A.Allocation.ContainsNaN() || !FMath::IsFinite(A.MinRadians) || !FMath::IsFinite(A.MaxRadians) ||
            A.MinRadians > A.MaxRadians) return false;
    }
    return true;
}

bool AllocateAircraftControl(const FAircraftControlAllocationConfig& C, const FVector& Demand,
    const FAircraftResolvedControlTrim& Trim, const FAircraftControlLawSurfaceAngles& Current,
    FAircraftControlLawSurfaceAngles& Desired, FVector& TrackingReference, FAircraftAllocationDiagnostics& Diagnostics)
{
    Diagnostics = {};
    if (!ValidPublicAllocationInput(C, Current, Trim) || Demand.ContainsNaN()) return false;
    FAircraftControlLawSurfaceAngles Candidate;
    FVector CandidateTracking;
    bool bFault = false;
    if (!AllocateControl_Internal(C, Demand, Trim, Current.Radians, Candidate.Radians, bFault, &CandidateTracking, &Diagnostics) || bFault)
        return false;
    Desired = Candidate; TrackingReference = CandidateTracking;
    return true;
}

bool ReconstructAircraftControl(const FAircraftControlAllocationConfig& C,
    const FAircraftControlLawSurfaceAngles& Angles, const FAircraftResolvedControlTrim& Trim,
    uint32 UnavailableMask, FVector& DeliveredControl)
{
    if (!ValidPublicAllocationInput(C, Angles, Trim) || (UnavailableMask >> C.ActuatorsCount) != 0) return false;
    FVector Candidate;
    if (!ReconstructControlCoordinates(C, Angles.Radians, Trim, UnavailableMask, false, Candidate)) return false;
    DeliveredControl = Candidate;
    return true;
}

bool ReconstructAircraftControlHandoff(const FAircraftControlAllocationConfig& C,
    const FAircraftControlLawSurfaceAngles& Angles, const FAircraftResolvedControlTrim& Trim,
    uint32 UnavailableMask, FVector& HandoffDemand)
{
    if (!ValidPublicAllocationInput(C, Angles, Trim) || (UnavailableMask >> C.ActuatorsCount) != 0) return false;
    FVector Candidate;
    if (!ReconstructControlCoordinates(C, Angles.Radians, Trim, UnavailableMask, true, Candidate)) return false;
    HandoffDemand = Candidate;
    return true;
}

uint32 ObserveAircraftControlDamage_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage,bool& bHasAppliedSurfaceDamage)
{
    bHasAppliedSurfaceDamage=HasAppliedSurfaceDamage(Config,Damage);
    return UnavailableControlSurfaces(Config,Damage);
}
