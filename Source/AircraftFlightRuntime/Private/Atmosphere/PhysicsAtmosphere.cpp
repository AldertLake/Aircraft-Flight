// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Atmosphere/PhysicsAtmosphere.h"
#include "Atmosphere/AircraftAtmosphereTypes.h"
#include "Simulation/PhysicsSceneQueries.h"

#include "Configuration/AircraftConfigSnapshot.h"
#include "Simulation/AircraftPhysicsMath.h"

namespace
{
using namespace AircraftAtmosphereConstants;

// gamma=7/5 Rayleigh factor: (1-1/(7*x))^(-5/2), x=Mach^2 >= 1.
double RayleighFactor(double X)
{
    const double Ratio=X/(X-1.0/7.0);
    return Ratio*Ratio*FMath::Sqrt(Ratio);
}

double LayerPressure(double H, double Hb, double Tb, double Pb, double Lapse)
{
    if (FMath::Abs(Lapse)>UE_DOUBLE_SMALL_NUMBER)
    {
        const double T=Tb+Lapse*(H-Hb);
        return Pb*FMath::Pow(T/Tb,-StandardGravity/(Lapse*GasConstant));
    }
    return Pb*FMath::Exp(-StandardGravity*(H-Hb)/(GasConstant*Tb));
}

uint32 NextRandom(FAircraftDrydenState& State)
{
    uint32 X=State.RNGState ? State.RNGState : 0x6d2b79f5u;
    X^=X<<13; X^=X>>17; X^=X<<5;
    State.RNGState=X;
    return X;
}

double UniformOpen01(FAircraftDrydenState& State)
{
    return (double(NextRandom(State))+1.0)/(double(MAX_uint32)+2.0);
}

double StandardNormal(FAircraftDrydenState& State, FAircraftAtmosphereDiagnostics* Diagnostics)
{
    if (Diagnostics) ++Diagnostics->RandomSamples;
    if (State.bHasSpareNormal)
    {
        State.bHasSpareNormal=false;
        return State.SpareNormal;
    }
    if (Diagnostics) ++Diagnostics->NormalPairsGenerated;
    const double Radius=FMath::Sqrt(-2.0*FMath::Loge(UniformOpen01(State)));
    const double Angle=2.0*UE_DOUBLE_PI*UniformOpen01(State);
    double SinAngle,CosAngle;
    FMath::SinCos(&SinAngle,&CosAngle,Angle);
    State.SpareNormal=Radius*SinAngle;
    State.bHasSpareNormal=true;
    return Radius*CosAngle;
}

void BuildSecondOrderCache(double A, double Dt, FAircraftDrydenSecondOrderCache& Out)
{
    Out={}; Out.A=A;
    if (!(A>0) || !(Dt>0)) return;
    // C1=A*(1/sqrt(3)-1), stationary output variance=1/(3*A).
    Out.Output1=FMath::Sqrt(3.0*A);
    Out.Output0=A*(InvSqrtThree-1.0)*Out.Output1;
    const double E=FMath::Exp(-A*Dt);
    Out.Phi00=E; Out.Phi01=E*Dt; Out.Phi11=E;
    const double P00=1.0/(4.0*A*A*A);
    const double P01=1.0/(4.0*A*A);
    const double P11=1.0/(2.0*A);
    const double R00=E*E*(P00+2.0*Dt*P01+Dt*Dt*P11);
    const double R01=E*E*(P01+Dt*P11);
    const double R11=E*E*P11;
    const double Q00=FMath::Max(0.0,P00-R00);
    const double Q01=P01-R01;
    const double Q11=FMath::Max(0.0,P11-R11);
    Out.Cholesky00=FMath::Sqrt(Q00);
    Out.Cholesky10=Out.Cholesky00>UE_DOUBLE_SMALL_NUMBER ? Q01/Out.Cholesky00 : 0.0;
    Out.Cholesky11=FMath::Sqrt(FMath::Max(0.0,Q11-Out.Cholesky10*Out.Cholesky10));
}

double ReadSecondOrder(double X0, double X1, const FAircraftDrydenSecondOrderCache& C, double Sigma)
{
    return Sigma*(C.Output0*X0+C.Output1*X1);
}

double StepSecondOrder(double& X0, double& X1, const FAircraftDrydenSecondOrderCache& C,
    double Sigma, FAircraftDrydenState& RandomState, FAircraftAtmosphereDiagnostics* Diagnostics)
{
    const double N0=StandardNormal(RandomState,Diagnostics);
    const double N1=StandardNormal(RandomState,Diagnostics);
    const double Old0=X0, Old1=X1;
    X0=C.Phi00*Old0+C.Phi01*Old1+C.Cholesky00*N0;
    X1=C.Phi11*Old1+C.Cholesky10*N0+C.Cholesky11*N1;
    return ReadSecondOrder(X0,X1,C,Sigma);
}

void ResolveDrydenProfile(const FAircraftAtmospherePhysicsConfig& Config,
    const FAircraftCurveTablePoolPhysics* Tables, float AGLM, bool bHeightValid, FVector& OutSigma, FVector& OutLength)
{
    OutSigma=Config.DrydenIntensityMps.GetAbs();
    OutLength=FVector(FMath::Max(FMath::Abs(Config.DrydenScaleM.X),0.01),
        FMath::Max(FMath::Abs(Config.DrydenScaleM.Y),0.01),
        FMath::Max(FMath::Abs(Config.DrydenScaleM.Z),0.01));
    if (!bHeightValid) return; // No measured surface: authored high-altitude profile, without AGL tables.
    if (Tables)
    {
        const float IntensityScale=FMath::Max(0.f,EvaluateTable_Internal(*Tables,
            Config.DrydenIntensityProfile,FVector(AGLM,0,0),1.f));
        const float LengthScale=FMath::Max(0.01f,EvaluateTable_Internal(*Tables,
            Config.DrydenScaleProfile,FVector(AGLM,0,0),1.f));
        OutSigma*=IntensityScale; OutLength*=LengthScale;
    }
    if (!Config.bUseMILF8785CLowAltitude) return;

    // MIL-F-8785C uses Lu=Lv and Lw=h. MIL-HDBK-1797 halves Lv/Lw
    // AND doubles their filter time scales; mixing the conventions changes the spectrum.
    // These low-altitude empirical expressions are evaluated in feet.
    const double HeightFt=FMath::Max(10.0,double(AGLM)*3.280839895);
    const double Wind20FtPerSecond=double(Config.SurfaceWindAt20FeetMps)*3.280839895;
    const double Denom=0.177+0.000823*HeightFt;
    const double SigmaWFtPerSecond=0.1*Wind20FtPerSecond;
    const double SigmaUFtPerSecond=SigmaWFtPerSecond/FMath::Pow(Denom,0.4);
    const FVector LowSigmaMps=FVector(SigmaUFtPerSecond,SigmaUFtPerSecond,SigmaWFtPerSecond)*0.3048;
    const double LuFt=HeightFt/FMath::Pow(Denom,1.2);
    const FVector LowLengthM=FVector(LuFt,LuFt,HeightFt)*0.3048;
    const float Blend=FMath::SmoothStep(1000.f,2000.f,float(HeightFt));
    OutSigma=FMath::Lerp(LowSigmaMps,OutSigma,Blend);
    OutLength=FMath::Lerp(LowLengthM,OutLength,Blend);
}

void StepDryden(const FAircraftStepContext& Step, const FAircraftAtmospherePhysicsConfig& Config,
    float TAS, float AGLM, bool bHeightValid, FAircraftDrydenState& State, FVector& OutGustFRD,
    FAircraftAtmosphereDiagnostics* Diagnostics, const FAircraftCurveTablePoolPhysics* Tables)
{
    OutGustFRD=FVector::ZeroVector;
    FVector Sigma,Length;
    ResolveDrydenProfile(Config,Tables,AGLM,bHeightValid,Sigma,Length);
    if (Sigma.IsNearlyZero()) return;
    if (Diagnostics) ++Diagnostics->TurbulenceEvaluations;
    if (State.ConfiguredSeed!=Config.Seed)
    {
        State={}; State.ConfiguredSeed=Config.Seed;
        State.RNGState=Config.Seed!=0 ? uint32(Config.Seed) : 1u;
    }
    const double Dt=Step.DtSeconds;
    if (!(Dt>0) || !FMath::IsFinite(Dt)) return;
    if (TAS<=0.f || TAS<Config.DrydenMinimumConvectionSpeedMps)
    {
        const double Decay=FMath::Exp(-Dt/Config.DrydenLowSpeedDecaySeconds);
        for(double& X:State.Filters) X*=Decay;
        OutGustFRD=FVector(Sigma.X*State.Filters[0],
            ReadSecondOrder(State.Filters[1],State.Filters[2],State.Lateral,Sigma.Y),
            ReadSecondOrder(State.Filters[3],State.Filters[4],State.Vertical,Sigma.Z));
        return;
    }
    const bool bRebuild=FMath::Abs(State.CachedDt-Dt)>1.e-9 ||
        FMath::Abs(State.CachedSpeed-TAS)>FMath::Max(0.05,0.005*TAS) ||
        !State.CachedScaleM.Equals(Length,0.01);
    if (bRebuild)
    {
        if (Diagnostics) ++Diagnostics->DrydenCacheBuilds;
        State.CachedDt=Dt; State.CachedSpeed=TAS; State.CachedScaleM=Length;
        const double Au=TAS/Length.X;
        State.LongitudinalDecay=FMath::Exp(-Au*Dt);
        State.LongitudinalNoise=FMath::Sqrt(FMath::Max(0.0,1.0-State.LongitudinalDecay*State.LongitudinalDecay));
        BuildSecondOrderCache(TAS/Length.Y,Dt,State.Lateral);
        BuildSecondOrderCache(TAS/Length.Z,Dt,State.Vertical);
    }
    State.Filters[0]=State.LongitudinalDecay*State.Filters[0]+State.LongitudinalNoise*StandardNormal(State,Diagnostics);
    OutGustFRD.X=Sigma.X*State.Filters[0];
    OutGustFRD.Y=StepSecondOrder(State.Filters[1],State.Filters[2],State.Lateral,Sigma.Y,State,Diagnostics);
    OutGustFRD.Z=StepSecondOrder(State.Filters[3],State.Filters[4],State.Vertical,Sigma.Z,State,Diagnostics);
}
}

void FinalizeAircraftAtmosphereConfig_GameThread(FAircraftAtmospherePhysicsConfig& Config)
{
    check(IsInGameThread());
    using namespace AircraftAtmosphereConstants;
    Config.WindShearBoundaryScale=Config.WindShearExponent==0.f ? 1.0 :
        FMath::Pow(double(Config.WindShearBoundaryHeightM)/FMath::Max(double(Config.WindReferenceHeightM),0.01),Config.WindShearExponent);
    Config.SimpleTemperatureK=StandardTemperature+Config.TemperatureOffsetK;
    Config.SimpleSoundSpeedMps=Config.SimpleTemperatureK>0.0 ?
        FMath::Sqrt(Gamma*GasConstant*Config.SimpleTemperatureK) : 0.0;
}

bool EvaluateISA_Internal(double GeometricAltitudeM, double TemperatureOffsetK, FAircraftISAResult& Out)
{
    Out={};
    if (!FMath::IsFinite(GeometricAltitudeM) || !FMath::IsFinite(TemperatureOffsetK)) return false;
    Out.bOutOfRange=GeometricAltitudeM<MinimumGeometricAltitudeM || GeometricAltitudeM>MaximumGeometricAltitudeM;
    Out.GeometricAltitudeM=FMath::Clamp(GeometricAltitudeM,MinimumGeometricAltitudeM,MaximumGeometricAltitudeM);
    Out.GeopotentialAltitudeM=EarthGeopotentialRadiusM*Out.GeometricAltitudeM/(EarthGeopotentialRadiusM+Out.GeometricAltitudeM);
    double BaseTemperature=StandardTemperature;
    if (Out.GeopotentialAltitudeM<=11000.0)
    {
        BaseTemperature=StandardTemperature-0.0065*Out.GeopotentialAltitudeM;
        Out.PressurePa=LayerPressure(Out.GeopotentialAltitudeM,0.0,StandardTemperature,StandardPressure,-0.0065);
    }
    else if (Out.GeopotentialAltitudeM<=20000.0)
    {
        BaseTemperature=216.65;
        Out.PressurePa=LayerPressure(Out.GeopotentialAltitudeM,11000.0,216.65,Pressure11KmPa,0.0);
    }
    else
    {
        BaseTemperature=216.65+0.001*(Out.GeopotentialAltitudeM-20000.0);
        Out.PressurePa=LayerPressure(Out.GeopotentialAltitudeM,20000.0,216.65,Pressure20KmPa,0.001);
    }
    Out.TemperatureK=BaseTemperature+TemperatureOffsetK;
    if (!(Out.TemperatureK>0) || !(Out.PressurePa>0)) return false;
    Out.DensityKgM3=Out.PressurePa/(GasConstant*Out.TemperatureK);
    Out.SoundSpeedMps=FMath::Sqrt(Gamma*GasConstant*Out.TemperatureK);
    return FMath::IsFinite(Out.DensityKgM3) && FMath::IsFinite(Out.SoundSpeedMps);
}

double ComputePitotImpactPressure_Internal(double StaticPressurePa, double Mach)
{
    if (!(StaticPressurePa>0) || !FMath::IsFinite(StaticPressurePa) || !FMath::IsFinite(Mach)) return 0;
    Mach=FMath::Abs(Mach);
    double TotalToStatic=1.0;
    if (Mach<=1.0)
        TotalToStatic=FMath::Pow(1.0+0.5*(Gamma-1.0)*Mach*Mach,Gamma/(Gamma-1.0));
    else
        TotalToStatic=RayleighCoefficient*Mach*Mach*RayleighFactor(Mach*Mach);
    return StaticPressurePa*FMath::Max(0.0,TotalToStatic-1.0);
}

double ComputeCalibratedAirspeed_Internal(double ImpactPressurePa)
{
    if (!(ImpactPressurePa>0) || !FMath::IsFinite(ImpactPressurePa)) return 0;
    if (ImpactPressurePa<=SonicImpactPressurePa)
    {
        const double M2=2.0/(Gamma-1.0)*(FMath::Pow(ImpactPressurePa/StandardPressure+1.0,(Gamma-1.0)/Gamma)-1.0);
        return StandardSoundSpeedMps*FMath::Sqrt(FMath::Max(0.0,M2));
    }
    // Solve x*(x/(x-1/7))^(5/2)=Target. The function is increasing and
    // convex for x>=1. Its asymptote is x+5/14, so this initial x is an
    // upper bound and Newton converges monotonically from above.
    const double Target=(ImpactPressurePa/StandardPressure+1.0)/RayleighCoefficient;
    double X=FMath::Max(1.0,Target-5.0/14.0);
    for (int32 I=0;I<4;++I)
    {
        const double Factor=RayleighFactor(X);
        const double Derivative=Factor*(X-0.5)/(X-1.0/7.0);
        X-=(X*Factor-Target)/Derivative;
    }
    return StandardSoundSpeedMps*FMath::Sqrt(X);
}

FVector SampleAtmosphericVelocity_Internal(const FAircraftAtmosphereField& Field, const FVector& PositionWorldM)
{
    return Field.BaseVelocityWorldMps+FVector::CrossProduct(Field.AngularGustWorldRadiansPerSecond,
        PositionWorldM-Field.OriginWorldM);
}

FVector SampleAtmosphericVelocityDifference_Internal(const FAircraftAtmosphereField& Field,
    const FVector& PositionWorldM,const FVector& ReferenceWorldM)
{
    return FVector::CrossProduct(Field.AngularGustWorldRadiansPerSecond,PositionWorldM-ReferenceWorldM);
}

void StepAtmosphere_Internal(const FAircraftStepContext& Step,
    const FAircraftAtmospherePhysicsConfig& Config, bool bWindEnabled,
    const FAircraftEnvironmentInput& Environment, const FAircraftBodyState& Body,
    const FAircraftGroundSample& Ground, FAircraftDrydenState& State,
    FAircraftAtmosphereField& OutField, FAircraftAirData& OutAirData,
    FAircraftAtmosphereDiagnostics* Diagnostics,
    const FAircraftCurveTablePoolPhysics* Tables)
{
    OutField={}; OutAirData={};
    if (Diagnostics) ++Diagnostics->AtmosphereEvaluations;
    const double GeometricAltitude=Body.COMWorldM.Z-Config.WorldSeaLevelZ_cm*JetPhysics::kCmToM;
    FAircraftISAResult ISA;
    bool bAtmosphereValid=true;
    if (Config.Model==EAircraftAtmosphereModel::ISA)
        bAtmosphereValid=EvaluateISA_Internal(GeometricAltitude,Config.TemperatureOffsetK,ISA);
    else
    {
        const bool bFiniteAltitude=FMath::IsFinite(GeometricAltitude);
        const double ClampedGeometricAltitude=bFiniteAltitude ?
            FMath::Clamp(GeometricAltitude,MinimumGeometricAltitudeM,MaximumGeometricAltitudeM) : 0.0;
        ISA.GeometricAltitudeM=ClampedGeometricAltitude;
        ISA.GeopotentialAltitudeM=EarthGeopotentialRadiusM*ClampedGeometricAltitude/
            (EarthGeopotentialRadiusM+ClampedGeometricAltitude);
        ISA.TemperatureK=Config.SimpleTemperatureK;
        ISA.DensityKgM3=Config.bAltitudeAffectsDensity ?
            Config.SeaLevelAirDensity*FMath::Exp(-ClampedGeometricAltitude/8500.0) : Config.SeaLevelAirDensity;
        ISA.PressurePa=ISA.DensityKgM3*GasConstant*ISA.TemperatureK;
        ISA.SoundSpeedMps=Config.SimpleSoundSpeedMps;
        ISA.bOutOfRange=!bFiniteAltitude || GeometricAltitude<MinimumGeometricAltitudeM || GeometricAltitude>MaximumGeometricAltitudeM;
    }
    bAtmosphereValid=bAtmosphereValid && FMath::IsFinite(ISA.TemperatureK) && ISA.TemperatureK>0 &&
        FMath::IsFinite(ISA.PressurePa) && ISA.PressurePa>0 &&
        FMath::IsFinite(ISA.DensityKgM3) && ISA.DensityKgM3>0 &&
        FMath::IsFinite(ISA.SoundSpeedMps) && ISA.SoundSpeedMps>0;
    if (!bAtmosphereValid)
        ISA=FAircraftISAResult{}; // Finite fallback for downstream force and air-data math.
    OutAirData.GeometricAltitudeM=float(ISA.GeometricAltitudeM);
    OutAirData.GeopotentialAltitudeM=float(ISA.GeopotentialAltitudeM);
    OutAirData.TemperatureK=float(ISA.TemperatureK);
    OutAirData.PressurePa=float(ISA.PressurePa);
    OutAirData.Density=float(ISA.DensityKgM3);
    OutAirData.SoundSpeed=float(ISA.SoundSpeedMps);
    if (bAtmosphereValid) OutAirData.ValidFields|=uint32(EAircraftAirDataField::Atmosphere);
    if (ISA.bOutOfRange || !bAtmosphereValid) OutAirData.ValidFields|=uint32(EAircraftAirDataField::OutOfRange);

    const FAircraftGroundSample Surface=ResolveAircraftSurface_Internal(Config,Body.COMWorldM,Step.SimulationTimeSeconds,Ground);
    float AGLM=0;
    OutAirData.SurfaceReference=Surface.Source;
    OutAirData.SurfaceHeightLowerBoundM=Surface.bQueryComplete && !Surface.bValid ? Surface.SearchDepthM : 0.f;
    if (Surface.bValid)
    {
        AGLM=FMath::Max(0.f,float(FVector::DotProduct(Body.COMWorldM-Surface.PointWorldM,Surface.NormalWorld)));
        OutAirData.AGLM=AGLM;
        OutAirData.ValidFields|=uint32(EAircraftAirDataField::SurfaceAGL);
    }

    OutField.OriginWorldM=Body.COMWorldM;
    if (bWindEnabled)
    {
        if (Diagnostics) ++Diagnostics->WindEvaluations;
        FVector Mean=Config.MeanWindMps+Environment.WindOffsetWorldMps;
        if (Config.WindShearExponent!=0.f)
        {
            const double Reference=FMath::Max(double(Config.WindReferenceHeightM),0.01);
            const double Boundary=FMath::Max(double(Config.WindShearBoundaryHeightM),double(Config.WindShearMinimumHeightM));
            double Scale=Config.WindShearBoundaryScale;
            if (Surface.bValid)
            {
                const double Height=FMath::Clamp(double(AGLM),double(Config.WindShearMinimumHeightM),Boundary);
                Scale=FMath::Pow(Height/Reference,Config.WindShearExponent);
            }
            Mean.X*=Scale; Mean.Y*=Scale;
        }
        const FVector PreliminaryRelative=Body.VelocityWorldMps-Mean;
        FVector GustFRD;
        StepDryden(Step,Config,float(PreliminaryRelative.Size()),AGLM,Surface.bValid,State,GustFRD,Diagnostics,Tables);
        const FVector GustWorld=Body.Orientation.RotateVector(AircraftPhysicsMath::PolarUEToFRD_Internal(GustFRD));
        OutField.BaseVelocityWorldMps=Mean+GustWorld;
        // A uniform COM gust has no spatial gradient. Independent angular turbulence
        // needs its own stochastic process; deriving it from this vector creates false roll.
        for(uint8 I=0;I<Config.GustsCount;++I)
        {
            const auto& Gust=Config.Gusts[I];
            const double Clock=Step.SolverTimeSeconds>=0.0 ? Step.SolverTimeSeconds : Step.SimulationTimeSeconds;
            const double Elapsed=Clock-Gust.StartTimeSeconds;
            if (!(Gust.DurationSeconds>0.f) || Elapsed<=0.0 || Elapsed>=Gust.DurationSeconds) continue;
            OutField.BaseVelocityWorldMps+=Gust.Direction*(0.5*Gust.PeakMps*
                (1.0-FMath::Cos(2.0*UE_DOUBLE_PI*(Elapsed/Gust.DurationSeconds))));
        }
    }

    OutAirData.GroundSpeed=float(Body.VelocityWorldMps.Size());
    OutAirData.RelativeVelocityWorldMps=Body.VelocityWorldMps-
        SampleAtmosphericVelocity_Internal(OutField,Body.COMWorldM);
    const FVector RelativeUEBody=Body.Orientation.UnrotateVector(OutAirData.RelativeVelocityWorldMps);
    OutAirData.RelativeVelocityFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(RelativeUEBody);
    OutAirData.TAS=float(OutAirData.RelativeVelocityFRD.Size());
    if (OutAirData.TAS>UE_SMALL_NUMBER)
    {
        OutAirData.AlphaRadians=FMath::Atan2(OutAirData.RelativeVelocityFRD.Z,OutAirData.RelativeVelocityFRD.X);
        OutAirData.BetaRadians=FMath::Atan2(OutAirData.RelativeVelocityFRD.Y,
            FMath::Sqrt(FMath::Square(OutAirData.RelativeVelocityFRD.X)+FMath::Square(OutAirData.RelativeVelocityFRD.Z)));
    }
    OutAirData.Mach=OutAirData.SoundSpeed>UE_SMALL_NUMBER ? OutAirData.TAS/OutAirData.SoundSpeed : 0;
    OutAirData.DynamicPressure=0.5f*OutAirData.Density*OutAirData.TAS*OutAirData.TAS;
    OutAirData.EAS=OutAirData.TAS*FMath::Sqrt(FMath::Max(0.f,OutAirData.Density/float(StandardDensity)));
    const double Impact=ComputePitotImpactPressure_Internal(OutAirData.PressurePa,OutAirData.Mach);
    OutAirData.CAS=float(ComputeCalibratedAirspeed_Internal(Impact));
    OutAirData.ValidFields|=uint32(EAircraftAirDataField::RelativeWind);
    if (bAtmosphereValid) OutAirData.ValidFields|=uint32(EAircraftAirDataField::PressureAirspeed);
}

void EvaluateSimpleAtmosphere_Internal(const FAircraftPhysicsConfig& C, float, FAircraftPhysicsState&, FAircraftSimpleStepScratch& S, FAircraftAirDataOutput&, FAircraftAeroOutput&)
{
    const FAircraftAirData& A=S.AirData;
    S.Rho=A.Density; S.SoS=A.SoundSpeed; S.TrueMach=A.Mach;
    S.Mach=C.Aerodynamics.bEnableMachEffects ? A.Mach : 0.f;
    S.q=A.DynamicPressure;
    S.qS=S.q*C.Geometry.WingArea;
    S.qS_chord=S.qS*C.Geometry.MeanAerodynamicChord_m;
    S.qS_span=S.qS*C.Geometry.Wingspan_m;
    S.AoA_rad=A.AlphaRadians; S.AoA_deg=FMath::RadiansToDegrees(S.AoA_rad);
    S.Beta_rad=A.BetaRadians;
}

double ComputeAircraftCalibratedAirspeed(double StaticPressurePa, double SoundSpeedMps, double TrueAirspeedMps)
{
    if (!FMath::IsFinite(StaticPressurePa) || StaticPressurePa <= 0.0 ||
        !FMath::IsFinite(SoundSpeedMps) || SoundSpeedMps <= 0.0 ||
        !FMath::IsFinite(TrueAirspeedMps) || TrueAirspeedMps < 0.0)
    {
        return 0.0;
    }
    return ComputeCalibratedAirspeed_Internal(
        ComputePitotImpactPressure_Internal(StaticPressurePa, TrueAirspeedMps / SoundSpeedMps));
}
