// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Configuration/AircraftConfigSnapshot.h"
#include "Simulation/PhysicsSceneQueries.h"
#include "Atmosphere/PhysicsAtmosphere.h"
#include "Configuration/FlightConfiguration.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "MassBalance/PhysicsMassBalance.h"
#include "Propulsion/PhysicsNozzle.h"
#include "Curves/CurveFloat.h"
#include "Math/RotationMatrix.h"

namespace
{
bool BakeSafetyCurve(const FRuntimeFloatCurve& Source,FAircraftCurveTablePoolPhysics& Pool,
    FAircraftCurveHandle& Handle,FText& Error,bool bMixing=false)
{
    const auto* Curve=Source.GetRichCurveConst();
    if(Curve && !Curve->Keys.IsEmpty())
    {
        auto Fail=[&](){Error=FText::FromString(TEXT("Safety curves require finite nonnegative linear keys and constant extrapolation; mixing starts at (0,1) and decreases within [0,1], overspeed curves start at (1,0)."));return false;};
        if(Curve->PreInfinityExtrap!=RCCE_Constant || Curve->PostInfinityExtrap!=RCCE_Constant)return Fail();
        if(Curve->Keys[0].Time!=(bMixing?0.f:1.f) || Curve->Keys[0].Value!=(bMixing?1.f:0.f))return Fail();
        float Last=1.f;
        for(const auto& Key:Curve->Keys)
        {
            if(!FMath::IsFinite(Key.Time)||!FMath::IsFinite(Key.Value)||Key.Value<0 || Key.InterpMode!=RCIM_Linear)return Fail();
            if(bMixing && Key.Value>Last)return Fail();
            Last=Key.Value;
        }
    }
    return BakeAircraftCurve_GameThread(Source,Pool,Handle,Error);
}

bool ValidDeviceTable(const FAircraftRegularTable& Table,bool bDrag,bool bLiftLoss)
{
    if(Table.Values.IsEmpty())return true;
    if(Table.X.Num()<2 || Table.X[0]!=0.f || Table.X.Last()!=1.f ||
        Table.XUnits!=EAircraftTableUnits::Dimensionless || Table.OutputUnits!=EAircraftTableUnits::Dimensionless ||
        Table.Extrapolation!=EAircraftExtrapolation::Constant ||
        uint8(Table.Interpolation)>uint8(EAircraftInterpolation::Trilinear))return false;
    if(Table.Interpolation!=EAircraftInterpolation::Linear &&
        Table.YUnits!=EAircraftTableUnits::Degrees && Table.YUnits!=EAircraftTableUnits::Radians)return false;
    if(Table.Interpolation==EAircraftInterpolation::Trilinear &&
        (Table.ZUnits!=EAircraftTableUnits::Dimensionless || Table.Z.IsEmpty() || Table.Z[0]<0))return false;
    for(int32 I=0;I<Table.Values.Num();++I)
    {
        const float Value=Table.Values[I];
        if(!FMath::IsFinite(Value) || (I%Table.X.Num()==0 && Value!=0.f) ||
            ((bDrag||bLiftLoss)&&Value<0) || (bLiftLoss&&Value>1))return false;
    }
    return true;
}

bool ValidAeroTableUnits(const FAircraftRegularTable& Table)
{
    if(Table.Values.IsEmpty()) return true;
    const bool bAlpha=Table.XUnits==EAircraftTableUnits::Degrees || Table.XUnits==EAircraftTableUnits::Radians;
    const bool bIncidence=Table.ZUnits==EAircraftTableUnits::Degrees || Table.ZUnits==EAircraftTableUnits::Radians;
    return bAlpha && Table.OutputUnits==EAircraftTableUnits::Dimensionless &&
        (Table.Interpolation==EAircraftInterpolation::Linear || Table.YUnits==EAircraftTableUnits::Dimensionless) &&
        (Table.Interpolation!=EAircraftInterpolation::Trilinear || bIncidence);
}
bool ValidEngineTableUnits(const FAircraftRegularTable& Table,
    EAircraftTableUnits X,EAircraftTableUnits Y,EAircraftTableUnits Z,EAircraftTableUnits Output,
    bool bAllowAngleY=false)
{
    if(Table.Values.IsEmpty()) return true;
    return Table.XUnits==X &&
        (Table.Interpolation==EAircraftInterpolation::Linear ||
            (bAllowAngleY?(Table.YUnits==EAircraftTableUnits::Radians || Table.YUnits==EAircraftTableUnits::Degrees):Table.YUnits==Y)) &&
        (Table.Interpolation!=EAircraftInterpolation::Trilinear || Table.ZUnits==Z) &&
        Table.OutputUnits==Output;
}

bool ValidTankSchedule(const FAircraftRegularTable& Table, EAircraftTableUnits OutputUnits)
{
    if(Table.Values.IsEmpty()) return true;
    if(Table.Interpolation!=EAircraftInterpolation::Bilinear ||
        Table.Extrapolation!=EAircraftExtrapolation::Constant ||
        Table.XUnits!=EAircraftTableUnits::Dimensionless ||
        Table.YUnits!=EAircraftTableUnits::Dimensionless || Table.OutputUnits!=OutputUnits ||
        Table.X.Num()<2 || Table.Y.Num()!=3 ||
        !FMath::IsNearlyZero(Table.X[0],1.e-5f) ||
        !FMath::IsNearlyEqual(Table.X.Last(),1.f,1.e-5f)) return false;
    for(int32 I=0;I<3;++I) if(!FMath::IsNearlyEqual(Table.Y[I],float(I),1.e-5f)) return false;
    if(OutputUnits==EAircraftTableUnits::KilogramMetresSquared)
        for(float Value:Table.Values) if(!FMath::IsFinite(Value) || Value<0.f) return false;
    return true;
}

void GenerateConventionalStations_GameThread(FFlightConfiguration& Configuration)
{
    auto& Geometry=Configuration.Geometry;
    if (!Configuration.Fidelity.bEnableMultiStationAero || !Geometry.Stations.IsEmpty() ||
        !Geometry.bGenerateConventionalStationsWhenEmpty) return;
    const float Span=Geometry.Wingspan_m;
    const float Area=Geometry.WingArea;
    const float Taper=Geometry.TaperRatio;
    if (!(Span>0) || !(Area>0) || !(Taper>0)) return;
    const float RootChord=2.f*Area/(Span*(1.f+Taper));
    const float MAC=(2.f/3.f)*RootChord*(1.f+Taper+Taper*Taper)/(1.f+Taper);
    const float YMac=(Span/6.f)*(1.f+2.f*Taper)/(1.f+Taper);
    const float RootReferenceX=Geometry.SweepReference==EAircraftSweepReference::LeadingEdge ?
        Geometry.RootLeadingEdgeM.X : Geometry.RootLeadingEdgeM.X-0.25f*RootChord;
    const float XAc=RootReferenceX-FMath::Abs(YMac)*FMath::Tan(Geometry.SweepRadians)-
        (Geometry.SweepReference==EAircraftSweepReference::LeadingEdge ? 0.25f*MAC : 0.f);
    auto MakeWing=[&](int32 Id,float Y)
    {
        FAircraftAeroStationConfig Station;
        Station.StationId=Id; Station.Role=EAircraftAeroStationRole::Wing;
        Station.PositionDatumM=FVector(XAc,Y,Geometry.RootLeadingEdgeM.Z);
        Station.AreaM2=0.5f*Area; Station.ChordM=MAC; Station.AspectRatio=Span*Span/Area;
        Station.CL0=Configuration.Aerodynamics.CL_Zero;
        Station.CLAlphaPerRadian=Configuration.Aerodynamics.CL_Alpha;
        Station.CD0=Configuration.Aerodynamics.CD_Parasitic;
        Station.InducedDragFactor=Configuration.Aerodynamics.CD_InducedFactor;
        Station.FlapEffectiveness=1.f;
        return Station;
    };
    Geometry.Stations.Add(MakeWing(0,-YMac));
    Geometry.Stations.Add(MakeWing(1,YMac));

    FAircraftAeroStationConfig Horizontal;
    Horizontal.StationId=2; Horizontal.Role=EAircraftAeroStationRole::HorizontalTail;
    Horizontal.PositionDatumM=Geometry.HorizontalTailPositionM;
    Horizontal.AreaM2=Geometry.HorizontalTailAreaM2; Horizontal.ChordM=FMath::Max(0.25f*MAC,0.1f);
    Horizontal.AspectRatio=4.f; Horizontal.CLAlphaPerRadian=4.f;
    Horizontal.CD0=0.01f; Horizontal.InducedDragFactor=0.1f;
    Horizontal.WakeSourceIndices={0,1};
    Geometry.Stations.Add(Horizontal);

    FAircraftAeroStationConfig Vertical;
    Vertical.StationId=3; Vertical.Role=EAircraftAeroStationRole::VerticalTail;
    Vertical.PositionDatumM=Geometry.VerticalTailPositionM;
    Vertical.Orientation=FQuat(FRotationMatrix::MakeFromXZ(FVector::ForwardVector,-FVector::RightVector));
    Vertical.AreaM2=Geometry.VerticalTailAreaM2; Vertical.ChordM=FMath::Max(0.25f*MAC,0.1f);
    Vertical.AspectRatio=2.f; Vertical.CLAlphaPerRadian=4.f;
    Vertical.CD0=0.01f; Vertical.InducedDragFactor=0.1f;
    Geometry.Stations.Add(Vertical);
}
}

bool BakeAircraftTable_GameThread(const FAircraftRegularTable& Source, FAircraftCurveTablePoolPhysics& Pool,
    FAircraftTableHandle& OutHandle, FText& Error)
{
    check(IsInGameThread());
    OutHandle={};
    auto Fail=[&](const TCHAR* Message){Error=FText::FromString(Message);return false;};
    if(Pool.CurveCount>AircraftLimits::MaxCurves || Pool.TableCount>AircraftLimits::MaxTables ||
        Pool.SampleCount>AircraftLimits::MaxTableSamples)
        return Fail(TEXT("Invalid bounded table pool counts."));
    if(uint8(Source.Interpolation)>uint8(EAircraftInterpolation::Trilinear) ||
        uint8(Source.XUnits)>uint8(EAircraftTableUnits::SquareMetres) ||
        uint8(Source.YUnits)>uint8(EAircraftTableUnits::SquareMetres) ||
        uint8(Source.ZUnits)>uint8(EAircraftTableUnits::SquareMetres) ||
        uint8(Source.OutputUnits)>uint8(EAircraftTableUnits::SquareMetres))
        return Fail(TEXT("Invalid table interpolation or units."));
    if(Source.Values.IsEmpty())
    {
        if(!Source.X.IsEmpty() || !Source.Y.IsEmpty() || !Source.Z.IsEmpty())return Fail(TEXT("Empty table has authored axes but no values."));
        return true;
    }
    const int32 D=Source.Interpolation==EAircraftInterpolation::Trilinear?3:Source.Interpolation==EAircraftInterpolation::Bilinear?2:1;
    const TArray<float>* Axes[3]={&Source.X,&Source.Y,&Source.Z};
    if(Source.Extrapolation!=EAircraftExtrapolation::Constant && Source.Extrapolation!=EAircraftExtrapolation::Linear)
        return Fail(TEXT("Grid tables support only explicit constant or linear extrapolation."));
    uint64 Size=1,AxisSize=0;
    for(int32 A=0;A<3;++A)
    {
        const auto& Axis=*Axes[A];
        if(A>=D){if(!Axis.IsEmpty())return Fail(TEXT("Unused table axis must be empty."));continue;}
        if(Axis.Num()<2 || Axis.Num()>MAX_uint16)return Fail(TEXT("Active table axes require 2..65535 coordinates."));
        for(int32 I=0;I<Axis.Num();++I)
            if(!FMath::IsFinite(Axis[I]) || (I && Axis[I]<=Axis[I-1]))return Fail(TEXT("Table axes must be finite and strictly increasing."));
        Size*=Axis.Num();AxisSize+=Axis.Num();
        if(Size>AircraftLimits::MaxTableSamples)return Fail(TEXT("Table exceeds bounded sample capacity."));
    }
    if(Size!=uint64(Source.Values.Num()))return Fail(TEXT("Table dimensions do not match the X-fastest value count."));
    for(float Value:Source.Values)if(!FMath::IsFinite(Value))return Fail(TEXT("Table contains non-finite values."));
    if(Pool.TableCount>=AircraftLimits::MaxTables || Pool.SampleCount+AxisSize+Size>AircraftLimits::MaxTableSamples)
        return Fail(TEXT("Grid descriptor or sample pool capacity exceeded."));
    FAircraftTablePhysics T;
    T.Dimensions=uint8(D);T.Interpolation=Source.Interpolation;T.Extrapolation=Source.Extrapolation;
    T.AxisUnits[0]=Source.XUnits;T.AxisUnits[1]=Source.YUnits;T.AxisUnits[2]=Source.ZUnits;T.OutputUnits=Source.OutputUnits;
    for(int32 A=0;A<D;++A)
    {
        T.AxisOffsets[A]=Pool.SampleCount;T.AxisCounts[A]=uint16(Axes[A]->Num());
        for(float Value:*Axes[A])Pool.Samples[Pool.SampleCount++]=Value;
    }
    T.SampleOffset=Pool.SampleCount;
    for(float Value:Source.Values)Pool.Samples[Pool.SampleCount++]=Value;
    OutHandle.Index=Pool.TableCount;Pool.Tables[Pool.TableCount++]=T;
    return true;
}

float EvaluateTable_Internal(const FAircraftCurveTablePoolPhysics& P,FAircraftTableHandle H,const FVector& Coordinates,float Fallback)
{
    if(H.Index>=P.TableCount || H.Index>=AircraftLimits::MaxTables ||
        P.SampleCount>AircraftLimits::MaxTableSamples || Coordinates.ContainsNaN())return Fallback;
    const auto& T=P.Tables[H.Index];
    if(T.Dimensions<1 || T.Dimensions>3)return Fallback;
    uint32 Index[3]={},Stride[3]={1,1,1};float Fraction[3]={};
    uint32 ValueCount=1;
    for(uint8 A=0;A<T.Dimensions;++A)
    {
        const uint32 N=T.AxisCounts[A];
        if(N<2 || T.AxisOffsets[A]>P.SampleCount || N>P.SampleCount-T.AxisOffsets[A])return Fallback;
        const float* Axis=P.Samples+T.AxisOffsets[A];
        float X=float(Coordinates[A]);
        if(T.Extrapolation==EAircraftExtrapolation::Constant)X=FMath::Clamp(X,Axis[0],Axis[N-1]);
        uint32 Lo=0,Hi=N-1;
        while(Hi-Lo>1){const uint32 Mid=(Lo+Hi)/2;if(X<Axis[Mid])Hi=Mid;else Lo=Mid;}
        if (!(Axis[Lo+1]>Axis[Lo]) || !FMath::IsFinite(X) || ValueCount>P.SampleCount/N)return Fallback;
        Index[A]=Lo;Fraction[A]=(X-Axis[Lo])/(Axis[Lo+1]-Axis[Lo]);
        Stride[A]=ValueCount;ValueCount*=N;
    }
    if(T.SampleOffset>P.SampleCount || ValueCount>P.SampleCount-T.SampleOffset)return Fallback;
    float Result=0;
    for(uint32 Corner=0;Corner<(1u<<T.Dimensions);++Corner)
    {
        uint32 Offset=T.SampleOffset;float Weight=1;
        for(uint8 A=0;A<T.Dimensions;++A){const bool High=(Corner&(1u<<A))!=0;Offset+=(Index[A]+uint32(High))*Stride[A];Weight*=High?Fraction[A]:1-Fraction[A];}
        Result+=Weight*P.Samples[Offset];
    }
    return FMath::IsFinite(Result)?Result:Fallback;
}

float EvaluateCurve_Internal(const FAircraftCurveTablePoolPhysics& P, FAircraftCurveHandle H, float X, float Fallback)
{
    if (H.Index>=P.CurveCount || H.Index>=AircraftLimits::MaxCurves || P.SampleCount>AircraftLimits::MaxTableSamples || !FMath::IsFinite(X)) return Fallback;
    const auto& C=P.Curves[H.Index];
    if (!C.SampleCount || C.SampleOffset>P.SampleCount || C.SampleCount>P.SampleCount-C.SampleOffset) return Fallback;
    const float* V=P.Samples+C.SampleOffset;
    if (C.SampleCount==1) return V[0];
    if (!(C.XMax>C.XMin) || !FMath::IsFinite(C.XMin) || !FMath::IsFinite(C.XMax) ||
        !FMath::IsFinite(C.XMax-C.XMin)) return Fallback;
    float Offset=0;
    if (X<C.XMin || X>C.XMax)
    {
        const auto Mode=X<C.XMin?C.PreExtrapolation:C.PostExtrapolation;
        if (Mode==EAircraftExtrapolation::Constant) return X<C.XMin?V[0]:V[C.SampleCount-1];
        if (Mode==EAircraftExtrapolation::Linear)
        {
            const float Value=X<C.XMin?V[0]+(X-C.XMin)*C.PreSlope:V[C.SampleCount-1]+(X-C.XMax)*C.PostSlope;
            return FMath::IsFinite(Value)?Value:Fallback;
        }
        const bool bAfterDomain = X > C.XMax;
        double Cycle=FMath::FloorToDouble((double(X)-C.XMin)/(C.XMax-C.XMin));
        X=float(double(X)-Cycle*(C.XMax-C.XMin));
        // FRichCurve keeps the last endpoint at exact positive repeat seams.
        if (bAfterDomain && X == C.XMin)
        {
            X = C.XMax;
            Cycle -= 1.0;
        }
        if (Mode==EAircraftExtrapolation::CycleWithOffset) Offset=float(Cycle*(V[C.SampleCount-1]-V[0]));
        if (Mode==EAircraftExtrapolation::Oscillate && FMath::Fmod(FMath::Abs(Cycle),2.0)>=1.0) X=C.XMax-(X-C.XMin);
    }
    if(C.bPiecewise)
    {
        if(C.AxisOffset>P.SampleCount || C.SampleCount>P.SampleCount-C.AxisOffset ||
            C.RegionModeOffset>P.SampleCount || C.SampleCount>P.SampleCount-C.RegionModeOffset)return Fallback;
        const float* Axis=P.Samples+C.AxisOffset;
        if(X>=C.XMax)return V[C.SampleCount-1]+Offset;
        int32 Lo=0,Hi=C.SampleCount-1;
        while(Hi-Lo>1){const int32 Mid=(Lo+Hi)/2;if(X<Axis[Mid])Hi=Mid;else Lo=Mid;}
        if(P.Samples[C.RegionModeOffset+Lo]==0)return V[Lo]+Offset;
        return FMath::Lerp(V[Lo],V[Lo+1],(X-Axis[Lo])/(Axis[Lo+1]-Axis[Lo]))+Offset;
    }
    if (!FMath::IsFinite(C.InvXStep) || !(C.InvXStep>0) || !FMath::IsFinite(X)) return Fallback;
    const float T=FMath::Clamp((X-C.XMin)*C.InvXStep,0.f,float(C.SampleCount-1));
    const int32 I=FMath::Min(FMath::FloorToInt(T),int32(C.SampleCount)-2);
    return FMath::Lerp(V[I],V[I+1],T-I)+Offset;
}

bool CanInstallAircraftConfiguration_Internal(uint64 Epoch,uint64 InputEpoch,const FAircraftPhysicsConfig& Active,const FAircraftPhysicsConfig& Candidate)
{
    return Epoch!=0 && Epoch==InputEpoch && Candidate.SchemaVersion==1 && Candidate.Revision>Active.Revision &&
        (Active.Revision==0 || (Candidate.TopologyHash==Active.TopologyHash && Candidate.Controls.TrimLayoutHash==Active.Controls.TrimLayoutHash));
}

bool BakeAircraftCurve_GameThread(const FRuntimeFloatCurve& Source, FAircraftCurveTablePoolPhysics& Pool,
    FAircraftCurveHandle& OutHandle,FText& Error,EAircraftTableUnits InputUnits,EAircraftTableUnits OutputUnits,float Tolerance)
{
    check(IsInGameThread());
    OutHandle={};
    auto Fail=[&](const TCHAR* Message){ Error=FText::FromString(Message);return false; };
    if (Pool.CurveCount>AircraftLimits::MaxCurves || Pool.TableCount>AircraftLimits::MaxTables ||
        Pool.SampleCount>AircraftLimits::MaxTableSamples)
        return Fail(TEXT("Invalid bounded curve pool counts."));
    if (uint8(InputUnits)>uint8(EAircraftTableUnits::SquareMetres) ||
        uint8(OutputUnits)>uint8(EAircraftTableUnits::SquareMetres))
        return Fail(TEXT("Invalid curve units."));
    if (!FMath::IsFinite(Tolerance) || Tolerance<=0) return Fail(TEXT("Curve tolerance must be finite and positive."));
    const FRichCurve* Curve=Source.GetRichCurveConst();
    if (!Curve || Curve->Keys.IsEmpty()) return true;
    if (Pool.CurveCount>=AircraftLimits::MaxCurves) return Fail(TEXT("Curve descriptor capacity exceeded (256)."));
    for (int32 I=0;I<Curve->Keys.Num();++I)
    {
        const auto& K=Curve->Keys[I];
        if (!FMath::IsFinite(K.Time)||!FMath::IsFinite(K.Value)||!FMath::IsFinite(K.ArriveTangent)||!FMath::IsFinite(K.LeaveTangent))
            return Fail(TEXT("Curve contains a non-finite key or tangent."));
        if (I && K.Time<=Curve->Keys[I-1].Time) return Fail(TEXT("Curve key times must strictly increase."));
    }
    FAircraftCurvePhysics Desc;
    Desc.XMin=Curve->Keys[0].Time; Desc.XMax=Curve->Keys.Last().Time;
    const float Span=Desc.XMax-Desc.XMin;
    if(!FMath::IsFinite(Span) || (Curve->Keys.Num()>1 && Span<=SMALL_NUMBER))return Fail(TEXT("Curve domain is too small or overflows finite float range."));
    Desc.InputUnits=InputUnits; Desc.OutputUnits=OutputUnits;
    auto Extrap=[](ERichCurveExtrapolation Mode) {
        switch(Mode) { case RCCE_Linear:return EAircraftExtrapolation::Linear; case RCCE_Cycle:return EAircraftExtrapolation::Cycle;
        case RCCE_CycleWithOffset:return EAircraftExtrapolation::CycleWithOffset; case RCCE_Oscillate:return EAircraftExtrapolation::Oscillate;
        default:return EAircraftExtrapolation::Constant; }
    };
    Desc.PreExtrapolation=Extrap(Curve->PreInfinityExtrap); Desc.PostExtrapolation=Extrap(Curve->PostInfinityExtrap);
    if(Span>0)
    {
        if(Desc.PreExtrapolation==EAircraftExtrapolation::Linear)Desc.PreSlope=(Curve->Eval(Desc.XMin)-Curve->Eval(Desc.XMin-Span))/Span;
        if(Desc.PostExtrapolation==EAircraftExtrapolation::Linear)Desc.PostSlope=(Curve->Eval(Desc.XMax+Span)-Curve->Eval(Desc.XMax))/Span;
        if(!FMath::IsFinite(Desc.PreSlope)||!FMath::IsFinite(Desc.PostSlope))return Fail(TEXT("Curve extrapolation slope must be finite."));
    }
    // Constant-key discontinuities are stored as explicit regions. Endpoints are
    // right-continuous, matching FRichCurve; interpolation never spans a jump.
    bool bHasDiscontinuity=false;
    for(int32 I=0;I+1<Curve->Keys.Num();++I)
        bHasDiscontinuity|=Curve->Keys[I].InterpMode==RCIM_Constant && Curve->Keys[I].Value!=Curve->Keys[I+1].Value;
    if(bHasDiscontinuity)
    {
        TArray<float> Axis,Values,Modes;
        for(uint32 Resolution=257;;Resolution=(Resolution-1)*2+1)
        {
            Axis.Reset();
            for(uint32 I=0;I<Resolution;++I)Axis.Add(FMath::Lerp(Desc.XMin,Desc.XMax,float(I)/(Resolution-1)));
            for(const auto& K:Curve->Keys)Axis.Add(K.Time);
            Axis.Sort();
            for(int32 I=Axis.Num()-1;I>0;--I)if(Axis[I]==Axis[I-1])Axis.RemoveAt(I);
            if(Resolution>16385 || Axis.Num()>MAX_uint16 || Pool.SampleCount+3*Axis.Num()>AircraftLimits::MaxTableSamples)
                return Fail(TEXT("Piecewise curve cannot fit the bounded sample pool at the requested tolerance."));
            Values.SetNumUninitialized(Axis.Num());Modes.SetNumZeroed(Axis.Num());
            int32 Key=0;float MaxError=0;
            for(int32 I=0;I<Axis.Num();++I)
            {
                Values[I]=Curve->Eval(Axis[I]);
                if(!FMath::IsFinite(Values[I]))return Fail(TEXT("Piecewise curve evaluates to a non-finite value."));
                while(Key+1<Curve->Keys.Num() && Axis[I]>=Curve->Keys[Key+1].Time)++Key;
                Modes[I]=Curve->Keys[Key].InterpMode==RCIM_Constant?0.f:1.f;
            }
            for(int32 I=0;I+1<Axis.Num();++I)for(int32 J=1;J<=3;++J)
            {
                const float T=J*0.25f,Expected=Curve->Eval(FMath::Lerp(Axis[I],Axis[I+1],T));
                if(!FMath::IsFinite(Expected))return Fail(TEXT("Piecewise curve probe is non-finite."));
                MaxError=FMath::Max(MaxError,FMath::Abs(Expected-(Modes[I]==0?Values[I]:FMath::Lerp(Values[I],Values[I+1],T))));
            }
            Desc.MaxMeasuredError=MaxError;
            if(MaxError<=Tolerance)break;
        }
        Desc.bPiecewise=true;Desc.SampleCount=uint16(Axis.Num());
        Desc.SampleOffset=Pool.SampleCount;for(float V:Values)Pool.Samples[Pool.SampleCount++]=V;
        Desc.AxisOffset=Pool.SampleCount;for(float V:Axis)Pool.Samples[Pool.SampleCount++]=V;
        Desc.RegionModeOffset=Pool.SampleCount;for(float V:Modes)Pool.Samples[Pool.SampleCount++]=V;
        OutHandle.Index=Pool.CurveCount;Pool.Curves[Pool.CurveCount++]=Desc;return true;
    }
    TArray<float> Samples;
    uint32 Count=Curve->Keys.Num()==1?1:257;
    for (;; Count=(Count-1)*2+1)
    {
        if (Count>16385 || Pool.SampleCount+Count>AircraftLimits::MaxTableSamples) return Fail(TEXT("Curve tolerance cannot fit the bounded 32768-sample pool (per-curve maximum 16385)."));
        Samples.SetNumUninitialized(Count);
        Desc.SampleCount=uint16(Count); Desc.InvXStep=Count>1?(Count-1)/(Desc.XMax-Desc.XMin):0;
        for (uint32 I=0;I<Count;++I) {
            Samples[I]=Curve->Eval(Count==1?Desc.XMin:FMath::Lerp(Desc.XMin,Desc.XMax,float(I)/(Count-1)));
            if (!FMath::IsFinite(Samples[I])) return Fail(TEXT("Curve evaluates to a non-finite value."));
        }
        float MaxError=0;
        auto Probe=[&](float X) {
            const float T=FMath::Clamp((X-Desc.XMin)*Desc.InvXStep,0.f,float(Count-1));
            const int32 I=FMath::Min(FMath::FloorToInt(T),int32(Count)-2);
            const float Actual=Curve->Eval(X);
            MaxError=FMath::IsFinite(Actual)?FMath::Max(MaxError,FMath::Abs(Actual-FMath::Lerp(Samples[I],Samples[I+1],T-I))):MAX_flt;
        };
        if (Count>1) {
            for(uint32 I=0;I+1<Count;++I) for(int32 J=1;J<=3;++J) Probe(Desc.XMin+(I+J*0.25f)/Desc.InvXStep);
            for(const auto& K:Curve->Keys) Probe(K.Time);
        }
        Desc.MaxMeasuredError=MaxError;
        if(MaxError<=Tolerance) break;
    }
    Desc.SampleOffset=Pool.SampleCount;
    for(uint32 I=0;I<Count;++I) Pool.Samples[Pool.SampleCount++]=Samples[I];
    OutHandle.Index=Pool.CurveCount;
    Pool.Curves[Pool.CurveCount++]=Desc;
    return true;
}

// Only numeric physical target data crosses the snapshot boundary. Bone aliases remain GT-owned.
static bool BakeDamageConfiguration_GameThread(const FFlightConfiguration& A,
    FAircraftPhysicsConfig& O, TArray<FText>& Errors)
{
    check(IsInGameThread());
    const auto& D = A.Damage;
    auto Fail = [&](const FString& Message) { Errors.Add(FText::FromString(TEXT("Damage: ") + Message)); };
    const int32 InitialErrorCount = Errors.Num();
    if (D.Targets.Num() > AircraftLimits::MaxDamageTargets || D.BoneMappings.Num() > AircraftLimits::MaxDamageMappings)
    {
        Fail(TEXT("capacity exceeded (76 physical targets / 128 bone aliases)."));
        return false;
    }
    O.Damage.bSupportSurfacesDamage = D.bSupportSurfacesDamage;
    O.Damage.TargetCount = uint8(D.Targets.Num());
    auto Hash = [&](uint32 Value) { O.TopologyHash = HashCombine(O.TopologyHash, Value); };
    Hash(GetTypeHash(D.bSupportSurfacesDamage)); Hash(GetTypeHash(D.Targets.Num()));
    auto ValidType = [](EAircraftDamageTargetType Type) { return uint8(Type) <= uint8(EAircraftDamageTargetType::LandingGear); };
    auto FindTarget = [&](EAircraftDamageTargetType Type, int32 Id)
    {
        return D.Targets.IndexOfByPredicate([&](const FAircraftDamageTargetConfig& T) { return T.TargetType == Type && T.TargetId == Id; });
    };
    double RemovedMass = 0;
    for (int32 I = 0; I < D.Targets.Num(); ++I)
    {
        const auto& T = D.Targets[I];
        auto& P = O.Damage.Targets[I];
        if (!ValidType(T.TargetType) || T.TargetId < 0 || FindTarget(T.TargetType, T.TargetId) != I)
            Fail(FString::Printf(TEXT("target %d has an invalid type/ID or duplicates a physical target."), I));
        int32 Index = INDEX_NONE;
        switch (T.TargetType)
        {
        case EAircraftDamageTargetType::AeroStation:
            Index = A.Geometry.Stations.IndexOfByPredicate([&](const FAircraftAeroStationConfig& V) { return V.StationId == T.TargetId; }); break;
        case EAircraftDamageTargetType::ControlSurface:
            Index = A.Controls.Actuators.IndexOfByPredicate([&](const FAircraftActuatorConfig& V) { return V.SurfaceId == T.TargetId; }); break;
        case EAircraftDamageTargetType::Engine:
            if (A.Engines.IsValidIndex(T.TargetId)) Index = T.TargetId; break;
        case EAircraftDamageTargetType::FuelTank:
            if (A.MassBalance.Tanks.IsValidIndex(T.TargetId)) Index = T.TargetId; break;
        case EAircraftDamageTargetType::LandingGear:
            // Actual wheel count/bone binding is component-specific and validated at initialization in Prompt 2.
            if (T.TargetId >= 0 && T.TargetId < int32(AircraftLimits::MaxGearWheels)) Index = T.TargetId;
            break;
        default: break;
        }
        if (Index == INDEX_NONE) Fail(FString::Printf(TEXT("target %d references a missing domain ID/index."), I));
        P.TargetType = T.TargetType; P.DomainIndex = uint8(FMath::Max(0, Index));
        P.ParentTargetIndex = int16(T.ParentTargetIndex);
        if (T.ParentTargetIndex < INDEX_NONE || T.ParentTargetIndex >= D.Targets.Num() || T.ParentTargetIndex == I)
            Fail(TEXT("parent index must reference another damage target or be -1."));
        int32 Parent = T.ParentTargetIndex;
        for (int32 Depth = 0; Parent >= 0 && Parent < D.Targets.Num(); ++Depth)
        {
            if (Parent == I || Depth >= D.Targets.Num()) { Fail(TEXT("structural attachment graph contains a cycle.")); break; }
            Parent = D.Targets[Parent].ParentTargetIndex;
        }
        const auto& V = T.StructuralInertiaDiagonalKgM2;
        const auto& W = T.StructuralInertiaOffDiagonalKgM2;
        const double Minor = V.X * V.Y - W.X * W.X;
        const double Det = V.X*V.Y*V.Z + 2*W.X*W.Y*W.Z - V.X*W.Z*W.Z - V.Y*W.Y*W.Y - V.Z*W.X*W.X;
        const bool bPointMass = V.IsZero() && W.IsZero();
        if (V.ContainsNaN() || W.ContainsNaN() || (!bPointMass &&
            (V.X <= 0 || Minor <= 0 || Det <= 0 || !FMath::IsFinite(Minor) || !FMath::IsFinite(Det))))
            Fail(TEXT("structural tensor must be finite SPD or explicitly zero for a point mass."));
        if (!FMath::IsFinite(T.StructuralMassKg) || T.StructuralMassKg < 0 || (T.StructuralMassKg == 0 && !bPointMass))
            Fail(TEXT("structural mass must be finite/nonnegative; zero mass requires zero inertia."));
        if(T.StructuralMassKg==0 && !T.bExplicitlyMassless)
            Fail(TEXT("zero-mass damage targets must opt in with bExplicitlyMassless."));
        if (T.StructuralCentroidDatumM.ContainsNaN() || T.InboardAerodynamicCenterDatumM.ContainsNaN())
            Fail(TEXT("structural centroid and aerodynamic center must be finite datum positions."));
        if (!FMath::IsFinite(T.FailureThreshold) || T.FailureThreshold <= 0 || T.FailureThreshold > 1 ||
            !FMath::IsFinite(T.RaggedDragDeltaCD0) || T.RaggedDragDeltaCD0 < 0 ||
            !FMath::IsFinite(T.SeveredRootDragAreaM2) || T.SeveredRootDragAreaM2 < 0 ||
            !FMath::IsFinite(T.LeakKgPerSecondAtFullDamage) || T.LeakKgPerSecondAtFullDamage < 0 ||
            uint8(T.SurfaceMode) > uint8(EAircraftSurfaceDamageMode::JamAtThreshold) ||
            uint8(T.EngineMode) > uint8(EAircraftEngineDamageMode::Seize))
            Fail(TEXT("invalid failure threshold, loss coefficient, leak rate or failure mode."));
        RemovedMass += T.StructuralMassKg;
        P.StructuralMassKg = T.StructuralMassKg;
        P.bExplicitlyMassless = T.bExplicitlyMassless;
        P.StructuralCentroidDatumM = T.StructuralCentroidDatumM;
        P.StructuralInertiaDiagonalKgM2 = V; P.StructuralInertiaOffDiagonalKgM2 = W;
        P.InboardAerodynamicCenterDatumFRDM = AircraftPhysicsMath::PolarUEToFRD_Internal(T.InboardAerodynamicCenterDatumM);
        P.RaggedDragDeltaCD0 = T.RaggedDragDeltaCD0; P.SeveredRootDragAreaM2 = T.SeveredRootDragAreaM2;
        P.FailureThreshold = T.FailureThreshold; P.LeakKgPerSecondAtFullDamage = T.LeakKgPerSecondAtFullDamage;
        P.SurfaceMode = T.SurfaceMode; P.EngineMode = T.EngineMode;
        FText CurveError;
        if(!BakeSafetyCurve(T.OverspeedDamageRateCurve,O.Tables,P.OverspeedDamageRateCurve,CurveError))Fail(CurveError.ToString());
        if(P.OverspeedDamageRateCurve.IsValid() && !D.bSupportSurfacesDamage)Fail(TEXT("Overspeed damage calibration requires enabled physical damage."));
        Hash(GetTypeHash(uint8(T.TargetType))); Hash(GetTypeHash(T.TargetId)); Hash(GetTypeHash(T.ParentTargetIndex));
        // Installed structural partition cannot change silently while damage state survives.
        Hash(GetTypeHash(T.StructuralMassKg)); Hash(GetTypeHash(T.bExplicitlyMassless)); Hash(GetTypeHash(T.StructuralCentroidDatumM));
        Hash(GetTypeHash(V)); Hash(GetTypeHash(W));
    }
    if (!FMath::IsFinite(RemovedMass) || RemovedMass >= A.MassBalance.DryMassKg)
        Fail(TEXT("removable parts must leave positive dry core mass; parts are subsets, not additions."));
    if(RemovedMass>0 && RemovedMass<A.MassBalance.DryMassKg && FMath::IsFinite(RemovedMass))
    {
        // Subtract exclusive parts in common datum axes, then shift retained core
        // back to its own centroid. Dry inertia includes those installed parts.
        const auto& M=A.MassBalance;
        FVector FirstMoment=M.DryCOMDatumM*M.DryMassKg;
        FVector Diagonal(M.MomentOfInertia_Roll,M.MomentOfInertia_Pitch,M.MomentOfInertia_Yaw);
        FVector Off=M.InertiaOffDiagonalKgM2;
        auto Shift=[&](double Mass,const FVector& R)
        {
            Diagonal+=Mass*FVector(R.Y*R.Y+R.Z*R.Z,R.X*R.X+R.Z*R.Z,R.X*R.X+R.Y*R.Y);
            Off-=Mass*FVector(R.X*R.Y,R.X*R.Z,R.Y*R.Z);
        };
        Shift(M.DryMassKg,M.DryCOMDatumM);
        for(const auto& T:D.Targets)
        {
            FirstMoment-=T.StructuralMassKg*T.StructuralCentroidDatumM;
            Diagonal-=T.StructuralInertiaDiagonalKgM2; Off-=T.StructuralInertiaOffDiagonalKgM2;
            Shift(-T.StructuralMassKg,T.StructuralCentroidDatumM);
        }
        const double CoreMass=M.DryMassKg-RemovedMass;
        Shift(-CoreMass,FirstMoment/CoreMass);
        const double Det=Diagonal.X*Diagonal.Y*Diagonal.Z+2*Off.X*Off.Y*Off.Z-
            Diagonal.X*Off.Z*Off.Z-Diagonal.Y*Off.Y*Off.Y-Diagonal.Z*Off.X*Off.X;
        if(Diagonal.ContainsNaN() || Off.ContainsNaN() || Diagonal.X<=0 ||
            Diagonal.X*Diagonal.Y-Off.X*Off.X<=0 || !FMath::IsFinite(Det) || Det<=0)
            Fail(TEXT("exclusive structural partition leaves a non-SPD retained core inertia."));
        // A positive inertia alone is insufficient: its second moment matrix
        // (half trace(I) identity - I) must also be positive semidefinite.
        const FVector Second=FVector((Diagonal.X+Diagonal.Y+Diagonal.Z)*0.5)-Diagonal;
        const double SecondDet=Second.X*Second.Y*Second.Z-2*Off.X*Off.Y*Off.Z-
            Second.X*Off.Z*Off.Z-Second.Y*Off.Y*Off.Y-Second.Z*Off.X*Off.X;
        if(Second.GetMin()<0 || Second.X*Second.Y<Off.X*Off.X || Second.X*Second.Z<Off.Y*Off.Y ||
            Second.Y*Second.Z<Off.Z*Off.Z || !FMath::IsFinite(SecondDet) || SecondDet<0)
            Fail(TEXT("exclusive structural partition leaves a physically unrealizable core tensor."));
    }
    Hash(GetTypeHash(D.BoneMappings.Num()));
    for (int32 I = 0; I < D.BoneMappings.Num(); ++I)
    {
        const auto& M = D.BoneMappings[I];
        if (M.BoneName.IsNone() || !ValidType(M.TargetType) || FindTarget(M.TargetType, M.TargetId) == INDEX_NONE)
            Fail(TEXT("bone mapping requires a nonempty name and an existing physical target profile."));
        for (int32 J = 0; J < I; ++J)
            if (D.BoneMappings[J].BoneName == M.BoneName && D.BoneMappings[J].TargetType == M.TargetType && D.BoneMappings[J].TargetId == M.TargetId)
                Fail(TEXT("duplicate bone-to-target edge would multiply one hit."));
        Hash(GetTypeHash(M.BoneName)); Hash(GetTypeHash(uint8(M.TargetType))); Hash(GetTypeHash(M.TargetId)); Hash(GetTypeHash(M.bHideBoneOnLoss));
    }
    if (D.bSupportSurfacesDamage && (D.Targets.IsEmpty() || D.BoneMappings.IsEmpty()))
        Fail(TEXT("enabled damage authoring requires targets and bone mappings."));
    return Errors.Num() == InitialErrorCount;
}

bool BuildAircraftPhysicsSnapshot_GameThread(const UFixedWingFlightConfig& Asset,uint64 Revision,FAircraftPhysicsConfig& OutConfig,TArray<FText>& Errors)
{
    check(IsInGameThread());
    Errors.Reset();
    FFlightConfiguration A=Asset.FlightConfiguration;
    GenerateConventionalStations_GameThread(A);
    // This allocation is GT-only. Failure never mutates the caller's last good snapshot.
    auto Candidate=MakeUnique<FAircraftPhysicsConfig>();
    auto& O=*Candidate;
    O.Revision=Revision;
    auto Fail=[&](const FString& Message){Errors.Add(FText::FromString(Message));};
    auto Finite=[&](double Value,const TCHAR* Name){if(!FMath::IsFinite(Value))Fail(FString(Name)+TEXT(" must be finite."));};
    auto Positive=[&](double Value,const TCHAR* Name){if(!FMath::IsFinite(Value)||Value<=0)Fail(FString(Name)+TEXT(" must be finite and positive."));};
    if(!Revision)Fail(TEXT("Revision zero is reserved for unconfigured callbacks."));
    if(uint8(A.Fidelity.FlightModel)>uint8(EFlightModel::Custom) ||
        uint8(A.Atmosphere.Model)>uint8(EAircraftAtmosphereModel::ISA) ||
        uint8(A.Geometry.SweepReference)>uint8(EAircraftSweepReference::QuarterChord) ||
        uint8(A.Aerodynamics.FlapDragModel)>uint8(EAircraftFlapDragModel::TotalCoefficient))
        Fail(TEXT("Flight, atmosphere, sweep, or flap-drag mode enum is invalid."));
    if(A.Engines.Num()>AircraftLimits::MaxEngines || A.Controls.Actuators.Num()>AircraftLimits::MaxActuators || A.MassBalance.Tanks.Num()>AircraftLimits::MaxTanks) {
        Fail(TEXT("Configuration exceeds engine (8), actuator (24), or tank (16) capacity."));return false;
    }
    if((Asset.FlightConfiguration.ControlLaws.IsEmpty() && uint8(A.Controls.Law)>uint8(EAircraftControlLaw::SimpleRateDemand)) ||
        uint8(A.Controls.AllocationMode)>uint8(EAircraftControlAllocationMode::DampedLeastSquares))
        Fail(TEXT("Control law or allocation mode is invalid."));
    if(A.Controls.ThrustVectoringMaxAngle!=0) Fail(TEXT("Thrust vectoring requires the mounted propulsion implementation; the duplicate tail-arm torque path is retired."));
    if(A.DatumInBodyCm.ContainsNaN())Fail(TEXT("Datum must be finite."));
    O.DatumInBodyCm=A.DatumInBodyCm;
    {FText Error;if(!BakeAircraftTable_GameThread(A.Controls.GainSchedule,O.Tables,O.Controls.GainSchedule,Error))Fail(Error.ToString());}
    O.Controls.PilotTrim=A.Controls.PilotTrim;
    if(!Asset.FlightConfiguration.ControlLaws.IsEmpty())for(int32 Axis=0;Axis<3;++Axis)
        O.Controls.PilotTrim.Axis(Axis).bEnabled=A.Controls.PilotTrim.Axis(Axis).bEnabled;
    O.Controls.AutoTrimMinimumRadians=A.Controls.AutoTrimMinimumRadians;
    O.Controls.AutoTrimMaximumRadians=A.Controls.AutoTrimMaximumRadians;
    uint32 TrimHash=0;
    for(int32 Axis=0;Axis<3;++Axis)
    {
        const auto& T=A.Controls.PilotTrim.Axis(Axis);
        TrimHash=HashCombine(TrimHash,GetTypeHash(O.Controls.PilotTrim.Axis(Axis).bEnabled));
        const float Values[]={T.InitialPosition,T.PositiveRatePerSecond,T.NegativeRatePerSecond,T.ClickStep,
            T.SurfaceMinimumRadians,T.SurfaceMaximumRadians,T.ReferenceMinimum,T.ReferenceMaximum,
            T.ArcadeMinimumRateRadiansPerSecond,T.ArcadeMaximumRateRadiansPerSecond};
        for(int32 J=0;J<(Asset.FlightConfiguration.ControlLaws.IsEmpty()?10:4);++J)Finite(Values[J],TEXT("Pilot trim scalar"));
        for(int32 J=0;J<4;++J)TrimHash=HashCombine(TrimHash,GetTypeHash(Values[J]));
        if(FMath::Abs(T.InitialPosition)>1||T.PositiveRatePerSecond<0||T.NegativeRatePerSecond<0||T.ClickStep<0||T.ClickStep>2||
            (Asset.FlightConfiguration.ControlLaws.IsEmpty() && (T.EnabledLaws<0||T.EnabledLaws>15||T.SurfaceMinimumRadians>0||T.SurfaceMaximumRadians<0||
            T.ReferenceMinimum>0||T.ReferenceMaximum<0||T.ArcadeMinimumRateRadiansPerSecond>0||T.ArcadeMaximumRateRadiansPerSecond<0)))
            Fail(TEXT("Pilot trim domains, rates or law mask are invalid."));
        if(O.Controls.PilotTrim.Axis(Axis).bEnabled)
        {
            if(T.PositiveRatePerSecond<=0||T.NegativeRatePerSecond<=0||T.ClickStep<=0)Fail(TEXT("Enabled pilot trim requires authored travel rates and click step."));
            if(Asset.FlightConfiguration.ControlLaws.IsEmpty() && (T.EnabledLaws&7)&&T.SurfaceMinimumRadians==T.SurfaceMaximumRadians)Fail(TEXT("Physical pilot trim requires nonzero Direct/ground surface authority."));
            if(Asset.FlightConfiguration.ControlLaws.IsEmpty() && ((T.EnabledLaws&2)||((T.EnabledLaws&4)&&Axis!=1))&&T.ReferenceMinimum==T.ReferenceMaximum)Fail(TEXT("FBW pilot trim requires nonzero reference authority."));
            if(Asset.FlightConfiguration.ControlLaws.IsEmpty() && (T.EnabledLaws&8)&&T.ArcadeMinimumRateRadiansPerSecond==T.ArcadeMaximumRateRadiansPerSecond)Fail(TEXT("Arcade pilot trim requires nonzero rate authority."));
        }
    }
    const auto& PT=A.Controls.PilotTrim;
    if(Asset.FlightConfiguration.ControlLaws.IsEmpty()){Finite(PT.MinimumCASMps,TEXT("Trim minimum CAS"));Finite(PT.MaximumCASMps,TEXT("Trim maximum CAS"));}
    if(Asset.FlightConfiguration.ControlLaws.IsEmpty() && (PT.Pitch.EnabledLaws&4)&&(PT.MinimumCASMps<=0||PT.MinimumCASMps>=A.Controls.TrimCalibratedAirspeedMps||PT.MaximumCASMps<=A.Controls.TrimCalibratedAirspeedMps))
        Fail(TEXT("CStarU trim CAS endpoints must strictly bracket the positive baseline CAS."));
    O.Controls.TrimLayoutHash=TrimHash;
    Finite(A.Controls.AutoTrimMinimumRadians,TEXT("Auto trim minimum"));Finite(A.Controls.AutoTrimMaximumRadians,TEXT("Auto trim maximum"));
    Finite(A.Controls.AutoTrimRateRadiansPerSecond,TEXT("Auto trim rate"));
    Finite(A.Controls.AlphaFloorThrottle,TEXT("Alpha floor throttle"));Finite(A.Controls.ThrustAsymmetryCompensationGain,TEXT("Thrust asymmetry gain"));
    if(A.Controls.AutoTrimMinimumRadians>0||A.Controls.AutoTrimMaximumRadians<0||A.Controls.AutoTrimMinimumRadians>=A.Controls.AutoTrimMaximumRadians||A.Controls.AutoTrimRateRadiansPerSecond<0)
        Fail(TEXT("Auto trim requires ordered bounds containing zero and a nonnegative rate."));
    O.Controls.TrimRadians=A.Controls.TrimRadians;
    O.Controls.GroundTrimRadians=A.Controls.GroundTrimRadians;
    O.Controls.bEnableAlphaProtection=A.Controls.bEnableAlphaProtection;O.Controls.bEnableAlphaFloor=A.Controls.bEnableAlphaFloor;
    O.Controls.bEnableAutothrottle=A.Controls.bEnableAutothrottle;
    O.Controls.bEnableThrustAsymmetryCompensation=A.Controls.bEnableThrustAsymmetryCompensation;
    O.Controls.bResetIntegratorsOnGround=A.Controls.bResetIntegratorsOnGround;
    O.Controls.bEnableAutoTrim=A.Controls.bEnableAutoTrim;
    if(A.Controls.TrimRadians.ContainsNaN())Fail(TEXT("Control trim must be finite."));
    if(A.Controls.GroundTrimRadians.ContainsNaN())Fail(TEXT("Ground control trim must be finite."));
    O.Fidelity.FlightModel=A.Fidelity.FlightModel;
    O.Fidelity.bEnableAtmosphericWind=A.Fidelity.bEnableAtmosphericWind;
    O.Fidelity.bEnableMultiStationAero=A.Fidelity.bEnableMultiStationAero;
    O.Fidelity.bUseSimpleArcadeSpool=A.Fidelity.bUseSimpleArcadeSpool;
    O.Fidelity.bIgnoreAsymmetricThrustTorque=A.Fidelity.bIgnoreAsymmetricThrustTorque;
    O.Fidelity.bAlignArcadeThrustWithBodyForward=A.Fidelity.bAlignArcadeThrustWithBodyForward;
    O.Fidelity.bInfiniteFuel=A.Fidelity.bInfiniteFuel;
    O.Fidelity.FlightPeriodSeconds=A.Fidelity.FlightPeriodSeconds;
    Finite(A.Fidelity.FlightPeriodSeconds,TEXT("A.Fidelity.FlightPeriodSeconds"));
    O.Fidelity.EngineSurfacePeriodSeconds=A.Fidelity.EngineSurfacePeriodSeconds;
    Finite(A.Fidelity.EngineSurfacePeriodSeconds,TEXT("A.Fidelity.EngineSurfacePeriodSeconds"));
    O.Fidelity.DiagnosticPeriodSeconds=A.Fidelity.DiagnosticPeriodSeconds;
    Finite(A.Fidelity.DiagnosticPeriodSeconds,TEXT("A.Fidelity.DiagnosticPeriodSeconds"));
    O.Fidelity.NetworkPeriodSeconds=A.Fidelity.NetworkPeriodSeconds;
    Finite(A.Fidelity.NetworkPeriodSeconds,TEXT("A.Fidelity.NetworkPeriodSeconds"));
    O.Execution.bSimpleAtmosphere=A.Atmosphere.Model==EAircraftAtmosphereModel::Simple;
    O.Execution.bWind=A.Fidelity.bEnableAtmosphericWind;
    O.Execution.bLumpedAero=!A.Fidelity.bEnableMultiStationAero;
    O.Execution.bSimpleSpool=A.Fidelity.bUseSimpleArcadeSpool;
    O.Execution.bFixedMass=A.MassBalance.Mode==EAircraftMassMode::Fixed;
    O.Geometry.WingArea=A.Geometry.WingArea;
    Finite(A.Geometry.WingArea,TEXT("A.Geometry.WingArea"));
    O.Geometry.MeanAerodynamicChord_m=A.Geometry.MeanAerodynamicChord_m;
    Finite(A.Geometry.MeanAerodynamicChord_m,TEXT("A.Geometry.MeanAerodynamicChord_m"));
    O.Geometry.Wingspan_m=A.Geometry.Wingspan_m;
    Finite(A.Geometry.Wingspan_m,TEXT("A.Geometry.Wingspan_m"));
    O.Geometry.TaperRatio=A.Geometry.TaperRatio;
    Finite(A.Geometry.TaperRatio,TEXT("A.Geometry.TaperRatio"));
    O.Geometry.SweepRadians=A.Geometry.SweepRadians;
    Finite(A.Geometry.SweepRadians,TEXT("A.Geometry.SweepRadians"));
    O.Geometry.RootLeadingEdgeM=A.Geometry.RootLeadingEdgeM;
    if(A.Geometry.RootLeadingEdgeM.ContainsNaN())Fail(TEXT("A.Geometry.RootLeadingEdgeM must be finite."));
    O.Geometry.HorizontalTailAreaM2=A.Geometry.HorizontalTailAreaM2;
    Finite(A.Geometry.HorizontalTailAreaM2,TEXT("A.Geometry.HorizontalTailAreaM2"));
    O.Geometry.HorizontalTailPositionM=A.Geometry.HorizontalTailPositionM;
    if(A.Geometry.HorizontalTailPositionM.ContainsNaN())Fail(TEXT("A.Geometry.HorizontalTailPositionM must be finite."));
    O.Geometry.VerticalTailAreaM2=A.Geometry.VerticalTailAreaM2;
    Finite(A.Geometry.VerticalTailAreaM2,TEXT("A.Geometry.VerticalTailAreaM2"));
    O.Geometry.VerticalTailPositionM=A.Geometry.VerticalTailPositionM;
    if(A.Geometry.VerticalTailPositionM.ContainsNaN())Fail(TEXT("A.Geometry.VerticalTailPositionM must be finite."));
    O.Aerodynamics.GlobalAeroScale=A.Aerodynamics.GlobalAeroScale;
    Finite(A.Aerodynamics.GlobalAeroScale,TEXT("A.Aerodynamics.GlobalAeroScale"));
    if(A.Aerodynamics.GlobalAeroScale<0.f)Fail(TEXT("Global aerodynamic scale must be nonnegative."));
    O.Aerodynamics.CL_Zero=A.Aerodynamics.CL_Zero;
    Finite(A.Aerodynamics.CL_Zero,TEXT("A.Aerodynamics.CL_Zero"));
    O.Aerodynamics.CL_Alpha=A.Aerodynamics.CL_Alpha;
    Finite(A.Aerodynamics.CL_Alpha,TEXT("A.Aerodynamics.CL_Alpha"));
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Aerodynamics.LiftCurve_AoA,O.Tables,O.Aerodynamics.LiftCurve_AoA,Error,EAircraftTableUnits::Degrees)) Fail(TEXT("A.Aerodynamics.LiftCurve_AoA: ")+Error.ToString()); }
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Aerodynamics.LiftCurve_Mach,O.Tables,O.Aerodynamics.LiftCurve_Mach,Error,EAircraftTableUnits::Dimensionless)) Fail(TEXT("A.Aerodynamics.LiftCurve_Mach: ")+Error.ToString()); }
    O.Aerodynamics.StallAoA_Degrees=A.Aerodynamics.StallAoA_Degrees;
    Finite(A.Aerodynamics.StallAoA_Degrees,TEXT("A.Aerodynamics.StallAoA_Degrees"));
    O.Aerodynamics.StallAoA_FullDrop_Degrees=A.Aerodynamics.StallAoA_FullDrop_Degrees;
    Finite(A.Aerodynamics.StallAoA_FullDrop_Degrees,TEXT("A.Aerodynamics.StallAoA_FullDrop_Degrees"));
    O.Aerodynamics.StallCL_RetainFraction=A.Aerodynamics.StallCL_RetainFraction;
    Finite(A.Aerodynamics.StallCL_RetainFraction,TEXT("A.Aerodynamics.StallCL_RetainFraction"));
    O.Aerodynamics.StallBehavior=A.Aerodynamics.StallBehavior;
    O.Aerodynamics.StallTorquePeak=A.Aerodynamics.StallTorquePeak;
    Finite(A.Aerodynamics.StallTorquePeak,TEXT("A.Aerodynamics.StallTorquePeak"));
    O.Aerodynamics.SoftDropPitchMomentFraction=A.Aerodynamics.SoftDropPitchMomentFraction;
    Finite(A.Aerodynamics.SoftDropPitchMomentFraction,TEXT("A.Aerodynamics.SoftDropPitchMomentFraction"));
    O.Aerodynamics.StallBuffetRollFrequency=A.Aerodynamics.StallBuffetRollFrequency;
    Finite(A.Aerodynamics.StallBuffetRollFrequency,TEXT("A.Aerodynamics.StallBuffetRollFrequency"));
    O.Aerodynamics.StallBuffetPitchFrequency=A.Aerodynamics.StallBuffetPitchFrequency;
    Finite(A.Aerodynamics.StallBuffetPitchFrequency,TEXT("A.Aerodynamics.StallBuffetPitchFrequency"));
    O.Aerodynamics.StallBuffetPitchFraction=A.Aerodynamics.StallBuffetPitchFraction;
    Finite(A.Aerodynamics.StallBuffetPitchFraction,TEXT("A.Aerodynamics.StallBuffetPitchFraction"));
    O.Aerodynamics.StallBuffetPitchPhaseOffset=A.Aerodynamics.StallBuffetPitchPhaseOffset;
    Finite(A.Aerodynamics.StallBuffetPitchPhaseOffset,TEXT("A.Aerodynamics.StallBuffetPitchPhaseOffset"));
    O.Aerodynamics.StallIntensityInterpRate=A.Aerodynamics.StallIntensityInterpRate;
    Finite(A.Aerodynamics.StallIntensityInterpRate,TEXT("A.Aerodynamics.StallIntensityInterpRate"));
    O.Aerodynamics.GroundEffectAltitude=A.Aerodynamics.GroundEffectAltitude;
    Finite(A.Aerodynamics.GroundEffectAltitude,TEXT("A.Aerodynamics.GroundEffectAltitude"));
    O.Aerodynamics.GroundEffectMaxMultiplier=A.Aerodynamics.GroundEffectMaxMultiplier;
    Finite(A.Aerodynamics.GroundEffectMaxMultiplier,TEXT("A.Aerodynamics.GroundEffectMaxMultiplier"));
    O.Aerodynamics.FlapExtensionTimeSeconds=A.Aerodynamics.FlapExtensionTimeSeconds;
    Positive(A.Aerodynamics.FlapExtensionTimeSeconds,TEXT("A.Aerodynamics.FlapExtensionTimeSeconds"));
    O.Aerodynamics.FlapRetractionTimeSeconds=A.Aerodynamics.FlapRetractionTimeSeconds;
    Positive(A.Aerodynamics.FlapRetractionTimeSeconds,TEXT("A.Aerodynamics.FlapRetractionTimeSeconds"));
    O.Aerodynamics.FlapCL_Max=A.Aerodynamics.FlapCL_Max;
    Finite(A.Aerodynamics.FlapCL_Max,TEXT("A.Aerodynamics.FlapCL_Max"));
    O.Aerodynamics.FlapCD_Max=A.Aerodynamics.FlapCD_Max;
    Finite(A.Aerodynamics.FlapCD_Max,TEXT("A.Aerodynamics.FlapCD_Max"));
    O.Aerodynamics.FlapCm_Max=A.Aerodynamics.FlapCm_Max;
    Finite(A.Aerodynamics.FlapCm_Max,TEXT("A.Aerodynamics.FlapCm_Max"));
    O.Aerodynamics.FlapStallAoAOffset=A.Aerodynamics.FlapStallAoAOffset;
    Finite(A.Aerodynamics.FlapStallAoAOffset,TEXT("A.Aerodynamics.FlapStallAoAOffset"));
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Aerodynamics.FlapCurve_CL,O.Tables,O.Aerodynamics.FlapCurve_CL,Error,EAircraftTableUnits::Dimensionless)) Fail(TEXT("A.Aerodynamics.FlapCurve_CL: ")+Error.ToString()); }
    O.Aerodynamics.CD_Parasitic=A.Aerodynamics.CD_Parasitic;
    Finite(A.Aerodynamics.CD_Parasitic,TEXT("A.Aerodynamics.CD_Parasitic"));
    O.Aerodynamics.CD_InducedFactor=A.Aerodynamics.CD_InducedFactor;
    Finite(A.Aerodynamics.CD_InducedFactor,TEXT("A.Aerodynamics.CD_InducedFactor"));
    O.Aerodynamics.CD_WaveDragPeak=A.Aerodynamics.CD_WaveDragPeak;
    Finite(A.Aerodynamics.CD_WaveDragPeak,TEXT("A.Aerodynamics.CD_WaveDragPeak"));
    O.Aerodynamics.WaveDragMachPeak=A.Aerodynamics.WaveDragMachPeak;
    Finite(A.Aerodynamics.WaveDragMachPeak,TEXT("A.Aerodynamics.WaveDragMachPeak"));
    O.Aerodynamics.WaveDragSupersonicDecayScale=A.Aerodynamics.WaveDragSupersonicDecayScale;
    O.Aerodynamics.bDragCurveMachIncludesWaveDrag=A.Aerodynamics.bDragCurveMachIncludesWaveDrag;
    O.Aerodynamics.bStationDragTablesIncludeWaveDrag=A.Aerodynamics.bStationDragTablesIncludeWaveDrag;
    Positive(A.Aerodynamics.WaveDragMachPeak,TEXT("Wave drag peak Mach"));
    Positive(A.Aerodynamics.WaveDragWidth,TEXT("Wave drag Mach width"));
    Positive(A.Aerodynamics.WaveDragSupersonicDecayScale,TEXT("Wave drag supersonic decay scale"));
    if(A.Aerodynamics.CD_WaveDragPeak<0)Fail(TEXT("Wave drag peak coefficient must be nonnegative."));
    O.Aerodynamics.WaveDragWidth=A.Aerodynamics.WaveDragWidth;
    Finite(A.Aerodynamics.WaveDragWidth,TEXT("A.Aerodynamics.WaveDragWidth"));
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Aerodynamics.DragCurve_Mach,O.Tables,O.Aerodynamics.DragCurve_Mach,Error,EAircraftTableUnits::Dimensionless)) Fail(TEXT("A.Aerodynamics.DragCurve_Mach: ")+Error.ToString()); }
    O.Aerodynamics.AirbrakeExtensionTimeSeconds=A.Aerodynamics.AirbrakeExtensionTimeSeconds;
    O.Aerodynamics.AirbrakeRetractionTimeSeconds=A.Aerodynamics.AirbrakeRetractionTimeSeconds;
    Positive(A.Aerodynamics.AirbrakeExtensionTimeSeconds,TEXT("Airbrake extension time"));
    Positive(A.Aerodynamics.AirbrakeRetractionTimeSeconds,TEXT("Airbrake retraction time"));
    O.Aerodynamics.AirbrakeDragCoefficient=A.Aerodynamics.AirbrakeDragCoefficient;
    Finite(A.Aerodynamics.AirbrakeDragCoefficient,TEXT("A.Aerodynamics.AirbrakeDragCoefficient"));
    if(A.Aerodynamics.AirbrakeDragCoefficient<0)Fail(TEXT("Additional airbrake drag must be nonnegative."));
    O.Aerodynamics.AirbrakePitchMoment=A.Aerodynamics.AirbrakePitchMoment;
    Finite(A.Aerodynamics.AirbrakePitchMoment,TEXT("A.Aerodynamics.AirbrakePitchMoment"));
    O.Aerodynamics.GearDownDragCD=A.Aerodynamics.GearDownDragCD;
    Finite(A.Aerodynamics.GearDownDragCD,TEXT("A.Aerodynamics.GearDownDragCD"));
    O.Aerodynamics.Cmq=A.Aerodynamics.Cmq;
    Finite(A.Aerodynamics.Cmq,TEXT("A.Aerodynamics.Cmq"));
    O.Aerodynamics.Clp=A.Aerodynamics.Clp;
    Finite(A.Aerodynamics.Clp,TEXT("A.Aerodynamics.Clp"));
    O.Aerodynamics.Cnr=A.Aerodynamics.Cnr;
    Finite(A.Aerodynamics.Cnr,TEXT("A.Aerodynamics.Cnr"));
    O.Aerodynamics.TrimAoA_Degrees=A.Aerodynamics.TrimAoA_Degrees;
    Finite(A.Aerodynamics.TrimAoA_Degrees,TEXT("A.Aerodynamics.TrimAoA_Degrees"));
    O.Aerodynamics.LongitudinalStaticStability=A.Aerodynamics.LongitudinalStaticStability;
    Finite(A.Aerodynamics.LongitudinalStaticStability,TEXT("A.Aerodynamics.LongitudinalStaticStability"));
    O.Aerodynamics.DirectionalStability=A.Aerodynamics.DirectionalStability;
    Finite(A.Aerodynamics.DirectionalStability,TEXT("A.Aerodynamics.DirectionalStability"));
    O.Aerodynamics.DihedralEffect=A.Aerodynamics.DihedralEffect;
    Finite(A.Aerodynamics.DihedralEffect,TEXT("A.Aerodynamics.DihedralEffect"));
    O.Aerodynamics.SideForceDerivative=A.Aerodynamics.SideForceDerivative;
    Finite(A.Aerodynamics.SideForceDerivative,TEXT("A.Aerodynamics.SideForceDerivative"));
    O.Aerodynamics.bEnableMachEffects=A.Aerodynamics.bEnableMachEffects;
    O.Aerodynamics.bEnableSideslipForces=A.Aerodynamics.bEnableSideslipForces;
    O.Atmosphere.bEnableOceanSurface=A.Atmosphere.bEnableOceanSurface;
    O.Atmosphere.WorldSeaLevelZ_cm=A.Atmosphere.WorldSeaLevelZ_cm;
    Finite(A.Atmosphere.WorldSeaLevelZ_cm,TEXT("A.Atmosphere.WorldSeaLevelZ_cm"));
    O.Atmosphere.bApplyGravity=A.Atmosphere.bApplyGravity;
    O.Atmosphere.GravityScale=A.Atmosphere.GravityScale;
    Finite(A.Atmosphere.GravityScale,TEXT("A.Atmosphere.GravityScale"));
    O.Atmosphere.bAltitudeAffectsDensity=A.Atmosphere.bAltitudeAffectsDensity;
    O.Atmosphere.SeaLevelAirDensity=A.Atmosphere.SeaLevelAirDensity;
    Finite(A.Atmosphere.SeaLevelAirDensity,TEXT("A.Atmosphere.SeaLevelAirDensity"));
    O.Atmosphere.Model=A.Atmosphere.Model;
    O.Atmosphere.MeanWindMps=A.Atmosphere.MeanWindMps;
    if(A.Atmosphere.MeanWindMps.ContainsNaN())Fail(TEXT("A.Atmosphere.MeanWindMps must be finite."));
    O.Atmosphere.TemperatureOffsetK=A.Atmosphere.TemperatureOffsetK;
    Finite(A.Atmosphere.TemperatureOffsetK,TEXT("A.Atmosphere.TemperatureOffsetK"));
    O.Atmosphere.WindShearExponent=A.Atmosphere.WindShearExponent;
    Finite(A.Atmosphere.WindShearExponent,TEXT("A.Atmosphere.WindShearExponent"));
    O.Atmosphere.DrydenIntensityMps=A.Atmosphere.DrydenIntensityMps;
    if(A.Atmosphere.DrydenIntensityMps.ContainsNaN())Fail(TEXT("A.Atmosphere.DrydenIntensityMps must be finite."));
    O.Atmosphere.DrydenScaleM=A.Atmosphere.DrydenScaleM;
    if(A.Atmosphere.DrydenScaleM.ContainsNaN())Fail(TEXT("A.Atmosphere.DrydenScaleM must be finite."));
    O.Atmosphere.WindShearMinimumHeightM=A.Atmosphere.WindShearMinimumHeightM;
    O.Atmosphere.WindShearBoundaryHeightM=A.Atmosphere.WindShearBoundaryHeightM;
    O.Atmosphere.bUseMILF8785CLowAltitude=A.Atmosphere.bUseMILF8785CLowAltitude;
    O.Atmosphere.SurfaceWindAt20FeetMps=A.Atmosphere.SurfaceWindAt20FeetMps;
    O.Atmosphere.DrydenMinimumConvectionSpeedMps=A.Atmosphere.DrydenMinimumConvectionSpeedMps;
    O.Atmosphere.DrydenLowSpeedDecaySeconds=A.Atmosphere.DrydenLowSpeedDecaySeconds;
    O.Atmosphere.TerrainQueryDepthM=A.Atmosphere.TerrainQueryDepthM;
    O.Atmosphere.GroundSampleReuseDistanceM=A.Atmosphere.GroundSampleReuseDistanceM;
    Finite(A.Atmosphere.GroundSampleReuseDistanceM,TEXT("Ground sample reuse distance"));
    O.Atmosphere.GroundSampleMaxAgeSeconds=A.Atmosphere.GroundSampleMaxAgeSeconds;
    O.Atmosphere.Seed=A.Atmosphere.Seed;
    O.Controls.ThrustVectoringMaxAngle=A.Controls.ThrustVectoringMaxAngle;
    Finite(A.Controls.ThrustVectoringMaxAngle,TEXT("A.Controls.ThrustVectoringMaxAngle"));
    O.Controls.ThrustVectoringBlend=A.Controls.ThrustVectoringBlend;
    Finite(A.Controls.ThrustVectoringBlend,TEXT("A.Controls.ThrustVectoringBlend"));
    O.Controls.ThrustVectoringTailArm_m=A.Controls.ThrustVectoringTailArm_m;
    Finite(A.Controls.ThrustVectoringTailArm_m,TEXT("A.Controls.ThrustVectoringTailArm_m"));
    O.Controls.MaxPitchRate=A.Controls.MaxPitchRate;
    Finite(A.Controls.MaxPitchRate,TEXT("A.Controls.MaxPitchRate"));
    O.Controls.MaxRollRate=A.Controls.MaxRollRate;
    Finite(A.Controls.MaxRollRate,TEXT("A.Controls.MaxRollRate"));
    O.Controls.MaxYawRate=A.Controls.MaxYawRate;
    Finite(A.Controls.MaxYawRate,TEXT("A.Controls.MaxYawRate"));
    O.Controls.ReferenceAuthoritySpeed=A.Controls.ReferenceAuthoritySpeed;
    Finite(A.Controls.ReferenceAuthoritySpeed,TEXT("A.Controls.ReferenceAuthoritySpeed"));
    O.Controls.ControlResponseGain=A.Controls.ControlResponseGain;
    Finite(A.Controls.ControlResponseGain,TEXT("A.Controls.ControlResponseGain"));
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Controls.PitchAuthorityCurve,O.Tables,O.Controls.PitchAuthorityCurve,Error,EAircraftTableUnits::MetresPerSecond)) Fail(TEXT("A.Controls.PitchAuthorityCurve: ")+Error.ToString()); }
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Controls.RollAuthorityCurve,O.Tables,O.Controls.RollAuthorityCurve,Error,EAircraftTableUnits::MetresPerSecond)) Fail(TEXT("A.Controls.RollAuthorityCurve: ")+Error.ToString()); }
    { FText Error; if(!BakeAircraftCurve_GameThread(A.Controls.YawAuthorityCurve,O.Tables,O.Controls.YawAuthorityCurve,Error,EAircraftTableUnits::MetresPerSecond)) Fail(TEXT("A.Controls.YawAuthorityCurve: ")+Error.ToString()); }
    O.Controls.PitchInputExponent=A.Controls.PitchInputExponent;
    Finite(A.Controls.PitchInputExponent,TEXT("A.Controls.PitchInputExponent"));
    O.Controls.RollInputExponent=A.Controls.RollInputExponent;
    Finite(A.Controls.RollInputExponent,TEXT("A.Controls.RollInputExponent"));
    O.Controls.YawInputExponent=A.Controls.YawInputExponent;
    Finite(A.Controls.YawInputExponent,TEXT("A.Controls.YawInputExponent"));
    O.Controls.PitchMomentScale=A.Controls.PitchMomentScale;
    Finite(A.Controls.PitchMomentScale,TEXT("A.Controls.PitchMomentScale"));
    O.Controls.RollMomentScale=A.Controls.RollMomentScale;
    Finite(A.Controls.RollMomentScale,TEXT("A.Controls.RollMomentScale"));
    O.Controls.YawMomentScale=A.Controls.YawMomentScale;
    Finite(A.Controls.YawMomentScale,TEXT("A.Controls.YawMomentScale"));
    O.Controls.YawRollCouplingFactor=A.Controls.YawRollCouplingFactor;
    Finite(A.Controls.YawRollCouplingFactor,TEXT("A.Controls.YawRollCouplingFactor"));
    O.Controls.AutoLevelRollStrength=A.Controls.AutoLevelRollStrength;
    Finite(A.Controls.AutoLevelRollStrength,TEXT("A.Controls.AutoLevelRollStrength"));
    O.Controls.AutoLevelPitchStrength=A.Controls.AutoLevelPitchStrength;
    Finite(A.Controls.AutoLevelPitchStrength,TEXT("A.Controls.AutoLevelPitchStrength"));
    O.Controls.CoordinatedTurnAssist=A.Controls.CoordinatedTurnAssist;
    Finite(A.Controls.CoordinatedTurnAssist,TEXT("A.Controls.CoordinatedTurnAssist"));
    O.Controls.bGLoadControlReduction=A.Controls.bGLoadControlReduction;
    O.Controls.GLoadAuthorityReductionOnset=A.Controls.GLoadAuthorityReductionOnset;
    Finite(A.Controls.GLoadAuthorityReductionOnset,TEXT("A.Controls.GLoadAuthorityReductionOnset"));
    O.Controls.GLoadAuthorityMinFraction=A.Controls.GLoadAuthorityMinFraction;
    Finite(A.Controls.GLoadAuthorityMinFraction,TEXT("A.Controls.GLoadAuthorityMinFraction"));
    O.Controls.MinControllableAirspeed=A.Controls.MinControllableAirspeed;
    Finite(A.Controls.MinControllableAirspeed,TEXT("A.Controls.MinControllableAirspeed"));
    O.Controls.ControllerKp=A.Controls.ControllerKp;O.Controls.ControllerKi=A.Controls.ControllerKi;
    O.Controls.ControllerKd=A.Controls.ControllerKd;O.Controls.TrackingAntiWindupGain=A.Controls.TrackingAntiWindupGain;
    O.Controls.CStarCrossoverSpeedMps=A.Controls.CStarCrossoverSpeedMps;
    O.Controls.CStarUSpeedGainPerMps=A.Controls.CStarUSpeedGainPerMps;
    O.Controls.TrimCalibratedAirspeedMps=A.Controls.TrimCalibratedAirspeedMps;
    O.Controls.TrimNormalLoadG=A.Controls.TrimNormalLoadG;
    O.Controls.PositiveGLimit=A.Controls.PositiveGLimit;O.Controls.NegativeGLimit=A.Controls.NegativeGLimit;
    O.Controls.AlphaProtectionRadians=A.Controls.AlphaProtectionRadians;O.Controls.AlphaMaximumRadians=A.Controls.AlphaMaximumRadians;
    O.Controls.AlphaProtectionHysteresisRadians=A.Controls.AlphaProtectionHysteresisRadians;
    O.Controls.AlphaFloorThrottle=A.Controls.AlphaFloorThrottle;
    O.Controls.ThrustAsymmetryCompensationGain=A.Controls.ThrustAsymmetryCompensationGain;
    O.Controls.AutoTrimRateRadiansPerSecond=A.Controls.AutoTrimRateRadiansPerSecond;
    O.Controls.GroundContactReleaseSeconds=A.Controls.GroundContactReleaseSeconds;
    O.Controls.GroundTransitionSeconds=A.Controls.GroundTransitionSeconds;
    Finite(A.Controls.GroundContactReleaseSeconds,TEXT("Ground contact release"));
    Finite(A.Controls.GroundTransitionSeconds,TEXT("Ground transition"));
    if(A.Controls.GroundContactReleaseSeconds<0.f||A.Controls.GroundTransitionSeconds<0.001f)
        Fail(TEXT("Ground controller timing bounds are invalid."));
    O.Controls.AllocationDamping=A.Controls.AllocationDamping;O.Controls.AllocationMode=A.Controls.AllocationMode;
    O.Controls.ClDeltaRollPerRadian=A.Controls.ClDeltaRollPerRadian;O.Controls.CmDeltaPitchPerRadian=A.Controls.CmDeltaPitchPerRadian;
    O.Controls.CnDeltaYawPerRadian=A.Controls.CnDeltaYawPerRadian;O.Controls.CnDeltaRollPerRadian=A.Controls.CnDeltaRollPerRadian;
    O.Controls.ClDeltaYawPerRadian=A.Controls.ClDeltaYawPerRadian;O.Controls.CYDeltaYawPerRadian=A.Controls.CYDeltaYawPerRadian;
    Finite(A.Controls.ClDeltaRollPerRadian,TEXT("Controls.ClDeltaRollPerRadian"));
    Finite(A.Controls.CmDeltaPitchPerRadian,TEXT("Controls.CmDeltaPitchPerRadian"));
    Finite(A.Controls.CnDeltaYawPerRadian,TEXT("Controls.CnDeltaYawPerRadian"));
    Finite(A.Controls.CnDeltaRollPerRadian,TEXT("Controls.CnDeltaRollPerRadian"));
    Finite(A.Controls.ClDeltaYawPerRadian,TEXT("Controls.ClDeltaYawPerRadian"));
    Finite(A.Controls.CYDeltaYawPerRadian,TEXT("Controls.CYDeltaYawPerRadian"));
    if(A.Controls.ControllerKp.ContainsNaN()||A.Controls.ControllerKi.ContainsNaN()||A.Controls.ControllerKd.ContainsNaN()||
        A.Controls.TrackingAntiWindupGain.ContainsNaN())Fail(TEXT("Control gains must be finite."));
    Finite(A.Controls.CStarCrossoverSpeedMps,TEXT("C* crossover speed"));Finite(A.Controls.CStarUSpeedGainPerMps,TEXT("C*U speed gain"));
    Finite(A.Controls.TrimCalibratedAirspeedMps,TEXT("Trim CAS"));Finite(A.Controls.TrimNormalLoadG,TEXT("Trim normal load"));
    Finite(A.Controls.PositiveGLimit,TEXT("Positive G limit"));Finite(A.Controls.NegativeGLimit,TEXT("Negative G limit"));
    Finite(A.Controls.AlphaProtectionRadians,TEXT("Alpha protection"));Finite(A.Controls.AlphaMaximumRadians,TEXT("Alpha maximum"));
    Finite(A.Controls.AlphaProtectionHysteresisRadians,TEXT("Alpha hysteresis"));Finite(A.Controls.AllocationDamping,TEXT("Allocation damping"));
    if(A.Controls.PeriodSeconds<=0||A.Controls.CStarCrossoverSpeedMps<0||A.Controls.PositiveGLimit<=A.Controls.NegativeGLimit||
        A.Controls.AlphaMaximumRadians<=A.Controls.AlphaProtectionRadians||A.Controls.AlphaProtectionHysteresisRadians<0||
        A.Controls.AllocationDamping<0||A.Controls.AlphaFloorThrottle<0||A.Controls.AlphaFloorThrottle>1)
        Fail(TEXT("Control scheduling, envelope, or allocation bounds are invalid."));
#if WITH_DEV_AUTOMATION_TESTS
    O.Controls.Law=A.Controls.Law;
    O.Controls.NativePolicy=AircraftBuiltInPolicyFromLegacy(A.Controls.Law);
#endif
    O.Controls.PeriodSeconds=A.Controls.PeriodSeconds;
    Finite(A.Controls.PeriodSeconds,TEXT("A.Controls.PeriodSeconds"));
    O.MassBalance.MomentOfInertia_Roll=A.MassBalance.MomentOfInertia_Roll;
    Finite(A.MassBalance.MomentOfInertia_Roll,TEXT("A.MassBalance.MomentOfInertia_Roll"));
    O.MassBalance.MomentOfInertia_Pitch=A.MassBalance.MomentOfInertia_Pitch;
    Finite(A.MassBalance.MomentOfInertia_Pitch,TEXT("A.MassBalance.MomentOfInertia_Pitch"));
    O.MassBalance.MomentOfInertia_Yaw=A.MassBalance.MomentOfInertia_Yaw;
    Finite(A.MassBalance.MomentOfInertia_Yaw,TEXT("A.MassBalance.MomentOfInertia_Yaw"));
    O.MassBalance.DryMassKg=A.MassBalance.DryMassKg;
    Finite(A.MassBalance.DryMassKg,TEXT("A.MassBalance.DryMassKg"));
    O.MassBalance.DryCOMDatumM=A.MassBalance.DryCOMDatumM;
    if(A.MassBalance.DryCOMDatumM.ContainsNaN())Fail(TEXT("A.MassBalance.DryCOMDatumM must be finite."));
    O.MassBalance.InertiaOffDiagonalKgM2=A.MassBalance.InertiaOffDiagonalKgM2;
    if(A.MassBalance.InertiaOffDiagonalKgM2.ContainsNaN())Fail(TEXT("A.MassBalance.InertiaOffDiagonalKgM2 must be finite."));
    O.MassBalance.Mode=A.MassBalance.Mode;
    O.MassBalance.MaximumUpdateIntervalSeconds=A.MassBalance.MaximumUpdateIntervalSeconds;
    O.MassBalance.RelativeMassUpdateThreshold=A.MassBalance.RelativeMassUpdateThreshold;
    O.MassBalance.COMUpdateThresholdM=A.MassBalance.COMUpdateThresholdM;
    O.MassBalance.RelativeTensorUpdateThreshold=A.MassBalance.RelativeTensorUpdateThreshold;
    Finite(A.MassBalance.MaximumUpdateIntervalSeconds,TEXT("A.MassBalance.MaximumUpdateIntervalSeconds"));
    Finite(A.MassBalance.RelativeMassUpdateThreshold,TEXT("A.MassBalance.RelativeMassUpdateThreshold"));
    Finite(A.MassBalance.COMUpdateThresholdM,TEXT("A.MassBalance.COMUpdateThresholdM"));
    Finite(A.MassBalance.RelativeTensorUpdateThreshold,TEXT("A.MassBalance.RelativeTensorUpdateThreshold"));
    O.Safety.MaxStructuralG_Positive=A.Safety.MaxStructuralG_Positive;
    Finite(A.Safety.MaxStructuralG_Positive,TEXT("A.Safety.MaxStructuralG_Positive"));
    O.Safety.MaxStructuralG_Negative=A.Safety.MaxStructuralG_Negative;
    Finite(A.Safety.MaxStructuralG_Negative,TEXT("A.Safety.MaxStructuralG_Negative"));
    O.Safety.VNE_Speed=A.Safety.VNE_Speed;
    O.Safety.VNEAirspeedBasis=A.Safety.VNEAirspeedBasis;
    O.Safety.OverspeedBuffetMomentCoefficients=A.Safety.OverspeedBuffetMomentCoefficients;
    O.Safety.OverspeedBuffetFrequencyHz=A.Safety.OverspeedBuffetFrequencyHz;
    if(uint8(A.Safety.VNEAirspeedBasis)>uint8(EAircraftVNEAirspeedBasis::EAS) ||
        A.Safety.OverspeedBuffetMomentCoefficients.ContainsNaN() || !FMath::IsFinite(A.Safety.OverspeedBuffetFrequencyHz) ||
        A.Safety.OverspeedBuffetFrequencyHz<0)Fail(TEXT("Overspeed basis, coefficients and frequency must be valid/finite."));
    {FText Error;if(!BakeSafetyCurve(A.Safety.OverspeedBuffetAmplitudeCurve,O.Tables,O.Safety.OverspeedBuffetAmplitudeCurve,Error))Fail(Error.ToString());}
    if(O.Safety.OverspeedBuffetAmplitudeCurve.IsValid() && !A.Safety.OverspeedBuffetMomentCoefficients.IsZero() &&
        A.Safety.OverspeedBuffetFrequencyHz<=0)Fail(TEXT("Calibrated overspeed buffet requires a positive frequency."));
    Finite(A.Safety.VNE_Speed,TEXT("A.Safety.VNE_Speed"));

    Positive(A.Geometry.WingArea,TEXT("Wing area")); Positive(A.Geometry.Wingspan_m,TEXT("Span")); Positive(A.Geometry.MeanAerodynamicChord_m,TEXT("Reference chord"));
    Positive(A.Geometry.TaperRatio,TEXT("Taper")); Positive(A.MassBalance.DryMassKg,TEXT("Dry mass"));
    if(!IsAircraftInertiaTensorSPD_Internal(FVector(A.MassBalance.MomentOfInertia_Roll,
        A.MassBalance.MomentOfInertia_Pitch,A.MassBalance.MomentOfInertia_Yaw),A.MassBalance.InertiaOffDiagonalKgM2))
        Fail(TEXT("Dry inertia tensor must be finite, symmetric positive definite and numerically resolved (off-diagonals are Ixy,Ixz,Iyz)."));
    if(uint8(A.MassBalance.Mode)>uint8(EAircraftMassMode::Dynamic) ||
        A.MassBalance.MaximumUpdateIntervalSeconds<=0 || A.MassBalance.RelativeMassUpdateThreshold<0 ||
        A.MassBalance.COMUpdateThresholdM<0 || A.MassBalance.RelativeTensorUpdateThreshold<0)
        Fail(TEXT("Mass mode or mass-installation thresholds are invalid."));
    Positive(A.Atmosphere.SeaLevelAirDensity,TEXT("Sea-level density"));
    Positive(A.Safety.VNE_Speed,TEXT("VNE"));Positive(A.Controls.ReferenceAuthoritySpeed,TEXT("Authority speed"));
    Positive(A.Controls.PitchInputExponent,TEXT("Pitch exponent"));Positive(A.Controls.RollInputExponent,TEXT("Roll exponent"));Positive(A.Controls.YawInputExponent,TEXT("Yaw exponent"));
    Positive(A.Fidelity.FlightPeriodSeconds,TEXT("Flight publication period"));Positive(A.Fidelity.EngineSurfacePeriodSeconds,TEXT("Engine publication period"));Positive(A.Fidelity.DiagnosticPeriodSeconds,TEXT("Diagnostic publication period"));Positive(A.Fidelity.NetworkPeriodSeconds,TEXT("Network publication period"));
    O.Telemetry.FlightPeriodSeconds=A.Fidelity.FlightPeriodSeconds; O.Telemetry.EngineSurfacePeriodSeconds=A.Fidelity.EngineSurfacePeriodSeconds;O.Telemetry.DiagnosticPeriodSeconds=A.Fidelity.DiagnosticPeriodSeconds;O.Telemetry.NetworkPeriodSeconds=A.Fidelity.NetworkPeriodSeconds;
    if(!ValidAeroTableUnits(A.Aerodynamics.LiftTable) || !ValidAeroTableUnits(A.Aerodynamics.DragTable) ||
        !ValidAeroTableUnits(A.Aerodynamics.MomentTable))
        Fail(TEXT("Global aero tables require alpha in degrees/radians, Mach and output dimensionless, and optional incidence in degrees/radians."));
    {FText Error;if(!BakeAircraftTable_GameThread(A.Aerodynamics.LiftTable,O.Tables,O.Aerodynamics.LiftTable,Error))Fail(TEXT("A.Aerodynamics.LiftTable: ")+Error.ToString());}
    {FText Error;if(!BakeAircraftTable_GameThread(A.Aerodynamics.DragTable,O.Tables,O.Aerodynamics.DragTable,Error))Fail(TEXT("A.Aerodynamics.DragTable: ")+Error.ToString());}
    {FText Error;if(!BakeAircraftTable_GameThread(A.Aerodynamics.MomentTable,O.Tables,O.Aerodynamics.MomentTable,Error))Fail(TEXT("A.Aerodynamics.MomentTable: ")+Error.ToString());}
    {FText Error;if(!BakeAircraftTable_GameThread(A.Atmosphere.DrydenIntensityProfile,O.Tables,O.Atmosphere.DrydenIntensityProfile,Error))Fail(TEXT("A.Atmosphere.DrydenIntensityProfile: ")+Error.ToString());}
    {FText Error;if(!BakeAircraftTable_GameThread(A.Atmosphere.DrydenScaleProfile,O.Tables,O.Atmosphere.DrydenScaleProfile,Error))Fail(TEXT("A.Atmosphere.DrydenScaleProfile: ")+Error.ToString());}
    O.Geometry.SweepReference=A.Geometry.SweepReference;
    O.Aerodynamics.CoefficientMomentOriginDatumFRDM=AircraftPhysicsMath::PolarUEToFRD_Internal(A.Aerodynamics.CoefficientMomentOriginDatumM);
    O.Aerodynamics.bEnableDynamicStall=A.Aerodynamics.bEnableDynamicStall;
    O.Aerodynamics.bEnableWakeLag=A.Aerodynamics.bEnableWakeLag;
    O.Aerodynamics.bDragTableIncludesControlProfileDrag=A.Aerodynamics.bDragTableIncludesControlProfileDrag;
    if(A.Aerodynamics.bDragTableIncludesControlProfileDrag &&
        (A.Aerodynamics.DragTable.Values.IsEmpty() || A.Aerodynamics.DragTable.Interpolation!=EAircraftInterpolation::Trilinear))
        Fail(TEXT("Global control-profile-drag ownership requires a nonempty 3D drag table."));
    Finite(A.Aerodynamics.DynamicStallOnsetDegrees,TEXT("Station stall onset"));
    Finite(A.Aerodynamics.DynamicStallRecoveryDegrees,TEXT("Station stall recovery"));
    if(!(A.Aerodynamics.DynamicStallRecoveryDegrees>0 &&
        A.Aerodynamics.DynamicStallRecoveryDegrees<=A.Aerodynamics.DynamicStallOnsetDegrees &&
        A.Aerodynamics.DynamicStallOnsetDegrees<90.f))
        Fail(TEXT("Station stall thresholds require 0 < recovery <= onset < 90 degrees."));
    Positive(A.Aerodynamics.StationSeparationTransitionDegrees,TEXT("Station separation transition"));
    O.Aerodynamics.StationSeparationTransitionRadians=FMath::DegreesToRadians(A.Aerodynamics.StationSeparationTransitionDegrees);
    if(!(O.Aerodynamics.StationSeparationTransitionRadians>0) ||
        !(double(A.Aerodynamics.DynamicStallOnsetDegrees)+A.Aerodynamics.StationSeparationTransitionDegrees<=90.0))
        Fail(TEXT("Station separation transition must remain positive in radians, with clean onset + transition <= 90 degrees."));
    O.Aerodynamics.SeparationTimeSeconds=A.Aerodynamics.SeparationTimeSeconds;
    O.Aerodynamics.DynamicStallAngleLagFactor=A.Aerodynamics.DynamicStallAngleLagFactor;
    O.Aerodynamics.DynamicStallMinimumTimeSeconds=A.Aerodynamics.DynamicStallMinimumTimeSeconds;
    O.Aerodynamics.DynamicStallOnsetRadians=FMath::DegreesToRadians(A.Aerodynamics.DynamicStallOnsetDegrees);
    O.Aerodynamics.DynamicStallRecoveryRadians=FMath::DegreesToRadians(A.Aerodynamics.DynamicStallRecoveryDegrees);
    O.Aerodynamics.SeparatedLiftScale=A.Aerodynamics.SeparatedLiftScale;
    O.Aerodynamics.DownwashZeroRadians=A.Aerodynamics.DownwashZeroRadians;
    O.Aerodynamics.DownwashGradient=A.Aerodynamics.DownwashGradient;
    O.Aerodynamics.WakeMinimumSpeedMps=A.Aerodynamics.WakeMinimumSpeedMps;
    O.Aerodynamics.GroundEffectQueryResidualTolerance=A.Aerodynamics.GroundEffectQueryResidualTolerance;
    Finite(A.Aerodynamics.GroundEffectQueryResidualTolerance,TEXT("Ground effect query residual tolerance"));
    if(A.Aerodynamics.GroundEffectQueryResidualTolerance<0.0000001f || A.Aerodynamics.GroundEffectQueryResidualTolerance>0.01f)
        Fail(TEXT("Ground effect query residual tolerance must be between 1e-7 and 0.01."));
    O.Aerodynamics.GroundEffectQueryReachM=AircraftGroundEffectQueryReach_Internal(O.Geometry.Wingspan_m,O.Aerodynamics.GroundEffectQueryResidualTolerance);
    Finite(O.Aerodynamics.GroundEffectQueryReachM,TEXT("Derived ground effect query reach"));
    O.Aerodynamics.GroundEffectLiftSlopeIncrease=A.Aerodynamics.GroundEffectLiftSlopeIncrease;
    O.Aerodynamics.ResidualCD0=A.Aerodynamics.ResidualCD0;
    O.Aerodynamics.ResidualCYBeta=A.Aerodynamics.ResidualCYBeta;
    O.Aerodynamics.ResidualClp=A.Aerodynamics.ResidualClp;
    O.Aerodynamics.ResidualCmq=A.Aerodynamics.ResidualCmq;
    O.Aerodynamics.ResidualCnr=A.Aerodynamics.ResidualCnr;
    O.Aerodynamics.ResidualCmAlpha=A.Aerodynamics.ResidualCmAlpha;
    O.Aerodynamics.ResidualCnBeta=A.Aerodynamics.ResidualCnBeta;
    O.Aerodynamics.FlapDragModel=A.Aerodynamics.FlapDragModel;
    O.Aerodynamics.MaximumAbsoluteLiftCoefficient=A.Aerodynamics.MaximumAbsoluteLiftCoefficient;
    O.Aerodynamics.MaximumDragCoefficient=A.Aerodynamics.MaximumDragCoefficient;
    O.Aerodynamics.MaximumAbsoluteMomentCoefficient=A.Aerodynamics.MaximumAbsoluteMomentCoefficient;
    O.Atmosphere.WindReferenceHeightM=A.Atmosphere.WindReferenceHeightM;
    if(!A.Fidelity.bEnableMultiStationAero && (A.Aerodynamics.bEnableDynamicStall || A.Aerodynamics.bEnableWakeLag ||
        !A.Aerodynamics.LiftTable.Values.IsEmpty() || !A.Aerodynamics.DragTable.Values.IsEmpty() || !A.Aerodynamics.MomentTable.Values.IsEmpty()))
        Fail(TEXT("Physical aero tables, dynamic stall and wake lag require multi-station aerodynamics."));
    if(A.Aerodynamics.CoefficientMomentOriginDatumM.ContainsNaN() ||
        (!A.Fidelity.bEnableMultiStationAero && !A.Aerodynamics.CoefficientMomentOriginDatumM.IsZero()))
        Fail(TEXT("A nonzero coefficient moment origin requires physical multi-station aerodynamics."));
    Positive(A.Aerodynamics.SeparationTimeSeconds,TEXT("Separation time"));
    Positive(A.Aerodynamics.DynamicStallMinimumTimeSeconds,TEXT("Dynamic-stall minimum time"));
    Positive(A.Aerodynamics.WakeMinimumSpeedMps,TEXT("Wake minimum speed"));
    Positive(A.Aerodynamics.MaximumAbsoluteLiftCoefficient,TEXT("Maximum lift coefficient"));
    Positive(A.Aerodynamics.MaximumDragCoefficient,TEXT("Maximum drag coefficient"));
    Positive(A.Aerodynamics.MaximumAbsoluteMomentCoefficient,TEXT("Maximum moment coefficient"));
    Positive(A.Atmosphere.WindReferenceHeightM,TEXT("Wind reference height"));
    Positive(A.Atmosphere.WindShearMinimumHeightM,TEXT("Wind shear minimum height"));
    Positive(A.Atmosphere.WindShearBoundaryHeightM,TEXT("Wind shear boundary height"));
    Positive(A.Atmosphere.DrydenLowSpeedDecaySeconds,TEXT("Dryden low-speed decay time"));
    Positive(A.Atmosphere.TerrainQueryDepthM,TEXT("Terrain query depth"));
    if(A.Atmosphere.WindShearBoundaryHeightM<A.Atmosphere.WindShearMinimumHeightM ||
        A.Atmosphere.WindShearExponent<0 ||
        A.Atmosphere.TemperatureOffsetK<=-150.f || A.Atmosphere.DrydenIntensityMps.GetMin()<0 ||
        A.Atmosphere.DrydenScaleM.GetMin()<=0 || A.Atmosphere.SurfaceWindAt20FeetMps<0 ||
        A.Atmosphere.DrydenMinimumConvectionSpeedMps<0 ||
        A.Atmosphere.GroundSampleMaxAgeSeconds<0 || A.Atmosphere.GroundSampleReuseDistanceM<0)
        Fail(TEXT("Atmosphere shear, temperature, Dryden, terrain, or ground-sample settings are outside supported bounds."));
    if(A.Aerodynamics.DynamicStallRecoveryDegrees>A.Aerodynamics.DynamicStallOnsetDegrees ||
        A.Aerodynamics.DynamicStallAngleLagFactor<0 || A.Aerodynamics.SeparatedLiftScale<0 ||
        A.Aerodynamics.GroundEffectLiftSlopeIncrease<0 || A.Aerodynamics.ResidualCD0<0)
        Fail(TEXT("Physical aerodynamic lag, hysteresis, separation, ground-effect, or residual-drag settings are invalid."));
    if(A.Atmosphere.Gusts.Num()>16)Fail(TEXT("Gusts exceeds 16 entries."));
    if(A.MassBalance.Payloads.Num()>16)Fail(TEXT("Payloads exceeds 16 entries."));
    if(A.MassBalance.Transfers.Num()>32)Fail(TEXT("Transfers exceeds 32 entries."));
    uint32 Hash=GetTypeHash(A.Engines.Num());
    if(A.Geometry.Stations.Num()>12){Fail(TEXT("Stations capacity exceeded."));return false;}
    if(A.Fidelity.bEnableMultiStationAero && A.Geometry.Stations.Num()<4)
        Fail(TEXT("Multi-station aerodynamics requires at least four macroscopic stations."));
    O.Geometry.StationsCount=uint8(A.Geometry.Stations.Num());
    Hash=HashCombine(Hash,GetTypeHash(A.Geometry.Stations.Num()));
    for(int32 I=0;I<A.Geometry.Stations.Num();++I)
    {
        const auto& R=A.Geometry.Stations[I];auto& B=O.Geometry.Stations[I];
        if(R.StationId<0 || uint8(R.Role)>uint8(EAircraftAeroStationRole::Other))
            Fail(TEXT("Stations: ID and role must be valid."));
        for(int32 J=0;J<I;++J)if(A.Geometry.Stations[J].StationId==R.StationId)Fail(TEXT("Stations: IDs must be unique."));
        Hash=HashCombine(Hash,GetTypeHash(R.StationId));
        B.StationId=R.StationId;
        B.Role=R.Role; B.bEnabled=R.bEnabled;
        B.PositionDatumFRDM=AircraftPhysicsMath::PolarUEToFRD_Internal(R.PositionDatumM);
        if(R.PositionDatumM.ContainsNaN())Fail(TEXT("Stations.PositionDatumM must be finite."));
        if(R.Orientation.ContainsNaN())Fail(TEXT("Stations.Orientation must be finite."));
        B.ChordFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(R.Orientation.GetForwardVector()).GetSafeNormal();
        B.SpanFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(R.Orientation.GetRightVector()).GetSafeNormal();
        B.LiftNormalFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(R.Orientation.GetUpVector()).GetSafeNormal();
        if(B.ChordFRD.ContainsNaN() || B.SpanFRD.ContainsNaN() || B.LiftNormalFRD.ContainsNaN() ||
            !B.ChordFRD.IsNormalized() || !B.SpanFRD.IsNormalized() || !B.LiftNormalFRD.IsNormalized())
            Fail(TEXT("Station baked basis must be finite and normalized."));
        if(R.bEnabled && R.Role==EAircraftAeroStationRole::Wing && !(B.SpanFRD.Y>0))
            Fail(FString::Printf(TEXT("Wing station %d (ID %d), orientation %s: SpanFRD.Y=%g must be positive (starboard). Reauthor aerodynamic station orientation instead of copying a mirrored bone basis; axes are never silently flipped."),I,R.StationId,*R.Orientation.ToString(),B.SpanFRD.Y));
        B.AreaM2=R.AreaM2;
        Finite(R.AreaM2,TEXT("Stations.AreaM2"));
        B.ChordM=R.ChordM;
        Finite(R.ChordM,TEXT("Stations.ChordM"));
        B.AspectRatio=R.AspectRatio>0 ? R.AspectRatio : FMath::Max(1.f,A.Geometry.Wingspan_m*A.Geometry.Wingspan_m/A.Geometry.WingArea);
        B.CL0=R.CL0; B.CLAlphaPerRadian=R.CLAlphaPerRadian; B.CD0=R.CD0;
        B.InducedDragFactor=R.InducedDragFactor; B.CYBetaPerRadian=R.CYBetaPerRadian;
        B.Cm0=R.Cm0; B.CmAlphaPerRadian=R.CmAlphaPerRadian;
        B.ControlInputToIncidenceRadians=R.ControlInputToIncidenceRadians;
        B.FallbackControlProfileDragCoefficientPerRadianSquared=R.FallbackControlProfileDragCoefficientPerRadianSquared;
        Finite(R.FallbackControlProfileDragCoefficientPerRadianSquared,TEXT("Station fallback control profile drag"));
        if(R.FallbackControlProfileDragCoefficientPerRadianSquared<0)Fail(TEXT("Station fallback control profile drag must be nonnegative."));
        B.bDragTableIncludesControlProfileDrag=R.bDragTableIncludesControlProfileDrag;
        if(R.bDragTableIncludesControlProfileDrag &&
            (R.DragTable.Values.IsEmpty() || R.DragTable.Interpolation!=EAircraftInterpolation::Trilinear))
            Fail(TEXT("Station control-profile-drag ownership requires its own nonempty 3D drag table."));
        Finite(R.FlapEffectiveness,TEXT("Station flap effectiveness"));
        if(A.Fidelity.bEnableMultiStationAero)
        {
            const double Shift=double(A.Aerodynamics.FlapStallAoAOffset)*R.FlapEffectiveness;
            const double Onset=double(A.Aerodynamics.DynamicStallOnsetDegrees)-Shift;
            const double Recovery=double(A.Aerodynamics.DynamicStallRecoveryDegrees)-Shift;
            if(!(Recovery>0 && Recovery<=Onset && Onset<90 &&
                Onset+double(A.Aerodynamics.StationSeparationTransitionDegrees)<=90.0))
                Fail(FString::Printf(TEXT("Station %d full-flap stall thresholds require 0 < recovery <= onset and onset + transition <= 90 degrees."),I));
        }
        B.FlapEffectiveness=R.FlapEffectiveness; B.WakeInfluence=R.WakeInfluence;
        B.bEnableGroundEffect=R.bEnableGroundEffect;
        B.bDragTableIncludesInducedDrag=R.bDragTableIncludesInducedDrag;
        if(R.WakeSourceIndices.Num()>A.Geometry.Stations.Num())Fail(TEXT("A station has too many wake sources."));
        for(int32 Source:R.WakeSourceIndices)
        {
            if(Source<0 || Source>=A.Geometry.Stations.Num() || Source==I)
                Fail(TEXT("Station wake source index is invalid."));
            else if((B.WakeSourceMask&(uint16(1)<<Source))!=0)
                Fail(TEXT("Station wake source indices must be unique."));
            else B.WakeSourceMask|=uint16(1)<<Source;
        }
        if(!ValidAeroTableUnits(R.LiftTable) || !ValidAeroTableUnits(R.DragTable) ||
            !ValidAeroTableUnits(R.MomentTable))
            Fail(TEXT("Station aero tables require alpha in degrees/radians, Mach and output dimensionless, and optional incidence in degrees/radians."));
        {FText Error;if(!BakeAircraftTable_GameThread(R.LiftTable,O.Tables,B.LiftTable,Error))Fail(TEXT("Stations.LiftTable: ")+Error.ToString());}
        {FText Error;if(!BakeAircraftTable_GameThread(R.DragTable,O.Tables,B.DragTable,Error))Fail(TEXT("Stations.DragTable: ")+Error.ToString());}
        {FText Error;if(!BakeAircraftTable_GameThread(R.MomentTable,O.Tables,B.MomentTable,Error))Fail(TEXT("Stations.MomentTable: ")+Error.ToString());}
        const FAircraftTableHandle ResolvedDragTable=B.DragTable.Index<O.Tables.TableCount ?
            B.DragTable : O.Aerodynamics.DragTable;
        if(A.Fidelity.bEnableMultiStationAero && B.bEnabled && B.bDragTableIncludesInducedDrag &&
            ResolvedDragTable.Index>=O.Tables.TableCount)
            Fail(FString::Printf(TEXT("Station %d (ID %d): bDragTableIncludesInducedDrag requires a resolved station or global drag table."),I,B.StationId));
        Positive(R.AreaM2,TEXT("Station area"));Positive(R.ChordM,TEXT("Station chord"));
        if(!R.Orientation.IsNormalized() || R.AspectRatio<0 || R.CD0<0 || R.InducedDragFactor<0 ||
            R.FlapEffectiveness<0 || R.WakeInfluence<0 || R.ControlInputToIncidenceRadians.ContainsNaN() ||
            !FMath::IsFinite(R.CL0) || !FMath::IsFinite(R.CLAlphaPerRadian) ||
            !FMath::IsFinite(R.CYBetaPerRadian) || !FMath::IsFinite(R.Cm0) || !FMath::IsFinite(R.CmAlphaPerRadian))
            Fail(TEXT("Station orientation, coefficients, control influence, or wake settings are invalid."));
        Hash=HashCombine(Hash,GetTypeHash(uint8(R.Role)));
        Hash=HashCombine(Hash,GetTypeHash(B.WakeSourceMask));
    }
    if(A.Fidelity.bEnableMultiStationAero && A.Aerodynamics.bStationDragTablesIncludeWaveDrag)
    {
        bool bHasMachDragData=false;
        for(uint8 I=0;I<O.Geometry.StationsCount;++I)
        {
            const auto& Station=O.Geometry.Stations[I];
            const auto Handle=Station.DragTable.Index<O.Tables.TableCount?Station.DragTable:O.Aerodynamics.DragTable;
            bHasMachDragData|=Station.bEnabled && Handle.Index<O.Tables.TableCount && O.Tables.Tables[Handle.Index].Dimensions>=2;
        }
        if(!bHasMachDragData)Fail(TEXT("Station wave-drag table ownership requires active Mach-dependent drag data."));
    }
    if(A.Aerodynamics.Devices.Num()>int32(AircraftLimits::MaxAeroDevices))
    {Fail(TEXT("Aerodynamic devices exceed the 16-device capacity."));return false;}
    O.Aerodynamics.DevicesCount=uint8(A.Aerodynamics.Devices.Num());
    Hash=HashCombine(Hash,GetTypeHash(A.Aerodynamics.Devices.Num()));
    for(int32 I=0;I<A.Aerodynamics.Devices.Num();++I)
    {
        const auto& R=A.Aerodynamics.Devices[I];auto& B=O.Aerodynamics.Devices[I];
        B.DeviceId=R.DeviceId;B.bEnabled=R.bEnabled;
        if(R.DeviceId<0 || R.StationId<-1)Fail(TEXT("Aero device IDs and station references are invalid."));
        for(int32 J=0;J<I;++J)if(A.Aerodynamics.Devices[J].DeviceId==R.DeviceId)
            Fail(TEXT("Aero device IDs must be unique."));
        if(R.StationId>=0)
        {
            for(uint8 J=0;J<O.Geometry.StationsCount;++J)
                if(O.Geometry.Stations[J].StationId==R.StationId)B.StationIndex=J;
            if(B.StationIndex<0 || !A.Fidelity.bEnableMultiStationAero)
                Fail(TEXT("Station-bound aerodynamic devices require an existing station and multi-station aerodynamics."));
        }
        const bool bLiftLoss=R.LiftLossFraction>0 || !R.LiftLossTable.Values.IsEmpty();
        if(bLiftLoss && B.StationIndex<0)Fail(TEXT("Device lift loss requires an aero station binding."));
        if(bLiftLoss && B.StationIndex>=0 && O.Geometry.Stations[B.StationIndex].bDragTableIncludesInducedDrag)
            Fail(TEXT("Spoiler lift loss requires separate station profile and induced drag; a total-drag table cannot supply that decomposition."));
        if(R.PositionDatumM.ContainsNaN() || R.Orientation.ContainsNaN() || !R.Orientation.IsNormalized())
            Fail(TEXT("Aero device position and orthonormal orientation must be finite."));
        B.PositionDatumFRDM=AircraftPhysicsMath::PolarUEToFRD_Internal(R.PositionDatumM);
        B.ChordFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(R.Orientation.GetForwardVector());
        B.SpanFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(R.Orientation.GetRightVector());
        B.LiftNormalFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(R.Orientation.GetUpVector());
        B.ReferenceAreaM2=R.ReferenceAreaM2;B.ReferenceChordM=R.ReferenceChordM;
        B.ExtensionTimeSeconds=R.ExtensionTimeSeconds;B.RetractionTimeSeconds=R.RetractionTimeSeconds;
        Positive(R.ReferenceAreaM2,TEXT("Device reference area"));Positive(R.ReferenceChordM,TEXT("Device reference chord"));
        Positive(R.ExtensionTimeSeconds,TEXT("Device extension time"));Positive(R.RetractionTimeSeconds,TEXT("Device retraction time"));
        B.AirbrakeCommandGain=R.AirbrakeCommandGain;B.RollCommandGain=R.RollCommandGain;
        Finite(R.AirbrakeCommandGain,TEXT("Device airbrake command gain"));Finite(R.RollCommandGain,TEXT("Device roll command gain"));
        B.DragCoefficient=R.DragCoefficient;B.MomentCoefficient=R.MomentCoefficient;B.LiftLossFraction=R.LiftLossFraction;
        Finite(R.DragCoefficient,TEXT("Device drag coefficient"));Finite(R.MomentCoefficient,TEXT("Device intrinsic moment coefficient"));
        Finite(R.LiftLossFraction,TEXT("Device lift loss fraction"));
        if(R.AirbrakeCommandGain<0 || R.DragCoefficient<0 || R.LiftLossFraction<0 || R.LiftLossFraction>1)
            Fail(TEXT("Device drag/gain must be nonnegative and lift loss must be within [0,1]."));
        if(!ValidDeviceTable(R.DragTable,true,false) || !ValidDeviceTable(R.MomentTable,false,false) ||
            !ValidDeviceTable(R.LiftLossTable,false,true))
            Fail(TEXT("Device tables require deployment/alpha/Mach units, constant extrapolation, zero stowed samples and physical coefficient ranges."));
        FText Error;
        if(!BakeAircraftTable_GameThread(R.DragTable,O.Tables,B.DragTable,Error))Errors.Add(Error);
        if(!BakeAircraftTable_GameThread(R.MomentTable,O.Tables,B.MomentTable,Error))Errors.Add(Error);
        if(!BakeAircraftTable_GameThread(R.LiftLossTable,O.Tables,B.LiftLossTable,Error))Errors.Add(Error);
        Hash=HashCombine(Hash,GetTypeHash(R.DeviceId));Hash=HashCombine(Hash,GetTypeHash(R.StationId));
        Hash=HashCombine(Hash,GetTypeHash(R.bEnabled));
    }
    if(A.Atmosphere.Gusts.Num()>16){Fail(TEXT("Gusts capacity exceeded."));return false;}
    O.Atmosphere.GustsCount=uint8(A.Atmosphere.Gusts.Num());
    Hash=HashCombine(Hash,GetTypeHash(A.Atmosphere.Gusts.Num()));
    for(int32 I=0;I<A.Atmosphere.Gusts.Num();++I)
    {
        const auto& R=A.Atmosphere.Gusts[I];auto& B=O.Atmosphere.Gusts[I];
        B.Direction=R.Direction;
        if(R.Direction.ContainsNaN())Fail(TEXT("Gusts.Direction must be finite."));
        B.PeakMps=R.PeakMps;
        Finite(R.PeakMps,TEXT("Gusts.PeakMps"));
        B.DurationSeconds=R.DurationSeconds;
        if (!FMath::IsFinite(R.DurationSeconds) || R.DurationSeconds<=0.f)
            Fail(FString::Printf(TEXT("Atmosphere.Gusts[%d].DurationSeconds must be finite and positive; legacy length-based gusts require explicit duration reauthoring."),I));
        B.StartTimeSeconds=R.StartTimeSeconds;
        Finite(R.StartTimeSeconds,TEXT("Gusts.StartTimeSeconds"));
        if(!R.Direction.IsNormalized() || R.StartTimeSeconds<0)Fail(TEXT("Gust direction/start is invalid."));
    }
    if(A.Controls.Actuators.Num()>24){Fail(TEXT("Actuators capacity exceeded."));return false;}
    O.Controls.ActuatorsCount=uint8(A.Controls.Actuators.Num());
    if(O.Controls.ActuatorsCount==0 && (Asset.FlightConfiguration.ControlLaws.IsEmpty() && ((A.Controls.PilotTrim.Roll.EnabledLaws|A.Controls.PilotTrim.Pitch.EnabledLaws|A.Controls.PilotTrim.Rudder.EnabledLaws)&7)))
        Fail(TEXT("Physical pilot trim requires physical control actuators."));
    Hash=HashCombine(Hash,GetTypeHash(A.Controls.Actuators.Num()));
    for(int32 I=0;I<A.Controls.Actuators.Num();++I)
    {
        const auto& R=A.Controls.Actuators[I];auto& B=O.Controls.Actuators[I];
        Finite(R.TrimTabInfluence,TEXT("Trim tab influence"));B.TrimTabInfluence=R.TrimTabInfluence;
        if(R.SurfaceId<0)Fail(TEXT("Actuators: ID must be nonnegative."));
        for(int32 J=0;J<I;++J)if(A.Controls.Actuators[J].SurfaceId==R.SurfaceId)Fail(TEXT("Actuators: IDs must be unique."));
        Hash=HashCombine(Hash,GetTypeHash(R.SurfaceId));
        B.SurfaceId=R.SurfaceId;
        B.StationIndex=R.StationIndex;
        B.MinRadians=R.MinRadians;
        Finite(R.MinRadians,TEXT("Actuators.MinRadians"));
        B.MaxRadians=R.MaxRadians;
        Finite(R.MaxRadians,TEXT("Actuators.MaxRadians"));
        B.LagSeconds=R.LagSeconds;
        Finite(R.LagSeconds,TEXT("Actuators.LagSeconds"));
        B.RateUpRadiansPerSecond=R.RateUpRadiansPerSecond;
        Finite(R.RateUpRadiansPerSecond,TEXT("Actuators.RateUpRadiansPerSecond"));
        B.RateDownRadiansPerSecond=R.RateDownRadiansPerSecond;
        Finite(R.RateDownRadiansPerSecond,TEXT("Actuators.RateDownRadiansPerSecond"));
        B.HingeCh0=R.HingeCh0;
        Finite(R.HingeCh0,TEXT("Actuators.HingeCh0"));
        B.HingeChAlpha=R.HingeChAlpha;
        Finite(R.HingeChAlpha,TEXT("Actuators.HingeChAlpha"));
        B.HingeChDelta=R.HingeChDelta;
        Finite(R.HingeChDelta,TEXT("Actuators.HingeChDelta"));
        B.HingeAreaM2=R.HingeAreaM2;
        Finite(R.HingeAreaM2,TEXT("Actuators.HingeAreaM2"));
        B.HingeChordM=R.HingeChordM;
        Finite(R.HingeChordM,TEXT("Actuators.HingeChordM"));
        B.TorqueLimitNm=R.TorqueLimitNm;
        Finite(R.TorqueLimitNm,TEXT("Actuators.TorqueLimitNm"));
        B.StationIncidenceScale=R.StationIncidenceScale;Finite(R.StationIncidenceScale,TEXT("Actuators.StationIncidenceScale"));
        B.ProfileDragCoefficientPerRadianSquared=R.ProfileDragCoefficientPerRadianSquared;
        Finite(R.ProfileDragCoefficientPerRadianSquared,TEXT("Actuator control profile drag"));
        if(R.ProfileDragCoefficientPerRadianSquared<0)Fail(TEXT("Actuator control profile drag must be nonnegative."));
        B.PassiveReturnRateRadiansPerSecond=R.PassiveReturnRateRadiansPerSecond;Finite(R.PassiveReturnRateRadiansPerSecond,TEXT("Actuators.PassiveReturnRate"));
        B.PoweredTorqueFraction=R.PoweredTorqueFraction;Finite(R.PoweredTorqueFraction,TEXT("Actuators.PoweredTorqueFraction"));
        B.Allocation=R.Allocation;
        if(R.Allocation.ContainsNaN())Fail(TEXT("Actuators.Allocation must be finite."));
        if(R.MinRadians>=R.MaxRadians || R.StationIndex<0 || R.StationIndex>=A.Geometry.Stations.Num())Fail(TEXT("Actuator stops or station index are invalid."));
        Positive(R.LagSeconds,TEXT("Actuator lag"));Positive(R.RateUpRadiansPerSecond,TEXT("Actuator up rate"));Positive(R.RateDownRadiansPerSecond,TEXT("Actuator down rate"));Positive(R.TorqueLimitNm,TEXT("Actuator torque"));
        if(R.PassiveReturnRateRadiansPerSecond<0||R.PoweredTorqueFraction<0||R.PoweredTorqueFraction>1||R.Allocation.IsNearlyZero())
            Fail(TEXT("Actuator passive return, powered torque, or allocation is invalid."));
        Hash=HashCombine(Hash,GetTypeHash(R.StationIndex));
    }
    if(A.MassBalance.Tanks.Num()>16){Fail(TEXT("Tanks capacity exceeded."));return false;}
    O.MassBalance.TanksCount=uint8(A.MassBalance.Tanks.Num());
    Hash=HashCombine(Hash,GetTypeHash(A.MassBalance.Tanks.Num()));
    for(int32 I=0;I<A.MassBalance.Tanks.Num();++I)
    {
        const auto& R=A.MassBalance.Tanks[I];auto& B=O.MassBalance.Tanks[I];
        if(!ValidTankSchedule(R.CentroidVersusFill,EAircraftTableUnits::Metres) ||
            !ValidTankSchedule(R.InertiaVersusFill,EAircraftTableUnits::KilogramMetresSquared))
            Fail(TEXT("Tank fill tables require bilinear X=fill [0,1], Y=component [0,1,2], and metres or kg m2 output."));
        {FText Error;if(!BakeAircraftTable_GameThread(R.CentroidVersusFill,O.Tables,B.CentroidVersusFill,Error))Fail(Error.ToString());}
        {FText Error;if(!BakeAircraftTable_GameThread(R.InertiaVersusFill,O.Tables,B.InertiaVersusFill,Error))Fail(Error.ToString());}
        B.bAttached=R.bAttached;
        B.CapacityKg=R.CapacityKg;
        Finite(R.CapacityKg,TEXT("Tanks.CapacityKg"));
        B.InitialFuelKg=R.InitialFuelKg;
        Finite(R.InitialFuelKg,TEXT("Tanks.InitialFuelKg"));
        B.UnusableFuelKg=R.UnusableFuelKg;
        Finite(R.UnusableFuelKg,TEXT("Tanks.UnusableFuelKg"));
        B.CentroidM=R.CentroidM;
        if(R.CentroidM.ContainsNaN())Fail(TEXT("Tanks.CentroidM must be finite."));
        B.EmptyCentroidM=R.EmptyCentroidM;
        if(R.EmptyCentroidM.ContainsNaN())Fail(TEXT("Tanks.EmptyCentroidM must be finite."));
        B.LocalInertiaKgM2=R.LocalInertiaKgM2;
        if(R.LocalInertiaKgM2.ContainsNaN())Fail(TEXT("Tanks.LocalInertiaKgM2 must be finite."));
        B.EmptyLocalInertiaKgM2=R.EmptyLocalInertiaKgM2;
        if(R.EmptyLocalInertiaKgM2.ContainsNaN())Fail(TEXT("Tanks.EmptyLocalInertiaKgM2 must be finite."));
        B.Priority=R.Priority;
        B.MaxFlowKgPerSecond=R.MaxFlowKgPerSecond;
        Finite(R.MaxFlowKgPerSecond,TEXT("Tanks.MaxFlowKgPerSecond"));
        if(R.CapacityKg<0 || R.InitialFuelKg<0 || R.InitialFuelKg>R.CapacityKg || R.UnusableFuelKg<0 || R.UnusableFuelKg>R.CapacityKg || R.MaxFlowKgPerSecond<0 || R.DumpRateKgPerSecond<0 || R.LocalInertiaKgM2.GetMin()<0 || R.EmptyLocalInertiaKgM2.GetMin()<0)Fail(TEXT("Tank capacity, inventory, inertia or flow is invalid."));
        B.DumpRateKgPerSecond=R.DumpRateKgPerSecond;
        Finite(R.DumpRateKgPerSecond,TEXT("Tanks.DumpRateKgPerSecond"));
    }
    if(A.MassBalance.Payloads.Num()>16){Fail(TEXT("Payloads capacity exceeded."));return false;}
    O.MassBalance.PayloadsCount=uint8(A.MassBalance.Payloads.Num());
    Hash=HashCombine(Hash,GetTypeHash(A.MassBalance.Payloads.Num()));
    for(int32 I=0;I<A.MassBalance.Payloads.Num();++I)
    {
        const auto& R=A.MassBalance.Payloads[I];auto& B=O.MassBalance.Payloads[I];
        if(R.PayloadId<0)Fail(TEXT("Payloads: ID must be nonnegative."));
        for(int32 J=0;J<I;++J)if(A.MassBalance.Payloads[J].PayloadId==R.PayloadId)Fail(TEXT("Payloads: IDs must be unique."));
        Hash=HashCombine(Hash,GetTypeHash(R.PayloadId));
        B.PayloadId=R.PayloadId;
        B.MassKg=R.MassKg;
        Finite(R.MassKg,TEXT("Payloads.MassKg"));
        B.PositionDatumM=R.PositionDatumM;
        if(R.PositionDatumM.ContainsNaN())Fail(TEXT("Payloads.PositionDatumM must be finite."));
        B.InertiaKgM2=R.InertiaKgM2;
        if(R.InertiaKgM2.ContainsNaN())Fail(TEXT("Payloads.InertiaKgM2 must be finite."));
        B.bIncludedInDryMass=R.bIncludedInDryMass;
        if(R.MassKg<0 || R.InertiaKgM2.GetMin()<0)Fail(TEXT("Payload mass/inertia cannot be negative."));
    }
    if(A.MassBalance.Transfers.Num()>32){Fail(TEXT("Transfers capacity exceeded."));return false;}
    O.MassBalance.TransfersCount=uint8(A.MassBalance.Transfers.Num());
    Hash=HashCombine(Hash,GetTypeHash(A.MassBalance.Transfers.Num()));
    for(int32 I=0;I<A.MassBalance.Transfers.Num();++I)
    {
        const auto& R=A.MassBalance.Transfers[I];auto& B=O.MassBalance.Transfers[I];
        B.MaxFlowKgPerSecond=R.MaxFlowKgPerSecond;
        Finite(R.MaxFlowKgPerSecond,TEXT("Transfers.MaxFlowKgPerSecond"));
        B.bInitiallyEnabled=R.bInitiallyEnabled;
        B.SourceTankIndex=R.SourceTankIndex;B.DestinationTankIndex=R.DestinationTankIndex;
        if(!A.MassBalance.Tanks.IsValidIndex(B.SourceTankIndex) || !A.MassBalance.Tanks.IsValidIndex(B.DestinationTankIndex) || B.SourceTankIndex==B.DestinationTankIndex || R.MaxFlowKgPerSecond<0)
            Fail(TEXT("Fuel transfer endpoints or flow are invalid."));
        for(int32 J=0;J<I;++J)
            if(A.MassBalance.Transfers[J].SourceTankIndex==R.SourceTankIndex && A.MassBalance.Transfers[J].DestinationTankIndex==R.DestinationTankIndex)
                Fail(TEXT("Duplicate directed fuel transfer route."));
        Hash=HashCombine(Hash,GetTypeHash(B.SourceTankIndex));Hash=HashCombine(Hash,GetTypeHash(B.DestinationTankIndex));
    }
    for(int32 I=0;I<A.Engines.Num();++I)
    {
        const auto& Slot=A.Engines[I];
        if(!Slot.EngineAsset){Fail(FString::Printf(TEXT("Engine slot %d has no engine asset."),I));continue;}
        if(Slot.MountPositionM.ContainsNaN() || Slot.InletOffsetLocalM.ContainsNaN() || Slot.MountOrientation.ContainsNaN() || !Slot.MountOrientation.IsNormalized())
            Fail(FString::Printf(TEXT("Engine slot %d has invalid feed, rotor sense or mount."),I));
        Hash=HashCombine(Hash,GetTypeHash(I));Hash=HashCombine(Hash,GetTypeHash(Slot.EngineAsset->GetPathName()));

        // Installation geometry identifies index order when engines share an asset/feed.
        Hash=HashCombine(Hash,GetTypeHash(Slot.MountPositionM));
        Hash=HashCombine(Hash,GetTypeHash(Slot.MountOrientation));
        Hash=HashCombine(Hash,GetTypeHash(Slot.InletOffsetLocalM));
        if(Slot.RotorSense!=1)Fail(FString::Printf(TEXT("Engine slot %d has legacy RotorSense=%d. Assign an engine variant with per-spool/crankshaft/gearbox senses, then recreate that installation slot to discard its legacy direction. Slot direction authoring is removed."),I,Slot.RotorSense));
        auto& P=O.Engines[I];
        for(int32 TankIndex:Slot.FuelTanks)
        {
            if(!A.MassBalance.Tanks.IsValidIndex(TankIndex)) { Fail(TEXT("Engine FuelTanks references an invalid tank index.")); continue; }
            const uint16 Bit=uint16(1u<<TankIndex);
            if(P.FuelTankMask&Bit) Fail(TEXT("Engine FuelTanks contains a duplicate index."));
            P.FuelTankMask|=Bit;
        }
        P.MountPositionDatumFRDM=AircraftPhysicsMath::PolarUEToFRD_Internal(Slot.MountPositionM);
        P.InletPositionDatumFRDM=AircraftPhysicsMath::PolarUEToFRD_Internal(Slot.MountPositionM+Slot.MountOrientation.RotateVector(Slot.InletOffsetLocalM));
        P.ThrustAxisFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(Slot.MountOrientation.RotateVector(FVector::ForwardVector)).GetSafeNormal();
        P.GimbalPitchAxisFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(Slot.MountOrientation.RotateVector(FVector::RightVector)).GetSafeNormal();
        P.GimbalYawAxisFRD=-AircraftPhysicsMath::PolarUEToFRD_Internal(Slot.MountOrientation.RotateVector(FVector::UpVector)).GetSafeNormal();
        P.RotorAxisFRD=P.ThrustAxisFRD;P.StartCondition=Slot.StartCondition;
        P.MaximumVectorPitchRadians=Slot.MaximumVectorPitchRadians;P.MaximumVectorYawRadians=Slot.MaximumVectorYawRadians;
        if(!FMath::IsFinite(P.MaximumVectorPitchRadians) || !FMath::IsFinite(P.MaximumVectorYawRadians) || P.MaximumVectorPitchRadians<0 || P.MaximumVectorYawRadians<0)
            Fail(TEXT("Engine thrust-vector limits must be finite and nonnegative."));
        for(int32 StationIndex:Slot.PropwashStationIndices)
        {
            if(StationIndex<0 || StationIndex>=A.Geometry.Stations.Num() || StationIndex>=16) Fail(TEXT("Engine propwash references an invalid station index."));
            else P.PropwashStationMask|=uint16(1u<<StationIndex);
        }
        const auto& E=Slot.EngineAsset->Settings;
        const bool bPiston=E.Archetype==EAircraftEngineArchetype::PistonProp;
        const bool bJet=E.Archetype==EAircraftEngineArchetype::Turbofan || E.Archetype==EAircraftEngineArchetype::Turbojet;
        const bool bProp=!bJet;
        const uint8 SpoolCount=bPiston?0:uint8(E.SpoolCount)+1;
        if(uint8(E.Archetype)>uint8(EAircraftEngineArchetype::PistonProp) || (!bPiston && (SpoolCount<1 || SpoolCount>3)) ||
            (E.Archetype==EAircraftEngineArchetype::Turboprop && E.bFreeTurbine && SpoolCount<2))
            Fail(TEXT("Engine shaft topology is invalid; a free power turbine requires at least two shafts."));
        Hash=HashCombine(Hash,GetTypeHash(uint8(E.Archetype)));
        Hash=HashCombine(Hash,GetTypeHash(uint8(Slot.StartCondition)));
        Hash=HashCombine(Hash,GetTypeHash(SpoolCount));
        if(bJet)
        {
            Hash=HashCombine(Hash,GetTypeHash(uint8(E.Nozzle.Geometry)));
            if(E.Nozzle.Geometry!=EAircraftNozzleGeometry::Fixed)
            {
                Hash=HashCombine(Hash,GetTypeHash(E.Nozzle.Throat.MinimumPosition));Hash=HashCombine(Hash,GetTypeHash(E.Nozzle.Throat.MaximumPosition));
                if(E.Nozzle.Geometry==EAircraftNozzleGeometry::Independent){Hash=HashCombine(Hash,GetTypeHash(E.Nozzle.Exit.MinimumPosition));Hash=HashCombine(Hash,GetTypeHash(E.Nozzle.Exit.MaximumPosition));}
            }
        }
        const FAircraftEngineSpoolSettings* RotorSettings[]={&E.N1,&E.N2,&E.N3};
        for(uint8 J=0;J<SpoolCount && J<3;++J)Hash=HashCombine(Hash,GetTypeHash(RotorSettings[J]->RotorSense));
        if(bProp)
        {
            Hash=HashCombine(Hash,GetTypeHash(E.GearboxRotationSense));
            if(bPiston)Hash=HashCombine(Hash,GetTypeHash(E.CrankshaftRotorSense));
        }
        if(bProp)Hash=HashCombine(Hash,GetTypeHash(E.GearRatio));
        Hash=HashCombine(Hash,GetTypeHash(E.Archetype==EAircraftEngineArchetype::Turboprop && E.bFreeTurbine));
        int32 SharedEngineIndex=INDEX_NONE;
        for(int32 J=0;J<I;++J)if(A.Engines[J].EngineAsset==Slot.EngineAsset){SharedEngineIndex=J;break;}
        if(SharedEngineIndex!=INDEX_NONE){P.Engine=O.Engines[SharedEngineIndex].Engine;continue;}
        P.Engine.SpoolCount=SpoolCount;
        if(bProp && ((E.GearboxRotationSense!=1 && E.GearboxRotationSense!=-1) ||
            (bPiston && E.CrankshaftRotorSense!=1 && E.CrankshaftRotorSense!=-1)))Fail(TEXT("Crankshaft/gearbox rotation senses must be exactly +1 or -1."));
        P.Engine.CrankshaftRotorSense=int8(E.CrankshaftRotorSense);P.Engine.GearboxRotationSense=int8(E.GearboxRotationSense);
        if(bProp){FText Error;if(!BakeSafetyCurve(E.PropwashMixingCurve,O.Tables,P.Engine.PropwashMixingCurve,Error,true))Fail(Error.ToString());}
        if(bJet)BakeEngineNozzle_GameThread(E,P.Engine,O.Tables,Errors);
        const FAircraftEngineSpoolSettings* Shafts[]={&E.N1,&E.N2,&E.N3};
        for(uint8 Shaft=0;Shaft<SpoolCount && Shaft<3;++Shaft)
        {
            const auto& ASpool=*Shafts[Shaft];auto& BSpool=P.Engine.Spools[Shaft];
            if(ASpool.RotorSense!=1 && ASpool.RotorSense!=-1)Fail(TEXT("Active spool RotorSense must be exactly +1 or -1."));
            BSpool.RotorSense=int8(ASpool.RotorSense);
            BSpool.RatedRPM=ASpool.RatedRPM;Finite(ASpool.RatedRPM,TEXT("Spool.RatedRPM"));
            BSpool.IdlePercent=ASpool.IdlePercent;Finite(ASpool.IdlePercent,TEXT("Spool.IdlePercent"));
            BSpool.RotorInertiaKgM2=ASpool.RotorInertiaKgM2;Finite(ASpool.RotorInertiaKgM2,TEXT("Spool.RotorInertiaKgM2"));
            BSpool.AccelerationSeconds=ASpool.AccelerationSeconds;Finite(ASpool.AccelerationSeconds,TEXT("Spool.AccelerationSeconds"));
            BSpool.DecelerationSeconds=ASpool.DecelerationSeconds;Finite(ASpool.DecelerationSeconds,TEXT("Spool.DecelerationSeconds"));
            BSpool.CoastdownSeconds=ASpool.CoastdownSeconds;Finite(ASpool.CoastdownSeconds,TEXT("Spool.CoastdownSeconds"));
            BSpool.WindmillPercentPerMps=ASpool.WindmillPercentPerMps;Finite(ASpool.WindmillPercentPerMps,TEXT("Spool.WindmillPercentPerMps"));
            BSpool.MaximumWindmillPercent=ASpool.MaximumWindmillPercent;Finite(ASpool.MaximumWindmillPercent,TEXT("Spool.MaximumWindmillPercent"));
            BSpool.StarterTorqueNm=ASpool.StarterTorqueNm;Finite(ASpool.StarterTorqueNm,TEXT("Spool.StarterTorqueNm"));
            BSpool.StarterDisengagePercent=ASpool.StarterDisengagePercent;Finite(ASpool.StarterDisengagePercent,TEXT("Spool.StarterDisengagePercent"));
            if(ASpool.RatedRPM<=0 || ASpool.RotorInertiaKgM2<=0 || ASpool.IdlePercent<=0 || ASpool.IdlePercent>=100 ||
                ASpool.AccelerationSeconds<=0 || ASpool.DecelerationSeconds<=0 || ASpool.CoastdownSeconds<=0 || ASpool.WindmillPercentPerMps<0 ||
                ASpool.MaximumWindmillPercent<0 || ASpool.MaximumWindmillPercent>100 || ASpool.StarterTorqueNm<0 ||
                ASpool.StarterDisengagePercent<0 || ASpool.StarterDisengagePercent>100)
                Fail(TEXT("Active engine spool settings are invalid."));
            if(Shaft+1==SpoolCount && (ASpool.StarterDisengagePercent<=E.LightoffCorePercent ||
                E.LightoffCorePercent>ASpool.IdlePercent))
                Fail(TEXT("Core ignition speed must not exceed idle and starter disengagement must exceed light-off."));
            if(!ValidEngineTableUnits(ASpool.TorqueMap,EAircraftTableUnits::Dimensionless,EAircraftTableUnits::Dimensionless,
                EAircraftTableUnits::Dimensionless,EAircraftTableUnits::Dimensionless))
                Fail(TEXT("Spool torque map must use dimensionless percent/power/recovery coordinates and gain."));
            FText Error;
            if(!BakeAircraftTable_GameThread(ASpool.TorqueMap,O.Tables,BSpool.TorqueMap,Error))Fail(TEXT("Spool torque map: ")+Error.ToString());
            if(!BakeAircraftCurve_GameThread(ASpool.TorqueCurve,O.Tables,BSpool.TorqueCurve,Error))Fail(TEXT("Spool torque curve: ")+Error.ToString());
            if(const FRichCurve* Curve=ASpool.TorqueCurve.GetRichCurveConst())
                for(const auto& Key:Curve->Keys)if(Key.Value<0)Fail(TEXT("Spool torque gains cannot be negative."));
            for(float Gain:ASpool.TorqueMap.Values)if(Gain<0)Fail(TEXT("Spool torque gains cannot be negative."));
        }
        P.Engine.LightoffCorePercent=E.LightoffCorePercent;
        if(!bPiston)Finite(E.LightoffCorePercent,TEXT("Engine.LightoffCorePercent"));
        P.Engine.AfterburnerCoreThresholdPercent=E.AfterburnerCoreThresholdPercent;
        Finite(E.AfterburnerCoreThresholdPercent,TEXT("Engine.AfterburnerCoreThresholdPercent"));
        P.Engine.AfterburnerMinimumThrottleFraction=E.AfterburnerMinimumThrottleFraction;
        Finite(E.AfterburnerMinimumThrottleFraction,TEXT("Engine.AfterburnerMinimumThrottleFraction"));
        P.Engine.SeizureBrakingTorqueNm=E.SeizureBrakingTorqueNm;
        Finite(E.SeizureBrakingTorqueNm,TEXT("Engine.SeizureBrakingTorqueNm"));
        P.Engine.bReverseRequiresGroundContact=E.bReverseRequiresGroundContact;
        P.Engine.MaximumReversePowerFraction=E.MaximumReversePowerFraction;
        Finite(E.MaximumReversePowerFraction,TEXT("Engine.MaximumReversePowerFraction"));
        P.Engine.JetReverseEffectiveness=E.JetReverseEffectiveness;
        Finite(E.JetReverseEffectiveness,TEXT("Engine.JetReverseEffectiveness"));
        P.Engine.ReverserDeploySeconds=E.ReverserDeploySeconds;
        Finite(E.ReverserDeploySeconds,TEXT("Engine.ReverserDeploySeconds"));
        P.Engine.ReverserStowSeconds=E.ReverserStowSeconds;
        Finite(E.ReverserStowSeconds,TEXT("Engine.ReverserStowSeconds"));
        P.Engine.ReverseIdleMarginPercent=E.ReverseIdleMarginPercent;
        Finite(E.ReverseIdleMarginPercent,TEXT("Engine.ReverseIdleMarginPercent"));
        P.Engine.ArcadeReverseIdlePowerMargin=E.ArcadeReverseIdlePowerMargin;
        Finite(E.ArcadeReverseIdlePowerMargin,TEXT("Engine.ArcadeReverseIdlePowerMargin"));
        P.Engine.IdleOilPressurePsi=E.IdleOilPressurePsi;
        Finite(E.IdleOilPressurePsi,TEXT("Engine.IdleOilPressurePsi"));
        P.Engine.RatedOilPressurePsi=E.RatedOilPressurePsi;
        Finite(E.RatedOilPressurePsi,TEXT("Engine.RatedOilPressurePsi"));
        P.Engine.OilReliefPressurePsi=E.OilReliefPressurePsi;
        Finite(E.OilReliefPressurePsi,TEXT("Engine.OilReliefPressurePsi"));
        P.Engine.AccessoryDriveRatio=E.AccessoryDriveRatio;
        Finite(E.AccessoryDriveRatio,TEXT("Engine.AccessoryDriveRatio"));
        P.Engine.OilPressureResponseSeconds=E.OilPressureResponseSeconds;
        Finite(E.OilPressureResponseSeconds,TEXT("Engine.OilPressureResponseSeconds"));
        P.Engine.StartupEGTPeakCelsius=E.StartupEGTPeakCelsius;
        Finite(E.StartupEGTPeakCelsius,TEXT("Engine.StartupEGTPeakCelsius"));
        P.Engine.StartupTITPeakCelsius=E.StartupTITPeakCelsius;
        if(!bPiston)Finite(E.StartupTITPeakCelsius,TEXT("Engine.StartupTITPeakCelsius"));
        P.Engine.StartupThermalDecaySeconds=E.StartupThermalDecaySeconds;
        Finite(E.StartupThermalDecaySeconds,TEXT("Engine.StartupThermalDecaySeconds"));
        P.Engine.CrankshaftInertiaKgM2=E.CrankshaftInertiaKgM2;
        if(bPiston)Finite(E.CrankshaftInertiaKgM2,TEXT("Engine.CrankshaftInertiaKgM2"));
        P.Engine.IdleCrankshaftRPM=E.IdleCrankshaftRPM;
        if(bPiston)Finite(E.IdleCrankshaftRPM,TEXT("Engine.IdleCrankshaftRPM"));
        P.Engine.CrankingLightoffRPM=E.CrankingLightoffRPM;
        if(bPiston)Finite(E.CrankingLightoffRPM,TEXT("Engine.CrankingLightoffRPM"));
        P.Engine.CrankshaftStarterTorqueNm=E.CrankshaftStarterTorqueNm;
        if(bPiston)Finite(E.CrankshaftStarterTorqueNm,TEXT("Engine.CrankshaftStarterTorqueNm"));
        P.Engine.ClosedThrottleMAPFraction=E.ClosedThrottleMAPFraction;
        if(bPiston)Finite(E.ClosedThrottleMAPFraction,TEXT("Engine.ClosedThrottleMAPFraction"));
        P.Engine.ShaftFrictionNmPerRadPerSecond=E.ShaftFrictionNmPerRadPerSecond;
        Finite(E.ShaftFrictionNmPerRadPerSecond,TEXT("Engine.ShaftFrictionNmPerRadPerSecond"));
        P.Engine.MaximumShaftTorqueNm=E.MaximumShaftTorqueNm;
        Finite(E.MaximumShaftTorqueNm,TEXT("Engine.MaximumShaftTorqueNm"));
        P.Engine.IdleShaftPowerFraction=E.IdleShaftPowerFraction;
        Finite(E.IdleShaftPowerFraction,TEXT("Engine.IdleShaftPowerFraction"));
        P.Engine.ZeroThrustPitchRadians=E.ZeroThrustPitchRadians;
        Finite(E.ZeroThrustPitchRadians,TEXT("Engine.ZeroThrustPitchRadians"));
        P.Engine.StaticReversePropellerCT=E.StaticReversePropellerCT;
        Finite(E.StaticReversePropellerCT,TEXT("Engine.StaticReversePropellerCT"));
        P.Engine.StaticReversePropellerCQ=E.StaticReversePropellerCQ;
        Finite(E.StaticReversePropellerCQ,TEXT("Engine.StaticReversePropellerCQ"));
        P.Engine.HighPitchPropellerCT=E.HighPitchPropellerCT;if(bProp)Finite(E.HighPitchPropellerCT,TEXT("Engine.HighPitchPropellerCT"));
        P.Engine.HighPitchPropellerCQ=E.HighPitchPropellerCQ;if(bProp)Finite(E.HighPitchPropellerCQ,TEXT("Engine.HighPitchPropellerCQ"));
        P.Engine.FeatheredPropellerCT=E.FeatheredPropellerCT;if(bProp)Finite(E.FeatheredPropellerCT,TEXT("Engine.FeatheredPropellerCT"));
        P.Engine.FeatheredPropellerCQ=E.FeatheredPropellerCQ;if(bProp)Finite(E.FeatheredPropellerCQ,TEXT("Engine.FeatheredPropellerCQ"));
        P.Engine.PropellerReferenceRadiusFraction=E.PropellerReferenceRadiusFraction;
        Finite(E.PropellerReferenceRadiusFraction,TEXT("Engine.PropellerReferenceRadiusFraction"));
        P.Engine.GovernorIntegralLimitRPMSeconds=E.GovernorIntegralLimitRPMSeconds;
        Finite(E.GovernorIntegralLimitRPMSeconds,TEXT("Engine.GovernorIntegralLimitRPMSeconds"));
        P.Engine.FeatheredWindmillDragFraction=E.FeatheredWindmillDragFraction;
        Finite(E.FeatheredWindmillDragFraction,TEXT("Engine.FeatheredWindmillDragFraction"));
        P.Engine.InletPressureRecovery=E.InletPressureRecovery;
        Finite(E.InletPressureRecovery,TEXT("Engine.InletPressureRecovery"));
        P.Engine.GearRatio=E.GearRatio;
        Finite(E.GearRatio,TEXT("Engine.GearRatio"));
        P.Engine.bReverseAvailable=E.bReverseAvailable;
        P.Engine.PropellerMinPitchRadians=E.PropellerMinPitchRadians;
        Finite(E.PropellerMinPitchRadians,TEXT("Engine.PropellerMinPitchRadians"));
        P.Engine.PropellerMaxPitchRadians=E.PropellerMaxPitchRadians;
        Finite(E.PropellerMaxPitchRadians,TEXT("Engine.PropellerMaxPitchRadians"));
        P.Engine.ThermalTimeSeconds=E.ThermalTimeSeconds;
        Finite(E.ThermalTimeSeconds,TEXT("Engine.ThermalTimeSeconds"));
        P.Engine.ThrustDefinition=E.ThrustDefinition;
        P.Engine.CoreAirMassFlowKgPerSecond=E.CoreAirMassFlowKgPerSecond;
        Finite(E.CoreAirMassFlowKgPerSecond,TEXT("Engine.CoreAirMassFlowKgPerSecond"));
        P.Engine.ExhaustVelocityMps=E.ExhaustVelocityMps;
        Finite(E.ExhaustVelocityMps,TEXT("Engine.ExhaustVelocityMps"));
        P.Engine.PressureThrustN=E.PressureThrustN;
        Finite(E.PressureThrustN,TEXT("Engine.PressureThrustN"));
        P.Engine.MaxThrust=E.MaxThrust;
        Finite(E.MaxThrust,TEXT("Engine.MaxThrust"));
        P.Engine.ThrottleSpoolRate=E.ThrottleSpoolRate;
        Finite(E.ThrottleSpoolRate,TEXT("Engine.ThrottleSpoolRate"));
        P.Engine.bHasAfterburner=E.bHasAfterburner;
        P.Engine.AfterburnerMultiplier=E.AfterburnerMultiplier;
        Finite(E.AfterburnerMultiplier,TEXT("Engine.AfterburnerMultiplier"));
        P.Engine.Archetype=E.Archetype;
        P.Engine.AfterburnerPrimeSeconds=E.AfterburnerPrimeSeconds;
        Finite(E.AfterburnerPrimeSeconds,TEXT("Engine.AfterburnerPrimeSeconds"));
        P.Engine.AfterburnerLightSeconds=E.AfterburnerLightSeconds;
        Finite(E.AfterburnerLightSeconds,TEXT("Engine.AfterburnerLightSeconds"));
        P.Engine.AfterburnerFuelFlowKgPerSecond=E.AfterburnerFuelFlowKgPerSecond;
        Finite(E.AfterburnerFuelFlowKgPerSecond,TEXT("Engine.AfterburnerFuelFlowKgPerSecond"));
        P.Engine.PropellerDiameterM=E.PropellerDiameterM;
        Finite(E.PropellerDiameterM,TEXT("Engine.PropellerDiameterM"));
        P.Engine.bFreeTurbine=E.bFreeTurbine;
        P.Engine.bConstantSpeedPropeller=E.bConstantSpeedPropeller;
        P.Engine.IdleFuelFlowKgPerSecond=E.IdleFuelFlowKgPerSecond;
        Finite(E.IdleFuelFlowKgPerSecond,TEXT("Engine.IdleFuelFlowKgPerSecond"));
        P.Engine.TSFCKgPerNewtonSecond=E.TSFCKgPerNewtonSecond;
        Finite(E.TSFCKgPerNewtonSecond,TEXT("Engine.TSFCKgPerNewtonSecond"));
        P.Engine.BSFCKgPerJoule=E.BSFCKgPerJoule;
        Finite(E.BSFCKgPerJoule,TEXT("Engine.BSFCKgPerJoule"));
        P.Engine.IdleEGTCelsius=E.IdleEGTCelsius;
        Finite(E.IdleEGTCelsius,TEXT("Engine.IdleEGTCelsius"));
        P.Engine.MaxEGTCelsius=E.MaxEGTCelsius;
        Finite(E.MaxEGTCelsius,TEXT("Engine.MaxEGTCelsius"));
        P.Engine.IdleTITCelsius=E.IdleTITCelsius;
        if(!bPiston)Finite(E.IdleTITCelsius,TEXT("Engine.IdleTITCelsius"));
        P.Engine.MaxTITCelsius=E.MaxTITCelsius;
        if(!bPiston)Finite(E.MaxTITCelsius,TEXT("Engine.MaxTITCelsius"));
        P.Engine.MaximumShaftPowerW=E.MaximumShaftPowerW;
        Finite(E.MaximumShaftPowerW,TEXT("Engine.MaximumShaftPowerW"));
        P.Engine.MaximumManifoldPressurePa=E.MaximumManifoldPressurePa;
        if(bPiston)Finite(E.MaximumManifoldPressurePa,TEXT("Engine.MaximumManifoldPressurePa"));
        P.Engine.CompressorPressureRatio=E.CompressorPressureRatio;
        if(bPiston)
        {
            Finite(E.CompressorPressureRatio,TEXT("Engine.CompressorPressureRatio"));
            if(E.CompressorPressureRatio<1.f)Fail(TEXT("Compressor pressure ratio must be at least one."));
            const auto& Map=E.CompressorPressureRatioMap;
            if(!ValidEngineTableUnits(Map,EAircraftTableUnits::Dimensionless,EAircraftTableUnits::Pascals,
                EAircraftTableUnits::Dimensionless,EAircraftTableUnits::Dimensionless) ||
                (!Map.Values.IsEmpty() && (Map.Interpolation==EAircraftInterpolation::Trilinear ||
                    Map.Extrapolation!=EAircraftExtrapolation::Constant)))
                Fail(TEXT("Compressor map requires speed percent/ambient Pa axes and constant extrapolation."));
            for(float Value:Map.Values)if(Value<1.f)Fail(TEXT("Compressor map pressure ratios must be at least one."));
            for(float Speed:Map.X)if(Speed<0.f)Fail(TEXT("Compressor map speed percent cannot be negative."));
            for(float Pressure:Map.Y)if(Pressure<=0.f)Fail(TEXT("Compressor map ambient pressure must be positive."));
            FText Error;
            if(!BakeAircraftTable_GameThread(Map,O.Tables,P.Engine.CompressorPressureRatioMap,Error))
                Fail(TEXT("Engine.CompressorPressureRatioMap: ")+Error.ToString());
        }
        P.Engine.ManifoldPressureTimeSeconds=E.ManifoldPressureTimeSeconds;
        if(bPiston)Finite(E.ManifoldPressureTimeSeconds,TEXT("Engine.ManifoldPressureTimeSeconds"));
        P.Engine.PropellerControl=E.PropellerControl;
        P.Engine.PropellerInertiaKgM2=E.PropellerInertiaKgM2;
        Finite(E.PropellerInertiaKgM2,TEXT("Engine.PropellerInertiaKgM2"));
        P.Engine.RatedPropellerRPM=E.RatedPropellerRPM;
        Finite(E.RatedPropellerRPM,TEXT("Engine.RatedPropellerRPM"));
        P.Engine.GovernorGain=E.GovernorGain;
        Finite(E.GovernorGain,TEXT("Engine.GovernorGain"));
        P.Engine.GovernorIntegralGain=E.GovernorIntegralGain;
        Finite(E.GovernorIntegralGain,TEXT("Engine.GovernorIntegralGain"));
        P.Engine.PropellerPitchSlewRadiansPerSecond=E.PropellerPitchSlewRadiansPerSecond;
        Finite(E.PropellerPitchSlewRadiansPerSecond,TEXT("Engine.PropellerPitchSlewRadiansPerSecond"));
        P.Engine.FeatherPitchRadians=E.FeatherPitchRadians;
        Finite(E.FeatherPitchRadians,TEXT("Engine.FeatherPitchRadians"));
        P.Engine.ReversePitchRadians=E.ReversePitchRadians;
        Finite(E.ReversePitchRadians,TEXT("Engine.ReversePitchRadians"));
        P.Engine.StaticPropellerCT=E.StaticPropellerCT;
        Finite(E.StaticPropellerCT,TEXT("Engine.StaticPropellerCT"));
        P.Engine.StaticPropellerCQ=E.StaticPropellerCQ;
        Finite(E.StaticPropellerCQ,TEXT("Engine.StaticPropellerCQ"));
        P.Engine.WindmillDragAreaM2=E.WindmillDragAreaM2;
        Finite(E.WindmillDragAreaM2,TEXT("Engine.WindmillDragAreaM2"));
        P.Engine.WindmillDragCoefficient=E.WindmillDragCoefficient;
        Finite(E.WindmillDragCoefficient,TEXT("Engine.WindmillDragCoefficient"));
        P.Engine.StoppedRotorDragCoefficient=E.StoppedRotorDragCoefficient;
        Finite(E.StoppedRotorDragCoefficient,TEXT("Engine.StoppedRotorDragCoefficient"));
        P.Engine.ExposedMountDragAreaM2=E.ExposedMountDragAreaM2;
        Finite(E.ExposedMountDragAreaM2,TEXT("Engine.ExposedMountDragAreaM2"));
        const auto Dimensionless=EAircraftTableUnits::Dimensionless;
        if(!ValidEngineTableUnits(E.NetThrustMap,Dimensionless,Dimensionless,EAircraftTableUnits::Metres,EAircraftTableUnits::Newtons) ||
            !ValidEngineTableUnits(E.PropellerCTMap,Dimensionless,EAircraftTableUnits::Radians,EAircraftTableUnits::RPM,Dimensionless,true) ||
            !ValidEngineTableUnits(E.PropellerCQMap,Dimensionless,EAircraftTableUnits::Radians,EAircraftTableUnits::RPM,Dimensionless,true) ||
            !ValidEngineTableUnits(E.PistonTorqueMap,Dimensionless,EAircraftTableUnits::Pascals,Dimensionless,Dimensionless))
            Fail(TEXT("Engine table coordinate/output units do not match their lookup contract."));
        if(bJet){FText Error;if(!BakeAircraftTable_GameThread(E.NetThrustMap,O.Tables,P.Engine.NetThrustMap,Error))Fail(TEXT("Engine.NetThrustMap: ")+Error.ToString());}
        if(bProp){FText Error;if(!BakeAircraftTable_GameThread(E.PropellerCTMap,O.Tables,P.Engine.PropellerCTMap,Error))Fail(TEXT("Engine.PropellerCTMap: ")+Error.ToString());}
        if(bProp){FText Error;if(!BakeAircraftTable_GameThread(E.PropellerCQMap,O.Tables,P.Engine.PropellerCQMap,Error))Fail(TEXT("Engine.PropellerCQMap: ")+Error.ToString());}
        if(bPiston){FText Error;if(!BakeAircraftTable_GameThread(E.PistonTorqueMap,O.Tables,P.Engine.PistonTorqueMap,Error))Fail(TEXT("Engine.PistonTorqueMap: ")+Error.ToString());}
        if(true){FText Error;if(!BakeAircraftCurve_GameThread(E.OilPressureCurve,O.Tables,P.Engine.OilPressureCurve,Error))Fail(TEXT("Engine.OilPressureCurve: ")+Error.ToString());}
        if(bJet){FText Error;if(!BakeAircraftCurve_GameThread(E.ThrustVsMachCurve,O.Tables,P.Engine.ThrustVsMachCurve,Error))Fail(TEXT("Engine.ThrustVsMachCurve: ")+Error.ToString());}
        if(const FRichCurve* Curve=E.OilPressureCurve.GetRichCurveConst())
            for(const auto& Key:Curve->Keys)if(Key.Time<0 || Key.Value<0)Fail(TEXT("Oil calibration RPM/pressure fractions must be nonnegative."));
        if(E.ThrottleSpoolRate<=0 || E.MaxThrust<0 || E.AfterburnerMultiplier<1 || E.ThermalTimeSeconds<0 ||
            E.GearRatio<=0 || E.InletPressureRecovery<0 || E.InletPressureRecovery>1 || E.SeizureBrakingTorqueNm<0 ||
            E.MaximumReversePowerFraction<0 || E.MaximumReversePowerFraction>1 || E.JetReverseEffectiveness<0 || E.JetReverseEffectiveness>1 ||
            E.ReverserDeploySeconds<0 || E.ReverserStowSeconds<0 || E.ReverseIdleMarginPercent<0 || E.ReverseIdleMarginPercent>100 ||
            E.ArcadeReverseIdlePowerMargin<0 || E.ArcadeReverseIdlePowerMargin>1 || E.StartupThermalDecaySeconds<0 ||
            E.IdleOilPressurePsi<0 || E.RatedOilPressurePsi<E.IdleOilPressurePsi || E.OilReliefPressurePsi<E.IdleOilPressurePsi ||
            E.AccessoryDriveRatio<=0 || E.OilPressureResponseSeconds<0 || E.IdleFuelFlowKgPerSecond<0 ||
            E.MaxEGTCelsius<E.IdleEGTCelsius || (!bPiston && E.MaxTITCelsius<E.IdleTITCelsius) ||
            E.WindmillDragAreaM2<0 || E.WindmillDragCoefficient<0 || E.StoppedRotorDragCoefficient<0 || E.ExposedMountDragAreaM2<0)
            Fail(TEXT("Engine power, reverse, oil, fuel, thermal or damage authoring is invalid."));
        if(bJet && (uint8(E.ThrustDefinition)>uint8(EAircraftThrustDefinition::GrossMomentum) || E.CoreAirMassFlowKgPerSecond<0 ||
            E.ExhaustVelocityMps<0 || E.PressureThrustN<0 || E.TSFCKgPerNewtonSecond<0 || E.AfterburnerCoreThresholdPercent<0 ||
            E.AfterburnerCoreThresholdPercent>100 || E.AfterburnerMinimumThrottleFraction<0 || E.AfterburnerMinimumThrottleFraction>1 ||
            E.AfterburnerPrimeSeconds<0 || E.AfterburnerLightSeconds<0 ||
            E.AfterburnerFuelFlowKgPerSecond<0))
            Fail(TEXT("Jet thrust or afterburner configuration is invalid."));
        if(!bPiston && (E.LightoffCorePercent<0 || E.LightoffCorePercent>100))Fail(TEXT("Core light-off speed is invalid."));
        if(bProp && (uint8(E.PropellerControl)>uint8(EAircraftPropellerControl::ConstantSpeed) || E.MaximumShaftPowerW<0 ||
            E.MaximumShaftTorqueNm<=0 || E.IdleShaftPowerFraction<0 || E.IdleShaftPowerFraction>1 || E.BSFCKgPerJoule<0 ||
            E.PropellerDiameterM<=0 || E.PropellerInertiaKgM2<=0 || E.RatedPropellerRPM<=0 || E.ShaftFrictionNmPerRadPerSecond<0 ||
            E.PropellerMinPitchRadians>E.PropellerMaxPitchRadians || E.ZeroThrustPitchRadians>=E.PropellerMinPitchRadians ||
            (E.bReverseAvailable && E.ReversePitchRadians>=E.ZeroThrustPitchRadians) || E.FeatherPitchRadians<E.PropellerMaxPitchRadians ||
            E.PropellerPitchSlewRadiansPerSecond<0 || E.StaticPropellerCT<0 || E.StaticPropellerCQ<0 || E.StaticReversePropellerCT>0 ||
            E.StaticReversePropellerCQ<0 || E.HighPitchPropellerCT<0 || E.HighPitchPropellerCQ<0 || E.FeatheredPropellerCT<0 || E.FeatheredPropellerCQ<0 || E.PropellerReferenceRadiusFraction<=0 || E.PropellerReferenceRadiusFraction>1 ||
            E.GovernorGain<0 || E.GovernorIntegralGain<0 || E.GovernorIntegralLimitRPMSeconds<0 ||
            E.FeatheredWindmillDragFraction<0 || E.FeatheredWindmillDragFraction>1))
            Fail(TEXT("Propeller drivetrain, coefficients, pitch stops or governor are invalid."));
        if(bPiston && (E.CrankshaftInertiaKgM2<=0 || E.IdleCrankshaftRPM<=0 || E.IdleCrankshaftRPM>=E.RatedPropellerRPM*E.GearRatio ||
            E.CrankingLightoffRPM<0 || E.CrankingLightoffRPM>=E.IdleCrankshaftRPM || E.CrankshaftStarterTorqueNm<0 ||
            E.ClosedThrottleMAPFraction<0 || E.ClosedThrottleMAPFraction>1 || E.MaximumManifoldPressurePa<=0 || E.ManifoldPressureTimeSeconds<=0))
            Fail(TEXT("Piston crankshaft or manifold configuration is invalid."));
    }
    uint32 FuelLayout=GetTypeHash(O.MassBalance.TanksCount);
    for(uint8 I=0;I<O.MassBalance.TanksCount;++I)
    {
        FuelLayout=HashCombine(FuelLayout,GetTypeHash(O.MassBalance.Tanks[I].CentroidM));
        FuelLayout=HashCombine(FuelLayout,GetTypeHash(O.MassBalance.Tanks[I].EmptyCentroidM));
    }
    FuelLayout=HashCombine(FuelLayout,GetTypeHash(O.MassBalance.TransfersCount));
    for(uint8 I=0;I<O.MassBalance.TransfersCount;++I)
    {
        FuelLayout=HashCombine(FuelLayout,GetTypeHash(O.MassBalance.Transfers[I].SourceTankIndex));
        FuelLayout=HashCombine(FuelLayout,GetTypeHash(O.MassBalance.Transfers[I].DestinationTankIndex));
    }
    O.MassBalance.FuelLayoutHash=FuelLayout;
    Hash=HashCombine(Hash,FuelLayout);
    O.EngineCount=uint8(A.Engines.Num());O.TopologyHash=Hash;
    if(A.Damage.bSupportSurfacesDamage && !A.Fidelity.bEnableMultiStationAero &&
        A.Damage.Targets.ContainsByPredicate([](const FAircraftDamageTargetConfig& Target)
            { return Target.TargetType==EAircraftDamageTargetType::AeroStation; }))
        Fail(TEXT("Aerodynamic station damage requires physical multi-station aerodynamics; lumped asymmetric loss is unsupported."));
    if(Asset.FlightConfiguration.ControlLaws.IsEmpty() && A.Damage.bSupportSurfacesDamage && A.Controls.Law==EAircraftControlLaw::SimpleRateDemand &&
        A.Damage.Targets.ContainsByPredicate([](const FAircraftDamageTargetConfig& Target)
            { return Target.TargetType==EAircraftDamageTargetType::ControlSurface; }))
        Fail(TEXT("Control-surface damage is incompatible with SimpleRateDemand because direct torque would mask lost authority."));
    BakeDamageConfiguration_GameThread(A,O,Errors);
    FString PartitionError;
    if(Errors.IsEmpty() && !BuildDryCorePartition_Internal(O.MassBalance,O.Damage,PartitionError)) Fail(PartitionError);
    if(!Errors.IsEmpty())return false;
    FinalizeAircraftAtmosphereConfig_GameThread(O.Atmosphere);
    if (!FMath::IsFinite(O.Atmosphere.WindShearBoundaryScale) ||
        !FMath::IsFinite(O.Atmosphere.SimpleSoundSpeedMps) || O.Atmosphere.SimpleSoundSpeedMps<=0.0)
    {
        Fail(TEXT("Derived atmosphere shear or thermodynamic values are outside finite supported bounds."));
        return false;
    }
    OutConfig=O;
    return true;
}

bool BuildAircraftControlLawBank_GameThread(const UFixedWingFlightConfig& Asset,
    FAircraftPhysicsConfig& CandidateAircraft,FAircraftControlLawBankSnapshot& OutBank,
    FAircraftControlLawBindings& OutBindings,TArray<FAircraftControlLawEntryMetadata>& OutMetadata,TArray<FText>& Errors)
{
    check(IsInGameThread());
    FAircraftControlLawBakeContext Context;
    Context.SurfaceCount=CandidateAircraft.Controls.ActuatorsCount;Context.EngineCount=CandidateAircraft.EngineCount;
    Context.Allocation=&CandidateAircraft.Controls;Context.Tables=&CandidateAircraft.Tables;
    Context.WingAreaM2=CandidateAircraft.Geometry.WingArea;Context.WingspanM=CandidateAircraft.Geometry.Wingspan_m;
    Context.PositiveStructuralG=CandidateAircraft.Safety.MaxStructuralG_Positive;
    Context.NegativeStructuralG=CandidateAircraft.Safety.MaxStructuralG_Negative;
    if(Context.SurfaceCount>AircraftControlLawLimits::MaxSurfaces || Context.EngineCount>AircraftControlLawLimits::MaxEngines)
    {Errors.Add(FText::FromString(TEXT("Invalid aircraft control-law binding capacity.")));return false;}
    for(uint8 I=0;I<Context.SurfaceCount;++I)Context.SurfaceIds[I]=CandidateAircraft.Controls.Actuators[I].SurfaceId;
    return BakeAircraftControlLawBank_GameThread(Asset.FlightConfiguration.ControlLaws,Asset.FlightConfiguration.DefaultControlLaw,Asset.FlightConfiguration.FallbackControlLaw,
        Context,CandidateAircraft.Revision,OutBank,OutBindings,OutMetadata,Errors);
}
