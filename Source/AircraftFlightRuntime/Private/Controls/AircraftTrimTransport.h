// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/AircraftTrimTypes.h"

struct FAircraftTrimCommand
{
    EAircraftTrimAxis Axis=EAircraftTrimAxis::Pitch;
    FAircraftTrimAxisInput Command;
};
struct FAircraftTrimCommands
{
    uint8 Count=0;
    int32 RejectedOperations=0;
    FAircraftTrimCommand Commands[64];
};
struct FAircraftTrimState
{
    FAircraftTrimOutput Output;
    FAircraftTrimInput Accepted;
    int64 AcknowledgedSequence=0;
    bool bInitialized=false;
};
struct FAircraftTrimCheckpoint
{
    uint64 Epoch=0, Step=0;
    uint32 LayoutHash=0;
    FAircraftTrimState State;
    float AutoPitchRadians=0;
    bool bValid=false;
};
struct FAircraftTrimLedger
{
    FAircraftTrimCommands Pending;
    FAircraftTrimCheckpoint Checkpoint;
    int64 NextSequence=0;
    uint32 LayoutHash=0;
    bool bBound=false;
    void Bind(uint32 Layout)
    {
        if(bBound&&LayoutHash!=Layout){Pending={};Checkpoint={};}
        LayoutHash=Layout;bBound=true;
    }
    bool Enqueue(EAircraftTrimAxis Axis,EAircraftTrimOperation Op,float Value,FAircraftTrimInput& Raw)
    {
        const int32 I=int32(Axis);
        if(I<0||I>2||uint8(Op)>uint8(EAircraftTrimOperation::Reset)||!FMath::IsFinite(Value))return false;
        Value=FMath::Clamp(Value,Op==EAircraftTrimOperation::Adjust?-2.f:-1.f,Op==EAircraftTrimOperation::Adjust?2.f:1.f);
        const bool Stop=Op==EAircraftTrimOperation::Rate&&Value==0;
        const auto& Previous=Raw.Axis(I);
        if((Op==EAircraftTrimOperation::Position||Op==EAircraftTrimOperation::Rate)&&Previous.Sequence>0&&Previous.Operation==Op&&Previous.Value==Value)return true;
        // Reserve one outstanding stop per axis; ordinary traffic never consumes these slots.
        if((!Stop&&Pending.Count>=61)||Pending.Count>=64)
        {Pending.RejectedOperations=Pending.RejectedOperations<MAX_int32?Pending.RejectedOperations+1:MAX_int32;return false;}
        auto& C=Pending.Commands[Pending.Count++];C.Axis=Axis;
        C.Command.Operation=Op;C.Command.Value=Value;C.Command.Sequence=++NextSequence;Raw.Axis(I)=C.Command;
        return true;
    }
    void Receive(const FAircraftTrimCheckpoint& New)
    {
        if(!New.bValid||New.LayoutHash!=LayoutHash)return;
        if(Checkpoint.bValid&&(New.Epoch<Checkpoint.Epoch||(New.Epoch==Checkpoint.Epoch&&New.Step<Checkpoint.Step)))return;
        Checkpoint=New;
        uint8 Removed=0;
        while(Removed<Pending.Count&&Pending.Commands[Removed].Command.Sequence<=New.State.AcknowledgedSequence)++Removed;
        for(uint8 I=Removed;I<Pending.Count;++I)Pending.Commands[I-Removed]=Pending.Commands[I];
        Pending.Count-=Removed;
    }
    void StopHeldRates()
    {
        for(int32 I=0;I<3;++I)
        {
            auto& A=Checkpoint.State.Output.Axis(I);
            if(A.Mode==EAircraftTrimMode::Rate){A.RateInput=0;A.Target=A.Position;}
        }
        for(uint8 I=0;I<Pending.Count;++I)
            if(Pending.Commands[I].Command.Operation==EAircraftTrimOperation::Rate)Pending.Commands[I].Command.Value=0;
    }
};
