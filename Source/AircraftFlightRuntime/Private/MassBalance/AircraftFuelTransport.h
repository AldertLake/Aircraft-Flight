// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"

// GT-owned bounded outbox. PT alone owns fuel inventory; checkpoint reads require solver synchronization.
struct FAircraftFuelLedger
{
    FAircraftFuelCommands Pending;
    FAircraftFuelCheckpoint Checkpoint;
    uint64 NextSequence=0;
    uint32 LayoutHash=0;
    bool bBound=false;

    bool Bind(uint32 Layout)
    {
        const bool bChanged=bBound && LayoutHash!=Layout;
        if(bChanged) { Pending.Reset(); Checkpoint={}; }
        LayoutHash=Layout;bBound=true;
        return bChanged;
    }
    bool Enqueue(EAircraftFuelOperation Operation,int32 TankIndex,float Value)
    {
        if(Pending.Count>=64)return false;
        auto& C=Pending.Commands[Pending.Count++];
        C.Sequence=++NextSequence;C.Operation=Operation;C.TankIndex=TankIndex;C.Value=Value;
        return true;
    }
    void Receive(const FAircraftFuelCheckpoint& New)
    {
        if(!New.bValid || New.LayoutHash!=LayoutHash)return;
        if(Checkpoint.bValid && (New.Epoch<Checkpoint.Epoch || (New.Epoch==Checkpoint.Epoch && New.Step<Checkpoint.Step)))return;
        if(Checkpoint.bValid && New.Fuel.AcknowledgedSequence<Checkpoint.Fuel.AcknowledgedSequence)return;
        Checkpoint=New;
        uint8 Removed=0;
        while(Removed<Pending.Count && Pending.Commands[Removed].Sequence<=New.Fuel.AcknowledgedSequence)++Removed;
        for(uint8 I=Removed;I<Pending.Count;++I)Pending.Commands[I-Removed]=Pending.Commands[I];
        Pending.Count-=Removed;
    }
};
