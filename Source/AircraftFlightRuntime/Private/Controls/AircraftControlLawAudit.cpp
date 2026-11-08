// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftControlLawAudit.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/MemoryBase.h"
#include "HAL/PlatformTime.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif
namespace
{
thread_local bool bObserving=false;
thread_local uint64 Allocations=0,Frees=0;
bool bInstalled=false;
/** Delegates all storage to the original allocator. The opt-in process retains this
 * shim until exit, avoiding allocator-reader lifetime races during test teardown. */
class FAuditMalloc final : public FMalloc
{
public:
    explicit FAuditMalloc(FMalloc* In):Inner(In){}
    virtual void* Malloc(SIZE_T N,uint32 A) override {if(bObserving)++Allocations;return Inner->Malloc(N,A);}
    virtual void* TryMalloc(SIZE_T N,uint32 A) override {if(bObserving)++Allocations;return Inner->TryMalloc(N,A);}
    virtual void* Realloc(void* P,SIZE_T N,uint32 A) override {if(bObserving)++Allocations;return Inner->Realloc(P,N,A);}
    virtual void* TryRealloc(void* P,SIZE_T N,uint32 A) override {if(bObserving)++Allocations;return Inner->TryRealloc(P,N,A);}
    virtual void Free(void* P) override {if(bObserving && P)++Frees;Inner->Free(P);}
    virtual void* MallocZeroed(SIZE_T N,uint32 A) override {if(bObserving)++Allocations;return Inner->MallocZeroed(N,A);}
    virtual void* TryMallocZeroed(SIZE_T N,uint32 A) override {if(bObserving)++Allocations;return Inner->TryMallocZeroed(N,A);}
    virtual SIZE_T QuantizeSize(SIZE_T N,uint32 A) override {return Inner->QuantizeSize(N,A);}
    virtual bool GetAllocationSize(void* P,SIZE_T& N) override {return Inner->GetAllocationSize(P,N);}
    virtual bool IsInternallyThreadSafe()const override{return Inner->IsInternallyThreadSafe();}
    virtual bool ValidateHeap()override{return Inner->ValidateHeap();}
    virtual void Trim(bool B)override{Inner->Trim(B);}
    virtual void SetupTLSCachesOnCurrentThread()override{Inner->SetupTLSCachesOnCurrentThread();}
    virtual void MarkTLSCachesAsUsedOnCurrentThread()override{Inner->MarkTLSCachesAsUsedOnCurrentThread();}
    virtual void MarkTLSCachesAsUnusedOnCurrentThread()override{Inner->MarkTLSCachesAsUnusedOnCurrentThread();}
    virtual void ClearAndDisableTLSCachesOnCurrentThread()override{Inner->ClearAndDisableTLSCachesOnCurrentThread();}
    virtual void UpdateStats()override{Inner->UpdateStats();}
    virtual void GetAllocatorStats(FGenericMemoryStats& S)override{Inner->GetAllocatorStats(S);}
    virtual const TCHAR* GetDescriptiveName()override{return TEXT("AircraftControlLawAudit");}
private:
    FMalloc* Inner;
};
}
void InstallAircraftControlLawAllocationAudit_GameThread()
{
    check(IsInGameThread());
    if(!bInstalled && FParse::Param(FCommandLine::Get(),TEXT("AircraftControlLawAllocationAudit")))
    {
#if PLATFORM_WINDOWS && !PLATFORM_USES_FIXED_GMalloc_CLASS
        // The opt-in process-global allocator can outlive module-manager shutdown.
        // Keep THIS diagnostic implementation mapped until process exit. This is
        // not a lifetime pin for third-party control-law provider modules.
        HMODULE AuditModule=nullptr;
        if(!::GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_PIN,
            reinterpret_cast<LPCWSTR>(&InstallAircraftControlLawAllocationAudit_GameThread),&AuditModule))return;
        UE::Private::GMalloc=new FAuditMalloc(UE::Private::GMalloc);
        bInstalled=true;
#endif
    }
}
bool IsAircraftControlLawAllocationAuditInstalled(){return bInstalled;}
FAircraftControlLawAuditScope::FAircraftControlLawAuditScope(FAircraftControlLawAuditSample& S):Target(S)
{
    bPrevious=bObserving;AllocationStart=Allocations;FreeStart=Frees;Start=FPlatformTime::Cycles64();bObserving=true;
}
FAircraftControlLawAuditScope::~FAircraftControlLawAuditScope()
{
    bObserving=bPrevious;const uint64 Cycles=FPlatformTime::Cycles64()-Start;
    ++Target.Calls;Target.AllocationCalls+=Allocations-AllocationStart;Target.FreeCalls+=Frees-FreeStart;
    Target.TotalCycles+=Cycles;Target.MaximumCycles=FMath::Max(Target.MaximumCycles,Cycles);
}
#endif
