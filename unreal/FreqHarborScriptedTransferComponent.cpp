// Copyright FREQ Systems. All Rights Reserved.
#include "FreqHarborScriptedTransferComponent.h"

#include "Components/PrimitiveComponent.h"
#include "Components/BoxComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "CollisionQueryParams.h"
#include "EngineUtils.h"
#include "FreqHarborScriptedCrane.h"
#include "FreqOpenHopperBargeAuthority.h"
#include "FrequencyHarborEmptyBargeActor.h"
#include "FrequencyHarborLoadedCargoBargeActor.h"
#include "FreqCraneLockedReference.h"
#include "FreqVesselSurveyComponent.h"
#include "FreqHarborLidarScanComponent.h"
#include "FreqLidarMonitorComponent.h"
#include "HAL/IConsoleManager.h"
#include "HAL/FileManager.h"
#include "ProfilingDebugging/CsvProfiler.h"
#include "Misc/DateTime.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/FileHelper.h"
#include "Misc/Guid.h"
#include "Misc/Paths.h"
#include "Misc/ScopeRWLock.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Physics/GenericPhysicsInterface.h"
#include "ProceduralMeshComponent.h"
#include "Chaos/Convex.h"
#include "Chaos/Sphere.h"

// Project owner approved 2026-11-01: a grain pressed into the steel by no more than the
// steel's own native contact skin (1.71 cm, reported by the physics contact) is touching,
// not crossing. Anything deeper still fails. Volume, fill and rim minimums are unchanged.
namespace
{
    constexpr double FreqSteelContactSkinCm=1.71;
    constexpr double FreqEndWallAllowanceCm=5.0;
    constexpr double FreqSideWallAllowanceCm=7.0;
    bool HullInsideBowlWithinSteelSkin(const FreqSC1Load::FBowl& B,const FreqSC1Load::FObservedHull& H)
    {
        if (FreqSC1Load::HullInsideBowl(B,H)) return true;
        if (H.Points.Num()<4) return false;
        FVector C(0.); for (const FVector& P:H.Points) C+=P; C/=H.Points.Num();
        FreqSC1Load::FObservedHull S; S.SolidCm3=H.SolidCm3;
        for (const FVector& P:H.Points)
        {
            const FVector D=P-C; const double L=D.Size();
            S.Points.Add(L>FreqSteelContactSkinCm ? C+D*((L-FreqSteelContactSkinCm)/L) : C);
        }
        if (FreqSC1Load::HullInsideBowl(B,S)) return true;
        // Project owner approved 2026-11-01 17:45 CT: grain pressed into the END WALLS only may sit up to 5 cm past the
        // end wall's inner face (engine contact overlap). Only the along-hinge (Y) direction gets this; sides and rim keep 1.71 cm.
        bool bChanged=false;
        for (FVector& P:S.Points)
        {
            const double AY=FMath::Abs(P.Y);
            if (AY>B.HalfV) { P.Y=FMath::Sign(P.Y)*(AY<=B.HalfV+FreqEndWallAllowanceCm ? B.HalfV-.01 : AY-FreqEndWallAllowanceCm); bChanged=true; }
        }
        if (bChanged && FreqSC1Load::HullInsideBowl(B,S)) return true;
        // Project owner approved 2026-11-02 03:40 CT (card t37s8): grain pressed into the CURVED SIDE WALL may sit up to 7 cm
        // past the shell's radius, measured on the raw hull exactly as the fault report's radial_outside. Only the radial
        // direction below the hinge (Z<0) gets this; the end-wall 5 cm and the rim are unchanged.
        double RadialOutside=-1.e12;
        for (const FVector& P:H.Points) RadialOutside=FMath::Max(RadialOutside,FMath::Sqrt(P.X*P.X+FMath::Min(P.Z,0.0)*FMath::Min(P.Z,0.0))-B.Radius);
        if (RadialOutside<=0.0 || RadialOutside>FreqSideWallAllowanceCm) return false;
        bool bRadial=false;
        for (FVector& P:S.Points)
        {
            if (P.Z>=0.0) continue;
            const double R=FMath::Sqrt(P.X*P.X+P.Z*P.Z);
            if (R<=B.Radius-FreqSideWallAllowanceCm || R<=FreqSideWallAllowanceCm) continue;
            const double K=(R-FreqSideWallAllowanceCm)/R; P.X*=K; P.Z*=K; bRadial=true;
        }
        return bRadial && FreqSC1Load::HullInsideBowl(B,S);
    }
}
#include "Chaos/ContactModification.h"
#include "Chaos/SimCallbackObject.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/UObjectIterator.h"

// Query the existing steel in its native shape frame. The inward direction
// belongs to the component/particle frame; cooked convexes may use another frame.
// Only contact data changes. Chaos still owns every grain pose and impulse.
class FFreqClosedGrabContactCallback final : public Chaos::TSimCallbackObject<
    Chaos::FSimCallbackNoInput, Chaos::FSimCallbackNoOutput, Chaos::ESimCallbackOptions::ContactModification>
{
    struct FProbe
    {
        uint64 Epoch=0; int32 SteelId=-1,Reason=0,Type=0,Contacts=0;
        double Radius=0,Distance=0,Separation=0,NativeSeparation=1.e12,Target=0,Margin=0,SteelDepenetration=0,GrainDepenetration=0;
        FVector Local=FVector::ZeroVector,Axis=FVector::ZeroVector,Min=FVector::ZeroVector,Max=FVector::ZeroVector;
    };
public:
    FFreqClosedGrabContactCallback(const TSet<int32>& InPlates,const TSet<int32>& InBlades,
        const TSet<int32>& InGrains,const TMap<int32,FVector>& InAxes)
        : Plates(InPlates),Blades(InBlades),Grains(InGrains),InwardAxes(InAxes) {}
    virtual FName GetFNameForStatId() const override { return TEXT("FREQ_ClosedGrabFaceContact"); }
    uint64 GetCorrections() const { return Corrections.Load(); }
    uint64 GetPlateCorrections() const { return PlateCorrections.Load(); }
    uint64 GetBladeCorrections() const { return BladeCorrections.Load(); }
    uint64 GetVisitedPairs() const { return VisitedPairs.Load(); }
    void SetClosed(bool Value) { Closed.Store(Value); }
    FString DescribeParticle(int32 Id) const
    {
        FReadScopeLock Lock(ProbeLock);
        const FProbe* P=Probes.Find(Id); if(!P) return TEXT("no closed steel pair recorded");
        return FString::Printf(TEXT("steel=%d reason=%d type=%d local=%s axis=%s bounds=%s..%s radius=%.5f distance=%.5f separation=%.5f native_separation=%.5f target=%.5f margin=%.5f points=%d epoch=%llu steel_overlap_speed=%.3f grain_overlap_speed=%.3f"),
            P->SteelId,P->Reason,P->Type,*P->Local.ToCompactString(),*P->Axis.ToCompactString(),*P->Min.ToCompactString(),*P->Max.ToCompactString(),
            P->Radius,P->Distance,P->Separation,P->NativeSeparation,P->Target,P->Margin,P->Contacts,P->Epoch,P->SteelDepenetration,P->GrainDepenetration);
    }
    FString DescribeReasons() const
    {
        FReadScopeLock Lock(ProbeLock);
        return FString::Printf(TEXT("geometry=%llu inner_ray=%llu outer_ray=%llu outside=%llu separated=%llu normal_ray=%llu no_penetration=%llu native_correct=%llu corrected=%llu"),
            Reasons[1],Reasons[2],Reasons[3],Reasons[4],Reasons[5],Reasons[6],Reasons[7],Reasons[8],Reasons[9]);
    }
protected:
    virtual void OnContactModification_Internal(Chaos::FCollisionContactModifier& Modifier) override
    {
        if(!Closed.Load()) return;
        FWriteScopeLock Lock(ProbeLock); ++Epoch;
        for(Chaos::FContactPairModifier Pair:Modifier)
        {
            const auto Particles=Pair.GetParticlePair(); if(!Particles[0]||!Particles[1]) continue;
            const int32 Id0=Particles[0]->UniqueIdx().Idx,Id1=Particles[1]->UniqueIdx().Idx;
            const int32 SteelIndex=InwardAxes.Contains(Id0)?0:(InwardAxes.Contains(Id1)?1:INDEX_NONE);
            if(SteelIndex==INDEX_NONE || !Grains.Contains(SteelIndex==0?Id1:Id0)) continue;
            ++VisitedPairs;
            const int32 GrainIndex=1-SteelIndex,GrainId=GrainIndex==0?Id0:Id1,SteelId=SteelIndex==0?Id0:Id1;
            FProbe Probe; Probe.Epoch=Epoch; Probe.SteelId=SteelId; Probe.Contacts=Pair.GetNumContacts();
            Probe.SteelDepenetration=Chaos::FConstGenericParticleHandle(Particles[SteelIndex])->InitialOverlapDepenetrationVelocity();
            Probe.GrainDepenetration=Chaos::FConstGenericParticleHandle(Particles[GrainIndex])->InitialOverlapDepenetrationVelocity();
            const int32 Deepest=Pair.GetDeepestContactIndex();
            if(Deepest!=INDEX_NONE) { Probe.NativeSeparation=Pair.GetSeparation(Deepest); Probe.Target=Pair.GetTargetSeparation(Deepest); }
            const auto Record=[&](int32 Reason)
            {
                Probe.Reason=Reason; ++Reasons[Reason];
                FProbe* Previous=Probes.Find(GrainId);
                if(!Previous || Previous->Epoch!=Epoch || Probe.NativeSeparation<Previous->NativeSeparation) Probes.Add(GrainId,Probe);
            };
            const auto* Steel=Pair.GetContactGeometry(SteelIndex); const auto* Grain=Pair.GetContactGeometry(GrainIndex);
            if(!Steel||!Grain||!Steel->HasBoundingBox()||!Grain->HasBoundingBox()) { Record(1); continue; }
            const auto Bounds=Steel->BoundingBox(),GB=Grain->BoundingBox();
            const auto SteelPose=Pair.GetShapeToWorld(SteelIndex),GrainPose=Pair.GetShapeToWorld(GrainIndex);
            const auto* Rigid=Particles[SteelIndex]->CastToRigidParticle();
            const auto BodyPose=Rigid?Rigid->GetTransformPQ():Particles[SteelIndex]->GetTransformXR();
            const FVector Axis=SteelPose.InverseTransformVector(BodyPose.TransformVector(InwardAxes[SteelId])).GetSafeNormal();
            const double Radius=(GB.Max()-GB.Min()).GetMin()*.5;
            const FVector Centre=GrainPose.TransformPosition((GB.Min()+GB.Max())*.5),Local=SteelPose.InverseTransformPosition(Centre);
            Probe.Local=Local; Probe.Axis=Axis; Probe.Min=Bounds.Min(); Probe.Max=Bounds.Max(); Probe.Radius=Radius;
            Probe.Type=int32(Steel->GetType()); Probe.Margin=Steel->GetMarginf();
            const double Span=(Bounds.Max()-Bounds.Min()).Size()+4.*Radius;
            Chaos::FReal Time=0.; Chaos::FVec3 Inner,Normal,Outer,OuterNormal; int32 Face=INDEX_NONE;
            if(!Steel->Raycast(Local+Axis*Span,-Axis,2.*Span,0.,Time,Inner,Normal,Face)
                || FVector::DotProduct(FVector(Normal),Axis)<.5) { Record(2); continue; }
            if(!Steel->Raycast(Local-Axis*Span,Axis,2.*Span,0.,Time,Outer,OuterNormal,Face)) { Record(3); continue; }
            // Preserve outside cargo: only the inner half of actual steel is eligible.
            if(FVector::DotProduct(Local-(FVector(Inner)+FVector(Outer))*.5,Axis)<0.) { Record(4); continue; }
            Probe.Distance=FVector::DotProduct(Local-FVector(Inner),FVector(Normal));
            if(Probe.Distance>=Radius) { Record(5); continue; }
            const FVector FaceNormal(Normal); Chaos::FVec3 FaceHit,VerifiedNormal;
            if(!Steel->Raycast(Local+FaceNormal*Span,-FaceNormal,2.*Span,0.,Time,FaceHit,VerifiedNormal,Face)
                || FVector::DotProduct(FaceNormal,FVector(VerifiedNormal))<.99) { Record(6); continue; }
            const FVector Inward=SteelPose.TransformVector(VerifiedNormal),GrainPoint=Centre-Inward*Radius;
            const FVector SteelPoint=SteelPose.TransformPosition(FaceHit);
            Probe.Separation=FVector::DotProduct(GrainPoint-SteelPoint,Inward);
            if(Probe.Separation>=0.) { Record(7); continue; }
            const FVector Point0=GrainIndex==0?GrainPoint:SteelPoint,Point1=GrainIndex==0?SteelPoint:GrainPoint;
            const FVector ContactNormal=GrainIndex==0?Inward:-Inward;
            bool Changed=false;
            if(Probe.Contacts==0) { Pair.AddContact(Point0,Point1,ContactNormal); Changed=true; }
            for(int32 I=0;I<Probe.Contacts;++I)
            {
                // An allowed initial overlap must not become a resting hole in steel.
                if(Pair.GetTargetSeparation(I)<0.) { Pair.ModifyTargetSeparation(0.,I); Changed=true; }
                if(FVector::DotProduct(Pair.GetWorldNormal(I),ContactNormal)>.99
                    && Pair.GetSeparation(I)<=Probe.Separation+UE_KINDA_SMALL_NUMBER) continue;
                Pair.ModifyWorldNormal(ContactNormal,I); Pair.ModifyWorldContactLocations(Point0,Point1,I); Changed=true;
            }
            if(Changed) { ++Corrections; if(Blades.Contains(SteelId)) ++BladeCorrections; else ++PlateCorrections; }
            Record(Changed?9:8);
        }
    }
private:
    TSet<int32> Plates,Blades,Grains; TMap<int32,FVector> InwardAxes;
    mutable FRWLock ProbeLock; TMap<int32,FProbe> Probes; uint64 Epoch=0,Reasons[10]{};
    TAtomic<uint64> Corrections{0},PlateCorrections{0},BladeCorrections{0},VisitedPairs{0}; TAtomic<bool> Closed{false};
};

namespace
{
	constexpr TCHAR WorkingLevel[] = TEXT("L_FrequencyHarbor_WaterReset");
	constexpr double SC1Big = 1.0e12;
	TWeakObjectPtr<UFreqHarborScriptedTransferComponent> GActiveController;
	// Lets a running editor record the closure flight recorder without a relaunch flag (P1.3 diagnostic, 2026-10-27).
	TAutoConsoleVariable<int32> CVarSC1ClosureTrace(TEXT("freq.SC1.ClosureTrace"), 0,
		TEXT("Diagnostic: 1 writes the 0.25 s closure trace beside the run ledger, as -SC1ClosureTrace does. Read-only."), ECVF_Default);
	FString SC1Vec(const FVector& V) { return FString::Printf(TEXT("[%.3f,%.3f,%.3f]"), V.X, V.Y, V.Z); }

	double Smooth(double T)
	{
		T = FMath::Clamp(T, 0.0, 1.0);
		return T * T * (3.0 - 2.0 * T);
	}

	FVector ReadVector(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, const FVector& Default)
	{
		const TArray<TSharedPtr<FJsonValue>>* A = nullptr;
		if (!O.IsValid() || !O->TryGetArrayField(Field, A) || !A || A->Num() != 3) return Default;
		return FVector((*A)[0]->AsNumber(), (*A)[1]->AsNumber(), (*A)[2]->AsNumber());
	}

	double ReadNumber(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, double Default)
	{
		double V = Default;
		if (O.IsValid()) O->TryGetNumberField(Field, V);
		return V;
	}

	FAutoConsoleCommand GSC1Status(TEXT("freq.SC1.Status"), TEXT("Print the SC1 scripted transfer state for every game world."),
		FConsoleCommandDelegate::CreateLambda([]()
		{
			int32 N = 0;
			for (TObjectIterator<UFreqHarborScriptedTransferComponent> It; It; ++It)
			{
				const UWorld* W = It->GetWorld();
				if (!W || !W->IsGameWorld() || It->IsTemplate()) continue;
				UE_LOG(LogTemp, Display, TEXT("FREQ SC1 status: %s"), *It->DescribeStatus());
				++N;
			}
			if (N == 0) UE_LOG(LogTemp, Display, TEXT("FREQ SC1 status: no game-world controller"));
		}));

    FAutoConsoleCommand GSC1Capture(TEXT("freq.SC1.Capture"), TEXT("Capture the live SC1 candidate without changing the editor view: <evidence-png-path> [grab|side|top|quay|heel]."),
        FConsoleCommandWithArgsDelegate::CreateLambda([](const TArray<FString>& Args)
        {
            if (Args.IsEmpty()) return;
            for (TObjectIterator<UFreqHarborScriptedTransferComponent> It; It; ++It)
            {
                UWorld* W=It->GetWorld();
                if (!W || W->WorldType!=EWorldType::PIE || It->IsTemplate()) continue;
                if (auto* C=Cast<AFreqHarborScriptedCraneActor>(It->GetOwner()))
                    C->CaptureGrabEvidence(Args[0],Args.Num()>1?Args[1]:TEXT("grab"));
            }
        }));
}

/**
 * Claw envelope of the SC1 Blender build (cm about the jaw hinge axis; claw frame U along the jaw opening, V along the
 * hinge). Mirrored by evidence scripts/sc1_bite.py.
 */
CSV_DEFINE_CATEGORY(FreqSC1,true);

namespace FreqSC1Bite
{
	constexpr double Margin = 6.0;
	constexpr double SweepRadius = 278.0;      // closed shells and ribs
	constexpr double ShellHalfV = 170.0;       // shells and end plates
	// r5 jaw cylinders and lugs, one per jaw outside the opposite end plate: right jaw (+U) at -V, left jaw (-U) at +V,
	// down to 52 cm under the hinge when closed.
	constexpr double CylU0 = 60.0, CylU1 = 235.0, CylV0 = 162.0, CylV1 = 206.0, CylDepth = 52.0;
	constexpr double LipBelowHinge = 267.0;    // r9d beveled cutting tip, measured Blender geometry
	constexpr double FloorClear = 10.0;
	constexpr double HingeCrossClear = 19.0;   // a parcel carried across the hinge line passes under the pin
	constexpr double FootprintU = 285.0, FootprintV = 210.0;
	constexpr double SupportGap = 4.0;         // a parcel resting on a member would drop into the pit
	constexpr int32 BiteCapacity = 40;         // most parcels a bite may reach
		constexpr double DischargeLipClear = 4.0;  // closed lips over the receiving surface before the jaws open
	constexpr float CarryLinearDamping = 1.0f; // temporary on the discharged load only, restored once it rests
	constexpr float CarryAngularDamping = 3.0f;


}

UFreqHarborScriptedTransferComponent::UFreqHarborScriptedTransferComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
	bAutoActivate = true;
}

const TCHAR* UFreqHarborScriptedTransferComponent::StateName(EScriptedTransferState S)
{
	switch (S)
	{
	case EScriptedTransferState::Idle: return TEXT("Idle");
	case EScriptedTransferState::SelectingLoad: return TEXT("SelectingLoad");
	case EScriptedTransferState::ClosingAndCapturing: return TEXT("ClosingAndCapturing");
    case EScriptedTransferState::RejectingLoad: return TEXT("RejectingLoad");
	case EScriptedTransferState::Lifting: return TEXT("Lifting");
	case EScriptedTransferState::Carrying: return TEXT("Carrying");
	case EScriptedTransferState::Lowering: return TEXT("Lowering");
	case EScriptedTransferState::Opening: return TEXT("Opening");
	case EScriptedTransferState::Releasing: return TEXT("Releasing");
	case EScriptedTransferState::Returning: return TEXT("Returning");
	case EScriptedTransferState::RecoverableFault: return TEXT("RecoverableFault");
	case EScriptedTransferState::CompletedTwelve: return TEXT("CompletedTwelve");
	case EScriptedTransferState::AwaitingOwnerReview: return TEXT("AwaitingOwnerReview");
	}
	return TEXT("Unknown");
}

FString UFreqHarborScriptedTransferComponent::DescribeStatus() const
{
	const FName Id = Plan.IsValidIndex(CurrentEntry) ? Plan[CurrentEntry].TransferId : NAME_None;
	const int32 Attempt = Attempts.FindRef(Id);
	return FString::Printf(TEXT("run=%s state=%s transfer=%s attempt=%d load=%d retained=%s jaw_collision=%s completed=%d/%d records=%d queue=%d last_fault=%s anchor=%s jaws=%s"),
		*RunId, StateName(State), *Id.ToString(), Attempt, Active.Num(), bLoadRetained ? TEXT("yes") : TEXT("no"),
		Crane.IsValid() && Crane->IsJawCollisionEnabled() ? TEXT("on") : TEXT("off"), GetCompletedTransfers(), RequiredTransfers,
		Records.Num(), Queue.Num(), LastFault.IsEmpty() ? TEXT("none") : *LastFault,
        *CurrentAnchor().ToCompactString(), Crane.IsValid()?*Crane->DescribeJawPhysics():TEXT("unavailable"));
}

void UFreqHarborScriptedTransferComponent::BeginPlay()
{
	Super::BeginPlay();
	UWorld* World = GetWorld();
	Crane = Cast<AFreqHarborScriptedCraneActor>(GetOwner());
	if (!World || !World->IsGameWorld() || !World->GetMapName().Contains(WorkingLevel) || !Crane.IsValid()
		|| !Crane->ActorHasTag(AFreqHarborScriptedCraneActor::RuntimeTag))
	{
		SetComponentTickEnabled(false);
		return;
	}
	FString Failure;
	if (!LoadPlan(Failure))
	{
		ReportTransferFault(*FString::Printf(TEXT("transfer plan unavailable: %s"), *Failure), __FILE__, __LINE__);
		return;
	}
	bArmed = true;
	ArmedSeconds = 0.0;
	UE_LOG(LogTemp, Display, TEXT("FREQ SC1 controller armed: entries=%d plan=Data/FreqScriptedCrane/scripted-transfer-setup.json mode=contact-acquisition-observed-retention capacity=%d settle_s=%.1f"),
		Plan.Num(), FreqSC1Bite::BiteCapacity, TSettleStart);
}

void UFreqHarborScriptedTransferComponent::EndPlay(const EEndPlayReason::Type Reason)
{
    ClearCarryConstraints();
	SetAcquisitionCCD(false);
    for(const auto& Entry:SteelOverlapDefaults) if(UPrimitiveComponent* B=Entry.Key.Get())
    {
        B->BodyInstance.SetMaxDepenetrationVelocity(Entry.Value.Speed);
        B->BodyInstance.SetOverrideMaxDepenetrationVelocity(Entry.Value.bOverride);
    }
    SteelOverlapDefaults.Reset();
	if (bSequenceStarted) WriteLedger();
	if (StepOutbox) { FString Error; StepOutbox->Cancel(Error); }
	StepOutbox.Reset(); StepClient.Reset();
	if (GActiveController.Get() == this) GActiveController.Reset();
	Super::EndPlay(Reason);
}

bool UFreqHarborScriptedTransferComponent::LoadPlan(FString& OutFailure)
{
	const FString Path = FPaths::Combine(FPaths::ProjectDir(), TEXT("Data/FreqScriptedCrane/scripted-transfer-setup.json"));
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *Path)) { OutFailure = TEXT("cannot read ") + Path; return false; }
	TSharedPtr<FJsonObject> Root;
	if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid()) { OutFailure = TEXT("invalid JSON"); return false; }
	const TSharedPtr<FJsonObject>* Heights = nullptr; Root->TryGetObjectField(TEXT("heightsCm"), Heights);
	const TSharedPtr<FJsonObject>* Times = nullptr; Root->TryGetObjectField(TEXT("timingsSec"), Times);
	const TSharedPtr<FJsonObject>* CraneO = nullptr; Root->TryGetObjectField(TEXT("crane"), CraneO);
	const TSharedPtr<FJsonObject>* LoadO = nullptr; Root->TryGetObjectField(TEXT("load"), LoadO);
	if (Heights) CarryAnchorZ = ReadNumber(*Heights, TEXT("carryAnchorZ"), CarryAnchorZ);
	if (CraneO)
	{
		JawOpen = ReadNumber(*CraneO, TEXT("jawOpenDeg"), JawOpen);
		TargetYaw = ReadNumber(*CraneO, TEXT("releaseClawYawDeg"), TargetYaw);
	}
	PickupOpenDeg = JawOpen;
#if WITH_DEV_AUTOMATION_TESTS
	if (FParse::Value(FCommandLine::Get(), TEXT("SC1PickupOpenDeg="), PickupOpenDeg)) PickupOpenDeg = FMath::Clamp(PickupOpenDeg, 20., JawOpen);
#endif
	if (LoadO)
	{
		const TSharedPtr<FJsonObject>* Full = nullptr;
		if ((*LoadO)->TryGetObjectField(TEXT("fullScoop"), Full) && Full)
		{
			Bowl.Radius = ReadNumber(*Full, TEXT("bowlRadiusCm"), Bowl.Radius);
			Bowl.HalfV = ReadNumber(*Full, TEXT("bowlHalfLengthCm"), Bowl.HalfV);
			Bowl.WorkingRimTop = ReadNumber(*Full, TEXT("workingRimTopCm"), Bowl.WorkingRimTop);
			Bowl.Cell = FMath::Clamp(ReadNumber(*Full, TEXT("cellCm"), Bowl.Cell), 5.0, 20.0);
			Bowl.Yaws = FMath::Clamp(int32(ReadNumber(*Full, TEXT("headings"), Bowl.Yaws)), 4, 24);
			Bowl.RimDepth = ReadNumber(*Full, TEXT("rimDepthCm"), Bowl.RimDepth);
			FullRef.BulkFraction = ReadNumber(*Full, TEXT("bulkFillFraction"), FullRef.BulkFraction);
			FullRef.SolidFraction = ReadNumber(*Full, TEXT("solidFraction"), FullRef.SolidFraction);
			FullRef.RimFraction = ReadNumber(*Full, TEXT("rimCoverFraction"), FullRef.RimFraction);
			RefFirst = int32(ReadNumber(*Full, TEXT("referenceFirstIndex"), RefFirst));
			RefCount = FMath::Clamp(int32(ReadNumber(*Full, TEXT("referenceCount"), RefCount)), 8, 200);
		}
	}
	if (Times)
	{
		TApproach = ReadNumber(*Times, TEXT("approach"), TApproach); TLowerPick = ReadNumber(*Times, TEXT("lowerToPick"), TLowerPick);
		TClose = ReadNumber(*Times, TEXT("closeCapture"), TClose); TLift = ReadNumber(*Times, TEXT("lift"), TLift);
		TOpen = ReadNumber(*Times, TEXT("open"), TOpen);
		TCarryMin = ReadNumber(*Times, TEXT("carryMin"), TCarryMin); TCarryMax = ReadNumber(*Times, TEXT("carryMax"), TCarryMax);
		CarrySpeed = ReadNumber(*Times, TEXT("carrySpeedCmPerSec"), CarrySpeed); TLower = ReadNumber(*Times, TEXT("lower"), TLower);
		TBowlRelease = ReadNumber(*Times, TEXT("bowlRelease"), TBowlRelease);
		TDischarge = ReadNumber(*Times, TEXT("discharge"), TDischarge);
		TSettleMin = ReadNumber(*Times, TEXT("settleMin"), TSettleMin); TSettleMax = ReadNumber(*Times, TEXT("settleMax"), TSettleMax);
		TClearSettle = ReadNumber(*Times, TEXT("clearSettle"), TClearSettle);
		TReturnLift = ReadNumber(*Times, TEXT("returnLift"), TReturnLift);
		TSettleStart = ReadNumber(*Times, TEXT("settleBeforeStart"), TSettleStart);
		StableSpeed = ReadNumber(*Times, TEXT("restSpeedCmPerSec"), StableSpeed);
		StableSpin = ReadNumber(*Times, TEXT("restSpinDegPerSec"), StableSpin);
		StableHold = ReadNumber(*Times, TEXT("restHoldSec"), StableHold);
	}
	Crossing = ReadVector(Root, TEXT("crossingAnchorCm"), Crossing);
	ParkAnchor = ReadVector(Root, TEXT("parkAnchorCm"), ParkAnchor);
	const TArray<TSharedPtr<FJsonValue>>* Entries = nullptr;
	if (!Root->TryGetArrayField(TEXT("transfers"), Entries) || !Entries) { OutFailure = TEXT("no transfers"); return false; }
	Plan.Reset();
	TSet<FName> SeenTransfers, SeenTargets;
	for (const TSharedPtr<FJsonValue>& V : *Entries)
	{
		const TSharedPtr<FJsonObject> O = V->AsObject();
		if (!O.IsValid()) continue;
		FScriptedTransferEntry E;
		E.TransferId = FName(O->GetStringField(TEXT("transferId")));
		E.TargetId = FName(O->GetStringField(TEXT("targetId")));
		const TArray<TSharedPtr<FJsonValue>>* Planned = nullptr;
		if (O->TryGetArrayField(TEXT("plannedCargoIds"), Planned) && Planned)
			for (const TSharedPtr<FJsonValue>& C : *Planned) E.PlannedCargoIds.Add(FName(C->AsString()));
		E.PickupAnchorCm = ReadVector(O, TEXT("pickupAnchorCm"), FVector::ZeroVector);
		E.ClawYawDeg = ReadNumber(O, TEXT("clawYawDeg"), 0.0);
		E.TargetAnchorCm = ReadVector(O, TEXT("targetAnchorCm"), FVector::ZeroVector);
		if (E.TransferId.IsNone() || SeenTransfers.Contains(E.TransferId) || SeenTargets.Contains(E.TargetId))
		{
			OutFailure = FString::Printf(TEXT("invalid or duplicate transfer entry %s / target %s"), *E.TransferId.ToString(), *E.TargetId.ToString());
			return false;
		}
		SeenTransfers.Add(E.TransferId);
		SeenTargets.Add(E.TargetId);
		Plan.Add(E);
	}
	if (Plan.Num() != RequiredTransfers) { OutFailure = FString::Printf(TEXT("plan has %d entries, need %d"), Plan.Num(), RequiredTransfers); return false; }
    // The task commands the existing collision shapes through exact open and
    // closed poses. Cargo alone responds through the physics solver. Select
    // this existing geometry path before enabling jaw collision.
    if (!Crane.IsValid() || !Crane->UsePresetJawPath())
    {
        OutFailure = TEXT("the geometry path must be selected before jaw collision is initialized");
        return false;
    }
	return true;
}

bool UFreqHarborScriptedTransferComponent::BindHarbor()
{
	UWorld* World = GetWorld();
	if (!World) return false;
	if (!Source.IsValid())
	{
		TActorIterator<AFrequencyHarborLoadedCargoBargeActor> It(World);
		if (It) Source = *It;
	}
	if (!Receiver.IsValid())
	{
		TActorIterator<AFrequencyHarborEmptyBargeActor> It(World);
		if (It) Receiver = *It;
	}
	return Source.IsValid() && Receiver.IsValid() && Crane.IsValid();
}

UPrimitiveComponent* UFreqHarborScriptedTransferComponent::FindCargo(FName Id) const
{
	if (!Source.IsValid()) return nullptr;
	for (UPrimitiveComponent* Body : Source->GetCargoUnits())
		if (Body && Body->GetFName() == Id) return Body;
	return nullptr;
}

bool UFreqHarborScriptedTransferComponent::IsInSourceHold(const UPrimitiveComponent* Body) const
{
	if (!Body || !Source.IsValid()) return false;
	const FVector Local = Source->GetHullTransform().InverseTransformPosition(Body->Bounds.Origin);
	return FMath::Abs(Local.X) <= FreqOpenHopperBarge::HoldLengthCm * 0.5
		&& FMath::Abs(Local.Y) <= FreqOpenHopperBarge::HoldWidthCm * 0.5
		&& Local.Z <= FreqOpenHopperBarge::DeckZCm + FreqOpenHopperBarge::CoamingHeightCm + 50.0
		&& Local.Z >= FreqOpenHopperBarge::HoldFloorZCm - 50.0;
}

namespace FreqSC1Containment
{
    // The live Chaos convex is an inset core plus its rounded margin. Raw FKConvex
    // corner vertices are not its support surface after a tilted parcel settles.
    bool InsetHullMinimumZ(const UPrimitiveComponent* Body,const FTransform& Frame,double& OutZ,double* OutMargin)
    {
        if (!Body || !Body->GetWorld() || !Body->GetWorld()->GetPhysicsScene()
            || !Body->GetComponentScale().Equals(FVector::OneVector,1.e-6) || Frame.GetScale3D().Z<=0.) return false;
        const UBodySetup* Setup=const_cast<UPrimitiveComponent*>(Body)->GetBodySetup();
        const FBodyInstance* BI=Body->GetBodyInstance();
        if (!Setup || Setup->AggGeom.ConvexElems.Num()!=1 || !BI || !FPhysicsInterface::IsValid(BI->GetPhysicsActor())) return false;
        const FKConvexElem& E=Setup->AggGeom.ConvexElems[0];
        const auto& Convex=E.GetChaosConvexMesh();
        if (!Convex || Convex->NumVertices()<4 || !E.GetTransform().GetScale3D().Equals(FVector::OneVector,1.e-6)) return false;
        double Margin=-1.;
        FPhysicsCommand::ExecuteRead(Body->GetWorld()->GetPhysicsScene(),[&]()
        {
            const auto& Shapes=BI->GetPhysicsActor()->GetGameThreadAPI().ShapesArray();
            if (Shapes.Num()==1 && Shapes[0] && Shapes[0]->GetGeometry()) Margin=Shapes[0]->GetGeometry()->GetMarginf();
        });
        if (!FMath::IsFinite(Margin) || Margin<0.) return false;
        if (OutMargin) *OutMargin=Margin;
        const FTransform Local=E.GetTransform()*Body->GetComponentTransform().GetRelativeTransform(Frame);
        OutZ=TNumericLimits<double>::Max();
        for (int32 I=0;I<Convex->NumVertices();++I)
        {
            const auto V=Convex->GetMarginAdjustedVertex(I,Margin,nullptr);
            const FVector P=Local.TransformPosition(FVector(V.X,V.Y,V.Z));
            if (P.ContainsNaN()) return false;
            OutZ=FMath::Min(OutZ,P.Z);
        }
        OutZ-=Margin/Frame.GetScale3D().Z;
        return FMath::IsFinite(OutZ);
    }

    bool ColliderMinimumZ(const UPrimitiveComponent* Body,const FTransform& Frame,double& OutZ,bool* bOutSphere)
    {
        // Receiving check measurement (2026-11-08): see the header. A grain's collider is one analytic sphere; its lowest
        // point is its centre minus its radius. Every other collider keeps the inset hull.
        if (bOutSphere) *bOutSphere=false;
        if (!Body || !Body->GetWorld() || !Body->GetWorld()->GetPhysicsScene() || Frame.GetScale3D().Z<=0.) return false;
        const FBodyInstance* BI=Body->GetBodyInstance();
        if (!BI || !FPhysicsInterface::IsValid(BI->GetPhysicsActor())) return false;
        bool bSphere=false; FVector Centre=FVector::ZeroVector; double Radius=0.;
        FPhysicsCommand::ExecuteRead(Body->GetWorld()->GetPhysicsScene(),[&]()
        {
            const auto& Shapes=BI->GetPhysicsActor()->GetGameThreadAPI().ShapesArray();
            if (Shapes.Num()!=1 || !Shapes[0] || !Shapes[0]->GetGeometry()) return;
            if (const Chaos::FImplicitSphere3* Sphere=Shapes[0]->GetGeometry()->template AsA<Chaos::FImplicitSphere3>())
            {
                bSphere=true;
                Centre=FVector(Sphere->GetCenterf());
                Radius=Sphere->GetRadiusf();
            }
        });
        if (!bSphere) return InsetHullMinimumZ(Body,Frame,OutZ,nullptr);
        if (!Body->GetComponentScale().Equals(FVector::OneVector,1.e-6) || !FMath::IsFinite(Radius) || Radius<=0.) return false;
        if (bOutSphere) *bOutSphere=true;
        OutZ=Frame.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(Centre)).Z-Radius/Frame.GetScale3D().Z;
        return FMath::IsFinite(OutZ);
    }
}

namespace
{
    // The source floor guard and the settling diagnostic keep the inset hull measure.
    bool SC1SolverMinimumZ(const UPrimitiveComponent* Body,const FTransform& Frame,double& OutZ,double* OutMargin=nullptr)
    {
        return FreqSC1Containment::InsetHullMinimumZ(Body,Frame,OutZ,OutMargin);
    }
}

bool UFreqHarborScriptedTransferComponent::IsInsideReceivingHold(const UPrimitiveComponent* Body) const
{
    if (!Body || !Receiver.IsValid()) return false;
    FreqSC1Load::FParcelShape Shape; if (!ParcelShapeOf(Body,Shape)) return false;
    const FTransform ReceiverFrame=Receiver->GetHullTransform();
    double SolverMinZ=0.,RawMinZ=TNumericLimits<double>::Max();
    bool bSphere=false;
    const bool bSolver=FreqSC1Containment::ColliderMinimumZ(Body,ReceiverFrame,SolverMinZ,&bSphere);
    static bool bReportedMeasure=false;
    if (bSolver && !bReportedMeasure)
    {
        bReportedMeasure=true;
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 receiving check measures the live collider: original=%s sphere=%s lowest_z=%.4f (receiver-local, cm)"),
            *Body->GetName(),bSphere ? TEXT("yes") : TEXT("no"),SolverMinZ);
    }
    const double Floor=AFrequencyHarborEmptyBargeActor::HoldFloorLocalZCm()-AFreqHarborScriptedCraneActor::GrabContactSkinCm;
    for (const FVector& V:Shape.HullPoints)
    {
        const FVector L=ReceiverFrame.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(V));
        RawMinZ=FMath::Min(RawMinZ,L.Z);
        if (FMath::Abs(L.X)>AFrequencyHarborEmptyBargeActor::HoldHalfLengthCm()
            || FMath::Abs(L.Y)>AFrequencyHarborEmptyBargeActor::HoldHalfWidthCm()
            || (!bSolver && L.Z<Floor)
            || L.Z>AFrequencyHarborEmptyBargeActor::HoldTopLocalZCm()) return false;
    }
    if (bSolver && RawMinZ<Floor)
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 receiver collision support: original=%s raw_min_z=%.4f solver_min_z=%.4f floor_check_z=%.4f same_allowance_cm=%.3f"),
            *Body->GetName(),RawMinZ,SolverMinZ,Floor,AFreqHarborScriptedCraneActor::GrabContactSkinCm);
    return !bSolver || SolverMinZ>=Floor;
}

bool UFreqHarborScriptedTransferComponent::IsCargoAvailable(const UPrimitiveComponent* Body) const
{
	if (!Body || !Source.IsValid() || DeliveredCargo.Contains(Body->GetFName())) return false;
	// A grain held at rest outside the crane's working area is still source supply.
	if (!Body->IsSimulatingPhysics() && !Source->IsCargoHeldAtRest(Body)) return false;
	if (Crane.IsValid() && Body->GetAttachParent() == Crane->GetCarryAnchor()) return false;
	return IsInSourceHold(Body);
}

const TArray<FPlane>& UFreqHarborScriptedTransferComponent::ComponentHullPlanes(const UPrimitiveComponent* Body,
    const FreqSC1Load::FParcelShape& Shape)
{
    // Load-check speed fix (2026-11-03): every grain shares one cooked hull, so its supporting planes are found once in
    // component space and carried into the bowl frame with each grain's own transform, instead of testing every point
    // triple of every grain (7.7 s for a full scoop at each lift). ObserveClosedLoad checks it once per run against the
    // direct measurement. The reference is used before the next call can grow the cache.
    const UBodySetup* Setup=Body ? const_cast<UPrimitiveComponent*>(Body)->GetBodySetup() : nullptr;
    if (const TArray<FPlane>* Found=HullPlaneCache.Find(Setup)) return *Found;
    TArray<FPlane>& Planes=HullPlaneCache.Add(Setup);
    FreqSC1Load::HullPlanes(Shape.HullPoints,Planes);
    return Planes;
}

bool UFreqHarborScriptedTransferComponent::ParcelShapeOf(const UPrimitiveComponent* Body, FreqSC1Load::FParcelShape& Out)
{
	// The parcel's own cooked simple collision: its convex hull points in component space, and its volume.
	const UBodySetup* Setup = Body ? const_cast<UPrimitiveComponent*>(Body)->GetBodySetup() : nullptr;
	if (!Setup) return false;
	TArray<FVector> Points;
	for (const FKConvexElem& E : Setup->AggGeom.ConvexElems)
	{
		const FTransform ET = E.GetTransform();
		for (const FVector& V : E.VertexData) Points.Add(ET.TransformPosition(V));
	}
	if (Points.Num() < 4) return false;
    const auto* Grain=Cast<UFreqHarborLooseGrainBodyComponent>(Body);
    const double Volume=Grain && Grain->NativeContactBodySetup
        ? Grain->NativeContactBodySetup->AggGeom.GetScaledVolume(Body->GetComponentScale().GetAbs())
        : Setup->AggGeom.GetScaledVolume(FVector::OneVector);
	return FreqSC1Load::FParcelShape::FromHullPoints(Points, Volume, Out);
}

bool UFreqHarborScriptedTransferComponent::IsPhysicallyBelowBowl(const UPrimitiveComponent* Body, const FTransform& Hinge, const FreqSC1Load::FBowl& Bowl)
{
    // A sharp render/cook corner can enter the ideal cavity while the rounded
    // solver body remains wholly below it. Such a loose source original is not
    // part of the acquired set. Prove separation; never waive a crossing body.
    if (!Body || !Body->GetWorld() || !Body->GetWorld()->GetPhysicsScene()
        || !Body->GetComponentScale().Equals(FVector::OneVector,1.e-6) || Bowl.CuttingFaceHalfU<=0.) return false;
    const UBodySetup* Setup=const_cast<UPrimitiveComponent*>(Body)->GetBodySetup();
    const FBodyInstance* BI=Body->GetBodyInstance();
    if (!Setup || Setup->AggGeom.ConvexElems.Num()!=1 || !BI || !FPhysicsInterface::IsValid(BI->GetPhysicsActor())) return false;
    const FKConvexElem& E=Setup->AggGeom.ConvexElems[0];
    const auto& Convex=E.GetChaosConvexMesh();
    if (!Convex || Convex->NumVertices()<4 || !E.GetTransform().GetScale3D().Equals(FVector::OneVector,1.e-6)) return false;
    double Margin=-1.;
    FPhysicsCommand::ExecuteRead(Body->GetWorld()->GetPhysicsScene(),[&]()
    {
        const auto& Shapes=BI->GetPhysicsActor()->GetGameThreadAPI().ShapesArray();
        if (Shapes.Num()==1 && Shapes[0] && Shapes[0]->GetGeometry()) Margin=Shapes[0]->GetGeometry()->GetMarginf();
    });
    if (!FMath::IsFinite(Margin) || Margin<0.) return false;
    const FTransform Local=E.GetTransform()*Body->GetComponentTransform().GetRelativeTransform(Hinge);
    const double Slope=(Bowl.CuttingTipDrop+Bowl.FloorZ(Bowl.CuttingFaceHalfU))/Bowl.CuttingFaceHalfU;
    for (double Side:{-1.,1.})
    {
        const FVector N(Side*Slope,0,-1.);
        double Closest=TNumericLimits<double>::Max();
        for (int I=0;I<Convex->NumVertices();++I)
        {
            const auto V=Convex->GetMarginAdjustedVertex(I,Margin,nullptr);
            const FVector P=Local.TransformPosition(FVector(V.X,V.Y,V.Z));
            if (P.ContainsNaN()) return false;
            Closest=FMath::Min(Closest,FVector::DotProduct(N,P));
        }
        // Minimum over every core vertex, then the full margin sphere, is a
        // conservative support bound. Both cutting planes are necessary bowl
        // halfspaces, including beyond their junction with the curved shell.
        if (Closest-Margin*N.Size()>Bowl.CuttingTipDrop) return true;
    }
    return false;
}

double UFreqHarborScriptedTransferComponent::SourceFloorTopZ() const
{
	return Source.IsValid()
		? Source->GetHullTransform().TransformPosition(FVector(0.0, 0.0, FreqOpenHopperBarge::HoldFloorZCm + 12.0)).Z
		: 157.45;
}

double UFreqHarborScriptedTransferComponent::ReceiverSurfaceZ(const FVector& Target) const
{
	using namespace FreqSC1Bite;
	if (!Receiver.IsValid()) return 179.2;
	double FloorMin = 0.0, Surface = 0.0;
	if (!Receiver->GetHoldPlaneHeightRangeAt(FVector(Target.X, Target.Y, 0.0), FVector2D(FootprintU, FootprintV),
		AFrequencyHarborEmptyBargeActor::HoldFloorLocalZCm(), FloorMin, Surface))
		Surface = Receiver->GetHoldFloorSurfaceWorldZ() + 12.0;
	// Anything already resting under the claw footprint (an earlier pile's edge) raises the surface.
	const double C = FMath::Cos(FMath::DegreesToRadians(TargetYaw)), S = FMath::Sin(FMath::DegreesToRadians(TargetYaw));
	if (Source.IsValid())
		for (UPrimitiveComponent* Body : Source->GetCargoUnits())
		{
			if (!Body || Body->GetAttachParent() || !Receiver->IsInsideReceiverHold(Body->Bounds.Origin)) continue;
			bool bActive = false;
			for (const FBodySnapshot& A : Active) if (A.Body.Get() == Body) { bActive = true; break; }
			if (bActive) continue;
			const FBox B = Body->Bounds.GetBox();
			const FVector D = B.GetCenter() - Target;
			const double U = FMath::Abs(D.X * C + D.Y * S), V = FMath::Abs(-D.X * S + D.Y * C);
			const double R = FMath::Max(B.GetExtent().X, B.GetExtent().Y);
			if (U <= FootprintU + R && V <= FootprintV + R) Surface = FMath::Max(Surface, B.Max.Z);
		}
	return Surface;
}

bool UFreqHarborScriptedTransferComponent::BitePlacementInHold(const FVector2D& Centre, double YawDeg) const
{
	using namespace FreqSC1Bite;
	if (!Source.IsValid()) return false;
	const FTransform Hull = Source->GetHullTransform();
	const double C = FMath::Cos(FMath::DegreesToRadians(YawDeg)), S = FMath::Sin(FMath::DegreesToRadians(YawDeg));
	const double Z = Hull.GetLocation().Z + 400.0;
	for (const double SU : { -FootprintU, FootprintU })
		for (const double SV : { -FootprintV, FootprintV })
		{
			const FVector L = Hull.InverseTransformPosition(FVector(Centre.X + SU * C - SV * S, Centre.Y + SU * S + SV * C, Z));
			if (FMath::Abs(L.X) > FreqOpenHopperBarge::HoldLengthCm * 0.5 - 15.0
				|| FMath::Abs(L.Y) > FreqOpenHopperBarge::HoldWidthCm * 0.5 - 15.0) return false;
		}
	return true;
}


bool UFreqHarborScriptedTransferComponent::ComputeBite(const FScriptedTransferEntry& Entry, FBite& Out, FString& OutWhy) const
{
    Out=FBite();Out.Centre=FVector2D(Entry.PickupAnchorCm);Out.YawDeg=Entry.ClawYawDeg;
    if(!Source.IsValid() || !Crane.IsValid()){OutWhy=TEXT("source or grab unavailable");return false;}
    if(!BitePlacementInHold(Out.Centre,Out.YawDeg)){OutWhy=TEXT("fixed pickup footprint is outside the source hold");return false;}
    const FTransform Frame(FRotator(0.,Out.YawDeg,0.),FVector(Out.Centre.X,Out.Centre.Y,0.));
    double Surface=-SC1Big;
    // One fixed position from the existing twelve-entry plan. Read the highest
    // live grain under its open footprint; never compare alternative spots.
    for(UPrimitiveComponent* Body:Source->GetCargoUnits())
    {
        if(!Body)continue;
        const FVector P=Frame.InverseTransformPosition(Body->Bounds.Origin);
        const double R=Body->Bounds.BoxExtent.GetMax();
        if(FMath::Abs(P.X)>FreqSC1Bite::FootprintU+R || FMath::Abs(P.Y)>FreqSC1Bite::FootprintV+R)continue;
        if(!IsCargoAvailable(Body))continue;
        Surface=FMath::Max(Surface,Body->Bounds.GetBox().Max.Z);++Out.Candidates;
    }
    if(!Out.Candidates){OutWhy=TEXT("no source grain remains at the fixed pickup position");return false;}
    Out.SurfaceZ=Out.LipSurfaceZ=Surface;
    Out.OpenFloorZ=SourceFloorTopZ();
    const double LowestHinge=AFreqHarborScriptedCraneActor::ScoopAnchorZ(Out.OpenFloorZ,0.)
        +AFreqHarborScriptedCraneActor::AnchorBelowHinge();
    Out.HingeZ=FMath::Max(LowestHinge,Surface-Bowl.WorkingRimTop);
    // This height only positions the grab. The unchanged closed-load tests
    // qualify actual captured mass and fullness after the native bite and rise.
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 fixed pickup: transfer=%s centre=[%.1f,%.1f] yaw=%.1f surface=%.2f hinge=%.2f grains_under_footprint=%d no_spot_search=true"),
        *Entry.TransferId.ToString(),Out.Centre.X,Out.Centre.Y,Out.YawDeg,Surface,Out.HingeZ,Out.Candidates);
    return true;
}

bool UFreqHarborScriptedTransferComponent::VerifyBiteUnchanged(FString& OutWhy) const
{
	if (!Crane.IsValid() || !Crane->IsJawCollisionEnabled()) { OutWhy = TEXT("jaw blocking is disabled"); return false; }
	return true;
}

double UFreqHarborScriptedTransferComponent::LimitSourceDescent(double DesiredZ,double DeltaSeconds) const
{
    const double Z=CurrentAnchor().Z;
    return FMath::Max(DesiredZ,Z-(Z>700.?300.:60.)*DeltaSeconds);
}

bool UFreqHarborScriptedTransferComponent::HasMeasuredBiteContact(double DeltaSeconds)
{
    // The open-jaw hold deliberately keeps the jaws at 66 degrees during
    // descent. It must not mask real blocking contacts with source grains.
    bool bResisting=false;
    if (Crane.IsValid() && Crane->ArePhysicsJawsReady() && GetWorld())
    {
        const double Now=GetWorld()->GetTimeSeconds();
        for (const auto& Contact:JawContacts)
        {
            const double Age=Now-Contact.Value;
            if (Age>=0. && Age<=2.*DeltaSeconds) { bResisting=true; break; }
        }
    }
    BiteReactionSeconds=bResisting?BiteReactionSeconds+DeltaSeconds:0.;
    if (BiteReactionSeconds<.2) return false;
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 measured native bite: anchor=%s jaw_contacts=%d %s"),*CurrentAnchor().ToCompactString(),JawContacts.Num(),*Crane->DescribeJawPhysics());
    return true;
}

void UFreqHarborScriptedTransferComponent::RecordJawContact(UPrimitiveComponent* Body)
{
	if (Body && (State == EScriptedTransferState::SelectingLoad || State == EScriptedTransferState::ClosingAndCapturing)
		&& IsCargoAvailable(Body)) JawContacts.Add(Body->GetFName(),GetWorld()->GetTimeSeconds());
}

void UFreqHarborScriptedTransferComponent::RecordAcquisitionGeometry(const FString& Stage)
{
    // One read-only snapshot per stage/attempt, from the completed physics step.
    // This records the remaining pile, including originals outside the scoop;
    // it does not move bodies or substitute a prediction for acquisition.
    if (!FParse::Param(FCommandLine::Get(),TEXT("SC1AcquisitionGeometry"))
        || !Crane.IsValid() || !Source.IsValid() || LedgerPath.IsEmpty()
        || AcquisitionGeometryStages.Contains(Stage)) return;
    AcquisitionGeometryStages.Add(Stage);
    const auto VectorJson=[](const FVector& V)
    {
        TArray<TSharedPtr<FJsonValue>> A;
        for (double X:{V.X,V.Y,V.Z}) A.Add(MakeShared<FJsonValueNumber>(X));
        return A;
    };
    const auto TransformJson=[&](const FTransform& T)
    {
        TSharedRef<FJsonObject> O=MakeShared<FJsonObject>();
        O->SetArrayField(TEXT("positionCm"),VectorJson(T.GetLocation()));
        O->SetArrayField(TEXT("rotationDegrees"),VectorJson(T.Rotator().Euler()));
        O->SetArrayField(TEXT("scale"),VectorJson(T.GetScale3D()));
        return O;
    };
    const auto CookedHullsJson=[&](UPrimitiveComponent* Body)
    {
        TArray<TSharedPtr<FJsonValue>> Hulls;
        if (const UBodySetup* Setup=Body->GetBodySetup()) for (const FKConvexElem& Element:Setup->AggGeom.ConvexElems)
        {
            const auto& Convex=Element.GetChaosConvexMesh();
            if (!Convex) continue;
            TArray<TSharedPtr<FJsonValue>> Points;
            const FTransform World=Element.GetTransform()*Body->GetComponentTransform();
            for (int32 I=0;I<Convex->NumVertices();++I)
                Points.Add(MakeShared<FJsonValueArray>(VectorJson(World.TransformPosition(FVector(Convex->GetVertex(I))))));
            Hulls.Add(MakeShared<FJsonValueArray>(Points));
        }
        return Hulls;
    };
    TSharedRef<FJsonObject> D=MakeShared<FJsonObject>();
    D->SetStringField(TEXT("runId"),RunId);
    D->SetStringField(TEXT("stage"),Stage);
    D->SetStringField(TEXT("transfer"),Plan.IsValidIndex(CurrentEntry)?Plan[CurrentEntry].TransferId.ToString():TEXT("fixture"));
    D->SetNumberField(TEXT("attempt"),Records.IsValidIndex(CurrentRecordIndex)?Records[CurrentRecordIndex].AttemptIndex:0);
    D->SetNumberField(TEXT("worldSeconds"),GetWorld()->GetTimeSeconds());
    D->SetNumberField(TEXT("stateSeconds"),StateSeconds);
    D->SetNumberField(TEXT("floorTopZ"),SourceFloorTopZ());
    D->SetNumberField(TEXT("closureAnchorZ"),ClosureAnchorZ);
    D->SetNumberField(TEXT("sourceClearanceCm"),ClosedSourceClearanceCm);
    D->SetArrayField(TEXT("commandedAnchorCm"),VectorJson(CurrentAnchor()));
    D->SetObjectField(TEXT("bowlFrame"),TransformJson(Crane->GetClosedBowlTransform()));
    const FVector2D Angles=Crane->GetPhysicsJawAngles();
    D->SetArrayField(TEXT("jawAnglesDegrees"),VectorJson(FVector(Angles.X,Angles.Y,0)));
    D->SetStringField(TEXT("recentJawContacts"),Crane->DescribeJawPhysics());
    TArray<TSharedPtr<FJsonValue>> Bodies,Parts;
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    for (UPrimitiveComponent* B:Source->GetCargoUnits())
    {
        if (!B) continue;
        const FVector P=Hinge.InverseTransformPosition(B->Bounds.Origin);
        if (FMath::Abs(P.X)>800. || FMath::Abs(P.Y)>650.) continue;
        TSharedRef<FJsonObject> O=TransformJson(B->GetComponentTransform());
        O->SetArrayField(TEXT("worldCookedConvexHullsCm"),CookedHullsJson(B));
        O->SetStringField(TEXT("id"),B->GetName());
        O->SetBoolField(TEXT("available"),IsCargoAvailable(B));
        O->SetBoolField(TEXT("jawContactDuringBite"),JawContacts.Contains(B->GetFName()));
        O->SetBoolField(TEXT("simulating"),B->IsSimulatingPhysics());
        O->SetBoolField(TEXT("awake"),B->BodyInstance.IsInstanceAwake());
        O->SetBoolField(TEXT("gravity"),B->IsGravityEnabled());
        O->SetNumberField(TEXT("collision"),int32(B->GetCollisionEnabled()));
        O->SetNumberField(TEXT("massKg"),B->GetMass());
        O->SetArrayField(TEXT("velocityCmS"),VectorJson(B->GetPhysicsLinearVelocity()));
        FreqSC1Load::FParcelShape Shape;
        if (ParcelShapeOf(B,Shape))
        {
            O->SetNumberField(TEXT("solidCm3"),Shape.SolidCm3);
            TArray<TSharedPtr<FJsonValue>> Vertices;
            for (const FVector& V:Shape.HullPoints)
                Vertices.Add(MakeShared<FJsonValueArray>(VectorJson(B->GetComponentTransform().TransformPosition(V))));
            O->SetArrayField(TEXT("worldHullCm"),Vertices);
        }
        Bodies.Add(MakeShared<FJsonValueObject>(O));
    }
    TArray<UPrimitiveComponent*> Components; Crane->GetComponents(Components);
    for (UPrimitiveComponent* B:Components)
    {
        if (!B || (!B->GetName().StartsWith(TEXT("Jaw")) && !B->GetName().StartsWith(TEXT("Grab")))) continue;
        TSharedRef<FJsonObject> O=TransformJson(B->GetComponentTransform());
        O->SetArrayField(TEXT("worldCookedConvexHullsCm"),CookedHullsJson(B));
        O->SetStringField(TEXT("component"),B->GetName());
        O->SetNumberField(TEXT("collision"),int32(B->GetCollisionEnabled()));
        O->SetBoolField(TEXT("simulating"),B->IsSimulatingPhysics());
        O->SetBoolField(TEXT("awake"),B->BodyInstance.IsInstanceAwake());
        if (const FBodyInstance* BI=B->GetBodyInstance(); BI && FPhysicsInterface::IsValid(BI->GetPhysicsActor()))
        {
            O->SetObjectField(TEXT("physicsPose"),TransformJson(BI->GetUnrealWorldTransform()));
            O->SetBoolField(TEXT("motionAwareContacts"),BI->GetUseMACD());
            FPhysicsCommand::ExecuteRead(GetWorld()->GetPhysicsScene(),[&]()
            {
                const auto& Particle=BI->GetPhysicsActor()->GetGameThreadAPI();
                O->SetArrayField(TEXT("physicsVelocityCmS"),VectorJson(FVector(Particle.V())));
                TArray<TSharedPtr<FJsonValue>> Margins;
                for (const auto& Shape:Particle.ShapesArray())
                    if (Shape && Shape->GetGeometry()) Margins.Add(MakeShared<FJsonValueNumber>(Shape->GetGeometry()->GetMarginf()));
                O->SetArrayField(TEXT("physicsShapeMarginsCm"),Margins);
            });
        }
        if (const UBoxComponent* Box=Cast<UBoxComponent>(B))
            O->SetArrayField(TEXT("boxHalfExtentCm"),VectorJson(Box->GetUnscaledBoxExtent()));
        TArray<TSharedPtr<FJsonValue>> Hulls;
        if (const UBodySetup* Setup=B->GetBodySetup()) for (const FKConvexElem& E:Setup->AggGeom.ConvexElems)
        {
            TArray<TSharedPtr<FJsonValue>> Vertices;
            const FTransform T=E.GetTransform()*B->GetComponentTransform();
            for (const FVector& V:E.VertexData) Vertices.Add(MakeShared<FJsonValueArray>(VectorJson(T.TransformPosition(V))));
            Hulls.Add(MakeShared<FJsonValueArray>(Vertices));
        }
        O->SetArrayField(TEXT("worldConvexHullsCm"),Hulls);
        Parts.Add(MakeShared<FJsonValueObject>(O));
    }
    D->SetArrayField(TEXT("originals"),Bodies);
    D->SetArrayField(TEXT("grabParts"),Parts);
    FString Json;
    FJsonSerializer::Serialize(D,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json));
    FFileHelper::SaveStringToFile(Json+TEXT("\n"),*(LedgerPath+TEXT(".acquisition.jsonl")),
        FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,&IFileManager::Get(),FILEWRITE_Append);
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 acquisition geometry: stage=%s originals=%d parts=%d path=%s.acquisition.jsonl"),
        *Stage,Bodies.Num(),Parts.Num(),*LedgerPath);
}

void UFreqHarborScriptedTransferComponent::OnCargoContact(UPrimitiveComponent* HitComp, AActor*, UPrimitiveComponent* OtherComp,
	FVector, const FHitResult&)
{
	if (State != EScriptedTransferState::SelectingLoad && State != EScriptedTransferState::ClosingAndCapturing) return;
	if (!IsCargoAvailable(HitComp) || !IsCargoAvailable(OtherComp)) return;
    CSV_SCOPED_TIMING_STAT(FreqSC1,ContactGraph);
    const uint32 AId=HitComp->GetUniqueID(),BId=OtherComp->GetUniqueID();
    const uint64 Key=(uint64(FMath::Min(AId,BId))<<32)|uint64(FMath::Max(AId,BId));
    const double Now=GetWorld()->GetTimeSeconds();
    if (const int32* Index=CargoContactIndices.Find(Key)) { CargoContacts[*Index].Time=Now; return; }
    const int32 Index=CargoContacts.Add({HitComp->GetFName(),OtherComp->GetFName(),Now});
    CargoContactIndices.Add(Key,Index);
}

bool UFreqHarborScriptedTransferComponent::IsOriginalAtRest(const UPrimitiveComponent* Body,FString& OutWhy) const
{
    if (!Body) { OutWhy=TEXT("original body is missing"); return false; }
    if (!Body->IsSimulatingPhysics() || !Body->IsGravityEnabled() || Body->GetAttachParent()
        || Body->GetCollisionEnabled()!=ECollisionEnabled::QueryAndPhysics)
    {
        OutWhy=FString::Printf(TEXT("%s invalid physics state: simulate=%d gravity=%d parent=%s collision=%d"),
            *Body->GetName(),Body->IsSimulatingPhysics(),Body->IsGravityEnabled(),*GetNameSafe(Body->GetAttachParent()),int32(Body->GetCollisionEnabled()));
        return false;
    }
    // Judge rest from the body's actual motion, averaged over RestMotionWindowS, against the unchanged limits. The
    // instantaneous solver velocity of a squeezed but stationary original flickers above them; until a body has a
    // window of samples, that instantaneous velocity is used.
    double Speed=Body->GetPhysicsLinearVelocity().Size(), Spin=Body->GetPhysicsAngularVelocityInDegrees().Size();
    if (const UWorld* World=GetWorld())
    {
        const double Now=World->GetTimeSeconds();
        const FTransform T=Body->GetComponentTransform();
        FRestSample& S=RestSamples.FindOrAdd(Body);
        if (S.Time>=0. && Now-S.Time>2.) S=FRestSample(); // stale history: start again
        if (S.Time<0.) { S.Pos=T.GetLocation(); S.Rot=T.GetRotation(); S.Time=S.First=Now; }
        else if (Now>S.Time)
        {
            const double Dt=Now-S.Time, Alpha=FMath::Min(1.,Dt/RestMotionWindowS);
            const FVector V=(T.GetLocation()-S.Pos)/Dt;
            const FQuat Delta=(T.GetRotation()*S.Rot.Inverse()).GetNormalized();
            const double Angle=Delta.GetAngle();
            const FVector W=Delta.GetRotationAxis()*FMath::RadiansToDegrees(Angle>PI?Angle-2.*PI:Angle)/Dt;
            S.Vel+=Alpha*(V-S.Vel); S.Spin+=Alpha*(W-S.Spin);
            S.Pos=T.GetLocation(); S.Rot=T.GetRotation(); S.Time=Now;
        }
        if (Now-S.First>=RestMotionWindowS) { Speed=S.Vel.Size(); Spin=S.Spin.Size(); }
    }
    if (Speed>StableSpeed || Spin>StableSpin)
    {
        OutWhy=FString::Printf(TEXT("%s still settling: linear=%.3f/%.3f cm/s angular=%.3f/%.3f deg/s (measured motion over %.2f s)"),*Body->GetName(),Speed,StableSpeed,Spin,StableSpin,RestMotionWindowS);
        return false;
    }
    OutWhy.Reset(); return true;
}

void UFreqHarborScriptedTransferComponent::WriteSettlingDiagnostic(UPrimitiveComponent* Body, const FString& Why) const
{
    // Read-only, bounded contact evidence. Never alter a body or an acquisition gate.
    if (!Body || !Crane.IsValid() || !GetWorld() || LedgerPath.IsEmpty()
        || GetWorld()->GetTimeSeconds() < NextSettlingDiagnosticSeconds || SettlingDiagnosticSamples >= 64) return;
    NextSettlingDiagnosticSeconds = GetWorld()->GetTimeSeconds() + 1.;
    ++SettlingDiagnosticSamples;
    const auto VectorJson = [](const FVector& V)
    {
        TArray<TSharedPtr<FJsonValue>> A;
        A.Add(MakeShared<FJsonValueNumber>(V.X)); A.Add(MakeShared<FJsonValueNumber>(V.Y)); A.Add(MakeShared<FJsonValueNumber>(V.Z));
        return A;
    };
    const FTransform Hinge = Crane->GetClosedBowlTransform();
    TSharedRef<FJsonObject> Snapshot = MakeShared<FJsonObject>();
    Snapshot->SetStringField(TEXT("runId"), RunId);
    Snapshot->SetStringField(TEXT("cargoId"), Body->GetName());
    Snapshot->SetStringField(TEXT("why"), Why);
    Snapshot->SetNumberField(TEXT("worldSeconds"), GetWorld()->GetTimeSeconds());
    Snapshot->SetNumberField(TEXT("stateSeconds"), StateSeconds);
    Snapshot->SetNumberField(TEXT("latchedSeconds"), LatchedSettleSeconds);
    Snapshot->SetNumberField(TEXT("sourceClearanceCm"), ClosedSourceClearanceCm);
    Snapshot->SetArrayField(TEXT("commandedAnchorCm"), VectorJson(FVector(CurrentAnchor().X, CurrentAnchor().Y, ClosureAnchorZ + ClosedSourceClearanceCm)));
    Snapshot->SetArrayField(TEXT("actualHingeCm"), VectorJson(Hinge.GetLocation()));
    Snapshot->SetArrayField(TEXT("bodyPositionCm"), VectorJson(Body->GetComponentLocation()));
    Snapshot->SetArrayField(TEXT("linearVelocityCmS"), VectorJson(Body->GetPhysicsLinearVelocity()));
    Snapshot->SetArrayField(TEXT("angularVelocityDegS"), VectorJson(Body->GetPhysicsAngularVelocityInDegrees()));
    Snapshot->SetNumberField(TEXT("massKg"), Body->GetMass());
    Snapshot->SetBoolField(TEXT("simulating"), Body->IsSimulatingPhysics());
    Snapshot->SetBoolField(TEXT("gravity"), Body->IsGravityEnabled());
    Snapshot->SetNumberField(TEXT("collisionEnabled"), int32(Body->GetCollisionEnabled()));
    Snapshot->SetStringField(TEXT("parent"), GetNameSafe(Body->GetAttachParent()));
    Snapshot->SetStringField(TEXT("jawState"), Crane->DescribeJawPhysics());
    Snapshot->SetStringField(TEXT("nativeHeadContact"),Source.IsValid()?Source->DescribeNativeHeadContact(Body):TEXT("no source"));
    double SolverMinZ=0.,SolverNegMaxZ=0.,ActualMargin=0.;
    FTransform InvertedHinge=Hinge;
    InvertedHinge.SetRotation(Hinge.GetRotation()*FQuat(FVector::ForwardVector,PI));
    if (SC1SolverMinimumZ(Body,Hinge,SolverMinZ,&ActualMargin)
        && SC1SolverMinimumZ(Body,InvertedHinge,SolverNegMaxZ))
    {
        Snapshot->SetNumberField(TEXT("actualCollisionMarginCm"),ActualMargin);
        Snapshot->SetNumberField(TEXT("actualSolverMinHingeZ"),SolverMinZ);
        Snapshot->SetNumberField(TEXT("actualSolverMaxHingeZ"),-SolverNegMaxZ);
    }
    TArray<TSharedPtr<FJsonValue>> Vertices, Contacts, Jaws;
    const UBodySetup* Setup = Body->GetBodySetup();
    if (Setup) for (const FKConvexElem& Elem : Setup->AggGeom.ConvexElems)
    {
        const FTransform Pose = Elem.GetTransform() * Body->GetComponentTransform();
        for (const FVector& V : Elem.VertexData)
            Vertices.Add(MakeShared<FJsonValueArray>(VectorJson(Hinge.InverseTransformPosition(Pose.TransformPosition(V)))));
        const auto& Convex = Elem.GetChaosConvexMesh();
        if (!Convex) continue;
        for (const FVector Direction : {FVector(0,0,-1), FVector(0,0,1), FVector(1,0,0), FVector(-1,0,0), FVector(0,1,0), FVector(0,-1,0)})
        {
            FCollisionQueryParams Params(SCENE_QUERY_STAT(SC1SettlingDiagnostic), false);
            Params.AddIgnoredComponent(Body); Params.bFindInitialOverlaps = true;
            for (int32 Pass = 0; Pass < 8; ++Pass)
            {
                TArray<FHitResult> Hits;
                FGenericPhysicsInterface::GeomSweepMulti<FPhysicsGeometry>(GetWorld(), *Convex, Pose.GetRotation(), Hits,
                    Pose.GetLocation(), Pose.GetLocation() + Direction * 2.5, ECC_Visibility, Params, FCollisionResponseParams::DefaultResponseParam);
                bool bAdded = false;
                for (const FHitResult& Hit : Hits)
                {
                    UPrimitiveComponent* Other = Hit.GetComponent(); if (!Other) continue;
                    Params.AddIgnoredComponent(Other); bAdded = true;
                    TSharedRef<FJsonObject> Contact = MakeShared<FJsonObject>();
                    Contact->SetStringField(TEXT("component"), Other->GetName());
                    Contact->SetStringField(TEXT("owner"), GetNameSafe(Other->GetOwner()));
                    Contact->SetBoolField(TEXT("initialPenetration"), Hit.bStartPenetrating);
                    Contact->SetNumberField(TEXT("depthCm"), Hit.PenetrationDepth);
                    Contact->SetNumberField(TEXT("distanceCm"), Hit.Distance);
                    Contact->SetArrayField(TEXT("normal"), VectorJson(Hit.ImpactNormal));
                    Contact->SetArrayField(TEXT("pointCm"), VectorJson(Hit.ImpactPoint));
                    Contact->SetArrayField(TEXT("direction"), VectorJson(Direction));
                    Contacts.Add(MakeShared<FJsonValueObject>(Contact));
                }
                if (!bAdded) break;
            }
        }
    }
    TArray<UPrimitiveComponent*> Parts; Crane->GetComponents(Parts);
    for (UPrimitiveComponent* Part : Parts) if (Part && Part->IsSimulatingPhysics())
    {
        TSharedRef<FJsonObject> Jaw = MakeShared<FJsonObject>();
        Jaw->SetStringField(TEXT("component"), Part->GetName());
        Jaw->SetArrayField(TEXT("positionCm"), VectorJson(Part->GetComponentLocation()));
        Jaw->SetArrayField(TEXT("linearVelocityCmS"), VectorJson(Part->GetPhysicsLinearVelocity()));
        Jaw->SetArrayField(TEXT("angularVelocityDegS"), VectorJson(Part->GetPhysicsAngularVelocityInDegrees()));
        Jaws.Add(MakeShared<FJsonValueObject>(Jaw));
    }
    Snapshot->SetArrayField(TEXT("cookedHullInHingeCm"), Vertices);
    Snapshot->SetArrayField(TEXT("contactProbes"), Contacts);
    Snapshot->SetArrayField(TEXT("physicalJaws"), Jaws);
    FString Json;
    FJsonSerializer::Serialize(Snapshot, TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json));
    FFileHelper::SaveStringToFile(Json + TEXT("\n"), *(LedgerPath + TEXT(".settling.jsonl")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
        &IFileManager::Get(), FILEWRITE_Append);
}

bool UFreqHarborScriptedTransferComponent::IsClosedLoadSettled(FString& OutWhy) const
{
    // The central head underside is not a ceiling across the entire bowl.
    // A supported heap may rise beside it up to the measured head top. Final
    // acquisition still rejects intersection with every real head/jaw solid.
    CSV_SCOPED_TIMING_STAT(FreqSC1,MaterialSettling);
    using namespace FreqSC1Load;
    if (!Crane.IsValid() || !Source.IsValid()) { OutWhy=TEXT("crane or source missing"); return false; }
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    FBowl Physical=Bowl; Physical.Radius=260.; Physical.HalfV=162.; Physical.CollisionPanelDegrees=4.;
    Physical.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;; Physical.EndPlateOuterHalfV=167.; Physical.CuttingFaceHalfU=110.; Physical.CuttingTipDrop=267.; Physical.EndPlateBevelU=20.;
    int32 Enclosed=0;
    for (UPrimitiveComponent* Body:Source->GetCargoUnits())
    {
        if (!Body || DeliveredCargo.Contains(Body->GetFName()) || Body->GetAttachParent()==Crane->GetCarryAnchor()
            || (!Body->IsSimulatingPhysics() && !Source->IsCargoHeldAtRest(Body))) continue;
        const FVector P=Hinge.InverseTransformPosition(Body->Bounds.Origin);
        if (FMath::Abs(P.X)>450. || FMath::Abs(P.Y)>300. || FMath::Abs(P.Z)>450.) continue;
        FParcelShape Shape; if (!ParcelShapeOf(Body,Shape)) { OutWhy=Body->GetName()+TEXT(" has no cooked hull"); return false; }
        FObservedHull H; H.SolidCm3=Shape.SolidCm3;
        for (const FVector& V:Shape.HullPoints) H.Points.Add(Hinge.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(V)));
        if (!HullInsideBowlWithinSteelSkin(Physical,H)) continue; // final acquisition still rejects any straddling body
        ++Enclosed;
        if (!IsOriginalAtRest(Body,OutWhy))
        {
            WriteSettlingDiagnostic(Body, OutWhy);
            return false;
        }
    }
    if (!Enclosed) { OutWhy=TEXT("no enclosed originals"); return false; }
    OutWhy.Reset(); return true;
}

bool UFreqHarborScriptedTransferComponent::HasClosedSourceContact(FString* OutWhy) const
{
    CSV_SCOPED_TIMING_STAT(FreqSC1,SourceClearance);
    using namespace FreqSC1Load;
    if (!Crane.IsValid() || !Source.IsValid()) return true;
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    FBowl Physical=Bowl; Physical.Radius=260.; Physical.HalfV=162.; Physical.CollisionPanelDegrees=4.;
    Physical.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;; Physical.EndPlateOuterHalfV=167.; Physical.CuttingFaceHalfU=110.; Physical.CuttingTipDrop=267.; Physical.EndPlateBevelU=20.;
    for (UPrimitiveComponent* Body:Source->GetCargoUnits())
    {
        if (!IsCargoAvailable(Body)) continue;
        const FVector C=Hinge.InverseTransformPosition(Body->Bounds.Origin);
        if (FMath::Abs(C.X)>450. || FMath::Abs(C.Y)>300. || FMath::Abs(C.Z)>450.) continue;
        FParcelShape Shape; if (!ParcelShapeOf(Body,Shape)) return true;
        FObservedHull H; H.SolidCm3=Shape.SolidCm3; FBox Bounds(ForceInit);
        for (const FVector& V:Shape.HullPoints)
        {
            const FVector P=Hinge.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(V));
            H.Points.Add(P); Bounds+=P;
        }
        if (HullInsideBowlWithinSteelSkin(Physical,H)) continue;
        // Clear the whole external bowl above the unacquired pile. The earlier
        // interior-only query missed source contact against the outside shell.
        // Use the closed grab's actual 267 cm radius and 172 cm outer half-width,
        // with 5 cm free clearance; never change the acquisition boundary itself.
        FString ContactPart;
        // Bounds only select narrow-phase candidates. Their empty corners are
        // not grab material and must not make the source-clearance decision.
        if (Bounds.Min.X<272. && Bounds.Max.X>-272. && Bounds.Min.Y<205. && Bounds.Max.Y>-205.
            && Bounds.Max.Z>-272. && Crane->HasPhysicalGrabContact(Body,5.,&ContactPart))
        {
            if (OutWhy) *OutWhy=FString::Printf(TEXT("external original %s contact=%s hull_min=%s hull_max=%s speed=%.3f cm/s"),
                *Body->GetName(),*ContactPart,*Bounds.Min.ToCompactString(),*Bounds.Max.ToCompactString(),Body->GetPhysicsLinearVelocity().Size());
            return true;
        }
    }
    return false;
}

bool UFreqHarborScriptedTransferComponent::MeasureClosingObstruction(const UPrimitiveComponent* Body,double& WorldTopZ) const
{
    using namespace FreqSC1Load;
    if (!Crane.IsValid() || !IsCargoAvailable(Body)) return false;
    FParcelShape Shape; if (!ParcelShapeOf(Body,Shape)) return false;
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    FBowl Physical=Bowl; Physical.Radius=260.; Physical.HalfV=162.; Physical.CollisionPanelDegrees=4.;
    Physical.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;
    Physical.EndPlateOuterHalfV=167.; Physical.CuttingFaceHalfU=110.; Physical.CuttingTipDrop=267.; Physical.EndPlateBevelU=20.;
    FObservedHull H; H.SolidCm3=Shape.SolidCm3; WorldTopZ=-TNumericLimits<double>::Max();
    for (const FVector& V:Shape.HullPoints)
    {
        const FVector W=Body->GetComponentTransform().TransformPosition(V);
        H.Points.Add(Hinge.InverseTransformPosition(W)); WorldTopZ=FMath::Max(WorldTopZ,W.Z);
    }
    // The closed-envelope test is unchanged. A wholly enclosed original is
    // charge, not an obstruction to discard; only a crossing original qualifies.
    return !H.Points.IsEmpty() && !HullInsideBowlWithinSteelSkin(Physical,H);
}

namespace FreqSC1Seam
{
    // Lip-seam fix (2026-11-02). T04, T07 and T06 failed after the rise with a grain pinched where the closed cutting
    // lips meet (radial_outside 8.1-9.2 cm against the 7 cm limit, 11.9 cm inside the lip steel): the lips trapped it
    // while closing. The last degrees now close slowly so the seam squeezes grain out, and a grain the lift check would
    // find pinched is released in the bed by reopening the lips a few degrees and closing them slowly again. Jaw motion
    // only: no grain pose, velocity, limit or gate changes.
    // Targeted re-grips (project owner, 2026-11-03): a re-grip is spent only on grain stuck between the lips - down at
    // the seam and failing the lift check's own containment by at most 12 cm - and repeats while any remains, at most
    // three times. Every lift-check seam fault on record was 7.8-9.2 cm; the 12-16 cm seam grains the first-found probe
    // named stayed in the bed, and T05 of SC1-20261103T090610Z-11495A3F spent both re-grips on one of those and on an
    // end-plate grain while a 7.8 cm grain rode the lift.
    constexpr double SlowFromJawDeg = 3.0, SlowCloseSeconds = 4.0, ClosedSettleSeconds = 0.5;
    constexpr double ReleaseJawDeg = 4.0, ReleaseSeconds = 0.6, ReleaseHoldSeconds = 0.4;
    constexpr int32 MaxRegrips = 3;
    constexpr double LipSeamReachCm = 20.0, LipBottomZCm = -240.0, LipStuckMaxCm = 12.0;
}

namespace FreqSC1Speed
{
    // Grab speed-up (project owner approved 2026-11-03: every transfer 120 s or less, start to delivered, zero faults). Only
    // how long each scripted motion takes changes. Gates, wall allowances, the 1.71 cm steel skin, grain size and the 60 Hz
    // step do not. The authored setup values stay in the setup file; these settings apply at the point of use and can be
    // changed live for verification.
    // Defaults measured live in SC1-20261103T223926Z-193E68C1 (T08-T10: 96, 113 and 130 s; every load full, no fault).
    TAutoConsoleVariable<float> CVarCloseSeconds(TEXT("freq.SC1.Speed.CloseSeconds"), 2.2f,
        TEXT("Main jaw close (open to 3 deg), simulated seconds; 0 keeps the setup's closeCapture (12 s)."), ECVF_Default);
    TAutoConsoleVariable<float> CVarSlowCloseSeconds(TEXT("freq.SC1.Speed.SlowCloseSeconds"), 1.1f,
        TEXT("Last 3 deg of every close, simulated seconds (was 4)."), ECVF_Default);
    TAutoConsoleVariable<float> CVarClosedSettleSeconds(TEXT("freq.SC1.Speed.ClosedSettleSeconds"), .15f,
        TEXT("Closed grab held in the bed before the seam probe, simulated seconds (was 0.5)."), ECVF_Default);
    TAutoConsoleVariable<float> CVarRegripScale(TEXT("freq.SC1.Speed.RegripScale"), .3f,
        TEXT("Scale on a re-grip's 4 deg reopen and hold times (1 = 0.6 s and 0.4 s)."), ECVF_Default);
    TAutoConsoleVariable<int32> CVarRegripEndWall(TEXT("freq.SC1.Speed.RegripEndWall"), 0,
        TEXT("1 also re-grips for grain crossing only the end walls at the seam bottom (was 1). 0 re-grips only for grain past the curved side wall: T06 of SC1-20261103T211130Z-EFC965C8 lifted with two end-wall grains still there and passed the unchanged lift check."), ECVF_Default);
    TAutoConsoleVariable<float> CVarMotionScale(TEXT("freq.SC1.Speed.MotionScale"), .35f,
        TEXT("Scale on the crane's travel, descent, rise, loaded settle, lowering, opening and return times (1 = setup values; 0.1-1)."), ECVF_Default);
    TAutoConsoleVariable<float> CVarRegripCloseSeconds(TEXT("freq.SC1.Speed.RegripCloseSeconds"), .6f,
        TEXT("A re-grip's re-close from 4 deg to closed, simulated seconds (was the 4 s slow close)."), ECVF_Default);
    // T07 of SC1-20261103T231529Z-E87AFBE8: ended at 0.4 s, a grain still landing sat 0.001 cm into the receiver floor on the
    // next frame and the unchanged delivery check faulted. 1 s held for all 24 transfers of the tuning runs.
    TAutoConsoleVariable<float> CVarMinDischargeSeconds(TEXT("freq.SC1.Speed.MinDischargeSeconds"), 1.f,
        TEXT("Earliest end of the gravity discharge once the load has left the grab and landed, simulated seconds."), ECVF_Default);
    TAutoConsoleVariable<float> CVarScanSeconds(TEXT("freq.SC1.Speed.ScanSeconds"), 1.f,
        TEXT("The drone's LiDAR sweep of the source before each pickup, seconds (scanner default 2)."), ECVF_Default);
    TAutoConsoleVariable<int32> CVarEarlyDischarge(TEXT("freq.SC1.Speed.EarlyDischarge"), 1,
        TEXT("1 ends the gravity discharge as soon as the whole load has left the grab inside the receiving hold; the same delivery check then runs. 0 always waits the full discharge time."), ECVF_Default);
    TAutoConsoleVariable<int32> CVarEvidence(TEXT("freq.SC1.Evidence"), 0,
        TEXT("1 writes the offscreen grab evidence PNGs at each state and every 3 s of closing, opening and release (about 1 s each); 0 off."), ECVF_Default);
    double Close(double Authored) { const double V=CVarCloseSeconds.GetValueOnGameThread(); return V>0.?V:Authored; }
    double Motion(double Seconds) { return Seconds*FMath::Clamp((double)CVarMotionScale.GetValueOnGameThread(),.1,1.); }
    double SlowClose() { return FMath::Max(.1,(double)CVarSlowCloseSeconds.GetValueOnGameThread()); }
    double ClosedSettle() { return FMath::Max(.05,(double)CVarClosedSettleSeconds.GetValueOnGameThread()); }
    double Regrip(double Seconds) { return Seconds*FMath::Clamp((double)CVarRegripScale.GetValueOnGameThread(),.1,1.); }
    double RegripClose() { return FMath::Max(.1,(double)CVarRegripCloseSeconds.GetValueOnGameThread()); }
    double MinDischarge() { return FMath::Max(.1,(double)CVarMinDischargeSeconds.GetValueOnGameThread()); }
    constexpr double DischargeCheckSeconds = .1, GrabClearCm = 10., LandedSpeedCmS = 25.;
    constexpr int32 DischargeClearChecks = 2; // consecutive checks the landed, clear, inside-the-hold state must hold
}

bool UFreqHarborScriptedTransferComponent::FindSeamPinchedGrain(FName& OutGrain, FString& OutWhy, int32& OutStuck)
{
	using namespace FreqSC1Load;
	OutStuck = 0;
	if (!Crane.IsValid() || !Source.IsValid() || !Crane->AreJawsClosed()) return false;
	const FTransform Hinge=Crane->GetClosedBowlTransform();
	FBowl Physical = Bowl; Physical.Radius = 260.0; Physical.HalfV = 162.0; Physical.CollisionPanelDegrees = 4.0; Physical.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;0; Physical.EndPlateOuterHalfV=167.0; Physical.CuttingFaceHalfU=110.; Physical.CuttingTipDrop=267.; Physical.EndPlateBevelU=20.;
	double Worst=-1.e12;
	for (UPrimitiveComponent* Body : Source->GetCargoUnits())
	{
		// The same candidates and hull geometry as ObserveClosedLoad.
		if (!Body || DeliveredCargo.Contains(Body->GetFName()) || Body->GetAttachParent()==Crane->GetCarryAnchor()
			|| (!Body->IsSimulatingPhysics() && !Source->IsCargoHeldAtRest(Body))) continue;
		const FVector LocalCenter = Hinge.InverseTransformPosition(Body->Bounds.Origin);
		if (FMath::Abs(LocalCenter.X) > 450 || FMath::Abs(LocalCenter.Y) > 300 || FMath::Abs(LocalCenter.Z) > 450) continue;
		// Only grain centred inside the grab steel (267 cm shell radius, 167 cm end plates) can be pinched and ride the
		// lift; a bed grain resting under the closed lips (centre ~275 cm, radial_outside 21-23 cm in run
		// SC1-20261102T184843Z-A108B614) stays in the bed and is not a seam pinch.
		if (FMath::Sqrt(FMath::Square(LocalCenter.X)+FMath::Square(FMath::Min(LocalCenter.Z,0.0)))>AFreqHarborScriptedCraneActor::JawCollisionOuterRadius
			|| FMath::Abs(LocalCenter.Y)>AFreqHarborScriptedCraneActor::JawEndPlateCollisionOuterY) continue;
		FParcelShape Shape; if (!ParcelShapeOf(Body,Shape)) continue;
		FObservedHull H; H.SolidCm3 = Shape.SolidCm3;
		int32 Inside = 0; double SeamGap=1.e12, Lowest=1.e12;
		for (const FVector& V : Shape.HullPoints)
		{
			const FVector P = Hinge.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(V)); H.Points.Add(P);
			if (FMath::Abs(P.X)<Physical.Radius && FMath::Abs(P.Y)<Physical.HalfV && P.Z<Physical.WorkingRimTop && P.Z>Physical.FloorZ(P.X)) ++Inside;
			SeamGap=FMath::Min(SeamGap,FMath::Abs(P.X)); Lowest=FMath::Min(Lowest,P.Z);
		}
		// Between the lips: part of the grain within 20 cm of the seam line, at the bottom of the bowl.
		if (SeamGap>FreqSC1Seam::LipSeamReachCm || Lowest>FreqSC1Seam::LipBottomZCm) continue;
		double RadialOutside=-1.e12, EndOutside=-1.e12;
		for (const FVector& V : H.Points)
		{
			RadialOutside=FMath::Max(RadialOutside,FMath::Sqrt(V.X*V.X+FMath::Min(V.Z,0.0)*FMath::Min(V.Z,0.0))-260.0);
			EndOutside=FMath::Max(EndOutside,FMath::Abs(V.Y)-162.0);
		}
		FString Why;
		if (!HullInsideBowlWithinSteelSkin(Physical,H))
		{
			if (Inside == 0 || IsPhysicallyBelowBowl(Body,Hinge,Physical)) continue;
			// Deeper than 12 cm the grain is mostly outside the lips and drops back into the bed.
			if ((RadialOutside<=0.0 && EndOutside<=0.0) || RadialOutside>FreqSC1Seam::LipStuckMaxCm) continue;
			if (RadialOutside<=0.0 && FreqSC1Speed::CVarRegripEndWall.GetValueOnGameThread()==0) continue; // end walls only
			Why=FString::Printf(TEXT("crosses the closed boundary: radial_outside=%.3f cm end_outside=%.3f cm lowest_z=%.2f cm"),RadialOutside,EndOutside,Lowest);
		}
		else
		{
			FString Solid;
			if (!Crane->IntersectsGrabSolids(Body,&Solid)) continue;
			Why=TEXT("intersects the closed grab material: ")+Solid;
		}
		// Every stuck grain counts; the deepest one is named.
		if (++OutStuck==1 || RadialOutside>Worst) { Worst=RadialOutside; OutGrain=Body->GetFName(); OutWhy=Why; }
	}
	return OutStuck>0;
}

bool UFreqHarborScriptedTransferComponent::ObserveClosedLoad(FString& OutWhy)
{
	using namespace FreqSC1Load;
	if (ClosedGrabContacts) UE_LOG(LogTemp,Display,TEXT("FREQ SC1 closed-grab face contacts: visited=%llu corrected=%llu plates=%llu blades=%llu"),
        ClosedGrabContacts->GetVisitedPairs(),ClosedGrabContacts->GetCorrections(),ClosedGrabContacts->GetPlateCorrections(),ClosedGrabContacts->GetBladeCorrections());
    if(ClosedGrabContacts) UE_LOG(LogTemp,Display,TEXT("FREQ SC1 contact decisions: %s"),*ClosedGrabContacts->DescribeReasons());
	if (!Crane.IsValid() || !Source.IsValid() || !Crane->AreJawsClosed() || !Crane->IsJawCollisionEnabled())
		{ OutWhy = TEXT("jaws are not closed and blocking"); return false; }
	const FVector Anchor = CurrentAnchor();
	const FTransform Hinge=Crane->GetClosedBowlTransform();
	FBowl Physical = Bowl; Physical.Radius = 260.0; Physical.HalfV = 162.0; Physical.CollisionPanelDegrees = 4.0; Physical.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;0; Physical.EndPlateOuterHalfV=167.0; Physical.CuttingFaceHalfU=110.; Physical.CuttingTipDrop=267.; Physical.EndPlateBevelU=20.;
	TArray<FObservedHull> Hulls; TArray<UPrimitiveComponent*> Members;
    TArray<FObservedSolid> Solids; const FMatrix BowlFromWorld=Hinge.ToMatrixWithScale().Inverse();
    FString ContainmentFailure;
	TSet<FName> Connected;
	for (UPrimitiveComponent* Body : Source->GetCargoUnits())
	{
		// Membership is the whole-hull bowl test below, wherever the closed grab is, not the source hold's volume (P1.4,
		// 2026-10-28). A stall lift and pinch rise before closure left fixture c15 T02's closed grab 233.6 cm above the cargo:
		// the hold's coaming + 50 cm ceiling dropped 99 of the 121 originals in the closed bowl and the load read 22 (bulk 0.10).
		if (!Body || DeliveredCargo.Contains(Body->GetFName()) || Body->GetAttachParent()==Crane->GetCarryAnchor()
			|| (!Body->IsSimulatingPhysics() && !Source->IsCargoHeldAtRest(Body))) continue;
		const FVector LocalCenter = Hinge.InverseTransformPosition(Body->Bounds.Origin);
		if (FMath::Abs(LocalCenter.X) > 450 || FMath::Abs(LocalCenter.Y) > 300 || FMath::Abs(LocalCenter.Z) > 450) continue;
		FParcelShape Shape; if (!ParcelShapeOf(Body,Shape)) { OutWhy = TEXT("original cargo lacks a cooked hull"); return false; }
		FObservedHull H; H.SolidCm3 = Shape.SolidCm3;
		int32 Inside = 0;
		for (const FVector& V : Shape.HullPoints)
		{
			const FVector P = Hinge.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(V)); H.Points.Add(P);
			if (FMath::Abs(P.X)<Physical.Radius && FMath::Abs(P.Y)<Physical.HalfV && P.Z<Physical.WorkingRimTop && P.Z>Physical.FloorZ(P.X)) ++Inside;
		}
		if (!HullInsideBowlWithinSteelSkin(Physical,H))
		{
            if (IsPhysicallyBelowBowl(Body,Hinge,Physical)) continue;
			if (Inside > 0)
			{
				FBox Bounds(ForceInit); double RadialOutside=-1.e12, EndOutside=-1.e12;
				TArray<TSharedPtr<FJsonValue>> Points;
				for (const FVector& V : H.Points)
				{
					Bounds+=V; RadialOutside=FMath::Max(RadialOutside,FMath::Sqrt(V.X*V.X+FMath::Min(V.Z,0.0)*FMath::Min(V.Z,0.0))-260.0);
					EndOutside=FMath::Max(EndOutside,FMath::Abs(V.Y)-162.0);
					TArray<TSharedPtr<FJsonValue>> XYZ; XYZ.Add(MakeShared<FJsonValueNumber>(V.X)); XYZ.Add(MakeShared<FJsonValueNumber>(V.Y)); XYZ.Add(MakeShared<FJsonValueNumber>(V.Z));
					Points.Add(MakeShared<FJsonValueArray>(XYZ));
				}
				TSharedRef<FJsonObject> D=MakeShared<FJsonObject>(); D->SetStringField(TEXT("cargoId"),Body->GetName());
				D->SetArrayField(TEXT("cookedHullInJawFrameCm"),Points); D->SetNumberField(TEXT("speedCmS"),Body->GetPhysicsLinearVelocity().Size());
				D->SetNumberField(TEXT("jawContacts"),JawContacts.Num()); D->SetNumberField(TEXT("cargoContacts"),CargoContacts.Num());
                D->SetNumberField(TEXT("refreshedJawPairs"),Source->GetSourceJawContactRefreshCount());
                if (const FBodyInstance* BI=Body->GetBodyInstance(); BI && FPhysicsInterface::IsValid(BI->GetPhysicsActor()))
                    FPhysicsCommand::ExecuteRead(GetWorld()->GetPhysicsScene(),[&]()
                    {
                        const auto& Shapes=BI->GetPhysicsActor()->GetGameThreadAPI().ShapesArray();
                        if (Shapes.Num()==1 && Shapes[0] && Shapes[0]->GetGeometry())
                            D->SetNumberField(TEXT("actualCargoCollisionMarginCm"),Shapes[0]->GetGeometry()->GetMarginf());
                    });
                if(ClosedGrabContacts)
                {
                    const FBodyInstance* BI=Body->GetBodyInstance();
                    const int32 Id=BI&&FPhysicsInterface::IsValid(BI->GetPhysicsActor())?BI->GetPhysicsActor()->GetGameThreadAPI().UniqueIdx().Idx:INDEX_NONE;
                    const FString Contact=ClosedGrabContacts->DescribeParticle(Id); D->SetStringField(TEXT("nativeGrabContact"),Contact);
                    if(ContainmentFailure.IsEmpty()) UE_LOG(LogTemp,Warning,TEXT("FREQ SC1 first crossing contact: cargo=%s %s"),*Body->GetName(),*Contact);
                }
                FString Json; FJsonSerializer::Serialize(D,TJsonWriterFactory<>::Create(&Json));
                FFileHelper::SaveStringToFile(Json,*(LedgerPath+TEXT(".containment.json")));
                if(ContainmentFailure.IsEmpty()) FFileHelper::SaveStringToFile(Json,*(LedgerPath+TEXT(".first-containment.json")));
				OutWhy=FString::Printf(TEXT("%s straddles closed boundary: radial_outside=%.3f cm end_outside=%.3f cm rim_outside=%.3f cm hull_min=%s max=%s speed=%.2f"),
					*Body->GetName(),RadialOutside,EndOutside,Bounds.Max.Z-Physical.WorkingRimTop,*Bounds.Min.ToCompactString(),*Bounds.Max.ToCompactString(),Body->GetPhysicsLinearVelocity().Size());
                if (ContainmentFailure.IsEmpty()) ContainmentFailure=OutWhy;
			}
			continue;
		}
        FString Solid;
        if (Crane->IntersectsGrabSolids(Body,&Solid))
        {
            OutWhy=Body->GetName()+TEXT(" intersects the closed grab material: ")+Solid;
            WriteSettlingDiagnostic(Body,OutWhy);
            RecordAcquisitionGeometry(TEXT("solid-failure"));
            if (ContainmentFailure.IsEmpty()) ContainmentFailure=OutWhy;
            continue;
        }
        if (bUseHullPlaneCache)
        {
            // Load-check speed fix (2026-11-03): the grain's cached component-space planes, carried into the bowl frame.
            FObservedSolid C; C.SolidCm3=H.SolidCm3;
            for (const FVector& P : H.Points) C.Box += P;
            const FMatrix BowlFromComponent=Body->GetComponentTransform().ToMatrixWithScale()*BowlFromWorld;
            for (const FPlane& P : ComponentHullPlanes(Body,Shape)) C.Planes.Add(P.TransformBy(BowlFromComponent));
            if (C.Planes.Num() >= 4) Solids.Add(MoveTemp(C));
        }
		Members.Add(Body); Hulls.Add(MoveTemp(H));
		// A direct physical jaw hit must have occurred during this bite.
		if (JawContacts.Contains(Body->GetFName())) Connected.Add(Body->GetFName());
	}
	if (!bUseHullPlaneCache) CurrentBite.Fill = MeasureObservedLoad(Bowl,Hulls);
    else
    {
        CurrentBite.Fill = MeasureObservedSolids(Bowl,Solids,Hulls.Num());
        if (!bHullPlaneFillChecked)
        {
            // Once per run, the direct measurement of the same hulls: the cached planes must give the same fill,
            // otherwise the direct measurement is used from here on.
            bHullPlaneFillChecked=true;
            const FFill Direct=MeasureObservedLoad(Bowl,Hulls);
            const FFill& F=CurrentBite.Fill;
            const bool bSame=Direct.Seated==F.Seated && Direct.Requested==F.Requested
                && FMath::IsNearlyEqual(Direct.SolidM3,F.SolidM3,1.e-9) && FMath::IsNearlyEqual(Direct.CavityM3,F.CavityM3,1.e-9)
                && FMath::IsNearlyEqual(Direct.BulkFill,F.BulkFill,1.e-6) && FMath::IsNearlyEqual(Direct.RimCover,F.RimCover,1.e-9)
                && FMath::IsNearlyEqual(Direct.MeanBelowRimCm,F.MeanBelowRimCm,1.e-4)
                && FMath::IsNearlyEqual(Direct.LowerOccupancy,F.LowerOccupancy,1.e-6)
                && FMath::IsNearlyEqual(Direct.MiddleOccupancy,F.MiddleOccupancy,1.e-6)
                && FMath::IsNearlyEqual(Direct.UpperOccupancy,F.UpperOccupancy,1.e-6);
            UE_LOG(LogTemp,Display,TEXT("FREQ SC1 load-check plane cache: same=%s cached=[%s lower=%.6f middle=%.6f upper=%.6f] direct=[%s lower=%.6f middle=%.6f upper=%.6f]"),
                bSame?TEXT("yes"):TEXT("NO"),*F.ToString(),F.LowerOccupancy,F.MiddleOccupancy,F.UpperOccupancy,
                *Direct.ToString(),Direct.LowerOccupancy,Direct.MiddleOccupancy,Direct.UpperOccupancy);
            if (!bSame) { bUseHullPlaneCache=false; CurrentBite.Fill=Direct; }
        }
    }
    FString PackedWhy;
    bool bPackedFull=Qualifies(FullRef,CurrentBite.Fill,&PackedWhy);
    if (CurrentBite.Fill.SolidM3 < 12.24 || CurrentBite.Fill.BulkFill < .51 || CurrentBite.Fill.RimCover < .35)
    {
        bPackedFull = false;
        PackedWhy = FString::Printf(TEXT("solid %.3f / 12.240 m3, fill %.3f / 0.510, rim %.3f / 0.350"),
            CurrentBite.Fill.SolidM3, CurrentBite.Fill.BulkFill, CurrentBite.Fill.RimCover);
    }
    // Every mode requires the same independent full-load result. A closed or
    // nonempty bowl never qualifies a transfer; retain this gate before carry.
    if (!ContainmentFailure.IsEmpty()) { bPackedFull=false; PackedWhy=ContainmentFailure; }
    CurrentBite.bQualified=bPackedFull;
    OutWhy=bPackedFull ? FString() : PackedWhy;
    FScriptedTransferRecord& Rec=CurrentRecord(); Rec.Fill=CurrentBite.Fill;
    Rec.bQualifiedFull=bPackedFull; Rec.bQualifiedByMethod=bPackedFull;
    Rec.QualifyWhy=PackedWhy;
	UE_LOG(LogTemp,Display,TEXT("FREQ SC1 observed closed load: bodies=%d jaw_contacts=%d cargo_contacts=%d %s lower=%.3f middle=%.3f upper=%.3f full=%s why=%s"),
		Members.Num(),JawContacts.Num(),CargoContacts.Num(),*Rec.Fill.ToString(),Rec.Fill.LowerOccupancy,Rec.Fill.MiddleOccupancy,Rec.Fill.UpperOccupancy,
		Rec.bQualifiedFull?TEXT("yes"):TEXT("no"),*Rec.QualifyWhy);
    if (!CurrentBite.bQualified)
    {
        // These originals passed containment, current support, contact and rest.
        // Keep their identities only for a physical return; no retention activates.
        RejectedSourceLoad.Reset();
        for (UPrimitiveComponent* B:Members)
        {
            FBodySnapshot S; S.Body=B; S.CargoId=B->GetFName(); S.CapturedMassKg=B->GetMass();
            RejectedSourceLoad.Add(S);
        }
        return false;
    }
	Active.Reset(); Rec.CargoIds.Reset(); CurrentBite.Members.Reset();
	for (UPrimitiveComponent* B : Members)
	{
		FBodySnapshot S; S.Body=B; S.CargoId=B->GetFName(); S.bSimulate=B->IsSimulatingPhysics(); S.bGravity=B->IsGravityEnabled();
		S.Collision=B->GetCollisionEnabled(); S.CapturedMassKg=B->GetMass(); Active.Add(S); Rec.CargoIds.Add(S.CargoId.ToString());
		FBiteMember M; M.Body=B; CurrentBite.Members.Add(M);
	}
	return true;
}


bool UFreqHarborScriptedTransferComponent::HasPresentBowlSupport(const TArray<UPrimitiveComponent*>& Members,FString& OutWhy) const
{
    TSet<FName> Ids,Supported; for (const auto* B:Members) Ids.Add(B->GetFName());
    TArray<TPair<FName,FName>> Edges;
    TMap<FName,FString> Probes;
    // Resting irregular material transmits weight through normal and static-friction forces.
    // Build the current contact graph, not only a vertical ray tree. The caller separately
    // requires live gravity, free simulation, settled speed, complete containment and recorded acquisition.
    for (UPrimitiveComponent* B:Members)
    {
        if (!B->GetComponentScale().Equals(FVector::OneVector,.001)) { OutWhy=B->GetName()+TEXT(" has unexpected collision scale"); return false; }
        for (const FKConvexElem& E:B->GetBodySetup()->AggGeom.ConvexElems)
        {
            const auto& Convex=E.GetChaosConvexMesh(); if (!Convex) continue;
            const FTransform T=E.GetTransform()*B->GetComponentTransform();
            for (const FVector D:{FVector(0,0,-1),FVector(1,0,0),FVector(-1,0,0),FVector(0,1,0),FVector(0,-1,0),FVector(0,0,1)})
            {
                FCollisionQueryParams Params(SCENE_QUERY_STAT(SC1CurrentContact),false); Params.AddIgnoredComponent(B); Params.bFindInitialOverlaps=true;
                for (int Pass=0;Pass<8;++Pass)
                {
                    TArray<FHitResult> Hits;
                    FGenericPhysicsInterface::GeomSweepMulti<FPhysicsGeometry>(GetWorld(),*Convex,T.GetRotation(),Hits,
                        T.GetLocation(),T.GetLocation()+D*2.5,ECC_Visibility,Params,FCollisionResponseParams::DefaultResponseParam);
                    if (Hits.IsEmpty()) break;
                    bool bAdded=false;
                    for (const FHitResult& H:Hits)
                    {
                        UPrimitiveComponent* Other=H.GetComponent(); if (!Other) continue;
                        Params.AddIgnoredComponent(Other); bAdded=true;
                        Probes.FindOrAdd(B->GetFName())+=FString::Printf(TEXT("%s distance=%.3f depth=%.3f normal_z=%.3f; "),*Other->GetName(),H.Distance,H.PenetrationDepth,H.ImpactNormal.Z);
                        if (H.bStartPenetrating && H.PenetrationDepth>2.5) continue;
                        // A ceiling alone cannot support a gravity-loaded member. Vertical retaining
                        // plates can support it by friction, provided it is in the settled contained set.
                        if (H.GetActor()==Crane.Get() && H.ImpactNormal.Z>=-.1) Supported.Add(B->GetFName());
                        else if (Ids.Contains(Other->GetFName())) Edges.Emplace(B->GetFName(),Other->GetFName());
                    }
                    if (!bAdded) break;
                }
            }
        }
    }
    for (int Pass=0;Pass<Members.Num();++Pass)
        for (const auto& E:Edges) if (Supported.Contains(E.Key)||Supported.Contains(E.Value)) { Supported.Add(E.Key); Supported.Add(E.Value); }
    for (const auto* B:Members)
        if (!Supported.Contains(B->GetFName()))
        {
            OutWhy=B->GetName()+TEXT(" lacks current contact support connected to the bowl");
            UE_LOG(LogTemp,Warning,TEXT("FREQ SC1 unsupported current contacts: %s: %s"),*B->GetName(),*Probes.FindRef(B->GetFName()));
            return false;
        }
    return true;
}

int32 UFreqHarborScriptedTransferComponent::CountCapturedOnGrab(FString* OutDetail) const
{
    // The same current-contact probe as HasPresentBowlSupport, downward only: a captured original is on the grab when a
    // 2.5 cm sweep of its cooked convex meets a grab part supporting it from below, or meets another captured original
    // that is. A delivered heap touching a lip from the side, or a lip above an original, is not a load path to the grab.
    if (!Crane.IsValid() || !GetWorld()) return 0;
    TSet<FName> Ids, OnGrab;
    for (const FBodySnapshot& S:Active) Ids.Add(S.CargoId);
    TMap<FName,TArray<FName>> RestsOn;
    TMap<FName,FString> GrabPart;   // directly supported originals: which grab part carries them
    for (const FBodySnapshot& S:Active)
    {
        UPrimitiveComponent* B=S.Body.Get();
        const UBodySetup* Setup=B?B->GetBodySetup():nullptr;
        if (!Setup) continue;
        for (const FKConvexElem& E:Setup->AggGeom.ConvexElems)
        {
            const auto& Convex=E.GetChaosConvexMesh(); if (!Convex.IsValid()) continue;
            const FTransform T=E.GetTransform()*B->GetComponentTransform();
            FCollisionQueryParams Params(SCENE_QUERY_STAT(SC1OnGrab),false); Params.AddIgnoredComponent(B); Params.bFindInitialOverlaps=true;
            for (int Pass=0;Pass<8;++Pass)
            {
                TArray<FHitResult> Hits;
                FGenericPhysicsInterface::GeomSweepMulti<FPhysicsGeometry>(GetWorld(),*Convex,T.GetRotation(),Hits,
                    T.GetLocation(),T.GetLocation()-FVector(0,0,2.5),ECC_Visibility,Params,FCollisionResponseParams::DefaultResponseParam);
                bool bAdded=false;
                for (const FHitResult& H:Hits)
                {
                    UPrimitiveComponent* Other=H.GetComponent(); if (!Other) continue;
                    Params.AddIgnoredComponent(Other); bAdded=true;
                    // Initial-overlap normals obey the same upward support
                    // criterion as sweep hits. Side contact with an open jaw
                    // does not turn a delivered heap into cargo held by the grab.
                    if (H.ImpactNormal.Z<.25) continue;
                    if (H.GetActor()==Crane.Get())
                    {
                        OnGrab.Add(S.CargoId);
                        GrabPart.FindOrAdd(S.CargoId)=FString::Printf(TEXT("@%s(n_z=%.5f,initial=%d,depth=%.5f,distance=%.5f)"),*Other->GetName(),H.ImpactNormal.Z,int32(H.bStartPenetrating),H.PenetrationDepth,H.Distance);
                    }
                    else if (Ids.Contains(Other->GetFName())) RestsOn.FindOrAdd(S.CargoId).Add(Other->GetFName());
                }
                if (!bAdded) break;
            }
        }
    }
    for (bool bChanged=true; bChanged; )
    {
        bChanged=false;
        for (const auto& Pair:RestsOn)
            if (!OnGrab.Contains(Pair.Key))
                for (const FName& Under:Pair.Value)
                    if (OnGrab.Contains(Under)) { OnGrab.Add(Pair.Key); bChanged=true; break; }
    }
    if (OutDetail)
    {
        int32 Listed=0;
        for (const FName& Id:OnGrab) if (Listed++<8) *OutDetail+=(Listed>1?TEXT(" "):TEXT(""))+Id.ToString()+GrabPart.FindRef(Id);
    }
    return OnGrab.Num();
}

bool UFreqHarborScriptedTransferComponent::ComputeFullScoopReference()
{
    // Frozen numeric calibration from before the cargo replacement. No old
    // cargo component or render/collision mesh is created for the reference.
    if (!Source.IsValid()) return false;
    const TArray<UPrimitiveComponent*> Units=Source->GetCargoUnits();
    TArray<FreqSC1Load::FParcelShape> Shapes;
    for (int32 I=RefFirst;I<64 && Shapes.Num()<RefCount;++I)
    {
        TArray<FVector> Points; Points.Append(FreqCraneLockedReference::Points[I],18);
        FreqSC1Load::FParcelShape S;
        if (FreqSC1Load::FParcelShape::FromHullPoints(Points,FreqCraneLockedReference::SolidCm3[I],S)) Shapes.Add(S);
    }
	if (Shapes.Num() < 8) return false;
	Bowl.PinHalfU=0; Bowl.PinHalfZ=0; Bowl.LugV0=172.0; // r9c shafts and ears are outside the working cavity
	TArray<int32> Order;
	FreqSC1Load::PackingOrder(Shapes, Order);
	TArray<FreqSC1Load::FSeat> Seats;
	FreqSC1Load::PackBowl(Bowl, Shapes, Order, false, Seats, FullRef.Reference);
	
	TArray<FreqSC1Load::FObservedHull> ReferenceHulls;
	for (const FreqSC1Load::FSeat& Seat : Seats)
	{
		FreqSC1Load::FObservedHull H; H.SolidCm3=Shapes[Seat.Index].SolidCm3;
		const FTransform T(FRotator(0,Seat.YawDeg,0),FVector(Seat.U,Seat.V,Seat.Base-Shapes[Seat.Index].MinZ));
		for (const FVector& V : Shapes[Seat.Index].HullPoints) H.Points.Add(T.TransformPosition(V));
		ReferenceHulls.Add(MoveTemp(H));
	}
	// Keep the existing bulk/solid/rim thresholds; add independent true-volume band requirements.
	const auto Measured = FreqSC1Load::MeasureObservedLoad(Bowl,ReferenceHulls);
	FullRef.Reference.LowerOccupancy=Measured.LowerOccupancy;
	FullRef.Reference.MiddleOccupancy=Measured.MiddleOccupancy;
	FullRef.Reference.UpperOccupancy=Measured.UpperOccupancy;
    // Exact pre-replacement values, preserved rather than recalibrated for smaller cargo.
    FullRef.Reference.Seated=25;
    FullRef.Reference.SolidM3=15.301825468749998;
    FullRef.Reference.CavityM3=34.85260778982829;
    FullRef.Reference.BulkFill=.620174880775745;
    FullRef.Reference.RimCover=.5616698292220114;
	// Bound for every body; contact events are switched on only for the acquisition neighbourhood (SetAcquisitionCCD).
    // Grain support/containment already uses the current native collision
    // probes below. Do not duplicate every grain-grain contact as global hit
    // events; their default engine dispatch flooded the whole editor.
    for(UPrimitiveComponent* B:Units)
        if(!B->IsA<UFreqHarborLooseGrainBodyComponent>())
            B->OnComponentHit.AddUniqueDynamic(this,&UFreqHarborScriptedTransferComponent::OnCargoContact);
	return FullRef.IsValid();
}

bool UFreqHarborScriptedTransferComponent::StartTransferSequence()
{
	if (bSequenceStarted || (GActiveController.IsValid() && GActiveController.Get() != this))
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 rejected a simultaneous sequence start (run=%s)"), *RunId);
		return false;
	}
	if (!BindHarbor() || !Crane->AreAssetsBound())
	{
		ReportTransferFault(TEXT("crane assets or harbor barges unavailable"), __FILE__, __LINE__);
		return false;
	}
    // Collision shapes follow the specified poses; original cargo remains
    // simulated until the full-load measurement after the rise passes.
	GActiveController = this;
	bSequenceStarted = true;
	RunId = FString::Printf(TEXT("SC1-%s-%s"), *FDateTime::UtcNow().ToString(TEXT("%Y%m%dT%H%M%SZ")),
		*FGuid::NewGuid().ToString(EGuidFormats::Digits).Left(8));
	LedgerPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("FreqScriptedCrane"), RunId + TEXT(".json"));
	OpenStepOutbox();
	Ledger.Reset(); DeliveredCargo.Reset(); Records.Reset(); Attempts.Reset(); RejectedSourceLoad.Reset(); RejectedBiteCentres.Reset();
	const double T0 = FPlatformTime::Seconds();
	const bool bRef = ComputeFullScoopReference();
	UE_LOG(LogTemp, Display, TEXT("FREQ SC1 full-scoop reference: run=%s %s bowl[radius=%.0f half_length=%.0f working_rim_top=%.0f cell=%.0f headings=%d] reference_parcels=%d..%d ms=%.0f valid=%s"),
		*RunId, *FullRef.ToString(), Bowl.Radius, Bowl.HalfV, Bowl.WorkingRimTop, Bowl.Cell, Bowl.Yaws, RefFirst, RefFirst + RefCount - 1,
		(FPlatformTime::Seconds() - T0) * 1000.0, bRef ? TEXT("yes") : TEXT("no"));
	UE_LOG(LogTemp, Display, TEXT("FREQ SC1 sequence started: run=%s entries=%d required=%d mode=qualified-full-original-cargo source_floor=%.1f ledger=%s"),
		*RunId, Plan.Num(), RequiredTransfers, SourceFloorTopZ(), *LedgerPath);
	WriteLedger();
	if (!bRef)
	{
		ReportTransferFault(TEXT("full-scoop reference unavailable (source cargo hulls)"), __FILE__, __LINE__);
		return false;
	}
	return BeginNextPendingTransfer();
}

FScriptedTransferRecord& UFreqHarborScriptedTransferComponent::CurrentRecord()
{
	if (!Records.IsValidIndex(CurrentRecordIndex)) CurrentRecordIndex = Records.AddDefaulted();
	return Records[CurrentRecordIndex];
}

bool UFreqHarborScriptedTransferComponent::BeginNextPendingTransfer()
{
    // Native source contacts and freshly evaluated jaw contact geometry.
    // Physics alone moves originals through descent, closure and rise.
    // Grain and jaw contact use the existing native Chaos collision shapes.
	CurrentEntry = INDEX_NONE;
	for (int32 I = 0; I < Plan.Num(); ++I)
		if (!Ledger.Contains(Plan[I].TransferId)) { CurrentEntry = I; break; }
	if (CurrentEntry == INDEX_NONE) return false;
	const FScriptedTransferEntry& Entry = Plan[CurrentEntry];
	const int32 Attempt = ++Attempts.FindOrAdd(Entry.TransferId);
	Active.Reset(); RejectedSourceLoad.Reset(); Queue.Reset(); JawContacts.Reset(); CargoContacts.Reset(); CargoContactIndices.Reset(); EscapedSourceOriginal=NAME_None;
	bCaptureComplete = false; bLoadRetained = false; bDischarged = false; bJawsCleared = false; bFinalRest = false;
	bCarryVerified = true; bAttemptAbandoned = false; bFloorGuardLanded = false; bFloorGuardHolding = false;
    LowerGuardBestAnchorZ=SC1Big; LowerGuardProgressSeconds=-1.;
	GuardSettleTargetZ = -SC1Big;
	bReleaseDrainOpened = false; ReleaseDrainLiftCm = 0.0; GuardBoundZ = -SC1Big; GuardBoundJawDeg = 0.0;
	if (Crane.IsValid()) Crane->SetClosureGuardHold(false);
	SettleSeconds = 0.0; StableSeconds = 0.0; BiteReactionSeconds=0.; bBiteSinking=false; SeamRegrips=0;
	bStepScanRegistered = false; bStepTargetAccepted = false; bSourceScanRunning = false;
	if (Crane.IsValid()) Crane->SetJawCollision(true);
	CurrentRecordIndex = Records.AddDefaulted();
	FScriptedTransferRecord& Rec = Records[CurrentRecordIndex];
	Rec.TransferId = Entry.TransferId; Rec.TargetId = Entry.TargetId; Rec.AttemptIndex = Attempt;
	Rec.StartedWorldSeconds = GetWorld()->GetTimeSeconds();
	Rec.PlannedCount = Entry.PlannedCargoIds.Num();
	SetState(EScriptedTransferState::SelectingLoad);

	const double T0 = FPlatformTime::Seconds();
	FBite Bite;
	FString Why;
	if (!ComputeBite(Entry, Bite, Why))
	{
		// An undersized selection never lifts: it is a repairable failure of this attempt.
		Rec.Fill = Bite.Fill;
		Rec.QualifyWhy = Why;
		ReportTransferFault(*FString::Printf(TEXT("no full scoop available: %s"), *Why), __FILE__, __LINE__);
		return false;
	}
	const double SearchMs = (FPlatformTime::Seconds() - T0) * 1000.0;
	CurrentBite = Bite;
	// Only the bed around this pickup simulates while it runs; the rest of the hold stays at rest, held in its pose.
    // Full open/closed jaw sweep plus one native grain-to-grain contact layer.
    // This selects physical activity only; source/grab geometry and all capture
    // boundaries remain exactly the same. Every possibly captured unit is active.
    const double ContactLayer=2.*UFreqHarborLooseGrainBodyComponent::RadiusCm;
    const FBox LocalWork(FVector(-FreqSC1Bite::FootprintU,-FreqSC1Bite::FootprintV,-FreqSC1Bite::LipBelowHinge),
        FVector(FreqSC1Bite::FootprintU,FreqSC1Bite::FootprintV,AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge));
    const FTransform WorkFrame(FRotator(0.,Bite.YawDeg,0.),FVector(Bite.Centre.X,Bite.Centre.Y,Bite.HingeZ));
    const FBox WorkBounds=LocalWork.ExpandBy(ContactLayer).TransformBy(WorkFrame);
    CurrentWorkBounds=WorkBounds;
    // Earlier deliveries rest held in the receiver instead of simulating through every later transfer.
    // Pace fix (2026-11-02): of that box, only grain a grab collider can touch simulates, plus one grain and one contact
    // layer. The jaws turn about their shared pin and every jaw part stays within the cutting tip's distance of it (outer
    // radius + pin height). Along the pin, jaw steel ends at the end plates (172 cm); only the fixed hinge ears and end
    // shafts beside the pin (|x| <= 37.25 cm, from 26.25 cm below the pin up) reach 189.25 cm. Descent and lift are
    // vertical, so those columns run up through the whole box.
    const FTransform PinFrame(FRotator(0.,Bite.YawDeg,0.),FVector(Bite.Centre.X,Bite.Centre.Y,Bite.HingeZ+AFreqHarborScriptedCraneActor::JawPivotAboveBowlCm));
    const double Reach=UFreqHarborLooseGrainBodyComponent::RadiusCm+ContactLayer;
    const double SweepRadius=AFreqHarborScriptedCraneActor::JawCollisionOuterRadius+AFreqHarborScriptedCraneActor::JawPivotAboveBowlCm+Reach;
    const TFunction<bool(const FVector&)> Reachable=[PinFrame,Reach,SweepRadius](const FVector& World)
    {
        const FVector L=PinFrame.InverseTransformPosition(World);
        if (FMath::Square(L.X)+FMath::Square(L.Z)>FMath::Square(SweepRadius)) return false;
        const bool bHingeColumn=FMath::Abs(L.X)<=37.25+Reach && L.Z>=-26.25-Reach;
        return FMath::Abs(L.Y)<=(bHingeColumn?189.25:172.0)+Reach;
    };
    Source->SetSourceWorkingArea(Bite.Centre,WorkingAreaRadiusCm,&WorkBounds,&DeliveredCargo,&Reachable);
	SetAcquisitionCCD(true);
	const FString Members = TEXT("pending physical acquisition");
    // Descend vertically at this entry's fixed XY to the measured pile top,
    // using the existing bite depth and floor clearance.
    const FVector Pick(Bite.Centre.X,Bite.Centre.Y,
        Bite.HingeZ-AFreqHarborScriptedCraneActor::AnchorBelowHinge());
    SourceDrawStrokeCm = 0.;
	Rec.PickupAnchorCm = Pick;
	Rec.ClawYawDeg = Bite.YawDeg;
	Rec.BiteHingeZ = Bite.HingeZ;
	Rec.OpenClearanceCm = Bite.HingeZ - Bite.OpenFloorZ;
	Rec.NearestLeftBehindCm = Bite.NearestLeftBehindCm;
	Rec.Fill = Bite.Fill;
	Rec.bQualifiedFull = Bite.bQualified;
	const FVector From = CurrentAnchor();
	const double Yaw0 = CurrentYaw();
	const FVector Above(Pick.X, Pick.Y, CarryAnchorZ);
	FVector Start = From;
	if (From.Z < CarryAnchorZ - 1.0)
	{
		Start = FVector(From.X, From.Y, CarryAnchorZ);
		FSegment& Rise = Enqueue(TEXT("RiseToTravel"), 1, From, Start, Start, FreqSC1Speed::Motion(TReturnLift), JawOpen, JawOpen);
		Rise.YawFrom = Rise.YawTo = Yaw0;
	}
	FSegment& Approach = EnqueueTravel(TEXT("Approach"), Start, Above, TApproach, TCarryMax, JawOpen);
	Approach.YawFrom = Yaw0;
	Approach.YawTo = Bite.YawDeg;
	FSegment& Down = Enqueue(TEXT("LowerToPick"), 1, Above, Pick, Pick, FreqSC1Speed::Motion(TLowerPick), JawOpen, JawOpen);
	Down.YawFrom = Down.YawTo = Bite.YawDeg;
	UE_LOG(LogTemp, Display, TEXT("FREQ SC1 select: run=%s transfer=%s attempt=%d target=%s members=[%s] pick=%s completed=%d/%d count=%d qualified_full=%s %s yaw=%.1f hinge=%.1f surface=%.1f lip_surface=%.1f open_clearance=%.1f left_behind_margin=%.1f candidates=%d search_ms=%.0f"),
		*RunId, *Entry.TransferId.ToString(), Attempt, *Entry.TargetId.ToString(), *Members, *Pick.ToCompactString(),
		GetCompletedTransfers(), RequiredTransfers, Bite.Members.Num(), Bite.bQualified ? TEXT("yes") : TEXT("no"), *Bite.Fill.ToString(),
		Bite.YawDeg, Bite.HingeZ, Bite.SurfaceZ, Bite.LipSurfaceZ, Rec.OpenClearanceCm, Bite.NearestLeftBehindCm, Bite.Candidates, SearchMs);
	WriteLedger();
	return true;
}

FVector UFreqHarborScriptedTransferComponent::CurrentAnchor() const
{
	return Crane.IsValid() ? Crane->AnchorForPose(Crane->GetPose()) : FVector::ZeroVector;
}

double UFreqHarborScriptedTransferComponent::CurrentYaw() const
{
	return Crane.IsValid() ? Crane->GetPose().ClawYawDeg : 0.0;
}

UFreqHarborScriptedTransferComponent::FSegment& UFreqHarborScriptedTransferComponent::Enqueue(FName Phase, uint8 Kind,
	const FVector& A, const FVector& B, const FVector& C, double Duration, double JawFrom, double JawTo)
{
	FSegment S;
	S.Phase = Phase; S.Kind = Kind; S.A = A; S.B = B; S.C = C;
	S.Duration = FMath::Max(0.05, Duration); S.JawFrom = JawFrom; S.JawTo = JawTo;
	S.YawFrom = S.YawTo = Queue.IsEmpty() ? CurrentYaw() : Queue.Last().YawTo;
	return Queue.Add_GetRef(S);
}

UFreqHarborScriptedTransferComponent::FSegment& UFreqHarborScriptedTransferComponent::EnqueueTravel(FName Phase,
	const FVector& From, const FVector& To, double MinSeconds, double MaxSeconds, double Jaw)
{
	// Crossing between the barges goes through the mid-beam gap point so the claw stays over the hulls.
	const bool bCross = (From.X > Crossing.X) != (To.X > Crossing.X);
	FSegment Probe;
	Probe.Kind = bCross ? 2 : 1; Probe.A = From; Probe.B = To; Probe.C = bCross ? Crossing : To;
	const double Seconds = FreqSC1Speed::Motion(FMath::Clamp(PathLength(Probe) / FMath::Max(CarrySpeed, 1.0), MinSeconds, MaxSeconds));
	return Enqueue(Phase, Probe.Kind, From, To, Probe.C, Seconds, Jaw, Jaw);
}

FVector UFreqHarborScriptedTransferComponent::PathPoint(const FSegment& S, double E) const
{
	if (S.Kind == 0) return S.A;
	if (S.Kind == 1) return FMath::Lerp(S.A, S.B, E);
	const FVector P = 2.0 * S.C - 0.5 * (S.A + S.B);
	return FMath::Square(1.0 - E) * S.A + 2.0 * (1.0 - E) * E * P + E * E * S.B;
}

double UFreqHarborScriptedTransferComponent::PathLength(const FSegment& S) const
{
	double L = 0.0;
	FVector Prev = PathPoint(S, 0.0);
	for (int32 I = 1; I <= 24; ++I)
	{
		const FVector P = PathPoint(S, I / 24.0);
		L += FVector::Dist(Prev, P);
		Prev = P;
	}
	return L;
}

void UFreqHarborScriptedTransferComponent::SetState(EScriptedTransferState NewState)
{
	if (State == NewState) return;
	UE_LOG(LogTemp, Display, TEXT("FREQ SC1 state: run=%s %s -> %s transfer=%s completed=%d/%d"), *RunId, StateName(State),
		StateName(NewState), Plan.IsValidIndex(CurrentEntry) ? *Plan[CurrentEntry].TransferId.ToString() : TEXT("-"),
		GetCompletedTransfers(), RequiredTransfers);
	State = NewState;
    if (Crane.IsValid() && NewState!=EScriptedTransferState::ClosingAndCapturing) Crane->SetClosureGuardHold(false);
    if (NewState==EScriptedTransferState::SelectingLoad) { BiteReactionSeconds=0.; bBiteSinking=false; NextSettlingDiagnosticSeconds=0.; SettlingDiagnosticSamples=0; AcquisitionGeometryStages.Reset(); }
	StateSeconds = 0.0;
    SourceRegripSeconds=-1.; bSourceRegripUsed=false;
    ClosedStillSeconds=0.; LatchedSettleSeconds=0.; ClosedSourceClearanceCm=0.; bSettlingJawLatched=false; MaterialStillSeconds=0.; MaterialSettleWhy.Reset();
    NextEvidenceSeconds=0.;
    if (Crane.IsValid() && !LedgerPath.IsEmpty() && FreqSC1Speed::CVarEvidence.GetValueOnGameThread()!=0) Crane->CaptureGrabEvidence(FPaths::Combine(FPaths::ProjectSavedDir() / TEXT("evidence/geometry-task-20261029"), RunId, FString::Printf(TEXT("%03d-%s.png"),++EvidenceFrame,StateName(NewState))));
}

void UFreqHarborScriptedTransferComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    CSV_SCOPED_TIMING_STAT(FreqSC1,ControllerTick);
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!bArmed || !Crane.IsValid()) return;
	ArmedSeconds += DeltaTime;
	if (!bSequenceStarted)
	{
		if (!BindHarbor() || !Source->IsCargoPhysicsActive()) return;
		TickOpeningMove(DeltaTime);
		if (ArmedSeconds < TSettleStart) return;
		// Part two, step 1 (2026-11-03): with the six-phase survey running, cargo control starts at Crane Position.
		if (!IsCargoControlAllowed()) return;
		if (!bOpeningMoveDone) return;
		StartTransferSequence();
		return;
	}
	StateSeconds += DeltaTime;
	// Transfer steps keep going to the survey service after the crane parks or faults.
	StepPumpElapsed += DeltaTime;
	if (StepPumpElapsed >= 0.5) { StepPumpElapsed = 0.0; PumpTransferSteps(); }
    if (ClosedGrabContacts) ClosedGrabContacts->SetClosed(Crane->AreJawsClosed());
    if(Crane->IsPresetJawPath() && (State==EScriptedTransferState::SelectingLoad || State==EScriptedTransferState::ClosingAndCapturing))
    {
        // Keep the already simulated acquisition originals in the active solver
        // while the kinematic grab is gathering/settling them. Sleeping objects
        // must not preserve an unresolved contact through qualification.
        int32 Woken=0;
        // Preserve supported native sleep. Only contact-awakened grain needs continuous collision protection, not the
        // old parcel iteration overrides. Speed fix (2026-11-02): only grains still waiting for it are read (a grain
        // leaves the list once set), instead of every neighbourhood body every frame.
        for(int32 I=AcquisitionCCDPending.Num()-1;I>=0;--I)
        {
            UPrimitiveComponent* B=AcquisitionCCDPending[I].Get();
            if(B && B->BodyInstance.bUseCCD!=AcquisitionCCDEnabled)
            {
                if(!B->IsSimulatingPhysics() || !B->BodyInstance.IsInstanceAwake()) continue;
                B->SetUseCCD(AcquisitionCCDEnabled);
            }
            AcquisitionCCDPending.RemoveAtSwap(I);
        }
        if(State==EScriptedTransferState::ClosingAndCapturing)
            for(const TWeakObjectPtr<UPrimitiveComponent>& Other:AcquisitionOtherBodies)
                if(UPrimitiveComponent* B=Other.Get();B && B->IsSimulatingPhysics() && !B->BodyInstance.IsInstanceAwake())
                    {B->WakeAllRigidBodies();++Woken;}
        if (Woken>0) UE_LOG(LogTemp,Display,TEXT("FREQ SC1 acquisition reactivated: originals=%d phase=%s; no pose, mass or velocity assigned"),
            Woken,Queue.IsEmpty()?TEXT("-"):*Queue[0].Phase.ToString());
    }
    if (StateSeconds>=NextEvidenceSeconds && (State==EScriptedTransferState::ClosingAndCapturing || State==EScriptedTransferState::RejectingLoad || State==EScriptedTransferState::Opening || State==EScriptedTransferState::Releasing))
    {
        NextEvidenceSeconds=StateSeconds+3.;
        if (Crane.IsValid() && FreqSC1Speed::CVarEvidence.GetValueOnGameThread()!=0) Crane->CaptureGrabEvidence(FPaths::Combine(FPaths::ProjectSavedDir() / TEXT("evidence/geometry-task-20261029"),RunId,FString::Printf(TEXT("%03d-%s.png"),++EvidenceFrame,StateName(State))));
    }
	if (State == EScriptedTransferState::RecoverableFault || State == EScriptedTransferState::AwaitingOwnerReview
		|| State == EScriptedTransferState::Idle)
	{
		// Pacing (2026-11-10): the settle sweep below held each load's grain during the next transfer, so the last load
		// (~9,900 grains still settling as the crane parked) simulated for the rest of the run: about 200 ms of physics in
		// every frame after the twelfth transfer (Insights, post-crane.utrace; run C held 3.6 frames a second for hours).
		// Once the cargo load is finished the same sweep holds that grain as it comes to rest, as it did for every load before.
		if (IsCargoLoadFinished()) SettleFinishedGrain();
		return;
	}
	// Compare the actual cargo and jaw result from the same completed physics step,
    // before commanding the next kinematic head position. One lost original invalidates the carry.
	if (bLoadRetained && !bAttemptAbandoned && (State == EScriptedTransferState::Lifting || State == EScriptedTransferState::Carrying
		|| State == EScriptedTransferState::Lowering))
	{
		FString Why;
		if (VerifyRetained(Why))
		{
			if (Records.IsValidIndex(CurrentRecordIndex)) ++Records[CurrentRecordIndex].RetentionChecks;
		}
		else
		{
			bCarryVerified = false;
			ReportTransferFault(*FString::Printf(TEXT("captured parcel lost from the claw: %s"), *Why), __FILE__, __LINE__);
            return;
		}
	}
    if (State == EScriptedTransferState::Opening || State == EScriptedTransferState::Releasing) WriteDischargeTrace();
    SettleFinishedGrain();
    PlayFixedPoseSegment(DeltaTime);
    if (bScoopLocked) FollowLockedScoop();
}

void UFreqHarborScriptedTransferComponent::PlayFixedPoseSegment(float DeltaSeconds)
{
    if (!Crane.IsValid()) return;
    if (Queue.IsEmpty()) { OnSegmentsComplete(); return; }
    // This component ticks after physics. A target commanded by the previous
    // tick has now been consumed by the solver. Finish that step here, before
    // issuing the next target; in particular, measure only after the final rise
    // pose has been simulated, not immediately after assigning its transform.
    if (Queue[0].Elapsed >= Queue[0].Duration)
    {
        const FName FinishedPhase = Queue[0].Phase;
        if (FinishedPhase == TEXT("Approach")) RecordAcquisitionGeometry(TEXT("hover-before-descent"));
        if (FinishedPhase == TEXT("LowerToPick")) RecordAcquisitionGeometry(TEXT("fixed-depth"));
        if (FinishedPhase == TEXT("Close")) RecordAcquisitionGeometry(TEXT("closed-before-rise"));
        Queue.RemoveAt(0);
        if (Queue.IsEmpty()) OnSegmentsComplete();
        if (Queue.IsEmpty()) return;
    }
    // Part two, step 1 (2026-11-03): the open grab holds over the pickup until the survey's Cargo Load lets it down.
    bHeldForCargoLoad = Queue[0].Phase == TEXT("LowerToPick") && Queue[0].Elapsed <= 0. && !IsCargoPickupAllowed();
    if (bHeldForCargoLoad) return;
    // Part two, step 2 (2026-11-03): then the drone scans the source and the crane accepts the target.
    if (Queue[0].Phase == TEXT("LowerToPick") && Queue[0].Elapsed <= 0. && StepOutbox.IsValid() && !bStepTargetAccepted
        && !HoldForSourceScan(DeltaSeconds)) return;
    // Grab speed-up (2026-11-03): the gravity discharge ends once every captured grain is inside the receiving hold and clear
    // of the open jaws. The unchanged delivery reconciliation and on-grab check still run when the segment ends.
    if (Queue[0].Phase == TEXT("GravityDischarge") && FreqSC1Speed::CVarEarlyDischarge.GetValueOnGameThread() != 0
        && Queue[0].Elapsed >= FreqSC1Speed::MinDischarge() && Queue[0].Elapsed < Queue[0].Duration
        && GetWorld()->GetTimeSeconds() >= NextDischargeCheckSeconds)
    {
        NextDischargeCheckSeconds = GetWorld()->GetTimeSeconds() + FreqSC1Speed::DischargeCheckSeconds;
        DischargeClearCount = HasLoadLeftGrab() ? DischargeClearCount + 1 : 0;
        if (DischargeClearCount >= FreqSC1Speed::DischargeClearChecks)
        {
            UE_LOG(LogTemp, Display, TEXT("FREQ SC1 discharge clear early: run=%s transfer=%s after %.2f of %.2f s"), *RunId,
                *Plan[CurrentEntry].TransferId.ToString(), Queue[0].Elapsed, Queue[0].Duration);
            Queue[0].Elapsed = Queue[0].Duration;
        }
    }
    FSegment& S = Queue[0];
    S.Elapsed = FMath::Min(S.Elapsed + double(DeltaSeconds), S.Duration);
    const double T = S.Duration > 0. ? S.Elapsed / S.Duration : 1.;
    const double E = Smooth(T);
    const FVector Anchor = PathPoint(S, E);
    const FName Phase = S.Phase;
    auto Hint = Crane->GetPose();
    Hint.ClawYawDeg = FMath::Lerp(S.YawFrom, S.YawTo, E);
    Hint.JawDeg = FMath::Lerp(S.JawFrom, S.JawTo, E);
    AFreqHarborScriptedCraneActor::FPose Pose;
    if (!Crane->SolveAnchorPose(Anchor, Hint, Pose))
    {
        ReportTransferFault(TEXT("the specified grab pose is unreachable"), __FILE__, __LINE__);
        return;
    }
    Crane->ApplyPose(Pose);
    if (Phase == TEXT("LowerToPick") || Phase == TEXT("CloseMain") || Phase == TEXT("Close") || Phase == TEXT("Rise"))
        WriteClosureTrace(Phase, Anchor, Hint.JawDeg);

    // The final target goes through the same physics step as every other target.
    // No dwell, contact-dependent hold, recovery motion or extra pass condition.
}

void UFreqHarborScriptedTransferComponent::OnSegmentsComplete()
{
    using namespace FreqSC1Bite;
    if (!Plan.IsValidIndex(CurrentEntry) || !Crane.IsValid()) return;
    const FVector Here = CurrentAnchor();
    const double Yaw = CurrentYaw();
    switch (State)
    {
    case EScriptedTransferState::SelectingLoad:
        SetState(EScriptedTransferState::ClosingAndCapturing);
        // The authored close to the last few degrees, then those degrees slowly so the lip seam squeezes grain out.
        Enqueue(TEXT("CloseMain"), 0, Here, Here, Here, FreqSC1Speed::Close(TClose), JawOpen, FreqSC1Seam::SlowFromJawDeg);
        Enqueue(TEXT("Close"), 0, Here, Here, Here, FreqSC1Speed::SlowClose(), FreqSC1Seam::SlowFromJawDeg, 0.);
        Enqueue(TEXT("ClosedSettle"), 0, Here, Here, Here, FreqSC1Speed::ClosedSettle(), 0., 0.);
        break;
    case EScriptedTransferState::ClosingAndCapturing:
    {
        // Before the grab leaves the bed, grain stuck between the closed lips is released by reopening the lips a few
        // degrees and closing them slowly again, while any remains (at most three times); with none stuck the grab
        // rises at once. The lift check after the rise is unchanged.
        FName Pinched; FString PinchWhy; int32 Stuck = 0;
        const bool bPinched = FindSeamPinchedGrain(Pinched, PinchWhy, Stuck);
        if (bPinched && SeamRegrips < FreqSC1Seam::MaxRegrips)
        {
            ++SeamRegrips;
            UE_LOG(LogTemp, Display, TEXT("FREQ SC1 seam regrip: run=%s transfer=%s regrip=%d/%d stuck=%d grain=%s %s"), *RunId,
                *Plan[CurrentEntry].TransferId.ToString(), SeamRegrips, FreqSC1Seam::MaxRegrips, Stuck, *Pinched.ToString(), *PinchWhy);
            Enqueue(TEXT("SeamRelease"), 0, Here, Here, Here, FreqSC1Speed::Regrip(FreqSC1Seam::ReleaseSeconds), 0., FreqSC1Seam::ReleaseJawDeg);
            Enqueue(TEXT("SeamHold"), 0, Here, Here, Here, FreqSC1Speed::Regrip(FreqSC1Seam::ReleaseHoldSeconds), FreqSC1Seam::ReleaseJawDeg, FreqSC1Seam::ReleaseJawDeg);
            Enqueue(TEXT("Close"), 0, Here, Here, Here, FreqSC1Speed::RegripClose(), FreqSC1Seam::ReleaseJawDeg, 0.);
            Enqueue(TEXT("ClosedSettle"), 0, Here, Here, Here, FreqSC1Speed::ClosedSettle(), 0., 0.);
            break;
        }
        UE_LOG(LogTemp, Display, TEXT("FREQ SC1 seam probe: run=%s transfer=%s regrips=%d stuck=%d pinched=%s %s"),
            *RunId, *Plan[CurrentEntry].TransferId.ToString(), SeamRegrips, Stuck, bPinched ? *Pinched.ToString() : TEXT("none"), *PinchWhy);
        RegisterTransferStep(TEXT("loaded_lift_started"), FString::Printf(TEXT("closed grab rising from the pickup at %s after %d re-grips"),
            *Here.ToCompactString(), SeamRegrips));
        // Only the grab rises. Every original remains in the physics solver.
        SetState(EScriptedTransferState::Lifting);
        Enqueue(TEXT("Rise"), 1, Here, FVector(Here.X, Here.Y, CarryAnchorZ), Here, FreqSC1Speed::Motion(TLift), 0., 0.);
        break;
    }
    case EScriptedTransferState::Lifting:
    {
        // Finish the lift, then use the existing configured settling interval.
        // Every grain remains simulated; no velocity, pose or pass criterion is changed.
        if(StateSeconds+UE_KINDA_SMALL_NUMBER<FreqSC1Speed::Motion(TLift)+FreqSC1Speed::Motion(TSettleMin))
        {
            Enqueue(TEXT("LoadedSettle"),0,Here,Here,Here,FreqSC1Speed::Motion(TSettleMin),0.,0.);
            break;
        }
        RecordAcquisitionGeometry(TEXT("risen-before-measurement"));
        FString Why;
        if (!ObserveClosedLoad(Why))
        {
            ReportTransferFault(*FString::Printf(TEXT("load failed after rise: %s"), *Why), __FILE__, __LINE__);
            return;
        }
        if (!CaptureSelectedLoad() || !VerifyCapturedLoad())
        {
            ReportTransferFault(TEXT("passing load did not retain its measured poses"), __FILE__, __LINE__);
            return;
        }
        FScriptedTransferRecord& Rec = CurrentRecord();
        Rec.CapturedMassKg = 0.;
        for (const FBodySnapshot& Body : Active) Rec.CapturedMassKg += Body.CapturedMassKg;
        bCaptureComplete = bLoadRetained = true;
        Rec.CapturedWorldSeconds = GetWorld()->GetTimeSeconds();
        // The full scoop is measured and captured; it rides locked in the closed grab for the swing (project owner, 2026-11-03).
        LockScoopForSwing();
        const FVector Target = Plan[CurrentEntry].TargetAnchorCm;
        SetState(EScriptedTransferState::Carrying);
        FSegment& Carry = EnqueueTravel(TEXT("Carry"), Here,
            FVector(Target.X, Target.Y, CarryAnchorZ), TCarryMin, TCarryMax, 0.);
        Carry.YawFrom = Yaw;
        Carry.YawTo = TargetYaw;
        WriteLedger();
        break;
    }
    case EScriptedTransferState::Carrying:
    {
        const FVector Target = Plan[CurrentEntry].TargetAnchorCm;
        ReleaseSurfaceZ = ReceiverSurfaceZ(Target);
        const FVector AboveReceiver(Target.X, Target.Y, ReleaseSurfaceZ + LipBelowHinge
            + DischargeLipClear - AFreqHarborScriptedCraneActor::AnchorBelowHinge());
        CurrentRecord().ReleaseSurfaceZ = ReleaseSurfaceZ;
        CurrentRecord().ReleaseAnchorCm = AboveReceiver;
        SetState(EScriptedTransferState::Lowering);
        Enqueue(TEXT("LowerToFloor"), 1, Here, AboveReceiver, Here, FreqSC1Speed::Motion(TLower), 0., 0.);
        break;
    }
    case EScriptedTransferState::Lowering:
    {
        FString Why;
        if (!VerifyRetained(Why))
        {
            ReportTransferFault(*Why, __FILE__, __LINE__);
            return;
        }
        if (!BeginLoadOpening())
        {
            ReportTransferFault(TEXT("the captured set could not return to physics for opening"), __FILE__, __LINE__);
            return;
        }
        bLoadRetained = false;
        SetState(EScriptedTransferState::Opening);
        BeginDischargeTrace();
        Enqueue(TEXT("Open"), 0, Here, Here, Here, FreqSC1Speed::Motion(TOpen), 0., JawOpen);
        break;
    }
    case EScriptedTransferState::Opening:
        if (!ReleaseSelectedLoad())
        {
            ReportTransferFault(TEXT("the whole captured set was not released"), __FILE__, __LINE__);
            return;
        }
        bDischarged = true;
        CurrentRecord().ReleasedWorldSeconds = GetWorld()->GetTimeSeconds();
        RegisterTransferStep(TEXT("receiver_release"), FString::Printf(TEXT("jaws opened over receiver target %s at %s; %d grains released"),
            *Plan[CurrentEntry].TargetId.ToString(), *Here.ToCompactString(), Active.Num()));
        SetState(EScriptedTransferState::Releasing);
        DischargeClearCount = 0;
        Enqueue(TEXT("GravityDischarge"), 0, Here, Here, Here, TDischarge, JawOpen, JawOpen);
        break;
    case EScriptedTransferState::Releasing:
    {
        FString Why;
        double Drop = 0., Distance = 0., Mass = 0.;
        const auto Result = ReconcileDischargedLoad(Why, Drop, Distance, Mass);
        FScriptedTransferRecord& Rec = CurrentRecord();
        Rec.Delivery = FreqSC1Load::DeliveryName(Result);
        Rec.DeliveryWhy = Why;
        Rec.DeliveredMassKg = Mass;
        Rec.MaxDischargeDropCm = Drop;
        Rec.MaxDistanceFromTargetCm = Distance;
        FString OnGrabDetail;
        const int32 OnGrabCount=CountCapturedOnGrab(&OnGrabDetail);
        RecordAcquisitionGeometry(TEXT("released-before-count"));
        if (Result != FreqSC1Load::EDelivery::Complete || OnGrabCount != 0)
        {
            ReportTransferFault(*FString::Printf(TEXT("captured set has not completely left the grab inside the receiver: %s; on-grab=%d %s"), *Why, OnGrabCount, *OnGrabDetail), __FILE__, __LINE__);
            return;
        }
        if (!CommitCompletedTransferOnce())
        {
            ReportTransferFault(TEXT("the complete load could not be counted exactly once"), __FILE__, __LINE__);
            return;
        }
        RegisterTransferStep(TEXT("cargo_settled"), FString::Printf(TEXT("%d grains, %.0f kg, settled in the receiving hold"), Active.Num(), Mass));
        // Part two, step 1 (2026-11-03): the survey's demonstration sitting ends Cargo Load after its transfer count.
        const UFreqVesselSurveyComponent* Survey = Crane->GetVesselSurvey();
        const bool bWrap = !Ledger.IsComplete() && Survey && Survey->ShouldWrapCargoLoad(GetCompletedTransfers());
        if (bWrap)
            UE_LOG(LogTemp, Display, TEXT("FREQ SC1 cargo load wrapped: run=%s reason=\"%s\" completed=%d/%d; parking for Trim Correction and Final Survey"),
                *RunId, *Survey->GetCargoLoadWrapReason(GetCompletedTransfers()), GetCompletedTransfers(), RequiredTransfers);
        const bool bAll = Ledger.IsComplete() || bWrap;
        SetState(bAll ? EScriptedTransferState::CompletedTwelve : EScriptedTransferState::Returning);
        const FVector Top(Here.X, Here.Y, CarryAnchorZ);
        Enqueue(TEXT("ReturnLift"), 1, Here, Top, Here, FreqSC1Speed::Motion(TReturnLift), JawOpen, JawOpen);
        if (bAll) EnqueueTravel(TEXT("Park"), Top, ParkAnchor, TCarryMin, TCarryMax, JawOpen);
        break;
    }
    case EScriptedTransferState::Returning:
        RegisterTransferStep(TEXT("empty_return_ready"), TEXT("empty grab raised clear of the receiver for the next pickup"));
        BeginNextPendingTransfer();
        break;
    case EScriptedTransferState::CompletedTwelve:
        RegisterTransferStep(TEXT("empty_return_ready"), TEXT("empty grab parked; cargo load complete"));
        bParked = true;
        SetState(EScriptedTransferState::AwaitingOwnerReview);
        WriteLedger();
        break;
    default:
        break;
    }
}


bool UFreqHarborScriptedTransferComponent::CaptureSelectedLoad()
{
    if (!Crane.IsValid() || Active.IsEmpty() || !CurrentBite.bQualified || !Crane->AreJawsClosed()) return false;
    Crane->SetJawCollision(true);
    for (FBodySnapshot& S:Active)
    {
        UPrimitiveComponent* B=S.Body.Get();
        FString Why;
        if (!B || !ParcelShapeOf(B,S.CaptureShape)) return false;
        S.bCaptured=true;
    }
    FString Why;
    if (!VerifyRetained(Why) || !Crane->SetJawLatch(true))
    {
        UE_LOG(LogTemp,Warning,TEXT("FREQ SC1 capture rejected: %s"),Why.IsEmpty()?TEXT("jaw latch refused"):*Why);
        for (FBodySnapshot& S:Active) S.bCaptured=false;
        return false;
    }
    // The qualified originals remain simulated. The closed grab carries them
    // through contact, without fixed-pose attachment or a physics state change.
    for (const FBodySnapshot& S:Active)
        if (const UPrimitiveComponent* B=S.Body.Get(); !B || !B->IsSimulatingPhysics() || B->GetAttachParent())
            return false;
    bCarryConstraintsActive=false;
    return true;
}

bool UFreqHarborScriptedTransferComponent::VerifyCapturedLoad() const
{
    FString Why;
    return VerifyRetained(Why);
}

bool UFreqHarborScriptedTransferComponent::VerifyRetained(FString& OutWhy) const
{
    using namespace FreqSC1Load;
    if (!Crane.IsValid() || Active.IsEmpty()) { OutWhy=TEXT("no claw or no captured originals"); return false; }
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    FBowl Physical=Bowl; Physical.Radius=260.; Physical.HalfV=162.; Physical.CollisionPanelDegrees=4.;
    Physical.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;; Physical.EndPlateOuterHalfV=167.; Physical.CuttingFaceHalfU=110.; Physical.CuttingTipDrop=267.; Physical.EndPlateBevelU=20.;
    for (const FBodySnapshot& S:Active)
    {
        const UPrimitiveComponent* B=S.Body.Get();
        if (!B || B->GetFName()!=S.CargoId) { OutWhy=S.CargoId.ToString()+TEXT(" missing or changed identity"); return false; }
        if (bCarryConstraintsActive && (!S.CarryConstraint.IsValid() || S.CarryConstraint->ConstraintInstance.IsBroken()))
        { OutWhy=S.CargoId.ToString()+TEXT(" lost its physical carry constraint"); return false; }
        if (!S.bCaptured || !B->IsGravityEnabled() || B->GetCollisionEnabled()!=S.Collision) // grain physics bodies are hidden by design; the shared grain instances are what is drawn
        { OutWhy=S.CargoId.ToString()+TEXT(" lost its captured visibility, gravity or blocking state"); return false; }
        if (S.bScriptedCarry)
        {
            // Locked scoop (2026-11-03): out of the solver and unattached (FollowLockedScoop moves it once per frame),
            // at its captured pose relative to the carry anchor.
            if (B->IsSimulatingPhysics() || B->GetAttachParent() || !B->GetComponentTransform()
                .GetRelativeTransform(Crane->GetCarryAnchor()->GetComponentTransform()).Equals(S.CarryRelative,.001))
            { OutWhy=S.CargoId.ToString()+TEXT(" lost its preserved-pose scripted carry"); return false; }
        }
        else if (!B->IsSimulatingPhysics() || B->GetAttachParent())
        { OutWhy=S.CargoId.ToString()+TEXT(" is not a simulated original during carry"); return false; }
        const double BodyMass=(S.bScriptedCarry && B->GetBodyInstance()) ? B->GetBodyInstance()->GetBodyMass() : B->GetMass();
        if (!FMath::IsNearlyEqual(BodyMass,S.CapturedMassKg,FMath::Max(.001,S.CapturedMassKg*1.e-5)))
        { OutWhy=S.CargoId.ToString()+TEXT(" changed mass during carry"); return false; }
        FObservedHull H; H.SolidCm3=S.CaptureShape.SolidCm3;
        for (const FVector& V:S.CaptureShape.HullPoints)
            H.Points.Add(Hinge.InverseTransformPosition(B->GetComponentTransform().TransformPosition(V)));
        if (H.Points.IsEmpty() || !HullInsideBowlWithinSteelSkin(Physical,H))
        {
            FBox Bounds(ForceInit); for (const FVector& V:H.Points) Bounds+=V;
            OutWhy=FString::Printf(TEXT("%s left the physical closed bowl: hull=%s velocity=%s bowl=%s commanded_anchor=%s"),
                *S.CargoId.ToString(),*Bounds.ToString(),*B->GetPhysicsLinearVelocity().ToCompactString(),*Hinge.GetLocation().ToCompactString(),*CurrentAnchor().ToCompactString());
            return false;
        }
    }
    return true;
}

bool UFreqHarborScriptedTransferComponent::BeginLoadOpening()
{
    if (!Crane.IsValid()) return false;
    // The locked scoop returns to the solver here, before the jaws open (2026-11-03). Release the
    // jaw latch and let native contact and gravity discharge the same originals.
    ClearCarryConstraints();
    return Crane->SetJawLatch(false);
}

bool UFreqHarborScriptedTransferComponent::ReleaseSelectedLoad()
{
    // The physical escape opening lets gravity discharge the continuously
    // simulated originals. No cargo state, transform or velocity is commanded.
    if (!Crane.IsValid() || Crane->MinimumJawOpening()<17.8) return false;
    RestoreLoadOverrides();
    SetAcquisitionCCD(false);
    bool bAll=true;
    for (FBodySnapshot& S:Active)
    {
        const UPrimitiveComponent* B=S.Body.Get();
        S.bReleased=B && B->IsSimulatingPhysics()==S.bSimulate && B->IsGravityEnabled()==S.bGravity && !B->GetAttachParent()
            && B->GetCollisionEnabled()==S.Collision;
        S.bCaptured=!S.bReleased;
        bAll &= S.bReleased;
    }
    return bAll;
}

void UFreqHarborScriptedTransferComponent::ClearCarryConstraints()
{
    const double Start=FPlatformTime::Seconds();
    TArray<const UPrimitiveComponent*> Released;
    for (FBodySnapshot& S:Active)
    {
        if (auto* B=S.Body.Get())
        {
            if (S.bScriptedCarry)
            {
                B->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
                B->SetSimulatePhysics(S.bSimulate);
                B->SetEnableGravity(S.bGravity);
                S.bScriptedCarry=false; Released.Add(B);
            }
            B->BodyInstance.SetOverrideIterationCounts(false);
        }
        if (auto* Grip=S.CarryConstraint.Get()) Grip->DestroyComponent();
        S.CarryConstraint.Reset();
    }
    bCarryConstraintsActive=false;
    if (!Released.IsEmpty())
    {
        if (Source.IsValid()) Source->SetGrainsRidingInGrab(Released,false);
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 scoop returned to the solver: run=%s state=%s grains=%d seconds=%.3f"),
            *RunId,StateName(State),Released.Num(),FPlatformTime::Seconds()-Start);
    }
    bScoopLocked=false;
}

void UFreqHarborScriptedTransferComponent::LockScoopForSwing()
{
    // Project owner approved 2026-11-03 02:45 CT ("Lock scoop for the swing"): the measured, captured full scoop rides fixed in the
    // closed grab for the carry and lowering, out of the solver, so the swing no longer simulates ~10,000 grains every
    // frame and no grain can creep into the lip seam on the way (T10 of SC1-20261103T041537Z-F71930B1). Same identities,
    // mass, gravity and collision. VerifyRetained still checks every frame that each grain holds its captured pose and
    // stays inside the closed bowl; BeginLoadOpening returns the scoop to the solver before the jaws open.
    if (!Crane.IsValid() || !Crane->GetCarryAnchor()) return;
    const double Start=FPlatformTime::Seconds();
    const FTransform AnchorWorld=Crane->GetCarryAnchor()->GetComponentTransform();
    TArray<const UPrimitiveComponent*> Riding; Riding.Reserve(Active.Num());
    for (FBodySnapshot& S:Active)
    {
        UPrimitiveComponent* B=S.Body.Get();
        if (!B || S.bScriptedCarry) continue;
        B->SetSimulatePhysics(false);
        S.CarryRelative=B->GetComponentTransform().GetRelativeTransform(AnchorWorld);
        S.bScriptedCarry=true; Riding.Add(B);
    }
    if (Source.IsValid()) Source->SetGrainsRidingInGrab(Riding,true);
    bScoopLocked=!Riding.IsEmpty();
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 scoop locked for the swing: run=%s transfer=%s grains=%d seconds=%.3f"),
        *RunId,*Plan[CurrentEntry].TransferId.ToString(),Riding.Num(),FPlatformTime::Seconds()-Start);
}

void UFreqHarborScriptedTransferComponent::FollowLockedScoop()
{
    // One move per locked grain per frame, after the crane pose: attaching ~10,000 grains to the anchor would move each
    // of them again for every crane joint ApplyPose sets.
    if (!Crane.IsValid() || !Crane->GetCarryAnchor()) return;
    const FTransform AnchorWorld=Crane->GetCarryAnchor()->GetComponentTransform();
    for (const FBodySnapshot& S:Active)
        if (S.bScriptedCarry)
            if (UPrimitiveComponent* B=S.Body.Get()) B->SetWorldTransform(S.CarryRelative*AnchorWorld);
}

void UFreqHarborScriptedTransferComponent::RestoreLoadOverrides()
{
    ClearCarryConstraints();
	for (FBodySnapshot& S : Active)
	{
		UPrimitiveComponent* B = S.Body.Get();
		if (!B || !S.bDampingOverridden) continue;
		B->SetLinearDamping(S.LinearDamping);
		B->SetAngularDamping(S.AngularDamping);
		S.bDampingOverridden = false;
	}
}

bool UFreqHarborScriptedTransferComponent::IsLoadResting() const
{
	for (const FBodySnapshot& S : Active)
	{
		const UPrimitiveComponent* B = S.Body.Get();
		if (!B || !B->IsSimulatingPhysics()) return false;
		if (B->GetPhysicsLinearVelocity().Size() > StableSpeed || B->GetPhysicsAngularVelocityInDegrees().Size() > StableSpin) return false;
	}
	return true;
}

FreqSC1Load::EDelivery UFreqHarborScriptedTransferComponent::ReconcileDischargedLoad(FString& OutWhy, double& OutMaxDrop,
	double& OutMaxDistance, double& OutMassKg) const
{
	OutMaxDrop = 0.0; OutMaxDistance = 0.0; OutMassKg = 0.0;
	const USceneComponent* Anchor = Crane.IsValid() ? Crane->GetCarryAnchor() : nullptr;
	const FVector Target = Plan.IsValidIndex(CurrentEntry) ? Plan[CurrentEntry].TargetAnchorCm : FVector::ZeroVector;
	const bool bRested = StableSeconds >= StableHold;
	TArray<FName> Captured;
	TArray<FreqSC1Load::FMemberState> Observed;
	for (const FBodySnapshot& S : Active)
	{
		Captured.Add(S.CargoId);
		FreqSC1Load::FMemberState M;
		M.Id = S.CargoId;
		M.CapturedMassKg = S.CapturedMassKg;
		const UPrimitiveComponent* B = S.Body.Get();
		M.bFound = B != nullptr;
		if (B)
		{
			M.bStillCarried = !S.bReleased || B->GetAttachParent()!=nullptr || !B->IsSimulatingPhysics();
			M.bInsideHold = IsInsideReceivingHold(B);
			// The task's final rule is complete release inside the receiver.
            // No speed, dwell or recovery condition changes that verdict.
            M.bResting = M.bInsideHold && !M.bStillCarried;
			M.MassKg = B->GetMass();
			OutMassKg += M.MassKg;
			OutMaxDrop = FMath::Max(OutMaxDrop, S.DischargeStartZ - B->Bounds.Origin.Z);
			OutMaxDistance = FMath::Max(OutMaxDistance, FVector::Dist2D(B->Bounds.Origin, Target));
		}
		Observed.Add(M);
	}
	const FreqSC1Load::EDelivery D = FreqSC1Load::ReconcileDelivery(Captured, Observed, &OutWhy);
	if (D == FreqSC1Load::EDelivery::OutsideHold)
		for (int32 I = 0; I < Observed.Num(); ++I)
			if (Observed[I].bFound && !Observed[I].bStillCarried && !Observed[I].bInsideHold)
			{
				// P1.3 (2026-10-27): name the reported member's failing cooked point and plane; the verdict is unchanged.
				const UPrimitiveComponent* B = Active[I].Body.Get();
				double FloorMargin = 0.; int32 Vertex = INDEX_NONE; const TCHAR* Plane = TEXT("-"); FVector Local = FVector::ZeroVector;
				const double Margin = HoldPlaneMargin(B, &FloorMargin, &Vertex, &Plane, &Local);
				OutWhy += FString::Printf(TEXT(" (collision support/vertex %d crosses the %s plane by %.3f cm at receiver-local %s; floor margin %.3f cm)"),
					Vertex, Plane, -Margin, *SC1Vec(Local), FloorMargin);
				AppendDiagnosticLine(TEXT(".release.jsonl"), FString::Printf(TEXT("{\"event\":\"verdict-outside\",\"runId\":\"%s\",\"wallUtc\":\"%s\",\"t\":%.4f,\"body\":%s}"),
					*RunId, *FDateTime::UtcNow().ToIso8601(), GetWorld() ? GetWorld()->GetTimeSeconds() : 0., *DescribeDischargeBody(B)));
				break;
			}
	return D;
}

bool UFreqHarborScriptedTransferComponent::CommitCompletedTransferOnce()
{
	if (!Plan.IsValidIndex(CurrentEntry)) return false;
	const FScriptedTransferEntry& Entry = Plan[CurrentEntry];
	FString Why;
	double MaxDrop = 0.0, MaxDist = 0.0, MassKg = 0.0;
	const FreqSC1Load::EDelivery D = ReconcileDischargedLoad(Why, MaxDrop, MaxDist, MassKg);
    const bool bEligible=bCaptureComplete && bCarryVerified && !bAttemptAbandoned && bDischarged
        && Records.IsValidIndex(CurrentRecordIndex) && Records[CurrentRecordIndex].bQualifiedFull;
	if (!Ledger.Commit(Entry.TransferId, bEligible && CurrentBite.bQualified, D))
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 commit refused: run=%s transfer=%s qualified_full=%s delivery=%s already=%s"), *RunId,
			*Entry.TransferId.ToString(), CurrentBite.bQualified ? TEXT("yes") : TEXT("no"), FreqSC1Load::DeliveryName(D),
			Ledger.Contains(Entry.TransferId) ? TEXT("yes") : TEXT("no"));
		return false;
	}
	FScriptedTransferRecord& Rec = CurrentRecord();
	Rec.Outcome = TEXT("committed");
	Rec.CommittedWorldSeconds = GetWorld()->GetTimeSeconds();
	Rec.RestPositionsCm.Reset();
	FString Members;
	for (const FBodySnapshot& S : Active)
	{
		DeliveredCargo.Add(S.CargoId);
		if (const UPrimitiveComponent* B = S.Body.Get()) Rec.RestPositionsCm.Add(B->Bounds.Origin);
		Members += (Members.IsEmpty() ? TEXT("") : TEXT(",")) + S.CargoId.ToString();
	}
	RepeatedFaults = 0;
	UE_LOG(LogTemp, Display, TEXT("FREQ SC1 transfer committed: run=%s transfer=%s target=%s cargo=[%s] attempt=%d retention_checks=%d completed=%d/%d count=%d mass_kg=%.0f %s max_descent_cm=%.1f"),
		*RunId, *Entry.TransferId.ToString(), *Entry.TargetId.ToString(), *Members, Rec.AttemptIndex, Rec.RetentionChecks,
		GetCompletedTransfers(), RequiredTransfers, Active.Num(), MassKg, *Rec.Fill.ToString(), MaxDrop);
	WriteLedger();
	return true;
}

bool UFreqHarborScriptedTransferComponent::BeginRejectedLoadReturn(const FString& Why)
{
    // A failed load ends this run. No return, regrip or alternate pickup.
    return false;
}

void UFreqHarborScriptedTransferComponent::AbandonAttemptAndRetry(const FString& Why)
{
	RestoreLoadOverrides();
	if (Crane.IsValid()) Crane->SetJawCollision(true);
	FScriptedTransferRecord& Rec = CurrentRecord();
	Rec.Outcome = TEXT("failed");
	if (Rec.FaultReason.IsEmpty()) Rec.FaultReason = Why;
	// Released originals that left the source stay where they lie and are never picked again or counted; those still
	// in the source remain ordinary cargo.
	for (const FBodySnapshot& S : Active)
		if (S.bReleased && !IsInSourceHold(S.Body.Get())) DeliveredCargo.Add(S.CargoId);
	UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 attempt not counted: run=%s transfer=%s attempt=%d reason=%s completed=%d/%d"),
		*RunId, *Rec.TransferId.ToString(), Rec.AttemptIndex, *Why, GetCompletedTransfers(), RequiredTransfers);
	WriteLedger();
}

void UFreqHarborScriptedTransferComponent::ReportTransferFault(const TCHAR* Reason, const char* File, int32 Line)
{
	SetAcquisitionCCD(false);
	const FString Where = FString::Printf(TEXT("%s:%d"), *FPaths::GetCleanFilename(ANSI_TO_TCHAR(File)), Line);
	// The repeat key ignores the measured numbers in the reason, so a fault that keeps recurring is caught.
	FString Category(Reason);
	for (TCHAR& Ch : Category.GetCharArray()) if (FChar::IsDigit(Ch) || Ch == TEXT('.') || Ch == TEXT('-')) Ch = TEXT('#');
	const FString Key = (Plan.IsValidIndex(CurrentEntry) ? Plan[CurrentEntry].TransferId.ToString() : FString()) + TEXT("|") + Category;
	RepeatedFaults = (Key == LastFault) ? RepeatedFaults + 1 : 1;
	LastFault = Key;
	UE_LOG(LogTemp, Error, TEXT("FREQ SC1 FAULT: run=%s transfer=%s state=%s reason=\"%s\" detected_at=%s repeat=%d completed=%d/%d"),
		*RunId, Plan.IsValidIndex(CurrentEntry) ? *Plan[CurrentEntry].TransferId.ToString() : TEXT("-"), StateName(State),
		Reason, *Where, RepeatedFaults, GetCompletedTransfers(), RequiredTransfers);
	if (Records.IsValidIndex(CurrentRecordIndex))
    {
        Records[CurrentRecordIndex].Outcome = TEXT("failed");
		Records[CurrentRecordIndex].FaultReason = FString::Printf(TEXT("%s (detected at %s)"), Reason, *Where);
    }
    Queue.Reset();
	const EScriptedTransferState Previous = State;
	SetState(EScriptedTransferState::RecoverableFault);
	WriteLedger();
	if (!bSequenceStarted) return;
	if (RepeatedFaults >= 2)
	{
		UE_LOG(LogTemp, Error, TEXT("FREQ SC1 LOOP DETECTED: run=%s the same fault repeated %d times; motion paused for a causal repair (from %s)"),
			*RunId, RepeatedFaults, StateName(Previous));
		return;
	}
	// A failed physical bite pauses for a causal correction. Never retry the same hypothesis automatically.
	Queue.Reset();
}

bool UFreqHarborScriptedTransferComponent::ResumePendingTransferAfterRecovery()
{
    // The first failed load is the result; this run cannot resume.
    return false;
}

void UFreqHarborScriptedTransferComponent::WriteLedger()
{
	if (RunId.IsEmpty()) return;
	TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	Root->SetStringField(TEXT("runId"), RunId);
	Root->SetStringField(TEXT("crane"), Crane.IsValid() ? Crane->GetName() : TEXT(""));
	Root->SetStringField(TEXT("assetRoot"), AFreqHarborScriptedCraneActor::AssetRoot());
    Root->SetStringField(TEXT("mode"),Crane.IsValid()&&Crane->IsPresetJawPath()?TEXT("full-load-preset-path-original-cargo"):TEXT("full-load-native-jaw-acquisition-scripted-travel"));
    Root->SetStringField(TEXT("countingRule"),TEXT("qualified-full-contained-supported-original-load; complete same-set supported receiver deposit; one commit per transfer"));
    Root->SetStringField(TEXT("mechanism"),TEXT("physical contact acquisition and unchanged packed full-load qualification; original poses preserved during authorized scripted travel; detach to physics before opening; gravity discharge and complete supported same-set identity/mass reconciliation"));
	Root->SetStringField(TEXT("state"), StateName(State));
	Root->SetNumberField(TEXT("completedTransfers"), GetCompletedTransfers());
	Root->SetNumberField(TEXT("requiredTransfers"), RequiredTransfers);
	Root->SetStringField(TEXT("updatedUtc"), FDateTime::UtcNow().ToIso8601());
	TSharedRef<FJsonObject> Ref = MakeShared<FJsonObject>();
	Ref->SetNumberField(TEXT("referenceSeated"), FullRef.Reference.Seated);
	Ref->SetNumberField(TEXT("referenceSolidM3"), FullRef.Reference.SolidM3);
	Ref->SetNumberField(TEXT("referenceBulkFill"), FullRef.Reference.BulkFill);
	Ref->SetNumberField(TEXT("referenceRimCover"), FullRef.Reference.RimCover);
	Ref->SetNumberField(TEXT("cavityM3"), FullRef.Reference.CavityM3);
	Ref->SetNumberField(TEXT("minBulkFill"), FullRef.MinBulkFill());
	Ref->SetNumberField(TEXT("minSolidM3"), FullRef.MinSolidM3());
	Ref->SetNumberField(TEXT("minRimCover"), FullRef.MinRimCover());
	Ref->SetNumberField(TEXT("bowlRadiusCm"), Bowl.Radius);
	Ref->SetNumberField(TEXT("bowlHalfLengthCm"), Bowl.HalfV);
	Ref->SetNumberField(TEXT("workingRimTopCm"), Bowl.WorkingRimTop);
	Ref->SetNumberField(TEXT("rimDepthCm"), Bowl.RimDepth);
	Root->SetObjectField(TEXT("fullScoopReference"), Ref);
	TArray<TSharedPtr<FJsonValue>> Committed;
	for (const FScriptedTransferEntry& E : Plan)
		if (Ledger.Contains(E.TransferId)) Committed.Add(MakeShared<FJsonValueString>(E.TransferId.ToString()));
	Root->SetArrayField(TEXT("committedTransferIds"), Committed);
	TArray<TSharedPtr<FJsonValue>> Recs;
	for (const FScriptedTransferRecord& R : Records)
	{
		TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
		O->SetStringField(TEXT("transferId"), R.TransferId.ToString());
		O->SetStringField(TEXT("targetId"), R.TargetId.ToString());
		O->SetNumberField(TEXT("attemptIndex"), R.AttemptIndex);
		O->SetStringField(TEXT("outcome"), R.Outcome);
		O->SetStringField(TEXT("faultReason"), R.FaultReason);
		TArray<TSharedPtr<FJsonValue>> Ids;
		for (const FString& Id : R.CargoIds) Ids.Add(MakeShared<FJsonValueString>(Id));
		O->SetArrayField(TEXT("cargoIds"), Ids);
		O->SetNumberField(TEXT("loadCount"), R.CargoIds.Num());
        TArray<TSharedPtr<FJsonValue>> ReturnedIds;
        for (const FString& Id:R.ReturnedSourceCargoIds) ReturnedIds.Add(MakeShared<FJsonValueString>(Id));
        O->SetArrayField(TEXT("returnedSourceCargoIds"),ReturnedIds);
        O->SetNumberField(TEXT("returnedSourceMassKg"),R.ReturnedSourceMassKg);
		O->SetBoolField(TEXT("qualifiedFull"), R.bQualifiedFull);
        O->SetBoolField(TEXT("qualifiedAcquisition"),R.bQualifiedByMethod);
		O->SetStringField(TEXT("qualifyWhy"), R.QualifyWhy);
		O->SetNumberField(TEXT("solidM3"), R.Fill.SolidM3);
		O->SetNumberField(TEXT("bulkFill"), R.Fill.BulkFill);
		O->SetNumberField(TEXT("rimCover"), R.Fill.RimCover);
		O->SetNumberField(TEXT("meanBelowRimCm"), R.Fill.MeanBelowRimCm);
		O->SetNumberField(TEXT("lowerOccupancy"),R.Fill.LowerOccupancy);
		O->SetNumberField(TEXT("middleOccupancy"),R.Fill.MiddleOccupancy);
		O->SetNumberField(TEXT("upperOccupancy"),R.Fill.UpperOccupancy);
		O->SetNumberField(TEXT("capturedMassKg"), R.CapturedMassKg);
		O->SetNumberField(TEXT("deliveredMassKg"), R.DeliveredMassKg);
		O->SetNumberField(TEXT("retentionChecks"), R.RetentionChecks);
        O->SetNumberField(TEXT("retentionActivationMaxCm"),R.RetentionActivationMaxCm);
        O->SetNumberField(TEXT("floorGuardTicks"),R.FloorGuardTicks);
        O->SetNumberField(TEXT("floorCompressionMaxCm"),R.FloorCompressionMaxCm);
		O->SetStringField(TEXT("delivery"), R.Delivery);
		O->SetStringField(TEXT("deliveryWhy"), R.DeliveryWhy);
		O->SetNumberField(TEXT("plannedCount"), R.PlannedCount);
		O->SetNumberField(TEXT("clawYawDeg"), R.ClawYawDeg);
		O->SetNumberField(TEXT("biteHingeZ"), R.BiteHingeZ);
		O->SetNumberField(TEXT("openClearanceCm"), R.OpenClearanceCm);
		O->SetNumberField(TEXT("nearestLeftBehindCm"), R.NearestLeftBehindCm);
		O->SetNumberField(TEXT("releaseSurfaceZ"), R.ReleaseSurfaceZ);
		O->SetNumberField(TEXT("maxDischargeDescentCm"), R.MaxDischargeDropCm);
		O->SetNumberField(TEXT("maxDistanceFromTargetCm"), R.MaxDistanceFromTargetCm);
		O->SetNumberField(TEXT("observedUntilRestS"), R.SettleSeconds);
		O->SetNumberField(TEXT("startedWorldSeconds"), R.StartedWorldSeconds);
		O->SetNumberField(TEXT("capturedWorldSeconds"), R.CapturedWorldSeconds);
		O->SetNumberField(TEXT("releasedWorldSeconds"), R.ReleasedWorldSeconds);
		O->SetNumberField(TEXT("committedWorldSeconds"), R.CommittedWorldSeconds);
		O->SetStringField(TEXT("pickupAnchorCm"), R.PickupAnchorCm.ToCompactString());
		O->SetStringField(TEXT("releaseAnchorCm"), R.ReleaseAnchorCm.ToCompactString());
		TArray<TSharedPtr<FJsonValue>> Rest;
		for (const FVector& P : R.RestPositionsCm) Rest.Add(MakeShared<FJsonValueString>(P.ToCompactString()));
		O->SetArrayField(TEXT("restPositionsCm"), Rest);
		Recs.Add(MakeShared<FJsonValueObject>(O));
	}
	Root->SetArrayField(TEXT("records"), Recs);
	FString Out;
	const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Out);
	FJsonSerializer::Serialize(Root, Writer);
	bLedgerStored = FFileHelper::SaveStringToFile(Out, *LedgerPath);
	if (!bLedgerStored)
		UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 ledger write failed (records kept in memory for reconciliation): %s"), *LedgerPath);
}


bool UFreqHarborScriptedTransferComponent::HasLoadLeftGrab() const
{
    if (!Crane.IsValid()) return false;
    FBox Grab(ForceInit);
    for (UPrimitiveComponent* B : Crane->GetJawCollisionBodies()) if (B) Grab += B->Bounds.GetBox();
    if (!Grab.IsValid) return false;
    Grab = Grab.ExpandBy(FreqSC1Speed::GrabClearCm);
    for (const FBodySnapshot& S : Active)
    {
        const UPrimitiveComponent* B = S.Body.Get();
        if (!B || !S.bReleased || B->Bounds.GetBox().Intersect(Grab)) return false;
        // Landed, not falling or still striking the pile or floor.
        if (B->IsSimulatingPhysics() && B->GetPhysicsLinearVelocity().SizeSquared() > FMath::Square(FreqSC1Speed::LandedSpeedCmS)) return false;
    }
    FString Why; double Drop = 0., Distance = 0., Mass = 0.;
    return ReconcileDischargedLoad(Why, Drop, Distance, Mass) == FreqSC1Load::EDelivery::Complete;
}

void UFreqHarborScriptedTransferComponent::TickOpeningMove(double DeltaSeconds)
{
    // Investor rehearsal 2026-11-04: nothing large moved for the first five minutes. The crane now travels out over the pile
    // as the sitting opens, jaws open, at carry height, and waits there for the survey. Cargo control still starts at Crane
    // Position and the pickup still waits for Cargo Load: this move touches no cargo and selects no load.
    if (bOpeningMoveDone || !Crane.IsValid()) return;
    const UFreqVesselSurveyComponent* Survey = Crane->GetVesselSurvey();
    if (!Survey || !Survey->IsEnabledForRun()) { bOpeningMoveDone = true; return; }
    if (OpeningMoveElapsed < 0.)
    {
        OpeningMoveElapsed = 0.;
        OpeningMoveFrom = CurrentAnchor();
        OpeningMoveTo = FVector(OpeningPileX, OpeningPileY, CarryAnchorZ);
        UE_LOG(LogTemp, Display, TEXT("FREQ SC1 opening move: from %s to %s over %.1f s"), *OpeningMoveFrom.ToCompactString(),
            *OpeningMoveTo.ToCompactString(), OpeningMoveSeconds);
    }
    OpeningMoveElapsed = FMath::Min(OpeningMoveElapsed + DeltaSeconds, OpeningMoveSeconds);
    AFreqHarborScriptedCraneActor::FPose Pose;
    if (!Crane->SolveAnchorPose(FMath::Lerp(OpeningMoveFrom, OpeningMoveTo, Smooth(OpeningMoveElapsed / OpeningMoveSeconds)), Crane->GetPose(), Pose))
    {
        UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 opening move: pose unreachable; the crane waits where it is"));
        bOpeningMoveDone = true;
        return;
    }
    Crane->ApplyPose(Pose);
    if (OpeningMoveElapsed >= OpeningMoveSeconds)
    {
        bOpeningMoveDone = true;
        UE_LOG(LogTemp, Display, TEXT("FREQ SC1 opening move complete: over the pile at %s"), *CurrentAnchor().ToCompactString());
    }
}

bool UFreqHarborScriptedTransferComponent::IsCargoControlAllowed() const
{
    const UFreqVesselSurveyComponent* Survey = Crane.IsValid() ? Crane->GetVesselSurvey() : nullptr;
    return !Survey || !Survey->IsEnabledForRun() || Survey->AllowsCargoControl();
}

bool UFreqHarborScriptedTransferComponent::IsCargoPickupAllowed() const
{
    const UFreqVesselSurveyComponent* Survey = Crane.IsValid() ? Crane->GetVesselSurvey() : nullptr;
    return !Survey || !Survey->IsEnabledForRun() || Survey->AllowsCargoPickup();
}

bool UFreqHarborScriptedTransferComponent::EnsureCustodyRoster(const AFrequencyHarborLoadedCargoBargeActor* InSource,
    FString& OutFailure) const
{
    if (CustodySource.Get() == InSource && !CustodyBodies.IsEmpty()
        && CustodyBodies.Num() == AFrequencyHarborLoadedCargoBargeActor::CargoUnitCount) return true;
    const double Start = FPlatformTime::Seconds();
    CustodyIndex.Reset(); CustodyBodies.Reset(); CustodyMassKg.Reset(); CustodyVolumeCm3.Reset(); CustodyTotalKg = 0.;
    CustodySource.Reset();
    const TArray<UPrimitiveComponent*> Units = InSource->GetCargoUnits();
    if (Units.IsEmpty() || Units.Num() != AFrequencyHarborLoadedCargoBargeActor::CargoUnitCount)
    {
        OutFailure = TEXT("Cargo identity count does not match the initialized source.");
        return false;
    }
    CustodyIndex.Reserve(Units.Num()); CustodyBodies.Reserve(Units.Num());
    CustodyMassKg.Reserve(Units.Num()); CustodyVolumeCm3.Reserve(Units.Num());
    double TotalKg = 0.;
    for (int32 I = 0; I < Units.Num(); ++I)
    {
        UPrimitiveComponent* B = Units[I];
        // Physical mass, and the solid contact volume exactly as the load check measures it (ParcelShapeOf): a grain's
        // analytic contact sphere, otherwise the body's own simple collision. Read once per grain.
        const UBodySetup* Setup = B ? B->GetBodySetup() : nullptr;
        const auto* Grain = Cast<UFreqHarborLooseGrainBodyComponent>(B);
        const double VolumeCm3 = Grain && Grain->NativeContactBodySetup
            ? Grain->NativeContactBodySetup->AggGeom.GetScaledVolume(B->GetComponentScale().GetAbs())
            : Setup ? Setup->AggGeom.GetScaledVolume(B->GetComponentScale()) : 0.;
        const double MassKg = B ? B->GetMass() : 0.;
        if (!B || !FMath::IsFinite(MassKg) || MassKg <= 0. || !FMath::IsFinite(VolumeCm3) || VolumeCm3 <= 0.
            || CustodyIndex.Contains(B->GetFName()))
        {
            CustodyIndex.Reset(); CustodyBodies.Reset(); CustodyMassKg.Reset(); CustodyVolumeCm3.Reset();
            OutFailure = TEXT("Cargo identity, physical mass or solid volume is invalid.");
            return false;
        }
        CustodyIndex.Add(B->GetFName(), I); CustodyBodies.Add(B); CustodyMassKg.Add(MassKg); CustodyVolumeCm3.Add(VolumeCm3);
        TotalKg += MassKg;
    }
    CustodyTotalKg = TotalKg; CustodySource = InSource;
    UE_LOG(LogTemp, Display, TEXT("FREQ SC1 custody roster: grains=%d total_t=%.3f seconds=%.3f"),
        CustodyBodies.Num(), CustodyTotalKg / 1000., FPlatformTime::Seconds() - Start);
    return true;
}

FFreqCargoMassMeasurement UFreqHarborScriptedTransferComponent::MeasureCargoCustody(
    const AFrequencyHarborLoadedCargoBargeActor* InSource, const AFrequencyHarborEmptyBargeActor* InReceiver) const
{
    FFreqCargoMassMeasurement M;
    if (!IsValid(InSource) || !IsValid(InReceiver) || !InSource->IsCargoPhysicsActive()
        || (Source.IsValid() && Source.Get() != InSource) || (Receiver.IsValid() && Receiver.Get() != InReceiver))
    {
        M.Failure = TEXT("Physical cargo, source, receiver or crane is unavailable.");
        return M;
    }
    if (!EnsureCustodyRoster(InSource, M.Failure)) return M;
    // Receiver custody is a committed transfer: its delivery was reconciled grain by grain before the commit.
    double ReceiverKg = 0., ReceiverCm3 = 0., TransitKg = 0.;
    int32 TransitBodies = 0;
    FVector ReceiverMoment = FVector::ZeroVector;
    for (const FName& Id : DeliveredCargo)
    {
        const int32* I = CustodyIndex.Find(Id);
        const UPrimitiveComponent* B = I ? CustodyBodies[*I].Get() : nullptr;
        if (!B) { M.Failure = TEXT("A delivered grain is missing from the cargo roster."); return M; }
        const FVector Centre = B->GetComponentLocation(); // the grain's analytic contact sphere is centred on its origin
        if (!InReceiver->IsInsideReceiverHold(Centre))
        {
            M.Failure = FString::Printf(TEXT("Delivered grain %s left the receiving hold."), *Id.ToString());
            return M;
        }
        ReceiverKg += CustodyMassKg[*I]; ReceiverCm3 += CustodyVolumeCm3[*I]; ReceiverMoment += Centre * CustodyMassKg[*I];
    }
    // In transit: the captured, measured load from the lift check, through its release (ReleaseSelectedLoad clears
    // bCaptured and sets bReleased), until its delivery commits. Before 2026-11-04 a falling load was counted back in the
    // source between release and commit (survey-20261104T002627-7878B338, observations 159, 166, 173, 180).
    for (const FBodySnapshot& S : Active)
    {
        if (!(S.bCaptured || S.bReleased) || DeliveredCargo.Contains(S.CargoId)) continue;
        const int32* I = CustodyIndex.Find(S.CargoId);
        if (!I) { M.Failure = TEXT("A captured grain is missing from the cargo roster."); return M; }
        TransitKg += CustodyMassKg[*I];
        ++TransitBodies;
    }
    M.BodyCount = CustodyBodies.Num();
    M.InTransitBodyCount = TransitBodies;
    M.ReceiverBodyCount = DeliveredCargo.Num();
    M.SourceBodyCount = M.BodyCount - TransitBodies - DeliveredCargo.Num();
    M.TotalTonnes = CustodyTotalKg / 1000.;
    M.InTransitTonnes = TransitKg / 1000.;
    M.ReceiverTonnes = ReceiverKg / 1000.;
    M.SourceTonnes = (CustodyTotalKg - TransitKg - ReceiverKg) / 1000.;
    if (ReceiverKg > 0.) M.ReceiverCenterOfMassCm = ReceiverMoment / ReceiverKg;
    // The moored source is not modelled by the survey (project owner, 2026-11-03); its centre is not measured here.
    M.ReceiverSolidVolumeCm3 = ReceiverCm3;
    M.bValid = true;
    return M;
}

void UFreqHarborScriptedTransferComponent::FollowReceiverHull(const FTransform& Before, const FTransform& After)
{
    // Project owner, 2026-11-03 ("Yes, moor the source"): the receiving barge sinks for real. Grain still simulating rides its steel
    // by contact; delivered grain held at rest is moved with the hull here, in steps, so its supports never leave it.
    if (!Source.IsValid() || DeliveredCargo.IsEmpty()) { bReceiverMovePending = false; return; }
    const bool bStill = Before.Equals(After, 0.);
    if (!bStill)
    {
        if (!bReceiverMovePending) { ReceiverMoveFrom = Before; bReceiverMovePending = true; }
        ReceiverMoveTo = After;
    }
    if (!bReceiverMovePending) return;
    // The most any point of the hold has moved since the held grain last followed: the hold's corners bound it.
    const double HalfL = AFrequencyHarborEmptyBargeActor::HoldHalfLengthCm(), HalfW = AFrequencyHarborEmptyBargeActor::HoldHalfWidthCm();
    double ShiftCm = 0.;
    for (const double X : {-HalfL, HalfL}) for (const double Y : {-HalfW, HalfW})
        for (const double Z : {AFrequencyHarborEmptyBargeActor::HoldFloorSurfaceLocalZCm(), AFrequencyHarborEmptyBargeActor::HoldTopLocalZCm()})
            ShiftCm = FMath::Max(ShiftCm, FVector::Dist(ReceiverMoveFrom.TransformPosition(FVector(X, Y, Z)), ReceiverMoveTo.TransformPosition(FVector(X, Y, Z))));
    if (!bStill && ShiftCm < ReceiverFollowStepCm) return;
    const double Start = FPlatformTime::Seconds();
    const int32 Moved = Source->MoveHeldGrainWithHull(DeliveredCargo, ReceiverMoveFrom, ReceiverMoveTo);
    bReceiverMovePending = false;
    UE_LOG(LogTemp, Display, TEXT("FREQ SC1 receiver hull followed: run=%s held_grains=%d shift_cm=%.3f hull_still=%s seconds=%.3f"),
        *RunId, Moved, ShiftCm, bStill ? TEXT("yes") : TEXT("no"), FPlatformTime::Seconds() - Start);
}

bool UFreqHarborScriptedTransferComponent::OpenStepOutbox()
{
    // Part two, step 2 (2026-11-03): one durable delivery owner per run, as the retired crane kept per session. Without a
    // survey run the ledger alone records the transfers.
    const UFreqVesselSurveyComponent* Survey = Crane.IsValid() ? Crane->GetVesselSurvey() : nullptr;
    if (!Survey || !Survey->IsEnabledForRun() || RunId.IsEmpty()) return false;
    StepClient = MakeShared<FFreqDraftSurveyClient>();
    StepOutbox = MakeShared<FFreqDraftSurveyOutbox>(StepClient.ToSharedRef());
    FString Error;
    if (!StepOutbox->Open(TEXT("sc1-cargo-") + RunId, Error))
    {
        UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 transfer-step outbox unavailable: run=%s %s; the steps cannot be stored"), *RunId, *Error);
        StepOutbox.Reset(); StepClient.Reset();
        bStepRecordFault = true;
        return false;
    }
    PendingSteps.Reset(); InFlightStepEventId.Reset(); bStepInFlight = false;
    CapturedSteps = ConfirmedSteps = StepFailures = 0;
    return true;
}

bool UFreqHarborScriptedTransferComponent::HoldForSourceScan(double DeltaSeconds)
{
    UFreqHarborLidarScanComponent* Scan = Crane.IsValid() ? Crane->GetLidarScan() : nullptr;
    if (!Scan) { ReportTransferFault(TEXT("the drone scanner is unavailable"), __FILE__, __LINE__); return false; }
    if (!bSourceScanRunning)
    {
        if (!BeginSourceScan()) { ReportTransferFault(TEXT("the drone's source scan could not start"), __FILE__, __LINE__); return false; }
        bSourceScanRunning = true;
        return false;
    }
    Scan->TickSweep(DeltaSeconds);
    if (Scan->IsSweeping()) return false;
    bSourceScanRunning = false;
    FinishSourceScan();
    if (!bStepScanRegistered) { ReportTransferFault(TEXT("the drone's source scan returned no measured cargo"), __FILE__, __LINE__); return false; }
    RegisterTransferStep(TEXT("crane_target_accepted"), FString::Printf(TEXT("pickup %s accepted for receiver target %s"),
        *CurrentRecord().PickupAnchorCm.ToCompactString(), *Plan[CurrentEntry].TargetId.ToString()));
    bStepTargetAccepted = true;
    return true;
}

bool UFreqHarborScriptedTransferComponent::BeginSourceScan()
{
    UFreqHarborLidarScanComponent* Scan = Crane->GetLidarScan();
    if (!Scan || !Source.IsValid() || !Plan.IsValidIndex(CurrentEntry)) return false;
    const double Start = FPlatformTime::Seconds();
    const FString Transfer = Plan[CurrentEntry].TransferId.ToString();
    StepOperationId = RunId + TEXT("-") + Transfer;
    StepCargoId = TEXT("grain-") + RunId + TEXT("-") + Transfer;
    bStepScanRegistered = false;
    if (UFreqLidarMonitorComponent* Monitor = Crane->GetLidarMonitor()) Monitor->BeginOperation(StepOperationId, StepCargoId);
    // Source cargo is every grain not yet delivered; the scanner keeps those inside the source hull's footprint.
    TSet<TObjectPtr<UPrimitiveComponent>> Candidates;
    const TArray<UPrimitiveComponent*> Units = Source->GetCargoUnits();
    Candidates.Reserve(Units.Num());
    for (UPrimitiveComponent* Body : Units)
        if (Body && !DeliveredCargo.Contains(Body->GetFName())) Candidates.Add(Body);
    const UStaticMeshComponent* Hull = Source->GetBargeMeshSlot();
    const FBox Bed = Hull ? Hull->Bounds.GetBox() : FBox(ForceInit);
    TSet<TObjectPtr<UPrimitiveComponent>> Bodies;
    FBox Hold(ForceInit);
    Scan->SweepSeconds = FMath::Clamp((double)FreqSC1Speed::CVarScanSeconds.GetValueOnGameThread(), .25, 10.);
    if (!Scan->GatherSourceCargo(Candidates, Bed, Bodies, Hold) || !Scan->BeginSweep(Hold, Bodies, Bed)) return false;
    UE_LOG(LogTemp, Display, TEXT("FREQ SC1 source scan begins: run=%s operation=%s grains=%d hold=%s seconds=%.3f"),
        *RunId, *StepOperationId, Bodies.Num(), *Hold.ToString(), FPlatformTime::Seconds() - Start);
    return true;
}

void UFreqHarborScriptedTransferComponent::FinishSourceScan()
{
    UFreqHarborLidarScanComponent* Scan = Crane->GetLidarScan();
    const UFreqVesselSurveyComponent* Survey = Crane->GetVesselSurvey();
    const FFreqLidarScanResult Result = Scan ? Scan->TakeResult() : FFreqLidarScanResult();
    if (!Result.bValid || !Survey || !StepOutbox.IsValid()) return;
    FStepRecord Record;
    Record.bScan = true;
    FFreqCargoScanEvent& Event = Record.Scan;
    Event.EventId = StepOperationId + TEXT("-source-scan-ready");
    Event.SurveyId = Survey->GetRunId();
    Event.VesselId = Survey->GetVesselId();
    Event.SourceTimestamp = FDateTime::UtcNow().ToIso8601();
    Event.OperationId = StepOperationId;
    Event.CargoId = StepCargoId;
    Event.ScanSchemaVersion = Scan->ScanSchemaVersion;
    Event.BoundsMinCm = Result.MeasuredBoundsCm.Min;
    Event.BoundsMaxCm = Result.MeasuredBoundsCm.Max;
    Event.PointCount = Result.PointCount;
    Event.PointsCm = Result.PointsCm;
    Event.SurfaceTopZCm = Result.SurfaceTopZCm;
    PendingSteps.Add(MoveTemp(Record));
    ++CapturedSteps;
    bStepScanRegistered = true;
    if (UFreqLidarMonitorComponent* Monitor = Crane->GetLidarMonitor()) Monitor->CapturePhase(StepOperationId, TEXT("source_scan_ready"));
    UE_LOG(LogTemp, Display, TEXT("FREQ SC1 transfer step source_scan_ready captured: operation=%s points=%d surface_top_z=%.1f pending=%d"),
        *StepOperationId, Result.PointCount, Result.SurfaceTopZCm, PendingSteps.Num());
}

void UFreqHarborScriptedTransferComponent::RegisterTransferStep(const TCHAR* PhaseId, const FString& Detail)
{
    if (!StepOutbox.IsValid()) return; // no survey run: the ledger alone records the transfer
    const UFreqVesselSurveyComponent* Survey = Crane.IsValid() ? Crane->GetVesselSurvey() : nullptr;
    // A later step never stands alone: without its opening scan the service refuses it.
    if (!Survey || !bStepScanRegistered || StepOperationId.IsEmpty())
    {
        bStepRecordFault = true;
        UE_LOG(LogTemp, Error, TEXT("FREQ SC1 transfer step %s has no opening scan: run=%s operation=%s"), PhaseId, *RunId, *StepOperationId);
        return;
    }
    FStepRecord Record;
    FFreqCargoPhaseEvent& Event = Record.Phase;
    Event.EventId = StepOperationId + TEXT("-") + PhaseId;
    Event.SurveyId = Survey->GetRunId();
    Event.VesselId = Survey->GetVesselId();
    Event.SourceTimestamp = FDateTime::UtcNow().ToIso8601();
    Event.OperationId = StepOperationId;
    Event.CargoId = StepCargoId;
    Event.PhaseId = PhaseId;
    Event.Detail = Detail.Left(240);
    PendingSteps.Add(MoveTemp(Record));
    ++CapturedSteps;
    if (UFreqLidarMonitorComponent* Monitor = Crane->GetLidarMonitor()) Monitor->CapturePhase(StepOperationId, PhaseId);
    UE_LOG(LogTemp, Display, TEXT("FREQ SC1 transfer step %s captured: operation=%s pending=%d"), PhaseId, *StepOperationId, PendingSteps.Num());
}

void UFreqHarborScriptedTransferComponent::PumpTransferSteps()
{
    if (!StepOutbox.IsValid()) return;
    // One record at a time, in the order the physical moments happened: the queue retries with backoff, so several at
    // once would let a later step overtake its predecessor and be refused as out of order.
    if (!bStepInFlight && !PendingSteps.IsEmpty())
    {
        const FStepRecord& Next = PendingSteps[0];
        FString QueueError;
        const bool bQueued = Next.bScan ? StepOutbox->EnqueueCargoScan(Next.Scan, QueueError) : StepOutbox->EnqueueCargoPhase(Next.Phase, QueueError);
        if (!bQueued)
        {
            UE_LOG(LogTemp, Error, TEXT("FREQ SC1 transfer step refused before sending: event=%s %s"), *Next.EventId(), *QueueError);
            bStepRecordFault = true;
            if (UFreqLidarMonitorComponent* Monitor = Crane.IsValid() ? Crane->GetLidarMonitor() : nullptr) Monitor->RecordDeliveryError(QueueError);
            return;
        }
        bStepInFlight = true;
        InFlightStepEventId = Next.EventId();
        StepFailures = 0;
    }
    FString Error;
    const TWeakObjectPtr<UFreqHarborScriptedTransferComponent> WeakSelf(this);
    StepOutbox->Pump([WeakSelf](const FFreqDraftSurveyReply& Reply)
    {
        UFreqHarborScriptedTransferComponent* Self = WeakSelf.Get();
        if (!Self || Reply.EventId != Self->InFlightStepEventId) return;
        UFreqLidarMonitorComponent* Monitor = Self->Crane.IsValid() ? Self->Crane->GetLidarMonitor() : nullptr;
        if (Reply.bSucceeded)
        {
            // The outbox validates the stored payload against this exact event before reporting success.
            if (!Self->PendingSteps.IsEmpty())
            {
                if (Monitor) Monitor->ConfirmPhase(Self->PendingSteps[0].OperationId(), Self->PendingSteps[0].PhaseId());
                UE_LOG(LogTemp, Display, TEXT("FREQ SC1 transfer step stored: event=%s"), *Self->InFlightStepEventId);
                Self->PendingSteps.RemoveAt(0);
                ++Self->ConfirmedSteps;
            }
            FString ArchiveError;
            if (!Self->StepOutbox->ArchiveDelivered(ArchiveError)) Self->bStepRecordFault = true;
            Self->bStepInFlight = false;
            Self->InFlightStepEventId.Reset();
            Self->StepFailures = 0;
            return;
        }
        if (Reply.bOutcomeUnknown) return; // the outbox reconciles this one itself
        if (Reply.HttpStatus == 404 && Reply.ErrorCode == TEXT("EVENT_NOT_FOUND")) return; // not yet stored: the send follows
        UE_LOG(LogTemp, Warning, TEXT("FREQ SC1 transfer step unresolved: event=%s status=%d %s"), *Reply.EventId, Reply.HttpStatus, *Reply.ErrorMessage);
        if (Monitor) Monitor->RecordDeliveryError(Reply.ErrorMessage);
        // The same record and its successors stay intact; a refusal is never a receipt.
        if (++Self->StepFailures >= 5) Self->bStepRecordFault = true;
    }, Error);
}

void UFreqHarborScriptedTransferComponent::WriteClosureTrace(FName Phase, const FVector& CommandedAnchor, double CommandedJawDeg)
{
    // Flight recorder for one pickup: what the grab was commanded to do against what the completed physics step shows
    // (actual jaw angles, hinge pose, stall rise, the recent peak jaw/cargo contacts). Read-only.
    static const bool bTraceParam = FParse::Param(FCommandLine::Get(), TEXT("SC1ClosureTrace"));
    const bool bTrace = bTraceParam || CVarSC1ClosureTrace.GetValueOnGameThread() != 0;
    if (!bTrace || LedgerPath.IsEmpty() || !Crane.IsValid() || !GetWorld()) return;
    const double Now = GetWorld()->GetTimeSeconds();
    if (Now < NextClosureTraceSeconds) return;
    NextClosureTraceSeconds = Now + 0.25;
    const FVector2D Jaws = Crane->GetPhysicsJawAngles();
    const FVector Hinge = Crane->GetClosedBowlTransform().GetLocation();
    FString Contacts = Crane->DescribeJawPhysics();
    Contacts.ReplaceInline(TEXT("\""), TEXT("'")); Contacts.ReplaceInline(TEXT("\n"), TEXT(" "));
    FName Pressed;
    const double Compression = MeasureSourceFloorCompression(&Pressed);
    // P1.3 (2026-10-28): originals whose centre lies inside the closed-bowl envelope (hinge frame at the claw yaw; U across
    // the mouth, V along the hinge), to follow what the bowl holds through a stall and lift. Read-only, centre-based count.
    int32 BowlCount = 0; double BowlMassKg = 0.;
    FString LeftBowl;
    if (Source.IsValid())
    {
        const FTransform BowlFrame(FRotator(0., Crane->GetPose().ClawYawDeg, 0.), Hinge);
        TSet<FName> InBowl;
        for (const UPrimitiveComponent* B : Source->GetCargoUnits())
        {
            if (!B || DeliveredCargo.Contains(B->GetFName())) continue;
            const FVector P = BowlFrame.InverseTransformPosition(B->Bounds.Origin);
            if (FMath::Abs(P.Y) < 158. && P.Z < 20. && P.X * P.X + FMath::Square(FMath::Min(P.Z, 0.)) < 255. * 255.)
            { ++BowlCount; BowlMassKg += B->GetMass(); InBowl.Add(B->GetFName()); }
            else if (ClosureTraceInBowl.Contains(B->GetFName()) && Phase != TEXT("LowerToPick"))
            {
                // Where an original that was inside the envelope one sample ago now is, and the jaw part that last touched it.
                double Age = -1., Impulse = 0.; FName Part; FVector CP = FVector::ZeroVector, CN = FVector::ZeroVector;
                const bool bContact = Crane->FindJawContact(B->GetFName(), Age, Part, CP, CN, Impulse);
                const FVector V = BowlFrame.InverseTransformVector(B->GetPhysicsLinearVelocity());
                LeftBowl += FString::Printf(TEXT("%s%s@U%.0f/V%.0f/Z%.0f/r%.0f v(%.0f,%.0f,%.0f) %s"), LeftBowl.IsEmpty() ? TEXT("") : TEXT(";"),
                    *B->GetName(), P.X, P.Y, P.Z, FMath::Sqrt(P.X * P.X + FMath::Square(FMath::Min(P.Z, 0.))), V.X, V.Y, V.Z,
                    bContact && Age < 1. ? *FString::Printf(TEXT("%s/%.0f"), *Part.ToString(), Impulse) : TEXT("-"));
            }
        }
        ClosureTraceInBowl = MoveTemp(InBowl);
    }
    // P1.3 (2026-10-28): the closure intent, resisted-closure timer, lift base, pinch-rise target and guard hold that the
    // same tick acted on, so command, guard and solved response can be read from one sample.
    const FString Line = FString::Printf(TEXT("{\"runId\":\"%s\",\"transfer\":\"%s\",\"attempt\":%d,\"t\":%.3f,\"wallUtc\":\"%s\",\"phase\":\"%s\",\"cmdAnchor\":[%.2f,%.2f,%.2f],\"closureAnchorZ\":%.2f,\"clearanceCm\":%.2f,\"cmdJaw\":%.3f,\"jaw\":[%.3f,%.3f],\"hinge\":[%.2f,%.2f,%.2f],\"stallCm\":%.2f,\"reliefS\":%.3f,\"closeIntent\":%s,\"stallS\":%.3f,\"liftBaseZ\":%.2f,\"pinchTargetZ\":%.2f,\"guardHold\":%s,\"bowlCount\":%d,\"bowlMassKg\":%.0f,\"leftBowl\":\"%s\",\"floorCompressionCm\":%.2f,\"floorCompressionBody\":\"%s\",\"contacts\":\"%s\"}\n"),
        *RunId, Plan.IsValidIndex(CurrentEntry) ? *Plan[CurrentEntry].TransferId.ToString() : TEXT("-"),
        Records.IsValidIndex(CurrentRecordIndex) ? Records[CurrentRecordIndex].AttemptIndex : 0, Now, *FDateTime::UtcNow().ToIso8601(), *Phase.ToString(),
        CommandedAnchor.X, CommandedAnchor.Y, CommandedAnchor.Z, ClosureAnchorZ, ClosedSourceClearanceCm, CommandedJawDeg,
        Jaws.X, Jaws.Y, Hinge.X, Hinge.Y, Hinge.Z, Crane->GetStallExtractionCm(), Crane->GetJawReliefElapsed(),
        Crane->IsClosureCommanded() ? TEXT("true") : TEXT("false"), Crane->GetClosingStallSeconds(), Crane->GetStallBaseAnchorZ(),
        Crane->GetPinchReliefTargetZ(), bFloorGuardHolding ? TEXT("true") : TEXT("false"), BowlCount, BowlMassKg, *LeftBowl,
        Compression, *Pressed.ToString(), *Contacts);
    FFileHelper::SaveStringToFile(Line, *(LedgerPath + TEXT(".closure.jsonl")),
        FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append);
}

void UFreqHarborScriptedTransferComponent::AppendDiagnosticLine(const TCHAR* Suffix, const FString& Line) const
{
    if (LedgerPath.IsEmpty()) return;
    FFileHelper::SaveStringToFile(Line + TEXT("\n"), *(LedgerPath + Suffix),
        FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append);
}

void UFreqHarborScriptedTransferComponent::WriteFloorGuardSample(const TCHAR* Event, FName Phase, double DeltaSeconds,
    double CommandedJawDeg, double TargetAnchorZ)
{
    // P1.3 (2026-10-27): which watched originals sustain the source-floor guard, where the deepest stand against the
    // finite 12 cm slab, whether a jaw part is touching them, and what the grab was told against what the solved jaws
    // did. One line at each entry and release and once a simulated second while it holds. Read-only.
    if (!Crane.IsValid() || !GetWorld() || LedgerPath.IsEmpty()) return;
    const double Now = GetWorld()->GetTimeSeconds();
    const double SlabTop = SourceFloorTopZ();
    const UPrimitiveComponent* Slab = Source.IsValid() ? Source->GetHoldFloorCollision() : nullptr;
    const FTransform SlabT = Slab ? Slab->GetComponentTransform() : FTransform::Identity;
    const FVector SlabHalf = Slab ? SlabT.GetScale3D() * 50.0 : FVector::ZeroVector;   // /Engine/BasicShapes/Cube is 100 cm
    struct FRow { const UPrimitiveComponent* Body; double Compression, SupportZ; FVector Lowest; };
    TArray<FRow> Rows;
    int32 Over125 = 0, Over250 = 0;
    for (const FFloorGuardBody& G : FloorGuardBodies)
    {
        const UPrimitiveComponent* B = G.Body.Get();
        if (!B || DeliveredCargo.Contains(B->GetFName())) continue;
        const FTransform T = B->GetComponentTransform();
        FVector Lowest(0., 0., TNumericLimits<double>::Max());
        for (const FVector& V : G.HullPoints) { const FVector W = T.TransformPosition(V); if (W.Z < Lowest.Z) Lowest = W; }
        const double C = G.SupportZ - Lowest.Z;
        if (C > .5 * SourceFloorGuardCm) ++Over125;
        if (C > SourceFloorGuardCm) ++Over250;
        Rows.Add({B, C, G.SupportZ, Lowest});
    }
    Rows.Sort([](const FRow& A, const FRow& B) { return A.Compression > B.Compression; });
    FString Deepest;
    for (int32 I = 0; I < FMath::Min(4, Rows.Num()); ++I)
    {
        const FRow& R = Rows[I];
        const FVector SL = Slab ? SlabT.InverseTransformPositionNoScale(R.Lowest) : FVector::ZeroVector;
        double Age = -1., Impulse = 0.; FName Part; FVector Point = FVector::ZeroVector, Normal = FVector::ZeroVector;
        const bool bContact = Crane->FindJawContact(R.Body->GetFName(), Age, Part, Point, Normal, Impulse);
        Deepest += FString::Printf(TEXT("%s{\"id\":\"%s\",\"compressionCm\":%.3f,\"supportZ\":%.3f,\"lowest\":%s,\"gapToSlabTopCm\":%.3f,\"slabLocal\":[%.1f,%.1f],\"overSlab\":%s,\"speedCmS\":%.2f,\"spinDegS\":%.2f,\"awake\":%s,\"jawContact\":%s}"),
            I ? TEXT(",") : TEXT(""), *R.Body->GetName(), R.Compression, R.SupportZ, *SC1Vec(R.Lowest), R.Lowest.Z - SlabTop, SL.X, SL.Y,
            Slab && FMath::Abs(SL.X) <= SlabHalf.X && FMath::Abs(SL.Y) <= SlabHalf.Y ? TEXT("true") : TEXT("false"),
            R.Body->GetPhysicsLinearVelocity().Size(), R.Body->GetPhysicsAngularVelocityInDegrees().Size(),
            R.Body->BodyInstance.IsInstanceAwake() ? TEXT("true") : TEXT("false"),
            bContact ? *FString::Printf(TEXT("{\"ageS\":%.3f,\"part\":\"%s\",\"point\":%s,\"normal\":%s,\"peakImpulse\":%.1f}"),
                Age, *Part.ToString(), *SC1Vec(Point), *SC1Vec(Normal), Impulse) : TEXT("null"));
    }
    const FVector2D Jaws = Crane->GetPhysicsJawAngles();
    AppendDiagnosticLine(TEXT(".guard.jsonl"), FString::Printf(
        TEXT("{\"runId\":\"%s\",\"transfer\":\"%s\",\"attempt\":%d,\"event\":\"%s\",\"phase\":\"%s\",\"wallUtc\":\"%s\",\"t\":%.4f,\"dt\":%.5f,\"holdS\":%.3f,\"holding\":%s,\"cmdJaw\":%.3f,\"jaw\":[%.3f,%.3f],\"closureAnchorZ\":%.3f,\"targetAnchorZ\":%.3f,\"anchorZ\":%.3f,\"hinge\":%s,\"stallCm\":%.2f,\"reliefS\":%.3f,\"slabTopZ\":%.3f,\"watched\":%d,\"over125\":%d,\"over250\":%d,\"deepest\":[%s]}"),
        *RunId, Plan.IsValidIndex(CurrentEntry) ? *Plan[CurrentEntry].TransferId.ToString() : TEXT("-"),
        Records.IsValidIndex(CurrentRecordIndex) ? Records[CurrentRecordIndex].AttemptIndex : 0, Event, *Phase.ToString(),
        *FDateTime::UtcNow().ToIso8601(), Now, DeltaSeconds, GuardHoldStartSeconds >= 0. ? Now - GuardHoldStartSeconds : 0.,
        bFloorGuardHolding ? TEXT("true") : TEXT("false"), CommandedJawDeg, Jaws.X, Jaws.Y, ClosureAnchorZ, TargetAnchorZ,
        CurrentAnchor().Z, *SC1Vec(Crane->GetClosedBowlTransform().GetLocation()), Crane->GetStallExtractionCm(),
        Crane->GetJawReliefElapsed(), SlabTop, Rows.Num(), Over125, Over250, *Deepest));
}

double UFreqHarborScriptedTransferComponent::HoldPlaneMargin(const UPrimitiveComponent* Body, double* OutFloorMargin,
    int32* OutVertex, const TCHAR** OutPlane, FVector* OutReceiverLocal, FVector* OutComponentPoint) const
{
    // The same cooked points, receiver frame and planes as IsInsideReceivingHold, as signed distances (cm).
    if (OutFloorMargin) *OutFloorMargin = TNumericLimits<double>::Max();
    if (!Body || !Receiver.IsValid()) return -TNumericLimits<double>::Max();
    const TArray<FVector>* Points = DiagnosticHullPoints.Find(Body->GetFName());
    if (!Points)
    {
        FreqSC1Load::FParcelShape Shape;
        if (!ParcelShapeOf(Body, Shape)) return -TNumericLimits<double>::Max();
        Points = &DiagnosticHullPoints.Add(Body->GetFName(), Shape.HullPoints);
    }
    const FTransform ReceiverFrame = Receiver->GetHullTransform(), BodyT = Body->GetComponentTransform();
    const double FloorZ = AFrequencyHarborEmptyBargeActor::HoldFloorLocalZCm() - AFreqHarborScriptedCraneActor::GrabContactSkinCm;
    static const TCHAR* Names[4] = { TEXT("end"), TEXT("side"), TEXT("floor"), TEXT("top") };
    double Worst = TNumericLimits<double>::Max(), SolverMinZ=0.;
    const bool bSolver=FreqSC1Containment::ColliderMinimumZ(Body,ReceiverFrame,SolverMinZ);
    for (int32 I = 0; I < Points->Num(); ++I)
    {
        const FVector L = ReceiverFrame.InverseTransformPosition(BodyT.TransformPosition((*Points)[I]));
        const double M[4] = { AFrequencyHarborEmptyBargeActor::HoldHalfLengthCm() - FMath::Abs(L.X),
            AFrequencyHarborEmptyBargeActor::HoldHalfWidthCm() - FMath::Abs(L.Y), (bSolver?SolverMinZ:L.Z) - FloorZ,
            AFrequencyHarborEmptyBargeActor::HoldTopLocalZCm() - L.Z };
        if (OutFloorMargin) *OutFloorMargin = FMath::Min(*OutFloorMargin, M[2]);
        for (int32 P = 0; P < 4; ++P) if (M[P] < Worst)
        {
            Worst = M[P];
            if (OutVertex) *OutVertex = (P==2 && bSolver)?INDEX_NONE:I;
            if (OutPlane) *OutPlane = Names[P];
            if (OutReceiverLocal) *OutReceiverLocal = (P==2 && bSolver)?FVector(L.X,L.Y,SolverMinZ):L;
            if (OutComponentPoint) *OutComponentPoint = (*Points)[I];
        }
    }
    return Worst;
}

FString UFreqHarborScriptedTransferComponent::DescribeDischargeBody(const UPrimitiveComponent* Body) const
{
    double FloorMargin = 0.; int32 Vertex = INDEX_NONE; const TCHAR* Plane = TEXT("-");
    FVector Local = FVector::ZeroVector, Point = FVector::ZeroVector;
    const double Margin = HoldPlaneMargin(Body, &FloorMargin, &Vertex, &Plane, &Local, &Point);
    // The cooked solver convex at that point (0 on its surface, negative inside) shows the measured point is the real collider.
    FString Phi = TEXT("null");
    const UBodySetup* Setup = Body ? const_cast<UPrimitiveComponent*>(Body)->GetBodySetup() : nullptr;
    if (Setup && Setup->AggGeom.ConvexElems.Num() == 1 && Setup->AggGeom.ConvexElems[0].GetChaosConvexMesh().IsValid())
    {
        const FKConvexElem& E = Setup->AggGeom.ConvexElems[0];
        Chaos::FVec3 N;
        Phi = FString::Printf(TEXT("%.4f"), double(E.GetChaosConvexMesh()->PhiWithNormal(
            Chaos::FVec3(E.GetTransform().InverseTransformPosition(Point)), N)));
    }
    const FBodySnapshot* Snap = Active.FindByPredicate([Body](const FBodySnapshot& S) { return S.Body.Get() == Body; });
    double Age = -1., Impulse = 0.; FName Part; FVector CP = FVector::ZeroVector, CN = FVector::ZeroVector;
    const bool bContact = Crane.IsValid() && Crane->FindJawContact(Body->GetFName(), Age, Part, CP, CN, Impulse);
    const FRotator R = Body->GetComponentRotation();
    return FString::Printf(TEXT("{\"id\":\"%s\",\"set\":\"%s\",\"marginCm\":%.3f,\"plane\":\"%s\",\"floorMarginCm\":%.3f,\"vertex\":%d,\"componentPoint\":%s,\"receiverLocal\":%s,\"colliderPhiCm\":%s,\"location\":%s,\"rotation\":[%.4f,%.4f,%.4f],\"velocityCmS\":%s,\"spinDegS\":%.2f,\"awake\":%s,\"ccd\":%s,\"notify\":%s,\"simulating\":%s,\"gravity\":%s,\"collision\":%d,\"attached\":%s,\"linearDamping\":%.3f,\"dischargeStartZ\":%.2f,\"jawContact\":%s}"),
        *Body->GetName(), Snap ? TEXT("captured") : TEXT("delivered"), Margin, Plane, FloorMargin, Vertex, *SC1Vec(Point), *SC1Vec(Local),
        *Phi, *SC1Vec(Body->GetComponentLocation()), R.Pitch, R.Yaw, R.Roll, *SC1Vec(Body->GetPhysicsLinearVelocity()),
        Body->GetPhysicsAngularVelocityInDegrees().Size(), Body->BodyInstance.IsInstanceAwake() ? TEXT("true") : TEXT("false"),
        Body->BodyInstance.bUseCCD ? TEXT("true") : TEXT("false"), Body->BodyInstance.bNotifyRigidBodyCollision ? TEXT("true") : TEXT("false"),
        Body->IsSimulatingPhysics() ? TEXT("true") : TEXT("false"), Body->IsGravityEnabled() ? TEXT("true") : TEXT("false"),
        int32(Body->GetCollisionEnabled()), Body->GetAttachParent() ? TEXT("true") : TEXT("false"), Body->GetLinearDamping(),
        Snap ? Snap->DischargeStartZ : 0.,
        bContact ? *FString::Printf(TEXT("{\"ageS\":%.3f,\"part\":\"%s\",\"point\":%s,\"normal\":%s,\"peakImpulse\":%.1f}"),
            Age, *Part.ToString(), *SC1Vec(CP), *SC1Vec(CN), Impulse) : TEXT("null"));
}

void UFreqHarborScriptedTransferComponent::BeginDischargeTrace()
{
    // Watch the captured set and every earlier delivery from the jaw release to the settle verdict.
    DischargeWatched.Reset(); DischargeDeep.Reset(); DischargeBeyond.Reset(); NextDischargeSummarySeconds = 0.;
    for (const FBodySnapshot& S : Active) if (const UPrimitiveComponent* B = S.Body.Get()) DischargeWatched.Add(B);
    if (Source.IsValid())
        for (const UPrimitiveComponent* B : Source->GetCargoUnits())
            if (B && DeliveredCargo.Contains(B->GetFName())) DischargeWatched.Add(B);
}

void UFreqHarborScriptedTransferComponent::WriteDischargeTrace()
{
    // P1.3 (2026-10-27): each tick from the jaw release to the verdict, the worst containment margin of every watched
    // original. The first tick an original's cooked point passes 0.5 cm below the floor top ("deep"; ordinary resting
    // contact read 0.12 cm or less) or leaves the checked volume ("beyond") is written with its full state. Read-only.
    if (DischargeWatched.IsEmpty() || !Receiver.IsValid() || !Crane.IsValid() || !GetWorld() || LedgerPath.IsEmpty()) return;
    const double Now = GetWorld()->GetTimeSeconds();
    const FVector2D Jaws = Crane->GetPhysicsJawAngles();
    const FString Head = FString::Printf(TEXT("\"runId\":\"%s\",\"transfer\":\"%s\",\"attempt\":%d,\"state\":\"%s\",\"phase\":\"%s\",\"wallUtc\":\"%s\",\"t\":%.4f,\"jaw\":[%.3f,%.3f],\"anchorZ\":%.3f"),
        *RunId, Plan.IsValidIndex(CurrentEntry) ? *Plan[CurrentEntry].TransferId.ToString() : TEXT("-"),
        Records.IsValidIndex(CurrentRecordIndex) ? Records[CurrentRecordIndex].AttemptIndex : 0, StateName(State),
        Queue.IsEmpty() ? TEXT("-") : *Queue[0].Phase.ToString(), *FDateTime::UtcNow().ToIso8601(), Now, Jaws.X, Jaws.Y, CurrentAnchor().Z);
    double Worst = TNumericLimits<double>::Max(); const UPrimitiveComponent* WorstBody = nullptr; const TCHAR* WorstPlane = TEXT("-");
    int32 Deep = 0, Beyond = 0;
    for (const TWeakObjectPtr<const UPrimitiveComponent>& W : DischargeWatched)
    {
        const UPrimitiveComponent* B = W.Get();
        if (!B) continue;
        double FloorMargin = 0.; const TCHAR* Plane = TEXT("-");
        const double M = HoldPlaneMargin(B, &FloorMargin, nullptr, &Plane);
        const bool bDeep = FloorMargin < AFreqHarborScriptedCraneActor::GrabContactSkinCm - .5;
        if (bDeep) ++Deep;
        if (M < 0.) ++Beyond;
        if (M < Worst) { Worst = M; WorstBody = B; WorstPlane = Plane; }
        const TCHAR* Event = nullptr;
        if (bDeep && !DischargeDeep.Contains(B->GetFName())) { DischargeDeep.Add(B->GetFName()); Event = TEXT("deep"); }
        if (M < 0. && !DischargeBeyond.Contains(B->GetFName())) { DischargeBeyond.Add(B->GetFName()); Event = TEXT("beyond"); }
        if (Event)
            AppendDiagnosticLine(TEXT(".release.jsonl"), FString::Printf(TEXT("{\"event\":\"%s\",%s,\"body\":%s}"),
                Event, *Head, *DescribeDischargeBody(B)));
    }
    if (Now < NextDischargeSummarySeconds) return;
    NextDischargeSummarySeconds = Now + .25;
    AppendDiagnosticLine(TEXT(".release.jsonl"), FString::Printf(TEXT("{\"event\":\"summary\",%s,\"watched\":%d,\"worst\":{\"id\":\"%s\",\"marginCm\":%.3f,\"plane\":\"%s\"},\"deepNow\":%d,\"beyondNow\":%d}"),
        *Head, DischargeWatched.Num(), WorstBody ? *WorstBody->GetName() : TEXT("-"), WorstBody ? Worst : 0., WorstPlane, Deep, Beyond));
}

void UFreqHarborScriptedTransferComponent::WriteReleaseSettings(const TCHAR* Stage) const
{
    // The captured set's simulation settings immediately before and after ReleaseSelectedLoad restores them.
    int32 N = 0, Sim = 0, Gravity = 0, CCD = 0, Notify = 0, Attached = 0, Awake = 0;
    double DampMin = SC1Big, DampMax = -SC1Big;
    for (const FBodySnapshot& S : Active)
        if (const UPrimitiveComponent* B = S.Body.Get())
        {
            ++N;
            if (B->IsSimulatingPhysics()) ++Sim;
            if (B->IsGravityEnabled()) ++Gravity;
            if (B->BodyInstance.bUseCCD) ++CCD;
            if (B->BodyInstance.bNotifyRigidBodyCollision) ++Notify;
            if (B->GetAttachParent()) ++Attached;
            if (B->BodyInstance.IsInstanceAwake()) ++Awake;
            DampMin = FMath::Min(DampMin, double(B->GetLinearDamping()));
            DampMax = FMath::Max(DampMax, double(B->GetLinearDamping()));
        }
    const FVector2D Jaws = Crane.IsValid() ? Crane->GetPhysicsJawAngles() : FVector2D::ZeroVector;
    AppendDiagnosticLine(TEXT(".release.jsonl"), FString::Printf(TEXT("{\"event\":\"settings-%s\",\"runId\":\"%s\",\"transfer\":\"%s\",\"wallUtc\":\"%s\",\"t\":%.4f,\"bodies\":%d,\"simulating\":%d,\"gravity\":%d,\"ccd\":%d,\"notify\":%d,\"attached\":%d,\"awake\":%d,\"linearDamping\":[%.3f,%.3f],\"jaw\":[%.3f,%.3f]}"),
        Stage, *RunId, Plan.IsValidIndex(CurrentEntry) ? *Plan[CurrentEntry].TransferId.ToString() : TEXT("-"),
        *FDateTime::UtcNow().ToIso8601(), GetWorld() ? GetWorld()->GetTimeSeconds() : 0., N, Sim, Gravity, CCD, Notify, Attached, Awake,
        N ? DampMin : 0., N ? DampMax : 0., Jaws.X, Jaws.Y));
}

void UFreqHarborScriptedTransferComponent::SettleFinishedGrain()
{
    // Speed fix (2026-11-02): grain the crane had finished with kept simulating until the next pickup, so the
    // moving-grain count climbed every transfer (26K at T02, 44K at T06). Every gate still measures the same simulated
    // bodies: the load, the grab's neighbourhood and, until the load is carried away, the pickup's working area are never held.
    if (!Source.IsValid() || !Crane.IsValid() || !GetWorld() || bFinishedGrainSettled) return;
    const double Now=GetWorld()->GetTimeSeconds();
    if (Now<NextSettleSweepSeconds) return;
    const bool bLoadFinished=IsCargoLoadFinished();
    // Each sweep reads all 662,607 grains, so after the cargo load it runs every 2 s and stops once none simulates.
    NextSettleSweepSeconds=Now+(bLoadFinished?2.:.5);
    const double SweepStart=FPlatformTime::Seconds();
    constexpr double MarginCm=50.;
    TSet<FName> Keep;
    // A finished cargo load has no load in hand: the last committed load is delivered grain like every other (pacing,
    // 2026-11-10). Until then the current load and a rejected load keep simulating, as before.
    if (!bLoadFinished)
    {
        for (const FBodySnapshot& S:Active) Keep.Add(S.CargoId);
        for (const FBodySnapshot& S:RejectedSourceLoad) Keep.Add(S.CargoId);
    }
    TArray<FBox,TInlineAllocator<2>> Exclude;
    FBox Grab(ForceInit);
    for (UPrimitiveComponent* B:Crane->GetJawCollisionBodies()) if (B) Grab+=B->Bounds.GetBox();
    if (Grab.IsValid)
    {
        Grab=Grab.ExpandBy(MarginCm);
        Grab.Max.Z+=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge; // grain resting on the head block rides with the grab
        Exclude.Add(Grab);
    }
    // From the lift on, only the grab's neighbourhood keeps the pickup area simulating (pace fix, 2026-11-02).
    const bool bPickupRunning=State==EScriptedTransferState::SelectingLoad || State==EScriptedTransferState::ClosingAndCapturing
        || State==EScriptedTransferState::RejectingLoad;
    if (bPickupRunning && CurrentWorkBounds.IsValid) Exclude.Add(CurrentWorkBounds.ExpandBy(MarginCm));
    int32 Simulating=0;
    const int32 Held=Source->SettleRestingGrains(Keep,Exclude,&DeliveredCargo,&Simulating);
    if (Held>0) UE_LOG(LogTemp,Display,TEXT("FREQ SC1 settle: run=%s transfer=%s state=%s held=%d still_simulating=%d"),
        *RunId,Plan.IsValidIndex(CurrentEntry)?*Plan[CurrentEntry].TransferId.ToString():TEXT("-"),StateName(State),Held,Simulating);
    if (bLoadFinished && Simulating==0)
    {
        bFinishedGrainSettled=true;
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 settle after cargo load: run=%s every grain held at rest; last sweep seconds=%.3f"),
            *RunId,FPlatformTime::Seconds()-SweepStart);
    }
}

void UFreqHarborScriptedTransferComponent::ReleaseClosedGrabContacts()
{
    if (!ClosedGrabContacts) return;
    if (UWorld* W=ClosedGrabContactWorld.Get())
        if (FPhysScene* Scene=W->GetPhysicsScene())
            if (auto* Solver=Scene->GetSolver()) Solver->UnregisterAndFreeSimCallbackObject_External(ClosedGrabContacts);
    ClosedGrabContacts=nullptr;
    ClosedGrabContactWorld.Reset();
}

void UFreqHarborScriptedTransferComponent::SetAcquisitionCCD(bool bEnable)
{
	ReleaseClosedGrabContacts();
	for (const auto& Pair : AcquisitionCCD) if (UPrimitiveComponent* B=Pair.Key.Get())
	{
		B->SetUseCCD(Pair.Value);
		B->BodyInstance.SetOverrideIterationCounts(false);
		if (const FVector2f* D=AcquisitionDamping.Find(Pair.Key))
		{
			if (B->BodyInstance.LinearDamping!=D->X) B->SetLinearDamping(D->X);
			if (B->BodyInstance.AngularDamping!=D->Y) B->SetAngularDamping(D->Y);
		}
		if (const bool* Notify=AcquisitionNotify.Find(Pair.Key)) B->SetNotifyRigidBodyCollision(*Notify);
	}
	AcquisitionCCD.Reset();
	AcquisitionCCDPending.Reset();
	AcquisitionOtherBodies.Reset();
	AcquisitionNotify.Reset();
	AcquisitionDamping.Reset();
	FloorGuardBodies.Reset();
	if (Source.IsValid()) Source->SetContactRefreshNeighbourhood({});
	if (!bEnable || !Source.IsValid()) return;
	const FVector Centre(CurrentBite.Centre.X,CurrentBite.Centre.Y,0);
	const double FloorTop=SourceFloorTopZ();
	const double ArmStart=FPlatformTime::Seconds();
	for (UPrimitiveComponent* B : Source->GetCargoUnits())
	{
		// Speed fix (2026-11-02): only a simulating original can move during this pickup. A grain held at rest cannot
		// start simulating while it runs (SetSourceWorkingArea ran first and the settle sweep only holds), so CCD, damping,
		// the floor guard and both contact callbacks gain nothing from it. Arming 112,005-129,233 bodies, held ones
		// included, froze one frame for 16.7-20.1 s at T01-T03 of SC1-20261102T202151Z-B7BD373D. The cheap distance and
		// simulation tests run first, so the availability test only sees the few grains that can be armed.
		if (FVector::DistSquared2D(B->Bounds.Origin,Centre)>AcquisitionRadiusCm*AcquisitionRadiusCm || !B->IsSimulatingPhysics()
			|| !IsCargoAvailable(B)) continue;
		AcquisitionCCD.Add(B,B->BodyInstance.bUseCCD);
		AcquisitionDamping.Add(B,FVector2f(B->BodyInstance.LinearDamping,B->BodyInstance.AngularDamping));
		// Contact events and fresh original/original manifolds are needed only here, where the closed load's contact
		// chain and floor guard are observed (option A: hold-wide they cost thousands of grains' physics time).
		AcquisitionNotify.Add(B,B->BodyInstance.bNotifyRigidBodyCollision);
        if(B->IsA<UFreqHarborLooseGrainBodyComponent>())
        {
            if(B->IsSimulatingPhysics() && B->BodyInstance.bUseCCD!=AcquisitionCCDEnabled) AcquisitionCCDPending.Add(B);
        }
        else AcquisitionOtherBodies.Add(B);
        if(!B->IsA<UFreqHarborLooseGrainBodyComponent>())
        {
		    B->SetNotifyRigidBodyCollision(true);
		    B->SetUseCCD(AcquisitionCCDEnabled);
		    B->BodyInstance.SetOverrideIterationCounts(true);
		    B->BodyInstance.SetPositionSolverIterationCount(AcquisitionPositionIterations);
		    B->BodyInstance.SetVelocitySolverIterationCount(AcquisitionVelocityIterations);
        }
		// Watch the same neighbourhood against the source floor, from its resting pose before the descent.
		FreqSC1Load::FParcelShape Shape;
		if (!ParcelShapeOf(B,Shape)) continue;
		FFloorGuardBody& G=FloorGuardBodies.AddDefaulted_GetRef();
		G.Body=B; G.HullPoints=Shape.HullPoints;
		double Lowest=TNumericLimits<double>::Max();
		for (const FVector& V:G.HullPoints) Lowest=FMath::Min(Lowest,B->GetComponentTransform().TransformPosition(V).Z);
		G.SupportZ=FMath::Min(FloorTop,Lowest);
	}
	TArray<UPrimitiveComponent*> Neighbourhood;
	for (const auto& Pair : AcquisitionCCD) if (UPrimitiveComponent* B=Pair.Key.Get()) Neighbourhood.Add(B);
	TArray<UPrimitiveComponent*> GrabBodies;
	if (Crane.IsValid()) for (UPrimitiveComponent* B : Crane->GetJawCollisionBodies()) if (B) GrabBodies.Add(B);
    // SC1-20261101T223051Z-A465C1A3: reason 8 had correct contact data,
    // target=0 and 9.27302 cm of unresolved blade overlap. Chaos clamps the
    // default negative per-body/solver initial-overlap speed to zero in the
    // contact constraint, then subtracts InitialPhi from position correction.
    // Give only the existing blades/end plates the project's established
    // 150 cm/s separation cap. No new contact law, pose, impulse or gate.
    for(UPrimitiveComponent* B:GrabBodies)
    {
        if(!B || !(B->GetName().StartsWith(TEXT("JawBlade")) || B->GetName().StartsWith(TEXT("JawPlateContinuous")))) continue;
        if(!SteelOverlapDefaults.Contains(B))
        {
            FSteelOverlapDefaults Prior;
            Prior.bOverride=B->BodyInstance.GetOverrideMaxDepenetrationVelocity();
            Prior.Speed=B->BodyInstance.GetMaxDepenetrationVelocity();
            SteelOverlapDefaults.Add(B,Prior);
            B->BodyInstance.SetMaxDepenetrationVelocity(150.f);
        }
    }
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 native steel overlap removal: bodies=%d speed_cm_s=150; original settings restored at EndPlay"),SteelOverlapDefaults.Num());
	Source->SetContactRefreshNeighbourhood(Neighbourhood, GrabBodies);
	if (FPhysScene* Scene=GetWorld()?GetWorld()->GetPhysicsScene():nullptr)
	{
		TSet<int32> PlateIds, BladeIds, GrainIds;
        TMap<int32,FVector> InwardAxes;
		FPhysicsCommand::ExecuteRead(Scene,[&]()
		{
			const auto NativeId=[](UPrimitiveComponent* B)
			{
				const FBodyInstance* BI=B?B->GetBodyInstance():nullptr;
				return BI && FPhysicsInterface::IsValid(BI->GetPhysicsActor())
					?BI->GetPhysicsActor()->GetGameThreadAPI().UniqueIdx().Idx:INDEX_NONE;
			};
			for (UPrimitiveComponent* B:GrabBodies)
            {
                const int32 Id=NativeId(B); if (Id==INDEX_NONE) continue;
                FVector Inward=FVector::ZeroVector;
                if (B->GetName().StartsWith(TEXT("JawPlateContinuous")))
                {
                    PlateIds.Add(Id); Inward=B->GetRightVector()*(B->GetName().EndsWith(TEXT("_P"))?-1.:1.);
                }
                else if (B->GetName().StartsWith(TEXT("JawBlade"))) { BladeIds.Add(Id); Inward=B->GetUpVector(); }
                if(!Inward.IsNearlyZero())
                {
                    const FTransform Native=FPhysicsInterface::GetGlobalPose_AssumesLocked(B->GetBodyInstance()->GetPhysicsActor());
                    InwardAxes.Add(Id,Native.InverseTransformVectorNoScale(Inward).GetSafeNormal());
                }
            }
			for (UPrimitiveComponent* B:Neighbourhood)
				if (B->IsA<UFreqHarborLooseGrainBodyComponent>())
					if (const int32 Id=NativeId(B);Id!=INDEX_NONE) GrainIds.Add(Id);
		});
		if (auto* Solver=Scene->GetSolver();Solver && PlateIds.Num()==4 && BladeIds.Num()==2 && !GrainIds.IsEmpty())
		{
			ClosedGrabContactWorld=GetWorld();
			ClosedGrabContacts=Solver->CreateAndRegisterSimCallbackObject_External<FFreqClosedGrabContactCallback>(PlateIds,BladeIds,GrainIds,InwardAxes);
		}
	}
	UE_LOG(LogTemp,Display,TEXT("FREQ SC1 acquisition CCD: %d nearby simulating original bodies (%d watched against the source floor; contact events and fresh pair manifolds here only); baseline restored after acquisition or fault; arm_s=%.2f"),
		AcquisitionCCD.Num(),FloorGuardBodies.Num(),FPlatformTime::Seconds()-ArmStart);
}

int32 UFreqHarborScriptedTransferComponent::RebaselineSourceFloorGuard(FString& OutBodies)
{
    // A fixed physical floor never moves to forgive an existing penetration.
    OutBodies.Reset();
    return 0;
}

double UFreqHarborScriptedTransferComponent::MeasureSourceFloorCompression(FName* OutBody) const
{
    if (!Source.IsValid()) return SourceFloorGuardCm+1.;
    const FTransform FloorFrame=Source->GetHullTransform();
    const double FloorPlane=FreqOpenHopperBarge::HoldFloorZCm+12.;
    double Deepest=0.;
    for (const FFloorGuardBody& G:FloorGuardBodies)
    {
        const UPrimitiveComponent* B=G.Body.Get();
        if (!B || DeliveredCargo.Contains(B->GetFName())) continue;
        double Lowest=0.;
        if (!SC1SolverMinimumZ(B,FloorFrame,Lowest))
        {
            // Unknown native geometry keeps the conservative cooked-hull check.
            Lowest=TNumericLimits<double>::Max();
            const FTransform BodyToFloor=B->GetComponentTransform().GetRelativeTransform(FloorFrame);
            for (const FVector& V:G.HullPoints) Lowest=FMath::Min(Lowest,BodyToFloor.TransformPosition(V).Z);
        }
        const double Compression=FloorPlane-Lowest;
        if (Compression>Deepest) { Deepest=Compression; if (OutBody) *OutBody=B->GetFName(); }
    }
    return Deepest;
}

void UFreqHarborScriptedTransferComponent::NoteSourceFloorCompression(double CompressionCm, FName Body, FName Phase)
{
	if (CompressionCm>SourceFloorEscapeCm && EscapedSourceOriginal.IsNone()) EscapedSourceOriginal=Body;
	if (!Records.IsValidIndex(CurrentRecordIndex)) return;
	FScriptedTransferRecord& Rec=Records[CurrentRecordIndex];
	if (CompressionCm>SourceFloorGuardCm)
	{
		if (Rec.FloorGuardTicks++==0 || CompressionCm>Rec.FloorCompressionMaxCm+2.)
			UE_LOG(LogTemp,Display,TEXT("FREQ SC1 source floor guard: transfer=%s attempt=%d phase=%s original=%s compression_cm=%.2f anchor_z=%.2f grab held and raised; cargo remains simulated"),
				Plan.IsValidIndex(CurrentEntry)?*Plan[CurrentEntry].TransferId.ToString():TEXT("-"),Rec.AttemptIndex,*Phase.ToString(),*Body.ToString(),
				CompressionCm,CurrentAnchor().Z);
	}
	Rec.FloorCompressionMaxCm=FMath::Max(Rec.FloorCompressionMaxCm,CompressionCm);
}
