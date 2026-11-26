// Copyright FREQ Systems. All Rights Reserved.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR
#include "Components/StaticMeshComponent.h"
#include "Editor.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "FreqVesselHydrostatics.h"
#include "FreqVesselWaterQuery.h"
#include "FreqVesselSurveyComponent.h"
#include "Dom/JsonObject.h"
#include "FrequencyHarborEmptyBargeActor.h"
#include "FrequencyHarborLoadedCargoBargeActor.h"
#include "FrequencyHarborWaterActor.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Materials/MaterialInterface.h"
#include "WaterBodyActor.h"
#include "WaterBodyComponent.h"
#include "WaterBodyCustomActor.h"
#include "WaterBodyTypes.h"
#include "WaterWaves.h"
#include "WaterZoneActor.h"

namespace
{
	const TCHAR* QueryErrorName(EWaterBodyQueryError Error)
	{
		switch (Error)
		{
		case EWaterBodyQueryError::WaterBodyNotRegistered: return TEXT("WaterBodyNotRegistered");
		case EWaterBodyQueryError::NullWaterSplineMetadata: return TEXT("NullWaterSplineMetadata");
		default: return TEXT("UnknownError");
		}
	}

	FString TagNames(const TArray<FName>& Tags)
	{
		FString Result;
		for (const FName Tag : Tags) { if (!Result.IsEmpty()) Result += TEXT(","); Result += Tag.ToString(); }
		return Result;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqVesselSurveyWaterQueryTest,
	"FREQUENCY.Harbor.Survey.InstalledWaterSurfaceQuery",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqVesselSurveyWaterQueryTest::RunTest(const FString& Parameters)
{
	// An explicitly isolated headless editor provides the installed level as a
	// read-only reference. Do not launch SIE, alter the water or move a hull here.
	if (!FParse::Param(FCommandLine::Get(), TEXT("FreqSurveyWaterQueryFixture")) || !GEditor || GEditor->PlayWorld)
	{
		AddError(TEXT("Requires -FreqSurveyWaterQueryFixture in an isolated headless editor with SIE stopped."));
		return false;
	}
	UWorld* World = GEditor->GetEditorWorldContext().World();
	if (!World || !World->GetMapName().EndsWith(TEXT("L_FrequencyHarbor_WaterReset")))
	{
		AddError(TEXT("The installed WaterReset map must be loaded as the fixture reference."));
		return false;
	}
	AFrequencyHarborWaterActor* WaterOwner = nullptr;
	AFrequencyHarborLoadedCargoBargeActor* Source = nullptr;
	AFrequencyHarborEmptyBargeActor* Receiver = nullptr;
	int32 OwnerCount = 0, SourceCount = 0, ReceiverCount = 0;
	for (TActorIterator<AFrequencyHarborWaterActor> It(World); It; ++It) { WaterOwner = *It; ++OwnerCount; }
	for (TActorIterator<AFrequencyHarborLoadedCargoBargeActor> It(World); It; ++It) { Source = *It; ++SourceCount; }
	for (TActorIterator<AFrequencyHarborEmptyBargeActor> It(World); It; ++It) { Receiver = *It; ++ReceiverCount; }
	if (!TestEqual(TEXT("One installed harbor water authority"), OwnerCount, 1)
		|| !TestEqual(TEXT("One installed source hull"), SourceCount, 1)
		|| !TestEqual(TEXT("One installed receiving hull"), ReceiverCount, 1)) return false;
	AWaterBodyCustom* NativeBody = WaterOwner->GetNativeWaterBody();
	AddInfo(FString::Printf(TEXT("Installed water authority=%s nativeBody=%s ready=%d"),
		*WaterOwner->GetPathName(), *GetPathNameSafe(NativeBody), WaterOwner->IsNativeWaterReady()));
	const auto DescribeActor = [this](const TCHAR* Role, AActor* Actor)
	{
		if (!Actor) { AddInfo(FString::Printf(TEXT("Water rendering %s is missing"), Role)); return; }
		AddInfo(FString::Printf(TEXT("Water rendering %s actor=%s label=%s hiddenInGame=%d hiddenInEditor=%d tags=[%s] owner=%s bounds=%s"),
			Role, *Actor->GetPathName(), *Actor->GetActorLabel(), Actor->IsHidden(), Actor->IsHiddenEd(), *TagNames(Actor->Tags),
			*GetPathNameSafe(Actor->GetOwner()), *Actor->GetComponentsBoundingBox(true).ToString()));
		TArray<UPrimitiveComponent*> Primitives;
		Actor->GetComponents(Primitives);
		for (UPrimitiveComponent* Primitive : Primitives)
		{
			FString Materials;
			for (int32 Slot = 0; Slot < Primitive->GetNumMaterials(); ++Slot)
			{
				if (!Materials.IsEmpty()) Materials += TEXT(",");
				Materials += FString::Printf(TEXT("%d:%s"), Slot, *GetPathNameSafe(Primitive->GetMaterial(Slot)));
			}
			const UStaticMeshComponent* Static = Cast<UStaticMeshComponent>(Primitive);
			AddInfo(FString::Printf(TEXT("Water primitive=%s registered=%d visible=%d hiddenInGame=%d renderInMainPass=%d tags=[%s] bounds=%s mesh=%s materials=[%s]"),
				*Primitive->GetPathName(), Primitive->IsRegistered(), Primitive->IsVisible(), Primitive->bHiddenInGame, Primitive->bRenderInMainPass,
				*TagNames(Primitive->ComponentTags), *Primitive->Bounds.GetBox().ToString(), *GetPathNameSafe(Static ? Static->GetStaticMesh() : nullptr), *Materials));
		}
	};
	DescribeActor(TEXT("legacy authority"), WaterOwner);
	int32 BodyCount = 0;
	TArray<AWaterBody*> Bodies;
	const EWaterBodyQueryFlags Flags = EWaterBodyQueryFlags::ComputeLocation | EWaterBodyQueryFlags::IncludeWaves;
	for (TActorIterator<AWaterBody> It(World); It; ++It)
	{
		++BodyCount;
		Bodies.Add(*It);
		UWaterBodyComponent* Component = It->GetWaterBodyComponent();
		DescribeActor(TEXT("body"), *It);
		AddInfo(FString::Printf(TEXT("Water body definition=%s legacyOwnerBody=%d registered=%d actorMetadata=%d waveSource=%s"),
			*It->GetPathName(), *It == NativeBody, Component && Component->IsRegistered(), It->GetWaterSplineMetadata() != nullptr, *GetPathNameSafe(It->GetWaterWaves())));
		if (Component)
		{
			AddInfo(FString::Printf(TEXT("Water component=%s material=%s meshOverride=%s zone=%s"),
				*Component->GetPathName(), *GetPathNameSafe(Component->GetWaterMaterial()), *GetPathNameSafe(Component->GetWaterMeshOverride()), *GetPathNameSafe(Component->GetWaterZone())));
			DescribeActor(TEXT("owning zone"), Component->GetWaterZone());
			for (const UPrimitiveComponent* Renderable : Component->GetStandardRenderableComponents())
				AddInfo(FString::Printf(TEXT("Body standard renderable=%s"), *GetPathNameSafe(Renderable)));
		}
	}
	AddInfo(FString::Printf(TEXT("Installed body inventory=%d; previous global-single-body condition=%s"), BodyCount, BodyCount == 1 ? TEXT("satisfied") : TEXT("rejected")));
	if (!TestNotNull(TEXT("Installed authority has its actual native water body"), NativeBody)) return false;

	const auto CheckHull = [this, Flags](AWaterBody* Body, const TCHAR* Label, UStaticMeshComponent* Hull, const FTransform& Pose)
	{
		AddInfo(FString::Printf(TEXT("Installed %s hull pose: %s"), Label, *Pose.ToHumanReadableString()));
		if (!TestNotNull(TEXT("Installed hull mesh component exists"), Hull) || !Hull->GetStaticMesh()) return;
		UWaterBodyComponent* Component = Body->GetWaterBodyComponent();
		if (!TestNotNull(TEXT("Installed water body has a query component"), Component)) return;
		const auto Query = Component->TryQueryWaterInfoClosestToWorldLocation(Pose.GetLocation(), Flags);
		if (!Query.HasValue())
		{
			AddInfo(FString::Printf(TEXT("Installed body=%s query at %s failed: %s"), *Body->GetPathName(), Label, QueryErrorName(Query.GetError())));
			return;
		}
		if (!TestFalse(TEXT("Installed hull center is outside water exclusion volumes"), Query.GetValue().IsInExclusionVolume())) return;
		const double SurfaceZ = Query.GetValue().GetWaterSurfaceLocation().Z;
		TestTrue(TEXT("Actual queried surface height is finite"), FMath::IsFinite(SurfaceZ));
		const auto Geometry = FreqVesselHydrostatics::BuildImportedHopper(Hull->GetStaticMesh());
		const auto Hydro = FreqVesselHydrostatics::Evaluate(Geometry, Pose, SurfaceZ);
		AddInfo(FString::Printf(TEXT("Installed body=%s %s: surfaceZ=%.9f cm localCenterImmersion=%.9f cm displacementValid=%d displacement=%.9f m3 waterplane=%.9f m2 failure=%s"),
			*Body->GetPathName(), Label, SurfaceZ, SurfaceZ - Pose.GetLocation().Z, Hydro.bValid, Hydro.DisplacedVolumeM3, Hydro.WaterplaneAreaM2, *Hydro.Failure));
		if (Hydro.bValid)
		{
			// Arithmetic against the retained first native-run receipt, not a new
			// cargo measurement or an inferred vessel specification. These explicit
			// configured quantities only expose whether the saved immersion can fit.
			const double RetainedCargoTonnes = FCString::Strcmp(Label, TEXT("source")) == 0 ? 584.1526343383772 : 0.0;
			const double ConfiguredBallastTonnes = 97.7324832;
			const double ConfiguredWaterDensityKgM3 = 1000.0;
			const double RemainingTonnes = Hydro.DisplacedVolumeM3 * ConfiguredWaterDensityKgM3 / 1000.0 - RetainedCargoTonnes - ConfiguredBallastTonnes;
			AddInfo(FString::Printf(TEXT("Installed body=%s %s mass budget: configuredDensity=%.1f kg/m3 retainedFirstNativeCargo=%.9f t configuredBallast=%.9f t remainingForLightshipAndOther=%.9f t; diagnostic only, no calibration applied"),
				*Body->GetPathName(), Label, ConfiguredWaterDensityKgM3, RetainedCargoTonnes, ConfiguredBallastTonnes, RemainingTonnes));
		}
	};
	for (AWaterBody* Body : Bodies)
	{
		CheckHull(Body, TEXT("source"), Source->GetBargeMeshSlot(), Source->GetHullTransform());
		CheckHull(Body, TEXT("receiver"), Receiver->GetBargeMeshSlot(), Receiver->GetHullTransform());
	}
	AddInfo(TEXT("The read-only fixture also checks the configured production water query; this is not live physical acceptance."));
	// Regression for the native failure: unrelated legacy water must not prevent
	// reading the explicitly configured ocean beneath the current barges.
	for (const FVector Position : {Source->GetHullTransform().GetLocation(),Receiver->GetHullTransform().GetLocation()})
	{
		const auto Reading=FreqVesselWaterQuery::Sample(World,Position);
		TestTrue(*Reading.Failure,Reading.bValid);
		TestTrue(TEXT("Configured water is the installed WaterReset ocean"),Reading.BodyPath.EndsWith(TEXT(".WaterBodyOcean_1")));
		TestFalse(TEXT("Far-away legacy basin is not used for these barges"),Reading.BodyPath==GetPathNameSafe(NativeBody));
		TestTrue(TEXT("Signed wave height preserves surface minus reference"),
			FMath::IsNearlyEqual(Reading.InstantaneousSurfaceZCm-Reading.ReferencePlaneZCm,Reading.WaveHeightCm,1.e-9));
		TestTrue(TEXT("Native sample retains its own time"),Reading.SampledAt.GetTicks()>0);
		AddInfo(FString::Printf(TEXT("Configured ocean sample: reference=%.9f surface=%.9f signed_wave=%.9f cm"),
			Reading.ReferencePlaneZCm,Reading.InstantaneousSurfaceZCm,Reading.WaveHeightCm));
	}
	TestFalse(TEXT("A missing live world cannot invent a water reading"),FreqVesselWaterQuery::Sample(nullptr,FVector::ZeroVector).bValid);
	TestFalse(TEXT("A point outside the configured ocean is rejected"),FreqVesselWaterQuery::Sample(World,FVector(1.e9,1.e9,0)).bValid);
	// Exercise startup eligibility with the actual installed water and hull pose.
	// Only this unregistered transient component's station references change;
	// neither the placed hull nor the world is moved or saved.
	auto* Survey=NewObject<UFreqVesselSurveyComponent>(Receiver,NAME_None,RF_Transient);
	Survey->Receiver=Receiver;
	Survey->bModelsReady=true;
	Survey->ReceiverModel.WaterSurfaceZCm=FreqVesselWaterQuery::Sample(World,Receiver->GetHullTransform().GetLocation()).ReferencePlaneZCm;
	Survey->HullGeometry=FreqVesselHydrostatics::BuildImportedHopper(Receiver->GetBargeMeshSlot()->GetStaticMesh());
	const auto OriginalStations=Survey->HullGeometry.DraftStations;
	for (auto& Station : Survey->HullGeometry.DraftStations) Station.KeelReferenceLocalCm.Z=10000.0;
	TestTrue(TEXT("Dry initial references allow physical settlement with actual water available"),Survey->RefreshLiveDrafts(false));
	TestFalse(TEXT("Dry initial references cannot become a completed survey reading"),Survey->RefreshLiveDrafts());
	TestFalse(TEXT("Dry initial references remain unavailable to the live draft display"),Survey->HasLiveDraftReadings());
	for (auto& Station : Survey->HullGeometry.DraftStations) Station.KeelReferenceLocalCm.Z=-10000.0;
	TestTrue(TEXT("Immersed references become eligible once physical settlement is finished"),Survey->RefreshLiveDrafts());
	Survey->HullGeometry.DraftStations=OriginalStations;
	for (auto& Station : Survey->HullGeometry.DraftStations)
	{
		Station.MarkBottomLocalCm.X+=1.e9;
		Station.MarkTopLocalCm.X+=1.e9;
	}
	TestFalse(TEXT("Missing native water cannot be excused as initial settlement"),Survey->RefreshLiveDrafts(false));
	Survey->HullGeometry.bDraftStationsValid=false;
	TestFalse(TEXT("Invalid geometry cannot be excused as initial settlement"),Survey->RefreshLiveDrafts(false));
	return true;
}
#endif
