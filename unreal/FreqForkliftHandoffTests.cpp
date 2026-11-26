// Copyright FREQ Systems. All Rights Reserved.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "FreqForkliftHandoff.h"
#include "FrequencyHarborSiteActor.h"
#include "KismetProceduralMeshLibrary.h"
#include "ProceduralMeshComponent.h"
#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "PhysicsEngine/BodySetup.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/WorldSettings.h"
#include "Misc/AutomationTest.h"
#include "Tests/AutomationCommon.h"

namespace
{
	AActor* HandoffTestOwner(UWorld* World)
	{
		AActor* Owner = World->SpawnActor<AActor>();
		USceneComponent* Frame = NewObject<USceneComponent>(Owner, TEXT("HandoffFrame"));
		Frame->SetMobility(EComponentMobility::Movable);
		Owner->SetRootComponent(Frame);
		Frame->RegisterComponent();
		return Owner;
	}

	UStaticMeshComponent* AddBlockingBox(AActor* Owner, const TCHAR* Name,
		const FVector& Size, const FTransform& Pose)
	{
		UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
		UStaticMeshComponent* Box = NewObject<UStaticMeshComponent>(Owner, FName(Name));
		Box->SetMobility(EComponentMobility::Movable);
		Box->SetupAttachment(Owner->GetRootComponent());
		Box->SetStaticMesh(Cube);
		Box->SetCollisionProfileName(TEXT("BlockAll"));
		Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Box->SetCollisionObjectType(ECC_WorldStatic);
		Box->RegisterComponent();
		Box->SetWorldTransform(FTransform(Pose.GetRotation(), Pose.GetLocation(), Size / 100.0));
		return Box;
	}

	// Production trailer approach in the layout's frame (the same numbers
	// FrequencyHarborSiteActor::EnsureForkliftHandoff derives from the placed semi):
	// the seated semi root 0.9 cm above grade, the level V15 platform (deck top 146 above
	// the root seat) from the sill to the tip 375 cm behind it, the mobile approach ramp
	// from the tip down to its toe at u = 0, and the interior floor top 145 above the seat.
	constexpr double SemiRootSeatCm = 0.9;

	FFreqForkliftHandoff::FLayout TestLayout()
	{
		using FSite = AFrequencyHarborSiteActor;
		const FSite::FFreqApproachRampProfile& Approach = FSite::ApproachRampProfile();
		FFreqForkliftHandoff::FLayout L;
		// Nonzero world coordinates catch the former invalid FBox union with origin.
		L.TipWorld = FVector(4200, 3100, 0);
		L.Inward = FVector(0, -1, 0);
		L.GradeZ = 120;
		L.FloorZ = L.GradeZ + SemiRootSeatCm + FSite::TerminalInteriorFloorTopZ;
		const double DeckTop = SemiRootSeatCm + FSite::TerminalPlatformDeckTopZ;
		const double Run = Approach.RunToPlatformTipCm();
		const double SillU = Run + (FSite::TerminalSillY - FSite::TerminalPlatformTipY);
		L.ProfileCm = {
			FVector2D(0.0, Approach.ToeTopCm),
			FVector2D(Approach.LeadLengthCm, Approach.KinkTopCm()),
			FVector2D(Run, DeckTop + Approach.LipThicknessCm),
			FVector2D(Run + Approach.LipOverlapCm, DeckTop + Approach.LipThicknessCm),
			FVector2D(Run + Approach.LipOverlapCm, DeckTop),
			FVector2D(SillU, DeckTop),
			FVector2D(SillU, FSite::TerminalInteriorFloorTopZ + SemiRootSeatCm),
		};
		L.SillU = SillU;
		L.RampDeg = Approach.MainDeg;
		L.SillRunCm = SillU;
		L.PalletU = -380;
		L.StartU = -1050;
		// Drive-in loading, configured as the site does from the measured trailer structure (project owner, 2026-11-08): the
		// front bulkhead's inner face and a container mast 14.5 cm under the interior ceiling.
		for (int32 Index = 0; Index < FSite::TerminalTrailerStructureCount; ++Index)
		{
			const FSite::FFreqTrailerStructureBox& Part = FSite::MeasuredTerminalTrailerStructure()[Index];
			if (FCString::Strcmp(Part.Name, TEXT("front_bulkhead")) == 0) L.FarWallInsideCm = Part.Box.Min.Y - FSite::TerminalSillY;
			if (FCString::Strcmp(Part.Name, TEXT("interior_ceiling")) == 0) L.MastTopCm = Part.Box.Min.Z - FSite::TerminalInteriorFloorTopZ - 14.5;
		}
		return L;
	}

	/** The synthetic semi root frame of the layout: local +Y along Inward, seated 0.9 cm above grade. */
	FTransform TestSemiRootTransform(const FFreqForkliftHandoff::FLayout& L)
	{
		const FVector Sill = L.TipWorld + L.Inward * L.SillU;
		const FQuat Rotation = FRotationMatrix::MakeFromYZ(L.Inward, FVector::UpVector).ToQuat();
		// The sill pin sits at local Y -1468: the root is that far along +Inward from it.
		const FVector Root = Sill + L.Inward * (-AFrequencyHarborSiteActor::TerminalSillY);
		return FTransform(Rotation, FVector(Root.X, Root.Y, L.GradeZ + SemiRootSeatCm));
	}

	struct FTravelSurfaces
	{
		UStaticMeshComponent* ApproachRamp = nullptr;
		TArray<TObjectPtr<UStaticMeshComponent>> PlatformParts;
		TArray<TObjectPtr<UPrimitiveComponent>> TrailerStructure;
	};

	FTravelSurfaces AddTravelSurfaces(AActor* Owner, const FFreqForkliftHandoff::FLayout& L)
	{
		FTravelSurfaces Surfaces;
		AddBlockingBox(Owner, TEXT("Apron"), FVector(6000, 6000, 40),
			FTransform(FVector(L.TipWorld.X, L.TipWorld.Y, L.GradeZ - 20)));
		const FTransform SemiRoot = TestSemiRootTransform(L);
		// Staged production geometry: the level V15 platform parts and the approach ramp,
		// with their authored UCX collision.
		AFrequencyHarborSiteActor::CreateLevelPlatformParts(Owner, Owner->GetRootComponent(), SemiRoot, Surfaces.PlatformParts);
		Surfaces.ApproachRamp = AFrequencyHarborSiteActor::CreateApproachRamp(Owner, Owner->GetRootComponent(),
			FVector(L.TipWorld.X, L.TipWorld.Y, L.GradeZ), L.Inward, TEXT("ApproachRamp"));
		// The measured trailer structure (posts, header, sill, floor, walls, roof, bulkhead)
		// in the same frame: the doorway and the interior the load must actually pass.
		AFrequencyHarborSiteActor::CreateTerminalTrailerStructure(Owner, Owner->GetRootComponent(), &SemiRoot, TEXT("TrailerStructure"), Surfaces.TrailerStructure);
		return Surfaces;
	}

	/** Height above grade of the first blocking surface under a route point, by line trace (simple collision). */
	double SurfaceUnder(UWorld* World, const FFreqForkliftHandoff::FLayout& L, double U, double LateralCm, FString& Component)
	{
		const FVector Lateral = FVector::CrossProduct(FVector::UpVector, L.Inward);
		const FVector Top = FVector(L.TipWorld.X, L.TipWorld.Y, L.GradeZ + 400.0) + L.Inward * U + Lateral * LateralCm;
		FHitResult Hit;
		FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqTestSurfaceUnder), false);
		if (!World->LineTraceSingleByChannel(Hit, Top, Top - FVector(0, 0, 600.0), ECC_Visibility, Params))
		{
			Component = TEXT("none");
			return -DBL_MAX;
		}
		Component = Hit.GetComponent() ? Hit.GetComponent()->GetName() : TEXT("unknown");
		return Hit.ImpactPoint.Z - L.GradeZ;
	}

	bool RunUntil(FFreqForkliftHandoff& Handoff, FTestWorldWrapper& World,
		FFreqForkliftHandoff::EStage Target, int32 MaxSteps = 7000)
	{
		for (int32 Step = 0; Step < MaxSteps; ++Step)
		{
			if (Handoff.GetStage() == Target || Handoff.GetStage() == FFreqForkliftHandoff::EStage::Blocked) return true;
			Handoff.Tick(0.033);
			World.TickTestWorld(0.033f);
		}
		return false;
	}

	// Production warehouse geometry in the layout's frame: the facade instance sits 587 cm
	// behind the platform tip (v12 outer toe 300 cm in front of the wall, 287 cm of apron to
	// the tip), 5 cm above grade as the placed WaterReset instance is, yawed 180 degrees so
	// its local -Y interior faces away from the trailer, with the driven lane (local X -625)
	// on the layout centreline.
	// Semi standoff 730 + 27 cm from the rear to the tip = 757 cm of flat apron between
	// the outer transition's toe (300 cm in front of the wall) and the trailer ramp tip.
	constexpr double FacadeU = -1057.0;
	// The site seats the facade base on the apron grade (the serialized 5 cm hover is
	// reconciled at binding time), so the platform rises from grade.
	constexpr double FacadeSeatAboveGradeCm = 0.0;

	FTransform TestFacadeTransform(const FFreqForkliftHandoff::FLayout& L)
	{
		return FTransform(FRotator(0.0, 180.0, 0.0).Quaternion(),
			FVector(L.TipWorld.X - AFrequencyHarborSiteActor::BayDriveLaneOffsetX,
				L.TipWorld.Y + L.Inward.Y * FacadeU, L.GradeZ + FacadeSeatAboveGradeCm));
	}

	FFreqForkliftHandoff::FLayout PlatformLayout()
	{
		FFreqForkliftHandoff::FLayout L = TestLayout();
		// Same staging as FrequencyHarborSiteActor::EnsureForkliftHandoff: pallet on its
		// 3 cm source rails 90 cm before the approach toe (first blade contact only once
		// the rear axle is off the dock ramp's toe lip), loader on the bay slab (back edge
		// at FacadeU - 525, rear axle 113 cm behind the root, 45 cm margin).
		L.PalletU = -90.0;
		L.PalletRestCm = 3.0;
		L.StartU = (FacadeU - AFrequencyHarborSiteActor::BayInteriorSlabDepthCm) + 113.0 + 45.0;
		return L;
	}

	void SetQueryBlocking(UPrimitiveComponent* Component)
	{
		Component->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
		Component->SetCollisionObjectType(ECC_WorldStatic);
		Component->SetCollisionResponseToAllChannels(ECR_Ignore);
		Component->SetCollisionResponseToChannel(ECC_WorldStatic, ECR_Block);
		Component->SetCollisionResponseToChannel(ECC_WorldDynamic, ECR_Block);
		Component->SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
		Component->SetGenerateOverlapEvents(false);
	}

	/** The facade seated so the lane is the bay's FAR opening (local X +625): the flat far slab behind
	 *  the bare threshold, as at bay 3's inner door. */
	FTransform TestFarDoorFacadeTransform(const FFreqForkliftHandoff::FLayout& L)
	{
		return FTransform(FRotator(0.0, 180.0, 0.0).Quaternion(),
			FVector(L.TipWorld.X + AFrequencyHarborSiteActor::BayDriveLaneOffsetX,
				L.TipWorld.Y + L.Inward.Y * FacadeU, L.GradeZ + FacadeSeatAboveGradeCm));
	}

	// Builds the measured bay platform from the site owner's own description (the same
	// numbers the placed WaterReset actor configures), so the regression runs the
	// production geometry rather than a flat replacement slab. bFarDoor seats the facade
	// with the lane at its far opening and adds the site's far-door transitions.
	TArray<UPrimitiveComponent*> AddMeasuredBayPlatform(AActor* Owner, const FFreqForkliftHandoff::FLayout& L,
		bool bFarDoor = false, double WallU = FacadeU)
	{
		TArray<UPrimitiveComponent*> Members;
		FTransform Facade = bFarDoor ? TestFarDoorFacadeTransform(L) : TestFacadeTransform(L);
		Facade.AddToTranslation(L.Inward * (WallU - FacadeU));
		const auto* Boxes = AFrequencyHarborSiteActor::MeasuredBayPlatformBoxes();
		for (int32 Index = 0; Index < AFrequencyHarborSiteActor::BayPlatformBoxCount; ++Index)
		{
			UBoxComponent* Box = NewObject<UBoxComponent>(Owner, FName(*FString::Printf(TEXT("BayPlatform_%s"), Boxes[Index].Name)));
			Box->SetMobility(EComponentMobility::Movable);
			Box->SetupAttachment(Owner->GetRootComponent());
			Box->SetBoxExtent(Boxes[Index].Extent, false);
			Box->RegisterComponent();
			Box->SetWorldLocationAndRotation(Facade.TransformPosition(Boxes[Index].Center), Facade.GetRotation());
			SetQueryBlocking(Box);
			Members.Add(Box);
		}
		const auto* Ramps = bFarDoor ? AFrequencyHarborSiteActor::MeasuredFarDoorRamps() : AFrequencyHarborSiteActor::MeasuredBayPlatformRamps();
		for (int32 Index = 0; Index < AFrequencyHarborSiteActor::BayPlatformRampCount; ++Index)
		{
			UProceduralMeshComponent* Ramp = NewObject<UProceduralMeshComponent>(Owner, FName(*FString::Printf(TEXT("BayRamp_%s"), Ramps[Index].Name)));
			Ramp->SetMobility(EComponentMobility::Movable);
			Ramp->SetupAttachment(Owner->GetRootComponent());
			Ramp->bUseAsyncCooking = false;
			Ramp->bUseComplexAsSimpleCollision = true;
			Ramp->RegisterComponent();
			TArray<FVector> Vertices; TArray<int32> Triangles;
			AFrequencyHarborSiteActor::BuildBayPlatformRampMesh(Ramps[Index], Facade, Vertices, Triangles);
			TArray<FVector> Normals; TArray<FVector2D> UVs; UVs.Init(FVector2D::ZeroVector, Vertices.Num());
			TArray<FProcMeshTangent> Tangents;
			UKismetProceduralMeshLibrary::CalculateTangentsForMesh(Vertices, Triangles, UVs, Normals, Tangents);
			TArray<FLinearColor> Colors; Colors.Init(FLinearColor::White, Vertices.Num());
			Ramp->CreateMeshSection_LinearColor(0, Vertices, Triangles, Normals, UVs, Colors, Tangents, true);
			SetQueryBlocking(Ramp);
			Members.Add(Ramp);
		}
		return Members;
	}

	// Independent of the handoff's own guards: every wheel's rolling sphere must rest
	// (within 2 cm) on an upward-facing blocking surface of the named family.
	bool WheelsBearOn(UWorld* World, const FFreqForkliftHandoff& Handoff, const TCHAR* SurfaceNameContains, FString& OutDetail)
	{
		const FFreqForkliftMachine& Machine = Handoff.GetMachine();
		FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqTestWheelBearing), false);
		TArray<USceneComponent*> Parts;
		Machine.GetRoot()->GetChildrenComponents(true, Parts);
		for (USceneComponent* Part : Parts)
			if (UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(Part)) Query.AddIgnoredComponent(Primitive);
		for (int32 Wheel = 0; Wheel < 4; ++Wheel)
		{
			const auto Part = static_cast<FFreqForkliftMachine::EPart>(FFreqForkliftMachine::FrontLeftWheel + Wheel);
			const UProceduralMeshComponent* Mesh = Machine.GetPart(Part);
			// Rolling radius exactly as the handoff measures it: the visible tyre's own
			// half-extent, never smaller than any closed collision member.
			double Radius = FMath::Max(Mesh->CalcBounds(FTransform::Identity).BoxExtent.X,
				Mesh->CalcBounds(FTransform::Identity).BoxExtent.Z);
			for (const FBox& Member : Machine.GetPartMemberBounds(Part))
				Radius = FMath::Max(Radius, FMath::Max(Member.GetExtent().X, Member.GetExtent().Z));
			const FVector Center = Mesh->GetComponentLocation();
			FHitResult Hit;
			const bool bHit = World->SweepSingleByChannel(Hit, Center + FVector(0, 0, 8), Center - FVector(0, 0, 8),
				FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(Radius), Query);
			const FString Name = bHit && Hit.GetComponent() ? Hit.GetComponent()->GetName() : TEXT("none");
			const bool bNamedSurface = FCString::Strlen(SurfaceNameContains) == 0 || Name.Contains(SurfaceNameContains);
			// Contact direction from the impact point to the sphere centre: the true bearing
			// normal of a rolling wheel on a face, a slope or an edge.
			const double BearingZ = bHit ? (Hit.Location - Hit.ImpactPoint).GetSafeNormal().Z : 0.0;
			if (!bHit || Hit.bStartPenetrating || BearingZ < 0.8 || FMath::Abs(Hit.Location.Z - Center.Z) > 2.0
				|| !bNamedSurface)
			{
				OutDetail = FString::Printf(TEXT("wheel %d centre=(%.1f,%.1f,%.1f) radius=%.1f hit=%d surface=%s impact_z=%.1f location_z=%.1f bearing_z=%.3f pen=%d named=%d"),
					Wheel, Center.X, Center.Y, Center.Z, Radius, bHit ? 1 : 0, *Name, bHit ? Hit.ImpactPoint.Z : -9999.0,
					bHit ? Hit.Location.Z : -9999.0, BearingZ, bHit && Hit.bStartPenetrating ? 1 : 0, bNamedSurface ? 1 : 0);
				return false;
			}
		}
		return true;
	}

	// Independent of the handoff: neither blade's contact solid may overlap any platform member.
	bool BladesOverlapPlatform(UWorld* World, const FFreqForkliftHandoff& Handoff, const TArray<UPrimitiveComponent*>& Members,
		double LiftOffsetCm, FString& OutDetail)
	{
		for (const UBoxComponent* Fork : Handoff.GetMachine().GetForkContactComponents())
		{
			const FTransform Pose(Fork->GetComponentQuat(), Fork->GetComponentLocation() + FVector(0, 0, LiftOffsetCm));
			for (UPrimitiveComponent* Member : Members)
			{
				if (Member->OverlapComponent(Pose.GetLocation(), Pose.GetRotation(), FCollisionShape::MakeBox(Fork->GetUnscaledBoxExtent())))
				{
					OutDetail = FString::Printf(TEXT("%s (lift offset %.1f) overlaps %s"), *Fork->GetName(), LiftOffsetCm, *Member->GetName());
					return true;
				}
			}
		}
		return false;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffBuildTest,
	"FREQUENCY.Harbor.Forklift.HandoffBuild", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffBuildTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	const auto L = TestLayout();
	// The staged machine is validated against real ground at creation; build the apron.
	AddTravelSurfaces(Owner, L);
	FFreqForkliftHandoff Handoff;
	if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
	TestTrue(FString::Printf(TEXT("The staged start pose is physically valid: %s"), *Handoff.GetFailureReason()),
		Handoff.GetStage() == FFreqForkliftHandoff::EStage::SettleSource);
	UStaticMeshComponent* Pallet = Handoff.GetPalletBody();
	TestTrue(TEXT("Pallet is an independent simulating body"), Pallet && Pallet->IsSimulatingPhysics() && !Pallet->GetAttachParent());
	TestTrue(TEXT("At least four actual supply bodies ride the pallet"), Handoff.GetCargoBodies().Num() >= 4);
	for (const auto& Cargo : Handoff.GetCargoBodies())
		TestTrue(TEXT("Each supply body is physical and unattached"), Cargo.IsValid() && Cargo->IsSimulatingPhysics() && !Cargo->GetAttachParent());
	if (Pallet)
	{
		const FTransform Frame = Pallet->GetComponentTransform();
		for (double Y : {-47.0, 47.0})
		{
			FHitResult Hit;
			TestFalse(TEXT("An actual collision-free fork channel runs through the pallet"),
				Pallet->LineTraceComponent(Hit, Frame.TransformPosition(FVector(-80, Y, 15)),
					Frame.TransformPosition(FVector(80, Y, 15)), FCollisionQueryParams()));
			TestTrue(TEXT("A solid deck bears above each fork channel"),
				Pallet->LineTraceComponent(Hit, Frame.TransformPosition(FVector(0, Y, 20)),
					Frame.TransformPosition(FVector(0, Y, 35)), FCollisionQueryParams()));
			TestTrue(TEXT("Bearing is the underside of the deck, not cargo"),
				FMath::Abs(Frame.InverseTransformPosition(Hit.ImpactPoint).Z - 26) < 0.6);
		}
		TestTrue(TEXT("Pallet bounds do not incorrectly include the world origin"), Pallet->Bounds.GetBox().Min.X > 4000);
	}
	TestTrue(TEXT("Source stand length follows the insertion axis"),
		FMath::Abs(Handoff.GetPalletSupportPort()->GetForwardVector() | L.Inward) > 0.999);
	TestTrue(TEXT("Receiver stand length follows the insertion axis"),
		FMath::Abs(Handoff.GetReceivingPort()->GetForwardVector() | L.Inward) > 0.999);
	TestFalse(TEXT("Arrival cannot initially count as deposit"), Handoff.IsPalletInsideTrailer());
	TestFalse(TEXT("Initial rest on the stand is not source separation"), Handoff.HasSourceSeparation());
	// Removing one load body must reject the production job, not permit box-only pickup.
	Handoff.GetCargoBodies()[0]->DestroyComponent();
	AddExpectedError(TEXT("a required pallet, supply, machine or support body is missing"), EAutomationExpectedErrorFlags::Contains, 1);
	Handoff.Tick(0.033);
	TestTrue(TEXT("Missing supplies stop the operation"), Handoff.GetStage() == FFreqForkliftHandoff::EStage::Blocked);
	Handoff.Destroy();
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftMeasuredMotionTest,
	"FREQUENCY.Harbor.Forklift.MeasuredMotionSpeed", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftMeasuredMotionTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	const auto L = PlatformLayout();
	AddTravelSurfaces(Owner, L);
	AddMeasuredBayPlatform(Owner, L);
	FFreqForkliftHandoff Handoff;
	if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
	World.BeginPlayInTestWorld();
	World.TickTestWorld(0.5f);
	if (!TestTrue(TEXT("Real source support permits the approach"),
		RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Approach)
		&& Handoff.GetStage() == FFreqForkliftHandoff::EStage::Approach)) return false;
	USceneComponent* Root = Handoff.GetMachine().GetRoot();
	if (!TestNotNull(TEXT("The production machine root exists"), Root)) return false;
	for (double TickSeconds : { 0.033, 0.25, 0.5 })
	{
		const FVector Before = Root->GetComponentLocation();
		Handoff.Tick(TickSeconds);
		const double ActualCmPerSec = FVector::Distance(Before, Root->GetComponentLocation()) / TickSeconds;
		TestTrue(TEXT("The production root advances toward the original load"), ActualCmPerSec > 0.0);
		TestTrue(TEXT("Reported speed matches actual displacement over full engine time"),
			FMath::IsNearlyEqual(Handoff.GetDriveSpeedCmPerSec(), ActualCmPerSec, 1.e-8));
		World.TickTestWorld(0.033f);
	}
	Handoff.Tick(0.0);
	TestEqual(TEXT("A nonadvancing tick reports no motion"), Handoff.GetDriveSpeedCmPerSec(), 0.0);
	Handoff.GetCargoBodies()[0]->DestroyComponent();
	AddExpectedError(TEXT("a required pallet, supply, machine or support body is missing"), EAutomationExpectedErrorFlags::Contains, 1);
	Handoff.Tick(0.25);
	TestTrue(TEXT("The missing body still blocks the real job"), Handoff.GetStage() == FFreqForkliftHandoff::EStage::Blocked);
	TestEqual(TEXT("A blocked machine reports no motion"), Handoff.GetDriveSpeedCmPerSec(), 0.0);
	Handoff.Destroy();
	TestEqual(TEXT("A destroyed machine retains no old speed"), Handoff.GetDriveSpeedCmPerSec(), 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqPalletStockToteTest,
	"FREQUENCY.Harbor.Forklift.PalletStockTote", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** The IBC tote load (supplies kit v3, September 21, 2026): one caged body centred on the same fork
 *  pallet, inside the deck, with its own convex collision, bearing on the deck boards; a sandbag
 *  load for the trailer chain is a single layer. */
bool FFreqPalletStockToteTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	FFreqPalletStock Tote;
	if (!TestTrue(FString::Printf(TEXT("A tote load builds: %s"), *Tote.GetFailureReason()),
		Tote.Create(Owner, Owner->GetRootComponent(), FTransform(FVector(0, 0, 200)), TEXT("ToteTest"), FFreqPalletStock::ECargoKind::Totes, false))) return false;
	TestEqual(TEXT("A tote pallet carries exactly one caged body"), Tote.GetCargoBodies().Num(), 1);
	UStaticMeshComponent* Body = Tote.GetCargoBodies()[0].Get();
	UStaticMeshComponent* Pallet = Tote.GetPalletBody();
	if (!TestNotNull(TEXT("The tote body exists"), Body) || !TestNotNull(TEXT("The pallet exists"), Pallet)) return false;
	const FBox ToteBox = Body->Bounds.GetBox();
	const FBox DeckBox = Pallet->Bounds.GetBox();
	TestTrue(TEXT("The tote base rests on the pallet deck top"), FMath::Abs(ToteBox.Min.Z - (DeckBox.Min.Z + FFreqPalletStock::DeckTopCm)) < 2.0);
	TestTrue(TEXT("The tote footprint lies inside the deck"), ToteBox.Min.X >= DeckBox.Min.X - 1.0 && ToteBox.Max.X <= DeckBox.Max.X + 1.0
		&& ToteBox.Min.Y >= DeckBox.Min.Y - 1.0 && ToteBox.Max.Y <= DeckBox.Max.Y + 1.0);
	TestTrue(TEXT("The tote stands about a metre tall"), FMath::IsNearlyEqual(ToteBox.GetSize().Z, 100.0, 2.0));
	TestTrue(TEXT("The tote mesh carries its own convex collision"),
		Body->GetStaticMesh() && Body->GetStaticMesh()->GetBodySetup() && Body->GetStaticMesh()->GetBodySetup()->AggGeom.ConvexElems.Num() >= 1);
	TestTrue(TEXT("The tote is judged supported on the deck"), Tote.IsCargoSupported());
	TestTrue(TEXT("The tote load has mass"), Body->GetMass() > 100.0f);
	Tote.Destroy();
	FFreqPalletStock Sandbags;
	if (TestTrue(TEXT("A single-layer sandbag load builds"), Sandbags.Create(Owner, Owner->GetRootComponent(), FTransform(FVector(0, 500, 200)), TEXT("SandbagTest"), FFreqPalletStock::ECargoKind::BerthSupplies, false, true)))
		TestEqual(TEXT("A carried sandbag load is one layer of four sacks"), Sandbags.GetCargoBodies().Num(), 4);
	Sandbags.Destroy();
	return true;
}

// The live u=-900 reject: the placed WaterReset site keeps its reconciled apron slab
// as a serialized visible section with the constructor's NoCollision body, so the
// production wheel query found nothing under the loader. The site owner must give
// that existing slab real bearing in a game world without rebuilding or saving it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqApronBearingSurfaceTest,
	"FREQUENCY.Harbor.Forklift.ApronBearingSurface", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqApronBearingSurfaceTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AFrequencyHarborSiteActor* Site = World.GetTestWorld()->SpawnActor<AFrequencyHarborSiteActor>();
	UProceduralMeshComponent* Apron = Site ? Site->GetBerthApron() : nullptr;
	if (!TestNotNull(TEXT("The site owns its apron slab"), Apron)) return false;
	const FFreqFirstBerthZoneContract Zones = Site->GetFoundationMatrix().BuildZoneContract();
	// Reproduce the placed actor's serialized state: the zone-contract slab as one
	// visible section created without collision data, body left at NoCollision.
	TArray<FVector> Vertices; TArray<int32> Triangles; TArray<FVector> Normals;
	TArray<FVector2D> UVs; TArray<FProcMeshTangent> Tangents;
	UKismetProceduralMeshLibrary::GenerateBoxMesh(Zones.BerthApron.ExtentCm, Vertices, Triangles, Normals, UVs, Tangents);
	for (FVector& V : Vertices) V += Zones.BerthApron.CenterCm;
	TArray<FLinearColor> Colors; Colors.Init(FLinearColor::Gray, Vertices.Num());
	Apron->CreateMeshSection_LinearColor(0, Vertices, Triangles, Normals, UVs, Colors, Tangents, false);
	Apron->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	// The handoff's own wheel-bearing query at the loader's measured warehouse start
	// (wheel 0 centre and rolling radius from the live layout log).
	const FVector WheelCentre(-338.0, 12873.2, Zones.ApronGradeTopZCm + 49.6 + 0.15);
	auto WheelBears = [&](FHitResult& Hit)
	{
		FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqApronBearingTest), false);
		return World.GetTestWorld()->SweepSingleByChannel(Hit, WheelCentre + FVector(0, 0, 8), WheelCentre - FVector(0, 0, 8),
				FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(49.6), Query)
			&& !Hit.bStartPenetrating && Hit.ImpactNormal.Z >= 0.8 && FMath::Abs(Hit.Location.Z - WheelCentre.Z) <= 2.0;
	};
	FHitResult Before;
	TestFalse(TEXT("The serialized slab alone bears nothing: the live u=-900 reject"), WheelBears(Before));

	Site->EnsureApronBearingSurface();
	TestTrue(TEXT("The site reports its bearing surface ready"), Site->IsApronBearingSurfaceReady());
	FHitResult After;
	TestTrue(TEXT("Wheel 0 finds actual ground bearing at the warehouse start"), WheelBears(After));
	TestTrue(TEXT("The bearing is the apron slab itself"), After.GetComponent() == Apron);
	TestTrue(TEXT("Contact lies on the graded apron top"), FMath::IsNearlyEqual(After.ImpactPoint.Z, Zones.ApronGradeTopZCm, 0.5));
	// Pallet and supplies are physics bodies staged just above grade; the slab must bear them too.
	FHitResult Body;
	FCollisionQueryParams BodyQuery(SCENE_QUERY_STAT(FreqApronBearingBody), false);
	TestTrue(TEXT("A physics-body footprint settles onto the slab, not through it"),
		World.GetTestWorld()->SweepSingleByChannel(Body, FVector(-250, 12231.7, 200), FVector(-250, 12231.7, 100),
			FQuat::Identity, ECC_PhysicsBody, FCollisionShape::MakeBox(FVector(60, 85, 15)), BodyQuery)
		&& Body.GetComponent() == Apron && FMath::IsNearlyEqual(Body.ImpactPoint.Z, Zones.ApronGradeTopZCm, 0.5));
	// Repeating the presentation path must not duplicate the slab or lose bearing.
	Site->EnsureApronBearingSurface();
	TestEqual(TEXT("One slab section remains"), Apron->GetNumSections(), 1);
	FHitResult Again;
	TestTrue(TEXT("Bearing persists across repeated presentation"), WheelBears(Again));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftGarageExitRecordedFramesTest,
	"FREQUENCY.Harbor.Forklift.GarageExitRecordedFrames", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftGarageExitRecordedFramesTest::RunTest(const FString& Parameters)
{
	using S = FFreqForkliftHandoff::EStage;
	// September 30 WaterReset: start -1397, slab back -1555, facade wall -1030.
	// The steady 33 ms route check missed the live block at the inner-ramp crest.
	// Reuse the production closed-prism mesh and floor members; no flat substitute.
	for (int32 Door = 0; Door < 2; ++Door)
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		auto L = PlatformLayout();
		L.TipWorld = FVector(Door == 0 ? -185.0 : -6185.0, 11262.0, 0.0);
		L.StartU = -1397.0;
		L.NamePrefix = Door == 0 ? TEXT("RecordedGarageStationOne") : TEXT("RecordedGarageStationTwo");
		L.Cargo = Door == 0 ? FFreqPalletStock::ECargoKind::MaintenanceDrums : FFreqPalletStock::ECargoKind::SurveyEquipment;
		AddTravelSurfaces(Owner, L);
		const auto Platform = AddMeasuredBayPlatform(Owner, L, false, -1030.0);
		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L))
		{ AddError(Handoff.GetFailureReason()); return false; }
		FString Detail;
		if (!TestTrue(FString::Printf(TEXT("Recorded bay starts with four supported wheels: %s"), *Detail),
			WheelsBearOn(World.GetTestWorld(), Handoff, TEXT("driven_floor_slab"), Detail))) return false;
		UStaticMeshComponent* OriginalPallet = Handoff.GetPalletBody();
		const FVector SourcePosition = OriginalPallet->GetComponentLocation();
		World.BeginPlayInTestWorld();
		for (int32 Step = 0; Step < 1200 && Handoff.GetStage() != S::Engage && Handoff.GetStage() != S::Blocked; ++Step)
		{
			const double Dt = Step % 3 == 0 ? 0.197 : Step % 3 == 1 ? 0.370 : 0.620;
			Handoff.Tick(Dt);
			World.TickTestWorld(static_cast<float>(Dt));
			if (Handoff.GetStage() == S::Approach)
			{
				if (!WheelsBearOn(World.GetTestWorld(), Handoff, TEXT(""), Detail))
				{ AddError(FString::Printf(TEXT("Recorded garage lost wheel support: %s"), *Detail)); return false; }
				if (BladesOverlapPlatform(World.GetTestWorld(), Handoff, Platform, 0.0, Detail))
				{ AddError(FString::Printf(TEXT("Recorded garage blade intersected retained platform: %s"), *Detail)); return false; }
			}
		}
		if (!TestTrue(FString::Printf(TEXT("Long-frame garage exit reaches original pallet: door=%d stage=%s reason=%s"),
			Door, Handoff.GetStageName(), *Handoff.GetFailureReason()), Handoff.GetStage() == S::Engage)) return false;
		TestTrue(TEXT("Garage traversal leaves the ready original pallet on its source"),
			Handoff.GetPalletBody() == OriginalPallet && OriginalPallet->IsSimulatingPhysics()
			&& !OriginalPallet->GetAttachParent() && FVector::Dist(SourcePosition, OriginalPallet->GetComponentLocation()) < 2.0);
		TestTrue(TEXT("The machine reaches the real fork pockets"), Handoff.HasUsableForkEngagement());
		TestTrue(TEXT("The original load lifts from its real source supports"),
			RunUntil(Handoff, World, S::CarryUp) && Handoff.GetStage() == S::CarryUp && Handoff.HasSourceSeparation());
		Handoff.Destroy();
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffRouteClearanceTest,
	"FREQUENCY.Harbor.Forklift.HandoffRouteClearance", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffRouteClearanceTest::RunTest(const FString& Parameters)
{
	// 1. The actual raised warehouse platform, production layout: the loader starts on
	//    the bay floor slab, both blades clear the threshold, every wheel rides the
	//    slab -> inner transition -> threshold -> outer transition -> apron, engages the
	//    staged pallet and lifts it. Expectations are independent queries, not the
	//    handoff's own guards.
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		const auto L = PlatformLayout();
		AddTravelSurfaces(Owner, L);
		const TArray<UPrimitiveComponent*> Platform = AddMeasuredBayPlatform(Owner, L);
		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
		TestTrue(FString::Printf(TEXT("The staged start pose is physically valid: %s"), *Handoff.GetFailureReason()),
			Handoff.GetStage() == FFreqForkliftHandoff::EStage::SettleSource);
		FString Detail;
		const bool bStartBearing = WheelsBearOn(World.GetTestWorld(), Handoff, TEXT("driven_floor_slab"), Detail);
		TestTrue(FString::Printf(TEXT("All four wheels bear on the bay floor slab at the start: %s"), *Detail), bStartBearing);
		// The root frame sits about 1 cm below the wheel contact plane (authored V11 origin).
		const double RootZ = Handoff.GetMachine().GetRoot()->GetComponentLocation().Z;
		TestTrue(FString::Printf(TEXT("The start pose is seated on the raised slab, not on the apron plane beneath it (root_z=%.1f)"), RootZ),
			RootZ > L.GradeZ + FacadeSeatAboveGradeCm + 11.0 - 2.0 && RootZ < L.GradeZ + FacadeSeatAboveGradeCm + 11.0 + 2.0);
		// Blades: the V11 machine's 16 cm blocks, lowered to rest height, crossed the 24 cm threshold
		// ahead of a machine standing on the slab. Task 07's V12 forged tines are 6 cm (contact 20.32..26.32,
		// the same 26.32 top): at rest they already clear it, and the staged carriage height still does.
		const double Lift = Handoff.GetMachine().GetLiftHeightCm();
		TestTrue(TEXT("The carriage is staged above rest height"), Lift > 1.0);
		const bool bRestCrosses = BladesOverlapPlatform(World.GetTestWorld(), Handoff, Platform, -Lift, Detail);
		TestFalse(FString::Printf(TEXT("At rest height the V12 tines clear the platform: %s"), *Detail), bRestCrosses);
		const bool bStagedCrosses = BladesOverlapPlatform(World.GetTestWorld(), Handoff, Platform, 0.0, Detail);
		TestFalse(FString::Printf(TEXT("At the staged height both blades clear every platform member: %s"), *Detail), bStagedCrosses);
		World.BeginPlayInTestWorld();
		// Drive to engagement, checking support and blade clearance the whole way.
		bool bCrossedCrest = false;
		const FFreqForkliftMachine& Machine = Handoff.GetMachine();
		const UProceduralMeshComponent* FrontWheel = Machine.GetPart(FFreqForkliftMachine::FrontLeftWheel);
		double FrontRadius = FMath::Max(FrontWheel->CalcBounds(FTransform::Identity).BoxExtent.X, FrontWheel->CalcBounds(FTransform::Identity).BoxExtent.Z);
		for (const FBox& Member : Machine.GetPartMemberBounds(FFreqForkliftMachine::FrontLeftWheel))
			FrontRadius = FMath::Max(FrontRadius, FMath::Max(Member.GetExtent().X, Member.GetExtent().Z));
		int32 Step = 0;
		for (; Step < 9000 && Handoff.GetStage() != FFreqForkliftHandoff::EStage::Engage
			&& Handoff.GetStage() != FFreqForkliftHandoff::EStage::Blocked; ++Step)
		{
			Handoff.Tick(0.033);
			World.TickTestWorld(0.033f);
			if (Step % 15 == 0 && Handoff.GetStage() == FFreqForkliftHandoff::EStage::Approach)
			{
				if (!WheelsBearOn(World.GetTestWorld(), Handoff, TEXT(""), Detail))
				{ AddError(FString::Printf(TEXT("Wheel support lost during approach at step %d: %s"), Step, *Detail)); return false; }
				if (BladesOverlapPlatform(World.GetTestWorld(), Handoff, Platform, 0.0, Detail))
				{ AddError(FString::Printf(TEXT("Blade crosses the platform during approach at step %d: %s"), Step, *Detail)); return false; }
				// Front tyre contact plane at the 24 cm threshold crest (facade seat + 24).
				bCrossedCrest |= FrontWheel->GetComponentLocation().Z - FrontRadius > L.GradeZ + FacadeSeatAboveGradeCm + 24.0 - 1.0;
			}
		}
		TestTrue(FString::Printf(TEXT("The loader reaches fork engagement across the platform: stage=%s reason=%s"),
			Handoff.GetStageName(), *Handoff.GetFailureReason()), Handoff.GetStage() == FFreqForkliftHandoff::EStage::Engage);
		TestTrue(TEXT("The wheels actually climbed the 24 cm threshold crest on the way out"), bCrossedCrest);
		const bool bEngagedCrosses = BladesOverlapPlatform(World.GetTestWorld(), Handoff, Platform, 0.0, Detail);
		TestTrue(FString::Printf(TEXT("Both blades sit in the pallet pockets clear of the platform: %s"), *Detail),
			!bEngagedCrosses && Handoff.HasUsableForkEngagement());
		TestTrue(TEXT("The loaded lift separates the pallet from its source rails"),
			RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::CarryUp) && Handoff.GetStage() == FFreqForkliftHandoff::EStage::CarryUp
			&& Handoff.HasSourceSeparation());
		// Loaded exit: carry until every wheel has left the platform for the apron. The
		// machine stops later at the trailer ramp toe; that mast/ramp interface is the
		// separate step-2 requirement and is not judged here.
		for (Step = 0; Step < 4000 && Handoff.GetStage() == FFreqForkliftHandoff::EStage::CarryUp; ++Step)
		{
			Handoff.Tick(0.033);
			World.TickTestWorld(0.033f);
			if (WheelsBearOn(World.GetTestWorld(), Handoff, TEXT("Apron"), Detail)) break;
		}
		const bool bOnApron = WheelsBearOn(World.GetTestWorld(), Handoff, TEXT("Apron"), Detail);
		TestTrue(FString::Printf(TEXT("Loaded, the machine descends the outer transition onto the apron with all four wheels bearing: stage=%s reason=%s detail=%s"),
			Handoff.GetStageName(), *Handoff.GetFailureReason(), *Detail),
			Handoff.GetStage() == FFreqForkliftHandoff::EStage::CarryUp && bOnApron);
		TestTrue(TEXT("The load is still carried after the descent"), Handoff.HasSourceSeparation() && Handoff.HasCargoSupport());
		Handoff.Destroy();
	}

	// 2. Invalid wheel/platform interface: a 15 cm curb on the slab in the front-left
	//    tyre's track only (outside the 150 cm mast, under the 208 cm body's 43 cm
	//    clearance). A 49.6 cm wheel can roll over a bump under a fifth of its radius;
	//    this edge is steeper than that, so the wheel must reject it as a solid rather
	//    than be lifted over it.
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		const auto L = PlatformLayout();
		AddTravelSurfaces(Owner, L);
		AddMeasuredBayPlatform(Owner, L);
		// Ahead of the staged front tyre's leading edge (axle 78 cm ahead of the root plus
		// the 49.6 cm rolling radius) so the contact is swept motion, not the start pose.
		// The machine's local +Y (its left) is world -X on this route.
		const double CurbU = L.StartU + 170.0;
		AddBlockingBox(Owner, TEXT("LaneCurb"), FVector(28, 20, 15),
			FTransform(L.TipWorld + L.Inward * CurbU + FVector(-90.0, 0, L.GradeZ + FacadeSeatAboveGradeCm + 11.0 + 7.5)));
		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
		TestTrue(FString::Printf(TEXT("The staged start pose is valid before the curb: %s"), *Handoff.GetFailureReason()),
			Handoff.GetStage() == FFreqForkliftHandoff::EStage::SettleSource);
		World.BeginPlayInTestWorld();
		// Only the curb contact is an expected rejection; any other block stays an error.
		AddExpectedError(TEXT("Wheel against LaneCurb"), EAutomationExpectedErrorFlags::Contains, 1);
		TestTrue(TEXT("The curbed operation terminates"), RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Blocked));
		const bool bCurbByWheel = Handoff.GetFailureReason().Contains(TEXT("Wheel against LaneCurb"));
		TestTrue(TEXT("A wheel, not a label, rejects the curb"), bCurbByWheel);
		TestFalse(TEXT("Obstruction never counts as a delivery"), Handoff.IsPalletInsideTrailer());
		Handoff.Destroy();
	}

	// 3. Invalid blade height: a beam across the lane at the travelling blades' height. The
	//    blades cannot pass under it and the advance stops at the blade contact.
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		const auto L = PlatformLayout();
		AddTravelSurfaces(Owner, L);
		AddMeasuredBayPlatform(Owner, L);
		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
		TestTrue(FString::Printf(TEXT("The staged start pose is valid before the beam: %s"), *Handoff.GetFailureReason()),
			Handoff.GetStage() == FFreqForkliftHandoff::EStage::SettleSource);
		// Beyond the staged blade tips (409.5 cm ahead of the root) at the blades' actual
		// travelling height, so the swept blades meet it before the mast can.
		const double BeamU = L.StartU + 500.0;
		const double BladeTop = Handoff.GetMachine().GetForkContactBoundsWorld().Max.Z;
		AddBlockingBox(Owner, TEXT("LowBeam"), FVector(300, 20, 10),
			FTransform(L.TipWorld + L.Inward * BeamU + FVector(0, 0, BladeTop - 8.0)));
		World.BeginPlayInTestWorld();
		AddExpectedError(TEXT("ForkContact_0 against LowBeam"), EAutomationExpectedErrorFlags::Contains, 1);
		TestTrue(TEXT("The obstructed blades terminate the operation"), RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Blocked));
		const bool bBeamByBlade = Handoff.GetFailureReason().Contains(TEXT("ForkContact_0 against LowBeam"));
		TestTrue(TEXT("A blade solid rejects the beam"), bBeamByBlade);
		Handoff.Destroy();
	}

	// 4. Retained negative check: a solid post in the lane is rejected by the swept blades.
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		const auto L = PlatformLayout();
		AddTravelSurfaces(Owner, L);
		AddMeasuredBayPlatform(Owner, L);
		const double WallU = -450;
		AddBlockingBox(Owner, TEXT("WarehousePost"), FVector(300, 20, 500),
			FTransform(L.TipWorld + L.Inward * WallU + FVector(0, 0, L.GradeZ + 250)));
		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
		World.BeginPlayInTestWorld();
		AddExpectedError(TEXT("ForkContact_0 against WarehousePost"), EAutomationExpectedErrorFlags::Contains, 1);
		TestTrue(TEXT("The obstructed operation terminates"), RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Blocked));
		TestTrue(TEXT("Swept movement rejects the solid post"), Handoff.GetFailureReason().Contains(TEXT("WarehousePost")));
		const double TipU = FVector::DotProduct(Handoff.GetMachine().GetForkTipWorld() - L.TipWorld, L.Inward);
		TestTrue(TEXT("Neither tine passes through the post"), TipU < WallU - 8.0);
		TestFalse(TEXT("Obstruction never counts as a delivery"), Handoff.IsPalletInsideTrailer());
		Handoff.Destroy();
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffTrailerTransferTest,
	"FREQUENCY.Harbor.Forklift.HandoffTrailerTransfer", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffTrailerTransferTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	// Production start: the loader leaves the bay over the measured platform with the load
	// before the trailer ramp, sill, deposit, withdrawal and return are judged.
	const auto L = PlatformLayout();
	const FTravelSurfaces Surfaces = AddTravelSurfaces(Owner, L);
	AddMeasuredBayPlatform(Owner, L);
	if (!TestTrue(TEXT("The staged approach ramp loads"), Surfaces.ApproachRamp != nullptr)) return false;
	if (!TestEqual(TEXT("The three staged V15 platform parts load"), Surfaces.PlatformParts.Num(), AFrequencyHarborSiteActor::TerminalSemiPlatformV15PartCount)) return false;
	TestEqual(TEXT("The measured trailer structure is built"), Surfaces.TrailerStructure.Num(), AFrequencyHarborSiteActor::TerminalTrailerStructureCount);
	// The imported collision is the authored drivable surface, measured under both wheel
	// tracks (x +-88 from the lane centre): toe plate, lead-in, kink, main incline, lip,
	// level deck and the trailer floor beyond the sill. A hull over the fittings or the
	// running gear would read high here and is a rejected representation.
	{
		using FSite = AFrequencyHarborSiteActor;
		const FSite::FFreqApproachRampProfile& Approach = FSite::ApproachRampProfile();
		const double Run = Approach.RunToPlatformTipCm();
		struct FProbe { double U; double Expected; const TCHAR* Name; };
		const FProbe Probes[] = {
			{ 10.0, Approach.SurfaceCm(10.0), TEXT("toe plate") },
			{ Approach.LeadLengthCm - 10.0, Approach.SurfaceCm(Approach.LeadLengthCm - 10.0), TEXT("lead-in") },
			{ Approach.LeadLengthCm + 10.0, Approach.SurfaceCm(Approach.LeadLengthCm + 10.0), TEXT("past the kink") },
			{ 600.0, Approach.SurfaceCm(600.0), TEXT("main incline") },
			{ Run - 10.0, Approach.SurfaceCm(Run - 10.0), TEXT("below the lip") },
			{ Run + 10.0, Approach.TopCm(), TEXT("lip plate") },
			{ Run + 100.0, SemiRootSeatCm + FSite::TerminalPlatformDeckTopZ, TEXT("outer panel deck") },
			{ Run + 300.0, SemiRootSeatCm + FSite::TerminalPlatformDeckTopZ, TEXT("inner panel deck") },
			{ L.SillU + 100.0, SemiRootSeatCm + FSite::TerminalInteriorFloorTopZ, TEXT("trailer floor") },
		};
		for (const FProbe& Probe : Probes)
			for (double Lateral : { -88.0, 88.0 })
			{
				FString Component;
				const double Measured = SurfaceUnder(World.GetTestWorld(), L, Probe.U, Lateral, Component);
				TestTrue(FString::Printf(TEXT("Drivable surface at u=%.0f x=%+.0f is the authored %s (%.2f vs %.2f above grade, on %s)"),
					Probe.U, Lateral, Probe.Name, Measured, Probe.Expected, *Component), FMath::Abs(Measured - Probe.Expected) <= 0.6);
			}
		// The route never presents a relative grade change the mast cannot take, and
		// the lead-in is longer than the wheelbase so the chassis is pitched before the kink.
		TestTrue(TEXT("Lead-in at or under 5.5 deg with a 1 cm toe plate"), Approach.LeadDeg <= 5.5 && Approach.ToeTopCm <= 1.0);
		TestTrue(TEXT("Main incline at most 5.5 deg steeper than the lead-in"), Approach.MainDeg - Approach.LeadDeg <= 5.5);
		TestTrue(TEXT("Lead-in outlasts the 191 cm wheelbase"), Approach.LeadLengthCm >= 221.0);
	}
	FFreqForkliftHandoff Handoff;
	if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
	UStaticMeshComponent* PalletIdentity = Handoff.GetPalletBody();
	const auto CargoIdentities = Handoff.GetCargoBodies();
	World.BeginPlayInTestWorld();
	TestTrue(TEXT("The loaded pallet reaches a terminal result"), RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Done, 12000));
	TestTrue(FString::Printf(TEXT("Physical transfer completes: %s"), *Handoff.GetFailureReason()),
		Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done);
	TestTrue(TEXT("Same pallet rests inside on receiving supports"),
		Handoff.GetPalletBody() == PalletIdentity && Handoff.IsPalletInsideTrailer() && Handoff.HasReceivingSupport());
	TestTrue(TEXT("Same supply bodies remain on the pallet"), Handoff.GetCargoBodies() == CargoIdentities && Handoff.HasCargoSupport());
	TestTrue(TEXT("Both forks have withdrawn and the loader is clear on the apron"), Handoff.AreForksClear() && Handoff.IsForkliftClearOnApron());
	Handoff.Destroy();
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffThreeLoadTransferTest,
	"FREQUENCY.Harbor.Forklift.HandoffThreeLoadTransfer", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffThreeLoadTransferTest::RunTest(const FString& Parameters)
{
	struct FStationCase
	{
		const TCHAR* Prefix;
		FFreqPalletStock::ECargoKind Cargo;
		/** The site's side-row choice: station 1 stages west (-1), station 2 keeps the alternation. */
		double SideRowSign;
	};
	const FStationCase Cases[] = {
		{ TEXT("FreqWarehouse"), FFreqPalletStock::ECargoKind::MaintenanceDrums, -1.0 },
		{ TEXT("FreqWarehouseTwo"), FFreqPalletStock::ECargoKind::SurveyEquipment, 0.0 },
		{ TEXT("FreqWarehouseThree"), FFreqPalletStock::ECargoKind::BerthSupplies, 0.0 },
		{ TEXT("FreqWarehouseFour"), FFreqPalletStock::ECargoKind::Totes, 0.0 },
	};

	for (const FStationCase& Station : Cases)
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		auto L = PlatformLayout();
		L.NamePrefix = Station.Prefix;
		L.Cargo = Station.Cargo;
		L.TrailerLoadCount = 3;
		L.SideRowSign = Station.SideRowSign;
		const FTravelSurfaces Surfaces = AddTravelSurfaces(Owner, L);
		AddMeasuredBayPlatform(Owner, L, FString(Station.Prefix).Contains(TEXT("Three")));
		if (!TestTrue(FString::Printf(TEXT("%s: the production approach ramp loads"), Station.Prefix),
			Surfaces.ApproachRamp != nullptr)) return false;

		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L))
		{
			AddError(FString::Printf(TEXT("%s: %s"), Station.Prefix, *Handoff.GetFailureReason()));
			return false;
		}
		TestEqual(FString::Printf(TEXT("%s: one pallet and two queued pallets are staged"), Station.Prefix),
			Handoff.GetPalletCount(), 3);

		TArray<UStaticMeshComponent*> StagedPallets;
		StagedPallets.Add(Handoff.GetPalletBody());
		for (int32 Index = 0; Index < 2; ++Index)
		{
			const FString ExpectedName = FString::Printf(TEXT("%sSideSupplies_%d_Pallet"), Station.Prefix, Index);
			UStaticMeshComponent* QueuedPallet = nullptr;
			for (UActorComponent* Component : Owner->GetComponents())
				if (Component && Component->GetName() == ExpectedName)
					QueuedPallet = Cast<UStaticMeshComponent>(Component);
			TestTrue(FString::Printf(TEXT("%s: queued pallet %d exists as a separate simulating body"), Station.Prefix, Index + 2),
				QueuedPallet && QueuedPallet->IsSimulatingPhysics() && !QueuedPallet->GetAttachParent());
			StagedPallets.Add(QueuedPallet);
		}

		World.BeginPlayInTestWorld();
		World.TickTestWorld(0.5f);
		for (int32 Index = 0; Index < StagedPallets.Num(); ++Index)
		{
			UStaticMeshComponent* Pallet = StagedPallets[Index];
			TestTrue(FString::Printf(TEXT("%s: pallet %d remains staged above the apron before its cycle"), Station.Prefix, Index + 1),
				Pallet && Pallet->IsSimulatingPhysics() && !Pallet->GetAttachParent()
				&& Pallet->GetComponentLocation().Z > L.GradeZ
				&& Pallet->GetComponentLocation().Z < L.GradeZ + 100.0);
		}

		TArray<int32> LoadedCycleIndices;
		TArray<int32> PushedCycleIndices;
		int32 ParksBeforeNextLoad = 0;
		double ParkedRootZ = 0.0;
		double EmptyClimbCm = 0.0;
		FFreqForkliftHandoff::EStage PreviousStage = Handoff.GetStage();
		int32 PreviousDelivered = 0;
		bool bDoneEntryMoving = false;
		TArray<FVector> CountedAt;
		TArray<double> LaterDriftCm;
		int32 PlacedAwaitingTicks = 0;
		double DeepestRootU = -TNumericLimits<double>::Max();
		// Weight ledger (2026-11-19). It is judged against the bodies' own masses, read here from the physics scene by
		// name and never from the ledger: a staged pallet and the supply bodies that share its name. The kit's figures
		// (FreqPalletStock.cpp: a 38 kg pallet with four 45 kg drums, four 25 kg cases or sacks, or one 180 kg tote)
		// confirm the scene holds what the kit says.
		using ES = FFreqForkliftHandoff::EStage;
		const auto StagedLoadKg = [Owner](const UStaticMeshComponent* Pallet)
		{
			double Kg = 0.0;
			if (!Pallet) return Kg;
			Kg += Pallet->GetMass();
			const FString SupplyPrefix = Pallet->GetName().LeftChop(7) + TEXT("_Supply_");
			for (const UActorComponent* Component : Owner->GetComponents())
				if (const UStaticMeshComponent* Supply = Cast<UStaticMeshComponent>(Component))
					if (Supply->GetName().StartsWith(SupplyPrefix)) Kg += Supply->GetMass();
			return Kg;
		};
		const double KitKg = Station.Cargo == FFreqPalletStock::ECargoKind::MaintenanceDrums ? 38.0 + 4.0 * 45.0
			: Station.Cargo == FFreqPalletStock::ECargoKind::Totes ? 38.0 + 180.0 : 38.0 + 4.0 * 25.0;
		TestEqual(FString::Printf(TEXT("%s: no pallet is weighed before the shift starts"), Station.Prefix), Handoff.GetRecordedPalletCount(), 0);
		TestFalse(FString::Printf(TEXT("%s: no average exists before a pallet is weighed"), Station.Prefix), Handoff.GetAveragePalletWeightKg().IsSet());
		int32 PreviousRecorded = 0;
		int32 CarriedReadTicks = 0;
		bool bCarriedReadingRight = true;
		bool bEmptyForksReadNothing = true;
		for (int32 Step = 0; Step < 60000
			&& Handoff.GetStage() != FFreqForkliftHandoff::EStage::Done
			&& Handoff.GetStage() != FFreqForkliftHandoff::EStage::Blocked; ++Step)
		{
			Handoff.Tick(0.033);
			World.TickTestWorld(0.033f);
			const FFreqForkliftHandoff::EStage CurrentStage = Handoff.GetStage();
			if (Handoff.GetDeliveredPalletCount() > PreviousDelivered)
			{
				const TArray<FString> Confirmed = Handoff.GetDeliveredPalletIds();
				TestEqual(TEXT("Every confirmed handoff exposes its actual cumulative identity"), Confirmed.Num(), Handoff.GetDeliveredPalletCount());
				for (int32 Delivered = 0; Delivered < Confirmed.Num(); ++Delivered)
					if (StagedPallets.IsValidIndex(Delivered) && StagedPallets[Delivered])
						TestEqual(TEXT("Receipt names the original physical pallet"), Confirmed[Delivered], StagedPallets[Delivered]->GetName());
				// Counted once, and only after the set-down: from here on this load must not move.
				TestEqual(TEXT("Each load is counted once"), Handoff.GetDeliveredPalletCount(), PreviousDelivered + 1);
				const int32 Counted = Handoff.GetDeliveredPalletCount() - 1;
				if (StagedPallets.IsValidIndex(Counted) && StagedPallets[Counted])
				{
					CountedAt.Add(StagedPallets[Counted]->GetComponentLocation());
					LaterDriftCm.Add(0.0);
				}
				PreviousDelivered = Handoff.GetDeliveredPalletCount();
			}
			for (int32 Counted = 0; Counted < CountedAt.Num(); ++Counted)
				if (StagedPallets.IsValidIndex(Counted) && StagedPallets[Counted])
					LaterDriftCm[Counted] = FMath::Max(LaterDriftCm[Counted], FVector::Dist(StagedPallets[Counted]->GetComponentLocation(), CountedAt[Counted]));
			if (Handoff.IsPlacedAwaitingClearance()) ++PlacedAwaitingTicks;
			DeepestRootU = FMath::Max(DeepestRootU, Handoff.GetRootU());
			// A load is weighed once, in the tick both forks come clear of it: the withdrawal has just ended, the
			// loader is still inside the trailer, and the handoff has not been counted yet (that happens at the apron).
			if (Handoff.GetRecordedPalletCount() > PreviousRecorded)
			{
				const int32 Load = Handoff.GetRecordedPalletCount();
				TestEqual(FString::Printf(TEXT("%s: each load is weighed once, in turn"), Station.Prefix), Load, PreviousRecorded + 1);
				TestEqual(FString::Printf(TEXT("%s: the ledger names load %d as the one just weighed"), Station.Prefix, Load),
					Handoff.GetLastRecordedPalletNumber(), Load);
				TestTrue(FString::Printf(TEXT("%s: load %d is weighed in the tick the forks come clear (withdrawal ended, reversing began)"), Station.Prefix, Load),
					PreviousStage == ES::Withdraw && CurrentStage == ES::Reverse && Handoff.AreForksClear());
				TestEqual(FString::Printf(TEXT("%s: load %d is weighed before its handoff is counted"), Station.Prefix, Load),
					Handoff.GetDeliveredPalletCount(), Load - 1);
				TestTrue(FString::Printf(TEXT("%s: load %d is weighed with the loader still inside the trailer (root %.1f cm past the sill), not yet on the apron"),
					Station.Prefix, Load, Handoff.GetRootU() - L.SillU), Handoff.GetRootU() > L.SillU && !Handoff.IsForkliftClearOnApron());
				const TOptional<double> Recorded = Handoff.GetRecordedPalletWeightKg(Load - 1);
				const double BodiesKg = StagedPallets.IsValidIndex(Load - 1) ? StagedLoadKg(StagedPallets[Load - 1]) : 0.0;
				TestTrue(FString::Printf(TEXT("%s: load %d's recorded weight is its bodies' own mass (%.3f kg recorded, %.3f kg in the scene, %.0f kg by the kit)"),
					Station.Prefix, Load, Recorded.Get(-1.0), BodiesKg, KitKg),
					Recorded.IsSet() && FMath::IsNearlyEqual(Recorded.GetValue(), BodiesKg, 0.001) && FMath::IsNearlyEqual(BodiesKg, KitKg, 0.01));
				TestEqual(FString::Printf(TEXT("%s: the trailer weight locks with load 3 and not before (after load %d)"), Station.Prefix, Load),
					Handoff.IsTrailerWeightLocked(), Load == 3);
				PreviousRecorded = Load;
			}
			// The live reading is the carried load's mass while the forks bear it, and nothing while they are empty.
			{
				const TOptional<double> Carried = Handoff.GetCarriedWeightKg();
				if (CurrentStage == ES::Lift || CurrentStage == ES::CarryUp || CurrentStage == ES::Deposit || CurrentStage == ES::Release)
				{
					++CarriedReadTicks;
					bCarriedReadingRight &= Carried.IsSet() && StagedPallets.IsValidIndex(Handoff.GetActivePalletIndex())
						&& FMath::IsNearlyEqual(Carried.GetValue(), StagedLoadKg(StagedPallets[Handoff.GetActivePalletIndex()]), 0.001);
				}
				else if (CurrentStage == ES::Approach || CurrentStage == ES::Engage || CurrentStage == ES::Withdraw
					|| CurrentStage == ES::Reverse || CurrentStage == ES::SidePivot || CurrentStage == ES::Done)
					bEmptyForksReadNothing &= !Carried.IsSet();
			}
			if (CurrentStage == FFreqForkliftHandoff::EStage::PushCargo
				&& PreviousStage != FFreqForkliftHandoff::EStage::PushCargo)
				PushedCycleIndices.Add(Handoff.GetActivePalletIndex());
			// Retract and park, then straight to the next staged pallet: record the parked height and
			// hold the empty machine to the apron until it has the next load on its blades.
			const double RootZ = Handoff.GetMachine().GetRoot() ? Handoff.GetMachine().GetRoot()->GetComponentLocation().Z : 0.0;
			if (CurrentStage == FFreqForkliftHandoff::EStage::SidePivot
				&& PreviousStage == FFreqForkliftHandoff::EStage::Reverse)
			{
				++ParksBeforeNextLoad;
				ParkedRootZ = RootZ;
			}
			if (ParksBeforeNextLoad > 0 && (CurrentStage == FFreqForkliftHandoff::EStage::SidePivot
				|| CurrentStage == FFreqForkliftHandoff::EStage::Approach || CurrentStage == FFreqForkliftHandoff::EStage::Engage))
				EmptyClimbCm = FMath::Max(EmptyClimbCm, RootZ - ParkedRootZ);
			if (CurrentStage == FFreqForkliftHandoff::EStage::CarryUp
				&& PreviousStage != FFreqForkliftHandoff::EStage::CarryUp)
			{
				LoadedCycleIndices.Add(Handoff.GetActivePalletIndex());
				TestTrue(FString::Printf(TEXT("%s: cycle %d starts the loaded ramp climb with real fork bearing and separated cargo"),
					Station.Prefix, LoadedCycleIndices.Num()),
					Handoff.HasForkBearing() && Handoff.HasSourceSeparation() && Handoff.HasCargoSupport());
			}
			if (CurrentStage == FFreqForkliftHandoff::EStage::Done && PreviousStage != FFreqForkliftHandoff::EStage::Done)
				bDoneEntryMoving = !Handoff.IsAtRest();
			PreviousStage = CurrentStage;
		}

		TestTrue(FString::Printf(TEXT("%s: three distinct physical loads reach the trailer; stage=%s reason=%s"),
			Station.Prefix, Handoff.GetStageName(), *Handoff.GetFailureReason()),
			Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done);
		// The survey contract (September 30, N1): a job is published complete only at rest. The tick that
		// enters Done is the tick of the final move, so it need not be at rest; the tick after it is.
		AddInfo(FString::Printf(TEXT("%s: the tick that entered Done %s at rest"), Station.Prefix, bDoneEntryMoving ? TEXT("was not") : TEXT("was")));
		Handoff.Tick(0.033);
		TestTrue(FString::Printf(TEXT("%s: a finished loader is at rest one tick after Done"), Station.Prefix), Handoff.IsAtRest());
		TestEqual(FString::Printf(TEXT("%s: all three loads are delivered"), Station.Prefix),
			Handoff.GetDeliveredPalletCount(), 3);
		TestEqual(FString::Printf(TEXT("%s: three loaded cycles reach CarryUp"), Station.Prefix),
			LoadedCycleIndices.Num(), 3);
		for (int32 Cycle = 0; Cycle < LoadedCycleIndices.Num(); ++Cycle)
			TestEqual(FString::Printf(TEXT("%s: loaded cycle %d uses staged pallet %d"),
				Station.Prefix, Cycle + 1, Cycle), LoadedCycleIndices[Cycle], Cycle);
		// The project owner's bar (2026-09-27): every cycle is a load; the loader never goes back up the ramp
		// empty to push. The next load's tines slide the delivered one deeper as it goes in.
		TestEqual(FString::Printf(TEXT("%s: no separate empty push trip up the ramp"), Station.Prefix),
			PushedCycleIndices.Num(), 0);
		TestEqual(FString::Printf(TEXT("%s: cycles 1 and 2 retract and park before the next staged pallet"), Station.Prefix),
			ParksBeforeNextLoad, 2);
		TestTrue(FString::Printf(TEXT("%s: the empty loader stays on the apron between loads (climb %.1f cm)"), Station.Prefix, EmptyClimbCm),
			EmptyClimbCm < 10.0);
		TestTrue(FString::Printf(TEXT("%s: cycle 3 retracts and parks with the forks clear and the final pallet inside"), Station.Prefix),
			Handoff.AreForksClear() && Handoff.IsForkliftClearOnApron() && Handoff.IsPalletInsideTrailer());
		// Drive-in placement (project owner, 2026-11-08): the loader carried every load in itself on a container mast that
		// clears the interior ceiling, set each on its own stand with the first at the far end toward the cab and the
		// next two working back toward the doors, and no load moved after it was counted.
		const double RestCm = Handoff.GetLayout().ReceivingRestCm;
		TestTrue(FString::Printf(TEXT("%s: the loader drove into the trailer (deepest root u=%.1f, sill u=%.1f)"), Station.Prefix, DeepestRootU, L.SillU),
			DeepestRootU > L.SillU + 600.0);
		TestTrue(FString::Printf(TEXT("%s: its mast top (%.1f cm) stands under the interior ceiling (%.1f cm above the floor)"),
			Station.Prefix, Handoff.GetMachine().GetMastTopCm(), L.MastTopCm + 14.5),
			Handoff.GetMachine().GetMastTopCm() <= L.MastTopCm + 0.01 && Handoff.GetMachine().GetBodyTopCm() < L.MastTopCm + 14.5);
		TestTrue(FString::Printf(TEXT("%s: every set-down showed placed while the loader cleared (%d ticks)"), Station.Prefix, PlacedAwaitingTicks),
			PlacedAwaitingTicks > 0);
		for (int32 Index = 0; Index < StagedPallets.Num(); ++Index)
		{
			UStaticMeshComponent* Pallet = StagedPallets[Index];
			const double U = FVector::DotProduct(Pallet->GetComponentLocation() - L.TipWorld, L.Inward);
			const double BottomZ = Pallet->Bounds.GetBox().Min.Z;
			TestTrue(FString::Printf(TEXT("%s: pallet %d is wholly inside (centre %.1f cm past the sill, front bulkhead %.1f cm)"),
				Station.Prefix, Index + 1, U - L.SillU, L.FarWallInsideCm),
				U - 60.0 > L.SillU && U + 60.0 < L.SillU + L.FarWallInsideCm);
			TestTrue(FString::Printf(TEXT("%s: pallet %d sits on its own stand (centre u=%.1f, stand u=%.1f)"),
				Station.Prefix, Index + 1, U, Handoff.TrailerStandU(Index)), FMath::Abs(U - Handoff.TrailerStandU(Index)) < 3.0);
			if (Index > 0)
			{
				const double Previous = FVector::DotProduct(StagedPallets[Index - 1]->GetComponentLocation() - L.TipWorld, L.Inward);
				TestTrue(FString::Printf(TEXT("%s: pallet %d is nearer the doors than pallet %d, with room for the blades (%.1f cm apart)"),
					Station.Prefix, Index + 1, Index, Previous - U), Previous - U >= 230.0);
			}
			TestTrue(FString::Printf(TEXT("%s: pallet %d rests on its stand (bottom z=%.1f, stand top z=%.1f)"),
				Station.Prefix, Index + 1, BottomZ, L.FloorZ + RestCm), FMath::Abs(BottomZ - (L.FloorZ + RestCm)) < 2.0);
			TestTrue(FString::Printf(TEXT("%s: pallet %d stayed where it was counted (largest later drift %.2f cm)"),
				Station.Prefix, Index + 1, LaterDriftCm.IsValidIndex(Index) ? LaterDriftCm[Index] : -1.0),
				LaterDriftCm.IsValidIndex(Index) && LaterDriftCm[Index] < 1.0);
		}
		// The finished ledger: three weights in load order, their sum as the total, the sum over three as the
		// average, locked. The count above (three delivered) was made as before and owes nothing to it.
		{
			const TArray<double> Weights = Handoff.GetRecordedPalletWeightsKg();
			double SumKg = 0.0;
			for (const double Kg : Weights) SumKg += Kg;
			TestEqual(FString::Printf(TEXT("%s: three pallets are weighed"), Station.Prefix), Weights.Num(), 3);
			TestTrue(FString::Printf(TEXT("%s: the total is the sum of the three recorded weights (%.3f kg, kit %.0f kg)"), Station.Prefix,
				Handoff.GetRecordedTotalWeightKg(), 3.0 * KitKg),
				FMath::IsNearlyEqual(Handoff.GetRecordedTotalWeightKg(), SumKg, 1e-6) && FMath::IsNearlyEqual(SumKg, 3.0 * KitKg, 0.03));
			const TOptional<double> Average = Handoff.GetAveragePalletWeightKg();
			TestTrue(FString::Printf(TEXT("%s: the average is the total over three pallets (%.3f kg)"), Station.Prefix, Average.Get(-1.0)),
				Average.IsSet() && Weights.Num() == 3 && FMath::IsNearlyEqual(Average.GetValue(), SumKg / 3.0, 1e-6));
			TestTrue(FString::Printf(TEXT("%s: the trailer weight is locked once all three are weighed"), Station.Prefix), Handoff.IsTrailerWeightLocked());
			TestTrue(FString::Printf(TEXT("%s: the forks read the carried load's mass through every carry (%d ticks read)"), Station.Prefix, CarriedReadTicks),
				bCarriedReadingRight && CarriedReadTicks > 0);
			TestTrue(FString::Printf(TEXT("%s: empty forks read no weight"), Station.Prefix), bEmptyForksReadNothing && !Handoff.GetCarriedWeightKg().IsSet());
		}
		Handoff.Destroy();
		TestEqual(FString::Printf(TEXT("%s: a destroyed job keeps no weights"), Station.Prefix), Handoff.GetRecordedPalletCount(), 0);
	}
	return true;
}

// Mid-work yard (project owner, 2026-11-04): a job can start partway through its shift. With all three loads aboard the loader
// backs out and parks; with two aboard it turns to the third pallet and delivers it. Either way the trailer's loads
// are real resting bodies, and only what the job actually delivers is a confirmed handoff.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffMidWorkStartTest,
	"FREQUENCY.Harbor.Forklift.HandoffMidWorkStart", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffMidWorkStartTest::RunTest(const FString& Parameters)
{
	struct FStartCase
	{
		const TCHAR* Prefix;
		FFreqPalletStock::ECargoKind Cargo;
		double SideRowSign;
		int32 LoadsAboard;
	};
	const FStartCase Cases[] = {
		{ TEXT("FreqWarehouse"), FFreqPalletStock::ECargoKind::MaintenanceDrums, -1.0, 3 },
		{ TEXT("FreqWarehouseTwo"), FFreqPalletStock::ECargoKind::SurveyEquipment, 0.0, 2 },
		{ TEXT("FreqWarehouseThree"), FFreqPalletStock::ECargoKind::BerthSupplies, 0.0, 2 },
		{ TEXT("FreqWarehouseFour"), FFreqPalletStock::ECargoKind::Totes, 0.0, 3 },
	};
	for (const FStartCase& Case : Cases)
	{
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		auto L = PlatformLayout();
		L.NamePrefix = Case.Prefix;
		L.Cargo = Case.Cargo;
		L.TrailerLoadCount = 3;
		L.HeadStartLoads = Case.LoadsAboard;
		L.SideRowSign = Case.SideRowSign;
		const FTravelSurfaces Surfaces = AddTravelSurfaces(Owner, L);
		AddMeasuredBayPlatform(Owner, L, FString(Case.Prefix).Contains(TEXT("Three")));
		if (!TestTrue(FString::Printf(TEXT("%s: the production approach ramp loads"), Case.Prefix), Surfaces.ApproachRamp != nullptr)) return false;

		FFreqForkliftHandoff Handoff;
		if (!Handoff.Create(Owner, Owner->GetRootComponent(), L))
		{
			AddError(FString::Printf(TEXT("%s: %s"), Case.Prefix, *Handoff.GetFailureReason()));
			return false;
		}
		TestEqual(FString::Printf(TEXT("%s: the job starts settling, not blocked: %s"), Case.Prefix, *Handoff.GetFailureReason()),
			static_cast<int32>(Handoff.GetStage()), static_cast<int32>(FFreqForkliftHandoff::EStage::SettleSource));
		TestEqual(FString::Printf(TEXT("%s: the loads aboard are reported as aboard"), Case.Prefix), Handoff.GetAboardPalletIds().Num(), Case.LoadsAboard);
		TestEqual(FString::Printf(TEXT("%s: none of them is a confirmed handoff"), Case.Prefix), Handoff.GetDeliveredPalletIds().Num(), 0);

		World.BeginPlayInTestWorld();
		World.TickTestWorld(0.5f);
		const TArray<FVector> AtStart = Handoff.GetPalletLocations();
		for (int32 Index = 0; Index < Case.LoadsAboard && Index < AtStart.Num(); ++Index)
		{
			const double U = FVector::DotProduct(AtStart[Index] - L.TipWorld, L.Inward);
			TestTrue(FString::Printf(TEXT("%s: load %d starts inside on its own stand (u=%.1f, stand u=%.1f)"), Case.Prefix, Index + 1, U, Handoff.TrailerStandU(Index)),
				U - 60.0 > L.SillU && U + 60.0 < L.SillU + L.FarWallInsideCm && FMath::Abs(U - Handoff.TrailerStandU(Index)) < 3.0);
		}

		bool bLoadedLive = false;
		for (int32 Step = 0; Step < 30000 && Handoff.GetStage() != FFreqForkliftHandoff::EStage::Done
			&& Handoff.GetStage() != FFreqForkliftHandoff::EStage::Blocked; ++Step)
		{
			Handoff.Tick(0.033);
			World.TickTestWorld(0.033f);
			bLoadedLive |= Handoff.GetStage() == FFreqForkliftHandoff::EStage::CarryUp;
		}
		TestTrue(FString::Printf(TEXT("%s: the shift finishes from its mid-work start; stage=%s reason=%s"), Case.Prefix, Handoff.GetStageName(), *Handoff.GetFailureReason()),
			Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done);
		Handoff.Tick(0.033);
		TestTrue(FString::Printf(TEXT("%s: the loader is parked clear with the last pallet inside"), Case.Prefix),
			Handoff.IsAtRest() && Handoff.AreForksClear() && Handoff.IsForkliftClearOnApron() && Handoff.IsPalletInsideTrailer());
		TestEqual(FString::Printf(TEXT("%s: all three loads are aboard"), Case.Prefix), Handoff.GetLoadsAboard(), 3);
		TestEqual(FString::Printf(TEXT("%s: only live loads count"), Case.Prefix), Handoff.GetLiveDeliveredCount(), 3 - Case.LoadsAboard);
		TestEqual(FString::Printf(TEXT("%s: the confirmed list matches the live count"), Case.Prefix), Handoff.GetDeliveredPalletIds().Num(), 3 - Case.LoadsAboard);
		TestEqual(FString::Printf(TEXT("%s: a load carried up only when one was still to deliver"), Case.Prefix), bLoadedLive, Case.LoadsAboard < 3);
		// Weight ledger (2026-11-19): only a load this run carried in was on the forks, so only it is weighed. The loads
		// aboard before the run keep no weight, and a trailer that started partway never reports a locked total.
		{
			const int32 LiveLoads = 3 - Case.LoadsAboard;
			TestEqual(FString::Printf(TEXT("%s: only the loads carried in this run are weighed"), Case.Prefix), Handoff.GetRecordedPalletCount(), LiveLoads);
			TestEqual(FString::Printf(TEXT("%s: the weight list holds only those loads"), Case.Prefix), Handoff.GetRecordedPalletWeightsKg().Num(), LiveLoads);
			for (int32 Index = 0; Index < Case.LoadsAboard; ++Index)
				TestFalse(FString::Printf(TEXT("%s: load %d, aboard before the run, has no recorded weight"), Case.Prefix, Index + 1),
					Handoff.GetRecordedPalletWeightKg(Index).IsSet());
			if (LiveLoads > 0)
			{
				const TOptional<double> Third = Handoff.GetRecordedPalletWeightKg(2);
				TestTrue(FString::Printf(TEXT("%s: the load carried in is weighed at its own number in the shift (%.3f kg)"), Case.Prefix, Third.Get(-1.0)),
					Third.IsSet() && Third.GetValue() > 100.0 && Handoff.GetLastRecordedPalletNumber() == 3
					&& FMath::IsNearlyEqual(Handoff.GetRecordedTotalWeightKg(), Third.GetValue(), 1e-6));
			}
			else
				TestTrue(FString::Printf(TEXT("%s: with nothing carried in there is no total and no average"), Case.Prefix),
					Handoff.GetRecordedTotalWeightKg() == 0.0 && !Handoff.GetAveragePalletWeightKg().IsSet() && Handoff.GetLastRecordedPalletNumber() == 0);
			TestFalse(FString::Printf(TEXT("%s: a trailer that started partway never reports a locked weight"), Case.Prefix), Handoff.IsTrailerWeightLocked());
		}
		for (const FVector& Pallet : Handoff.GetPalletLocations())
		{
			const double U = FVector::DotProduct(Pallet - L.TipWorld, L.Inward);
			TestTrue(FString::Printf(TEXT("%s: every pallet ends inside (u=%.1f)"), Case.Prefix, U), U - 60.0 > L.SillU && U + 60.0 < L.SillU + L.FarWallInsideCm);
		}
		Handoff.Destroy();
	}
	return true;
}

// Bay 3's inner door (station 2, September 21, 2026): the loader starts on the bay's flat far slab,
// crosses the bare 24 cm threshold over the site's added dock transitions (the driven door's
// measured wedges mirrored to local X +560), picks the sandbag pallet and completes the same trailer
// transfer. Without those transitions the V11's rest-height blades strike the threshold at its start
// pose (measured live: ForkContact against the facade threshold).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffFarDoorTransferTest,
	"FREQUENCY.Harbor.Forklift.HandoffFarDoorTransfer", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffFarDoorTransferTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	auto L = PlatformLayout();
	L.NamePrefix = TEXT("FreqFarDoorTest");
	L.Cargo = FFreqPalletStock::ECargoKind::BerthSupplies;
	const FTravelSurfaces Surfaces = AddTravelSurfaces(Owner, L);
	AddMeasuredBayPlatform(Owner, L, true);
	if (!TestTrue(TEXT("The staged approach ramp loads"), Surfaces.ApproachRamp != nullptr)) return false;
	// The far door's added transitions present the same grades as the driven door: 24 cm crest,
	// 11 cm slab behind it, 2 cm toe in front, measured under both wheel tracks.
	{
		struct FProbe { double U; double Expected; const TCHAR* Name; };
		const FProbe Probes[] = {
			{ FacadeU - 100.0, 24.0 - (100.0 - 20.0) / 165.0 * 13.0, TEXT("far inner transition") },
			{ FacadeU - 300.0, 11.0, TEXT("far slab") },
			{ FacadeU + 0.0, 24.0, TEXT("threshold crest") },
			{ FacadeU + 150.0, 24.0 - (150.0 - 25.0) / 275.0 * 22.0, TEXT("far outer transition") },
		};
		for (const FProbe& Probe : Probes)
			for (double Lateral : { -88.0, 88.0 })
			{
				FString Component;
				const double Measured = SurfaceUnder(World.GetTestWorld(), L, Probe.U, Lateral, Component);
				TestTrue(FString::Printf(TEXT("Far-door surface at u=%.0f x=%+.0f is the %s (%.2f vs %.2f above grade, on %s)"),
					Probe.U, Lateral, Probe.Name, Measured, Probe.Expected, *Component), FMath::Abs(Measured - Probe.Expected) <= 1.0);
			}
	}
	FFreqForkliftHandoff Handoff;
	if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
	TestTrue(FString::Printf(TEXT("The far-door start pose is physically valid: %s"), *Handoff.GetFailureReason()),
		Handoff.GetStage() == FFreqForkliftHandoff::EStage::SettleSource);
	TestEqual(TEXT("A carried sandbag load is one layer of four sacks"), Handoff.GetCargoBodies().Num(), 4);
	UStaticMeshComponent* PalletIdentity = Handoff.GetPalletBody();
	const auto CargoIdentities = Handoff.GetCargoBodies();
	World.BeginPlayInTestWorld();
	TestTrue(TEXT("The loaded pallet reaches a terminal result"), RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Done, 12000));
	TestTrue(FString::Printf(TEXT("Physical transfer through the far door completes: %s"), *Handoff.GetFailureReason()),
		Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done);
	TestTrue(TEXT("Same pallet rests inside on receiving supports"),
		Handoff.GetPalletBody() == PalletIdentity && Handoff.IsPalletInsideTrailer() && Handoff.HasReceivingSupport());
	TestTrue(TEXT("Same supply bodies remain on the pallet"), Handoff.GetCargoBodies() == CargoIdentities && Handoff.HasCargoSupport());
	TestTrue(TEXT("Both forks have withdrawn and the loader is clear on the apron"), Handoff.AreForksClear() && Handoff.IsForkliftClearOnApron());
	Handoff.Destroy();
	return true;
}

// The same transfer with the IBC tote load (station 4): one 180 kg body on the pallet.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftHandoffToteTransferTest,
	"FREQUENCY.Harbor.Forklift.HandoffToteTransfer", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftHandoffToteTransferTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	auto L = PlatformLayout();
	L.NamePrefix = TEXT("FreqToteTest");
	L.Cargo = FFreqPalletStock::ECargoKind::Totes;
	const FTravelSurfaces Surfaces = AddTravelSurfaces(Owner, L);
	AddMeasuredBayPlatform(Owner, L);
	if (!TestTrue(TEXT("The staged approach ramp loads"), Surfaces.ApproachRamp != nullptr)) return false;
	FFreqForkliftHandoff Handoff;
	if (!Handoff.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Handoff.GetFailureReason()); return false; }
	TestTrue(TEXT("A tote load is complete with its single body"), Handoff.IsComplete());
	TestEqual(TEXT("The tote pallet carries one caged body"), Handoff.GetCargoBodies().Num(), 1);
	UStaticMeshComponent* PalletIdentity = Handoff.GetPalletBody();
	const auto CargoIdentities = Handoff.GetCargoBodies();
	World.BeginPlayInTestWorld();
	TestTrue(TEXT("The tote pallet reaches a terminal result"), RunUntil(Handoff, World, FFreqForkliftHandoff::EStage::Done, 12000));
	TestTrue(FString::Printf(TEXT("Physical tote transfer completes: %s"), *Handoff.GetFailureReason()),
		Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done);
	TestTrue(TEXT("Same pallet rests inside on receiving supports"),
		Handoff.GetPalletBody() == PalletIdentity && Handoff.IsPalletInsideTrailer() && Handoff.HasReceivingSupport());
	TestTrue(TEXT("The same tote remains on the pallet"), Handoff.GetCargoBodies() == CargoIdentities && Handoff.HasCargoSupport());
	TestTrue(TEXT("Both forks have withdrawn and the loader is clear on the apron"), Handoff.AreForksClear() && Handoff.IsForkliftClearOnApron());
	Handoff.Destroy();
	return true;
}

// Yard shuttle: an L-shaped flat route from a three-pallet supply row through a fence gate to
// three hub stands. The same kinematic machine runs it; the fence panels and gate posts of the
// staged kit stand at the production spacing (12 m opening, lane 350 cm off its centre) so the
// carried load and the turning machine are checked against real solids.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqYardShuttleRouteTest,
	"FREQUENCY.Harbor.Forklift.YardShuttleRoute", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqYardShuttleRouteTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	using FSite = AFrequencyHarborSiteActor;
	FFreqForkliftHandoff::FLayout L;
	L.NamePrefix = TEXT("FreqShuttleTest");
	L.bYardShuttle = true;
	L.GradeZ = 120.0;
	L.FloorZ = 120.0;
	L.TipWorld = FVector(-350.0, 5900.0, 0.0);          // gate line on the lane
	L.Inward = FVector(0.0, 1.0, 0.0);                    // into the hub
	L.PivotWorld = FVector(-350.0, 5400.0, 0.0);        // corner 500 cm outside the gate
	L.RowDirection = FVector(-1.0, 0.0, 0.0);            // supply row runs west from the corner
	L.PalletCount = 3;
	L.Cargo = FFreqPalletStock::ECargoKind::BerthSupplies;
	AddBlockingBox(Owner, TEXT("Apron"), FVector(8000, 8000, 40), FTransform(FVector(0.0, 6500.0, L.GradeZ - 20)));
	// Production fence around the south gate: the staged panels and posts with their UCX collision.
	UStaticMesh* Panel = LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("%s/FreqYardFencePanelV1.FreqYardFencePanelV1"), FSite::YardFenceKitStagingRoot));
	UStaticMesh* Post = LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("%s/FreqYardGatePostV1.FreqYardGatePostV1"), FSite::YardFenceKitStagingRoot));
	if (!TestTrue(TEXT("The staged fence kit loads"), Panel != nullptr && Post != nullptr)) return false;
	TestTrue(TEXT("The fence panel carries authored collision"), Panel->GetBodySetup() && Panel->GetBodySetup()->AggGeom.GetElementCount() >= 3);
	auto Place = [&](const TCHAR* Name, UStaticMesh* Mesh, const FVector& Location, double Yaw)
	{
		UStaticMeshComponent* Part = NewObject<UStaticMeshComponent>(Owner, FName(Name));
		Part->SetMobility(EComponentMobility::Movable);
		Part->SetupAttachment(Owner->GetRootComponent());
		Part->SetStaticMesh(Mesh);
		Part->SetCollisionProfileName(TEXT("BlockAll"));
		Part->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Part->RegisterComponent();
		Part->SetWorldTransform(FTransform(FRotator(0.0, Yaw, 0.0), Location));
		return Part;
	};
	Place(TEXT("FenceWest1"), Panel, FVector(-1200.0, 5900.0, L.GradeZ), 0.0);
	Place(TEXT("FenceWest2"), Panel, FVector(-900.0, 5900.0, L.GradeZ), 0.0);
	Place(TEXT("FenceEast1"), Panel, FVector(600.0, 5900.0, L.GradeZ), 0.0);
	Place(TEXT("GatePostWest"), Post, FVector(-600.0, 5900.0, L.GradeZ), 180.0);
	Place(TEXT("GatePostEast"), Post, FVector(600.0, 5900.0, L.GradeZ), 180.0);
	// Publish the newly registered and moved fixture bodies to the scene query
	// acceleration structure before measuring the empty gate's clearance.
	World.BeginPlayInTestWorld();
	World.TickTestWorld(0.001f);
	// Fence clearance the design relies on: a lane 350 cm off the gate centre leaves 144 cm
	// between the 211 cm machine and the 20 cm post.
	{
		FHitResult Hit;
		const FVector From(-350.0 - 106.0 - 1.0, 5900.0, L.GradeZ + 100.0);
		const FVector To(-600.0, 5900.0, L.GradeZ + 100.0);
		const bool bHit = World.GetTestWorld()->LineTraceSingleByChannel(Hit, From, To, ECC_Visibility);
		TestTrue(FString::Printf(TEXT("A trace from the machine's edge meets GatePostWest at >=130 cm (hit=%d component=%s distance=%.3f)"),
			bHit, *GetNameSafe(Hit.GetComponent()), Hit.Distance),
			bHit && Hit.GetComponent() && Hit.GetComponent()->GetName() == TEXT("GatePostWest") && Hit.Distance >= 130.0);
	}
	FFreqForkliftHandoff Shuttle;
	if (!Shuttle.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Shuttle.GetFailureReason()); return false; }
	TestEqual(TEXT("Three queued pallets"), Shuttle.GetPalletCount(), 3);
	TArray<UStaticMeshComponent*> Pallets;
	for (int32 Index = 0; Index < 3; ++Index)
	{
		UStaticMeshComponent* Body = nullptr;
		for (UActorComponent* Component : Owner->GetComponents())
			if (Component->GetName() == FString::Printf(TEXT("FreqShuttleTestSupplies_%d_Pallet"), Index)) Body = Cast<UStaticMeshComponent>(Component);
		TestTrue(FString::Printf(TEXT("Queued pallet %d exists as a physics body"), Index), Body && Body->IsSimulatingPhysics());
		Pallets.Add(Body);
	}
	// A start hold (pre-shift service by the maintenance truck) keeps the machine at its stand past the
	// settle time without blocking it; the release enters Approach at once.
	Shuttle.SetStartHold(true, TEXT("Pre-shift service by the maintenance truck before this machine starts"));
	for (int32 Step = 0; Step < 400; ++Step) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
	TestTrue(TEXT("A held shuttle stays at its stand in SettleSource"), Shuttle.GetStage() == FFreqForkliftHandoff::EStage::SettleSource);
	TestTrue(TEXT("The hold is reported with its reason"), Shuttle.IsStartHeld() && Shuttle.GetStartHoldReason().Contains(TEXT("Pre-shift")));
	Shuttle.SetStartHold(false);
	for (int32 Step = 0; Step < 60 && Shuttle.GetStage() == FFreqForkliftHandoff::EStage::SettleSource; ++Step) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
	TestTrue(TEXT("The release starts the shuttle's job"), Shuttle.GetStage() == FFreqForkliftHandoff::EStage::Approach);
	// Each delivery leaves the same pallet on its stand inside the gate; the row is picked nearest-first.
	int32 Delivered = 0;
	// Stored (project owner, 2026-11-08): released by the blades and resting on its hub stand. A pallet whose centre has
	// crossed into the hub on the blades is not stored; the run's deliveries are counted apart.
	bool bCarriedInsideCounted = false;
	for (int32 Step = 0; Step < 40000 && Shuttle.GetStage() != FFreqForkliftHandoff::EStage::Done
		&& Shuttle.GetStage() != FFreqForkliftHandoff::EStage::Blocked; ++Step)
	{
		Shuttle.Tick(0.033);
		World.TickTestWorld(0.033f);
		const int32 Resting = Shuttle.GetPalletsRestingInHub();
		if (!Shuttle.GetHandledPalletId().IsEmpty())
		{
			// While the blades hold a pallet, the stored total is only the pallets set down before it.
			bCarriedInsideCounted |= Resting > Shuttle.GetDeliveredPalletCount();
		}
		if (Shuttle.GetDeliveredPalletCount() > Delivered)
		{
			Delivered = Shuttle.GetDeliveredPalletCount();
			UStaticMeshComponent* Pallet = Pallets[Delivered - 1];
			const FVector At = Pallet ? Pallet->GetComponentLocation() : FVector::ZeroVector;
			TestTrue(FString::Printf(TEXT("Delivered pallet %d rests inside the gate on the lane (%.0f, %.0f)"), Delivered, At.X, At.Y),
				Pallet && At.Y > 5900.0 + 60.0 && FMath::Abs(At.X + 350.0) < 30.0);
			TestTrue(FString::Printf(TEXT("Delivered pallet %d sits deeper than the next one will"), Delivered),
				Delivered == 1 || (Pallets[Delivered - 2] && Pallets[Delivered - 2]->GetComponentLocation().Y > At.Y + 200.0));
		}
	}
	TestTrue(FString::Printf(TEXT("The shuttle empties its row without a block: %s"), *Shuttle.GetFailureReason()),
		Shuttle.GetStage() == FFreqForkliftHandoff::EStage::Done);
	TestEqual(TEXT("All three pallets delivered"), Shuttle.GetDeliveredPalletCount(), 3);
	TestFalse(TEXT("A pallet on the blades is never counted as stored"), bCarriedInsideCounted);
	TestEqual(TEXT("All three rest on their hub stands once released"), Shuttle.GetPalletsRestingInHub(), 3);
	TestEqual(TEXT("The run's hub deliveries are counted apart: three set-downs"), Shuttle.GetHubDeliveries(), 3);
	TestTrue(TEXT("Every pallet still stands upright with its supplies"), [&]()
	{
		for (UStaticMeshComponent* Pallet : Pallets) if (!Pallet || Pallet->GetUpVector().Z < 0.98) return false;
		return Shuttle.HasCargoSupport();
	}());
	TestTrue(TEXT("The machine ends at the corner outside the gate, blades clear"), Shuttle.IsForkliftClearOnApron());
	// Post-shift service trip (maintenance zone, September 22): from the stand, back off the corner,
	// east, south and east again onto a pad; held there until released; back along the same legs
	// to the exact stand. The road-crossing hold stops the machine before its third leg.
	{
		using S = FFreqForkliftHandoff::EStage;
		const FTransform Parked = Shuttle.GetMachine().GetRoot()->GetComponentTransform();
		TArray<FFreqForkliftHandoff::FServiceLeg> Legs;
		FFreqForkliftHandoff::FServiceLeg Leg;
		Leg.Direction = FVector(0.0, -1.0, 0.0); Leg.LengthCm = 400.0; Leg.bReverse = true; Legs.Add(Leg);
		Leg.Direction = FVector(1.0, 0.0, 0.0); Leg.LengthCm = 1200.0; Leg.bReverse = false; Legs.Add(Leg);
		Leg.Direction = FVector(0.0, -1.0, 0.0); Leg.LengthCm = 600.0; Leg.bReverse = false; Legs.Add(Leg);
		Leg.Direction = FVector(1.0, 0.0, 0.0); Leg.LengthCm = 500.0; Leg.bReverse = false; Legs.Add(Leg);
		TestTrue(TEXT("A parked, finished shuttle accepts a service trip"), Shuttle.BeginServiceTrip(Legs, TEXT("test pad")));
		TestTrue(TEXT("The trip starts with the first leg's turn"), Shuttle.GetStage() == S::ServiceTurn && Shuttle.IsOnServiceTrip());
		TestTrue(TEXT("Starting the trip leaves the hub counts as they were"), Shuttle.GetHubDeliveries() == 3 && Shuttle.GetPalletsRestingInHub() == 3);
		bool bHeldAtCrossing = false;
		int32 Step = 0;
		for (; Step < 40000 && Shuttle.GetStage() != S::ServicePad && Shuttle.GetStage() != S::Blocked; ++Step)
		{
			// The site holds the machine at the start of its crossing leg until the truck stands still.
			if (!bHeldAtCrossing && Shuttle.GetStage() == S::ServiceTurn && Shuttle.GetServiceLegIndex() == 2)
			{
				Shuttle.SetTripHold(true, TEXT("Holding at the road crossing"));
				for (int32 Held = 0; Held < 300; ++Held) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
				TestTrue(TEXT("A held machine stays at the crossing turn"), Shuttle.GetStage() == S::ServiceTurn && Shuttle.GetServiceLegIndex() == 2 && Shuttle.IsTripHeld());
				Shuttle.SetTripHold(false);
				bHeldAtCrossing = true;
			}
			Shuttle.Tick(0.033);
			World.TickTestWorld(0.033f);
		}
		TestTrue(TEXT("The crossing hold was exercised"), bHeldAtCrossing);
		TestTrue(FString::Printf(TEXT("The machine reaches the pad without a block: %s"), *Shuttle.GetFailureReason()), Shuttle.GetStage() == S::ServicePad);
		// Each 90 deg turn is about the front axle (A ahead of the root), so the root lands at
		// (x0 + 1700 - A, y0 - 1000 + A): the geometry the site's leg measurement accounts for.
		const double A = Shuttle.GetAxleAheadCm();
		const FVector OnPad = Shuttle.GetMachine().GetRoot()->GetComponentLocation();
		TestTrue(FString::Printf(TEXT("The pad pose is the measured end of the legs (%.0f, %.0f; axle %.1f)"), OnPad.X, OnPad.Y, A),
			FMath::Abs(OnPad.X - (Parked.GetLocation().X + 1700.0 - A)) < 8.0 && FMath::Abs(OnPad.Y - (Parked.GetLocation().Y - 1000.0 + A)) < 8.0);
		for (int32 Held = 0; Held < 300; ++Held) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
		TestTrue(TEXT("The machine holds on the pad until released"), Shuttle.GetStage() == S::ServicePad && Shuttle.IsOnServicePad());
		TestTrue(TEXT("On the pad the hub counts are still the run's own"), Shuttle.GetHubDeliveries() == 3 && Shuttle.GetPalletsRestingInHub() == 3);
		Shuttle.ReleaseFromServicePad();
		for (Step = 0; Step < 40000 && Shuttle.GetStage() != S::Done && Shuttle.GetStage() != S::Blocked; ++Step) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
		TestTrue(FString::Printf(TEXT("The machine returns to its stand without a block: %s"), *Shuttle.GetFailureReason()), Shuttle.GetStage() == S::Done);
		TestTrue(TEXT("The trip is recorded as complete"), Shuttle.HasCompletedServiceTrip() && !Shuttle.IsOnServiceTrip());
		TestTrue(TEXT("Back from service the hub counts are unchanged"), Shuttle.GetHubDeliveries() == 3 && Shuttle.GetPalletsRestingInHub() == 3);
		const FTransform Back = Shuttle.GetMachine().GetRoot()->GetComponentTransform();
		TestTrue(FString::Printf(TEXT("It parks on the exact stand it left (%.1f cm, %.2f deg off)"),
			FVector::Dist2D(Back.GetLocation(), Parked.GetLocation()), FMath::RadiansToDegrees(Back.GetRotation().AngularDistance(Parked.GetRotation()))),
			FVector::Dist2D(Back.GetLocation(), Parked.GetLocation()) < 1.0 && FMath::RadiansToDegrees(Back.GetRotation().AngularDistance(Parked.GetRotation())) < 0.5);
		TestTrue(TEXT("Every delivered pallet still stands with its supplies after the trip"), Shuttle.HasCargoSupport() && Shuttle.IsComplete());
		TestFalse(TEXT("A second trip is not started from a serviced machine"), Shuttle.BeginServiceTrip(Legs, TEXT("test pad")));
	}
	Shuttle.Destroy();
	return true;
}

// W1's second 180 kg tote stopped at Release in the live September 26 run:
// the centered pallet rested 1.53 cm below the 123 cm stand top while the
// blades still bore its deck. Exercise the actual two-pallet job, including
// a variable render-frame schedule, without moving or attaching either load.
// 2026-11-13: a hub forklift's software record lost its delivery and resting counts while it was on a service trip, and
// a west shuttle's refuel record was cut at 240 characters in the middle of the truck's name. The record is now composed
// from parts: identity, both counts and the whole status always fit; the route wording is the first thing left out.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHubForkliftRecordTest, "FREQUENCY.Harbor.Vehicles.HubRecordKeepsCountsAndStatus",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqHubForkliftRecordTest::RunTest(const FString& Parameters)
{
	using H = FFreqForkliftHandoff;
	const FString Counts = TEXT("7 hub deliveries this run, 1 resting on its hub stands");
	const FString Progress = TEXT("pallet 1 of 2, set down 1, storage cycle 2");
	const TCHAR* Service[] = {
		TEXT("service between storage cycles at the maintenance zone pad, driving to the pad; service_drive"),
		TEXT("service between storage cycles at the maintenance zone pad, on the pad being serviced by the maintenance truck; service_pad"),
		TEXT("service between storage cycles at the maintenance zone pad, serviced, returning to its stand; service_turn_back") };
	// On its storage route the record reads exactly as it did.
	TestEqual(TEXT("The route record is unchanged"),
		H::ComposeHubRecord(11, TEXT("W2"), TEXT("IBC totes"), TEXT("into its supply hub stands through the west gate"), Progress,
			TEXT("3 hub deliveries this run, 1 resting on its hub stands"), TEXT("carry_up")),
		FString(TEXT("Forklift 11: yard shuttle W2, IBC totes into its supply hub stands through the west gate, pallet 1 of 2, set down 1, storage cycle 2; 3 hub deliveries this run, 1 resting on its hub stands; carry_up")));
	// Driving to service, on the pad and returning: identity, both counts and the whole service status.
	for (int32 Index = 0; Index < UE_ARRAY_COUNT(Service); ++Index)
	{
		const FString Record = H::ComposeHubRecord(7, TEXT("N2"), TEXT("survey equipment cases"), FString(), FString(), Counts, Service[Index]);
		TestTrue(FString::Printf(TEXT("Service record %d names the machine"), Index), Record.StartsWith(TEXT("Forklift 7: yard shuttle N2, survey equipment cases; ")));
		TestTrue(FString::Printf(TEXT("Service record %d keeps both hub counts"), Index), Record.Contains(Counts));
		TestTrue(FString::Printf(TEXT("Service record %d ends with its whole status"), Index), Record.EndsWith(Service[Index]));
		TestTrue(FString::Printf(TEXT("Service record %d fits the record (%d characters)"), Index, Record.Len()), Record.Len() <= H::RecordDescriptionChars);
	}
	// The refuel record that was cut on 2026-11-13 ("...its refuel by service_truc").
	const FString Refuel = TEXT("parked at its stand for its refuel by service_truck_fuel_two");
	const FString Parked = H::ComposeHubRecord(11, TEXT("W2"), TEXT("IBC totes"), TEXT("into the hub"), Progress,
		TEXT("3 hub deliveries this run, 1 resting on its hub stands"), Refuel);
	TestEqual(TEXT("The refuel record is whole"), Parked,
		FString(TEXT("Forklift 11: yard shuttle W2, IBC totes into the hub, pallet 1 of 2, set down 1, storage cycle 2; 3 hub deliveries this run, 1 resting on its hub stands; parked at its stand for its refuel by service_truck_fuel_two")));
	TestTrue(TEXT("The refuel record fits"), Parked.Len() <= H::RecordDescriptionChars);
	TestFalse(TEXT("The parked record does not repeat the route"), Parked.Contains(TEXT("supply hub stands")) || Parked.Contains(TEXT("west gate")));
	// Every hub forklift, with counts far beyond a demo run and the longest status: nothing is cut, and what is left out
	// goes in order (route wording, then pallet progress, then cargo words).
	const TCHAR* Names[] = { TEXT("S1"), TEXT("S2"), TEXT("E1"), TEXT("E2"), TEXT("N1"), TEXT("N2"), TEXT("W1"), TEXT("W2") };
	const TCHAR* Cargo[] = { TEXT("sandbag pallets"), TEXT("maintenance drums"), TEXT("survey equipment cases"), TEXT("sandbag pallets"),
		TEXT("maintenance drums"), TEXT("survey equipment cases"), TEXT("IBC totes"), TEXT("IBC totes") };
	const int32 Indices[] = { 0, 1, 3, 4, 6, 7, 10, 11 };
	const FString Big = TEXT("9999 hub deliveries this run, 24 resting on its hub stands");
	const FString LongProgress = TEXT("pallet 4 of 4, set down 4, storage cycle 999");
	for (int32 Shuttle = 0; Shuttle < UE_ARRAY_COUNT(Names); ++Shuttle)
	{
		for (int32 Index = 0; Index < UE_ARRAY_COUNT(Service); ++Index)
		{
			const FString Record = H::ComposeHubRecord(Indices[Shuttle], Names[Shuttle], Cargo[Shuttle], FString(), FString(), Big, Service[Index]);
			TestTrue(FString::Printf(TEXT("%s service %d fits whole with large counts (%d)"), Names[Shuttle], Index, Record.Len()),
				Record.Len() <= H::RecordDescriptionChars && Record.Contains(Big) && Record.EndsWith(Service[Index]));
		}
		const FString Record = H::ComposeHubRecord(Indices[Shuttle], Names[Shuttle], Cargo[Shuttle], TEXT("back to its row"), LongProgress, Big, Refuel);
		TestTrue(FString::Printf(TEXT("%s refuel fits whole with large counts (%d)"), Names[Shuttle], Record.Len()),
			Record.Len() <= H::RecordDescriptionChars && Record.Contains(Big) && Record.EndsWith(Refuel));
	}
	const FString LongStatus = FString(TEXT("parked at its stand for ")) + FString::ChrN(100, TEXT('x'));
	const FString Tight = H::ComposeHubRecord(11, TEXT("W2"), TEXT("survey equipment cases"), TEXT("into its supply hub stands through the west gate"), LongProgress, Big, LongStatus);
	TestTrue(FString::Printf(TEXT("A very long status still ends whole (%d characters)"), Tight.Len()),
		Tight.Len() <= H::RecordDescriptionChars && Tight.EndsWith(LongStatus) && Tight.Contains(Big) && Tight.StartsWith(TEXT("Forklift 11: yard shuttle W2")));
	TestFalse(TEXT("The route wording is the first thing left out"), Tight.Contains(TEXT("west gate")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqYardShuttleBreakBeforeFirstTripTest,
	"FREQUENCY.Harbor.Forklift.YardShuttleBreakBeforeFirstTrip", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** AUDIT-18 (audit, 2026-11-05): a mid-work sitting opens with E1 parked and due for its fuel. A break asked for before the
 *  first trip parks the machine where it settled, reports it on its break, and the resume starts the job it would have started. */
bool FFreqYardShuttleBreakBeforeFirstTripTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	FFreqForkliftHandoff::FLayout L;
	L.NamePrefix = TEXT("FreqShuttleBreakTest");
	L.bYardShuttle = true;
	L.GradeZ = 120.0;
	L.FloorZ = 120.0;
	L.TipWorld = FVector(-350.0, 5900.0, 0.0);
	L.Inward = FVector(0.0, 1.0, 0.0);
	L.PivotWorld = FVector(-350.0, 5400.0, 0.0);
	L.RowDirection = FVector(-1.0, 0.0, 0.0);
	L.PalletCount = 3;
	L.Cargo = FFreqPalletStock::ECargoKind::BerthSupplies;
	AddBlockingBox(Owner, TEXT("Apron"), FVector(8000, 8000, 40), FTransform(FVector(0.0, 6500.0, L.GradeZ - 20)));
	World.BeginPlayInTestWorld();
	World.TickTestWorld(0.001f);
	FFreqForkliftHandoff Shuttle;
	if (!Shuttle.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Shuttle.GetFailureReason()); return false; }
	Shuttle.SetContinuous(true);
	const FString Reason = TEXT("its refuel by the test truck");
	Shuttle.RequestBreak(Reason);
	const FVector Start = Shuttle.GetMachine().GetRoot()->GetComponentLocation();
	using EStage = FFreqForkliftHandoff::EStage;
	for (int32 Step = 0; Step < 400 && Shuttle.GetStage() == EStage::SettleSource; ++Step) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
	if (!TestTrue(FString::Printf(TEXT("The machine parks after its settle, before any trip (stage %d: %s)"), static_cast<int32>(Shuttle.GetStage()), *Shuttle.GetFailureReason()),
		Shuttle.GetStage() == EStage::Done)) return false;
	TestTrue(TEXT("It reports its break and the reason"), Shuttle.IsOnBreak() && Shuttle.GetBreakReason() == Reason);
	for (int32 Step = 0; Step < 200; ++Step) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
	TestTrue(TEXT("It waits at its stand for as long as the break lasts"), Shuttle.GetStage() == EStage::Done
		&& Shuttle.GetMachine().GetRoot()->GetComponentLocation().Equals(Start, 0.1));
	TestEqual(TEXT("No pallet has moved or been counted"), Shuttle.GetDeliveredPalletCount(), 0);
	Shuttle.ResumeCycle();
	TestTrue(TEXT("The resume starts the job it would have started"), Shuttle.GetStage() == EStage::Approach && !Shuttle.IsOnBreak());
	TestEqual(TEXT("The panel's plain words follow the step"), FString(Shuttle.GetYardStepWords()), FString(TEXT("Picking up")));
	for (int32 Step = 0; Step < 60; ++Step) { Shuttle.Tick(0.033); World.TickTestWorld(0.033f); }
	TestTrue(TEXT("It drives off toward its first pallet"), Shuttle.GetStage() != EStage::Blocked
		&& !Shuttle.GetMachine().GetRoot()->GetComponentLocation().Equals(Start, 1.0));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqWestToteContactTest,
	"FREQUENCY.Harbor.Forklift.WestToteContact", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqWestToteContactTest::RunTest(const FString& Parameters)
{
	using S = FFreqForkliftHandoff::EStage;
	for (int32 Case = 0; Case < 4; ++Case)
	{
		const bool bMixedFrames = Case == 1;
		const bool bFastFrames = Case == 2;
		const bool bMissingRail = Case == 3;
		const FString Label = bMissingRail ? TEXT("missing rail") : bMixedFrames ? TEXT("mixed frames") : bFastFrames ? TEXT("60 Hz frames") : TEXT("33 ms frames");
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		FFreqForkliftHandoff::FLayout L;
		L.NamePrefix = TEXT("FreqWestToteTest");
		L.bYardShuttle = true;
		L.GradeZ = L.FloorZ = 120.0;
		L.TipWorld = FVector(1300, 6750, 0);
		L.Inward = FVector(1, 0, 0);
		L.PivotWorld = FVector(800, 6750, 0);
		L.RowDirection = FVector(0, -1, 0);
		L.PalletCount = 2;
		L.RowFirstPalletCm = 500.0;
		L.FirstSlotCm = 340.0;
		L.Cargo = FFreqPalletStock::ECargoKind::Totes;
		AddBlockingBox(Owner, TEXT("Apron"), FVector(6000, 6000, 40), FTransform(FVector(1300, 6750, 100)));
		FFreqForkliftHandoff Shuttle;
		if (!Shuttle.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Shuttle.GetFailureReason()); return false; }
		TArray<UStaticMeshComponent*> Pallets;
		TArray<UStaticMeshComponent*> Totes;
		for (int32 Index = 0; Index < 2; ++Index)
		{
			UStaticMeshComponent* Pallet = nullptr;
			UStaticMeshComponent* Tote = nullptr;
			for (UActorComponent* Component : Owner->GetComponents())
			{
				if (Component->GetName() == FString::Printf(TEXT("FreqWestToteTestSupplies_%d_Pallet"), Index)) Pallet = Cast<UStaticMeshComponent>(Component);
				if (Component->GetName() == FString::Printf(TEXT("FreqWestToteTestSupplies_%d_Supply_00"), Index)) Tote = Cast<UStaticMeshComponent>(Component);
			}
			if (!TestTrue(TEXT("Production pallet and tote exist as separate dynamic bodies"),
				Pallet && Tote && Pallet->IsSimulatingPhysics() && Tote->IsSimulatingPhysics())) return false;
			Pallets.Add(Pallet); Totes.Add(Tote);
		}
		World.BeginPlayInTestWorld();
		int32 Delivered = 0;
		bool bRemovedRail = false;
		double LowestReleaseSeparation = DBL_MAX;
		for (int32 Step = 0; Step < 24000 && Shuttle.GetStage() != S::Done && Shuttle.GetStage() != S::Blocked; ++Step)
		{
			if (bMissingRail && !bRemovedRail && Shuttle.GetStage() == S::Deposit)
			{
				AddExpectedError(TEXT("a required pallet, supply, machine or support body is missing"), EAutomationExpectedErrorFlags::Contains, 1);
				Shuttle.GetReceivingPort()->DestroyComponent();
				bRemovedRail = true;
			}
			const double Dt = bFastFrames ? 1.0 / 60.0 : bMixedFrames && Step % 7 == 0 ? 0.125 : 0.033;
			Shuttle.Tick(Dt);
			World.TickTestWorld(static_cast<float>(Dt));
			if (Shuttle.GetStage() == S::Release || Shuttle.GetStage() == S::Withdraw)
			{
				const double Separation = Shuttle.GetPalletBody()->Bounds.GetBox().Min.Z - 123.0;
				LowestReleaseSeparation = FMath::Min(LowestReleaseSeparation, Separation);
			}
			if (Shuttle.GetDeliveredPalletCount() > Delivered)
			{
				Delivered = Shuttle.GetDeliveredPalletCount();
				TestTrue(Label + TEXT(": receipt requires the same supported pallet and clear blades"),
					Shuttle.GetPalletBody() == Pallets[Delivered - 1] && Shuttle.HasReceivingSupport() && Shuttle.AreForksClear());
				TestTrue(Label + TEXT(": original tote still bears on its original pallet"),
					Shuttle.GetCargoBodies().Num() == 1 && Shuttle.GetCargoBodies()[0].Get() == Totes[Delivered - 1] && Shuttle.HasCargoSupport());
			}
		}
		AddInfo(FString::Printf(TEXT("W1 %s: stage=%s delivered=%d lowest_release_separation_cm=%.6f reason=%s"),
			*Label, Shuttle.GetStageName(), Delivered, LowestReleaseSeparation == DBL_MAX ? 0.0 : LowestReleaseSeparation, *Shuttle.GetFailureReason()));
		if (bMissingRail)
		{
			TestTrue(TEXT("Missing receiving rail stops the physical job"), bRemovedRail && Shuttle.GetStage() == S::Blocked);
			TestEqual(TEXT("Missing receiving rail cannot produce a delivery"), Delivered, 0);
		}
		else
		{
			TestTrue(Label + TEXT(": both tote deliveries finish without a block"), Shuttle.GetStage() == S::Done);
			TestEqual(Label + TEXT(": two physically separated deliveries"), Delivered, 2);
			for (int32 Step = 0; Step < 90; ++Step) World.TickTestWorld(0.033f);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FVector At = Pallets[Index]->GetComponentLocation();
				const double ExpectedX = Index == 0 ? 1880.0 : 1640.0;
				TestTrue(Label + TEXT(": deposited bodies remain stable on their intended stand"),
					FMath::Abs(At.X - ExpectedX) < 3.0 && FMath::Abs(At.Y - 6750.0) < 3.0
					&& FMath::Abs(Pallets[Index]->Bounds.GetBox().Min.Z - 123.0) <= 1.5
					&& Pallets[Index]->GetUpVector().Z > 0.985 && Pallets[Index]->GetPhysicsLinearVelocity().Size() < 3.0
					&& Totes[Index]->GetUpVector().Z > 0.985 && Totes[Index]->GetPhysicsLinearVelocity().Size() < 3.0);
			}
		}
		Shuttle.Destroy();
	}
	return true;
}

// September 30 SIE: N1's four-drum load stayed upright, but its pallet settled
// 1.6 cm into the low receiving rails during release. Keep the 1.5 cm contact
// guard and exercise all three real deliveries at N1's production layout.
IMPLEMENT_COMPLEX_AUTOMATION_TEST(FFreqNorthDrumContactTest,
	"FREQUENCY.Harbor.Forklift.NorthDrumContact", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

void FFreqNorthDrumContactTest::GetTests(TArray<FString>& Names, TArray<FString>& Commands) const
{
	const TCHAR* Cases[] = { TEXT("ThirtyThreeMs"), TEXT("MixedFrames"), TEXT("SixtyHz"),
		TEXT("MissingRail"), TEXT("RecordedFrames"), TEXT("ThreeSeventyMs"),
		TEXT("SouthThirtyThreeMs"), TEXT("SouthRecordedFrames"), TEXT("SouthSixtyHz"), TEXT("SouthMissingRail") };
	for (int32 Index = 0; Index < UE_ARRAY_COUNT(Cases); ++Index)
	{
		Names.Add(Cases[Index]);
		Commands.Add(FString::FromInt(Index));
	}
}

bool FFreqNorthDrumContactTest::RunTest(const FString& Parameters)
{
	using S = FFreqForkliftHandoff::EStage;
	const int32 SelectedCase = Parameters.IsEmpty() ? INDEX_NONE : FCString::Atoi(*Parameters);
	for (int32 Case = 0; Case < 10; ++Case)
	{
		if (SelectedCase != INDEX_NONE && Case != SelectedCase) continue;
		const bool bSouth = Case >= 6;
		const int32 CadenceCase = bSouth ? (Case == 7 ? 4 : Case == 8 ? 2 : Case == 9 ? 3 : 0) : Case;
		const bool bMixedFrames = CadenceCase == 1;
		const bool bFastFrames = CadenceCase == 2;
		const bool bMissingRail = CadenceCase == 3;
		const bool bRecordedFrames = CadenceCase == 4;
		const bool bLongFrames = CadenceCase == 5;
		const FString Label = bMissingRail ? TEXT("missing rail") : bRecordedFrames ? TEXT("197/370 ms frames")
			: bLongFrames ? TEXT("370 ms frames") : bMixedFrames ? TEXT("mixed frames") : bFastFrames ? TEXT("60 Hz frames") : TEXT("33 ms frames");
		FTestWorldWrapper World;
		if (!World.CreateTestWorld(EWorldType::Game)) return false;
		AActor* Owner = HandoffTestOwner(World.GetTestWorld());
		FFreqForkliftHandoff::FLayout L;
		L.NamePrefix = bSouth ? TEXT("FreqSouthDrumTest") : TEXT("FreqNorthDrumTest");
		L.bYardShuttle = true;
		L.GradeZ = L.FloorZ = 120.0;
		// S2's exact production assignment: four pallets and a +Y lane, not N1's mirrored route.
		L.TipWorld = bSouth ? FVector(2850, 5300, 0) : FVector(2150, 8000, 0);
		L.Inward = bSouth ? FVector(0, 1, 0) : FVector(0, -1, 0);
		L.PivotWorld = bSouth ? FVector(2850, 4300, 0) : FVector(2150, 8400, 0);
		L.RowDirection = bSouth ? FVector(1, 0, 0) : FVector(-1, 0, 0);
		L.PalletCount = bSouth ? 4 : 3;
		L.RowFirstPalletCm = bSouth ? 680.0 : 480.0;
		L.FirstSlotCm = bSouth ? 340.0 : 600.0;
		L.Cargo = FFreqPalletStock::ECargoKind::MaintenanceDrums;
		L.PivotRateDegPerSec = 6.5;
		AddBlockingBox(Owner, TEXT("Apron"), bSouth ? FVector(10000, 6000, 40) : FVector(6000, 6000, 40),
			FTransform(bSouth ? FVector(2850, 5500, 100) : FVector(2150, 8000, 100)));
		FFreqForkliftHandoff Shuttle;
		if (!Shuttle.Create(Owner, Owner->GetRootComponent(), L)) { AddError(Shuttle.GetFailureReason()); return false; }
		TArray<UStaticMeshComponent*> Pallets;
		TArray<UStaticMeshComponent*> Drums;
		for (int32 Index = 0; Index < L.PalletCount; ++Index)
		{
			UStaticMeshComponent* Pallet = nullptr;
			for (UActorComponent* Component : Owner->GetComponents())
			{
				const FString Name = Component->GetName();
				if (Name == FString::Printf(TEXT("%sSupplies_%d_Pallet"), *L.NamePrefix, Index)) Pallet = Cast<UStaticMeshComponent>(Component);
				for (int32 Drum = 0; Drum < 4; ++Drum)
					if (Name == FString::Printf(TEXT("%sSupplies_%d_Supply_%02d"), *L.NamePrefix, Index, Drum))
						Drums.Add(Cast<UStaticMeshComponent>(Component));
			}
			if (!TestTrue(TEXT("Original pallet is a separate dynamic body"), Pallet && Pallet->IsSimulatingPhysics())) return false;
			Pallets.Add(Pallet);
		}
		if (!TestEqual(TEXT("All original drums exist"), Drums.Num(), L.PalletCount * 4)) return false;
		for (UStaticMeshComponent* Drum : Drums)
			if (!TestTrue(TEXT("Each drum is a separate dynamic body"), Drum && Drum->IsSimulatingPhysics())) return false;
		World.BeginPlayInTestWorld();
		int32 Delivered = 0;
		bool bRemovedRail = false;
		double LowestReleaseSeparation = DBL_MAX;
		double LowestReleaseEntrySeparation = DBL_MAX;
		double HighestReleaseCargoSpeed = 0.0;
		double FirstApproachWorldSeconds = 0.0;
		bool bFirstEngagementReached = false;
		for (int32 Step = 0; Step < 54000 && Shuttle.GetStage() != S::Done && Shuttle.GetStage() != S::Blocked; ++Step)
		{
			if (bMissingRail && !bRemovedRail && Shuttle.GetStage() == S::Deposit)
			{
				AddExpectedError(TEXT("a required pallet, supply, machine or support body is missing"), EAutomationExpectedErrorFlags::Contains, 1);
				Shuttle.GetReceivingPort()->DestroyComponent();
				bRemovedRail = true;
			}
			const double Dt = bRecordedFrames ? (Step % 2 == 0 ? 0.197 : 0.370) : bLongFrames ? 0.370
				: bFastFrames ? 1.0 / 60.0 : bMixedFrames && Step % 7 == 0 ? 0.125 : 0.033;
			const S Before = Shuttle.GetStage();
			const double BeforeWorldSeconds = World.GetTestWorld()->GetTimeSeconds();
			// The site actor ticks its shuttles with the world's DeltaSeconds, which the project clamps to 1/15 s
			// (DefaultGame.ini MaxUndilatedFrameTime, 2026-10-11); physics advances the same interval. Feed the
			// controller that same clamped interval for every recorded, long or mixed frame, as the game does.
			Shuttle.Tick(World.GetTestWorld()->GetWorldSettings()->FixupDeltaSeconds(static_cast<float>(Dt), static_cast<float>(Dt)));
			if (Before == S::Deposit && Shuttle.GetStage() == S::Release)
			{
				LowestReleaseEntrySeparation = FMath::Min(LowestReleaseEntrySeparation,
					Shuttle.GetPalletBody()->Bounds.GetBox().Min.Z - Shuttle.GetReceivingPort()->Bounds.GetBox().Max.Z);
				for (UStaticMeshComponent* Rail : {Shuttle.GetReceivingPort(), Shuttle.GetReceivingStarboard()})
				{
					FHitResult Hit;
					const FVector Center = Rail->GetComponentLocation();
					const bool bHit = Rail->LineTraceComponent(Hit, Center + FVector(0, 0, 20), Center - FVector(0, 0, 20), FCollisionQueryParams());
					AddInfo(FString::Printf(TEXT("%s Release %d rail=%s actual_hit=%d actual_top_cm=%.6f pallet_bottom_cm=%.6f"),
						*L.NamePrefix, Delivered, *Rail->GetName(), bHit ? 1 : 0, bHit ? Hit.ImpactPoint.Z : -DBL_MAX,
						Shuttle.GetPalletBody()->Bounds.GetBox().Min.Z));
					TestTrue(TEXT("Release rail collision plane matches its visible top"), bHit && FMath::Abs(Hit.ImpactPoint.Z - 123.0) < 0.01);
				}
			}
			World.TickTestWorld(static_cast<float>(Dt));
			if (!bFirstEngagementReached && Before == S::Approach)
				FirstApproachWorldSeconds += World.GetTestWorld()->GetTimeSeconds() - BeforeWorldSeconds;
			bFirstEngagementReached |= Shuttle.GetStage() == S::Engage;
			if (Shuttle.GetStage() == S::Release || Shuttle.GetStage() == S::Withdraw)
			{
				LowestReleaseSeparation = FMath::Min(LowestReleaseSeparation, Shuttle.GetPalletBody()->Bounds.GetBox().Min.Z - 123.0);
				for (const auto& Drum : Shuttle.GetCargoBodies())
					if (Drum.IsValid()) HighestReleaseCargoSpeed = FMath::Max(HighestReleaseCargoSpeed,
						(Drum->GetPhysicsLinearVelocity() - Shuttle.GetPalletBody()->GetPhysicsLinearVelocity()).Size());
			}
			if (Shuttle.GetDeliveredPalletCount() > Delivered)
			{
				Delivered = Shuttle.GetDeliveredPalletCount();
				TestTrue(Label + TEXT(": receipt requires the same pallet, actual receiving contact and clear blades"),
					Shuttle.GetPalletBody() == Pallets[Delivered - 1] && Shuttle.HasReceivingSupport() && Shuttle.AreForksClear());
				TestTrue(Label + TEXT(": all four original drums remain on that pallet"), Shuttle.GetCargoBodies().Num() == 4 && Shuttle.HasCargoSupport());
				for (const auto& Body : Shuttle.GetCargoBodies())
					TestTrue(Label + TEXT(": no supply identity was replaced"), Drums.Contains(Body.Get()));
			}
		}
		AddInfo(FString::Printf(TEXT("%s %s: stage=%s delivered=%d lowest_release_separation_cm=%.6f release_entry_separation_cm=%.6f release_cargo_relative_speed_cm_s=%.6f first_approach_world_seconds=%.3f reason=%s"),
			bSouth ? TEXT("S2") : TEXT("N1"), *Label, Shuttle.GetStageName(), Delivered, LowestReleaseSeparation == DBL_MAX ? 0.0 : LowestReleaseSeparation,
			LowestReleaseEntrySeparation == DBL_MAX ? 0.0 : LowestReleaseEntrySeparation, HighestReleaseCargoSpeed, FirstApproachWorldSeconds, *Shuttle.GetFailureReason()));
		TestTrue(Label + TEXT(": actual first approach uses the elapsed world time without the old 33 ms truncation"),
			bFirstEngagementReached && FirstApproachWorldSeconds > 0.0 && FirstApproachWorldSeconds < 60.0);
		if (bMissingRail)
		{
			TestTrue(TEXT("Missing receiving rail stops the job"), bRemovedRail && Shuttle.GetStage() == S::Blocked);
			TestEqual(TEXT("Missing receiving rail cannot produce a receipt"), Delivered, 0);
		}
		else
		{
			TestTrue(Label + TEXT(": blades do not start release with the pallet below the receiving rails"),
				LowestReleaseEntrySeparation != DBL_MAX && LowestReleaseEntrySeparation >= -0.1);
			TestTrue(Label + TEXT(": all four drum velocities remain within the existing cargo support limit during release"),
				HighestReleaseCargoSpeed <= 20.0);
			TestTrue(Label + TEXT(": all original drum deliveries finish without a block"), Shuttle.GetStage() == S::Done);
			TestEqual(Label + TEXT(": every delivery physically separated"), Delivered, L.PalletCount);
			for (int32 Step = 0; Step < 90; ++Step) World.TickTestWorld(0.033f);
			for (int32 Index = 0; Index < L.PalletCount; ++Index)
			{
				const FVector At = Pallets[Index]->GetComponentLocation();
				const FVector Expected = L.TipWorld + L.Inward * (L.FirstSlotCm + (L.PalletCount - 1 - Index) * 240.0);
				TestTrue(Label + TEXT(": deposited pallet stays stable on its intended stand"),
					FMath::Abs(At.X - Expected.X) < 3.0 && FMath::Abs(At.Y - Expected.Y) < 3.0
					&& FMath::Abs(Pallets[Index]->Bounds.GetBox().Min.Z - 123.0) <= 1.5
					&& Pallets[Index]->GetUpVector().Z > 0.985 && Pallets[Index]->GetPhysicsLinearVelocity().Size() < 3.0);
			}
			for (UStaticMeshComponent* Drum : Drums)
				TestTrue(Label + TEXT(": each original drum remains upright and settled"), Drum->GetUpVector().Z > 0.985 && Drum->GetPhysicsLinearVelocity().Size() < 3.0);
		}
		Shuttle.Destroy();
	}
	return true;
}

// September 30, 2026: station 1's first release blocked for good. The blade was lowering off the deck of the
// pallet it had just set down; the sweep started in contact (depth 0.000000, normal up) and the guard read the
// downward move as moving into the pallet. The verdict for a shallow start overlap is now the geometry's: a move
// that leaves the contact or slides along it is clear, a move that deepens it is not.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftBladeStartOverlapTest,
	"FREQUENCY.Harbor.Forklift.BladeStartOverlap", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftBladeStartOverlapTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* TestWorld = World.GetTestWorld();
	AActor* Owner = HandoffTestOwner(TestWorld);
	FFreqPalletStock Stock;
	// A fixed pallet at the origin, level: its pose is exact, so the overlaps below are exact.
	if (!Stock.Create(Owner, Owner->GetRootComponent(), FTransform::Identity, TEXT("BladeOverlapProbe"),
		FFreqPalletStock::ECargoKind::SurveyEquipment, false))
	{
		AddError(FString::Printf(TEXT("The production pallet is unavailable: %s"), *Stock.GetFailureReason()));
		return false;
	}
	World.BeginPlayInTestWorld();
	World.TickTestWorld(0.1f);
	UStaticMeshComponent* Pallet = Stock.GetPalletBody();
	if (!TestNotNull(TEXT("The pallet body exists"), Pallet)) return false;

	// The V12 blade contact box (255 x 17 x 6 cm) in the pallet's +47 pocket, its top Overlap cm into the
	// deck underside (26 cm): the resting state of a blade that has just set a pallet down.
	const FVector Half(127.5, 8.5, 3.0);
	const FQuat Level = FQuat::Identity;
	for (const double Overlap : { 0.0, 0.00015, 0.0002, 0.01, 0.1, 0.24 })
	{
		const FVector Start(0.0, 47.0, FFreqPalletStock::DeckUndersideCm - Half.Z + Overlap);
		FHitResult Contact;
		Contact.Component = Pallet;
		// Lowering off the deck (the release), sliding out along the pocket (the withdrawal) and driving
		// up into the deck are the three moves a blade makes against it.
		const FVector Down = Start - FVector(0.0, 0.0, 0.35);
		const FVector Slide = Start + FVector(-0.35, 0.0, 0.0);
		const FVector Up = Start + FVector(0.0, 0.0, 0.35);
		TestFalse(FString::Printf(TEXT("A blade %.5f cm into the deck underside may lower off it"), Overlap),
			FFreqForkliftHandoff::ShallowStartOverlapObstructs(Contact, Half, Level, Start, Down));
		TestFalse(FString::Printf(TEXT("A blade %.5f cm into the deck underside may slide along the pocket"), Overlap),
			FFreqForkliftHandoff::ShallowStartOverlapObstructs(Contact, Half, Level, Start, Slide));
		TestTrue(FString::Printf(TEXT("A blade %.5f cm into the deck underside may not be driven further up into it"), Overlap),
			FFreqForkliftHandoff::ShallowStartOverlapObstructs(Contact, Half, Level, Start, Up));

		// What the engine itself reports for the lowering sweep from this resting state (the premise of the
		// September 30 block): recorded, not asserted, so a change in the engine's convention shows up here.
		FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqBladeOverlapProbe), false);
		for (const auto& Cargo : Stock.GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());
		TArray<FHitResult> Hits;
		TestWorld->SweepMultiByChannel(Hits, Start, Down, Level, ECC_Visibility, FCollisionShape::MakeBox(Half), Query);
		for (const FHitResult& Hit : Hits)
			AddInfo(FString::Printf(TEXT("Engine sweep, overlap %.5f cm, lowering 0.35: against=%s blocking=%d start_pen=%d depth=%.6f normal=(%.4f,%.4f,%.4f) verdict_obstructs=%d"),
				Overlap, Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("none"), Hit.bBlockingHit ? 1 : 0,
				Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth, Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z,
				FFreqForkliftHandoff::ShallowStartOverlapObstructs(Hit, Half, Level, Start, Down) ? 1 : 0));
		if (Hits.IsEmpty()) AddInfo(FString::Printf(TEXT("Engine sweep, overlap %.5f cm, lowering 0.35: no hit"), Overlap));
	}
	Stock.Destroy();
	return true;
}

// October 1, 2026: FreqShuttleN1 (05:38 CT) and FreqShuttleS2 (10:59 CT) blocked for good at their second
// release. Each blade, lowering 3 cm straight down in the fork pocket of the pallet it had just set down, was
// touching the pocket's side: the sweep met it at the start of the move (no penetration) with a normal within
// 4.9 deg of horizontal, and the guard read the slide as moving into the pallet. A touching contact is now
// judged by the geometry when the move runs along its plane; a move into the face is still refused.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqForkliftBladeTouchingPocketSideTest,
	"FREQUENCY.Harbor.Forklift.BladeTouchingPocketSide", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqForkliftBladeTouchingPocketSideTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* TestWorld = World.GetTestWorld();
	AActor* Owner = HandoffTestOwner(TestWorld);
	FFreqPalletStock Stock;
	if (!Stock.Create(Owner, Owner->GetRootComponent(), FTransform::Identity, TEXT("BladePocketSideProbe"),
		FFreqPalletStock::ECargoKind::MaintenanceDrums, false))
	{
		AddError(FString::Printf(TEXT("The production pallet is unavailable: %s"), *Stock.GetFailureReason()));
		return false;
	}
	World.BeginPlayInTestWorld();
	World.TickTestWorld(0.1f);
	UStaticMeshComponent* Pallet = Stock.GetPalletBody();
	if (!TestNotNull(TEXT("The pallet body exists"), Pallet)) return false;

	// The V12 blade contact box (255 x 17 x 6 cm) in the pallet's +47 pocket, 0.5 cm under the deck so the
	// deck underside plays no part: find the pocket's side by sweeping the blade across the pocket.
	const FVector Half(127.5, 8.5, 3.0);
	const FQuat Level = FQuat::Identity;
	const FCollisionShape Blade = FCollisionShape::MakeBox(Half);
	FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqBladePocketSideProbe), false);
	for (const auto& Cargo : Stock.GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());
	const FVector Centre(0.0, 47.0, FFreqPalletStock::DeckUndersideCm - Half.Z - 0.5);
	FHitResult Side;
	bool bFound = false;
	for (const double Direction : { 1.0, -1.0 })
	{
		if (TestWorld->SweepSingleByChannel(Side, Centre, Centre + FVector(0.0, Direction * 60.0, 0.0), Level,
			ECC_Visibility, Blade, Query) && Side.GetComponent() == Pallet && !Side.bStartPenetrating)
		{ bFound = true; break; }
	}
	if (!TestTrue(TEXT("The blade meets a side of its fork pocket when moved across it"), bFound)) return false;
	const FVector Touching = Side.Location;
	const FVector Wall = -Side.ImpactNormal.GetSafeNormal2D();
	AddInfo(FString::Printf(TEXT("Pocket side met at blade centre (%.3f, %.3f, %.3f), face normal (%.4f, %.4f, %.4f)"),
		Touching.X, Touching.Y, Touching.Z, Side.ImpactNormal.X, Side.ImpactNormal.Y, Side.ImpactNormal.Z));

	// What the engine reports for the 3 cm release lowering from that touching pose: recorded, not asserted.
	TArray<FHitResult> Hits;
	const FVector Down = Touching - FVector(0.0, 0.0, 3.0);
	TestWorld->SweepMultiByChannel(Hits, Touching, Down, Level, ECC_Visibility, Blade, Query);
	for (const FHitResult& Hit : Hits)
		AddInfo(FString::Printf(TEXT("Engine sweep, lowering 3 cm beside the pocket side: against=%s blocking=%d start_pen=%d time=%.6f normal=(%.4f,%.4f,%.4f) verdict_obstructs=%d"),
			Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("none"), Hit.bBlockingHit ? 1 : 0, Hit.bStartPenetrating ? 1 : 0,
			Hit.Time, Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z,
			FFreqForkliftHandoff::TouchingContactObstructs(Hit, Half, Level, Touching, Down) ? 1 : 0));

	// The October 1 contacts: met at the very start, no penetration, the face normal leaning 4.9 deg upward
	// (FreqShuttleS2) or flat (FreqShuttleN1).
	for (const double LeanDeg : { 0.0, 4.9 })
	{
		FHitResult Contact;
		Contact.Component = Pallet;
		Contact.bBlockingHit = true;
		Contact.bStartPenetrating = false;
		Contact.Time = 0.00024;
		Contact.ImpactPoint = Touching + Wall * Half.Y;
		Contact.ImpactNormal = (-Wall * FMath::Cos(FMath::DegreesToRadians(LeanDeg))
			+ FVector::UpVector * FMath::Sin(FMath::DegreesToRadians(LeanDeg))).GetSafeNormal();
		Contact.Normal = Contact.ImpactNormal;
		const FVector Withdraw = Touching - FVector(3.0, 0.0, 0.0);
		const FVector Into = Touching + Wall * 1.0;
		const FVector ShallowInto = Touching + Wall * 0.5 - FVector(0.0, 0.0, 3.0);
		TestFalse(FString::Printf(TEXT("Lean %.1f: a blade touching the pocket side may lower 3 cm along it"), LeanDeg),
			FFreqForkliftHandoff::TouchingContactObstructs(Contact, Half, Level, Touching, Down));
		TestFalse(FString::Printf(TEXT("Lean %.1f: a blade touching the pocket side may withdraw along it"), LeanDeg),
			FFreqForkliftHandoff::TouchingContactObstructs(Contact, Half, Level, Touching, Withdraw));
		TestTrue(FString::Printf(TEXT("Lean %.1f: a blade may not be driven into the pocket side"), LeanDeg),
			FFreqForkliftHandoff::TouchingContactObstructs(Contact, Half, Level, Touching, Into));
		TestTrue(FString::Printf(TEXT("Lean %.1f: a lowering that also presses 0.5 cm into the side is refused by the geometry"), LeanDeg),
			FFreqForkliftHandoff::TouchingContactObstructs(Contact, Half, Level, Touching, ShallowInto));
		// A contact met part-way along the move was not there at its start: the normal's verdict stands.
		Contact.Time = 0.5;
		TestTrue(FString::Printf(TEXT("Lean %.1f: a contact met mid-move keeps the guard's verdict"), LeanDeg),
			FFreqForkliftHandoff::TouchingContactObstructs(Contact, Half, Level, Touching, Down));
		// A contact past the end of the move is not reached by it (2026-11-04, FreqShuttleE2: time 8.06 on a 0.93 cm
		// lowering, with a 0.008 cm drift along the normal). The same contact inside the move still stops the machine,
		// and a start overlap deeper than the tolerance is never excused.
		const FVector Drifting = Wall * 0.0083 - FVector(0.0, 0.0, 0.93);
		Contact.ImpactNormal = -Wall;
		TestTrue(FString::Printf(TEXT("Lean %.1f: a drifting move meets a contact inside the move"), LeanDeg),
			FFreqForkliftHandoff::MovingIntoHit(Contact, Drifting));
		Contact.Time = 8.055482;
		TestFalse(FString::Printf(TEXT("Lean %.1f: a contact past the move's end is not reached"), LeanDeg),
			FFreqForkliftHandoff::MovingIntoHit(Contact, Drifting));
		Contact.bStartPenetrating = true;
		Contact.PenetrationDepth = 1.0;
		TestTrue(FString::Printf(TEXT("Lean %.1f: a deep start overlap still obstructs"), LeanDeg),
			FFreqForkliftHandoff::MovingIntoHit(Contact, Drifting));
	}
	Stock.Destroy();
	return true;
}

// The release settling window judges a supply by whether it is still over its pallet, not by whether a deck
// probe happens to hit: a case in the air for a moment still counts as on the pallet; a drum that has slid
// off, been thrown clear or tipped over does not.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqPalletStockCargoOnPalletTest,
	"FREQUENCY.Harbor.Forklift.CargoOnPallet", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqPalletStockCargoOnPalletTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper World;
	if (!World.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = HandoffTestOwner(World.GetTestWorld());
	FFreqPalletStock Stock;
	if (!Stock.Create(Owner, Owner->GetRootComponent(), FTransform::Identity, TEXT("CargoOnPalletProbe"),
		FFreqPalletStock::ECargoKind::MaintenanceDrums, false))
	{
		AddError(FString::Printf(TEXT("The production pallet is unavailable: %s"), *Stock.GetFailureReason()));
		return false;
	}
	World.BeginPlayInTestWorld();
	World.TickTestWorld(0.1f);
	if (!TestTrue(TEXT("Four supplies are stocked"), Stock.GetCargoBodies().Num() == 4)) return false;
	UStaticMeshComponent* First = Stock.GetCargoBodies()[0].Get();
	if (!TestNotNull(TEXT("The first supply body exists"), First)) return false;
	const FTransform Seated = First->GetComponentTransform();

	TestTrue(TEXT("Supplies seated on the deck are over their pallet"), Stock.IsCargoOnPallet());
	First->SetWorldLocation(Seated.GetLocation() + FVector(0.0, 0.0, 3.4));
	TestTrue(TEXT("A supply hopping 3.4 cm off the deck is still over its pallet"), Stock.IsCargoOnPallet());
	First->SetWorldLocation(Seated.GetLocation() + FVector(0.0, 0.0, -1.0));
	TestTrue(TEXT("A supply pressed 1 cm into the boards for a frame is still over its pallet"), Stock.IsCargoOnPallet());
	First->SetWorldLocation(Seated.GetLocation() + FVector(0.0, 200.0, 0.0));
	TestFalse(TEXT("A supply slid clear of the deck footprint is not over its pallet"), Stock.IsCargoOnPallet());
	First->SetWorldLocation(Seated.GetLocation() + FVector(0.0, 0.0, 120.0));
	TestFalse(TEXT("A supply thrown a metre above the deck is not over its pallet"), Stock.IsCargoOnPallet());
	First->SetWorldLocation(Seated.GetLocation());
	First->SetWorldRotation(FRotator(90.0, 0.0, 0.0));
	TestFalse(TEXT("A supply tipped onto its side is not over its pallet"), Stock.IsCargoOnPallet());
	First->SetWorldTransform(Seated);
	TestTrue(TEXT("The supply seated again is over its pallet"), Stock.IsCargoOnPallet());
	Stock.Destroy();
	return true;
}
#endif
