// Copyright FREQ Systems. All Rights Reserved.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "FreqServiceTruckRoute.h"
#include "FrequencyHarborSiteActor.h"
#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "ProceduralMeshComponent.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Actor.h"
#include "Misc/AutomationTest.h"
#include "Tests/AutomationCommon.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceTruckRouteGeometryTest,
	"FREQUENCY.Harbor.Vehicles.ServiceDispatchRoute",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqServiceTruckRouteGeometryTest::RunTest(const FString& Parameters)
{
	FFreqServiceTruckRoute Route;
	const FVector2D Home(-5700.0, 11439.0);
	Route.Build(Home);
	TestTrue(TEXT("Dispatch begins at the existing parked centre"), Route.At(0).Center.Equals(Home, 0.01));
	TestTrue(TEXT("The support stop is on the warehouse apron, away from waterside work"),
		Route.At(Route.StationDistanceCm).Center.Equals(FVector2D(-4322.1825, 11116.8175), 0.01));
	TestTrue(TEXT("The route returns to the original parking position"), Route.At(Route.TotalDistanceCm).Center.Equals(Home, 0.01));
	TestTrue(TEXT("The truck returns facing forward along its parking lane"), FMath::IsNearlyZero(Route.At(Route.TotalDistanceCm).FacingYaw));
	TestTrue(TEXT("Return is a real backing approach after the station, not a snap home"), Route.TotalDistanceCm - Route.StationDistanceCm > 1400.0);
	for (double Distance = 0.0; Distance < Route.TotalDistanceCm - 2.0; Distance += 25.0)
	{
		const auto A = Route.At(Distance), B = Route.At(Distance + 1.0);
		const FVector2D Forward(FMath::Cos(FMath::DegreesToRadians(A.FacingYaw)), FMath::Sin(FMath::DegreesToRadians(A.FacingYaw)));
		const double Direction = Distance < Route.StationDistanceCm ? 1.0 : -1.0;
		if (!TestTrue(TEXT("Every step drives or backs along the chassis heading without sideways slide or pivot"),
			Direction * FVector2D::DotProduct((B.Center - A.Center).GetSafeNormal(), Forward) > 0.999)) return false;
		if (!TestTrue(TEXT("All route centres remain above the parked forklift row"),
			A.Center.X >= -5700.01 && A.Center.X <= -4322.17 && A.Center.Y >= 11116.8 && A.Center.Y <= 11439.01)) return false;
		const auto Return = Route.At(Route.TotalDistanceCm - Distance);
		if (!TestTrue(TEXT("Backing retraces the same position and chassis heading"),
			A.Center.Equals(Return.Center, 0.01) && FMath::IsNearlyEqual(A.FacingYaw, Return.FacingYaw, 0.01))) return false;
	}
	// A new job builds a new route from the parked assembly, not an old world origin.
	Route.Build(Home + FVector2D(180, -50));
	TestTrue(TEXT("Rebuilding the route preserves relative station placement for the actual root"),
		Route.At(Route.StationDistanceCm).Center.Equals(FVector2D(-4142.1825, 11066.8175), 0.01));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceTruckRouteSweepTest,
	"FREQUENCY.Harbor.Vehicles.ServiceDispatchClearance",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqServiceTruckRouteSweepTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	AActor* Obstacle = World->SpawnActor<AActor>();
	if (!Obstacle) return false;
	UBoxComponent* Box = NewObject<UBoxComponent>(Obstacle, TEXT("RouteObstacle"));
	Obstacle->SetRootComponent(Box);
	Box->SetMobility(EComponentMobility::Movable);
	Box->SetBoxExtent(FVector(10, 40, 100));
	Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	Box->SetCollisionResponseToAllChannels(ECR_Block);
	Box->RegisterComponent();
	Box->SetWorldLocation(FVector(500, 0, 220));
	// The obstacle lies between two clear endpoints; an endpoint-only test
	// would miss it. Exercise the very sweep used by the runtime controller.
	const FBox From(FVector(-50,-50,120), FVector(50,50,320));
	const FBox To(FVector(950,-50,120), FVector(1050,50,320));
	const TArray<TObjectPtr<UStaticMeshComponent>> NoIgnoredParts;
	FString Reason;
	TestFalse(TEXT("An obstacle between route poses blocks traversal"), FFreqServiceTruckRoute::SweepClear(World, From, To, NoIgnoredParts, Reason));
	TestTrue(TEXT("A blocked route names the actual blocking component"), Reason.Contains(TEXT("RouteObstacle")));
	Box->SetWorldLocation(FVector(500, 250, 220));
	TestTrue(TEXT("The same route becomes clear only after physical clearance"), FFreqServiceTruckRoute::SweepClear(World, From, To, NoIgnoredParts, Reason));
	TestTrue(TEXT("Clearance removes the previous blocking reason"), Reason.IsEmpty());
	return true;
}

// The dispatch truck's survey-standby job (a bay 2.9 m outside the crane's slewing sweep) was
// retired on September 21, 2026; that truck is fuel truck two and runs through FFreqServiceRun
// (FreqServiceRunTests.cpp). The route geometry, sweep and parked-layout checks below remain.

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceTruckParkedLayoutTest,
	"FREQUENCY.Harbor.Vehicles.ServiceDispatchParkedLayout",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqServiceTruckParkedLayoutTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	AActor* Owner = TestWorld.GetTestWorld()->SpawnActor<AActor>();
	if (!Owner) return false;
	USceneComponent* Root = NewObject<USceneComponent>(Owner, TEXT("ParkedLayoutTruck"));
	Owner->SetRootComponent(Root);
	Root->RegisterComponent();
	TArray<TObjectPtr<UStaticMeshComponent>> Parts;
	AFrequencyHarborSiteActor::FFreqTerminalSemiAssembly Truck;
	if (!AFrequencyHarborSiteActor::AssembleStagedVehicleParts(Owner, Root,
		AFrequencyHarborSiteActor::ServiceTruckV1StagingRoot, AFrequencyHarborSiteActor::ServiceTruckV1PartNames,
		AFrequencyHarborSiteActor::ServiceTruckV1PartCount, TEXT("ServiceTruckCabV1"), TEXT("ParkedLayoutTruck"), Parts, Truck)) return false;
	UStaticMesh* Forklift = LoadObject<UStaticMesh>(nullptr,
		TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-industrial-forklift-hero-v12-task07-r3-20260923224517/freq-industrial-forklift-hero-v12-task07-r3.freq-industrial-forklift-hero-v12-task07-r3"));
	if (!TestNotNull(TEXT("The actual parked V12 forklift asset loads"), Forklift)) return false;
	// Actual parked root positions and headings from native Vehicles.Report,
	// September 12. Read both vehicles' current staged geometry, not a proxy.
	const FVector Parked[] = {{-5653.5,9109.9,120},{-6854.1,9187.7,120},{-3600,10052.5,120},
		{-1500,9547.5,120},{1200,9402.5,120},{533,11184,120},{-167,11184,120},{183,11184,120}};
	const double Yaws[] = {12,-15,-90,90,-90,-90,-90,-90};
	TArray<FBox> ForkliftBoxes;
	for (int32 Index=0; Index<UE_ARRAY_COUNT(Parked); ++Index)
		ForkliftBoxes.Add(Forklift->GetBoundingBox().TransformBy(FTransform(FRotator(0,Yaws[Index],0), Parked[Index])));
	const FVector Front = Truck.CabBounds.GetCenter() - Truck.LocalBounds.GetCenter();
	const double FrontYaw = FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X));
	auto TruckBox = [&Truck, FrontYaw](const FVector2D& Center, double Facing)
	{
		const FTransform Rotation(FRotator(0,Facing-FrontYaw,0));
		const FBox Rotated = Truck.LocalBounds.TransformBy(Rotation);
		return Rotated.ShiftBy(FVector(Center.X-Rotated.GetCenter().X, Center.Y-Rotated.GetCenter().Y,
			120-Truck.WheelBounds.TransformBy(Rotation).Min.Z));
	};
	TestTrue(TEXT("The layout fixture catches the former support stop crossing forklift two"),
		AFrequencyHarborSiteActor::FootprintsOverlap(TruckBox({-3400,10099},-90), ForkliftBoxes[2], 50));
	FFreqServiceTruckRoute Route;
	Route.Build({-5700,11438.8});
	FBox Previous = TruckBox(Route.At(0).Center, Route.At(0).FacingYaw);
	for (double Distance=5.0; Distance<Route.TotalDistanceCm+5.0; Distance+=5.0)
	{
		const auto Pose = Route.At(FMath::Min(Distance, Route.TotalDistanceCm));
		const FBox Current = TruckBox(Pose.Center, Pose.FacingYaw);
		// Union covers the full truck corners between 5 cm route samples and
		// the guard adds 50 cm, including sub-step rotational corner travel.
		const FBox Swept = Previous + Current;
		for (int32 Index=0; Index<ForkliftBoxes.Num(); ++Index)
			if (!TestFalse(FString::Printf(TEXT("Full truck sweep is clear of parked forklift %d at route %.0f cm"), Index, Distance),
				AFrequencyHarborSiteActor::FootprintsOverlap(Swept, ForkliftBoxes[Index], 50))) return false;
		Previous = Current;
	}
	return true;
}
#endif
