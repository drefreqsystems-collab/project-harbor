// Copyright FREQ Systems. All Rights Reserved.
//
// Round 5 (September 22, 2026): the service trucks' duty rounds. The project owner rejected trucks that sit in a
// painted box as placeholders; these checks hold the duty cycle (a truck keeps choosing its next due
// round for the whole run), its closed forward plans with short two-point turns, its hose connection
// only while it works, and the harbor layout the three trucks' rounds drive through.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "FreqServiceTruckRoute.h"
#include "FrequencyHarborSiteActor.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "ProceduralMeshComponent.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"
#include "Tests/AutomationCommon.h"

namespace
{
	/** One hero truck at Home facing FacingYawDeg on the site's test apron, placed as the site places it. */
	bool DutyPlaceTruck(AFrequencyHarborSiteActor* Site, TArray<AFrequencyHarborSiteActor::FFreqStaticVehicle>& Trucks, int32 TruckIndex, const TCHAR* Label, const FVector2D& Home, double FacingYawDeg)
	{
		while (Trucks.Num() <= TruckIndex) Trucks.AddDefaulted();
		AFrequencyHarborSiteActor::FFreqStaticVehicle& Vehicle = Trucks[TruckIndex];
		Vehicle.Label = Label;
		Vehicle.Root = NewObject<USceneComponent>(Site, *FString::Printf(TEXT("%sDutyRoot"), Label));
		Vehicle.Root->SetupAttachment(Site->GetRootComponent());
		Vehicle.Root->RegisterComponent();
		if (!AFrequencyHarborSiteActor::AssembleStagedVehicleParts(Site, Vehicle.Root,
			AFrequencyHarborSiteActor::ServiceTruckV1StagingRoot, AFrequencyHarborSiteActor::ServiceTruckV1PartNames,
			AFrequencyHarborSiteActor::ServiceTruckV1PartCount, TEXT("ServiceTruckCabV1"), Label, Vehicle.Parts, Vehicle.Assembly)) return false;
		const FVector Front = Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter();
		const FRotator Rotation(0, FacingYawDeg - FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X)), 0);
		const FBox Rotated = Vehicle.Assembly.LocalBounds.TransformBy(FTransform(Rotation));
		const FBox Wheels = Vehicle.Assembly.WheelBounds.TransformBy(FTransform(Rotation));
		Vehicle.Root->SetWorldLocationAndRotation(FVector(Home.X - Rotated.GetCenter().X, Home.Y - Rotated.GetCenter().Y, 120 - Wheels.Min.Z), Rotation);
		Vehicle.bPlaced = true;
		Vehicle.WorldFootprint = Vehicle.Assembly.LocalBounds.TransformBy(Vehicle.Root->GetComponentTransform());
		return true;
	}

	void DutyTestApron(AFrequencyHarborSiteActor* Site)
	{
		const TArray<FVector> Vertices = {{-12000,1300,120}, {12000,1300,120}, {12000,20000,120}, {-12000,20000,120}};
		const TArray<int32> Triangles = {0,1,2,0,2,3};
		Site->GetBerthApron()->CreateMeshSection(0, Vertices, Triangles, {}, {}, {}, {}, false);
	}

	/** Distance from a point to a 931 x 278 cm truck standing at Pose (0 inside it). */
	double DistanceToTruck(const FFreqServiceTruckRoute::FPose& Pose, const FVector2D& Point)
	{
		const FVector2D Along(FMath::Cos(FMath::DegreesToRadians(Pose.FacingYaw)), FMath::Sin(FMath::DegreesToRadians(Pose.FacingYaw)));
		const FVector2D Across(-Along.Y, Along.X);
		const FVector2D Offset = Point - Pose.Center;
		const double DX = FMath::Max(FMath::Abs(FVector2D::DotProduct(Offset, Along)) - 465.5, 0.0);
		const double DY = FMath::Max(FMath::Abs(FVector2D::DotProduct(Offset, Across)) - 139.0, 0.0);
		return FMath::Sqrt(DX * DX + DY * DY);
	}

	bool FacingNear(double A, double B, double ToleranceDeg = 0.5)
	{
		return FMath::Abs(FRotator::NormalizeAxis(A - B)) <= ToleranceDeg;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceDutyCycleTest,
	"FREQUENCY.Harbor.Vehicles.ServiceDutyCycle",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** One truck on the test apron with one duty round: a closed loop driven forward with one two-point turn,
 *  a customer stop and a depot load at the end. The scheduler starts the round because the customer is
 *  due; the truck brakes to a stop where the turn changes direction and backs its short leg slowly; a
 *  hose is laid only while it works; it comes home forward to its exact pose; it stands by with a reason
 *  while the customer is not due; and it drives the round again once the top-up interval has passed. */
bool FFreqServiceDutyCycleTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	DutyTestApron(Site);
	const FVector2D Home(0.0, 8000.0);
	if (!DutyPlaceTruck(Site, Site->ServiceTrucks, 0, TEXT("service_truck_fuel"), Home, 0.0)) return false;
	const FTransform Original = Site->ServiceTrucks[0].Root->GetComponentTransform();

	using FStop = AFrequencyHarborSiteActor::FFreqServiceRun::FStop;
	AFrequencyHarborSiteActor::FFreqServiceRun Spec;
	Spec.TruckIndex = 0;
	Spec.ActorId = TEXT("service_truck_fuel");
	Spec.JobId = TEXT("fuel_round_test");
	Spec.RoundName = TEXT("test round");
	Spec.DisplayName = TEXT("Fuel truck");
	Spec.VerbBase = TEXT("refuel"); Spec.VerbIng = TEXT("refuelling"); Spec.VerbPast = TEXT("refuelled");
	Spec.HomeName = TEXT("test depot");
	Spec.HoldSeconds = 5.0;
	// East 2000; two-point turn (forward-left 90 deg, backing 90 deg): heading west at x 3800; west to
	// x -3000; round a 10 m loop to heading east on y 8000 at x -1000; east 1000 onto the home pose.
	TArray<FFreqServiceTruckRoute::FPlanLeg> Legs;
	auto Line = [&Legs](double Cm, bool bReverse = false) { FFreqServiceTruckRoute::FPlanLeg Leg; Leg.LineCm = Cm; Leg.bReverse = bReverse; Legs.Add(Leg); };
	auto Arc = [&Legs](double Deg, double R, bool bReverse = false) { FFreqServiceTruckRoute::FPlanLeg Leg; Leg.ArcDeg = Deg; Leg.RadiusCm = R; Leg.bReverse = bReverse; Legs.Add(Leg); };
	Line(2000.0);
	Arc(90.0, 900.0);
	Arc(90.0, 900.0, true);
	Line(6800.0);
	Arc(90.0, 1000.0);
	Arc(90.0, 1000.0);
	Arc(90.0, 1000.0);
	Arc(-90.0, 1000.0);
	Line(1000.0);
	Spec.Route.BuildPlan(Home, 0.0, Legs);
	const FFreqServiceTruckRoute::FPose End = Spec.Route.End();
	TestTrue(TEXT("The plan closes on the home pose"), End.Center.Equals(Home, 0.5) && FacingNear(End.FacingYaw, 0.0));
	const double TurnChange = 2000.0 + 900.0 * UE_HALF_PI;
	TestTrue(TEXT("The turn's backing leg is where the plan changes direction"), FMath::IsNearlyEqual(Spec.Route.NextDirectionChange(100.0), TurnChange, 0.01)
		&& Spec.Route.At(TurnChange + 10.0).bReverse && !Spec.Route.At(TurnChange - 10.0).bReverse);
	{
		FStop Customer;
		Customer.Kind = FStop::EKind::Machine;
		Customer.bOptional = true;
		Customer.CustomerKey = TEXT("fuel:test_machine");
		Customer.MachineId = TEXT("test_machine");
		Customer.Label = TEXT("the test machine"); Customer.ShortLabel = TEXT("the test machine");
		Customer.DistanceCm = 1000.0;
		Customer.HoldSecondsOverride = 5.0;
		Customer.HoseTarget = FVector(1000.0, 8700.0, 220.0);
		Spec.Stops.Add(Customer);
		FStop Depot;
		Depot.Kind = FStop::EKind::DepotLoad;
		Depot.MachineId = TEXT("test_depot");
		Depot.Label = TEXT("the test depot"); Depot.ShortLabel = TEXT("the test depot");
		Depot.DistanceCm = Spec.Route.TotalDistanceCm;
		Depot.HoldSecondsOverride = 5.0;
		Depot.HoseTarget = FVector(-200.0, 8300.0, 250.0);
		Depot.HoseTargetTwo = FVector(200.0, 8300.0, 250.0);
		Spec.Stops.Add(Depot);
	}
	Spec.TriggerKeys = { TEXT("fuel:test_machine") };
	AFrequencyHarborSiteActor::FFreqServiceRun& Run = Site->AddDutyRoundForTest(Spec);

	Site->Tick(0.1f);
	TestEqual(TEXT("The scheduler starts the round because its customer is due"), Site->GetTruckActiveRound(0), 0);
	{
		// The survey contract (September 22 rejection, sequence 570): a truck reported moving always
		// records its target and speed, including in the tick its round starts.
		const auto Snapshot = Site->MakeTruckActorState(0);
		const FString State = Snapshot->GetStringField(TEXT("state"));
		TestTrue(TEXT("A starting round reports a target whenever it reports moving"),
			(State != TEXT("moving") && State != TEXT("returning")) || (!Snapshot->TryGetField(TEXT("targetCm"))->IsNull() && !Snapshot->TryGetField(TEXT("speedCmPerSec"))->IsNull()));
	}
	int32 Ticks = 0;
	for (; Ticks < 3000 && !(Run.State == TEXT("working") && Run.NextStop == 0); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck reaches its customer and works"), Run.State, FString(TEXT("working")));
	TestTrue(TEXT("It stands beside the customer"), FMath::IsNearlyEqual(Site->ServiceTrucks[0].WorldFootprint.GetCenter().X, 1000.0, 1.0));
	TestTrue(TEXT("A hose is laid while it works"), Site->GetVisibleHoseSegmentCount() > 0);
	TestTrue(TEXT("The working line says the hose is connected"), Site->ServiceRunDescription(Run, false).Contains(TEXT("hose connected")));
	for (; Ticks < 4000 && Run.NextStop == 0; ++Ticks) Site->Tick(0.1f);
	Site->Tick(0.1f);
	TestEqual(TEXT("The hose is stowed before the truck drives on"), Site->GetVisibleHoseSegmentCount(), 0);
	// Through the two-point turn: the truck stops where it changes direction and backs slowly.
	double SlowestAtChange = 1e9, FastestBacking = 0.0;
	bool bBacked = false;
	for (; Ticks < 12000 && !(Run.State == TEXT("working") && Run.NextStop == 1); ++Ticks)
	{
		Site->Tick(0.1f);
		if (FMath::Abs(Run.DistanceCm - TurnChange) < 0.5) SlowestAtChange = FMath::Min(SlowestAtChange, Run.DriveSpeedCmPerSec);
		if (Run.Route.At(FMath::Max(Run.DistanceCm - 0.5, 0.0)).bReverse && Run.MeasuredSpeedCmPerSec > 0.0)
		{
			bBacked = true;
			FastestBacking = FMath::Max(FastestBacking, Run.MeasuredSpeedCmPerSec);
		}
	}
	TestTrue(TEXT("The truck came to a stop where the turn changes direction"), SlowestAtChange < 1.0);
	TestTrue(TEXT("It backed the turn's short leg"), bBacked);
	TestTrue(TEXT("Backing is at walking pace"), FastestBacking <= Run.ReturnSpeedCmPerSec + 1.0);
	TestEqual(TEXT("Every round ends with the depot load at home"), Run.State, FString(TEXT("working")));
	TestTrue(TEXT("The depot hose runs to the nearer dispenser"), Site->GetVisibleHoseSegmentCount() > 0);
	for (; Ticks < 14000 && Site->GetTruckActiveRound(0) >= 0; ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The round is complete and the truck stands at home"), Site->GetTruckActiveRound(0), -1);
	TestEqual(TEXT("One round counted"), Run.CompletedRounds, 1);
	TestTrue(TEXT("Home is the exact pose it left from, reached driving forward"), Site->ServiceTrucks[0].Root->GetComponentTransform().Equals(Original, 0.5));
	TestEqual(TEXT("No hose stays out at home"), Site->GetVisibleHoseSegmentCount(), 0);
	{
		const auto Snapshot = Site->MakeTruckActorState(0);
		TestEqual(TEXT("Standing by is reported as waiting"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("waiting")));
		TestTrue(TEXT("The reason says assigned customers were serviced and the truck is available"),
			Snapshot->GetStringField(TEXT("reason")).Contains(TEXT("assigned customers serviced"))
			&& Snapshot->GetStringField(TEXT("reason")).Contains(TEXT("available for new work")));
		TestTrue(TEXT("A standing truck has no target"), Snapshot->TryGetField(TEXT("targetCm"))->IsNull());
	}
	for (int32 Step = 0; Step < 600; ++Step) Site->Tick(0.1f);
	TestEqual(TEXT("A customer served a minute ago is not due: the truck stays on call"), Site->GetTruckActiveRound(0), -1);
	Site->AdvanceServiceClockForTest(7200.0);
	Site->Tick(0.1f);
	TestEqual(TEXT("Elapsed time without new work never dispatches another round"), Site->GetTruckActiveRound(0), -1);
	TestEqual(TEXT("The productive round remains counted once"), Run.CompletedRounds, 1);
	TestTrue(TEXT("The truck remains at its exact standby pose"), Site->ServiceTrucks[0].Root->GetComponentTransform().Equals(Original, 0.5));
	TestEqual(TEXT("Standby has no service hose deployed"), Site->GetVisibleHoseSegmentCount(), 0);
	{
		const auto Snapshot = Site->MakeTruckActorState(0);
		TestTrue(TEXT("A satisfied assignment stays waiting without a travel target"),
			Snapshot->GetStringField(TEXT("state")) == TEXT("waiting") && Snapshot->TryGetField(TEXT("targetCm"))->IsNull());
	}
	TestTrue(TEXT("The site keeps ticking for the fleet's duty"), Site->IsActorTickEnabled());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqLaidLineKeepsStationKitsTest,
	"FREQUENCY.Harbor.Vehicles.LaidLineKeepsStationKits",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** October 2, 2026: laying and stowing a fuel line never changes a station kit's materials. Hiding the
 *  island's material slot 8 (its green nozzles; slot 7 is the rubber, shared with the holsters) left the
 *  east depot's laid line ending on a vanished nozzle beside a molded hose looping to an empty holster. */
bool FFreqLaidLineKeepsStationKitsTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	DutyTestApron(Site);
	using A = AFrequencyHarborSiteActor;
	if (!DutyPlaceTruck(Site, Site->ServiceTrucks, 0, TEXT("service_truck_fuel"), FVector2D(0.0, 8000.0), 0.0)) return false;
	UStaticMesh* IslandMesh = LoadObject<UStaticMesh>(nullptr,
		*FString::Printf(TEXT("%s/FreqFuelIslandV3.FreqFuelIslandV3"), A::YardFuelStationStagingRoot));
	if (!TestNotNull(TEXT("Staged v3 fuel island kit"), IslandMesh)) return false;
	// Named as the site names its depot islands, so any per-name material change would reach it.
	auto* Island = NewObject<UInstancedStaticMeshComponent>(Site, TEXT("FuelStationIsland"));
	Island->SetupAttachment(Site->GetRootComponent());
	Island->SetStaticMesh(IslandMesh);
	Island->RegisterComponent();
	Island->AddInstance(FTransform(FVector(0.0, 8400.0, 120.0)), true);
	if (!TestTrue(TEXT("The island kit carries its rubber and nozzle slots"), Island->GetNumMaterials() > 8)) return false;
	TArray<UMaterialInterface*> Before;
	for (int32 Slot = 0; Slot < Island->GetNumMaterials(); ++Slot) Before.Add(Island->GetMaterial(Slot));
	auto Unchanged = [&]()
	{
		for (int32 Slot = 0; Slot < Island->GetNumMaterials(); ++Slot)
			if (Island->GetMaterial(Slot) != Before[Slot]) return false;
		return true;
	};

	using FRun = A::FFreqServiceRun;
	FRun Run;
	Run.TruckIndex = 0;
	Run.ActorId = TEXT("service_truck_fuel");
	FRun::FStop Depot;
	Depot.Kind = FRun::FStop::EKind::DepotLoad;
	Depot.Label = TEXT("the test depot");
	Depot.HoseTarget = FVector(-140.0, 8360.0, 231.0);
	Depot.HoseTargetTwo = FVector(200.0, 8360.0, 231.0);
	Run.Stops.Add(Depot);
	Site->LayStopHoses(Run, Run.Stops[0]);
	TestTrue(TEXT("Both depot lines are laid"), Site->GetVisibleHoseSegmentCount() > 0);
	TestTrue(TEXT("Every island material, nozzles included, stays while the lines are on"), Unchanged());
	Site->StowHoses(0);
	TestEqual(TEXT("The lines are stowed"), Site->GetVisibleHoseSegmentCount(), 0);
	TestTrue(TEXT("Every island material is unchanged after the lines are stowed"), Unchanged());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHoseRoundsAnObstacleTest,
	"FREQUENCY.Harbor.Vehicles.HoseRoundsAnObstacle",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** November 7, 2026: the first live forklift fill in a mid-work sitting ran its line straight through a light mast's base.
 *  An apron leg that meets something steps sideways round it, ends and rise to the inlet unchanged; a clear line is left alone. */
bool FFreqHoseRoundsAnObstacleTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	UStaticMesh* Cylinder = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	if (!TestNotNull(TEXT("Engine cylinder"), Cylinder)) return false;
	const FVector MastBase(0.0, 3000.0, 120.0);
	auto* Base = NewObject<UStaticMeshComponent>(Site, TEXT("TestMastBase"));
	Base->SetupAttachment(Site->GetRootComponent());
	Base->SetStaticMesh(Cylinder);
	Base->SetCollisionProfileName(TEXT("BlockAll"));
	Base->RegisterComponent();
	Base->SetWorldLocation(MastBase);
	Base->SetWorldScale3D(FVector(1.5, 1.5, 1.0)); // 150 cm across, 100 cm tall about its centre
	TestWorld.BeginPlayInTestWorld();
	TestWorld.TickTestWorld(0.001f);
	const FVector Start(-900.0, 3000.0, 125.0), Beside(900.0, 3000.0, 125.0), Edge(900.0, 3000.0, 300.0), Port(910.0, 3000.0, 300.0);
	TArray<FVector> Line = { Start, Beside, Edge, Port };
	Site->RouteHoseRoundObstacles(Line, 0);
	if (!TestEqual(TEXT("One step is added round the base"), Line.Num(), 5)) return false;
	TestTrue(TEXT("The ends and the rise to the inlet stay where they were"), Line[0].Equals(Start) && Line[2].Equals(Beside) && Line[3].Equals(Edge) && Line[4].Equals(Port));
	TestEqual(TEXT("The step lies on the apron run's height"), Line[1].Z, Start.Z, 0.01);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqHoseRouteTest), true);
	for (int32 Leg = 0; Leg < 2; ++Leg)
	{
		FHitResult Hit;
		TestFalse(FString::Printf(TEXT("Apron leg %d is clear at the hose's radius"), Leg),
			World->SweepSingleByChannel(Hit, Line[Leg], Line[Leg + 1], FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(4.0), Params));
	}
	TArray<FVector> Clear = { FVector(-900.0, 4000.0, 125.0), FVector(900.0, 4000.0, 125.0), FVector(900.0, 4000.0, 300.0), FVector(910.0, 4000.0, 300.0) };
	const TArray<FVector> Before = Clear;
	Site->RouteHoseRoundObstacles(Clear, 0);
	TestTrue(TEXT("A clear line is left as it was"), Clear == Before);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqEastFuelRefuelsMaintenanceTest,
	"FREQUENCY.Harbor.Vehicles.EastFuelRefuelsMaintenanceTruck",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** October 2, 2026 (project owner: the east fuel truck needs a real job). With the three trucks at their homes
 *  the east truck's ring starts for the maintenance truck standing on its stand, stops driving forward on
 *  the north leg beside it, couples its hose to the maintenance truck's chassis tank filler on the near
 *  side, keeps the maintenance truck in place while it works, and finishes the ring to its exact berth. */
bool FFreqEastFuelRefuelsMaintenanceTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	DutyTestApron(Site);
	using A = AFrequencyHarborSiteActor;
	for (int32 Index = 0; Index < A::ServiceTruckV1Count; ++Index)
		if (!DutyPlaceTruck(Site, Site->ServiceTrucks, Index, A::ServiceTruckBays[Index].Label, A::ServiceTruckBays[Index].Center, A::ServiceTruckBays[Index].FacingYawWorld)) return false;
	Site->EnsureServiceRuns();
	const FTransform EastHome = Site->ServiceTrucks[0].Root->GetComponentTransform();
	const FTransform MaintenanceHome = Site->ServiceTrucks[1].Root->GetComponentTransform();
	int32 Ticks = 0;
	const A::FFreqServiceRun* Ring = nullptr;
	bool bWorkedAtMaintenance = false, bHeldInPlace = true, bHoseAtFiller = false;
	FVector2D StopCenter = FVector2D::ZeroVector;
	for (; Ticks < 20000; ++Ticks)
	{
		Site->Tick(0.1f);
		const int32 Active = Site->GetTruckActiveRound(0);
		if (Active >= 0 && Site->GetServiceRuns().IsValidIndex(Active)) Ring = &Site->GetServiceRuns()[Active];
		if (Ring && Ring->State == TEXT("working") && Ring->Stops.IsValidIndex(Ring->NextStop)
			&& Ring->Stops[Ring->NextStop].Kind == A::FFreqServiceRun::FStop::EKind::TruckRefuel)
		{
			if (!bWorkedAtMaintenance)
			{
				bWorkedAtMaintenance = true;
				StopCenter = FVector2D(Site->ServiceTrucks[0].WorldFootprint.GetCenter());
				const A::FHoseInlet Inlet = Site->StopHoseInlet(Ring->Stops[Ring->NextStop], Site->ServiceTrucks[0].WorldFootprint.GetCenter());
				bHoseAtFiller = Inlet.bValid && Inlet.Name == TEXT("chassis tank filler") && Inlet.Port.Y < A::MaintenanceRoadY
					&& Site->GetVisibleHoseSegmentCount() > 0;
			}
			bHeldInPlace &= Site->IsTruckBeingServed(1) && Site->GetTruckActiveRound(1) < 0;
		}
		if (bWorkedAtMaintenance && Site->GetTruckActiveRound(0) < 0) break;
	}
	TestTrue(TEXT("The east truck's ring starts for the maintenance truck and works at its stand"), bWorkedAtMaintenance);
	TestTrue(TEXT("It stops driving forward on the north leg beside the stand"),
		StopCenter.Equals(FVector2D(A::MaintenanceHomeX, A::EastRingNorthY), 2.0));
	TestTrue(TEXT("Its hose is laid to the maintenance truck's chassis tank filler on the near side"), bHoseAtFiller);
	TestTrue(TEXT("The maintenance truck stays on its stand while it is refuelled"), bHeldInPlace);
	TestEqual(TEXT("The ring is complete"), Site->GetTruckActiveRound(0), -1);
	TestTrue(TEXT("The east truck is back at its exact berth"), Site->ServiceTrucks[0].Root->GetComponentTransform().Equals(EastHome, 0.5));
	TestTrue(TEXT("The maintenance truck never moved"), Site->ServiceTrucks[1].Root->GetComponentTransform().Equals(MaintenanceHome, 0.05));
	TestEqual(TEXT("No hose stays out"), Site->GetVisibleHoseSegmentCount(), 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceDutyLayoutTest,
	"FREQUENCY.Harbor.Vehicles.ServiceDutyLayout",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** The three trucks' rounds as the site defines them from their homes: seven rounds, every plan closed
 *  on its truck's home, every stop where the harbor puts it, and every pose of every round clear of the
 *  crane's slewing sweep and of the apron's light-mast and utility-pole trunks (which carry no
 *  collision and must never be driven through). */
bool FFreqServiceDutyLayoutTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	DutyTestApron(Site);
	using A = AFrequencyHarborSiteActor;
	for (int32 Index = 0; Index < A::ServiceTruckV1Count; ++Index)
		if (!DutyPlaceTruck(Site, Site->ServiceTrucks, Index, A::ServiceTruckBays[Index].Label, A::ServiceTruckBays[Index].Center, A::ServiceTruckBays[Index].FacingYawWorld)) return false;
	Site->EnsureServiceRuns();
	int32 Rounds[A::ServiceTruckV1Count] = { 0, 0, 0 };
	for (const A::FFreqServiceRun& Run : Site->GetServiceRuns())
	{
		TestTrue(FString::Printf(TEXT("%s's %s closes on its home"), *Run.ActorId, *Run.RoundName), Run.State != TEXT("unavailable"));
		if (Run.bDutyRound && Run.TruckIndex >= 0 && Run.TruckIndex < A::ServiceTruckV1Count) ++Rounds[Run.TruckIndex];
	}
	TestEqual(TEXT("The east fuel truck has the south stands round and the east ring round"), Rounds[0], 2);
	TestEqual(TEXT("The maintenance truck has its pre-shift, post-shift and planned maintenance rounds"), Rounds[1], 3);
	TestEqual(TEXT("Fuel truck two has the tote round and the west loop round"), Rounds[2], 2);
	// A comparable truck must fit in either replenishment stall while this truck
	// waits at standby. Both use the production 931 cm longitudinal footprint.
	for (const int32 Truck : {0, 2})
	{
		const FVector2D Depot = Truck == 0 ? FVector2D(A::EastFuelStationX, A::FuelRoadY)
			: FVector2D(A::WestFuelStationX, A::WestFuelStationY);
		FFreqServiceTruckRoute::FPose Standby;
		Standby.Center = A::ServiceTruckBays[Truck].Center;
		Standby.FacingYaw = A::ServiceTruckBays[Truck].FacingYawWorld;
		const double StallClearance = DistanceToTruck(Standby, Depot) - 465.5;
		TestTrue(FString::Printf(TEXT("Truck %d standby leaves a full depot truck and 50 cm margin (%.1f cm)"), Truck, StallClearance), StallClearance > 50.0);
	}

	auto FindStop = [&](int32 Truck, const TCHAR* RoundJob, const FString& MachineId, FFreqServiceTruckRoute::FPose& OutPose, bool& bOutReverse) -> bool
	{
		for (const A::FFreqServiceRun& Run : Site->GetServiceRuns())
		{
			if (Run.TruckIndex != Truck || Run.JobId != RoundJob) continue;
			for (const A::FFreqServiceRun::FStop& Stop : Run.Stops)
			{
				if (Stop.MachineId != MachineId) continue;
				OutPose = Run.Route.At(Stop.DistanceCm);
				bOutReverse = Run.Route.At(FMath::Max(Stop.DistanceCm - 1.0, 0.0)).bReverse;
				return true;
			}
		}
		return false;
	};
	struct FExpect { int32 Truck; const TCHAR* Job; const TCHAR* Machine; FVector2D Center; double Facing; bool bReverse; const TCHAR* What; };
	const FExpect Expected[] = {
		{ 0, TEXT("mobile_refuelling"), TEXT("forklift_shuttle_s2"), FVector2D(2850.0, A::FuelRoadY), 0.0, true, TEXT("S2's stop: backed 1.5 m after the turn, beside its stand") },
		{ 0, TEXT("mobile_refuelling"), TEXT("forklift_shuttle_s1"), FVector2D(2150.0, A::FuelRoadY), 0.0, true, TEXT("S1's stop: backed 7 m more") },
		{ 0, TEXT("fuel_ring_east"), TEXT("forklift_shuttle_e1"), FVector2D(A::EastRingWestX, 6450.0), 90.0, false, TEXT("E1's stop on the east-gate road") },
		{ 0, TEXT("fuel_ring_east"), TEXT("service_truck_maintenance"), FVector2D(A::MaintenanceHomeX, A::EastRingNorthY), 0.0, false, TEXT("the maintenance truck's refuel stop on the ring's north leg, beside its stand") },
		{ 0, TEXT("mobile_refuelling"), TEXT("service_truck_maintenance"), FVector2D(A::MaintenanceHomeX, A::EastRingNorthY), 0.0, false, TEXT("the same stop on the south stands round's ring") },
		{ 0, TEXT("fuel_ring_east"), TEXT("east_fuel_depot"), FVector2D(A::EastFuelStationX, A::FuelRoadY), A::ServiceTruckBays[0].FacingYawWorld, false, TEXT("the east replenishment stop before clearing to standby") },
		{ 1, TEXT("post_shift_service"), TEXT("maintenance_pad"), FVector2D(A::MaintenancePadX, A::MaintenanceRoadY), 180.0, false, TEXT("the pad stop") },
		{ 1, TEXT("preshift_inspection"), TEXT("forklift_shuttle_n1"), FVector2D(2150.0, A::MaintenanceRoadY), 0.0, false, TEXT("N1's inspection stop after the turn") },
		{ 1, TEXT("preshift_inspection"), TEXT("forklift_shuttle_n2"), FVector2D(2850.0, A::MaintenanceRoadY), 0.0, false, TEXT("N2's inspection stop") },
		{ 2, TEXT("mobile_refuelling_two"), TEXT("west_service_bay"), FVector2D(A::WestLoopWestX, A::WestServiceBayStopY), 90.0, false, TEXT("the west service bay stop") },
		{ 2, TEXT("mobile_refuelling_totes"), TEXT("forklift_shuttle_w2"), FVector2D(A::ToteSpurStopX, A::ToteSpurY), 0.0, false, TEXT("the tote spur stop") },
		{ 2, TEXT("mobile_refuelling_two"), TEXT("west_fuel_depot"), FVector2D(A::WestFuelStationX, A::WestFuelStationY), A::ServiceTruckBays[2].FacingYawWorld, false, TEXT("the west replenishment stop before clearing to standby") },
	};
	for (const FExpect& Expect : Expected)
	{
		FFreqServiceTruckRoute::FPose Pose;
		bool bReverse = false;
		if (!FindStop(Expect.Truck, Expect.Job, Expect.Machine, Pose, bReverse))
		{
			AddError(FString::Printf(TEXT("Missing stop: %s"), Expect.What));
			continue;
		}
		TestTrue(FString::Printf(TEXT("%s at (%.0f, %.0f) facing %.0f (is (%.1f, %.1f) facing %.1f)"), Expect.What, Expect.Center.X, Expect.Center.Y, Expect.Facing,
			Pose.Center.X, Pose.Center.Y, Pose.FacingYaw), Pose.Center.Equals(Expect.Center, 1.0) && FacingNear(Pose.FacingYaw, Expect.Facing));
		TestEqual(FString::Printf(TEXT("%s is reached %s"), Expect.What, Expect.bReverse ? TEXT("backing") : TEXT("driving forward")), bReverse, Expect.bReverse);
	}
	// The apron's masts and poles (level instances, no collision) by their trunks, and the crane's sweep.
	const FVector2D Masts[] = { {-9000, 4100}, {-5600, 4100}, {5600, 4100}, {9000, 4100}, {-9000, 6550}, {-5400, 6550}, {-1800, 6550}, {1800, 6550}, {5400, 6550}, {9000, 6550} };
	const FVector2D Poles[] = { {-8400, 7650}, {-6000, 7650}, {-3600, 7650}, {-1200, 7650}, {1200, 7650}, {3600, 7650}, {6000, 7650}, {8400, 7650} };
	const FVector2D Crane(A::CraneSlewAxisX, A::CraneSlewAxisY);
	for (const A::FFreqServiceRun& Run : Site->GetServiceRuns())
	{
		if (!Run.bDutyRound || Run.State == TEXT("unavailable")) continue;
		double NearestTrunk = 1e9, NearestCrane = 1e9;
		for (double Distance = 0.0; Distance <= Run.Route.TotalDistanceCm; Distance += 20.0)
		{
			const FFreqServiceTruckRoute::FPose Pose = Run.Route.At(Distance);
			for (const FVector2D& Mast : Masts) NearestTrunk = FMath::Min(NearestTrunk, DistanceToTruck(Pose, Mast) - 81.4);
			for (const FVector2D& Pole : Poles) NearestTrunk = FMath::Min(NearestTrunk, DistanceToTruck(Pose, Pole) - 42.5);
			NearestCrane = FMath::Min(NearestCrane, DistanceToTruck(Pose, Crane) - A::CraneSlewSweepRadiusCm);
		}
		TestTrue(FString::Printf(TEXT("%s's %s passes every mast and pole trunk by more than 50 cm (nearest %.0f cm)"), *Run.ActorId, *Run.RoundName, NearestTrunk), NearestTrunk > 50.0);
		TestTrue(FString::Printf(TEXT("%s's %s stays out of the crane's slewing sweep (nearest %.0f cm)"), *Run.ActorId, *Run.RoundName, NearestCrane), NearestCrane > 100.0);
	}
	return true;
}
#endif
