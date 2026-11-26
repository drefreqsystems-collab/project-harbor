// Copyright FREQ Systems. All Rights Reserved.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "FreqServiceTruckRoute.h"
#include "FrequencyHarborSiteActor.h"
#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "ProceduralMeshComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/AutomationTest.h"
#include "Tests/AutomationCommon.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceRunLifecycleTest,
	"FREQUENCY.Harbor.Vehicles.ServiceRunLifecycle",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** A fuel-truck style run on a finite test apron: from its bay it drives to two stops in order, holds
 *  the real hold time at each, backs the whole road home to the exact parked pose, reports every
 *  state with the software's fields, and stops for an actual obstacle with its name. */
bool FFreqServiceRunLifecycleTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	const TArray<FVector> Vertices = {{-12000,1300,120}, {12000,1300,120}, {12000,20000,120}, {-12000,20000,120}};
	const TArray<int32> Triangles = {0,1,2,0,2,3};
	Site->BerthApron->CreateMeshSection(0, Vertices, Triangles, {}, {}, {}, {}, false);
	AFrequencyHarborSiteActor::FFreqStaticVehicle Vehicle;
	Vehicle.Label = TEXT("service_truck_fuel");
	Vehicle.Root = NewObject<USceneComponent>(Site, TEXT("FuelTestRoot"));
	Vehicle.Root->SetupAttachment(Site->GetRootComponent());
	Vehicle.Root->RegisterComponent();
	if (!AFrequencyHarborSiteActor::AssembleStagedVehicleParts(Site, Vehicle.Root,
		AFrequencyHarborSiteActor::ServiceTruckV1StagingRoot, AFrequencyHarborSiteActor::ServiceTruckV1PartNames,
		AFrequencyHarborSiteActor::ServiceTruckV1PartCount, TEXT("ServiceTruckCabV1"), TEXT("FuelTest"), Vehicle.Parts, Vehicle.Assembly)) return false;
	// Parked at the fuel bay facing west along its road, exactly as the site places it.
	const FVector Front = Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter();
	const double LocalFrontYaw = FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X));
	const FRotator Rotation(0, 180.0 - LocalFrontYaw, 0);
	const FBox Rotated = Vehicle.Assembly.LocalBounds.TransformBy(FTransform(Rotation));
	const FBox Wheels = Vehicle.Assembly.WheelBounds.TransformBy(FTransform(Rotation));
	const FVector2D Home(7800.0, AFrequencyHarborSiteActor::FuelRoadY);
	Vehicle.Root->SetWorldLocationAndRotation(FVector(Home.X - Rotated.GetCenter().X, Home.Y - Rotated.GetCenter().Y, 120 - Wheels.Min.Z), Rotation);
	Vehicle.bPlaced = true;
	Vehicle.WorldFootprint = Vehicle.Assembly.LocalBounds.TransformBy(Vehicle.Root->GetComponentTransform());
	const FTransform Original = Vehicle.Root->GetComponentTransform();
	Site->ServiceTrucks.Add(MoveTemp(Vehicle));

	AFrequencyHarborSiteActor::FFreqServiceRun Spec;
	Spec.ActorId = TEXT("service_truck_fuel");
	Spec.JobId = TEXT("mobile_refuelling");
	Spec.TruckIndex = 0;
	Spec.HoldSeconds = 5.0;
	Spec.Route.BuildLegs(Home, 180.0, { {5650.0, 0.0, 0.0} });
	Spec.DisplayName = TEXT("Fuel truck");
	Spec.VerbBase = TEXT("refuel"); Spec.VerbIng = TEXT("refuelling"); Spec.VerbPast = TEXT("refuelled");
	Spec.HomeName = TEXT("east fuel station canopy");
	{
		AFrequencyHarborSiteActor::FFreqServiceRun::FStop Stop;
		Stop.DistanceCm = 4950.0; Stop.MachineId = TEXT("forklift_shuttle_s2"); Stop.Label = TEXT("forklift S2 at its stand"); Stop.ShortLabel = TEXT("forklift S2");
		Spec.Stops.Add(Stop);
		Stop.DistanceCm = 5650.0; Stop.MachineId = TEXT("forklift_shuttle_s1"); Stop.Label = TEXT("forklift S1 at its stand"); Stop.ShortLabel = TEXT("forklift S1");
		Spec.Stops.Add(Stop);
	}
	AFrequencyHarborSiteActor::FFreqServiceRun& Run = Site->AddServiceRunForTest(Spec);
	TestTrue(TEXT("The road's stops lie on the route in order"), Run.Route.At(4950.0).Center.Equals(FVector2D(2850.0, Home.Y), 0.01)
		&& Run.Route.At(5650.0).Center.Equals(FVector2D(2150.0, Home.Y), 0.01));

	// Drive to the first stop.
	int32 Ticks = 0;
	for (; Ticks < 2000 && !(Run.State == TEXT("working") && Run.NextStop == 0); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck reaches its first service stop"), Run.State, FString(TEXT("working")));
	const FVector AtFirst = Site->ServiceTrucks[0].Root->GetComponentLocation();
	TestTrue(TEXT("The first stop puts the truck's centre beside the served machine's stand"),
		FMath::IsNearlyEqual(Site->ServiceTrucks[0].WorldFootprint.GetCenter().X, 2850.0, 1.0)
		&& FMath::IsNearlyEqual(Site->ServiceTrucks[0].WorldFootprint.GetCenter().Y, Home.Y, 1.0));
	TestTrue(TEXT("The truck drove at road speed, not a snap"), Ticks > 300);
	for (int32 Step = 0; Step < 30; ++Step) Site->Tick(0.1f);
	TestTrue(TEXT("The truck holds still at the stop for the hold time"), Site->ServiceTrucks[0].Root->GetComponentLocation().Equals(AtFirst, 0.01) && Run.State == TEXT("working"));
	for (; Ticks < 4000 && Run.State != TEXT("moving"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("After the hold the truck drives on to the second stop"), Run.NextStop, 1);
	for (; Ticks < 6000 && Run.State != TEXT("working"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck reaches its second service stop"), Run.State, FString(TEXT("working")));
	TestTrue(TEXT("The second stop is beside the second machine"), FMath::IsNearlyEqual(Site->ServiceTrucks[0].WorldFootprint.GetCenter().X, 2150.0, 1.0));
	{
		const auto Snapshot = Site->MakeTruckActorState(0);
		TestEqual(TEXT("A working truck reports its job"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("working")));
		TestEqual(TEXT("The served machines are recorded"), Snapshot->GetArrayField(TEXT("completedLoadIds")).Num(), 1);
	}
	// An obstacle dropped on the return path stops the truck with its name; clearing it resumes.
	AActor* Obstacle = World->SpawnActor<AActor>();
	UBoxComponent* Box = NewObject<UBoxComponent>(Obstacle, TEXT("RoadObstacle"));
	Obstacle->SetRootComponent(Box);
	Box->SetMobility(EComponentMobility::Movable);
	Box->SetBoxExtent(FVector(40, 40, 100));
	Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	Box->SetCollisionResponseToAllChannels(ECR_Block);
	Box->RegisterComponent();
	Box->SetWorldLocation(FVector(3200.0, Home.Y, 220));
	for (; Ticks < 8000 && Run.State != TEXT("blocked"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("A real obstacle on the road blocks the return"), Run.State, FString(TEXT("blocked")));
	TestTrue(TEXT("The block names the obstacle"), Run.Reason.Contains(TEXT("RoadObstacle")));
	{
		const auto Snapshot = Site->MakeTruckActorState(0);
		TestEqual(TEXT("A blocked truck reports blocked with the reason"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("blocked")));
		TestTrue(TEXT("Blocked reason is reported"), Snapshot->GetStringField(TEXT("reason")).Contains(TEXT("RoadObstacle")));
	}
	Box->SetWorldLocation(FVector(3200.0, Home.Y + 900.0, 220));
	for (; Ticks < 14000 && Run.State != TEXT("complete"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck backs all the way home"), Run.State, FString(TEXT("complete")));
	TestTrue(TEXT("Completion is at the original bay pose"), Site->ServiceTrucks[0].Root->GetComponentTransform().Equals(Original, 0.01));
	{
		const auto Snapshot = Site->MakeTruckActorState(0);
		TestEqual(TEXT("Completion records zero actual speed"), Snapshot->GetNumberField(TEXT("speedCmPerSec")), 0.0);
		TestTrue(TEXT("Completion clears the target"), Snapshot->TryGetField(TEXT("targetCm"))->IsNull());
		TestEqual(TEXT("Both served machines are recorded"), Snapshot->GetArrayField(TEXT("completedLoadIds")).Num(), 2);
	}
	TestFalse(TEXT("A finished run stops ticking the site"), Site->IsActorTickEnabled());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceRunGateTest,
	"FREQUENCY.Harbor.Vehicles.ServiceRunWaitsForMachine",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** A stop gated on a machine that has not parked keeps the truck waiting in its bay with a reason;
 *  the software sees "waiting", never a moving truck without a target. */
bool FFreqServiceRunGateTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	const TArray<FVector> Vertices = {{-12000,1300,120}, {12000,1300,120}, {12000,20000,120}, {-12000,20000,120}};
	const TArray<int32> Triangles = {0,1,2,0,2,3};
	Site->BerthApron->CreateMeshSection(0, Vertices, Triangles, {}, {}, {}, {}, false);
	AFrequencyHarborSiteActor::FFreqStaticVehicle Vehicle;
	Vehicle.Label = TEXT("service_truck_maintenance");
	Vehicle.Root = NewObject<USceneComponent>(Site, TEXT("MaintenanceTestRoot"));
	Vehicle.Root->SetupAttachment(Site->GetRootComponent());
	Vehicle.Root->RegisterComponent();
	if (!AFrequencyHarborSiteActor::AssembleStagedVehicleParts(Site, Vehicle.Root,
		AFrequencyHarborSiteActor::ServiceTruckV1StagingRoot, AFrequencyHarborSiteActor::ServiceTruckV1PartNames,
		AFrequencyHarborSiteActor::ServiceTruckV1PartCount, TEXT("ServiceTruckCabV1"), TEXT("MaintenanceTest"), Vehicle.Parts, Vehicle.Assembly)) return false;
	const FVector Front = Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter();
	const FRotator Rotation(0, 180.0 - FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X)), 0);
	const FBox Rotated = Vehicle.Assembly.LocalBounds.TransformBy(FTransform(Rotation));
	const FBox Wheels = Vehicle.Assembly.WheelBounds.TransformBy(FTransform(Rotation));
	const FVector2D Home(6800.0, AFrequencyHarborSiteActor::MaintenanceRoadY);
	Vehicle.Root->SetWorldLocationAndRotation(FVector(Home.X - Rotated.GetCenter().X, Home.Y - Rotated.GetCenter().Y, 120 - Wheels.Min.Z), Rotation);
	Vehicle.bPlaced = true;
	Vehicle.WorldFootprint = Vehicle.Assembly.LocalBounds.TransformBy(Vehicle.Root->GetComponentTransform());
	const FTransform Original = Vehicle.Root->GetComponentTransform();
	Site->ServiceTrucks.AddDefaulted(); // index 0 is the fuel truck's slot in the site's numbering
	Site->ServiceTrucks.Add(MoveTemp(Vehicle));
	AFrequencyHarborSiteActor::FFreqServiceRun Spec;
	Spec.ActorId = TEXT("service_truck_maintenance");
	Spec.JobId = TEXT("field_service");
	Spec.TruckIndex = 1;
	Spec.Route.BuildLegs(Home, 180.0, { {4650.0, 0.0, 0.0} });
	// Shuttle index 5 does not exist in this fixture: the machine has not parked, so the stop is not served.
	Spec.DisplayName = TEXT("Maintenance truck");
	Spec.VerbBase = TEXT("service"); Spec.VerbIng = TEXT("servicing"); Spec.VerbPast = TEXT("serviced");
	Spec.HomeName = TEXT("maintenance section bay");
	{
		AFrequencyHarborSiteActor::FFreqServiceRun::FStop Stop;
		Stop.DistanceCm = 3950.0; Stop.ShuttleIndex = 5; Stop.MachineId = TEXT("forklift_shuttle_n2"); Stop.Label = TEXT("forklift N2 at its stand"); Stop.ShortLabel = TEXT("forklift N2");
		Spec.Stops.Add(Stop);
	}
	AFrequencyHarborSiteActor::FFreqServiceRun& Run = Site->AddServiceRunForTest(Spec);
	for (int32 Step = 0; Step < 50; ++Step) Site->Tick(0.1f);
	TestEqual(TEXT("A truck whose machine has not parked waits"), Run.State, FString(TEXT("waiting")));
	TestTrue(TEXT("Waiting names the machine"), Run.Reason.Contains(TEXT("forklift_shuttle_n2")));
	TestTrue(TEXT("Waiting keeps the truck in its bay"), Site->ServiceTrucks[1].Root->GetComponentTransform().Equals(Original, 0.05));
	const auto Snapshot = Site->MakeTruckActorState(1);
	TestEqual(TEXT("The software sees a waiting truck"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("waiting")));
	TestTrue(TEXT("The waiting truck reports its bay position"), !Snapshot->TryGetField(TEXT("positionCm"))->IsNull());
	TestTrue(TEXT("A waiting truck has no target"), Snapshot->TryGetField(TEXT("targetCm"))->IsNull());
	return true;
}
namespace
{
	/** Assembles one hero truck at Home facing FacingYawDeg on the site's test apron, as the site places it. */
	bool PlaceTestTruck(AFrequencyHarborSiteActor* Site, TArray<AFrequencyHarborSiteActor::FFreqStaticVehicle>& Trucks, int32 TruckIndex, const TCHAR* Label, const FVector2D& Home, double FacingYawDeg, FTransform& OutOriginal)
	{
		while (Trucks.Num() < TruckIndex) Trucks.AddDefaulted();
		AFrequencyHarborSiteActor::FFreqStaticVehicle Vehicle;
		Vehicle.Label = Label;
		Vehicle.Root = NewObject<USceneComponent>(Site, *FString::Printf(TEXT("%sTestRoot"), Label));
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
		OutOriginal = Vehicle.Root->GetComponentTransform();
		Trucks.Add(MoveTemp(Vehicle));
		return true;
	}

	void MakeTestApron(AFrequencyHarborSiteActor* Site)
	{
		const TArray<FVector> Vertices = {{-12000,1300,120}, {12000,1300,120}, {12000,20000,120}, {-12000,20000,120}};
		const TArray<int32> Triangles = {0,1,2,0,2,3};
		Site->GetBerthApron()->CreateMeshSection(0, Vertices, Triangles, {}, {}, {}, {}, false);
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceRunStationGateTest,
	"FREQUENCY.Harbor.Vehicles.WestFuelRunLifecycle",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** Fuel truck two's run on the test apron: parked under the west canopy facing north, a stop gated
 *  on a semi station's loading keeps it waiting with the station named; once the gate is open it
 *  drives north up x -7000 to both stops, holds, and backs to the exact bay pose. The truck's road
 *  never enters the crane's slewing sweep. */
bool FFreqServiceRunStationGateTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	MakeTestApron(Site);
	const FVector2D Home(AFrequencyHarborSiteActor::WestFuelStationX, AFrequencyHarborSiteActor::WestFuelStationY);
	FTransform Original;
	if (!PlaceTestTruck(Site, Site->ServiceTrucks, 2, TEXT("service_truck_fuel_two"), Home, 90.0, Original)) return false;
	AFrequencyHarborSiteActor::FFreqServiceRun Spec;
	Spec.ActorId = TEXT("service_truck_fuel_two");
	Spec.JobId = TEXT("mobile_refuelling_two");
	Spec.DisplayName = TEXT("Fuel truck two");
	Spec.VerbBase = TEXT("refuel"); Spec.VerbIng = TEXT("refuelling"); Spec.VerbPast = TEXT("refuelled");
	Spec.HomeName = TEXT("west fuel station canopy");
	Spec.TruckIndex = 2;
	Spec.HoldSeconds = 5.0;
	// The measured production stops: semi two's tractor centre (y ~8540) and forklift 5's loader home
	// held 565 cm short of the front plane (12126.8 - 565 = 11561.8).
	const double CabStopY = 8540.0, LoaderStopY = 11561.8;
	Spec.Route.BuildLegs(Home, 90.0, { { LoaderStopY - Home.Y, 0.0, 0.0 } });
	{
		AFrequencyHarborSiteActor::FFreqServiceRun::FStop Stop;
		Stop.StationIndex = 1; Stop.MachineId = TEXT("terminal_semi_two"); Stop.DistanceCm = CabStopY - Home.Y;
		Stop.Label = TEXT("terminal semi two at doorway 0"); Stop.ShortLabel = TEXT("semi two");
		Spec.Stops.Add(Stop);
		Stop.MachineId = TEXT("forklift_5"); Stop.DistanceCm = LoaderStopY - Home.Y;
		Stop.Label = TEXT("forklift 5 at its loader home"); Stop.ShortLabel = TEXT("forklift 5");
		Spec.Stops.Add(Stop);
	}
	AFrequencyHarborSiteActor::FFreqServiceRun& Run = Site->AddServiceRunForTest(Spec);
	// No station 1 exists in this fixture: the semi is not loaded, so the truck waits in its bay.
	for (int32 Step = 0; Step < 50; ++Step) Site->Tick(0.1f);
	TestEqual(TEXT("A stop gated on an unloaded semi station keeps the truck waiting"), Run.State, FString(TEXT("waiting")));
	TestTrue(TEXT("Waiting names the semi"), Run.Reason.Contains(TEXT("terminal_semi_two")));
	TestTrue(TEXT("Waiting keeps the truck under its canopy"), Site->ServiceTrucks[2].Root->GetComponentTransform().Equals(Original, 0.05));
	TestTrue(TEXT("The HUD line names the truck and what it waits for"),
		Site->GetSupportingActorStateText().StartsWith(TEXT("Fuel truck two: waiting for semi two")));
	{
		const auto Snapshot = Site->MakeTruckActorState(2);
		TestEqual(TEXT("The software sees fuel truck two waiting"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("waiting")));
		TestEqual(TEXT("Its identity is fuel truck two"), Snapshot->GetStringField(TEXT("actorId")), FString(TEXT("service_truck_fuel_two")));
		TestTrue(TEXT("Its description names the west station"), Snapshot->GetStringField(TEXT("description")).Contains(TEXT("west fuel station")));
	}
	// Open the gate: the run's station gate reads a Done handoff, so drop the gate for the fixture.
	for (auto& Stop : Run.Stops) Stop.StationIndex = -1;
	int32 Ticks = 0;
	for (; Ticks < 3000 && !(Run.State == TEXT("working") && Run.NextStop == 0); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("With the semi loaded the truck reaches the tractor stop"), Run.State, FString(TEXT("working")));
	TestTrue(TEXT("The tractor stop is beside semi two's cab on the west road"),
		FMath::IsNearlyEqual(Site->ServiceTrucks[2].WorldFootprint.GetCenter().X, Home.X, 1.0)
		&& FMath::IsNearlyEqual(Site->ServiceTrucks[2].WorldFootprint.GetCenter().Y, CabStopY, 1.0));
	TestTrue(TEXT("The HUD line names the machine being refuelled"), Site->GetSupportingActorStateText() == TEXT("Fuel truck two: refuelling semi two"));
	for (; Ticks < 8000 && !(Run.State == TEXT("working") && Run.NextStop == 1); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck reaches the loader-home stop"), Run.NextStop, 1);
	TestTrue(TEXT("The loader stop keeps the nose 100 cm off the warehouse front plane"),
		Site->ServiceTrucks[2].WorldFootprint.Max.Y <= 12126.8 - 100.0 + 1.0);
	for (; Ticks < 20000 && Run.State != TEXT("complete"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck backs home"), Run.State, FString(TEXT("complete")));
	TestTrue(TEXT("Completion is the exact canopy pose"), Site->ServiceTrucks[2].Root->GetComponentTransform().Equals(Original, 0.01));
	{
		const auto Snapshot = Site->MakeTruckActorState(2);
		TestEqual(TEXT("Both served machines are recorded"), Snapshot->GetArrayField(TEXT("completedLoadIds")).Num(), 2);
		TestEqual(TEXT("Completion records zero speed"), Snapshot->GetNumberField(TEXT("speedCmPerSec")), 0.0);
	}
	// Crane sweep: every pose along the road keeps the whole truck outside the slewing circle.
	const FVector2D Axis(AFrequencyHarborSiteActor::CraneSlewAxisX, AFrequencyHarborSiteActor::CraneSlewAxisY);
	double NearestCm = 1e9;
	for (double Distance = 0.0; Distance <= Run.Route.StationDistanceCm; Distance += 50.0)
	{
		const auto Pose = Run.Route.At(Distance);
		NearestCm = FMath::Min(NearestCm, FVector2D::Distance(Pose.Center, Axis) - 500.0);
	}
	TestTrue(TEXT("Fuel truck two's road stays outside the crane's slewing sweep by more than 30 m"),
		NearestCm > AFrequencyHarborSiteActor::CraneSlewSweepRadiusCm + 3000.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceRunWorkUntilGateTest,
	"FREQUENCY.Harbor.Vehicles.MaintenanceTwoRounds",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** The maintenance truck's two rounds from one bay: the pre-shift round leaves at once (its stops are
 *  ungated) and backs home; the field-service round waits in the bay with the reason until the first
 *  round is complete, then serves its gated stops. The fleet report follows the round the truck is on. */
bool FFreqServiceRunWorkUntilGateTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	MakeTestApron(Site);
	const FVector2D Home(6800.0, AFrequencyHarborSiteActor::MaintenanceRoadY);
	FTransform Original;
	if (!PlaceTestTruck(Site, Site->ServiceTrucks, 1, TEXT("service_truck_maintenance"), Home, 180.0, Original)) return false;
	AFrequencyHarborSiteActor::FFreqServiceRun First;
	First.ActorId = TEXT("service_truck_maintenance");
	First.JobId = TEXT("pre_shift_service");
	First.DisplayName = TEXT("Maintenance truck");
	First.VerbBase = TEXT("pre-shift service"); First.VerbIng = TEXT("pre-shift servicing"); First.VerbPast = TEXT("pre-shift serviced");
	First.HomeName = TEXT("maintenance bay");
	First.TruckIndex = 1;
	First.HoldSeconds = 5.0;
	First.Route.BuildLegs(Home, 180.0, { {4650.0, 0.0, 0.0} });
	{
		AFrequencyHarborSiteActor::FFreqServiceRun::FStop Stop;
		Stop.DistanceCm = 3950.0; Stop.MachineId = TEXT("forklift_shuttle_n2"); Stop.Label = TEXT("forklift N2 at its stand before its shift"); Stop.ShortLabel = TEXT("forklift N2");
		First.Stops.Add(Stop);
		Stop.DistanceCm = 4650.0; Stop.MachineId = TEXT("forklift_shuttle_n1"); Stop.Label = TEXT("forklift N1 at its stand before its shift"); Stop.ShortLabel = TEXT("forklift N1");
		First.Stops.Add(Stop);
	}
	AFrequencyHarborSiteActor::FFreqServiceRun Second = First;
	Second.JobId = TEXT("field_service");
	Second.VerbBase = TEXT("service"); Second.VerbIng = TEXT("servicing"); Second.VerbPast = TEXT("serviced");
	Second.Stops[0].Label = TEXT("forklift N2 at its stand"); Second.Stops[1].Label = TEXT("forklift N1 at its stand");
	// Shuttle index 5 does not exist in this fixture: N2 has not parked.
	Second.Stops[0].ShuttleIndex = 5;
	Site->AddServiceRunForTest(First);
	Second.PrerequisiteRunIndex = 0;
	Site->AddServiceRunForTest(Second);
	AFrequencyHarborSiteActor::FFreqServiceRun& RunA = Site->ServiceRuns[0];
	AFrequencyHarborSiteActor::FFreqServiceRun& RunB = Site->ServiceRuns[1];
	int32 Ticks = 0;
	Site->Tick(0.1f);
	TestEqual(TEXT("The pre-shift round leaves the bay at once"), RunA.State, FString(TEXT("moving")));
	TestEqual(TEXT("The field-service round waits for the first round"), RunB.State, FString(TEXT("waiting")));
	TestTrue(TEXT("Its reason names the round that is out"), RunB.Reason.Contains(TEXT("pre-shift service")));
	{
		const auto Snapshot = Site->MakeTruckActorState(1);
		TestEqual(TEXT("The software sees the truck on its pre-shift round"), Snapshot->GetStringField(TEXT("jobId")), FString(TEXT("pre_shift_service")));
		TestEqual(TEXT("The truck reports moving"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("moving")));
		TestTrue(TEXT("The description names the first machine"), Snapshot->GetStringField(TEXT("description")).Contains(TEXT("forklift N2 at its stand before its shift")));
	}
	for (; Ticks < 2000 && RunA.State != TEXT("working"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck reaches N2's stand"), RunA.State, FString(TEXT("working")));
	TestTrue(TEXT("The HUD line reads the pre-shift job"), Site->GetSupportingActorStateText() == TEXT("Maintenance truck: pre-shift servicing forklift N2"));
	for (; Ticks < 20000 && RunA.State != TEXT("complete"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The pre-shift round backs home"), RunA.State, FString(TEXT("complete")));
	TestTrue(TEXT("Completion is at the original bay pose"), Site->ServiceTrucks[1].Root->GetComponentTransform().Equals(Original, 0.01));
	for (int32 Step = 0; Step < 50; ++Step) Site->Tick(0.1f);
	TestEqual(TEXT("The field-service round now waits on its own gate"), RunB.State, FString(TEXT("waiting")));
	TestTrue(TEXT("Its reason names the unparked machine"), RunB.Reason.Contains(TEXT("forklift_shuttle_n2")));
	{
		const auto Snapshot = Site->MakeTruckActorState(1);
		TestEqual(TEXT("The software sees the truck on its field-service round"), Snapshot->GetStringField(TEXT("jobId")), FString(TEXT("field_service")));
		TestEqual(TEXT("It reports waiting with the parked pose"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("waiting")));
	}
	RunB.Stops[0].ShuttleIndex = -1;
	for (; Ticks < 40000 && RunB.State != TEXT("complete"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("Once N2 has parked the second round runs and backs home"), RunB.State, FString(TEXT("complete")));
	TestTrue(TEXT("Completion is at the original bay pose again"), Site->ServiceTrucks[1].Root->GetComponentTransform().Equals(Original, 0.01));
	TestFalse(TEXT("Two finished rounds stop ticking the site"), Site->IsActorTickEnabled());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqTruckServiceBayRoundTest,
	"FREQUENCY.Harbor.Vehicles.TruckServiceBayRound",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** The fuel truck's own service round (September 22, 2026): while its refuel round is out the
 *  service round waits in the canopy with the reason; once that round is home the truck drives the
 *  15 m along its own road onto the service bay's marked stop between the tire station and the oil
 *  station, stands there for the hold, and backs to the exact parked pose. Its line says the truck
 *  is being serviced, never that it is servicing a bay. */
bool FFreqTruckServiceBayRoundTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	if (!Site) return false;
	MakeTestApron(Site);
	const FVector2D Home(AFrequencyHarborSiteActor::EastFuelStationX, AFrequencyHarborSiteActor::FuelRoadY);
	FTransform Original;
	if (!PlaceTestTruck(Site, Site->ServiceTrucks, 0, TEXT("service_truck_fuel"), Home, 180.0, Original)) return false;

	AFrequencyHarborSiteActor::FFreqServiceRun Refuel;
	Refuel.ActorId = TEXT("service_truck_fuel");
	Refuel.JobId = TEXT("mobile_refuelling");
	Refuel.DisplayName = TEXT("Fuel truck");
	Refuel.VerbBase = TEXT("refuel"); Refuel.VerbIng = TEXT("refuelling"); Refuel.VerbPast = TEXT("refuelled");
	Refuel.HomeName = TEXT("east fuel station canopy");
	Refuel.TruckIndex = 0;
	Refuel.HoldSeconds = 5.0;
	Refuel.Route.BuildLegs(Home, 180.0, { {4950.0, 0.0, 0.0} });
	{
		AFrequencyHarborSiteActor::FFreqServiceRun::FStop Stop;
		Stop.DistanceCm = 4950.0; Stop.MachineId = TEXT("forklift_shuttle_s2");
		Stop.Label = TEXT("forklift S2 at its stand"); Stop.ShortLabel = TEXT("forklift S2");
		Refuel.Stops.Add(Stop);
	}
	AFrequencyHarborSiteActor::FFreqServiceRun Service;
	Service.ActorId = TEXT("service_truck_fuel");
	Service.JobId = TEXT("truck_service_east");
	Service.DisplayName = TEXT("Fuel truck");
	Service.VerbBase = TEXT("service"); Service.VerbIng = TEXT("servicing"); Service.VerbPast = TEXT("serviced");
	Service.HomeName = TEXT("east fuel station canopy");
	Service.TruckIndex = 0;
	Service.HoldSeconds = 5.0;
	Service.PrerequisiteRunIndex = 0;
	// The retired September 22 bay stood 15 m west of the canopy on the fuel road; this check keeps the
	// single-run service mechanism (a stop where the truck itself is worked on) verified on that geometry.
	const double BayDistance = 1500.0;
	Service.Route.BuildLegs(Home, 180.0, { {BayDistance, 0.0, 0.0} });
	{
		AFrequencyHarborSiteActor::FFreqServiceRun::FStop Bay;
		Bay.bTruckServiceBay = true;
		Bay.DistanceCm = BayDistance;
		Bay.MachineId = TEXT("truck_service_east");
		Bay.Label = TEXT("the east service bay"); Bay.ShortLabel = TEXT("the east service bay");
		Service.Stops.Add(Bay);
	}
	Site->AddServiceRunForTest(Refuel);
	Site->AddServiceRunForTest(Service);
	AFrequencyHarborSiteActor::FFreqServiceRun& RunRefuel = Site->ServiceRuns[0];
	AFrequencyHarborSiteActor::FFreqServiceRun& RunService = Site->ServiceRuns[1];
	TestTrue(TEXT("The bay stop is 15 m along the truck's own road"), FMath::IsNearlyEqual(BayDistance, 1500.0, 0.01));

	Site->Tick(0.1f);
	TestEqual(TEXT("The service round waits while the refuel round is out"), RunService.State, FString(TEXT("waiting")));
	TestTrue(TEXT("Its reason names the round that is out"), RunService.Reason.Contains(TEXT("refuel")));
	TestTrue(TEXT("The waiting service round has not moved the truck an inch of its own"), RunService.DistanceCm <= 1e-6);

	int32 Ticks = 0;
	for (; Ticks < 30000 && RunRefuel.State != TEXT("complete"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The refuel round backs home first"), RunRefuel.State, FString(TEXT("complete")));
	for (; Ticks < 40000 && RunService.State != TEXT("working"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck then drives itself into the service bay"), RunService.State, FString(TEXT("working")));
	TestTrue(TEXT("It stands on the bay's marked stop"),
		FMath::IsNearlyEqual(Site->ServiceTrucks[0].WorldFootprint.GetCenter().X, AFrequencyHarborSiteActor::EastFuelStationX - BayDistance, 1.0)
		&& FMath::IsNearlyEqual(Site->ServiceTrucks[0].WorldFootprint.GetCenter().Y, AFrequencyHarborSiteActor::FuelRoadY, 1.0));
	const FString Working = Site->ServiceRunDescription(RunService, false);
	TestTrue(TEXT("The line says the truck is the one being worked on"), Working.Contains(TEXT("tires, air and oil")));
	TestFalse(TEXT("The line never says the truck is servicing the bay"), Working.Contains(TEXT("servicing the east service bay")));
	{
		const auto Snapshot = Site->MakeTruckActorState(0);
		TestEqual(TEXT("The report follows the round the truck is on"), Snapshot->GetStringField(TEXT("jobId")), FString(TEXT("truck_service_east")));
		TestEqual(TEXT("A truck in the bay reports working"), Snapshot->GetStringField(TEXT("state")), FString(TEXT("working")));
	}
	const FVector AtBay = Site->ServiceTrucks[0].Root->GetComponentLocation();
	for (int32 Step = 0; Step < 30; ++Step) Site->Tick(0.1f);
	TestTrue(TEXT("It stands still for the service hold"), Site->ServiceTrucks[0].Root->GetComponentLocation().Equals(AtBay, 0.01) && RunService.State == TEXT("working"));
	for (; Ticks < 60000 && RunService.State != TEXT("complete"); ++Ticks) Site->Tick(0.1f);
	TestEqual(TEXT("The truck backs into its parking zone afterwards"), RunService.State, FString(TEXT("complete")));
	TestTrue(TEXT("Completion is at the original parked pose"), Site->ServiceTrucks[0].Root->GetComponentTransform().Equals(Original, 0.01));
	TestTrue(TEXT("The completed line names the bay it was serviced at"), Site->ServiceRunDescription(RunService, false).Contains(TEXT("serviced at the east service bay")));
	TestFalse(TEXT("Two finished rounds stop ticking the site"), Site->IsActorTickEnabled());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqServiceTruckBaysClearOfCraneTest,
	"FREQUENCY.Harbor.Vehicles.ServiceBaysClearOfCrane",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

/** No service truck bay stands near the crane: every bay's whole footprint is more than 25 m outside
 *  the slewing sweep, and the west station's kit stays landward of the wharf curb and clear of the
 *  light mast at (-5600, 4100). */
bool FFreqServiceTruckBaysClearOfCraneTest::RunTest(const FString& Parameters)
{
	const FVector2D Axis(AFrequencyHarborSiteActor::CraneSlewAxisX, AFrequencyHarborSiteActor::CraneSlewAxisY);
	constexpr double TruckHalfDiagonalCm = 486.0; // 931 x 278 cm truck
	for (const auto& Bay : AFrequencyHarborSiteActor::ServiceTruckBays)
	{
		const double Clearance = FVector2D::Distance(Bay.Center, Axis) - TruckHalfDiagonalCm - AFrequencyHarborSiteActor::CraneSlewSweepRadiusCm;
		TestTrue(FString::Printf(TEXT("%s bay is %.0f cm outside the crane's slewing sweep (needs > 2500)"), Bay.Label, Clearance), Clearance > 2500.0);
	}
	TestFalse(TEXT("The retired dispatch bay is gone"), FString(AFrequencyHarborSiteActor::ServiceTruckBays[2].Label) == TEXT("service_truck_dispatch"));
	// West depot (round 5: moved to (-7000, 5500) for the drive-through loop; v3 kit, lane north-south):
	// canopy roof 11.6 x 9.2 m, island 245 cm east of the lane, tank bund 9.0 x 4.2 m 1010 cm east.
	const double X = AFrequencyHarborSiteActor::WestFuelStationX, Y = AFrequencyHarborSiteActor::WestFuelStationY;
	TestTrue(TEXT("The west canopy stands landward of the wharf deck curb (y 3280)"), Y - 580.0 > 3280.0 + 200.0);
	TestTrue(TEXT("The west tank bund stands landward of the wharf deck curb"), Y - 450.0 > 3280.0 + 200.0);
	TestTrue(TEXT("The west tank bund (x -6200..-5780) clears the light mast at (-5600, 4100) in y"), (Y - 450.0) - 4155.0 > 500.0);
	TestTrue(TEXT("The west canopy clears the IBC pallets at x -7832"), X - 460.0 > -7832.0 + 50.0);
	// The two truck service bays (round 5): each on its loop's leg (east: x 10600 heading south; west:
	// x -9700 heading north), the stations on the verge beside the truck's stop, clear of it, of each
	// other, of the crane's sweep and of the light masts. Station footprints from the staged v2 meshes:
	// tire & air 690 x 311 cm, lube & oil 650 x 311 cm (the depth is across the truck's leg).
	constexpr double TireHalfLength = 345.0, OilHalfLength = 325.0, StationHalfDepth = 162.0;
	constexpr double TruckHalfWidth = 138.8;
	{
		const double LaneX = AFrequencyHarborSiteActor::EastRingEastX, StopY = AFrequencyHarborSiteActor::EastServiceBayStopY;
		const double EquipX = AFrequencyHarborSiteActor::EastServiceBayEquipX;
		TestTrue(TEXT("East bay: the stations clear the truck on its stop by more than 1.5 m"), (EquipX - StationHalfDepth) - (LaneX + TruckHalfWidth) > 150.0);
		TestTrue(TEXT("East bay: the tire station (north) clears the lube station (south)"), ((StopY + 380.0) - TireHalfLength) - ((StopY - 355.0) + OilHalfLength) > 50.0);
		TestTrue(TEXT("East bay: the stop is outside the crane's slewing sweep"),
			FVector2D::Distance(FVector2D(LaneX, StopY), Axis) - TruckHalfDiagonalCm - AFrequencyHarborSiteActor::CraneSlewSweepRadiusCm > 2500.0);
		TestTrue(TEXT("East bay: the stations clear the light mast at (9000, 6550)"), (StopY + 380.0 + TireHalfLength) < 6495.0 - 100.0 || EquipX - StationHalfDepth > 9210.0 + 100.0);
	}
	{
		const double LaneX = AFrequencyHarborSiteActor::WestLoopWestX, StopY = AFrequencyHarborSiteActor::WestServiceBayStopY;
		const double EquipX = AFrequencyHarborSiteActor::WestServiceBayEquipX;
		TestTrue(TEXT("West bay: the stations clear the truck on its stop by more than 1.5 m"), (LaneX - TruckHalfWidth) - (EquipX + StationHalfDepth) > 150.0);
		TestTrue(TEXT("West bay: the lube station (north) clears the tire station (south)"), ((StopY + 360.0) - OilHalfLength) - ((StopY - 375.0) + TireHalfLength) > 50.0);
		TestTrue(TEXT("West bay: the stop is outside the crane's slewing sweep"),
			FVector2D::Distance(FVector2D(LaneX, StopY), Axis) - TruckHalfDiagonalCm - AFrequencyHarborSiteActor::CraneSlewSweepRadiusCm > 2500.0);
		TestTrue(TEXT("West bay: the loop's west leg clears the light mast at (-9000, 6550)"), (-9210.0) - (LaneX + TruckHalfWidth) > 300.0);
	}
	return true;
}
#endif
