// Copyright FREQ Systems. All Rights Reserved.
//
// Fleet assignments (September 16-17, 2026): every landside machine has a job that is a physical
// fact in the game world, never a status label.
//
//   * A gated supply hub stands on the apron east of the docked terminal semi and the fixed crane:
//     a 30 m x 30 m chain-link compound from the staged FREQUENCY fence kit with three 12 m
//     sliding gates (south, east, north), all shown slid open. The fence blocks with its authored
//     UCX collision. Its walls thread between the apron's light masts and utility poles, which
//     carry no collision and are never driven through.
//   * Six yard shuttles (forklifts 0, 1, 3, 4, 6, 7) each own one L-shaped route: an outdoor
//     supply row outside a gate, a corner where the machine turns about its front axle, and a
//     lane through the gate to its hub stands. Each machine picks the nearest pallet of its row,
//     backs to the corner, turns, carries the pallet forward through the gate, sets it on the
//     deepest free stand, withdraws, backs to the corner, turns back and repeats until its row
//     is empty. The south and north lanes share one centreline and stop 6.3 m short of each
//     other; the east lanes end 4 m east of both. Every leg is straight and collision-checked by
//     the same kinematic machine that loads the terminal semis; pallets are free physics bodies.
//   * Forklift 2 loads terminal semi one at doorway 2; forklift 5 loads terminal semi two at
//     doorway 0 through its own platform and approach ramp (the same handoff, station by station).
//   * Fuel trucks dispatch on finite named customer assignments and actual parked-machine
//     readiness. Each stop requires its physical service interface, then hose/tool stowage
//     before departure. Depot lanes are replenishment stops; separate standby berths keep
//     the fuel stalls free. No elapsed timer creates a repeat customer assignment, and no
//     unmeasured fuel quantity is reported. Maintenance uses the existing north service pad.
//   * Warehouse apron task (September 21, 2026): a second fuel station on the south-west apron homes
//     fuel truck two (the former dispatch truck, whose survey standby bay stood 2.9 m outside the
//     crane's slewing sweep): it drives north up x -7000 to refuel terminal semi two's tractor and
//     forklift 5 at its loader home once that loading is done, then backs home. The maintenance
//     truck runs two rounds from its bay: a pre-shift service of the north shuttles at their stands
//     from the start of the run (N2 and N1 hold at their stands until served, then start their
//     shuttle jobs) and, once they have parked again, the accepted field-service round. Nothing is
//     "under repair" and no machine stands idle as scenery. Two more terminal semis dock at bay 3
//     (inner opening; the outer one is shuttle N1's stand) and bay 1's outer opening, loaded by
//     forklifts 8 and 9 with sandbag pallets and IBC totes.
//   * Painted bay outlines mark every truck bay, service stop and shuttle stand. Static supplies
//     (pallets of sacks, drums and cases, tarped piles, containers, IBCs, cable reels, cones)
//     stand outside the hub beside the rows and inside it; they are scenery, not inventory.
// All of it is built in the game world only (no saves) and reported to the software with the
// same identities, positions and states.

#include "FrequencyHarborSiteActor.h"
#include "FreqFoundationContract.h"
#include "FreqKitFinish.h"
#include "FreqHarborSectionDroneComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "KismetProceduralMeshLibrary.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

namespace
{
	// A line lying on the apron: the 8 cm hose rests with its underside 0.5 cm clear of the surface (at 3 cm its centre
	// left the hose 1 cm inside the apron, which the coupling sweep of run 33 measured).
	constexpr double HoseRestAboveApronCm = 4.5;
	// Part two step 4 (project owner, 2026-11-03): the loading zone's forklifts store pallets in their dedicated areas
	// continuously. 0 restores the single delivery pass (each shuttle parks for good after its last pallet).
	TAutoConsoleVariable<int32> CVarYardContinuousStorage(TEXT("freq.Harbor.Yard.ContinuousStorage"), 1,
		TEXT("1: the yard shuttles carry their pallets into the supply hub and back to their rows without end, parking only for a refuel or service brought to them. Read when the shuttles are built."));
}

const TCHAR* const AFrequencyHarborSiteActor::YardFenceKitStagingRoot =
	TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-fence-kit-v1-20260917021642");
// v3 (September 22, 2026, round 5): the project owner rejected v1/v2 as "animated" and cartoonish (flat saturated
// primitives). v3 is a real-scale drive-through service-vehicle depot authored through the Blender MCP
// (library/blender/build_yard_fuel_depot_v3.py): anthracite steel canopy with DIESEL fascia and LED
// soffit, a stadium island with two double-sided commercial dispensers, a 30 m3 double-headed tank with
// walkway, ladder and signage in a concrete bund. Its slots take the PBR master (ApplyKitFinish).
const TCHAR* const AFrequencyHarborSiteActor::YardFuelStationStagingRoot =
	TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-fuel-depot-v3-20260922215545");

// Lanes at +-350 through each 12 m gate (machines 211 cm wide: 144 cm to the posts, 489 cm
// between the two machines). The south corners stand 10 m outside the gate line so the fuel
// truck's road passes 3.6 m south of the parked machines; the east corners 5 m outside theirs;
// the north corners 4 m outside (parked short of the y 8800 lane line, 2.8 m from the
// maintenance road). Rows run away from the neighbouring lane so no row, corner turn (tine tips
// sweep ~335 cm about the front axle) or lane crosses another, a truck road, a light mast or a
// utility pole. South: 4 pallets each to 4 stands; east: 3 to 3; north: 3 to 3 (20 pallets).
//
// September 19 loading-area package: no two machines run a mirrored copy of one pattern. Each
// shuttle owns its row depth (first pallet from its corner), its stand depth (nearest hub stand
// past its gate) and its turn rate, so approach, carry, deposit and return all differ between
// partners and progress is driven by each machine's actual work. The turn rate follows the load:
// tall drum stacks pivot at 6.5 deg/s, cases at 8, stable sack stacks at 9-9.5. Corners stand
// where the service runs measured them. Lanes never overlap, so shared passage cannot arise;
// the motion guard still yields to another machine or load on the measured envelope if one is
// ever met (occupancy-based give way, never an overlapping simultaneous passage).
const AFrequencyHarborSiteActor::FFreqYardShuttleSpec AFrequencyHarborSiteActor::YardShuttleSpecs[AFrequencyHarborSiteActor::YardShuttleCount] = {
	{ 0, TEXT("FreqShuttleS1"), TEXT("forklift_shuttle_s1"), FVector2D(HubEndGateCenterX - 350.0, HubMinY), FVector(0, 1, 0), FVector2D(HubEndGateCenterX - 350.0, HubMinY - 1000.0), FVector(-1, 0, 0), 4, FFreqPalletStock::ECargoKind::BerthSupplies, 520.0, 620.0, 9.5 },
	{ 1, TEXT("FreqShuttleS2"), TEXT("forklift_shuttle_s2"), FVector2D(HubEndGateCenterX + 350.0, HubMinY), FVector(0, 1, 0), FVector2D(HubEndGateCenterX + 350.0, HubMinY - 1000.0), FVector(1, 0, 0), 4, FFreqPalletStock::ECargoKind::MaintenanceDrums, 680.0, 340.0, 6.5 },
	{ 3, TEXT("FreqShuttleE1"), TEXT("forklift_shuttle_e1"), FVector2D(HubMaxX, HubSideGateCenterY - 350.0), FVector(-1, 0, 0), FVector2D(HubMaxX + 500.0, HubSideGateCenterY - 350.0), FVector(0, -1, 0), 3, FFreqPalletStock::ECargoKind::SurveyEquipment, 500.0, 560.0, 8.0 },
	{ 4, TEXT("FreqShuttleE2"), TEXT("forklift_shuttle_e2"), FVector2D(HubMaxX, HubSideGateCenterY + 350.0), FVector(-1, 0, 0), FVector2D(HubMaxX + 500.0, HubSideGateCenterY + 350.0), FVector(0, 1, 0), 3, FFreqPalletStock::ECargoKind::BerthSupplies, 720.0, 340.0, 9.0 },
	{ 6, TEXT("FreqShuttleN1"), TEXT("forklift_shuttle_n1"), FVector2D(HubEndGateCenterX - 350.0, HubMaxY), FVector(0, -1, 0), FVector2D(HubEndGateCenterX - 350.0, HubMaxY + 400.0), FVector(-1, 0, 0), 3, FFreqPalletStock::ECargoKind::MaintenanceDrums, 480.0, 600.0, 6.5 },
	{ 7, TEXT("FreqShuttleN2"), TEXT("forklift_shuttle_n2"), FVector2D(HubEndGateCenterX + 350.0, HubMaxY), FVector(0, -1, 0), FVector2D(HubEndGateCenterX + 350.0, HubMaxY + 400.0), FVector(1, 0, 0), 3, FFreqPalletStock::ECargoKind::SurveyEquipment, 700.0, 340.0, 8.0 },
	// September 22 tote shuttles: the four IBC totes that stood as scenery on the east and west
	// aprons are inventory now, queued in two rows outside the hub's new west gate and carried in
	// through it like every other pallet. Two pallets per row: the west lanes end 1.9 m inside the
	// gate so a deposited tote (and the blades setting it down, tips at u 707) never reaches the
	// south and north lanes' stands on x 2150 (their pallets stand from x 2090). The gate is centred
	// on y 7100 so the south lane's carried tote passes the light mast inside the compound at
	// (1800, 6550) with 80 cm to spare. W1's row runs south from its corner at (800, 6750), clear of
	// the wrapped cargo at (800, 5000) and the south gate's leaf on y 5275; W2's runs north from
	// (300, 7450), clear of the north row's machine on y 8400 and the utility pole at (1200, 7650).
	{ 10, TEXT("FreqShuttleW1"), TEXT("forklift_shuttle_w1"), FVector2D(HubMinX, HubWestGateCenterY - 350.0), FVector(1, 0, 0), FVector2D(HubMinX - 500.0, HubWestGateCenterY - 350.0), FVector(0, -1, 0), 2, FFreqPalletStock::ECargoKind::Totes, 500.0, 340.0, 8.0 },
	// W2's corner stands 10 m outside the gate (x 300): a row north from x 800 reached y 8200 and
	// took terminal semi three's docking envelope at bay 3's inner door (its tractor nose spans
	// x 608..962 from y 8178), which moved that station to bay 2's far door; at x 450 the machine's
	// body passed that nose by 52 cm and the row's painted strip (480 across) would have run under
	// the tractor. At x 300 the pallets (7900, 8140) stand 2.2 m west of the nose, the strip's east
	// line 62 cm, and the pallets 1.3 m short of the drum stack at (450, 8400); the wrapped cargo
	// that stood at (200, 8000), 3.65 m wide, touched the pallets and moved to x -800. A supply row
	// must run perpendicular to the lane (the handoff rejects a collinear row).
	{ 11, TEXT("FreqShuttleW2"), TEXT("forklift_shuttle_w2"), FVector2D(HubMinX, HubWestGateCenterY + 350.0), FVector(1, 0, 0), FVector2D(HubMinX - 1000.0, HubWestGateCenterY + 350.0), FVector(0, 1, 0), 2, FFreqPalletStock::ECargoKind::Totes, 450.0, 340.0, 8.5 },
};

namespace
{
	constexpr double FencePanelLengthCm = 300.0;
	constexpr double GateLeafLengthCm = 1200.0;
	/** The open leaf runs this far outside the fence line (the guide posts' roller arms reach it). */
	constexpr double GateTrackOffsetCm = 25.0;

	// Task 07 (September 23, 2026): the hub and zone props are the investor-grade replacements authored through
	// the Blender MCP (library/blender/build_yard_props_v2.py, build_iso_containers_v2.py), each inside its
	// predecessor's footprint with UCX collision, finished by slot with the PBR master.
	const TCHAR* const YardTarpedPilePath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_TarpedPileV2.FREQ_TarpedPileV2");
	const TCHAR* const YardTrafficConePath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_TrafficConeV2.FREQ_TrafficConeV2");
	const TCHAR* const YardCableReelPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_CableReelV2.FREQ_CableReelV2");
	const TCHAR* const YardIBCPalletPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-industrial-quay-detail-kit-v1-20260715213230/FREQ_IBCPallet_Module.FREQ_IBCPallet_Module");
	const TCHAR* const YardWrappedCargoPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_WrappedCargoV2.FREQ_WrappedCargoV2");
	const TCHAR* const YardTerminalSignPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_TerminalSignV2.FREQ_TerminalSignV2");
	const TCHAR* const YardPalletBarrelStackPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_PalletBarrelStackV2.FREQ_PalletBarrelStackV2");
	const TCHAR* const YardContainer20Path = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-iso-containers-v2-task07-20260923190943/FREQ_Container20V2_Navy.FREQ_Container20V2_Navy");
	const TCHAR* const YardContainerBluePath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-iso-containers-v2-task07-20260923190943/FREQ_Container40V2_Blue.FREQ_Container40V2_Blue");
	const TCHAR* const YardSupplyDrumPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-loading-pallet-supplies-v2-20260913144440/SM_FreqSupplyDrum.SM_FreqSupplyDrum");
	const TCHAR* const YardEquipmentCasePath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-loading-pallet-supplies-v2-20260913144440/SM_FreqEquipmentCase.SM_FreqEquipmentCase");
	const TCHAR* const YardSpareTirePath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-props-v2-task07-20260923191939/FREQ_SpareTireV2.FREQ_SpareTireV2");
	const TCHAR* const YardGaugePath = TEXT("/Engine/BasicShapes/Cylinder.Cylinder");
	// Truck service bay kit v2 (September 22, 2026, round 5; FREQUENCY-owned original authored through the
	// Blender MCP): library/blender/build_yard_service_bay_v2.py, job blender-freq-yard-service-bay-v2-20260922215545.
	// Two covered stations under steel shelters: TIRE & AIR (changer with a mounted wheel, inflation cage,
	// tire rack, belt-drive compressor, hose reel) and LUBE & OIL (four-reel lube bank, bulk oil tanks with
	// pumps and gauges, waste-oil drain, drum spill pallet). v1's giant clock-face gauge is gone.
	const TCHAR* const ServiceBayTirePath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-service-bay-v2-20260922215545/FreqServiceTireStationV2.FreqServiceTireStationV2");
	const TCHAR* const ServiceBayOilPath = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-yard-service-bay-v2-20260922215545/FreqServiceLubeStationV2.FreqServiceLubeStationV2");
	const TCHAR* const HoseTubeMeshPath = TEXT("/Engine/BasicShapes/Cylinder.Cylinder");
	// Kit finishes (the PBR master per slot suffix) live in FreqKitFinish.cpp, shared with the forklift
	// machine and the pallet stock.

	/** Seat a mesh on the grade by its bounds at a 2D centre with a yaw (like the harbor's props). */
	FTransform SeatOnGrade(const UStaticMesh* Mesh, const FVector2D& Center, double GradeZ, double YawDeg)
	{
		const FRotator Rotation(0.0, YawDeg, 0.0);
		if (!Mesh) return FTransform(Rotation, FVector(Center, GradeZ));
		const FBox Placed = Mesh->GetBounds().GetBox().TransformBy(FTransform(Rotation));
		return FTransform(Rotation, FVector(Center.X - Placed.GetCenter().X, Center.Y - Placed.GetCenter().Y, GradeZ - Placed.Min.Z));
	}

	/** Fence panel: origin at the left post base, panel along local +X. */
	FTransform PanelAt(const FVector2D& Start, const FVector2D& Direction, double GradeZ)
	{
		const double Yaw = FMath::RadiansToDegrees(FMath::Atan2(Direction.Y, Direction.X));
		return FTransform(FRotator(0.0, Yaw, 0.0), FVector(Start, GradeZ));
	}

	TSharedRef<FJsonObject> ActorState(const TCHAR* ActorId, const TCHAR* Role, const TCHAR* JobId,
		const FString& State, const FString& Description, const FString& Reason)
	{
		TSharedRef<FJsonObject> Snapshot = MakeShared<FJsonObject>();
		Snapshot->SetStringField(TEXT("actorId"), ActorId);
		Snapshot->SetStringField(TEXT("role"), Role);
		Snapshot->SetStringField(TEXT("jobId"), JobId);
		Snapshot->SetStringField(TEXT("state"), State);
		Snapshot->SetStringField(TEXT("description"), Description.Left(240));
		if (Reason.IsEmpty()) Snapshot->SetField(TEXT("reason"), MakeShared<FJsonValueNull>());
		else Snapshot->SetStringField(TEXT("reason"), Reason.Left(240));
		return Snapshot;
	}

	void SetPoint(TSharedRef<FJsonObject> Snapshot, const TCHAR* Field, const FVector& Value)
	{
		Snapshot->SetArrayField(Field, {MakeShared<FJsonValueNumber>(Value.X), MakeShared<FJsonValueNumber>(Value.Y), MakeShared<FJsonValueNumber>(Value.Z)});
	}

	void SetNull(TSharedRef<FJsonObject> Snapshot, const TCHAR* Field) { Snapshot->SetField(Field, MakeShared<FJsonValueNull>()); }

	TArray<TSharedPtr<FJsonValue>> Identities(const TArray<FString>& Ids)
	{
		TArray<TSharedPtr<FJsonValue>> Values;
		for (const FString& Id : Ids) Values.Add(MakeShared<FJsonValueString>(Id));
		return Values;
	}

	FString CargoKindName(FFreqPalletStock::ECargoKind Kind)
	{
		switch (Kind)
		{
		case FFreqPalletStock::ECargoKind::BerthSupplies: return TEXT("sandbag pallets");
		case FFreqPalletStock::ECargoKind::SurveyEquipment: return TEXT("survey equipment cases");
		case FFreqPalletStock::ECargoKind::Totes: return TEXT("IBC totes");
		default: return TEXT("maintenance drums");
		}
	}

	const TCHAR* SemiStationJobId(int32 StationIndex)
	{
		static const TCHAR* const Ids[] = { TEXT("warehouse_loading"), TEXT("warehouse_loading_two"), TEXT("warehouse_loading_three"), TEXT("warehouse_loading_four") };
		return Ids[FMath::Clamp(StationIndex, 0, 3)];
	}
	const TCHAR* LoaderJobId(int32 StationIndex)
	{
		static const TCHAR* const Ids[] = { TEXT("warehouse_loader"), TEXT("warehouse_loader_two"), TEXT("warehouse_loader_three"), TEXT("warehouse_loader_four") };
		return Ids[FMath::Clamp(StationIndex, 0, 3)];
	}
	const TCHAR* SemiDisplayName(int32 StationIndex)
	{
		static const TCHAR* const Names[] = { TEXT("Terminal semi one"), TEXT("Terminal semi two"), TEXT("Terminal semi three"), TEXT("Terminal semi four") };
		return Names[FMath::Clamp(StationIndex, 0, 3)];
	}
	/** Truck service bay stations (round 5): centres and the points their hoses leave from. Anchors are in
	 *  the station's own frame about its bounds centre (the air hose's inflator hanging from the reel on
	 *  the front-right post; the gear-oil reel of the lube bank, whose hose runs forward over the pad clear
	 *  of the bulk tanks), Z above grade. */
	FVector2D EastAirStationCenter() { return FVector2D(AFrequencyHarborSiteActor::EastServiceBayEquipX, AFrequencyHarborSiteActor::EastServiceBayStopY + 380.0); }
	FVector2D EastOilStationCenter() { return FVector2D(AFrequencyHarborSiteActor::EastServiceBayEquipX, AFrequencyHarborSiteActor::EastServiceBayStopY - 355.0); }
	FVector2D WestAirStationCenter() { return FVector2D(AFrequencyHarborSiteActor::WestServiceBayEquipX, AFrequencyHarborSiteActor::WestServiceBayStopY - 375.0); }
	FVector2D WestOilStationCenter() { return FVector2D(AFrequencyHarborSiteActor::WestServiceBayEquipX, AFrequencyHarborSiteActor::WestServiceBayStopY + 360.0); }
	const FVector AirReelAnchorLocal(283.0, -133.5, 114.0);
	const FVector OilReelAnchorLocal(50.0, 101.5, 227.0);
	FVector StationAnchor(const FVector2D& Center, double YawDeg, const FVector& Local, double GradeZ)
	{
		const FVector Turned = FRotator(0.0, YawDeg, 0.0).RotateVector(FVector(Local.X, Local.Y, 0.0));
		return FVector(Center.X + Turned.X, Center.Y + Turned.Y, GradeZ + Local.Z);
	}
	/** Depot dispenser nozzle spouts on the lane side of each island. The v3 island kit
	 *  (library/blender/build_yard_fuel_depot_v3.py) stands its dispensers at +-170 cm along the island
	 *  and holsters each nozzle 30 cm further along the kit's +X (world +X on the east island, yaw 0;
	 *  world +Y on the west island, yaw 90), 34 cm off the centre line, its spout tip 40 cm off it and
	 *  111 cm above grade. The laid hose ends on that spout. Aimed at the dispenser centre, 34 cm off and
	 *  134 cm up, it ended in mid-air against the dispenser door 30 cm short of the nozzle (live,
	 *  2026-09-29T02:01:14Z, west depot, dispenser A: the project owner's "disconnected line with a gap"). */
	void DepotNozzles(bool bEast, double GradeZ, FVector& OutA, FVector& OutB)
	{
		constexpr double DispenserAlongCm = 170.0, NozzleAlongCm = 30.0, SpoutOffCentreCm = 40.0, SpoutHeightCm = 111.0;
		if (bEast)
		{
			const double Y = AFrequencyHarborSiteActor::FuelRoadY + 245.0 - SpoutOffCentreCm;
			OutA = FVector(AFrequencyHarborSiteActor::EastFuelStationX - DispenserAlongCm + NozzleAlongCm, Y, GradeZ + SpoutHeightCm);
			OutB = FVector(AFrequencyHarborSiteActor::EastFuelStationX + DispenserAlongCm + NozzleAlongCm, Y, GradeZ + SpoutHeightCm);
		}
		else
		{
			const double X = AFrequencyHarborSiteActor::WestFuelStationX + 245.0 - SpoutOffCentreCm;
			OutA = FVector(X, AFrequencyHarborSiteActor::WestFuelStationY - DispenserAlongCm + NozzleAlongCm, GradeZ + SpoutHeightCm);
			OutB = FVector(X, AFrequencyHarborSiteActor::WestFuelStationY + DispenserAlongCm + NozzleAlongCm, GradeZ + SpoutHeightCm);
		}
	}
	/** Builds a closed driving plan and measures the distance along it to each stop as the legs are added. */
	struct FPlanBuilder
	{
		TArray<FFreqServiceTruckRoute::FPlanLeg> Legs;
		double Distance = 0.0;
		FPlanBuilder& Line(double Cm, bool bReverse = false)
		{
			FFreqServiceTruckRoute::FPlanLeg Leg; Leg.LineCm = Cm; Leg.bReverse = bReverse; Legs.Add(Leg);
			Distance += Cm;
			return *this;
		}
		FPlanBuilder& Arc(double Deg, double RadiusCm, bool bReverse = false)
		{
			FFreqServiceTruckRoute::FPlanLeg Leg; Leg.ArcDeg = Deg; Leg.RadiusCm = RadiusCm; Leg.bReverse = bReverse; Legs.Add(Leg);
			Distance += RadiusCm * FMath::DegreesToRadians(FMath::Abs(Deg));
			return *this;
		}
	};
	/** The station's kit offsets (island and tank stand off the canopy centre along the kit's +Y) turned
	 *  through the station's yaw; the truck under the canopy faces the kit's -X turned the same way. */
	FVector2D StationOffset(double YawDeg, const FVector2D& KitOffset)
	{
		const double R = FMath::DegreesToRadians(YawDeg);
		return FVector2D(KitOffset.X * FMath::Cos(R) - KitOffset.Y * FMath::Sin(R), KitOffset.X * FMath::Sin(R) + KitOffset.Y * FMath::Cos(R));
	}
}

UInstancedStaticMeshComponent* AFrequencyHarborSiteActor::YardProps(const FString& Name, const TCHAR* MeshPath, bool bBlocking)
{
	UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, MeshPath);
	if (!Mesh || !SupplyHubRoot)
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ fleet assignments: prop mesh unavailable for %s (%s)"), *Name, MeshPath);
		return nullptr;
	}
	UInstancedStaticMeshComponent* Component = NewObject<UInstancedStaticMeshComponent>(this, FName(*Name), RF_Transient);
	Component->SetMobility(EComponentMobility::Movable);
	Component->SetupAttachment(SupplyHubRoot);
	Component->SetStaticMesh(Mesh);
	if (bBlocking)
	{
		Component->SetCollisionProfileName(TEXT("BlockAll"));
		Component->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Component->SetCollisionObjectType(ECC_WorldStatic);
	}
	else
	{
		Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	}
	Component->SetGenerateOverlapEvents(false);
	Component->SetCastShadow(true);
	AddInstanceComponent(Component);
	Component->RegisterComponent();
	YardPropInstances.Add(Component);
	return Component;
}

void AFrequencyHarborSiteActor::EnsureSupplyHub()
{
	if (SupplyHubRoot || !BerthFrame || !GetWorld()) return;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	SupplyHubRoot = NewObject<USceneComponent>(this, TEXT("SupplyHubRoot"), RF_Transient);
	SupplyHubRoot->SetMobility(EComponentMobility::Movable);
	SupplyHubRoot->SetupAttachment(BerthFrame);
	SupplyHubRoot->RegisterComponent();

	UInstancedStaticMeshComponent* Panels = YardProps(TEXT("SupplyHubFencePanels"),
		*FString::Printf(TEXT("%s/FreqYardFencePanelV1.FreqYardFencePanelV1"), YardFenceKitStagingRoot), true);
	UInstancedStaticMeshComponent* Gates = YardProps(TEXT("SupplyHubSlidingGates"),
		*FString::Printf(TEXT("%s/FreqYardSlidingGateV1.FreqYardSlidingGateV1"), YardFenceKitStagingRoot), true);
	UInstancedStaticMeshComponent* Posts = YardProps(TEXT("SupplyHubGatePosts"),
		*FString::Printf(TEXT("%s/FreqYardGatePostV1.FreqYardGatePostV1"), YardFenceKitStagingRoot), true);
	HubFenceCount = HubGateCount = 0;
	if (!Panels || !Gates || !Posts)
	{
		UE_LOG(LogTemp, Error, TEXT("FREQ supply hub: staged fence kit missing under %s; no compound built"), YardFenceKitStagingRoot);
		return;
	}
	// Fence runs (start point, direction, length). Each side is a whole number of 3 m panels; the
	// gate openings are 12 m: south and north centred on HubEndGateCenterX, east on
	// HubSideGateCenterY and west on HubWestGateCenterY (the September 22 tote gate).
	struct FRun { FVector2D Start; FVector2D Direction; double Length; };
	const double EndGateMin = HubEndGateCenterX - HubGateHalfWidthCm, EndGateMax = HubEndGateCenterX + HubGateHalfWidthCm;
	const double SideGateMin = HubSideGateCenterY - HubGateHalfWidthCm, SideGateMax = HubSideGateCenterY + HubGateHalfWidthCm;
	const double WestGateMin = HubWestGateCenterY - HubGateHalfWidthCm, WestGateMax = HubWestGateCenterY + HubGateHalfWidthCm;
	const FRun Runs[] = {
		{ FVector2D(HubMinX, HubMinY), FVector2D(1, 0), EndGateMin - HubMinX },         // south, west of the gate
		{ FVector2D(EndGateMax, HubMinY), FVector2D(1, 0), HubMaxX - EndGateMax },     // south, east of the gate
		{ FVector2D(HubMinX, HubMaxY), FVector2D(1, 0), EndGateMin - HubMinX },         // north, west of the gate
		{ FVector2D(EndGateMax, HubMaxY), FVector2D(1, 0), HubMaxX - EndGateMax },     // north, east of the gate
		{ FVector2D(HubMaxX, HubMinY), FVector2D(0, 1), SideGateMin - HubMinY },        // east, south of the gate
		{ FVector2D(HubMaxX, SideGateMax), FVector2D(0, 1), HubMaxY - SideGateMax },    // east, north of the gate
		{ FVector2D(HubMinX, HubMinY), FVector2D(0, 1), WestGateMin - HubMinY },        // west, south of the gate
		{ FVector2D(HubMinX, WestGateMax), FVector2D(0, 1), HubMaxY - WestGateMax },    // west, north of the gate (September 22 tote gate)
	};
	for (const FRun& Run : Runs)
	{
		const int32 Count = FMath::RoundToInt(Run.Length / FencePanelLengthCm);
		for (int32 Index = 0; Index < Count; ++Index)
		{
			Panels->AddInstance(PanelAt(Run.Start + Run.Direction * (Index * FencePanelLengthCm), Run.Direction, GradeZ), true);
			++HubFenceCount;
		}
	}
	// Sliding gate leaves shown open: the leaf's leading end at one edge of the opening, the leaf
	// retracted along the fence line outside it (the south leaf westward, the north leaf eastward,
	// the east and west leaves southward). The leaf mesh runs along local -X from its leading end; the post's roller arm
	// reaches outward from the compound.
	struct FGate { FVector2D LeadingEnd; double LeafYaw; FVector2D PostA; FVector2D PostB; double PostYaw; };
	const FGate GateSpecs[] = {
		{ FVector2D(EndGateMin, HubMinY - GateTrackOffsetCm), 0.0, FVector2D(EndGateMin, HubMinY), FVector2D(EndGateMax, HubMinY), 180.0 },
		{ FVector2D(HubMaxX + GateTrackOffsetCm, SideGateMin), 90.0, FVector2D(HubMaxX, SideGateMin), FVector2D(HubMaxX, SideGateMax), -90.0 },
		// The north leaf retracts eastward since September 22: retracted westward it lay across
		// x 700..1900 on y 8025, through the north tote row (pallets at (800, 7900) and (800, 8140)).
		{ FVector2D(EndGateMax, HubMaxY + GateTrackOffsetCm), 180.0, FVector2D(EndGateMin, HubMaxY), FVector2D(EndGateMax, HubMaxY), 0.0 },
		// West gate (September 22): the leaf retracts southward along the west fence line outside
		// the compound; the posts' roller arms reach west.
		{ FVector2D(HubMinX - GateTrackOffsetCm, WestGateMin), 90.0, FVector2D(HubMinX, WestGateMin), FVector2D(HubMinX, WestGateMax), 90.0 },
	};
	for (const FGate& Gate : GateSpecs)
	{
		Gates->AddInstance(FTransform(FRotator(0.0, Gate.LeafYaw, 0.0), FVector(Gate.LeadingEnd, GradeZ)), true);
		Posts->AddInstance(FTransform(FRotator(0.0, Gate.PostYaw, 0.0), FVector(Gate.PostA, GradeZ)), true);
		Posts->AddInstance(FTransform(FRotator(0.0, Gate.PostYaw, 0.0), FVector(Gate.PostB, GradeZ)), true);
		++HubGateCount;
	}
	UE_LOG(LogTemp, Display, TEXT("FREQ supply hub: compound x=%.0f..%.0f y=%.0f..%.0f fence_panels=%d sliding_gates=%d (12 m, open) gate_posts=%d collision=blocking"),
		HubMinX, HubMaxX, HubMinY, HubMaxY, HubFenceCount, HubGateCount, Posts->GetInstanceCount());
}

void AFrequencyHarborSiteActor::ApplyKitFinish(UMeshComponent* Component)
{
	// The Foundry import builds each FBX material as a legacy Phong instance with one flat colour, which
	// read as a cartoon on the project owner's tours. Each slot gets the project's PBR master (the same one the
	// crane shell and the vehicles use) with the slot's colour, world-position wear, roughness and metal.
	if (!Component) return;
	const int32 Finished = FreqKitFinish::Apply(Component);
	UE_LOG(LogTemp, Display, TEXT("FREQ kit finish: %s slots=%d pbr=%d (emissive slots keep their import)"), *Component->GetName(), Component->GetNumMaterials(), Finished);
}

void AFrequencyHarborSiteActor::EnsureFuelStation()
{
	if (FuelStationCount > 0 || !SupplyHubRoot) return;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	UInstancedStaticMeshComponent* Island = YardProps(TEXT("FuelStationIsland"),
		*FString::Printf(TEXT("%s/FreqFuelIslandV3.FreqFuelIslandV3"), YardFuelStationStagingRoot), true);
	UInstancedStaticMeshComponent* Canopy = YardProps(TEXT("FuelStationCanopy"),
		*FString::Printf(TEXT("%s/FreqFuelCanopyV3.FreqFuelCanopyV3"), YardFuelStationStagingRoot), true);
	UInstancedStaticMeshComponent* Tank = YardProps(TEXT("FuelStationTank"),
		*FString::Printf(TEXT("%s/FreqFuelTankV3.FreqFuelTankV3"), YardFuelStationStagingRoot), true);
	if (!Island || !Canopy || !Tank)
	{
		UE_LOG(LogTemp, Error, TEXT("FREQ fuel depot: staged v3 kit missing under %s; no depot built"), YardFuelStationStagingRoot);
		return;
	}
	for (UInstancedStaticMeshComponent* Component : { Island, Canopy, Tank })
	{
		Component->bNeverDistanceCull = true;
		Component->bAllowCullDistanceVolume = false;
		Component->SetCullDistance(0.f);
		ApplyKitFinish(Component);
	}
	// Each depot: the canopy over a drive-through lane (columns 4.2 m either side along the lane and
	// 3.9 m across it, 5.6 m clear under the soffit for a 3.9 m truck), the dispenser island 2.45 m to
	// the lane's side (the parked truck's body passes 45 cm from its nosing), and the bunded bulk tank
	// beyond the island, ladder side toward the lane. East: lane along x on the fuel road, truck facing
	// west. West (moved September 22 for the drive-through loop): lane along y on x -7000 at y 5500,
	// island and tank to the east; the loop passes it heading south.
	struct FDepot { const TCHAR* Name; FVector2D Center; double LaneYawDeg; FVector2D IslandSide; double TankOffsetCm; double TankYawDeg; };
	const FDepot Depots[] = {
		{ TEXT("east"), FVector2D(EastFuelStationX, FuelRoadY), 0.0, FVector2D(0.0, 1.0), 1100.0, 180.0 },
		{ TEXT("west"), FVector2D(WestFuelStationX, WestFuelStationY), WestFuelStationYawDeg, FVector2D(1.0, 0.0), 1010.0, WestFuelStationYawDeg },
	};
	for (const FDepot& Depot : Depots)
	{
		const FVector2D IslandAt = Depot.Center + Depot.IslandSide * 245.0;
		const FVector2D TankAt = Depot.Center + Depot.IslandSide * Depot.TankOffsetCm;
		Canopy->AddInstance(SeatOnGrade(Canopy->GetStaticMesh(), Depot.Center, GradeZ, Depot.LaneYawDeg), true);
		Island->AddInstance(SeatOnGrade(Island->GetStaticMesh(), IslandAt, GradeZ, Depot.LaneYawDeg), true);
		Tank->AddInstance(SeatOnGrade(Tank->GetStaticMesh(), TankAt, GradeZ, Depot.TankYawDeg), true);
		FuelStationCount += 3;
		UE_LOG(LogTemp, Display, TEXT("FREQ fuel depot %s (v3): canopy=(%.0f,%.0f) lane_yaw=%.0f island=(%.0f,%.0f) tank_bund=(%.0f,%.0f) clear_height_cm=560 grade_z=%.1f crane_sweep_clearance_cm=%.0f collision=blocking finish=pbr"),
			Depot.Name, Depot.Center.X, Depot.Center.Y, Depot.LaneYawDeg, IslandAt.X, IslandAt.Y, TankAt.X, TankAt.Y, GradeZ,
			FVector2D::Distance(Depot.Center, FVector2D(CraneSlewAxisX, CraneSlewAxisY)) - CraneSlewSweepRadiusCm);
	}
	for (UInstancedStaticMeshComponent* Component : { Island, Canopy, Tank })
	{
		Component->UpdateBounds();
		Component->MarkRenderStateDirty();
	}
}

void AFrequencyHarborSiteActor::EnsureYardStock()
{
	if (!SupplyHubRoot || !YardStaticStock.IsEmpty() || !GetWorld() || !GetWorld()->IsGameWorld()) return;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	// Static (non-simulating) pallet loads: the same stock the shuttles carry, stacked outside the
	// hub next to the rows and inside it. Scenery, not inventory: no machine is assigned to them.
	struct FStack { FVector2D Center; double Yaw; FFreqPalletStock::ECargoKind Kind; };
	// Every stack stands clear of the machines' zones (rows, corner turns, lanes), the truck roads
	// and the apron's masts and poles; a 90-degree yaw lays the pallet's long side across x.
	const FStack Stacks[] = {
		// outside, beyond the south rows' far ends (row tine tips reach x 802 and 4222)
		{ FVector2D(450.0, 4300.0), 90.0, FFreqPalletStock::ECargoKind::BerthSupplies },
		{ FVector2D(450.0, 4530.0), 90.0, FFreqPalletStock::ECargoKind::BerthSupplies },
		// Round 5: the four stacks that stood east of the south rows at (4600, 4300/4530) and (4800/5100,
		// 5000) occupied the pocket the east fuel truck turns in to reach the south shuttles; they stand
		// in one row inside the east ring now, north of the barrel stacks and south of the 20 ft box.
		{ FVector2D(7400.0, 6250.0), 0.0, FFreqPalletStock::ECargoKind::MaintenanceDrums },
		{ FVector2D(7700.0, 6250.0), 0.0, FFreqPalletStock::ECargoKind::SurveyEquipment },
		{ FVector2D(8000.0, 6250.0), 0.0, FFreqPalletStock::ECargoKind::SurveyEquipment },
		{ FVector2D(8300.0, 6250.0), 0.0, FFreqPalletStock::ECargoKind::BerthSupplies },
		// beyond the north rows' far ends (x 802 and 4222), south of the maintenance road
		{ FVector2D(450.0, 8400.0), 90.0, FFreqPalletStock::ECargoKind::MaintenanceDrums },
		{ FVector2D(450.0, 8630.0), 90.0, FFreqPalletStock::ECargoKind::BerthSupplies },
		// Was (4500, 8700), on the maintenance section's south line and in the truck's
		// pull-up to the north stands. It now sits east of those stands, off the route.
		{ FVector2D(5600.0, 8200.0), 90.0, FFreqPalletStock::ECargoKind::SurveyEquipment },
		// inside the hub: the west strip and the south-east pocket, clear of every lane and stand
		{ FVector2D(1600.0, 5600.0), 0.0, FFreqPalletStock::ECargoKind::BerthSupplies },
		{ FVector2D(1600.0, 5830.0), 0.0, FFreqPalletStock::ECargoKind::BerthSupplies },
		{ FVector2D(3700.0, 5600.0), 0.0, FFreqPalletStock::ECargoKind::SurveyEquipment },
		{ FVector2D(3700.0, 5830.0), 0.0, FFreqPalletStock::ECargoKind::MaintenanceDrums },
	};
	int32 Index = 0;
	for (const FStack& Stack : Stacks)
	{
		FFreqPalletStock Stock;
		const FTransform Pose(FRotator(0.0, Stack.Yaw, 0.0), FVector(Stack.Center, GradeZ + 0.2));
		if (Stock.Create(this, SupplyHubRoot, Pose, FString::Printf(TEXT("FreqYardStack_%02d"), Index), Stack.Kind, false))
			YardStaticStock.Add(MoveTemp(Stock));
		else UE_LOG(LogTemp, Warning, TEXT("FREQ yard stock: stack %d not built: %s"), Index, *Stock.GetFailureReason());
		++Index;
	}
	UE_LOG(LogTemp, Display, TEXT("FREQ yard stock: static_pallet_loads=%d (scenery; not transferable inventory)"), YardStaticStock.Num());
}

void AFrequencyHarborSiteActor::EnsureYardProps()
{
	if (!SupplyHubRoot || bYardPropsBuilt) return;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	// Reused harbor props around the compound, each clear of the machines' zones, the truck roads,
	// the gate leaves, the light masts (1800, 6550), (5400, 6550), (5600, 4100) and the utility poles
	// on y 7650 (x 1200, 3600, 6000): tarped piles and drum stacks outside beside the rows, wrapped
	// cargo west of the compound, reels and IBCs inside, a 20 ft container in the west strip, two
	// 40 ft containers east of the east rows, cones between paired corners, the sign west of it all.
	struct FProp { const TCHAR* Path; FVector2D Center; double Yaw; };
	// September 22: the hub's west side is the tote shuttles' ground now (corners at x 800 on
	// y 6450/7150, rows south and north of them, lanes into the west gate). The tarped pile that
	// stood on W2's corner moved to (-1100, 8600), the sign board to x -300 (2.5 m west of W1's
	// parked rear), and the IBC pallets that stood inside the hub as scenery are gone: every tote
	// in the harbor is inventory a machine moves.
	const FProp Props[] = {
		// Round 5: the east yard's props clear the service ring (west leg x 6300, north leg y 8200, east
		// leg x 10600) and its turns: tarped piles from (6600, 4500) and (7600, 8600), the two 40 ft
		// containers from (6200, 5800) and (6400, 8100) to the east edge, the 20 ft box into the ring.
		{ YardTarpedPilePath, FVector2D(7000.0, 5800.0), 0.0 }, { YardTarpedPilePath, FVector2D(8600.0, 9500.0), 0.0 },
		{ YardTarpedPilePath, FVector2D(-1100.0, 8600.0), 90.0 },
		{ YardPalletBarrelStackPath, FVector2D(7600.0, 5600.0), 0.0 }, { YardPalletBarrelStackPath, FVector2D(7900.0, 5600.0), 0.0 },
		// The second wrapped-cargo pocket moved west twice: 500 -> 200 on September 21 (terminal semi
		// three's tractor nose at bay 3's inner opening, x 608..962 from y 8178, passed it by 58 cm) and
		// 200 -> -800 on September 22, because the module is 3.65 m wide (x -5..360 at x 200) and its
		// east edge stood against W2's tote pallets on x 365..535, which then never settled on their
		// rails. At x -800 it stands 2.5 m west of terminal semi's tractor (x -362) and 3.3 m south of
		// the tarped pile at (-1100, 8600).
		{ YardWrappedCargoPath, FVector2D(800.0, 5000.0), 0.0 }, { YardWrappedCargoPath, FVector2D(-800.0, 8000.0), 0.0 },
		{ YardCableReelPath, FVector2D(3300.0, 7550.0), 0.0 }, { YardCableReelPath, FVector2D(3300.0, 7800.0), 0.0 },
		{ YardContainerBluePath, FVector2D(11300.0, 7000.0), 90.0 }, { YardContainerBluePath, FVector2D(11300.0, 8300.0), 90.0 },
		{ YardTrafficConePath, FVector2D(2500.0, 4750.0), 0.0 }, { YardTrafficConePath, FVector2D(2500.0, 8050.0), 0.0 },
		{ YardTrafficConePath, FVector2D(4550.0, 6800.0), 0.0 },
		// The terminal sign is an 8 m board: it stands west of the compound along the apron, well
		// clear of the south lane it blocked at the gate and of the tote shuttles' corners.
		// Round 5: the board moved from x -300 (the tote spur's turnaround pocket) to x -3300, west of the
		// crane's sweep and south of the spur.
		{ YardTerminalSignPath, FVector2D(-3300.0, 6000.0), 90.0 },
	};
	TMap<FString, UInstancedStaticMeshComponent*> ByPath;
	int32 PropCount = 0;
	for (const FProp& Prop : Props)
	{
		UInstancedStaticMeshComponent*& Component = ByPath.FindOrAdd(Prop.Path);
		if (!Component)
		{
			FString Name = FPaths::GetBaseFilename(FString(Prop.Path).Replace(TEXT("."), TEXT("/")));
			Component = YardProps(FString::Printf(TEXT("YardProp_%s"), *Name), Prop.Path, true);
			if (Component) ApplyKitFinish(Component);
		}
		if (!Component) continue;
		Component->AddInstance(SeatOnGrade(Component->GetStaticMesh(), Prop.Center, GradeZ, Prop.Yaw), true);
		++PropCount;
	}
	for (auto& Pair : ByPath)
	{
		if (!Pair.Value) continue;
		Pair.Value->bNeverDistanceCull = true;
		Pair.Value->bAllowCullDistanceVolume = false;
		Pair.Value->SetCullDistance(0.f);
		Pair.Value->UpdateBounds();
		// Rebuild the render proxy after instance adds: a game-world proxy created before the
		// instances arrived cached pre-instance bounds, which culled the whole component from the
		// main view within a band of camera yaw while collision and shadows stayed intact.
		Pair.Value->MarkRenderStateDirty();
	}

	// The single 20 ft container is a dedicated mesh, not an ISM. One-instance ISM proxies
	// kept pre-instance bounds and vanished in a yaw band (inspection yaw 90 vs 105) while
	// collision stayed. It stood in the hub's west strip until September 22, across the new west
	// gate's north lane; it now stands east of the compound between the two 40 ft containers.
	if (UStaticMesh* Iso20 = LoadObject<UStaticMesh>(nullptr, YardContainer20Path))
	{
		UStaticMeshComponent* Container = NewObject<UStaticMeshComponent>(this, TEXT("YardProp_FREQ_CargoISO20"), RF_Transient);
		Container->SetMobility(EComponentMobility::Movable);
		Container->SetupAttachment(SupplyHubRoot);
		Container->SetStaticMesh(Iso20);
		ApplyKitFinish(Container);
		Container->SetCollisionProfileName(TEXT("BlockAll"));
		Container->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Container->SetCollisionObjectType(ECC_WorldStatic);
		Container->SetGenerateOverlapEvents(false);
		Container->SetCastShadow(true);
		Container->bNeverDistanceCull = true;
		Container->bAllowCullDistanceVolume = false;
		Container->SetCullDistance(0.f);
		// Round 5: from (7000, 6900), where it stood in the service ring's north-west turn, into the ring.
		Container->SetWorldTransform(SeatOnGrade(Iso20, FVector2D(7700.0, 6800.0), GradeZ, 0.0));
		AddInstanceComponent(Container);
		Container->RegisterComponent();
		Container->UpdateBounds();
		Container->MarkRenderStateDirty();
		++PropCount;
	}
	else
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ yard props: 20 ft container mesh unavailable"));
	}

	// Maintenance zone equipment (September 22, 2026): along the zone's east and north sides,
	// outside the pad's working envelope (the machine on the pad reaches x 5431 with its blade
	// tips; its turn at the crossing sweeps 3.35 m about (4200, 9650)) and south of the pump
	// skids: three spare V9 wheels standing on their treads, two supply drums, an equipment case,
	// an air-hose reel and a cone at each west corner of the zone's entry.
	{
		struct FZoneProp { const TCHAR* Path; FVector2D Center; double Yaw; };
		const FZoneProp Zone[] = {
			{ YardSpareTirePath, FVector2D(5700.0, 9900.0), 0.0 },
			{ YardSpareTirePath, FVector2D(5850.0, 9900.0), 0.0 },
			{ YardSpareTirePath, FVector2D(6000.0, 9900.0), 0.0 },
			{ YardSupplyDrumPath, FVector2D(6250.0, 9500.0), 0.0 },
			{ YardSupplyDrumPath, FVector2D(6250.0, 9720.0), 20.0 },
			{ YardEquipmentCasePath, FVector2D(6250.0, 9920.0), 90.0 },
			{ YardCableReelPath, FVector2D(5500.0, 9950.0), 0.0 },
			{ YardTrafficConePath, FVector2D(4800.0, 9420.0), 0.0 },
			{ YardTrafficConePath, FVector2D(4800.0, 9960.0), 0.0 },
		};
		TMap<FString, UInstancedStaticMeshComponent*> ZoneMeshes;
		for (const FZoneProp& Prop : Zone)
		{
			UInstancedStaticMeshComponent*& Component = ZoneMeshes.FindOrAdd(Prop.Path);
			if (!Component)
			{
				FString Name = FPaths::GetBaseFilename(FString(Prop.Path).Replace(TEXT("."), TEXT("/")));
				Component = YardProps(FString::Printf(TEXT("MaintenanceZone_%s"), *Name), Prop.Path, true);
				if (Component) ApplyKitFinish(Component);
			}
			if (!Component || !Component->GetStaticMesh()) continue;
			Component->AddInstance(SeatOnGrade(Component->GetStaticMesh(), Prop.Center, GradeZ, Prop.Yaw), true);
			++PropCount;
		}
		for (auto& Pair : ZoneMeshes)
		{
			if (!Pair.Value) continue;
			Pair.Value->bNeverDistanceCull = true;
			Pair.Value->bAllowCullDistanceVolume = false;
			Pair.Value->SetCullDistance(0.f);
			Pair.Value->UpdateBounds();
			Pair.Value->MarkRenderStateDirty();
		}
	}

	// Truck service bays (round 5, September 22, 2026): v2 stations under their shelters, each bay on its
	// fuel truck's circuit. East: on the ring's east leg, the truck's stop at (10600, 5400) heading south,
	// the lube & oil station south and the tire & air station north of the stop's centre on the east verge
	// (x 11290), open sides west toward the truck (4 m of hose). West: on the west loop's west leg, the
	// stop at (-9700, 7650) heading north, both stations on the west verge (x -10290), open sides east.
	// The kit's open side is authored toward +Y and arrives toward -Y (the importer negates Y): yaw -90
	// turns it west, +90 east.
	{
		struct FBayProp { const TCHAR* Path; FVector2D Center; double Yaw; };
		// The lube & oil station stands at the truck's engine end, the tire & air station at its drive
		// axles: the east truck stops heading south (engine south), the west truck heading north.
		const FBayProp Bays[] = {
			{ ServiceBayTirePath, EastAirStationCenter(), -90.0 },
			{ ServiceBayOilPath, EastOilStationCenter(), -90.0 },
			{ ServiceBayTirePath, WestAirStationCenter(), 90.0 },
			{ ServiceBayOilPath, WestOilStationCenter(), 90.0 },
		};
		TMap<FString, UInstancedStaticMeshComponent*> BayMeshes;
		int32 BayStations = 0;
		for (const FBayProp& Prop : Bays)
		{
			UInstancedStaticMeshComponent*& Component = BayMeshes.FindOrAdd(Prop.Path);
			if (!Component)
			{
				FString Name = FPaths::GetBaseFilename(FString(Prop.Path).Replace(TEXT("."), TEXT("/")));
				Component = YardProps(FString::Printf(TEXT("ServiceBay_%s"), *Name), Prop.Path, true);
				if (Component) ApplyKitFinish(Component);
			}
			if (!Component || !Component->GetStaticMesh()) continue;
			Component->AddInstance(SeatOnGrade(Component->GetStaticMesh(), Prop.Center, GradeZ, Prop.Yaw), true);
			++BayStations;
			++PropCount;
		}
		for (auto& Pair : BayMeshes)
		{
			if (!Pair.Value) continue;
			Pair.Value->bNeverDistanceCull = true;
			Pair.Value->bAllowCullDistanceVolume = false;
			Pair.Value->SetCullDistance(0.f);
			Pair.Value->UpdateBounds();
			Pair.Value->MarkRenderStateDirty();
		}
		UE_LOG(LogTemp, Display, TEXT("FREQ truck service bays (v2): stations=%d east_stop=(%.0f,%.0f) east_equipment_x=%.0f west_stop=(%.0f,%.0f) west_equipment_x=%.0f collision=blocking finish=pbr"),
			BayStations, EastRingEastX, EastServiceBayStopY, EastServiceBayEquipX, WestLoopWestX, WestServiceBayStopY, WestServiceBayEquipX);
	}

	bYardPropsBuilt = true;
	RetirePropsPiercingContainers();
	UE_LOG(LogTemp, Display, TEXT("FREQ yard props: harbor_props=%d (scenery; not transferable inventory)"), PropCount);
}

void AFrequencyHarborSiteActor::RetirePropsPiercingContainers()
{
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	const FVector2D Containers[] = { FVector2D(6400.0, 8100.0), FVector2D(6200.0, 5800.0) };
	TArray<UInstancedStaticMeshComponent*> Meshes;
	GetComponents(Meshes);
	int32 Retired = 0;
	for (UInstancedStaticMeshComponent* Mesh : Meshes)
	{
		if (!Mesh || !Mesh->GetStaticMesh()) continue;
		if (Mesh->GetStaticMesh()->GetName().Contains(TEXT("Container40"))) continue;
		// A utility pole's mesh carries its 12 m wire span and a light mast its crossarm: their boxes
		// overlap a container's footprint from the air without the shaft touching it, and retiring
		// one leaves a gap in the line with wire ends in the air (September 22 measurement: pole 6
		// at (6000, 7650) stands 2.7 m from the container's west face).
		if (Mesh == PowerPoleInstances || Mesh == LightingMastInstances || Mesh == LandTerminalLightInstances) continue;
		bool bDirty = false;
		for (int32 Index = 0; Index < Mesh->GetInstanceCount(); ++Index)
		{
			const FBox World = InstanceWorldBox(Mesh, Index);
			if (!World.IsValid || World.GetCenter().Z < -1000.0) continue;
			for (const FVector2D& Center : Containers)
			{
				const bool bOverlap = World.Min.X <= Center.X + 160.0 && World.Max.X >= Center.X - 160.0
					&& World.Min.Y <= Center.Y + 640.0 && World.Max.Y >= Center.Y - 640.0
					&& World.Max.Z >= GradeZ && World.Min.Z <= GradeZ + 280.0;
				if (!bOverlap) continue;
				UE_LOG(LogTemp, Display, TEXT("FREQ yard props: %s[%d] mesh=%s pierced the container at (%.0f, %.0f); retired below the apron"),
					*Mesh->GetName(), Index, *Mesh->GetStaticMesh()->GetName(), Center.X, Center.Y);
				Mesh->UpdateInstanceTransform(Index, FTransform(FVector(0.0, 0.0, -100000.0)), true, true, true);
				++Retired;
				bDirty = true;
				break;
			}
		}
		if (bDirty) Mesh->MarkRenderStateDirty();
	}
	TArray<UStaticMeshComponent*> Singles;
	GetComponents(Singles);
	for (UStaticMeshComponent* Mesh : Singles)
	{
		if (!Mesh || Mesh->IsA<UInstancedStaticMeshComponent>() || !Mesh->GetStaticMesh()) continue;
		if (Mesh->GetStaticMesh()->GetName().Contains(TEXT("Container"))) continue;
		const FBox World = Mesh->Bounds.GetBox();
		if (!World.IsValid) continue;
		for (const FVector2D& Center : Containers)
		{
			const bool bOverlap = World.Min.X <= Center.X + 160.0 && World.Max.X >= Center.X - 160.0
				&& World.Min.Y <= Center.Y + 640.0 && World.Max.Y >= Center.Y - 640.0
				&& World.Max.Z >= GradeZ && World.Min.Z <= GradeZ + 280.0;
			if (!bOverlap) continue;
			UE_LOG(LogTemp, Display, TEXT("FREQ yard props: %s mesh=%s pierced the container at (%.0f, %.0f); retired below the apron"),
				*Mesh->GetName(), *Mesh->GetStaticMesh()->GetName(), Center.X, Center.Y);
			Mesh->SetWorldLocation(FVector(0.0, 0.0, -100000.0));
			Mesh->SetHiddenInGame(true);
			++Retired;
			break;
		}
	}
	if (Retired > 0)
		UE_LOG(LogTemp, Display, TEXT("FREQ yard props: retired %d mesh instance(s) that pierced a container"), Retired);
}

void AFrequencyHarborSiteActor::EnsureYardShuttles()
{
	if (!YardShuttles.IsEmpty() || !BerthFrame || !GetWorld() || !GetWorld()->IsGameWorld() || !ForkliftInstances) return;
	EnsureApronBearingSurface();
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	YardShuttles.SetNum(YardShuttleCount);
	int32 Built = 0;
	for (int32 Index = 0; Index < YardShuttleCount; ++Index)
	{
		const FFreqYardShuttleSpec& Spec = YardShuttleSpecs[Index];
		// The parked machine's static stand-in retires; its identity takes the shuttle job.
		if (ForkliftInstances->GetInstanceCount() > Spec.ForkliftIndex)
		{
			ForkliftInstances->UpdateInstanceTransform(Spec.ForkliftIndex, FTransform(FVector(0.0, 0.0, -100000.0)), true, true, true);
		}
		FFreqForkliftHandoff::FLayout Layout;
		Layout.NamePrefix = Spec.Prefix;
		Layout.bYardShuttle = true;
		Layout.GradeZ = GradeZ;
		Layout.FloorZ = GradeZ;
		Layout.TipWorld = FVector(Spec.GatePoint, 0.0);
		Layout.Inward = Spec.Inward;
		Layout.PivotWorld = FVector(Spec.Corner, 0.0);
		Layout.RowDirection = Spec.RowDirection;
		Layout.PalletCount = Spec.PalletCount;
		Layout.Cargo = Spec.Cargo;
		Layout.PalletRestCm = 3.0;
		// This machine's own job geometry: no two shuttles share a row depth, stand depth or turn
		// rate, so their cycles progress independently from the first pallet.
		Layout.RowFirstPalletCm = Spec.RowFirstPalletCm;
		Layout.FirstSlotCm = Spec.FirstSlotCm;
		Layout.PivotRateDegPerSec = Spec.PivotRateDegPerSec;
		if (!YardShuttles[Index].Create(this, BerthFrame, Layout))
		{
			UE_LOG(LogTemp, Error, TEXT("FREQ yard shuttle %s (forklift %d): create failed: %s"), Spec.Prefix, Spec.ForkliftIndex, *YardShuttles[Index].GetFailureReason());
			continue;
		}
		YardShuttles[Index].SetContinuous(CVarYardContinuousStorage.GetValueOnGameThread() != 0);
		++Built;
		UE_LOG(LogTemp, Display, TEXT("FREQ yard shuttle %s: forklift[%d] assigned; gate=(%.0f,%.0f) corner=(%.0f,%.0f) row_dir=(%.0f,%.0f) pallets=%d row_first=%.0f first_slot=%.0f pivot=%.1f load=%s"),
			Spec.Prefix, Spec.ForkliftIndex, Spec.GatePoint.X, Spec.GatePoint.Y, Spec.Corner.X, Spec.Corner.Y,
			Spec.RowDirection.X, Spec.RowDirection.Y, Spec.PalletCount, Spec.RowFirstPalletCm, Spec.FirstSlotCm,
			Spec.PivotRateDegPerSec, *CargoKindName(Spec.Cargo));
	}
	ForkliftInstances->MarkRenderStateDirty();
	bYardShuttlesTicking = Built > 0;
	SetActorTickEnabled(true);
	UE_LOG(LogTemp, Display, TEXT("FREQ yard shuttles: %d/%d machines built and ticking"), Built, YardShuttleCount);
}

void AFrequencyHarborSiteActor::SeatShuttleStandIns()
{
	if (bShuttleStandInsSeated || !ForkliftInstances || !ForkliftInstances->GetStaticMesh()) return;
	bShuttleStandInsSeated = true;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	const FBox Bounds = ForkliftInstances->GetStaticMesh()->GetBounds().GetBox();
	const double ForkYawLocal = ForkliftForkYawFromBounds(Bounds);
	for (const FFreqYardShuttleSpec& Spec : YardShuttleSpecs)
	{
		// The tote shuttles (10, 11) use identities beyond the level's parked machines: the editor
		// world seats an extra stand-in for each so both worlds show the same eight parked shuttles
		// (padding instances stay below the apron until a later seat moves them).
		if (GetWorld() && !GetWorld()->IsGameWorld())
			while (ForkliftInstances->GetInstanceCount() <= Spec.ForkliftIndex && Spec.ForkliftIndex < LandsideForkliftCount)
				ForkliftInstances->AddInstance(FTransform(FVector(0.0, 0.0, -100000.0)), true);
		if (ForkliftInstances->GetInstanceCount() <= Spec.ForkliftIndex) continue;
		// Blades toward the supply row, the stand-in occupying exactly the kinematic machine's start
		// footprint: the machine's rear stands 248.5 cm behind the corner (root 78.5 cm short of it,
		// body 170 cm long), so the rotated bounds' rear face is seated there. Two corners 700 cm
		// apart facing away from each other then leave 203 cm between the parked machines.
		const double Heading = FMath::RadiansToDegrees(FMath::Atan2(Spec.RowDirection.Y, Spec.RowDirection.X));
		const FRotator Rotation(0.0, Heading - ForkYawLocal, 0.0);
		const FBox Rotated = Bounds.TransformBy(FTransform(Rotation));
		const FVector2D Row(Spec.RowDirection.X, Spec.RowDirection.Y);
		const double RearExtent = FMath::Max(-FVector2D::DotProduct(FVector2D(Rotated.Min.X, Rotated.Min.Y) - FVector2D(Rotated.GetCenter().X, Rotated.GetCenter().Y), Row),
			-FVector2D::DotProduct(FVector2D(Rotated.Max.X, Rotated.Max.Y) - FVector2D(Rotated.GetCenter().X, Rotated.GetCenter().Y), Row));
		const FVector2D Center = Spec.Corner - Row * (248.5 - RearExtent);
		const FVector Location(Center.X - Rotated.GetCenter().X, Center.Y - Rotated.GetCenter().Y, GradeZ - Rotated.Min.Z);
		ForkliftInstances->UpdateInstanceTransform(Spec.ForkliftIndex, FTransform(Rotation, Location), true, false, true);
	}
	ForkliftInstances->MarkRenderStateDirty();
	UE_LOG(LogTemp, Display, TEXT("FREQ yard shuttles: %d parked stand-ins seated at their route corners (blades toward their supply rows)"), YardShuttleCount);
}

int32 AFrequencyHarborSiteActor::GetHubFenceInstanceCount() const { return HubFenceCount; }
int32 AFrequencyHarborSiteActor::GetHubGateInstanceCount() const { return HubGateCount; }
int32 AFrequencyHarborSiteActor::GetFuelStationInstanceCount() const { return FuelStationCount; }

TSharedRef<FJsonObject> AFrequencyHarborSiteActor::MakeForkliftActorState(int32 ForkliftIndex) const
{
	const FString ActorId = FString::Printf(TEXT("forklift_%d"), ForkliftIndex);
	auto Position = [&](TSharedRef<FJsonObject> Snapshot, const FVector* Location, double Heading, double Speed)
	{
		if (Location) { SetPoint(Snapshot, TEXT("positionCm"), *Location); Snapshot->SetNumberField(TEXT("headingDeg"), Heading); Snapshot->SetNumberField(TEXT("speedCmPerSec"), Speed); }
		else { SetNull(Snapshot, TEXT("positionCm")); SetNull(Snapshot, TEXT("headingDeg")); SetNull(Snapshot, TEXT("speedCmPerSec")); }
		SetNull(Snapshot, TEXT("targetCm"));
	};
	// A continuous hub forklift's record in parts, so that its status always fits whole (FFreqForkliftHandoff::ComposeHubRecord).
	struct FHubRecord { FString Name, Cargo, Pass, PassWhileParked, Progress, Counts; };
	auto HandoffState = [&](const FFreqForkliftHandoff& Job, const TCHAR* JobId, const FString& What, bool bAwaitingService,
		const FHubRecord* Hub) -> TSharedRef<FJsonObject>
	{
		using S = FFreqForkliftHandoff::EStage;
		const S Stage = Job.GetStage();
		FString State, Reason, Description;
		switch (Stage)
		{
		case S::Create: State = TEXT("unavailable"); Reason = Job.GetFailureReason().IsEmpty() ? TEXT("The machine has not been built") : Job.GetFailureReason(); break;
		case S::SettleSource: State = TEXT("waiting"); Reason = Job.IsStartHeld() ? Job.GetStartHoldReason() : TEXT("Supplies settling on their source stands"); break;
		// A continuous shuttle's Done is a stop between trips for a refuel or service brought to it, never the end.
		case S::Done: if (Job.IsOnBreak()) { State = TEXT("waiting"); Reason = FString::Printf(TEXT("Parked at its stand for %s"), *Job.GetBreakReason()); }
			else State = TEXT("complete"); break;
		case S::Blocked: State = TEXT("blocked"); Reason = Job.GetFailureReason(); break;
		case S::Engage: case S::Lift: case S::Deposit: case S::Release: case S::Withdraw: State = TEXT("working"); break;
		case S::ServicePad: State = TEXT("working"); break;
		case S::ServiceTurn: if (Job.IsTripHeld()) { State = TEXT("waiting"); Reason = Job.GetTripHoldReason(); break; } [[fallthrough]];
		default: State = Job.GetYieldSeconds() > 0.0 ? TEXT("waiting") : TEXT("moving"); if (Job.GetYieldSeconds() > 0.0) Reason = Job.GetYieldReason(); break;
		}
		// The survey contract: a complete actor is at rest. A handoff enters Done inside the tick of its final
		// move, so a sample taken in that frame is not yet at rest. It is published as working, with its real
		// measured speed, until the motion has stopped; nothing is zeroed to hide it (September 30: N1 was
		// published complete at 5.76 cm/s, the application rejected the record and the run froze behind it).
		const bool bComingToRest = State == TEXT("complete") && !Job.IsAtRest();
		if (bComingToRest) State = TEXT("working");
		// What the machine is doing now: the last part of every record.
		FString Status;
		bool bServiceTrip = false, bParked = false;
		if (bComingToRest) Status = TEXT("coming to rest");
		// A post-shift service trip is its own physical job: to the pad, on it, and back to the stand.
		else if (Job.IsOnServiceTrip())
		{
			bServiceTrip = true;
			Status = FString::Printf(TEXT("%s at the %s, %s; %s"),
				Job.IsContinuous() ? TEXT("service between storage cycles") : TEXT("post-shift service"), *Job.GetServicePadName(),
				Stage == S::ServicePad ? TEXT("on the pad being serviced by the maintenance truck")
				: Job.IsServiceTripReturning() ? TEXT("serviced, returning to its stand") : TEXT("driving to the pad"), Job.GetStageName());
		}
		else if (Stage == S::Done && Job.IsOnBreak())
		{
			bParked = true;
			Status = FString::Printf(TEXT("parked at its stand for %s"), *Job.GetBreakReason());
		}
		else if (Job.HasCompletedServiceTrip()) Status = FString::Printf(TEXT("done, serviced at the %s and parked"), *Job.GetServicePadName());
		else if (Stage == S::Done && bAwaitingService) Status = TEXT("done, parked on its stand awaiting its post-shift service at the maintenance zone");
		else Status = Job.GetStageName();
		// A continuous hub forklift keeps its delivery history in every record: on its storage route, parked for a refuel,
		// and on a service trip (2026-11-13: the trip's record left both counts out, and a west shuttle's refuel record was
		// cut off at the 240-character limit). Parked, its pass is named in a few words; on a service trip it has no pass or
		// pallet to name.
		if (Hub)
			Description = FFreqForkliftHandoff::ComposeHubRecord(ForkliftIndex, Hub->Name, Hub->Cargo,
				bServiceTrip ? FString() : bParked ? Hub->PassWhileParked : Hub->Pass, bServiceTrip ? FString() : Hub->Progress, Hub->Counts, Status);
		else if (bServiceTrip) Description = FString::Printf(TEXT("Forklift %d: %s"), ForkliftIndex, *Status);
		else Description = FString::Printf(TEXT("Forklift %d: %s; %s"), ForkliftIndex, *What, *Status);
		TSharedRef<FJsonObject> Snapshot = ActorState(*ActorId, TEXT("forklift"), JobId, State, Description, Reason);
		const USceneComponent* Root = Job.GetMachine().GetRoot();
		FVector Location = Root ? Root->GetComponentLocation() : FVector::ZeroVector;
		FVector Heading = Root ? -Root->GetComponentTransform().GetRotation().GetAxisX() : FVector::ForwardVector;
		// A complete actor was verified at rest above (below the 0.001 cm/s measurement resolution), so its
		// speed is recorded as zero; every other state records the speed actually measured.
		Position(Snapshot, Root ? &Location : nullptr, FMath::RadiansToDegrees(FMath::Atan2(Heading.Y, Heading.X)),
			State == TEXT("complete") ? 0.0 : Job.GetDriveSpeedCmPerSec());
		// Actual root motion is measured over the full engine tick. A turn has no
		// travel destination; its position and any axle-pivot root motion remain recorded.
		const TOptional<FVector> Target = Job.GetTravelTargetWorld();
		if (State == TEXT("moving") && Target.IsSet()) SetPoint(Snapshot, TEXT("targetCm"), Target.GetValue());
		else if (State == TEXT("moving")) State = TEXT("working");
		Snapshot->SetStringField(TEXT("state"), State);
		TArray<FString> Loads, Delivered;
		const bool bCarrying = Stage == S::Lift || Stage == S::CarryUp || Stage == S::CarryBack
			|| Stage == S::PivotToLane || Stage == S::Deposit || Stage == S::SideReturn || Stage == S::LanePivot;
		if (bCarrying && Job.GetPalletBody()) Loads.Add(Job.GetPalletBody()->GetName());
		Delivered = Job.GetDeliveredPalletIds();
		Snapshot->SetArrayField(TEXT("loadIds"), Identities(Loads));
		Snapshot->SetArrayField(TEXT("completedLoadIds"), Identities(Delivered));
		return Snapshot;
	};
	for (int32 StationIndex = 0; StationIndex < SemiStations.Num(); ++StationIndex)
	{
		const FFreqSemiStation& Station = SemiStations[StationIndex];
		if (Station.LoaderForkliftIndex != ForkliftIndex) continue;
		const int32 AtStart = Station.Handoff.GetHeadStartLoads();
		return HandoffState(Station.Handoff, LoaderJobId(StationIndex), AtStart > 0
			? FString::Printf(TEXT("loading %s at doorway %d with %s; %d of %d loads aboard, %d of them before this run started"), *Station.Label,
				Station.Doorway, *CargoKindName(Station.Cargo), Station.Handoff.GetLoadsAboard(), Station.TrailerLoadCount, AtStart)
			// The loader's step words name the pallet themselves ("pallet 2 placed; forklift clearing"); the record no longer
			// repeats the number in front of them ("pallet 1: pallet 1 placed", 2026-11-08 audit).
			: FString::Printf(TEXT("loading %s at doorway %d with %s; confirmed %d of %d loads; %s"), *Station.Label,
				Station.Doorway, *CargoKindName(Station.Cargo), Station.Handoff.GetDeliveredPalletCount(), Station.TrailerLoadCount,
				Station.Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done ? TEXT("trailer loaded") : *Station.Handoff.GetLoaderStepWords()), false, nullptr);
	}
	for (int32 Index = 0; Index < YardShuttleCount && YardShuttles.IsValidIndex(Index); ++Index)
	{
		const FFreqYardShuttleSpec& Spec = YardShuttleSpecs[Index];
		if (Spec.ForkliftIndex != ForkliftIndex) continue;
		const FFreqForkliftHandoff& Job = YardShuttles[Index];
		const TCHAR* Gate = Spec.Cargo == FFreqPalletStock::ECargoKind::Totes ? TEXT(" through the west gate") : TEXT("");
		// Continuous storage: the pass (into the hub, or back to the row: last carried in, first returned), the pallet
		// of that pass, how many are set down on it, and the storage cycle.
		const FString What = !Job.IsContinuous()
			? FString::Printf(TEXT("yard shuttle %s, %s into the supply hub%s, pallet %d of %d, delivered %d"),
				Spec.Prefix + 11, *CargoKindName(Spec.Cargo), Gate, Job.GetActivePalletIndex() + 1, Job.GetPalletCount(), Job.GetDeliveredPalletCount())
			: FString::Printf(TEXT("yard shuttle %s, %s %s%s, pallet %d of %d, set down %d, storage cycle %d; %d hub deliveries this run, %d resting on its hub stands"),
				Spec.Prefix + 11, *CargoKindName(Spec.Cargo), Job.IsReturnPass() ? TEXT("back to its supply row") : TEXT("into its supply hub stands"),
				Gate, Job.IsReturnPass() ? Job.GetPalletCount() - Job.GetActivePalletIndex() : Job.GetActivePalletIndex() + 1,
				Job.GetPalletCount(), Job.GetDeliveredPalletCount(), Job.GetCompletedCycles() + 1, Job.GetHubDeliveries(), Job.GetPalletsRestingInHub());
		bool bAwaitingService = false;
		for (const FFreqServiceVisit& Visit : ServiceVisits) if (Visit.ShuttleIndex == Index && !Visit.bBegun && !Visit.bComplete) bAwaitingService = true;
		// The counters are read as they stand; a service trip or a refuel changes neither of them.
		FHubRecord Hub;
		if (Job.IsContinuous())
		{
			Hub.Name = Spec.Prefix + 11;
			Hub.Cargo = CargoKindName(Spec.Cargo);
			Hub.Pass = FString::Printf(TEXT("%s%s"), Job.IsReturnPass() ? TEXT("back to its supply row") : TEXT("into its supply hub stands"), Gate);
			Hub.PassWhileParked = Job.IsReturnPass() ? TEXT("back to its row") : TEXT("into the hub");
			Hub.Progress = FString::Printf(TEXT("pallet %d of %d, set down %d, storage cycle %d"),
				Job.IsReturnPass() ? Job.GetPalletCount() - Job.GetActivePalletIndex() : Job.GetActivePalletIndex() + 1,
				Job.GetPalletCount(), Job.GetDeliveredPalletCount(), Job.GetCompletedCycles() + 1);
			Hub.Counts = FString::Printf(TEXT("%d hub deliveries this run, %d resting on its hub stands"), Job.GetHubDeliveries(), Job.GetPalletsRestingInHub());
		}
		return HandoffState(Job, Spec.ActorId, What, bAwaitingService, Job.IsContinuous() ? &Hub : nullptr);
	}
	TSharedRef<FJsonObject> Snapshot = ActorState(*ActorId, TEXT("forklift"), TEXT("unassigned"), TEXT("unavailable"),
		FString::Printf(TEXT("Forklift %d: no assignment"), ForkliftIndex), TEXT("No job is assigned to this machine"));
	Position(Snapshot, nullptr, 0.0, 0.0);
	return Snapshot;
}

FString AFrequencyHarborSiteActor::ServiceRunDescription(const FFreqServiceRun& Run, bool bShort) const
{
	if (Run.bDutyRound)
	{
		// Duty rounds (round 5): the words follow what the truck is physically doing now: the stop it
		// works at with its hose connected, the next stop it will actually serve, or the drive home.
		using EKind = FFreqServiceRun::FStop::EKind;
		const FFreqServiceRun::FStop* Stop = Run.Stops.IsValidIndex(Run.NextStop) ? &Run.Stops[Run.NextStop] : nullptr;
		auto Name = [bShort](const FFreqServiceRun::FStop& S) { return bShort ? S.ShortLabel : S.Label; };
		auto Work = [&Run, bShort](const FFreqServiceRun::FStop& S) -> FString
		{
			switch (S.Kind)
			{
			case EKind::DepotLoad:
				return bShort ? FString::Printf(TEXT("loading diesel at %s"), *S.ShortLabel)
					: FString::Printf(TEXT("loading diesel from %s's bulk tank at the dispenser, hose connected"), *S.Label);
			case EKind::OwnService:
				return bShort ? FString::Printf(TEXT("serviced in %s"), *S.ShortLabel)
					: FString::Printf(TEXT("in %s for its own service: air line on the tires, oil line on the engine"), *S.Label);
			case EKind::TruckRefuel:
				return bShort ? FString::Printf(TEXT("refuelling %s"), *S.ShortLabel)
					: FString::Printf(TEXT("refuelling %s at its stand, hose connected"), *S.Label);
			case EKind::Inspection:
				return bShort ? FString::Printf(TEXT("inspecting %s"), *S.ShortLabel)
					: FString::Printf(TEXT("inspecting %s at its stand%s"), *S.Label, S.ReleaseShuttleIndex >= 0 ? TEXT(" before its shift") : TEXT(" (planned maintenance check)"));
			default:
				return bShort ? FString::Printf(TEXT("%s %s"), *Run.VerbIng, *S.ShortLabel)
					: FString::Printf(TEXT("%s %s, hose connected"), *Run.VerbIng, *S.Label);
			}
		};
		FString Clause;
		const bool bPad = Stop && Stop->bServicePad && Run.bStopDecided;
		const int32 VisitIndex = bPad ? CurrentServiceVisit() : -1;
		const FString VisitName = VisitIndex >= 0 ? ServiceVisits[VisitIndex].ShortName : FString(TEXT("the north shuttles"));
		if (bPad && Run.State == TEXT("working"))
			Clause = bShort ? FString::Printf(TEXT("servicing %s on the pad"), *VisitName)
				: FString::Printf(TEXT("at the service pad, servicing %s after its shift (tires, hydraulics, charge), service line connected"), *VisitName);
		else if (Run.State == TEXT("working") && Stop) Clause = Work(*Stop);
		else if (Run.State == TEXT("moving"))
		{
			const int32 Next = NextServedStop(Run);
			if (Run.Stops.IsValidIndex(Next))
				Clause = bShort ? FString::Printf(TEXT("driving to %s"), *Name(Run.Stops[Next]))
					: FString::Printf(TEXT("driving to %s (%s)"), *Name(Run.Stops[Next]), *Run.RoundName);
			else Clause = bShort ? TEXT("driving") : FString::Printf(TEXT("driving its %s"), *Run.RoundName);
		}
		else if (Run.State == TEXT("returning"))
			Clause = bShort ? FString::Printf(TEXT("returning to the %s"), *Run.HomeName)
				: FString::Printf(TEXT("driving forward back to the %s (%s)"), *Run.HomeName, *Run.RoundName);
		else if (Run.State == TEXT("blocked")) Clause = FString::Printf(TEXT("route blocked: %s"), *Run.Reason);
		else if (Run.State == TEXT("complete")) Clause = FString::Printf(TEXT("%s complete; at the %s"), *Run.RoundName, *Run.HomeName);
		else Clause = Run.Reason.IsEmpty() ? FString(TEXT("waiting")) : Run.Reason;
		return FString::Printf(TEXT("%s: %s"), *Run.DisplayName, *Clause);
	}
	// The words follow the truck's physical state: where it is, which machine it serves next or
	// now, and which stop of how many. A stop's label is the served machine's own identity.
	auto Label = [&Run, bShort](int32 Index) -> FString
	{
		if (!Run.Stops.IsValidIndex(Index)) return TEXT("its next stop");
		return bShort ? Run.Stops[Index].ShortLabel : Run.Stops[Index].Label;
	};
	const int32 Count = Run.Stops.Num();
	FString Clause;
	// The maintenance zone's pad run names the machine it serves or waits for, never "the pad".
	const bool bPadRun = Run.Stops.IsValidIndex(Run.NextStop) && Run.Stops[Run.NextStop].bServicePad;
	// The truck's own service round: at this stop the truck is the machine being worked on, so the
	// line says what is done to it, never that it is servicing the bay.
	const bool bBayRun = Run.Stops.IsValidIndex(Run.NextStop) && Run.Stops[Run.NextStop].bTruckServiceBay;
	const FString BayName = bBayRun ? (bShort ? Run.Stops[Run.NextStop].ShortLabel : Run.Stops[Run.NextStop].Label) : FString();
	const int32 VisitIndex = bPadRun ? CurrentServiceVisit() : -1;
	const FString VisitName = VisitIndex >= 0 ? ServiceVisits[VisitIndex].ShortName : FString(TEXT("the north shuttles"));
	if (bPadRun && Run.State == TEXT("working"))
		Clause = bShort ? FString::Printf(TEXT("servicing %s on the pad"), *VisitName)
			: FString::Printf(TEXT("at the service pad, servicing %s after its shift (tires, hydraulics, charge)"), *VisitName);
	else if (bPadRun && Run.State == TEXT("moving"))
		Clause = bShort ? FString::Printf(TEXT("driving to the pad for %s"), *VisitName)
			: FString::Printf(TEXT("driving to the service pad for %s"), *VisitName);
	else if (bPadRun && Run.State == TEXT("waiting"))
		Clause = bShort ? (Run.DistanceCm <= 1e-6 ? FString::Printf(TEXT("standing by for %s"), *VisitName) : FString::Printf(TEXT("at the pad, waiting for %s"), *VisitName))
			: (Run.Reason.IsEmpty() ? FString::Printf(TEXT("standing by at the maintenance zone for %s"), *VisitName) : Run.Reason);
	else if (bBayRun && Run.State == TEXT("working"))
		Clause = bShort ? FString::Printf(TEXT("in %s"), *BayName)
			: FString::Printf(TEXT("standing in %s between the tire station and the oil station: tires, air and oil"), *BayName);
	else if (bBayRun && Run.State == TEXT("moving"))
		Clause = bShort ? FString::Printf(TEXT("driving to %s"), *BayName)
			: FString::Printf(TEXT("driving from the %s to %s for its own service"), *Run.HomeName, *BayName);
	else if (bBayRun && Run.State == TEXT("waiting"))
		Clause = bShort ? TEXT("due for service") : (Run.Reason.IsEmpty() ? FString::Printf(TEXT("at the %s, due at %s"), *Run.HomeName, *BayName) : Run.Reason);
	else if (Run.State == TEXT("unavailable")) Clause = Run.Reason.IsEmpty() ? TEXT("unavailable") : Run.Reason;
	else if (Run.State == TEXT("blocked")) Clause = FString::Printf(TEXT("route blocked: %s"), *Run.Reason);
	else if (Run.State == TEXT("complete"))
	{
		const bool bBayDone = !Run.Stops.IsEmpty() && Run.Stops.Last().bTruckServiceBay;
		Clause = bShort ? (bBayDone ? TEXT("serviced; parked") : FString::Printf(TEXT("%s run complete; parked"), *Run.VerbBase))
			: bBayDone ? FString::Printf(TEXT("serviced at %s; parked at the %s"), *Run.Stops.Last().Label, *Run.HomeName)
			: FString::Printf(TEXT("%s run complete; parked at the %s"), *Run.VerbBase, *Run.HomeName);
	}
	else if (Run.State == TEXT("returning"))
	{
		const bool bBayReturn = !Run.Stops.IsEmpty() && Run.Stops.Last().bTruckServiceBay;
		FString Served;
		for (int32 Index = 0; Index < Count; ++Index) Served += (Index ? TEXT(", ") : TEXT("")) + Label(Index);
		Clause = bShort ? TEXT("backing home")
			: bBayReturn ? FString::Printf(TEXT("backing home to the %s after its service at %s"), *Run.HomeName, *Served)
			: FString::Printf(TEXT("backing home to the %s after %s %s"), *Run.HomeName, *Run.VerbIng, *Served);
	}
	else if (Run.State == TEXT("working"))
		Clause = bShort ? FString::Printf(TEXT("%s %s"), *Run.VerbIng, *Label(Run.NextStop))
			: FString::Printf(TEXT("%s %s (stop %d of %d)"), *Run.VerbIng, *Label(Run.NextStop), Run.NextStop + 1, Count);
	else if (Run.State == TEXT("moving"))
		Clause = bShort ? FString::Printf(TEXT("driving to %s %s"), *Run.VerbBase, *Label(Run.NextStop))
			: FString::Printf(TEXT("driving to %s %s (stop %d of %d)"), *Run.VerbBase, *Label(Run.NextStop), Run.NextStop + 1, Count);
	else
	{
		// Waiting: in the bay before the first stop, or beside the previous stand for the next machine.
		const bool bInBay = Run.DistanceCm <= 1e-6;
		if (bShort) Clause = FString::Printf(TEXT("waiting for %s"), *Label(Run.NextStop));
		else if (bInBay) Clause = FString::Printf(TEXT("at the %s, waiting for %s to be ready"), *Run.HomeName, *Label(Run.NextStop));
		else Clause = FString::Printf(TEXT("beside %s, waiting for %s to be ready"), *Label(FMath::Max(0, Run.NextStop - 1)), *Label(Run.NextStop));
	}
	return FString::Printf(TEXT("%s: %s"), *Run.DisplayName, *Clause);
}

TSharedRef<FJsonObject> AFrequencyHarborSiteActor::MakeTruckActorState(int32 TruckIndex) const
{
	const FFreqStaticVehicle* Vehicle = ServiceTrucks.IsValidIndex(TruckIndex) ? &ServiceTrucks[TruckIndex] : nullptr;
	const bool bAvailable = Vehicle && Vehicle->bPlaced && Vehicle->Root && Vehicle->Assembly.PartsLoaded == ServiceTruckV1PartCount;
	// Duty rounds (round 5): the truck reports the round it is driving, or its standby when none is due.
	// Older single runs (focused checks) report the first run not yet complete, else the last.
	bool bDuty = false;
	bool bAnyUsableRound = false;
	FString UnusableReason;
	for (const FFreqServiceRun& Candidate : ServiceRuns)
	{
		if (Candidate.TruckIndex != TruckIndex || !Candidate.bDutyRound) continue;
		bDuty = true;
		if (Candidate.State != TEXT("unavailable")) bAnyUsableRound = true;
		else if (UnusableReason.IsEmpty()) UnusableReason = Candidate.Reason;
	}
	const FFreqServiceRun* Run = nullptr;
	if (bDuty)
	{
		const int32 Active = GetTruckActiveRound(TruckIndex);
		if (ServiceRuns.IsValidIndex(Active)) Run = &ServiceRuns[Active];
	}
	else
	{
		for (const FFreqServiceRun& Candidate : ServiceRuns)
		{
			if (Candidate.TruckIndex != TruckIndex) continue;
			Run = &Candidate;
			if (Candidate.State != TEXT("complete")) break;
		}
	}
	// Identities are fixed per truck so the software's records stay stable whether or not this world built the rounds.
	const TCHAR* ActorId = TruckIndex == 0 ? TEXT("service_truck_fuel") : TruckIndex == 1 ? TEXT("service_truck_maintenance") : TEXT("service_truck_fuel_two");
	const FString JobId = Run && !Run->JobId.IsEmpty() ? Run->JobId
		: FString(TruckIndex == 0 ? TEXT("mobile_refuelling") : TruckIndex == 1 ? TEXT("maintenance_duty") : TEXT("mobile_refuelling_two"));
	const TCHAR* Summary = TruckIndex == 0 ? TEXT("Fuel truck: assigned east and south forklift refuelling, depot replenishment and return to the east standby berth")
		: TruckIndex == 1 ? TEXT("Maintenance truck: north road duty (pre-shift inspections, post-shift pad service, planned maintenance checks)")
		: TEXT("Fuel truck two: west loop duty from the west depot (loads, refuels terminal semi two and the tote shuttles, own service at the west bay)");
	FString State, Reason, Description;
	if (!bAvailable) { State = TEXT("unavailable"); Reason = TEXT("The complete truck is not at its home stand"); Description = Summary; }
	else if (bDuty && !Run)
	{
		if (!bAnyUsableRound) { State = TEXT("unavailable"); Reason = UnusableReason.IsEmpty() ? FString(TEXT("No duty round could be defined")) : UnusableReason; Description = Summary; }
		else { State = TEXT("waiting"); Reason = TruckStandbyText(TruckIndex, false); Description = Reason; }
	}
	else if (!Run) { State = TEXT("unavailable"); Reason = TEXT("The truck's service run is not defined in this world"); Description = Summary; }
	else { State = Run->State; Reason = Run->Reason; Description = ServiceRunDescription(*Run, false); }
	// The survey contract: a waiting, blocked or unavailable actor always names its reason.
	if ((State == TEXT("waiting") || State == TEXT("blocked") || State == TEXT("unavailable")) && Reason.IsEmpty()) Reason = Description;
	TSharedRef<FJsonObject> Snapshot = ActorState(ActorId, TEXT("service_truck"), *JobId, State, Description, Reason);
	if (bAvailable)
	{
		SetPoint(Snapshot, TEXT("positionCm"), Vehicle->Root->GetComponentLocation());
		const double FrontYaw = Run ? Run->LocalFrontYaw : FMath::RadiansToDegrees(FMath::Atan2(
			(Vehicle->Assembly.CabBounds.GetCenter() - Vehicle->Assembly.LocalBounds.GetCenter()).Y,
			(Vehicle->Assembly.CabBounds.GetCenter() - Vehicle->Assembly.LocalBounds.GetCenter()).X));
		Snapshot->SetNumberField(TEXT("headingDeg"), FRotator::NormalizeAxis(Vehicle->Root->GetComponentRotation().Yaw + FrontYaw));
		Snapshot->SetNumberField(TEXT("speedCmPerSec"), Run && (State == TEXT("moving") || State == TEXT("returning")) ? Run->MeasuredSpeedCmPerSec : 0.0);
	}
	else { SetNull(Snapshot, TEXT("positionCm")); SetNull(Snapshot, TEXT("headingDeg")); SetNull(Snapshot, TEXT("speedCmPerSec")); }
	// A moving or returning truck records where it is going: the next stop it will serve, or home.
	FTransform Target;
	FBox Footprint;
	FString PoseReason;
	double TargetDistance = -1.0;
	if (bAvailable && Run && Run->bInitialized && (State == TEXT("moving") || State == TEXT("returning")))
	{
		if (Run->bDutyRound)
		{
			const int32 Next = NextServedStop(*Run);
			TargetDistance = Run->Stops.IsValidIndex(Next) ? Run->Stops[Next].DistanceCm : Run->Route.TotalDistanceCm;
		}
		else TargetDistance = Run->bReturning ? Run->Route.TotalDistanceCm : (Run->Stops.IsValidIndex(Run->NextStop) ? Run->Stops[Run->NextStop].DistanceCm : Run->Route.StationDistanceCm);
	}
	if (TargetDistance >= 0.0 && VehicleRoutePose(*Vehicle, Run->Route, Run->LocalFrontYaw, TargetDistance, Target, Footprint, PoseReason))
		SetPoint(Snapshot, TEXT("targetCm"), Target.GetLocation());
	else
	{
		SetNull(Snapshot, TEXT("targetCm"));
		// The survey contract: a moving or returning actor always records its target. A truck whose
		// target cannot be measured this instant is not reported as moving.
		if (State == TEXT("moving") || State == TEXT("returning"))
		{
			Snapshot->SetStringField(TEXT("state"), TEXT("waiting"));
			Snapshot->SetStringField(TEXT("reason"), PoseReason.IsEmpty() ? FString(TEXT("Setting off on its round")) : PoseReason.Left(240));
			Snapshot->SetNumberField(TEXT("speedCmPerSec"), 0.0);
		}
	}
	Snapshot->SetArrayField(TEXT("loadIds"), {});
	TArray<FString> Served;
	if (Run && Run->bDutyRound)
	{
		for (const int32 Index : Run->ServedStops)
			if (Run->Stops.IsValidIndex(Index)) Served.AddUnique(Run->Stops[Index].MachineId);
	}
	else if (Run) for (int32 Index = 0; Index < Run->NextStop && Run->Stops.IsValidIndex(Index); ++Index) Served.AddUnique(Run->Stops[Index].MachineId);
	Snapshot->SetArrayField(TEXT("completedLoadIds"), Identities(Served));
	return Snapshot;
}

TSharedRef<FJsonObject> AFrequencyHarborSiteActor::MakeSemiActorState(int32 StationIndex) const
{
	static const TCHAR* const Labels[] = { TEXT("terminal_semi"), TEXT("terminal_semi_two"), TEXT("terminal_semi_three"), TEXT("terminal_semi_four") };
	const TCHAR* FallbackLabel = Labels[FMath::Clamp(StationIndex, 0, 3)];
	if (!SemiStations.IsValidIndex(StationIndex))
	{
		TSharedRef<FJsonObject> Snapshot = ActorState(FallbackLabel, TEXT("terminal_semi"),
			SemiStationJobId(StationIndex), TEXT("unavailable"), TEXT("Terminal semi station not defined"), TEXT("The station is not defined"));
		SetNull(Snapshot, TEXT("positionCm")); SetNull(Snapshot, TEXT("headingDeg")); SetNull(Snapshot, TEXT("speedCmPerSec")); SetNull(Snapshot, TEXT("targetCm"));
		Snapshot->SetArrayField(TEXT("loadIds"), {}); Snapshot->SetArrayField(TEXT("completedLoadIds"), {});
		// No station, so no pallet was weighed: the list is empty and no total is stated.
		Snapshot->SetArrayField(TEXT("palletWeightsKg"), {});
		return Snapshot;
	}
	const FFreqSemiStation& Station = SemiStations[StationIndex];
	using S = FFreqForkliftHandoff::EStage;
	const S Stage = Station.Handoff.GetStage();
	const bool bPlaced = Station.Doorway >= 0 && Station.Root;
	// A mid-work start's semi holds loads nobody confirmed in this run: they are aboard, not confirmed.
	const TCHAR* LoadWord = Station.Handoff.GetHeadStartLoads() > 0 ? TEXT("aboard") : TEXT("confirmed");
	FString State = bPlaced ? TEXT("waiting") : TEXT("unavailable");
	FString Reason = bPlaced ? FString::Printf(TEXT("Docked with the platform deployed; forklift %d is bringing the pallet"), Station.LoaderForkliftIndex)
		: (Station.PlacementBlocker.IsEmpty() ? FString(TEXT("The semi is not docked")) : Station.PlacementBlocker);
	// After the last load the semi closes up for departure (the site's Tick); its report follows the hinges.
	using H = EFreqSemiHardwareState;
	const H Hardware = Station.Hardware.State;
	const TCHAR* Closing = Hardware == H::RaisingLegs ? TEXT("closing up: folding the platform legs")
		: Hardware == H::FoldingPlatform ? TEXT("closing up: folding the platform's outer panel")
		: Hardware == H::RaisingPlatform ? TEXT("closing up: raising the platform into the doorway")
		: Hardware == H::ClosingDoors ? TEXT("closing up: closing the rear doors")
		: Hardware == H::Travel ? TEXT("loaded and closed; ready to depart") : TEXT("loading complete; awaiting dispatch");
	if (bPlaced && Stage == S::Create) { State = TEXT("unavailable"); Reason = TEXT("The loading machine has not been built"); }
	else if (bPlaced && Stage == S::Blocked) { State = TEXT("blocked"); Reason = Station.Handoff.GetFailureReason(); }
	else if (bPlaced && Stage == S::Done && Station.bClosingForDeparture && Hardware == H::Blocked)
	{
		State = TEXT("blocked");
		Closing = TEXT("closing up held");
		Reason = Station.Hardware.Blocker;
	}
	else if (bPlaced && Stage == S::Done && Station.bClosingForDeparture && Hardware != H::Travel) { State = TEXT("working"); Reason.Reset(); }
	else if (bPlaced && Stage == S::Done) { State = TEXT("complete"); Reason.Reset(); }
	else if (bPlaced) Reason = FString::Printf(TEXT("Awaiting forklift %d; stage %s; %d of %d loads %s"),
		Station.LoaderForkliftIndex, Station.Handoff.GetStageName(), Station.Handoff.GetLoadsAboard(), Station.TrailerLoadCount, LoadWord);
	TSharedRef<FJsonObject> Snapshot = ActorState(*Station.Label, TEXT("terminal_semi"), SemiStationJobId(StationIndex), State,
		FString::Printf(TEXT("%s: doorway %d, %d of %d loads %s%s; %s (%s)"), SemiDisplayName(StationIndex), Station.Doorway,
			Station.Handoff.GetLoadsAboard(), Station.TrailerLoadCount, LoadWord,
			Station.Handoff.GetHeadStartLoads() > 0 ? *FString::Printf(TEXT(", %d of them before this run started"), Station.Handoff.GetHeadStartLoads()) : TEXT(""),
			Stage == S::Done ? Closing : Stage == S::Blocked ? TEXT("loading blocked") : TEXT("awaiting loading completion"),
			*CargoKindName(Station.Cargo)), Reason);
	if (bPlaced)
	{
		SetPoint(Snapshot, TEXT("positionCm"), Station.Root->GetComponentLocation());
		Snapshot->SetNumberField(TEXT("headingDeg"), Station.Root->GetComponentRotation().Yaw);
		Snapshot->SetNumberField(TEXT("speedCmPerSec"), 0.0);
	}
	else { SetNull(Snapshot, TEXT("positionCm")); SetNull(Snapshot, TEXT("headingDeg")); SetNull(Snapshot, TEXT("speedCmPerSec")); }
	SetNull(Snapshot, TEXT("targetCm"));
	// What the trailer holds, and what was handed into it in this run (a mid-work start's loads are only the first).
	Snapshot->SetArrayField(TEXT("loadIds"), Identities(Station.Handoff.GetAboardPalletIds()));
	Snapshot->SetArrayField(TEXT("completedLoadIds"), Identities(Station.Handoff.GetDeliveredPalletIds()));
	// Simulated load weights (project owner, 2026-11-19), in kg to the gram: what this run recorded as the loader's blades
	// came clear of each pallet, in load order. A load aboard before the run began was never weighed and has no entry.
	// The total and the average are stated only once a load has been recorded: a missing weight is not a zero.
	{
		const auto ToGram = [](double Kg) { return FMath::RoundToDouble(Kg * 1000.0) / 1000.0; };
		TArray<TSharedPtr<FJsonValue>> Weights;
		for (const double Kg : Station.Handoff.GetRecordedPalletWeightsKg()) Weights.Add(MakeShared<FJsonValueNumber>(ToGram(Kg)));
		Snapshot->SetArrayField(TEXT("palletWeightsKg"), Weights);
		const TOptional<double> AverageKg = Station.Handoff.GetAveragePalletWeightKg();
		if (AverageKg.IsSet())
		{
			Snapshot->SetNumberField(TEXT("totalWeightKg"), ToGram(Station.Handoff.GetRecordedTotalWeightKg()));
			Snapshot->SetNumberField(TEXT("averagePalletWeightKg"), ToGram(AverageKg.GetValue()));
		}
	}
	return Snapshot;
}

TArray<TSharedRef<FJsonObject>> AFrequencyHarborSiteActor::GetSupportingActorStates() const
{
	// Stable order: the three trucks (fuel, fuel two, maintenance), the four semis, the ten working
	// forklifts. Seventeen from this site; the tug is added by the survey from its own owner.
	TArray<TSharedRef<FJsonObject>> States;
	States.Add(MakeTruckActorState(0));
	States.Add(MakeTruckActorState(2));
	States.Add(MakeTruckActorState(1));
	for (int32 Index = 0; Index < SemiStationCount; ++Index) States.Add(MakeSemiActorState(Index));
	for (int32 Index = 0; Index < LandsideForkliftCount; ++Index) States.Add(MakeForkliftActorState(Index));
	return States;
}

// -------------------------------------------------------------------------------------------------
// Section drones (part two step 4, project owner, 2026-11-03): two more drones overseeing the harbor, one over the loading zone
// and one over the 18-wheeler unit storage, each drawing its section from actual job states, pallet bodies and poses.
// -------------------------------------------------------------------------------------------------

namespace
{
	const FLinearColor SectionGreen(0.15f, 0.95f, 0.65f), SectionAmber(1.0f, 0.65f, 0.2f), SectionMuted(0.42f, 0.5f, 0.56f),
		SectionRed(1.0f, 0.35f, 0.3f), SectionOutline(0.11f, 0.18f, 0.21f), SectionPallet(0.86f, 0.74f, 0.42f);
	FLinearColor SectionStateColor(const FString& State)
	{
		if (State == TEXT("working") || State == TEXT("moving") || State == TEXT("returning")) return SectionGreen;
		if (State == TEXT("blocked") || State == TEXT("unavailable")) return SectionRed;
		if (State == TEXT("waiting")) return SectionAmber;
		return SectionMuted;
	}
	// Map places in whole decimetres: sub-decimetre settling is not a change in the section.
	FVector2D SectionPoint(const FVector& World) { return FVector2D(FMath::RoundToDouble(World.X / 10.0) * 10.0, FMath::RoundToDouble(World.Y / 10.0) * 10.0); }
}

void AFrequencyHarborSiteActor::EnsureSectionDrones()
{
	if (!SectionDrones.IsEmpty() || !GetWorld() || !GetWorld()->IsGameWorld()) return;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	// Loading zone: the supply hub compound with every shuttle's row and stands (from the job specs).
	FBox2D Hub(FVector2D(HubMinX, HubMinY), FVector2D(HubMaxX, HubMaxY));
	for (const FFreqYardShuttleSpec& Spec : YardShuttleSpecs)
	{
		Hub += Spec.GatePoint;
		Hub += Spec.Corner + FVector2D(Spec.RowDirection) * (Spec.RowFirstPalletCm + (Spec.PalletCount - 1) * 240.0 + 150.0);
	}
	Hub = Hub.ExpandBy(300.0);
	// 18-wheeler unit storage: the four docked semis with their trailers and the loaders' lanes to the doorways.
	FBox2D Bays(ForceInit);
	for (const FFreqSemiStation& Station : SemiStations)
	{
		if (!Station.Root || !Station.Assembly.LocalBounds.IsValid) continue;
		const FBox World = Station.Assembly.LocalBounds.TransformBy(Station.Root->GetComponentTransform());
		Bays += FVector2D(World.Min); Bays += FVector2D(World.Max);
		for (const FVector& Pallet : Station.Handoff.GetPalletLocations()) Bays += FVector2D(Pallet);
		if (const USceneComponent* Loader = Station.Handoff.GetMachine().GetRoot()) Bays += FVector2D(Loader->GetComponentLocation());
	}
	if (!Bays.bIsValid) Bays = FBox2D(FVector2D(-7000.0, 8000.0), FVector2D(1500.0, 12000.0));
	Bays = Bays.ExpandBy(400.0);
	auto Add = [&](const TCHAR* Name, const FString& Title, const FBox2D& Section, int32 Slot, TFunction<FFreqSectionSnapshot()> Source)
	{
		UFreqHarborSectionDroneComponent* Drone = NewObject<UFreqHarborSectionDroneComponent>(this, Name, RF_Transient);
		// 32 m up: above the yard's light masts, poles and roofs.
		Drone->Configure(Title, Section, GradeZ + 3200.0, Slot, MoveTemp(Source));
		AddInstanceComponent(Drone);
		Drone->RegisterComponent();
		SectionDrones.Add(Drone);
	};
	TWeakObjectPtr<AFrequencyHarborSiteActor> Self(this);
	Add(TEXT("LoadingZoneDrone"), TEXT("Loading zone drone  /  supply hub"), Hub, 0,
		[Self]() { return Self.IsValid() ? Self->MakeLoadingZoneSnapshot() : FFreqSectionSnapshot(); });
	Add(TEXT("TruckBayDrone"), TEXT("18-wheeler drone  /  loading bays"), Bays, 1,
		[Self]() { return Self.IsValid() ? Self->MakeTruckBaySnapshot() : FFreqSectionSnapshot(); });
}

FFreqSectionSnapshot AFrequencyHarborSiteActor::MakeLoadingZoneSnapshot() const
{
	using S = FFreqForkliftHandoff::EStage;
	FFreqSectionSnapshot Snapshot;
	const FBox2D Hub(FVector2D(HubMinX, HubMinY), FVector2D(HubMaxX, HubMaxY));
	Snapshot.Marks.Add({ Hub.GetCenter(), Hub.GetSize(), SectionOutline });
	// Stored means released by the blades and resting on its own hub stand (project owner, 2026-11-08), not a pallet whose
	// centre has crossed the hub's outline: a pallet on the blades is on the move. Deliveries over the run are counted
	// apart from what rests there now, so a return pass lowers the stored total without undoing a delivery.
	int32 Total = 0, Resting = 0, Deliveries = 0, Working = 0, Moving = 0, DrivingBack = 0, AtFuel = 0, AtService = 0;
	TArray<FString> Blocked;
	for (int32 Index = 0; Index < YardShuttles.Num() && Index < YardShuttleCount; ++Index)
	{
		const FFreqForkliftHandoff& Job = YardShuttles[Index];
		const FFreqYardShuttleSpec& Spec = YardShuttleSpecs[Index];
		const FString State = MakeForkliftActorState(Spec.ForkliftIndex)->GetStringField(TEXT("state"));
		FString Step;
		if (Job.GetStage() == S::Blocked) Step = FString::Printf(TEXT("blocked: %s"), *Job.GetFailureReason().Left(60));
		else if (Job.IsOnServiceTrip()) Step = TEXT("service at the maintenance pad");
		else if (Job.IsOnBreak()) Step = FString::Printf(TEXT("parked for %s"), *Job.GetBreakReason());
		else if (Job.GetStage() == S::Done) Step = TEXT("done, parked at its stand");
		else
		{
			// The job, the pallet it is handling (by the body's own name, as the software records it) and where it goes.
			const int32 Count = Job.GetPalletCount();
			const FString Handled = Job.GetHandledPalletId();
			Step = FString::Printf(TEXT("cycle %d %s, pallet %d/%d%s to %s %d, %s"), Job.GetCompletedCycles() + 1,
				Job.IsReturnPass() ? TEXT("back to row") : TEXT("into hub"),
				Job.IsReturnPass() ? Count - Job.GetActivePalletIndex() : Job.GetActivePalletIndex() + 1, Count,
				Handled.IsEmpty() ? TEXT("") : *FString::Printf(TEXT(" %s"), *Handled),
				Job.IsReturnPass() ? TEXT("row place") : TEXT("hub stand"), Job.GetActivePalletIndex() + 1, Job.GetStageName());
		}
		Step += FString::Printf(TEXT("; resting on its hub stands %d, hub deliveries %d"), Job.GetPalletsRestingInHub(), Job.GetHubDeliveries());
		Snapshot.Lines.Add({ FString::Printf(TEXT("%s  %s"), Spec.Prefix + 11, *Step), State });
		// The scanner's plain counts of what the forklifts are doing.
		if (Job.GetStage() == S::Blocked) Blocked.Add(Spec.Prefix + 11);
		else if (Job.IsOnServiceTrip()) ++AtService;
		else if (Job.IsOnBreak()) ++(Job.GetBreakReason().Contains(TEXT("refuel")) ? AtFuel : AtService);
		else if (Job.GetStage() != S::Done)
		{
			const FString Words = Job.GetYardStepWords();
			++(Words == TEXT("Driving back") || Words == TEXT("Getting ready") ? DrivingBack : Moving);
		}
		if (State == TEXT("working") || State == TEXT("moving")) ++Working;
		Total += Job.GetPalletCount();
		Resting += Job.GetPalletsRestingInHub();
		Deliveries += Job.GetHubDeliveries();
		// The map marks every pallet where it actually is (the hub's colour inside its outline); the count above does not.
		for (const FVector& Pallet : Job.GetPalletLocations())
			Snapshot.Marks.Add({ SectionPoint(Pallet), FVector2D(120.0, 100.0), Hub.IsInside(FVector2D(Pallet)) ? SectionPallet : SectionMuted });
		if (const USceneComponent* Root = Job.GetMachine().GetRoot())
			Snapshot.Marks.Add({ SectionPoint(Root->GetComponentLocation()), FVector2D(220.0, 220.0), SectionStateColor(State) });
	}
	Snapshot.Summary = FString::Printf(TEXT("%d of %d pallets resting in the hub, %d hub deliveries this run; %d of %d forklifts working"),
		Resting, Total, Deliveries, Working, YardShuttles.Num());
	FFreqScannerView& View = Snapshot.Scanner;
	View.Eyebrow = TEXT("LOADING ZONE DRONE");
	View.Title = TEXT("Supply hub");
	View.Aside = FString::Printf(TEXT("%d of %d forklifts working"), Working, YardShuttles.Num());
	View.Progress = Total > 0 ? static_cast<double>(Resting) / Total : 0.0;
	View.Sentence = FString::Printf(TEXT("%d forklift%s moving pallets"), Moving, Moving == 1 ? TEXT("") : TEXT("s"));
	if (AtFuel > 0) View.Sentence += FString::Printf(TEXT(", %d refuelling"), AtFuel);
	else if (AtService > 0) View.Sentence += FString::Printf(TEXT(", %d at service"), AtService);
	else if (DrivingBack > 0) View.Sentence += FString::Printf(TEXT(", %d driving back"), DrivingBack);
	if (!Blocked.IsEmpty()) View.Attention = FString::Printf(TEXT("Forklift %s blocked"), *FString::Join(Blocked, TEXT(", ")));
	View.Readings.Add({ FString::Printf(TEXT("%d of %d"), Resting, Total), TEXT("Pallets resting in the hub") });
	View.Readings.Add({ FString::Printf(TEXT("%d"), Deliveries), TEXT("Hub deliveries this run") });
	return Snapshot;
}

FFreqSectionSnapshot AFrequencyHarborSiteActor::MakeTruckBaySnapshot() const
{
	using S = FFreqForkliftHandoff::EStage;
	FFreqSectionSnapshot Snapshot;
	int32 Loads = 0, LoadsPlanned = 0, Ready = 0, LiveLoads = 0, LoadsAtStart = 0;
	for (int32 Index = 0; Index < SemiStations.Num(); ++Index)
	{
		const FFreqSemiStation& Station = SemiStations[Index];
		const TSharedRef<FJsonObject> Semi = MakeSemiActorState(Index);
		const FString SemiState = Semi->GetStringField(TEXT("state"));
		const int32 Confirmed = Station.Handoff.GetLoadsAboard();
		const int32 AtStart = Station.Handoff.GetHeadStartLoads();
		Loads += Confirmed;
		LoadsPlanned += Station.TrailerLoadCount;
		LiveLoads += Station.Handoff.GetLiveDeliveredCount();
		LoadsAtStart += AtStart;
		const bool bClosed = Station.bClosingForDeparture && Station.Hardware.State == EFreqSemiHardwareState::Travel;
		Ready += bClosed ? 1 : 0;
		const TCHAR* Status = bClosed ? TEXT("closed, ready to depart")
			: Station.bClosingForDeparture ? TEXT("closing up") : Station.Handoff.GetStage() == S::Blocked ? TEXT("loading blocked") : TEXT("loading");
		// The drone's record names the same pallet bodies the software records: the loads confirmed aboard, and the one the
		// forklift is handling (pallet number = the shift's load number; a placed load awaits the loader's clearance).
		const TArray<FString> Aboard = Station.Handoff.GetAboardPalletIds();
		Snapshot.Lines.Add({ FString::Printf(TEXT("%s, door %d: %d/%d loads%s, %s%s"), SemiDisplayName(Index), Station.Doorway, Confirmed,
			Station.TrailerLoadCount, AtStart > 0 ? *FString::Printf(TEXT(" (%d at start)"), AtStart) : TEXT(""), Status,
			Aboard.IsEmpty() ? TEXT("") : *FString::Printf(TEXT(" [%s]"), *FString::Join(Aboard, TEXT(", ")))), SemiState });
		const FString LoaderState = MakeForkliftActorState(Station.LoaderForkliftIndex)->GetStringField(TEXT("state"));
		const int32 PalletNumber = FMath::Min(Station.Handoff.GetLoadsAboard() + 1, Station.TrailerLoadCount);
		FString Handling = Station.Handoff.GetHandledPalletId();
		if (Station.Handoff.IsPlacedAwaitingClearance() && Station.Handoff.GetPalletBody())
			Handling = Station.Handoff.GetPalletBody()->GetName() + TEXT(" placed, loader clearing");
		Snapshot.Lines.Add({ FString::Printf(TEXT("   forklift %d: %s, %s pallet %d of %d%s"), Station.LoaderForkliftIndex, Station.Handoff.GetStageName(),
			*CargoKindName(Station.Cargo), PalletNumber, Station.TrailerLoadCount, Handling.IsEmpty() ? TEXT("") : *FString::Printf(TEXT(" (%s)"), *Handling)), LoaderState });
		const FString PanelStep = bClosed ? FString(TEXT("ready to depart")) : Station.bClosingForDeparture ? FString(TEXT("closing up"))
			: Station.Handoff.GetStage() == S::Blocked ? FString(TEXT("loading blocked")) : Station.Handoff.GetStage() == S::Done ? FString(TEXT("loaded"))
			: Station.Handoff.GetLoaderStepWords();
		FString StepWords = PanelStep;
		if (!StepWords.IsEmpty()) StepWords[0] = FChar::ToUpper(StepWords[0]);
		const TCHAR* CargoShort = Station.Cargo == FFreqPalletStock::ECargoKind::BerthSupplies ? TEXT("Sandbags")
			: Station.Cargo == FFreqPalletStock::ECargoKind::SurveyEquipment ? TEXT("Survey cases")
			: Station.Cargo == FFreqPalletStock::ECargoKind::Totes ? TEXT("IBC totes") : TEXT("Drums");
		FFreqScannerRow& Row = Snapshot.Scanner.Rows.Add_GetRef({ FString::Printf(TEXT("Semi %d"), Index + 1), Confirmed, Station.TrailerLoadCount, StepWords, bClosed });
		Row.Detail = FString::Printf(TEXT("%s, forklift %d"), CargoShort, Station.LoaderForkliftIndex);
		// The trailer's weight line (2026-11-19), from the loader's own ledger: the load on the forks or the pallet just
		// weighed with the running total, then the count, total and average the moment the forks clear the last pallet.
		Row.Reading = FreqScanner::BayWeightWords(Station.Handoff.GetRecordedPalletWeightsKg(), Station.TrailerLoadCount, AtStart,
			Station.Handoff.GetCarriedWeightKg(), Station.Handoff.GetLastRecordedPalletNumber(), Row.bReadingFinal);
		if (Station.Root && Station.Assembly.LocalBounds.IsValid)
		{
			const FBox World = Station.Assembly.LocalBounds.TransformBy(Station.Root->GetComponentTransform());
			Snapshot.Marks.Add({ SectionPoint(World.GetCenter()), FVector2D(World.GetSize()), bClosed ? SectionMuted : SectionOutline });
		}
		for (const FVector& Pallet : Station.Handoff.GetPalletLocations())
			Snapshot.Marks.Add({ SectionPoint(Pallet), FVector2D(120.0, 100.0), SectionPallet });
		if (const USceneComponent* Loader = Station.Handoff.GetMachine().GetRoot())
			Snapshot.Marks.Add({ SectionPoint(Loader->GetComponentLocation()), FVector2D(220.0, 220.0), SectionStateColor(LoaderState) });
	}
	Snapshot.Summary = FString::Printf(TEXT("%d of %d loads in the trailers; %d of %d semis ready"),
		Loads, LoadsPlanned, Ready, SemiStations.Num());
	if (LoadsAtStart > 0)
	{
		// Mid-work start: the scanner says so, and the summary's count is what this run did.
		Snapshot.Summary = FString::Printf(TEXT("Yard started partway. Live: %d load%s in, %d of %d ready"),
			LiveLoads, LiveLoads == 1 ? TEXT("") : TEXT("s"), Ready, SemiStations.Num());
		Snapshot.Lines.Add({ FString::Printf(TEXT("%d loads were already aboard at the start; they are not counted"), LoadsAtStart), FString() });
		Snapshot.Scanner.Note = FString::Printf(TEXT("Yard started partway; %d loads were already aboard"), LoadsAtStart);
	}
	// Every weight on this card is a body's mass in the simulation, recorded as the loader's forks come clear of it.
	else Snapshot.Scanner.Note = TEXT("Simulated weights, logged when the forks clear");
	Snapshot.Scanner.Eyebrow = TEXT("18-WHEELER DRONE");
	Snapshot.Scanner.Title = TEXT("Loading bays");
	Snapshot.Scanner.Aside = FString::Printf(TEXT("%d of %d ready"), Ready, SemiStations.Num());
	return Snapshot;
}

void AFrequencyHarborSiteActor::ReportFleetAssignments() const
{
	for (const TSharedRef<FJsonObject>& State : GetSupportingActorStates())
	{
		FString Reason;
		State->TryGetStringField(TEXT("reason"), Reason);
		UE_LOG(LogTemp, Display, TEXT("FREQ fleet: %s role=%s job=%s state=%s :: %s%s%s"),
			*State->GetStringField(TEXT("actorId")), *State->GetStringField(TEXT("role")), *State->GetStringField(TEXT("jobId")),
			*State->GetStringField(TEXT("state")), *State->GetStringField(TEXT("description")),
			Reason.IsEmpty() ? TEXT("") : TEXT(" | "), *Reason);
	}
	for (const FFreqForkliftHandoff& Job : YardShuttles) if (Job.GetMachine().GetRoot()) Job.Report();
	for (const FFreqSemiStation& Station : SemiStations) if (Station.Handoff.GetMachine().GetRoot()) Station.Handoff.Report();
	for (const FFreqServiceRun& Run : ServiceRuns)
	{
		UE_LOG(LogTemp, Display, TEXT("FREQ service run %s: state=%s distance_cm=%.1f/%.1f next_stop=%d/%d held_s=%.1f speed=%.1f returning=%s reason=%s"),
			*Run.ActorId, *Run.State, Run.DistanceCm, Run.Route.TotalDistanceCm, Run.NextStop, Run.Stops.Num(), Run.HeldSeconds,
			Run.MeasuredSpeedCmPerSec, Run.bReturning ? TEXT("true") : TEXT("false"), *Run.Reason);
	}
}

// -------------------------------------------------------------------------------------------------
// Service runs: the fuel and maintenance trucks' jobs.
// -------------------------------------------------------------------------------------------------

void AFrequencyHarborSiteActor::SetServiceRunState(FFreqServiceRun& Run, const FString& State, const FString& Reason)
{
	if (Run.State == State && Run.Reason == Reason) return;
	Run.State = State;
	Run.Reason = Reason;
	UE_LOG(LogTemp, Display, TEXT("FREQ service run %s: state=%s distance_cm=%.1f next_stop=%d/%d reason=%s"),
		*Run.ActorId, *Run.State, Run.DistanceCm, Run.NextStop, Run.Stops.Num(), *Run.Reason);
}

bool AFrequencyHarborSiteActor::InitializeServiceRun(FFreqServiceRun& Run)
{
	FFreqStaticVehicle* Vehicle = ServiceTrucks.IsValidIndex(Run.TruckIndex) ? &ServiceTrucks[Run.TruckIndex] : nullptr;
	if (!Vehicle || !Vehicle->bPlaced || !Vehicle->Root || Vehicle->Assembly.PartsLoaded != ServiceTruckV1PartCount || !Vehicle->Assembly.bSharedPivot)
	{
		SetServiceRunState(Run, TEXT("unavailable"), TEXT("The complete truck is not in its marked bay"));
		return false;
	}
	const FVector2D Front(Vehicle->Assembly.CabBounds.GetCenter() - Vehicle->Assembly.LocalBounds.GetCenter());
	Run.LocalFrontYaw = FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X));
	Run.HomeTransform = Vehicle->Root->GetComponentTransform();
	FTransform Pose;
	FBox Footprint;
	FString Reason;
	if (!VehicleRoutePose(*Vehicle, Run.Route, Run.LocalFrontYaw, 0.0, Pose, Footprint, Reason))
	{
		SetServiceRunState(Run, TEXT("unavailable"), Reason);
		return false;
	}
	if (!Pose.GetLocation().Equals(Run.HomeTransform.GetLocation(), 5.0))
	{
		SetServiceRunState(Run, TEXT("unavailable"), FString::Printf(TEXT("The route does not start at the truck's actual bay (%.0f cm off)"),
			FVector::Distance(Pose.GetLocation(), Run.HomeTransform.GetLocation())));
		return false;
	}
	// Only this truck's assembly becomes movable; every other placed vehicle keeps its parked pose.
	Vehicle->Root->SetMobility(EComponentMobility::Movable);
	for (const TObjectPtr<UStaticMeshComponent>& Part : Vehicle->Parts)
		if (Part) Part->SetMobility(EComponentMobility::Movable);
	Vehicle->WorldFootprint = Footprint;
	Run.bInitialized = true;
	Run.DistanceCm = 0.0;
	Run.DriveSpeedCmPerSec = 0.0;
	Run.MeasuredSpeedCmPerSec = 0.0;
	Run.WheelAngleRadians = 0.0;
	Run.HeldSeconds = 0.0;
	Run.NextStop = 0;
	Run.bReturning = false;
	return true;
}

void AFrequencyHarborSiteActor::TickServiceRun(FFreqServiceRun& Run, double DeltaSeconds)
{
	if (Run.bDutyRound) { TickDutyRound(Run, DeltaSeconds); return; }
	Run.MeasuredSpeedCmPerSec = 0.0;
	if (DeltaSeconds <= 0.0 || Run.State == TEXT("complete")) return;
	// A later round of the same truck waits in the bay until the earlier round has backed home.
	if (ServiceRuns.IsValidIndex(Run.PrerequisiteRunIndex) && ServiceRuns[Run.PrerequisiteRunIndex].State != TEXT("complete"))
	{
		if (ServiceRuns[Run.PrerequisiteRunIndex].State == TEXT("unavailable")) { SetServiceRunState(Run, TEXT("unavailable"), ServiceRuns[Run.PrerequisiteRunIndex].Reason); return; }
		Run.DriveSpeedCmPerSec = 0.0;
		SetServiceRunState(Run, TEXT("waiting"), FString::Printf(TEXT("The %s round is still out"), *ServiceRuns[Run.PrerequisiteRunIndex].VerbBase));
		return;
	}
	if (!Run.bInitialized && !InitializeServiceRun(Run)) return;
	FFreqStaticVehicle* Vehicle = ServiceTrucks.IsValidIndex(Run.TruckIndex) ? &ServiceTrucks[Run.TruckIndex] : nullptr;
	if (!Vehicle || !Vehicle->Root) return;
	// A stop is served only when the machine it serves is actually ready: a yard shuttle parked at
	// its corner stand (its job Done), or a semi station whose loading is Done (the semi loaded and
	// its loader parked at its home); until then the truck waits where it is, in its bay or at the
	// previous stop. A stop with neither gate (a parked machine on a stand) is served at once.
	auto MachineParked = [this](const FFreqServiceRun::FStop& Stop)
	{
		// The pad stop is driven to as soon as a machine's service trip has begun.
		if (Stop.bServicePad)
		{
			const int32 Visit = CurrentServiceVisit();
			return Visit >= 0 && ServiceVisits[Visit].bBegun;
		}
		if (Stop.StationIndex >= 0)
			return SemiStations.IsValidIndex(Stop.StationIndex) && SemiStations[Stop.StationIndex].Handoff.GetStage() == FFreqForkliftHandoff::EStage::Done;
		if (Stop.ShuttleIndex < 0) return true;
		return YardShuttles.IsValidIndex(Stop.ShuttleIndex) && YardShuttles[Stop.ShuttleIndex].GetStage() == FFreqForkliftHandoff::EStage::Done;
	};
	if (!Run.bReturning)
	{
		if (!Run.Stops.IsValidIndex(Run.NextStop))
		{
			Run.bReturning = true;
		}
		else
		{
			const FFreqServiceRun::FStop& Stop = Run.Stops[Run.NextStop];
			// Distance lands exactly on each destination (the step is clamped to it), so the stop is
			// reached only when the truck's centre is actually beside the stand.
			const bool bAtStop = Run.DistanceCm >= Stop.DistanceCm - 1e-6;
			const TCHAR* Ready = Stop.StationIndex >= 0 ? TEXT("to finish loading") : TEXT("to park at its stand");
			if (!bAtStop && !MachineParked(Stop))
			{
				Run.DriveSpeedCmPerSec = 0.0;
				if (Stop.bServicePad)
				{
					const int32 Visit = CurrentServiceVisit();
					SetServiceRunState(Run, TEXT("waiting"), Visit >= 0
						? FString::Printf(TEXT("Standing by at the maintenance zone until %s has finished its pallets"), *ServiceVisits[Visit].ShortName)
						: TEXT("No machine is due at the service pad"));
				}
				else SetServiceRunState(Run, TEXT("waiting"), FString::Printf(TEXT("Waiting for %s %s"), *Stop.MachineId, Ready));
				return;
			}
			if (bAtStop && Stop.bServicePad)
			{
				// At the pad stop: work on the machine standing on the pad for the hold, release it,
				// then wait for the next visit's machine; back home once every visit is complete and
				// the last machine is back on its stand (its road crossing done).
				Run.DriveSpeedCmPerSec = 0.0;
				const int32 Visit = CurrentServiceVisit();
				if (Visit < 0)
				{
					Run.HeldSeconds = 0.0;
					++Run.NextStop;
					if (!Run.Stops.IsValidIndex(Run.NextStop)) Run.bReturning = true;
					return;
				}
				FFreqServiceVisit& Current = ServiceVisits[Visit];
				FFreqForkliftHandoff* Job = YardShuttles.IsValidIndex(Current.ShuttleIndex) ? &YardShuttles[Current.ShuttleIndex] : nullptr;
				if (!Job || !Job->IsOnServicePad())
				{
					SetServiceRunState(Run, TEXT("waiting"), Current.bServiced
						? FString::Printf(TEXT("At the service pad; %s is returning to its stand"), *Current.ShortName)
						: FString::Printf(TEXT("At the service pad, waiting for %s to arrive"), *Current.ShortName));
					return;
				}
				if (Current.bServiced) { SetServiceRunState(Run, TEXT("working")); return; }
				Run.HeldSeconds += DeltaSeconds;
				SetServiceRunState(Run, TEXT("working"));
				if (Run.HeldSeconds < Run.HoldSeconds) return;
				Current.bServiced = true;
				Run.HeldSeconds = 0.0;
				Job->ReleaseFromServicePad();
				UE_LOG(LogTemp, Display, TEXT("FREQ service run %s: %s serviced on the pad; released to its stand"), *Run.ActorId, *Current.ShortName);
				return;
			}
			if (bAtStop)
			{
				if (!MachineParked(Stop))
				{
					Run.DriveSpeedCmPerSec = 0.0;
					SetServiceRunState(Run, TEXT("waiting"), FString::Printf(TEXT("Beside the stand, waiting for %s %s"), *Stop.MachineId, Ready));
					return;
				}
				Run.HeldSeconds += DeltaSeconds;
				Run.DriveSpeedCmPerSec = 0.0;
				SetServiceRunState(Run, TEXT("working"));
				if (Run.HeldSeconds < Run.HoldSeconds) return;
				// A service job at this stand continues while the next machine is not ready yet: the
				// truck keeps working, not idling beside the stand.
				if (Stop.bWorkUntilNextGate && Run.Stops.IsValidIndex(Run.NextStop + 1) && !MachineParked(Run.Stops[Run.NextStop + 1]))
				{
					SetServiceRunState(Run, TEXT("working"));
					return;
				}
				// Pre-shift service done: the held shuttle is released to start its own job.
				if (YardShuttles.IsValidIndex(Stop.ReleaseShuttleIndex)) YardShuttles[Stop.ReleaseShuttleIndex].SetStartHold(false);
				Run.HeldSeconds = 0.0;
				++Run.NextStop;
				if (!Run.Stops.IsValidIndex(Run.NextStop)) Run.bReturning = true;
				return;
			}
		}
	}
	if (Run.bReturning && Run.DistanceCm >= Run.Route.TotalDistanceCm - 1e-6)
	{
		Run.DriveSpeedCmPerSec = 0.0;
		SetServiceRunState(Run, TEXT("complete"));
		return;
	}
	const double Destination = Run.bReturning ? Run.Route.TotalDistanceCm : Run.Stops[Run.NextStop].DistanceCm;
	const double Remaining = FMath::Max(0.0, Destination - Run.DistanceCm);
	const double Dt = FMath::Min(DeltaSeconds, 0.1);
	constexpr double Acceleration = 60.0;
	const double MaxSpeed = Run.bReturning ? Run.ReturnSpeedCmPerSec : Run.MaxSpeedCmPerSec;
	const double SafeSpeed = FMath::Min(MaxSpeed, FMath::Sqrt(2.0 * Acceleration * Remaining));
	const double NextSpeed = FMath::Min(SafeSpeed, Run.DriveSpeedCmPerSec + Acceleration * Dt);
	const double Step = FMath::Min(Remaining, FMath::Max(1.0, NextSpeed) * Dt);
	FTransform NextTransform;
	FBox NextFootprint;
	FString Reason;
	if (!VehicleRoutePose(*Vehicle, Run.Route, Run.LocalFrontYaw, Run.DistanceCm + Step, NextTransform, NextFootprint, Reason))
	{
		Run.DriveSpeedCmPerSec = 0.0;
		SetServiceRunState(Run, TEXT("blocked"), Reason);
		return;
	}
	Reason = VehicleRouteBlocker(*Vehicle, Vehicle->WorldFootprint, NextFootprint);
	if (!Reason.IsEmpty())
	{
		Run.DriveSpeedCmPerSec = 0.0;
		SetServiceRunState(Run, TEXT("blocked"), FString::Printf(TEXT("Waiting for route clearance: %s"), *Reason));
		return;
	}
	const FVector Before = Vehicle->Root->GetComponentLocation();
	Vehicle->Root->SetWorldTransform(NextTransform, false, nullptr, ETeleportType::None);
	Vehicle->WorldFootprint = NextFootprint;
	Run.MeasuredSpeedCmPerSec = FVector::Distance(Before, Vehicle->Root->GetComponentLocation()) / DeltaSeconds;
	Run.DriveSpeedCmPerSec = NextSpeed;
	Run.DistanceCm = FMath::Min(Destination, Run.DistanceCm + Step);
	SpinVehicleWheels(*Vehicle, Run.LocalFrontYaw, Run.WheelAngleRadians, Run.bReturning ? -Step : Step);
	SetServiceRunState(Run, Run.bReturning ? TEXT("returning") : TEXT("moving"));
}

int32 AFrequencyHarborSiteActor::CurrentServiceVisit() const
{
	for (int32 Index = 0; Index < ServiceVisits.Num(); ++Index)
		if (!ServiceVisits[Index].bComplete) return Index;
	return -1;
}

bool AFrequencyHarborSiteActor::ServiceTripLegsFor(int32 ShuttleIndex, TArray<FFreqForkliftHandoff::FServiceLeg>& OutLegs) const
{
	// From the parked stand (root just short of the corner, facing the hub lane) to the pad:
	// back north onto the y 8850 lane line, east to the road crossing, north across the road
	// to the pad's line, east onto the pad. Every leg is measured from where the machine actually
	// stands; the return is the same legs driven the other way, so the machine parks exactly where
	// it left.
	OutLegs.Reset();
	if (!YardShuttles.IsValidIndex(ShuttleIndex)) return false;
	const FFreqForkliftHandoff& Job = YardShuttles[ShuttleIndex];
	const USceneComponent* Root = Job.GetMachine().GetRoot();
	if (!Root) return false;
	const FVector Start = Root->GetComponentLocation();
	// Each turn is about the front axle, which moves the root by the axle offset A: after backing
	// north by L0 and turning east the root's centreline sits at y0 + L0 - A, so the first leg
	// carries A more to land the machine's centreline on the lane line; the crossing leg's
	// centreline is then x0 + L1 exactly, and the front axle ends on the pad at
	// (x0 + L1 + L3, y0 + L0 - A + L2) = (MaintenancePadX, MaintenancePadY).
	const double A = Job.GetAxleAheadCm();
	const double North = MaintenanceLaneY - Start.Y + A;
	const double East = MaintenanceCrossingX - Start.X;
	const double Across = MaintenancePadY - MaintenanceLaneY;
	const double OntoPad = MaintenancePadX - MaintenanceCrossingX;
	if (North <= 0.0 || East <= 0.0 || Across <= 0.0 || OntoPad <= 0.0) return false;
	FFreqForkliftHandoff::FServiceLeg Leg;
	Leg.Direction = FVector(0.0, 1.0, 0.0); Leg.LengthCm = North; Leg.bReverse = true; OutLegs.Add(Leg);
	Leg.Direction = FVector(1.0, 0.0, 0.0); Leg.LengthCm = East; Leg.bReverse = false; OutLegs.Add(Leg);
	Leg.Direction = FVector(0.0, 1.0, 0.0); Leg.LengthCm = Across; Leg.bReverse = false; OutLegs.Add(Leg);
	Leg.Direction = FVector(1.0, 0.0, 0.0); Leg.LengthCm = OntoPad; Leg.bReverse = false; OutLegs.Add(Leg);
	return true;
}

void AFrequencyHarborSiteActor::TickServiceVisits(double DeltaSeconds)
{
	if (DeltaSeconds <= 0.0 || ServiceVisits.IsEmpty()) return;
	// Continuous yard storage: a north shuttle's pad visit is due after each storage cycle it completes. A visit that
	// is not due stands complete (so it never holds up the other shuttle's); it is armed again after the next cycle.
	for (FFreqServiceVisit& Each : ServiceVisits)
	{
		if (!YardShuttles.IsValidIndex(Each.ShuttleIndex) || !YardShuttles[Each.ShuttleIndex].IsContinuous() || (Each.bBegun && !Each.bComplete)) continue;
		const bool bDue = YardShuttles[Each.ShuttleIndex].GetCompletedCycles() > Each.ServedCycle;
		if (!bDue) Each.bComplete = true;
		else if (Each.bComplete) { Each.bBegun = false; Each.bServiced = false; Each.bComplete = false; }
	}
	const int32 Index = CurrentServiceVisit();
	if (Index < 0) return;
	FFreqServiceVisit& Visit = ServiceVisits[Index];
	if (!YardShuttles.IsValidIndex(Visit.ShuttleIndex)) { Visit.bComplete = true; return; }
	FFreqForkliftHandoff& Job = YardShuttles[Visit.ShuttleIndex];
	using S = FFreqForkliftHandoff::EStage;
	// The shuttle due next for the pad finishes its trip and parks at its stand, where the visit begins.
	if (Job.IsContinuous() && !Visit.bBegun && !Job.IsOnBreak()) Job.RequestBreak(TEXT("its service at the maintenance zone pad"));
	if (Job.GetStage() == S::Blocked)
	{
		// A blocked machine is a reported fact of its own job; the zone does not wait for it.
		UE_LOG(LogTemp, Warning, TEXT("FREQ maintenance zone: %s's service visit skipped; its job is blocked: %s"), *Visit.ShortName, *Job.GetFailureReason());
		Visit.bComplete = true;
		return;
	}
	if (!Visit.bBegun)
	{
		if (Job.GetStage() != S::Done || Job.HasCompletedServiceTrip()) return;
		// The truck's pad run must exist for a visit to have any purpose.
		bool bTruckRun = false;
		for (const FFreqServiceRun& Run : ServiceRuns)
			if (Run.JobId == TEXT("post_shift_service") && Run.State != TEXT("unavailable")) bTruckRun = true;
		if (!bTruckRun) { Visit.bComplete = true; return; }
		TArray<FFreqForkliftHandoff::FServiceLeg> Legs;
		if (!ServiceTripLegsFor(Visit.ShuttleIndex, Legs) || !Job.BeginServiceTrip(Legs, TEXT("maintenance zone pad")))
		{
			UE_LOG(LogTemp, Warning, TEXT("FREQ maintenance zone: %s's service trip could not be measured from its stand; visit skipped"), *Visit.ShortName);
			Visit.bComplete = true;
			return;
		}
		Visit.bBegun = true;
		UE_LOG(LogTemp, Display, TEXT("FREQ maintenance zone: %s begins its post-shift service trip (visit %d of %d)"), *Visit.ShortName, Index + 1, ServiceVisits.Num());
	}
	if (Job.IsOnServiceTrip())
	{
		// The road crossing (leg 2, out and back) waits until the maintenance truck stands still: at
		// its pad stop, in its bay, or blocked where it is. The truck's route never reaches the
		// crossing, so a standing truck is a clear road.
		// Duty rounds: the maintenance truck is moving on whichever of its rounds it is driving.
		int32 PadTruck = INDEX_NONE;
		for (const FFreqServiceRun& Run : ServiceRuns) if (Run.JobId == TEXT("post_shift_service")) PadTruck = Run.TruckIndex;
		bool bTruckMoving = false;
		for (int32 RunIndex = 0; RunIndex < ServiceRuns.Num(); ++RunIndex)
		{
			const FFreqServiceRun& Run = ServiceRuns[RunIndex];
			if (Run.TruckIndex != PadTruck) continue;
			if (Run.bDutyRound && GetTruckActiveRound(PadTruck) != RunIndex) continue;
			if (Run.State == TEXT("moving") || Run.State == TEXT("returning")) bTruckMoving = true;
		}
		const bool bCrossingNext = Job.GetStage() == S::ServiceTurn && Job.GetServiceLegIndex() == 2;
		Job.SetTripHold(bCrossingNext && bTruckMoving, TEXT("Holding at the road crossing until the maintenance truck stands at its pad stop"));
	}
	if (Job.HasCompletedServiceTrip() && Job.GetStage() == S::Done)
	{
		Visit.bComplete = true;
		UE_LOG(LogTemp, Display, TEXT("FREQ maintenance zone: %s serviced and back on its stand (visit %d of %d complete)"), *Visit.ShortName, Index + 1, ServiceVisits.Num());
		if (Job.IsContinuous())
		{
			// Serviced for the cycles it has worked; due again after its next one. Back to work at once.
			Visit.ServedCycle = Job.GetCompletedCycles();
			Job.ResumeCycle();
		}
	}
}

bool AFrequencyHarborSiteActor::LoaderHomeCenter(const FFreqSemiStation& Station, FVector2D& OutCenter, double& OutYawDeg) const
{
	// Each warehouse loader's return parks at its lane's marked apron home — the handoff's ClearU pose
	// (root 170 cm rearward, 409.5 cm of blades ahead), the same pose its Reverse stage completes at.
	// Measured from the station's approach-ramp toe so paint and stops agree with the pose the
	// machine actually parks on.
	if (Station.Doorway < 0 || !Station.Root || !Station.ApproachRamp) return false;
	FVector Inward = Station.Root->GetComponentTransform().GetRotation().GetAxisY();
	Inward.Z = 0.0;
	if (!Inward.Normalize()) return false;
	const FVector Tip = Station.ApproachRamp->GetComponentLocation();
	constexpr double LoaderRearBehindRootCm = 170.0;
	constexpr double LoaderBladesAheadRootCm = 409.5;
	const double ClearU = -(FMath::Max(LoaderBladesAheadRootCm, 0.0) + 60.0);
	const FVector2D Along(Inward.X, Inward.Y);
	OutYawDeg = FMath::RadiansToDegrees(FMath::Atan2(Along.Y, Along.X));
	OutCenter = FVector2D(Tip.X, Tip.Y) + Along * (ClearU + 0.5 * (LoaderBladesAheadRootCm - LoaderRearBehindRootCm));
	return true;
}

bool AFrequencyHarborSiteActor::FuelTwoStopCenters(FVector2D& OutCabStop, FVector2D& OutLoaderStop) const
{
	// Fuel truck two's stops on its road (x = the west bay's x): beside terminal semi two's tractor
	// (the cab's measured centre) and beside forklift 5's painted loader home, the latter held so the
	// truck's nose stays 100 cm off the warehouse front plane (centre 565 cm short of it at most).
	const int32 StationIndex = 1;
	if (!SemiStations.IsValidIndex(StationIndex)) return false;
	const FFreqSemiStation& Station = SemiStations[StationIndex];
	FVector2D LoaderHome; double LoaderYaw = 0.0;
	if (Station.Doorway < 0 || !Station.Root || !Station.Assembly.CabBounds.IsValid || !LoaderHomeCenter(Station, LoaderHome, LoaderYaw)) return false;
	const FBox Cab = Station.Assembly.CabBounds.TransformBy(Station.Root->GetComponentTransform());
	double FrontPlaneY = LoaderHome.Y + 600.0;
	if (WarehouseFacadeFinishInstances && WarehouseFacadeFinishInstances->Bounds.GetBox().IsValid) FrontPlaneY = WarehouseFacadeFinishInstances->Bounds.GetBox().Min.Y;
	const double RoadX = ServiceTruckBays[2].Center.X;
	OutCabStop = FVector2D(RoadX, Cab.GetCenter().Y);
	OutLoaderStop = FVector2D(RoadX, FMath::Min(LoaderHome.Y, FrontPlaneY - 100.0 - 465.0));
	return true;
}

void AFrequencyHarborSiteActor::EnsureServiceRuns()
{
	if (!ServiceRuns.IsEmpty() || !GetWorld() || !GetWorld()->IsGameWorld()) return;
	// Round 5 (September 22, 2026): the project owner rejected trucks that leave a painted box on one straight
	// road, wait, and back the whole road home ("the unit sits in a park zone area without movement and
	// serves only as a placeholder"). Each truck now has a duty: a set of closed rounds from its home,
	// driven forward (short backing legs only inside a two-point turn), with real stops — loading diesel
	// at its depot, refuelling machines at their stands and the maintenance truck at its stand, its own
	// tire/air/oil service at its bay, inspections and pad service. The scheduler starts a round
	// only for an unfinished assigned customer that is ready. Completed assignments stay complete;
	// standby names the waiting customer or the truck's availability for new work.
	using FStop = FFreqServiceRun::FStop;
	using EKind = FStop::EKind;
	const double GradeZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm;
	const double R = ServiceRingTurnRadiusCm;
	TruckActiveRound.Init(-1, ServiceTruckV1Count);
	TruckStandbyReason.Init(FString(), ServiceTruckV1Count);
	TruckHomeTransforms.Init(FTransform::Identity, ServiceTruckV1Count);
	ServiceClockSeconds = 0.0;
	CustomerLastServed.Reset();
	// Every plan starts and ends at the placed truck's own centre and facing.
	auto Placed = [this](int32 TruckIndex, FVector2D& OutHome, double& OutYaw) -> bool
	{
		const FFreqStaticVehicle* Vehicle = ServiceTrucks.IsValidIndex(TruckIndex) ? &ServiceTrucks[TruckIndex] : nullptr;
		if (!Vehicle || !Vehicle->bPlaced || !Vehicle->Root || !Vehicle->Assembly.LocalBounds.IsValid || !Vehicle->Assembly.CabBounds.IsValid) return false;
		const FVector2D Front(Vehicle->Assembly.CabBounds.GetCenter() - Vehicle->Assembly.LocalBounds.GetCenter());
		OutHome = FVector2D(Vehicle->Root->GetComponentTransform().TransformPosition(Vehicle->Assembly.LocalBounds.GetCenter()));
		OutYaw = FRotator::NormalizeAxis(Vehicle->Root->GetComponentRotation().Yaw + FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X)));
		TruckHomeTransforms[TruckIndex] = Vehicle->Root->GetComponentTransform();
		return true;
	};
	auto ShuttleIndexOf = [](const TCHAR* Prefix) -> int32
	{
		for (int32 Index = 0; Index < YardShuttleCount; ++Index)
			if (FCString::Strcmp(YardShuttleSpecs[Index].Prefix, Prefix) == 0) return Index;
		return INDEX_NONE;
	};
	auto ShuttleName = [](int32 ShuttleIndex) { return FString(YardShuttleSpecs[ShuttleIndex].Prefix + 11); }; // "FreqShuttleS1" -> "S1"
	auto FuelShuttle = [&](int32 ShuttleIndex, double Distance, bool bOptional)
	{
		FStop Stop;
		Stop.Kind = EKind::Machine;
		Stop.ShuttleIndex = ShuttleIndex;
		Stop.MachineId = YardShuttleSpecs[ShuttleIndex].ActorId;
		Stop.CustomerKey = FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[ShuttleIndex].ActorId);
		Stop.Label = FString::Printf(TEXT("forklift %s at its stand"), *ShuttleName(ShuttleIndex));
		Stop.ShortLabel = FString::Printf(TEXT("forklift %s"), *ShuttleName(ShuttleIndex));
		Stop.DistanceCm = Distance;
		Stop.bOptional = bOptional;
		Stop.HoldSecondsOverride = 50.0;
		return Stop;
	};
	auto Inspect = [&](int32 ShuttleIndex, double Distance, bool bPreShift)
	{
		FStop Stop;
		Stop.Kind = EKind::Inspection;
		Stop.ShuttleIndex = ShuttleIndex;
		Stop.MachineId = YardShuttleSpecs[ShuttleIndex].ActorId;
		Stop.CustomerKey = bPreShift ? FString::Printf(TEXT("once:preshift:%s"), YardShuttleSpecs[ShuttleIndex].ActorId)
			: FString::Printf(TEXT("inspect:%s"), YardShuttleSpecs[ShuttleIndex].ActorId);
		Stop.ReleaseShuttleIndex = bPreShift ? ShuttleIndex : INDEX_NONE;
		Stop.bOptional = !bPreShift;
		Stop.Label = FString::Printf(TEXT("forklift %s"), *ShuttleName(ShuttleIndex));
		Stop.ShortLabel = Stop.Label;
		Stop.DistanceCm = Distance;
		Stop.HoldSecondsOverride = bPreShift ? 60.0 : 45.0;
		return Stop;
	};
	auto Depot = [&](bool bEast, double Distance)
	{
		FStop Stop;
		Stop.Kind = EKind::DepotLoad;
		Stop.MachineId = bEast ? TEXT("east_fuel_depot") : TEXT("west_fuel_depot");
		Stop.Label = bEast ? TEXT("the east fuel depot") : TEXT("the west fuel depot");
		Stop.ShortLabel = bEast ? TEXT("the east depot") : TEXT("the west depot");
		Stop.DistanceCm = Distance;
		Stop.HoldSecondsOverride = 120.0;
		DepotNozzles(bEast, GradeZ, Stop.HoseTarget, Stop.HoseTargetTwo);
		return Stop;
	};
	auto OwnService = [&](bool bEast, const TCHAR* TruckActorId, double Distance)
	{
		FStop Stop;
		Stop.Kind = EKind::OwnService;
		Stop.bOptional = true;
		Stop.MachineId = bEast ? TEXT("east_service_bay") : TEXT("west_service_bay");
		Stop.CustomerKey = FString::Printf(TEXT("own_service:%s"), TruckActorId);
		Stop.Label = bEast ? TEXT("the east service bay") : TEXT("the west service bay");
		Stop.ShortLabel = Stop.Label;
		Stop.DistanceCm = Distance;
		Stop.HoldSecondsOverride = 120.0;
		Stop.HoseTarget = bEast ? StationAnchor(EastAirStationCenter(), -90.0, AirReelAnchorLocal, GradeZ) : StationAnchor(WestAirStationCenter(), 90.0, AirReelAnchorLocal, GradeZ);
		Stop.HoseTargetTwo = bEast ? StationAnchor(EastOilStationCenter(), -90.0, OilReelAnchorLocal, GradeZ) : StationAnchor(WestOilStationCenter(), 90.0, OilReelAnchorLocal, GradeZ);
		return Stop;
	};
	// Build the plan from the truck's home, check it closes on the home, sort the stops and register.
	auto AddRound = [&](FFreqServiceRun& Run, const FVector2D& Home, double HomeYaw, const FPlanBuilder& Plan)
	{
		Run.bDutyRound = true;
		Run.Route.BuildPlan(Home, HomeYaw, Plan.Legs);
		Run.Stops.StableSort([](const FStop& A, const FStop& B) { return A.DistanceCm < B.DistanceCm; });
		const FFreqServiceTruckRoute::FPose End = Run.Route.End();
		const double PositionError = FVector2D::Distance(End.Center, Home);
		const double YawError = FMath::Abs(FRotator::NormalizeAxis(End.FacingYaw - HomeYaw));
		FString StopText;
		for (const FStop& Stop : Run.Stops) StopText += FString::Printf(TEXT(" %s@%.0f%s"), *Stop.MachineId, Stop.DistanceCm, Stop.bOptional ? TEXT("(if due)") : TEXT(""));
		FString TriggerText;
		for (const FString& Key : Run.TriggerKeys) TriggerText += FString::Printf(TEXT(" %s"), *Key);
		if (PositionError > 2.0 || YawError > 0.5 || FMath::Abs(Plan.Distance - Run.Route.TotalDistanceCm) > 1.0)
		{
			Run.State = TEXT("unavailable");
			Run.Reason = FString::Printf(TEXT("The %s does not close on the truck's home (%.1f cm, %.1f deg off)"), *Run.RoundName, PositionError, YawError);
			UE_LOG(LogTemp, Error, TEXT("FREQ duty round %s '%s': %s"), *Run.ActorId, *Run.RoundName, *Run.Reason);
		}
		else
		{
			Run.State = TEXT("waiting");
			Run.Reason = TEXT("On call");
			UE_LOG(LogTemp, Display, TEXT("FREQ duty round %s '%s': truck[%d] home=(%.0f,%.0f) facing=%.0f lap_cm=%.0f closes=%.2fcm/%.2fdeg legs=%d stops=%s trigger%s=%s"),
				*Run.ActorId, *Run.RoundName, Run.TruckIndex, Home.X, Home.Y, HomeYaw, Run.Route.TotalDistanceCm, PositionError, YawError,
				Plan.Legs.Num(), *StopText, Run.bTriggerNeedsAll ? TEXT("(all)") : TEXT("(any)"), *TriggerText);
		}
		ServiceRuns.Add(Run);
	};
	auto Unplaced = [&](int32 TruckIndex, const TCHAR* ActorId, const TCHAR* DisplayName)
	{
		FFreqServiceRun Run;
		Run.TruckIndex = TruckIndex;
		Run.ActorId = ActorId;
		Run.DisplayName = DisplayName;
		Run.RoundName = TEXT("duty");
		Run.bDutyRound = true;
		Run.State = TEXT("unavailable");
		Run.Reason = TEXT("The complete truck is not at its home stand");
		UE_LOG(LogTemp, Warning, TEXT("FREQ duty %s: truck[%d] not placed; no rounds"), ActorId, TruckIndex);
		ServiceRuns.Add(Run);
	};

	// ---------------------------------------------------------------------------------------------
	// East fuel truck: standby west of the east depot lane, facing west. The ring runs north
	// on x 6300 past the east shuttles, east on y 8200
	// past the maintenance truck's stand, south on x 10600 through the east service bay, and west again
	// into the depot for replenishment, then clears west to standby.
	// ---------------------------------------------------------------------------------------------
	{
		FVector2D Home; double HomeYaw = 0.0;
		const int32 E1 = ShuttleIndexOf(TEXT("FreqShuttleE1")), E2 = ShuttleIndexOf(TEXT("FreqShuttleE2"));
		const int32 S1 = ShuttleIndexOf(TEXT("FreqShuttleS1")), S2 = ShuttleIndexOf(TEXT("FreqShuttleS2"));
		if (Placed(0, Home, HomeYaw) && E1 >= 0 && E2 >= 0 && S1 >= 0 && S2 >= 0)
		{
			// A mid-work sitting is over long before any machine stores its first full set: an audit of run
			// SC1-20261105T200107Z-B303F889 read the first forklift fill at clock 553 s, T+30 minutes (AUDIT-18). The yard opens
			// partway through its shift, so E1, the first stand on the ring, opens parked and due for its fuel: the truck reaches it
			// on the round it starts at clock 0, fills it, and it starts its first trip. Due again after each full set, as always.
			if (IsYardMidWorkStart() && YardShuttles.IsValidIndex(E1) && YardShuttles[E1].IsContinuous())
			{
				CustomerServedCycles.Add(FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[E1].ActorId), -1);
				YardShuttles[E1].RequestBreak(TEXT("its refuel by service_truck_fuel"));
			}
			auto Base = [&](const TCHAR* JobId, const TCHAR* RoundName)
			{
				FFreqServiceRun Run;
				Run.TruckIndex = 0;
				Run.ActorId = TEXT("service_truck_fuel");
				Run.JobId = JobId;
				Run.RoundName = RoundName;
				Run.DisplayName = TEXT("Fuel truck");
				Run.VerbBase = TEXT("refuel"); Run.VerbIng = TEXT("refuelling"); Run.VerbPast = TEXT("refuelled");
				Run.HomeName = TEXT("east fuel standby berth");
				Run.Description = TEXT("Fuel truck: assigned forklift and maintenance-truck refuelling from the east standby berth");
				Run.HoldSeconds = 50.0;
				return Run;
			};
			// From the ring's south-west corner (x 6300, y 4700, heading north): serve the east shuttles,
			// then home round the ring's north leg (y 8200) and a return leg on x 9900, and west along the
			// fuel road through the canopy for replenishment, then clears west to standby. It does
			// not tour the light-pole road at x 10600, stop or reverse beside
			// the maintenance truck, or back into the stall (project owner, 2026-09-27: "drove eastern
			// perimeter by light poles, reversed beside service truck, parked illogical").
			// The U-turn at y 7200 (radius 6 m) that replaced the ring came back south on x 7500, through
			// the yard's 20 ft container, two static pallet stacks, a barrel stack, and then the depot's
			// own tank bund and dispenser island: live c26 (2026-09-29T04:43:21Z) the truck stopped at
			// 6213 cm "Waiting for route clearance: YardProp_FREQ_CargoISO20" and never came home.
			// x 9900 is clear of the bollard platform and light mast (x <= 9416), the barriers (x <= 9171)
			// and the east bay's stop (x >= 10410); the corners' 8.6 m inner sweep keeps the utility pole
			// at (8394, 7657), the platform and the tank bund inside it.
			auto RingToDepot = [&](FFreqServiceRun& Run, FPlanBuilder& Plan)
			{
				const double NorthStart = Plan.Distance;
				Run.Stops.Add(FuelShuttle(E1, NorthStart + (YardShuttleSpecs[E1].Corner.Y - (FuelRoadY + R)), true));
				Run.Stops.Add(FuelShuttle(E2, NorthStart + (YardShuttleSpecs[E2].Corner.Y - (FuelRoadY + R)), true));
				constexpr double ReturnLegX = 9900.0;
				Plan.Line((EastRingNorthY - R) - (FuelRoadY + R)).Arc(-90.0, R);
				// The maintenance truck on its stand (October 2, 2026, project owner: the east truck needs a real
				// job). The ring's north leg runs east on y 8200 past the stand at x 7400, 9.5 m to the south of
				// it; the truck stops there driving forward, couples to the maintenance truck's chassis tank
				// filler on its near side, and carries on round the ring to the depot and its berth. Served
				// once, when the maintenance truck stands at home (never while it is out on a round).
				if (MaintenanceHomeX > EastRingWestX + R && MaintenanceHomeX < ReturnLegX - R)
				{
					FStop Truck;
					Truck.Kind = EKind::TruckRefuel;
					Truck.bOptional = true;
					Truck.TargetTruckIndex = 1;
					Truck.MachineId = TEXT("service_truck_maintenance");
					Truck.CustomerKey = TEXT("fuel:service_truck_maintenance");
					Truck.Label = TEXT("the maintenance truck at its stand");
					Truck.ShortLabel = TEXT("the maintenance truck");
					Truck.DistanceCm = Plan.Distance + (MaintenanceHomeX - (EastRingWestX + R));
					Truck.HoldSecondsOverride = 50.0;
					Run.Stops.Add(Truck);
				}
				Plan.Line((ReturnLegX - R) - (EastRingWestX + R)).Arc(-90.0, R);
				Plan.Line((EastRingNorthY - R) - (FuelRoadY + R)).Arc(-90.0, R);
				Plan.Line((ReturnLegX - R) - EastFuelStationX);
				Run.Stops.Add(Depot(true, Plan.Distance));
				Plan.Line(EastFuelStationX - Home.X);
			};
			// South stands round: the south rows' pocket is empty once both south shuttles have parked, so
			// the truck turns about in it (forward-right in, backing out), backs 1.5 m onto S2's stop and
			// 7 m onto S1's, and drives out forward onto the ring.
			{
				FFreqServiceRun Run = Base(TEXT("mobile_refuelling"), TEXT("south stands round"));
				FPlanBuilder Plan;
				Plan.Line(Home.X - SouthTurnStartX).Arc(-90.0, TwoPointTurnRadiusCm).Arc(-90.0, TwoPointTurnRadiusCm, true);
				const double TurnEndX = SouthTurnStartX - 2.0 * TwoPointTurnRadiusCm;
				Plan.Line(TurnEndX - YardShuttleSpecs[S2].Corner.X, true);
				Run.Stops.Add(FuelShuttle(S2, Plan.Distance, false));
				Plan.Line(YardShuttleSpecs[S2].Corner.X - YardShuttleSpecs[S1].Corner.X, true);
				Run.Stops.Add(FuelShuttle(S1, Plan.Distance, false));
				Plan.Line((EastRingWestX - R) - YardShuttleSpecs[S1].Corner.X).Arc(90.0, R);
				RingToDepot(Run, Plan);
				Run.TriggerKeys = { FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[S1].ActorId), FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[S2].ActorId) };
				Run.bTriggerNeedsAll = true;
				// The turn swings through S2's row (it reaches y 4600; the row stands on y 4300): with the pallets going back
				// and forth all run, the round leaves only while none of the three pallets in its band stands there. The row's far
				// pallet, 1 m east of the band, stays out of the test (run 37: the truck turned with it in place, and run 38
				// showed that with it counted the window is too short to fall between the truck's other rounds).
				const FFreqYardShuttleSpec& RowSpec = YardShuttleSpecs[S2];
				const double FarPalletX = RowSpec.Corner.X + RowSpec.RowFirstPalletCm + (RowSpec.PalletCount - 1) * 240.0;
				Run.TurnPocket = FBox2D(FVector2D(TurnEndX - 200.0, FuelRoadY), FVector2D(FarPalletX - 100.0, FuelRoadY + TwoPointTurnRadiusCm + 400.0));
				AddRound(Run, Home, HomeYaw, Plan);
			}
			// East ring round: out to the east shuttles and back to the depot canopy. No light-pole loop.
			{
				FFreqServiceRun Run = Base(TEXT("fuel_ring_east"), TEXT("east ring round"));
				FPlanBuilder Plan;
				const double EntryRadius = Home.X - EastRingWestX;
				Plan.Arc(-90.0, EntryRadius).Line(R - EntryRadius);
				RingToDepot(Run, Plan);
				Run.TriggerKeys = { FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[E1].ActorId), FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[E2].ActorId),
					TEXT("fuel:service_truck_maintenance") };
				AddRound(Run, Home, HomeYaw, Plan);
			}
		}
		else Unplaced(0, TEXT("service_truck_fuel"), TEXT("Fuel truck"));
	}

	// ---------------------------------------------------------------------------------------------
	// Maintenance truck: home on its stand on the maintenance road 10 m east of the zone, facing west.
	// Every round runs west past the pad, turns about north of the road at x 3700 (forward-right into
	// the pocket, backing out), comes east past the north stands, turns about in the open apron at
	// x 8600 (forward-left, backing out) and drives west onto its stand.
	// ---------------------------------------------------------------------------------------------
	bool bMaintenanceRounds = false;
	{
		FVector2D Home; double HomeYaw = 0.0;
		const int32 N1 = ShuttleIndexOf(TEXT("FreqShuttleN1")), N2 = ShuttleIndexOf(TEXT("FreqShuttleN2"));
		if (Placed(1, Home, HomeYaw) && N1 >= 0 && N2 >= 0)
		{
			auto Base = [&](const TCHAR* JobId, const TCHAR* RoundName)
			{
				FFreqServiceRun Run;
				Run.TruckIndex = 1;
				Run.ActorId = TEXT("service_truck_maintenance");
				Run.JobId = JobId;
				Run.RoundName = RoundName;
				Run.DisplayName = TEXT("Maintenance truck");
				Run.VerbBase = TEXT("service"); Run.VerbIng = TEXT("servicing"); Run.VerbPast = TEXT("serviced");
				Run.HomeName = TEXT("maintenance stand");
				Run.Description = TEXT("Maintenance truck: north road duty");
				Run.HoldSeconds = 40.0;
				return Run;
			};
			// The loop, with the pad stop and the two north stands' stops at the given kinds.
			auto Loop = [&](FFreqServiceRun& Run, bool bPad, bool bPreShift)
			{
				FPlanBuilder Plan;
				Plan.Line(Home.X - MaintenancePadX);
				if (bPad)
				{
					FStop Pad;
					Pad.bServicePad = true;
					Pad.Kind = EKind::Machine;
					Pad.DistanceCm = Plan.Distance;
					Pad.MachineId = TEXT("maintenance_pad");
					Pad.Label = TEXT("the service pad");
					Pad.ShortLabel = TEXT("the pad");
					Run.Stops.Add(Pad);
				}
				Plan.Line(MaintenancePadX - NorthTurnStartX).Arc(-90.0, TwoPointTurnRadiusCm).Arc(-90.0, TwoPointTurnRadiusCm, true);
				const double TurnEndX = NorthTurnStartX - 2.0 * TwoPointTurnRadiusCm;
				Plan.Line(YardShuttleSpecs[N1].Corner.X - TurnEndX);
				Run.Stops.Add(Inspect(N1, Plan.Distance, bPreShift));
				Plan.Line(YardShuttleSpecs[N2].Corner.X - YardShuttleSpecs[N1].Corner.X);
				Run.Stops.Add(Inspect(N2, Plan.Distance, bPreShift));
				Plan.Line(NorthEastTurnStartX - YardShuttleSpecs[N2].Corner.X).Arc(90.0, TwoPointTurnRadiusCm).Arc(90.0, TwoPointTurnRadiusCm, true);
				Plan.Line((NorthEastTurnStartX + 2.0 * TwoPointTurnRadiusCm) - Home.X);
				return Plan;
			};
			// Pre-shift inspection: the north shuttles stand held at their stands until inspected.
			{
				FFreqServiceRun Run = Base(TEXT("preshift_inspection"), TEXT("pre-shift inspection round"));
				const FPlanBuilder Plan = Loop(Run, false, true);
				for (const FStop& Stop : Run.Stops) Run.TriggerKeys.Add(Stop.CustomerKey);
				AddRound(Run, Home, HomeYaw, Plan);
			}
			// Post-shift service at the pad (the zone's visits), then the loop home.
			{
				FFreqServiceRun Run = Base(TEXT("post_shift_service"), TEXT("post-shift service round"));
				const FPlanBuilder Plan = Loop(Run, true, false);
				Run.TriggerKeys = { TEXT("pad") };
				AddRound(Run, Home, HomeYaw, Plan);
			}
			// One assigned planned-maintenance check of each parked north shuttle.
			{
				FFreqServiceRun Run = Base(TEXT("maintenance_pm"), TEXT("planned maintenance round"));
				const FPlanBuilder Plan = Loop(Run, false, false);
				for (const FStop& Stop : Run.Stops) Run.TriggerKeys.Add(Stop.CustomerKey);
				AddRound(Run, Home, HomeYaw, Plan);
			}
			bMaintenanceRounds = true;
			// The zone's visits, in sequence: N2 (its row ends nearest the crossing), then N1. Each waits for
			// the previous machine to be back on its stand before it leaves its own.
			ServiceVisits.Reset();
			for (const int32 ShuttleIndex : { N2, N1 })
			{
				FFreqServiceVisit Visit;
				Visit.ShuttleIndex = ShuttleIndex;
				Visit.ShortName = FString::Printf(TEXT("forklift %s"), *ShuttleName(ShuttleIndex));
				ServiceVisits.Add(Visit);
			}
			// The north shuttles start their pallet jobs at once. Freezing them until the pre-shift
			// truck arrives left two machines standing in the holding area for the whole opening.
			UE_LOG(LogTemp, Display, TEXT("FREQ maintenance zone: pad=(%.0f,%.0f) truck_stop_x=%.0f crossing_x=%.0f lane_y=%.0f visits=%d (N2 then N1, post-shift); north shuttles start with the shift"),
				MaintenancePadX, MaintenancePadY, MaintenancePadX, MaintenanceCrossingX, MaintenanceLaneY, ServiceVisits.Num());
		}
		else Unplaced(1, TEXT("service_truck_maintenance"), TEXT("Maintenance truck"));
	}

	// ---------------------------------------------------------------------------------------------
	// Fuel truck two: standby south of the west depot lane, facing south. The loop runs
	// west on y 3600, north on x -9700 through the west service bay, east on y 10400, south on x -7000
	// past terminal semi two's tractor, into the depot for replenishment, then clears south to standby.
	// The tote round leaves the loop east on y 7200 to the tote shuttles' stands, turns about in the
	// pocket south of the spur (backing, then forward-left) clear of the crane, and rejoins the loop.
	// ---------------------------------------------------------------------------------------------
	{
		FVector2D Home; double HomeYaw = 0.0;
		const int32 W1 = ShuttleIndexOf(TEXT("FreqShuttleW1")), W2 = ShuttleIndexOf(TEXT("FreqShuttleW2"));
		if (Placed(2, Home, HomeYaw) && W1 >= 0 && W2 >= 0)
		{
			auto Base = [&](const TCHAR* JobId, const TCHAR* RoundName)
			{
				FFreqServiceRun Run;
				Run.TruckIndex = 2;
				Run.ActorId = TEXT("service_truck_fuel_two");
				Run.JobId = JobId;
				Run.RoundName = RoundName;
				Run.DisplayName = TEXT("Fuel truck two");
				Run.VerbBase = TEXT("refuel"); Run.VerbIng = TEXT("refuelling"); Run.VerbPast = TEXT("refuelled");
				Run.HomeName = TEXT("west fuel standby berth");
				Run.Description = TEXT("Fuel truck two: assigned semi and tote-forklift service from the west standby berth");
				Run.HoldSeconds = 50.0;
				return Run;
			};
			// Semi two's tractor: its stop on the x -7000 leg beside the measured cab (when the semi is docked).
			const int32 StationIndex = 1;
			double SemiStopY = -1.0;
			if (SemiStations.IsValidIndex(StationIndex) && SemiStations[StationIndex].Doorway >= 0 && SemiStations[StationIndex].Root && SemiStations[StationIndex].Assembly.CabBounds.IsValid)
			{
				const FBox Cab = SemiStations[StationIndex].Assembly.CabBounds.TransformBy(SemiStations[StationIndex].Root->GetComponentTransform());
				SemiStopY = FMath::Clamp(Cab.GetCenter().Y, ToteSpurY + R + 100.0, WestLoopNorthY - R - 100.0);
			}
			// Out of the depot and round to the loop's east leg (x -7000, y 9400, heading south).
			auto LoopToEastLeg = [&](FFreqServiceRun& Run, FPlanBuilder& Plan)
			{
				const double EntryRadius = Home.Y - WestLoopSouthY;
				Plan.Arc(-90.0, EntryRadius);
				Plan.Line((WestFuelStationX - EntryRadius) - (WestLoopWestX + R)).Arc(-90.0, R);
				Run.Stops.Add(OwnService(false, TEXT("service_truck_fuel_two"), Plan.Distance + (WestServiceBayStopY - (WestLoopSouthY + R))));
				Plan.Line((WestLoopNorthY - R) - (WestLoopSouthY + R)).Arc(-90.0, R);
				Plan.Line((WestFuelStationX - R) - (WestLoopWestX + R)).Arc(-90.0, R);
				if (SemiStopY > 0.0)
				{
					const FFreqSemiStation& Station = SemiStations[StationIndex];
					FStop Semi;
					Semi.Kind = EKind::Machine;
					Semi.bOptional = true;
					Semi.StationIndex = StationIndex;
					Semi.MachineId = Station.Label;
					Semi.CustomerKey = FString::Printf(TEXT("fuel:%s"), *Station.Label);
					Semi.Label = FString::Printf(TEXT("terminal semi two at doorway %d"), Station.Doorway);
					Semi.ShortLabel = TEXT("semi two");
					Semi.DistanceCm = Plan.Distance + ((WestLoopNorthY - R) - SemiStopY);
					Semi.HoldSecondsOverride = 50.0;
					Run.Stops.Add(Semi);
				}
			};
			// Tote round: the tote pair's stands are reached only once both have parked (the pocket the
			// truck turns in is their corner's neighbour).
			{
				FFreqServiceRun Run = Base(TEXT("mobile_refuelling_totes"), TEXT("tote spur round"));
				FPlanBuilder Plan;
				LoopToEastLeg(Run, Plan);
				Plan.Line((WestLoopNorthY - R) - (ToteSpurY + R)).Arc(90.0, R);
				Plan.Line(ToteSpurStopX - (WestFuelStationX + R));
				Run.Stops.Add(FuelShuttle(W2, Plan.Distance, false));
				Run.Stops.Add(FuelShuttle(W1, Plan.Distance, false));
				Plan.Arc(90.0, ToteTurnRadiusCm, true).Arc(90.0, ToteTurnRadiusCm);
				Plan.Line((ToteSpurStopX - 2.0 * ToteTurnRadiusCm) - (WestFuelStationX + R)).Arc(90.0, R);
				Plan.Line((ToteSpurY - R) - WestFuelStationY);
				Run.Stops.Add(Depot(false, Plan.Distance));
				Plan.Line(WestFuelStationY - Home.Y);
				Run.TriggerKeys = { FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[W1].ActorId), FString::Printf(TEXT("fuel:%s"), YardShuttleSpecs[W2].ActorId) };
				Run.bTriggerNeedsAll = true;
				AddRound(Run, Home, HomeYaw, Plan);
			}
			// West loop round: own service at the west bay, semi two, the depot.
			{
				FFreqServiceRun Run = Base(TEXT("mobile_refuelling_two"), TEXT("west loop round"));
				FPlanBuilder Plan;
				LoopToEastLeg(Run, Plan);
				Plan.Line((WestLoopNorthY - R) - WestFuelStationY);
				Run.Stops.Add(Depot(false, Plan.Distance));
				Plan.Line(WestFuelStationY - Home.Y);
				if (SemiStopY > 0.0) Run.TriggerKeys.Add(FString::Printf(TEXT("fuel:%s"), *SemiStations[StationIndex].Label));
				AddRound(Run, Home, HomeYaw, Plan);
			}
		}
		else Unplaced(2, TEXT("service_truck_fuel_two"), TEXT("Fuel truck two"));
	}
	if (!bMaintenanceRounds)
	{
		// Without the maintenance truck nobody inspects the north shuttles: they start unheld.
		ServiceVisits.Reset();
	}
	bServiceRunsTicking = true;
	UpdateActorTickNeed();
}

// -------------------------------------------------------------------------------------------------
// Duty rounds (round 5, September 22, 2026): each service truck keeps working for the whole run.
// -------------------------------------------------------------------------------------------------

bool AFrequencyHarborSiteActor::IsCustomerDue(const FString& Key) const
{
	// This demonstration has finite assigned stock and no measured resource consumption
	// after service. A clock cannot create another fuel or maintenance assignment.
	return !CustomerLastServed.Contains(Key);
}

bool AFrequencyHarborSiteActor::IsStopDue(const FFreqServiceRun::FStop& Stop) const
{
	using EKind = FFreqServiceRun::FStop::EKind;
	if (Stop.bServicePad || Stop.Kind == EKind::DepotLoad) return true;
	// A continuously working shuttle uses its fuel: it is due again after each full set it stores in the hub. That is
	// also when its row stands empty, which the south round's turn needs (run 37: due at the end of the return pass, with
	// every pallet back in the row, the truck stood 23 minutes at the pocket's mouth giving way to them).
	if (const FFreqForkliftHandoff* Job = ContinuousShuttleOf(Stop))
		return Job->GetStoredPasses() > CustomerServedCycles.FindRef(Stop.CustomerKey);
	return Stop.CustomerKey.IsEmpty() || IsCustomerDue(Stop.CustomerKey);
}

const FFreqForkliftHandoff* AFrequencyHarborSiteActor::ContinuousShuttleOf(const FFreqServiceRun::FStop& Stop) const
{
	using EKind = FFreqServiceRun::FStop::EKind;
	if (Stop.Kind != EKind::Machine || Stop.bServicePad || !YardShuttles.IsValidIndex(Stop.ShuttleIndex)) return nullptr;
	const FFreqForkliftHandoff& Job = YardShuttles[Stop.ShuttleIndex];
	return Job.IsContinuous() ? &Job : nullptr;
}

bool AFrequencyHarborSiteActor::IsTurnPocketClear(const FFreqServiceRun& Run) const
{
	if (!Run.TurnPocket.bIsValid) return true;
	for (const FFreqForkliftHandoff& Job : YardShuttles)
		for (const FVector& Pallet : Job.GetPalletLocations())
			if (Run.TurnPocket.IsInside(FVector2D(Pallet))) return false;
	return true;
}

bool AFrequencyHarborSiteActor::IsStopServiceable(const FFreqServiceRun::FStop& Stop) const
{
	using S = FFreqForkliftHandoff::EStage;
	if (const FFreqForkliftHandoff* Job = ContinuousShuttleOf(Stop))
		return Job->GetStage() != S::Blocked && Job->GetStage() != S::Create && !Job->IsOnServiceTrip();
	return IsStopReady(Stop);
}

bool AFrequencyHarborSiteActor::IsStopReady(const FFreqServiceRun::FStop& Stop) const
{
	using EKind = FFreqServiceRun::FStop::EKind;
	using S = FFreqForkliftHandoff::EStage;
	if (Stop.bServicePad)
	{
		// The pad is worked once a north shuttle has finished its pallets and begun its service trip.
		const int32 Visit = CurrentServiceVisit();
		return Visit >= 0 && ServiceVisits[Visit].bBegun;
	}
	switch (Stop.Kind)
	{
	case EKind::DepotLoad:
	case EKind::OwnService:
		return true;
	case EKind::TruckRefuel:
		return IsTruckStandingAtHome(Stop.TargetTruckIndex);
	case EKind::Inspection:
		if (!YardShuttles.IsValidIndex(Stop.ShuttleIndex)) return false;
		// Pre-shift: the machine stands held at its stand. Planned checks: parked, and its post-shift
		// service (if it has one) is over, so the check never competes with a pad visit.
		if (Stop.ReleaseShuttleIndex >= 0) return YardShuttles[Stop.ShuttleIndex].IsStartHeld();
		return YardShuttles[Stop.ShuttleIndex].GetStage() == S::Done && !YardShuttles[Stop.ShuttleIndex].IsOnServiceTrip() && CurrentServiceVisit() < 0;
	default:
		break;
	}
	// A docked semi's tractor is ready for its fuel from the start of the shift (October 2, 2026). Its tank
	// filler is at the cab, 23 m from the trailer's rear where the warehouse loader works, so the hose and
	// the loading never meet; waiting for the third load left fuel truck two standing at its berth for the
	// first part of every run (project owner: a truck "at a static place" with no assignment).
	if (Stop.StationIndex >= 0)
		return SemiStations.IsValidIndex(Stop.StationIndex) && SemiStations[Stop.StationIndex].Doorway >= 0
			&& SemiStations[Stop.StationIndex].Root;
	if (Stop.ShuttleIndex >= 0)
		return YardShuttles.IsValidIndex(Stop.ShuttleIndex) && YardShuttles[Stop.ShuttleIndex].GetStage() == S::Done && !YardShuttles[Stop.ShuttleIndex].IsOnServiceTrip();
	return true;
}

bool AFrequencyHarborSiteActor::IsTruckStandingAtHome(int32 TruckIndex) const
{
	if (!ServiceTrucks.IsValidIndex(TruckIndex) || !TruckHomeTransforms.IsValidIndex(TruckIndex)) return false;
	if (GetTruckActiveRound(TruckIndex) >= 0) return false;
	const FFreqStaticVehicle& Vehicle = ServiceTrucks[TruckIndex];
	return Vehicle.bPlaced && Vehicle.Root && Vehicle.Root->GetComponentLocation().Equals(TruckHomeTransforms[TruckIndex].GetLocation(), 20.0);
}

bool AFrequencyHarborSiteActor::IsTruckBeingServed(int32 TruckIndex) const
{
	using EKind = FFreqServiceRun::FStop::EKind;
	for (int32 Truck = 0; Truck < TruckActiveRound.Num(); ++Truck)
	{
		if (Truck == TruckIndex || !ServiceRuns.IsValidIndex(TruckActiveRound[Truck])) continue;
		const FFreqServiceRun& Run = ServiceRuns[TruckActiveRound[Truck]];
		if (!Run.Stops.IsValidIndex(Run.NextStop)) continue;
		const FFreqServiceRun::FStop& Stop = Run.Stops[Run.NextStop];
		if (Stop.Kind == EKind::TruckRefuel && Stop.TargetTruckIndex == TruckIndex && Run.bStopDecided && Run.bServeCurrentStop) return true;
	}
	return false;
}

int32 AFrequencyHarborSiteActor::NextServedStop(const FFreqServiceRun& Run) const
{
	for (int32 Index = Run.NextStop; Run.Stops.IsValidIndex(Index); ++Index)
	{
		const FFreqServiceRun::FStop& Stop = Run.Stops[Index];
		if (Index == Run.NextStop && Run.bStopDecided)
		{
			if (Run.bServeCurrentStop) return Index;
			continue;
		}
		if (!Stop.bOptional || (IsStopDue(Stop) && IsStopReady(Stop))) return Index;
	}
	return -1;
}

FString AFrequencyHarborSiteActor::TruckStandbyText(int32 TruckIndex, bool bShort) const
{
	// Standby names remaining assigned work. Satisfied customers do not become due on a timer.
	const FFreqServiceRun* Any = nullptr;
	TArray<FString> Working;
	for (const FFreqServiceRun& Run : ServiceRuns)
	{
		if (Run.TruckIndex != TruckIndex || !Run.bDutyRound || Run.State == TEXT("unavailable")) continue;
		if (!Any) Any = &Run;
		for (const FFreqServiceRun::FStop& Stop : Run.Stops)
		{
			const FString Key = Stop.bServicePad ? FString(TEXT("pad")) : Stop.CustomerKey;
			if (!Run.TriggerKeys.Contains(Key)) continue;
			if (!IsStopDue(Stop) || (Stop.bServicePad && CurrentServiceVisit() < 0)) continue;
			if (!IsStopReady(Stop))
			{
				if (Stop.bServicePad) Working.AddUnique(TEXT("the north shuttles (post-shift service)"));
				else if (Stop.Kind != FFreqServiceRun::FStop::EKind::TruckRefuel && !Stop.CustomerKey.StartsWith(TEXT("once:"))) Working.AddUnique(Stop.ShortLabel);
				continue;
			}
		}
	}
	if (!Any) return TEXT("No duty round is defined for this truck");
	const FString Home = Any->HomeName;
	if (IsTruckBeingServed(TruckIndex))
		return bShort ? FString::Printf(TEXT("%s: being refuelled at its stand"), *Any->DisplayName)
			: FString::Printf(TEXT("%s: at the %s, being refuelled by the fuel truck"), *Any->DisplayName, *Home);
	FString Clause;
	if (!Working.IsEmpty())
	{
		FString List;
		for (int32 Index = 0; Index < Working.Num(); ++Index)
			List += (Index == 0 ? TEXT("") : Index + 1 == Working.Num() ? TEXT(" and ") : TEXT(", ")) + Working[Index];
		Clause = FString::Printf(TEXT("on call at the %s while %s %s on shift"), *Home, *List, Working.Num() == 1 ? TEXT("is") : TEXT("are"));
	}
	else Clause = FString::Printf(TEXT("assigned customers serviced; available for new work at the %s"), *Home);
	if (bShort) return FString::Printf(TEXT("%s: available at the %s"), *Any->DisplayName, *Home);
	return FString::Printf(TEXT("%s: %s"), *Any->DisplayName, *Clause).Left(240);
}

void AFrequencyHarborSiteActor::StartDutyRound(int32 RunIndex)
{
	if (!ServiceRuns.IsValidIndex(RunIndex)) return;
	FFreqServiceRun& Run = ServiceRuns[RunIndex];
	Run.DistanceCm = 0.0;
	Run.NextStop = 0;
	Run.HeldSeconds = 0.0;
	Run.DriveSpeedCmPerSec = 0.0;
	Run.MeasuredSpeedCmPerSec = 0.0;
	Run.ServedStops.Reset();
	Run.bReturning = false;
	Run.bStopDecided = false;
	Run.bServeCurrentStop = false;
	Run.HoseStop = -1;
	// Re-measured from where the truck actually stands: a round starts only at the truck's home, and it
	// is initialized here, in the same tick, so the truck is never reported moving before its route
	// (and so its target) exists. The survey rejected exactly that record on September 22 (run
	// survey-20260923T033440-E0ADE6B2, sequence 570: a moving truck with no targetCm).
	Run.bInitialized = false;
	if (!InitializeServiceRun(Run))
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ duty %s: %s cannot start: %s"), *Run.ActorId, *Run.RoundName, *Run.Reason);
		return;
	}
	if (TruckActiveRound.IsValidIndex(Run.TruckIndex)) TruckActiveRound[Run.TruckIndex] = RunIndex;
	FString Due;
	for (const FFreqServiceRun::FStop& Stop : Run.Stops)
	{
		const FString Key = Stop.bServicePad ? FString(TEXT("pad")) : Stop.CustomerKey;
		if (Run.TriggerKeys.Contains(Key) && IsStopDue(Stop) && IsStopServiceable(Stop)) Due += FString::Printf(TEXT(" %s"), *Stop.MachineId);
	}
	UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: starts its %s (round %d) at clock %.0f s; due:%s"),
		*Run.ActorId, *Run.RoundName, Run.CompletedRounds + 1, ServiceClockSeconds, *Due);
	SetServiceRunState(Run, TEXT("moving"));
}

void AFrequencyHarborSiteActor::TickServiceDuty(double DeltaSeconds)
{
	if (DeltaSeconds <= 0.0 || TruckActiveRound.IsEmpty()) return;
	ServiceClockSeconds += DeltaSeconds;
	for (int32 Truck = 0; Truck < TruckActiveRound.Num(); ++Truck)
	{
		const int32 Active = TruckActiveRound[Truck];
		if (ServiceRuns.IsValidIndex(Active))
		{
			FFreqServiceRun& Run = ServiceRuns[Active];
			TickDutyRound(Run, DeltaSeconds);
			if (Run.State == TEXT("complete"))
			{
				++Run.CompletedRounds;
				FString Served;
				for (const int32 Index : Run.ServedStops) if (Run.Stops.IsValidIndex(Index)) Served += FString::Printf(TEXT(" %s"), *Run.Stops[Index].MachineId);
				UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: %s complete (round %d) at clock %.0f s; served:%s; back at the %s"),
					*Run.ActorId, *Run.RoundName, Run.CompletedRounds, ServiceClockSeconds, *Served, *Run.HomeName);
				StowHoses(Truck);
				TruckActiveRound[Truck] = -1;
				Run.State = TEXT("waiting");
				Run.Reason = TEXT("On call");
			}
			else if (Run.State == TEXT("unavailable"))
			{
				StowHoses(Truck);
				TruckActiveRound[Truck] = -1;
				UE_LOG(LogTemp, Warning, TEXT("FREQ duty %s: %s unavailable: %s"), *Run.ActorId, *Run.RoundName, *Run.Reason);
			}
			if (TruckActiveRound[Truck] >= 0) continue;
		}
		// Standing at home: the first due round in this truck's priority order. A truck another truck is
		// refuelling stays put until the hose is off.
		if (IsTruckBeingServed(Truck)) continue;
		for (int32 Index = 0; Index < ServiceRuns.Num(); ++Index)
		{
			const FFreqServiceRun& Candidate = ServiceRuns[Index];
			if (!Candidate.bDutyRound || Candidate.TruckIndex != Truck || Candidate.State == TEXT("unavailable")) continue;
			int32 Triggers = 0, DueTriggers = 0;
			for (const FFreqServiceRun::FStop& Stop : Candidate.Stops)
			{
				const FString Key = Stop.bServicePad ? FString(TEXT("pad")) : Stop.CustomerKey;
				if (!Candidate.TriggerKeys.Contains(Key)) continue;
				++Triggers;
				if (IsStopDue(Stop) && IsStopServiceable(Stop)) ++DueTriggers;
			}
			if (Triggers > 0 && (Candidate.bTriggerNeedsAll ? DueTriggers == Triggers : DueTriggers > 0) && IsTurnPocketClear(Candidate))
			{
				StartDutyRound(Index);
				break;
			}
		}
	}
}

void AFrequencyHarborSiteActor::TickDutyRound(FFreqServiceRun& Run, double DeltaSeconds)
{
	using EKind = FFreqServiceRun::FStop::EKind;
	Run.MeasuredSpeedCmPerSec = 0.0;
	if (DeltaSeconds <= 0.0 || Run.State == TEXT("complete") || Run.State == TEXT("unavailable")) return;
	if (!Run.bInitialized && !InitializeServiceRun(Run)) return;
	FFreqStaticVehicle* Vehicle = ServiceTrucks.IsValidIndex(Run.TruckIndex) ? &ServiceTrucks[Run.TruckIndex] : nullptr;
	if (!Vehicle || !Vehicle->Root) return;
	auto AdvanceStop = [&Run]()
	{
		++Run.NextStop;
		Run.bStopDecided = false;
		Run.bServeCurrentStop = false;
		Run.HeldSeconds = 0.0;
	};
	// Stops are decided once they come within braking distance: a required stop is always served; an
	// optional one only when its customer is due and ready, otherwise the truck drives past it.
	constexpr double DecisionDistanceCm = 400.0;
	while (Run.Stops.IsValidIndex(Run.NextStop) && !Run.bStopDecided && Run.Stops[Run.NextStop].DistanceCm - Run.DistanceCm <= DecisionDistanceCm)
	{
		const FFreqServiceRun::FStop& Stop = Run.Stops[Run.NextStop];
		Run.bStopDecided = true;
		Run.bServeCurrentStop = !Stop.bOptional || (IsStopDue(Stop) && IsStopServiceable(Stop));
		if (!Run.bServeCurrentStop)
		{
			UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: drives past %s (%s)"), *Run.ActorId, *Stop.Label,
				!IsStopServiceable(Stop) ? TEXT("not ready: still working or away") : ContinuousShuttleOf(Stop)
				? TEXT("not due: no full set stored since its last refuel") : TEXT("assigned service already completed"));
			AdvanceStop();
		}
		else if (ContinuousShuttleOf(Stop))
			// The shuttle keeps storing until the truck is here (run 35: asked at the round's start, W1 stood 5.5 minutes
			// while the truck served W2). It finishes the trip it is on and parks; the truck waits beside its stand.
			YardShuttles[Stop.ShuttleIndex].RequestBreak(FString::Printf(TEXT("its refuel by %s"), *Run.ActorId));
	}
	if (Run.Stops.IsValidIndex(Run.NextStop) && Run.bStopDecided && Run.DistanceCm >= Run.Stops[Run.NextStop].DistanceCm - 1e-6)
	{
		FFreqServiceRun::FStop& Stop = Run.Stops[Run.NextStop];
		Run.DriveSpeedCmPerSec = 0.0;
		if (Stop.bServicePad)
		{
			// The maintenance zone's pad: service each north shuttle that parks on the pad for the hold,
			// release it to its stand, stay for the next visit; continue the round once every visit is done.
			const int32 Visit = CurrentServiceVisit();
			if (Visit < 0)
			{
				StowHoses(Run.TruckIndex);
				Run.HoseStop = -1;
				Run.ServedStops.AddUnique(Run.NextStop);
				AdvanceStop();
				return;
			}
			FFreqServiceVisit& Current = ServiceVisits[Visit];
			FFreqForkliftHandoff* Job = YardShuttles.IsValidIndex(Current.ShuttleIndex) ? &YardShuttles[Current.ShuttleIndex] : nullptr;
			if (!Current.bBegun)
			{
				SetServiceRunState(Run, TEXT("waiting"), FString::Printf(TEXT("At the service pad, waiting for %s to finish its pallets"), *Current.ShortName));
				return;
			}
			if (!Job || !Job->IsOnServicePad())
			{
				if (Run.HoseStop >= 0) { StowHoses(Run.TruckIndex); Run.HoseStop = -1; }
				SetServiceRunState(Run, TEXT("waiting"), Current.bServiced
					? FString::Printf(TEXT("At the service pad; %s is returning to its stand"), *Current.ShortName)
					: FString::Printf(TEXT("At the service pad, waiting for %s to arrive"), *Current.ShortName));
				return;
			}
			if (Current.bServiced) { SetServiceRunState(Run, TEXT("working")); return; }
			LayStopHoses(Run, Stop);
			Run.HoseStop = Run.NextStop;
			Run.HeldSeconds += DeltaSeconds;
			SetServiceRunState(Run, TEXT("working"));
			if (Run.HeldSeconds < Run.HoldSeconds) return;
			Current.bServiced = true;
			Run.HeldSeconds = 0.0;
			StowHoses(Run.TruckIndex);
			Run.HoseStop = -1;
			if (YardShuttleSpecs[Current.ShuttleIndex].ActorId) MarkCustomerServed(FString::Printf(TEXT("inspect:%s"), YardShuttleSpecs[Current.ShuttleIndex].ActorId));
			Job->ReleaseFromServicePad();
			UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: %s serviced on the pad; released to its stand"), *Run.ActorId, *Current.ShortName);
			return;
		}
		if (!IsStopReady(Stop))
		{
			// A continuous shuttle finishes the trip it is on and parks at its stand for the hose.
			if (ContinuousShuttleOf(Stop) && IsStopServiceable(Stop))
			{
				YardShuttles[Stop.ShuttleIndex].RequestBreak(FString::Printf(TEXT("its refuel by %s"), *Run.ActorId));
				SetServiceRunState(Run, TEXT("waiting"), FString::Printf(TEXT("Beside %s, waiting for it to park after its trip"), *Stop.Label));
				return;
			}
			if (Stop.bOptional)
			{
				// The customer left before the truck got there (a truck called away, a machine restarted).
				UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: %s no longer ready on arrival; continues"), *Run.ActorId, *Stop.Label);
				StowHoses(Run.TruckIndex);
				Run.HoseStop = -1;
				AdvanceStop();
				return;
			}
			SetServiceRunState(Run, TEXT("waiting"), FString::Printf(TEXT("Beside %s, waiting for it to be ready"), *Stop.Label));
			return;
		}
		LayStopHoses(Run, Stop);
		Run.HoseStop = Run.NextStop;
		Run.HeldSeconds += DeltaSeconds;
		SetServiceRunState(Run, TEXT("working"));
		const double Hold = Stop.HoldSecondsOverride >= 0.0 ? Stop.HoldSecondsOverride : Run.HoldSeconds;
		if (Run.HeldSeconds < Hold) return;
		if (!Stop.CustomerKey.IsEmpty()) MarkCustomerServed(Stop.CustomerKey);
		if (YardShuttles.IsValidIndex(Stop.ReleaseShuttleIndex)) YardShuttles[Stop.ReleaseShuttleIndex].SetStartHold(false);
		if (const FFreqForkliftHandoff* Served = ContinuousShuttleOf(Stop))
		{
			// Refuelled for the sets it has stored; due again after its next one. Back to work at once.
			CustomerServedCycles.Add(Stop.CustomerKey, Served->GetStoredPasses());
			YardShuttles[Stop.ShuttleIndex].ResumeCycle();
		}
		Run.ServedStops.AddUnique(Run.NextStop);
		UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: %s done at %s (%.0f s hold, clock %.0f s)"), *Run.ActorId,
			Stop.Kind == EKind::DepotLoad ? TEXT("load") : Stop.Kind == EKind::OwnService ? TEXT("own service") : Stop.Kind == EKind::Inspection ? TEXT("inspection") : TEXT("refuel"),
			*Stop.Label, Hold, ServiceClockSeconds);
		StowHoses(Run.TruckIndex);
		Run.HoseStop = -1;
		AdvanceStop();
		return;
	}
	// The lap closes where it began: at the truck's home, facing the way it left.
	if (!Run.Stops.IsValidIndex(Run.NextStop) && Run.DistanceCm >= Run.Route.TotalDistanceCm - 1e-6)
	{
		Run.DriveSpeedCmPerSec = 0.0;
		SetServiceRunState(Run, TEXT("complete"));
		return;
	}
	// Drive to the next stop, the next change of direction (a two-point turn stops before it backs), or home.
	double Destination = Run.Stops.IsValidIndex(Run.NextStop) ? Run.Stops[Run.NextStop].DistanceCm : Run.Route.TotalDistanceCm;
	Destination = FMath::Min(Destination, Run.Route.NextDirectionChange(Run.DistanceCm));
	const double Remaining = FMath::Max(0.0, Destination - Run.DistanceCm);
	const bool bBacking = Run.Route.At(FMath::Min(Run.DistanceCm + 1.0, Run.Route.TotalDistanceCm)).bReverse;
	const double Dt = FMath::Min(DeltaSeconds, 0.1);
	constexpr double Acceleration = 60.0;
	const double MaxSpeed = bBacking ? Run.ReturnSpeedCmPerSec : Run.MaxSpeedCmPerSec;
	const double SafeSpeed = FMath::Min(MaxSpeed, FMath::Sqrt(2.0 * Acceleration * Remaining));
	const double NextSpeed = FMath::Min(SafeSpeed, Run.DriveSpeedCmPerSec + Acceleration * Dt);
	const double Step = FMath::Min(Remaining, FMath::Max(1.0, NextSpeed) * Dt);
	FTransform NextTransform;
	FBox NextFootprint;
	FString Reason;
	if (!VehicleRoutePose(*Vehicle, Run.Route, Run.LocalFrontYaw, Run.DistanceCm + Step, NextTransform, NextFootprint, Reason))
	{
		Run.DriveSpeedCmPerSec = 0.0;
		SetServiceRunState(Run, TEXT("blocked"), Reason);
		return;
	}
	Reason = VehicleRouteBlockerOriented(*Vehicle, Vehicle->Root->GetComponentTransform(), NextTransform);
	if (!Reason.IsEmpty())
	{
		// Another vehicle in the path is traffic: the truck gives way and waits. Anything else is a blocked route.
		Run.DriveSpeedCmPerSec = 0.0;
		const bool bVehicle = Reason.StartsWith(TEXT("service_truck")) || Reason.StartsWith(TEXT("ServiceTruckV1_"))
			|| Reason.StartsWith(TEXT("forklift")) || Reason.StartsWith(TEXT("Freq")) || Reason.StartsWith(TEXT("terminal_semi"));
		SetServiceRunState(Run, bVehicle ? TEXT("waiting") : TEXT("blocked"), bVehicle
			? FString::Printf(TEXT("Giving way: %s is in its path"), *Reason)
			: FString::Printf(TEXT("Waiting for route clearance: %s"), *Reason));
		return;
	}
	const FVector Before = Vehicle->Root->GetComponentLocation();
	Vehicle->Root->SetWorldTransform(NextTransform, false, nullptr, ETeleportType::None);
	Vehicle->WorldFootprint = NextFootprint;
	Run.MeasuredSpeedCmPerSec = FVector::Distance(Before, Vehicle->Root->GetComponentLocation()) / DeltaSeconds;
	Run.DriveSpeedCmPerSec = NextSpeed;
	Run.DistanceCm = FMath::Min(Destination, Run.DistanceCm + Step);
	// Arrived where it had braked for (a stop, home, or the point where a two-point turn changes from
	// forward to backing): the truck is at rest there, so the next leg starts from standstill.
	if (Run.DistanceCm >= Destination - 1e-6) Run.DriveSpeedCmPerSec = 0.0;
	SpinVehicleWheels(*Vehicle, Run.LocalFrontYaw, Run.WheelAngleRadians, bBacking ? -Step : Step);
	SetServiceRunState(Run, NextServedStop(Run) >= 0 ? TEXT("moving") : TEXT("returning"));
}

AFrequencyHarborSiteActor::FFreqServiceRun& AFrequencyHarborSiteActor::AddDutyRoundForTest(const FFreqServiceRun& Run)
{
	if (TruckActiveRound.Num() < ServiceTrucks.Num())
	{
		TruckActiveRound.SetNum(ServiceTrucks.Num());
		for (int32& Active : TruckActiveRound) Active = -1;
	}
	if (TruckHomeTransforms.Num() < ServiceTrucks.Num()) TruckHomeTransforms.SetNum(ServiceTrucks.Num());
	if (ServiceTrucks.IsValidIndex(Run.TruckIndex) && ServiceTrucks[Run.TruckIndex].Root)
		TruckHomeTransforms[Run.TruckIndex] = ServiceTrucks[Run.TruckIndex].Root->GetComponentTransform();
	bServiceRunsTicking = true;
	SetActorTickEnabled(true);
	FFreqServiceRun& Added = ServiceRuns.Add_GetRef(Run);
	Added.bDutyRound = true;
	return Added;
}

// -------------------------------------------------------------------------------------------------
// Hose lines: a sagging chain of thin rubber tubes from the truck to what it serves, laid only while
// the work is in progress and stowed before the truck moves.
// -------------------------------------------------------------------------------------------------

void AFrequencyHarborSiteActor::EnsureServiceHoses()
{
	if (!HoseSegmentComponents.IsEmpty() || !GetWorld() || !GetWorld()->IsGameWorld()) return;
	UStaticMesh* Tube = LoadObject<UStaticMesh>(nullptr, HoseTubeMeshPath);
	if (!Tube)
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ service hoses: tube mesh %s missing; no hoses"), HoseTubeMeshPath);
		return;
	}
	UMaterialInstanceDynamic* Rubber = nullptr;
	if (const FFreqKitFinish* Finish = FreqKitFinish::Find(TEXT("HoseRubber")))
	{
		Rubber = FreqKitFinish::Material(*Finish, this);
	}
	USceneComponent* Parent = SupplyHubRoot ? SupplyHubRoot.Get() : GetRootComponent();
	const int32 Count = ServiceTruckV1Count * HoseLinesPerTruck * HoseSegmentsPerLine;
	for (int32 Index = 0; Index < Count; ++Index)
	{
		UStaticMeshComponent* Segment = NewObject<UStaticMeshComponent>(this, FName(*FString::Printf(TEXT("ServiceHoseSegment_%d"), Index)), RF_Transient);
		Segment->SetMobility(EComponentMobility::Movable);
		Segment->SetupAttachment(Parent);
		Segment->SetStaticMesh(Tube);
		Segment->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Segment->SetGenerateOverlapEvents(false);
		Segment->SetCastShadow(true);
		if (Rubber) Segment->SetMaterial(0, Rubber);
		AddInstanceComponent(Segment);
		Segment->RegisterComponent();
		Segment->SetVisibility(false);
		HoseSegmentComponents.Add(Segment);
	}
	UE_LOG(LogTemp, Display, TEXT("FREQ service hoses: %d segments (%d trucks x %d lines x %d), rubber=%s, collision=none, stowed"),
		Count, ServiceTruckV1Count, HoseLinesPerTruck, HoseSegmentsPerLine, Rubber ? TEXT("pbr") : TEXT("default"));
}

// The depot islands and the service-bay stations keep every part of their kits while a line is laid
// (October 2, 2026). Earlier rounds hid material slot 8 as "the molded rubber hose", but slot 8 is the
// green nozzle on the island kit, the machine body on the tire station and the oil tank on the lube
// station (slot 7 is the rubber, which the kits also use for tyres, holsters and fittings). While any
// truck had a line out, every island lost its nozzles and both bays lost a machine and a tank: at the
// east depot the laid line ended on a vanished nozzle beside a molded hose looping to an empty holster
// (project owner: "the fuel lines have a disconnect on the fuel station east"). A laid line now ends on a
// part that stays drawn: the dispenser nozzle's spout, the reel's anchor, or the served vehicle's inlet.

void AFrequencyHarborSiteActor::LayHose(int32 TruckIndex, int32 Line, const FVector& From, const FVector& To)
{
	EnsureServiceHoses();
	const int32 Base = (TruckIndex * HoseLinesPerTruck + Line) * HoseSegmentsPerLine;
	if (!HoseSegmentComponents.IsValidIndex(Base) || !HoseSegmentComponents.IsValidIndex(Base + HoseSegmentsPerLine - 1)) return;
	// A hose hangs between its ends and lies on the apron where it is long enough to reach it.
	const double GroundZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm + HoseRestAboveApronCm;
	const double Sag = FMath::Min(0.35 * FVector::Dist2D(From, To), 160.0);
	constexpr double DiameterCm = 8.0;
	TArray<FVector, TInlineAllocator<HoseSegmentsPerLine + 1>> Points;
	for (int32 Index = 0; Index <= HoseSegmentsPerLine; ++Index)
	{
		const double T = static_cast<double>(Index) / HoseSegmentsPerLine;
		FVector Point = FMath::Lerp(From, To, T);
		Point.Z = FMath::Max(Point.Z - Sag * 4.0 * T * (1.0 - T), GroundZ);
		Points.Add(Point);
	}
	for (int32 Index = 0; Index < HoseSegmentsPerLine; ++Index)
	{
		UStaticMeshComponent* Segment = HoseSegmentComponents[Base + Index];
		if (!Segment) continue;
		const FVector A = Points[Index], B = Points[Index + 1];
		const double Length = FVector::Distance(A, B);
		if (Length < 0.5) { Segment->SetVisibility(false); continue; }
		// The engine cylinder is 100 cm tall and 100 cm across about its centre, along its local Z.
		Segment->SetWorldTransform(FTransform(FRotationMatrix::MakeFromZ((B - A) / Length).Rotator(), (A + B) * 0.5,
			FVector(DiameterCm / 100.0, DiameterCm / 100.0, (Length + 1.5) / 100.0)));
		Segment->SetVisibility(true);
	}
}

TArray<FVector> AFrequencyHarborSiteActor::LayHosePath(int32 TruckIndex, int32 Line, const TArray<FVector>& Anchors, const TArray<double>* LegSag)
{
	EnsureServiceHoses();
	const int32 Base = (TruckIndex * HoseLinesPerTruck + Line) * HoseSegmentsPerLine;
	if (Anchors.Num() < 2 || !HoseSegmentComponents.IsValidIndex(Base)
		|| !HoseSegmentComponents.IsValidIndex(Base + HoseSegmentsPerLine - 1)) return {};
	const int32 Legs = Anchors.Num() - 1;
	if (Legs > HoseSegmentsPerLine) { LayHose(TruckIndex, Line, Anchors[0], Anchors.Last()); return {}; }
	// The line's segments are shared out by leg length, at least one per leg; each leg hangs between its
	// ends exactly as LayHose hangs a whole line and lies on the apron where it reaches it.
	TArray<double> Lengths;
	double Total = 0.0;
	for (int32 Leg = 0; Leg < Legs; ++Leg) { Lengths.Add(FVector::Distance(Anchors[Leg], Anchors[Leg + 1])); Total += Lengths.Last(); }
	TArray<int32> Counts;
	Counts.Init(1, Legs);
	for (int32 Spare = HoseSegmentsPerLine - Legs; Spare > 0; --Spare)
	{
		int32 Longest = 0;
		for (int32 Leg = 1; Leg < Legs; ++Leg)
			if (Lengths[Leg] / Counts[Leg] > Lengths[Longest] / Counts[Longest]) Longest = Leg;
		++Counts[Longest];
	}
	const double GroundZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm + HoseRestAboveApronCm;
	constexpr double DiameterCm = 8.0;
	TArray<FVector> Points;
	Points.Add(Anchors[0]);
	for (int32 Leg = 0; Leg < Legs; ++Leg)
	{
		const FVector& From = Anchors[Leg];
		const FVector& To = Anchors[Leg + 1];
		const double Hang = LegSag && LegSag->IsValidIndex(Leg) ? (*LegSag)[Leg] : 1.0;
		const double Sag = Hang * FMath::Min(0.35 * FVector::Dist2D(From, To), 160.0);
		for (int32 Index = 1; Index <= Counts[Leg]; ++Index)
		{
			const double T = static_cast<double>(Index) / Counts[Leg];
			FVector Point = FMath::Lerp(From, To, T);
			Point.Z = FMath::Max(Point.Z - Sag * 4.0 * T * (1.0 - T), FMath::Min(GroundZ, FMath::Min(From.Z, To.Z)));
			Points.Add(Point);
		}
	}
	for (int32 Index = 0; Index < HoseSegmentsPerLine; ++Index)
	{
		UStaticMeshComponent* Segment = HoseSegmentComponents[Base + Index];
		if (!Segment) continue;
		if (!Points.IsValidIndex(Index + 1)) { Segment->SetVisibility(false); continue; }
		const FVector A = Points[Index], B = Points[Index + 1];
		const double Length = FVector::Distance(A, B);
		if (Length < 0.5) { Segment->SetVisibility(false); continue; }
		// The engine cylinder is 100 cm tall and 100 cm across about its centre, along its local Z.
		Segment->SetWorldTransform(FTransform(FRotationMatrix::MakeFromZ((B - A) / Length).Rotator(), (A + B) * 0.5,
			FVector(DiameterCm / 100.0, DiameterCm / 100.0, (Length + 1.5) / 100.0)));
		Segment->SetVisibility(true);
	}
	return Points;
}

AFrequencyHarborSiteActor::FHoseInlet AFrequencyHarborSiteActor::StopHoseInlet(const FFreqServiceRun::FStop& Stop, const FVector& From) const
{
	using EKind = FFreqServiceRun::FStop::EKind;
	FHoseInlet Inlet;
	// The forklift's LPG cylinder fill valve, measured from the installed kit's brass valve.
	if (Stop.Kind == EKind::Machine && !Stop.bServicePad && YardShuttles.IsValidIndex(Stop.ShuttleIndex))
	{
		const FFreqForkliftMachine& Machine = YardShuttles[Stop.ShuttleIndex].GetMachine();
		if (Machine.GetRoot() && Machine.GetLocalBounds().IsValid && Machine.GetFuelPortWorld(Inlet.Port, Inlet.Outward))
		{
			Inlet.Body = Machine.GetRoot()->GetComponentTransform();
			Inlet.LocalBounds = Machine.GetLocalBounds();
			Inlet.Name = TEXT("LPG fill valve");
			Inlet.ValveMachine = &Machine;
			Inlet.bValid = true;
		}
		return Inlet;
	}
	// The chassis tank filler of a semi tractor or a service truck. The kits put the tanks between the steer
	// tyre and the drive tandem (library/blender/build_terminal_semi_v20.py: one tank at x -0.71 m, centre
	// 1.60 m ahead of the kit origin, radius 0.34 m; build_service_truck_v2.py: tanks at x +-0.71 m, 1.50 m
	// ahead, radius 0.34 m; straps at 1.26/1.94 m and 1.14/1.86 m ahead). The filler neck stands on the
	// tank's outboard side below the cab's lower body (EnsureFillerNecks). The kit's ahead direction is read from the cab's place in the
	// assembly; the lateral axis is the kit's own x.
	auto TankFiller = [&](const USceneComponent* Root, const FFreqTerminalSemiAssembly& Assembly, bool bBothSides,
		double AheadCm, const TCHAR* Name)
	{
		if (!Root || !Assembly.CabBounds.IsValid || !Assembly.LocalBounds.IsValid) return;
		const FVector Ahead = Assembly.CabBounds.GetCenter() - Assembly.LocalBounds.GetCenter();
		if (FMath::Abs(Ahead.Y) <= FMath::Abs(Ahead.X)) return;
		const FTransform Transform = Root->GetComponentTransform();
		const double Lateral = !bBothSides ? -1.0
			: (FVector::DotProduct(From - Transform.GetLocation(), Transform.TransformVectorNoScale(FVector::XAxisVector)) >= 0.0 ? 1.0 : -1.0);
		// Both kits' cab lower body reaches 1.22 m out and, measured on the placed truck, down to 93 cm over the tank's top, so
		// the filler stands on the tank's outboard side at the tank's centre height, 83 cm up, where the tank shows below the
		// cab (run 33 measured a top filler inside the cab body; run 35 a line at 90 cm grazing the cab's underside): its
		// opening 112 cm out from the centre line, facing out; the line comes to it level from outside the truck.
		const FVector Local(Lateral * 112.0, FMath::Sign(Ahead.Y) * AheadCm, 83.0);
		Inlet.Port = Transform.TransformPosition(Local);
		Inlet.Outward = Transform.TransformVectorNoScale(FVector(Lateral, 0.0, 0.0)).GetSafeNormal2D();
		Inlet.Body = Transform;
		Inlet.LocalBounds = Assembly.LocalBounds;
		Inlet.Name = Name;
		Inlet.bValid = !Inlet.Outward.IsNearlyZero();
	};
	if (Stop.Kind == EKind::Machine && SemiStations.IsValidIndex(Stop.StationIndex))
	{
		const FFreqSemiStation& Station = SemiStations[Stop.StationIndex];
		TankFiller(Station.Root, Station.Assembly, false, 160.0, TEXT("tractor tank filler"));
	}
	else if (Stop.Kind == EKind::TruckRefuel && ServiceTrucks.IsValidIndex(Stop.TargetTruckIndex))
	{
		const FFreqStaticVehicle& Vehicle = ServiceTrucks[Stop.TargetTruckIndex];
		TankFiller(Vehicle.Root, Vehicle.Assembly, true, 150.0, TEXT("chassis tank filler"));
	}
	return Inlet;
}

namespace
{
	// Whether the apron run A-B passes through the open rectangle (served body's frame, X/Y only).
	bool HoseRunCrossesBox(const FVector2D& A, const FVector2D& B, const FBox2D& Box)
	{
		double Enter = 0.0, Exit = 1.0;
		const FVector2D Delta = B - A;
		for (int32 Axis = 0; Axis < 2; ++Axis)
		{
			const double Start = Axis == 0 ? A.X : A.Y, Step = Axis == 0 ? Delta.X : Delta.Y;
			const double Min = Axis == 0 ? Box.Min.X : Box.Min.Y, Max = Axis == 0 ? Box.Max.X : Box.Max.Y;
			if (FMath::Abs(Step) < UE_DOUBLE_SMALL_NUMBER)
			{
				if (Start <= Min || Start >= Max) return false;
				continue;
			}
			double T0 = (Min - Start) / Step, T1 = (Max - Start) / Step;
			if (T0 > T1) Swap(T0, T1);
			Enter = FMath::Max(Enter, T0);
			Exit = FMath::Min(Exit, T1);
			if (Enter >= Exit) return false;
		}
		return Exit - Enter > 1.e-4;
	}
}

TArray<FVector> AFrequencyHarborSiteActor::HosePathToInlet(const FVector& Reel, const FHoseInlet& Inlet) const
{
	const double GroundZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm + HoseRestAboveApronCm;
	const FTransform& Body = Inlet.Body;
	const FVector PortLocal = Body.InverseTransformPosition(Inlet.Port);
	const FVector OutLocal = Body.InverseTransformVectorNoScale(Inlet.Outward).GetSafeNormal2D();
	// The hose rises to the inlet beside the body: from the apron 40 cm out from the body's side, to 5 cm
	// off that side at the inlet's height, then across onto the inlet.
	const bool bAlongY = FMath::Abs(OutLocal.Y) >= FMath::Abs(OutLocal.X);
	const double Sign = bAlongY ? FMath::Sign(OutLocal.Y) : FMath::Sign(OutLocal.X);
	const FBox& Bounds = Inlet.LocalBounds;
	const double Face = bAlongY ? (Sign > 0.0 ? Bounds.Max.Y : Bounds.Min.Y) : (Sign > 0.0 ? Bounds.Max.X : Bounds.Min.X);
	auto Beside = [&](double OffsetCm)
	{
		FVector Local = PortLocal;
		if (bAlongY) Local.Y = Face + Sign * OffsetCm; else Local.X = Face + Sign * OffsetCm;
		return Body.TransformPosition(Local);
	};
	FVector Ground = Beside(40.0);
	Ground.Z = GroundZ;
	FVector Edge = Beside(5.0);
	Edge.Z = Inlet.Port.Z;
	// The apron run keeps out of the body's footprint (30 cm clear); it turns round the corners of a
	// slightly larger outline when the straight run would cross the body.
	const FBox2D Keep(FVector2D(Bounds.Min.X - 30.0, Bounds.Min.Y - 30.0), FVector2D(Bounds.Max.X + 30.0, Bounds.Max.Y + 30.0));
	const FVector2D ReelLocal(Body.InverseTransformPosition(Reel));
	const FVector2D GroundLocal(Body.InverseTransformPosition(Ground));
	TArray<FVector> Path = { Reel };
	if (HoseRunCrossesBox(ReelLocal, GroundLocal, Keep))
	{
		const FVector2D Corners[4] = {
			FVector2D(Bounds.Min.X - 40.0, Bounds.Min.Y - 40.0), FVector2D(Bounds.Max.X + 40.0, Bounds.Min.Y - 40.0),
			FVector2D(Bounds.Max.X + 40.0, Bounds.Max.Y + 40.0), FVector2D(Bounds.Min.X - 40.0, Bounds.Max.Y + 40.0) };
		TArray<FVector2D> Best;
		double BestLength = TNumericLimits<double>::Max();
		auto Consider = [&](const TArray<FVector2D>& Via)
		{
			FVector2D Previous = ReelLocal;
			double Length = 0.0;
			for (const FVector2D& Point : Via)
			{
				if (HoseRunCrossesBox(Previous, Point, Keep)) return;
				Length += FVector2D::Distance(Previous, Point);
				Previous = Point;
			}
			if (HoseRunCrossesBox(Previous, GroundLocal, Keep)) return;
			Length += FVector2D::Distance(Previous, GroundLocal);
			if (Length < BestLength) { BestLength = Length; Best = Via; }
		};
		for (int32 Corner = 0; Corner < 4; ++Corner) Consider({ Corners[Corner] });
		for (int32 Corner = 0; Corner < 4; ++Corner)
		{
			Consider({ Corners[Corner], Corners[(Corner + 1) % 4] });
			Consider({ Corners[(Corner + 1) % 4], Corners[Corner] });
		}
		for (const FVector2D& Point : Best)
		{
			FVector World = Body.TransformPosition(FVector(Point.X, Point.Y, 0.0));
			World.Z = GroundZ;
			Path.Add(World);
		}
	}
	Path.Add(Ground);
	Path.Add(Edge);
	Path.Add(Inlet.Port);
	return Path;
}

void AFrequencyHarborSiteActor::RouteHoseRoundObstacles(TArray<FVector>& Path, int32 FirstApronLeg) const
{
	UWorld* World = GetWorld();
	if (!World) return;
	// The apron legs lie between the foot of the truck's side and the point beside the served body; the last two rise to the
	// inlet. A leg that meets anything standing on the apron steps sideways round it, by the same measure MeasureHoseLine reads:
	// E1's opening pose put a straight line through the light mast's base at (5453, 6543) (2026-11-07, first live fill).
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqHoseRoute), true);
	constexpr double HoseRadiusCm = 4.0, MarginCm = 30.0, StepCm = 30.0, MostCm = 480.0;
	auto Meets = [&](const FVector& A, const FVector& B, FHitResult& Hit)
	{
		return World->SweepSingleByChannel(Hit, A, B, FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(HoseRadiusCm), Params);
	};
	for (int32 Leg = FirstApronLeg; Leg < Path.Num() - 3 && Path.Num() <= HoseSegmentsPerLine; ++Leg)
	{
		const FVector From = Path[Leg], To = Path[Leg + 1];
		FHitResult Hit;
		if (!Meets(From, To, Hit) || Hit.bStartPenetrating) continue;
		const FVector Along = (To - From).GetSafeNormal2D();
		const FVector Across(-Along.Y, Along.X, 0.0);
		FVector Around = FVector::ZeroVector;
		double BestLength = TNumericLimits<double>::Max();
		for (double Offset = StepCm; Offset <= MostCm && BestLength == TNumericLimits<double>::Max(); Offset += StepCm)
		{
			for (const double Side : { 1.0, -1.0 })
			{
				for (const double Ahead : { 0.0, 60.0, 120.0, 180.0 })
				{
					FVector Via = Hit.ImpactPoint + Along * Ahead + Across * (Side * (Offset + MarginCm));
					Via.Z = From.Z;
					FHitResult Unused;
					if (Meets(From, Via, Unused) || Meets(Via, To, Unused)) continue;
					const double Length = FVector::Dist2D(From, Via) + FVector::Dist2D(Via, To);
					if (Length < BestLength) { BestLength = Length; Around = Via; }
				}
			}
		}
		if (BestLength == TNumericLimits<double>::Max()) continue;
		Path.Insert(Around, Leg + 1);
		UE_LOG(LogTemp, Display, TEXT("FREQ hose route: round %s at (%.0f, %.0f) by way of (%.0f, %.0f)"),
			Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("unknown"), Hit.ImpactPoint.X, Hit.ImpactPoint.Y, Around.X, Around.Y);
	}
}

void AFrequencyHarborSiteActor::StowHoses(int32 TruckIndex)
{
	const int32 Base = TruckIndex * HoseLinesPerTruck * HoseSegmentsPerLine;
	for (int32 Index = 0; Index < HoseLinesPerTruck * HoseSegmentsPerLine; ++Index)
		if (HoseSegmentComponents.IsValidIndex(Base + Index) && HoseSegmentComponents[Base + Index]) HoseSegmentComponents[Base + Index]->SetVisibility(false);
}

int32 AFrequencyHarborSiteActor::GetVisibleHoseSegmentCount() const
{
	int32 Visible = 0;
	for (const TObjectPtr<UStaticMeshComponent>& Segment : HoseSegmentComponents) if (Segment && Segment->IsVisible()) ++Visible;
	return Visible;
}

FVector AFrequencyHarborSiteActor::TruckHoseReel(int32 TruckIndex, const FVector& Toward) const
{
	// The truck's hose connection: on its service body's side facing what it serves, along the body from
	// 40 % of its length behind the centre to 25 % ahead (behind the cab), 110 cm above the apron and 1 cm
	// off the body. The body part, not the whole assembly: the assembly's width is set by the mirror heads
	// (|x| 1.29..1.37 m in build_service_truck_v2.py), which left every laid hose ending about 16 cm
	// clear of the 2.50 m service body (seen at the west depot, 2026-09-29T02:01:14Z).
	if (!ServiceTrucks.IsValidIndex(TruckIndex) || !ServiceTrucks[TruckIndex].Root) return Toward;
	const FFreqStaticVehicle& Vehicle = ServiceTrucks[TruckIndex];
	const FTransform Transform = Vehicle.Root->GetComponentTransform();
	const FVector LocalFront = (Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter()).GetSafeNormal2D();
	const FVector LocalSide(-LocalFront.Y, LocalFront.X, 0.0);
	const FVector Forward = Transform.TransformVectorNoScale(LocalFront).GetSafeNormal2D();
	const FVector Side(-Forward.Y, Forward.X, 0.0);
	const FVector Extent = Vehicle.Assembly.LocalBounds.GetExtent();
	const double HalfLength = FMath::Abs(Extent.X * LocalFront.X) + FMath::Abs(Extent.Y * LocalFront.Y);
	double HalfWidth = FMath::Abs(Extent.X * LocalFront.Y) + FMath::Abs(Extent.Y * LocalFront.X);
	double BodyLateralCentre = 0.0;
	double StandOffCm = 4.0;
	for (const TObjectPtr<UStaticMeshComponent>& Part : Vehicle.Parts)
	{
		// Parts share the vehicle's baked pivot and sit on its root at identity: mesh bounds are root-local.
		const UStaticMesh* Mesh = Part ? Part->GetStaticMesh() : nullptr;
		if (!Mesh || !Mesh->GetName().Contains(TEXT("Body"))) continue;
		const FBox Body = Mesh->GetBoundingBox();
		if (!Body.IsValid) continue;
		const FVector BodyExtent = Body.GetExtent();
		HalfWidth = FMath::Abs(BodyExtent.X * LocalSide.X) + FMath::Abs(BodyExtent.Y * LocalSide.Y);
		BodyLateralCentre = FVector::DotProduct(Body.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter(), LocalSide);
		StandOffCm = 1.0;
		break;
	}
	const FVector Center = Transform.TransformPosition(Vehicle.Assembly.LocalBounds.GetCenter());
	const FVector Offset = Toward - Center;
	const double Along = FMath::Clamp(FVector::DotProduct(Offset, Forward), -0.8 * HalfLength, 0.5 * HalfLength);
	const double SideSign = FVector::DotProduct(Offset, Side) >= 0.0 ? 1.0 : -1.0;
	FVector Point = Center + Forward * Along + Side * (BodyLateralCentre + SideSign * (HalfWidth + StandOffCm));
	Point.Z = Vehicle.WorldFootprint.IsValid ? Vehicle.WorldFootprint.Min.Z + 110.0 : Center.Z;
	return Point;
}

FVector AFrequencyHarborSiteActor::StopHoseTarget(const FFreqServiceRun::FStop& Stop, const FVector& From) const
{
	using EKind = FFreqServiceRun::FStop::EKind;
	auto Nearest = [&From](const FBox& Box, double HeightCm)
	{
		return FVector(FMath::Clamp(From.X, Box.Min.X, Box.Max.X), FMath::Clamp(From.Y, Box.Min.Y, Box.Max.Y), FMath::Min(Box.Min.Z + HeightCm, Box.Max.Z));
	};
	if (Stop.Kind == EKind::DepotLoad)
		return FVector::DistSquared(From, Stop.HoseTarget) <= FVector::DistSquared(From, Stop.HoseTargetTwo) ? Stop.HoseTarget : Stop.HoseTargetTwo;
	if (!Stop.HoseTarget.IsZero()) return Stop.HoseTarget;
	if (Stop.Kind == EKind::TruckRefuel && ServiceTrucks.IsValidIndex(Stop.TargetTruckIndex) && ServiceTrucks[Stop.TargetTruckIndex].WorldFootprint.IsValid)
		return Nearest(ServiceTrucks[Stop.TargetTruckIndex].WorldFootprint, 100.0);
	if (Stop.bServicePad)
	{
		const int32 Visit = CurrentServiceVisit();
		if (Visit >= 0 && YardShuttles.IsValidIndex(ServiceVisits[Visit].ShuttleIndex))
		{
			const FBox Machine = YardShuttles[ServiceVisits[Visit].ShuttleIndex].GetMachine().GetWorldBounds();
			if (Machine.IsValid) return Nearest(Machine, 90.0);
		}
		return From;
	}
	if (YardShuttles.IsValidIndex(Stop.ShuttleIndex))
	{
		const FBox Machine = YardShuttles[Stop.ShuttleIndex].GetMachine().GetWorldBounds();
		if (Machine.IsValid) return Nearest(Machine, 90.0);
	}
	if (SemiStations.IsValidIndex(Stop.StationIndex))
	{
		const FFreqSemiStation& Station = SemiStations[Stop.StationIndex];
		if (Station.Root && Station.Assembly.CabBounds.IsValid)
			return Nearest(Station.Assembly.CabBounds.TransformBy(Station.Root->GetComponentTransform()), 110.0);
	}
	return From;
}

// -------------------------------------------------------------------------------------------------
// Fuel couplings on the truck (part two step 4, project owner, 2026-11-03: "the fuel line must actually connect to the truck,
// no visible gap"). Kit dimensions are library/blender/build_service_truck_v2.py's, in its own frame: x across the
// truck, Blender y rearward (cab at -y), z up from the apron. Deck z 1.30; compartment runs x 0.66..1.25 with caps on
// top to 2.4225 m (x 0.645..1.265), nosing and clearance lamps to |x| 1.285, door lift handles to |x| 1.307; transfer
// tank (y 0.85..2.05, top 2.17 m) with its chrome filler at (0.25, 1.15) up to 2.23 m; hose reel drum across the deck
// at y 2.90, 1.76 m up, flanges at x -0.52 and +0.02 (radius 0.36), its hose wraps up to 2.06 m; cab lower body
// |x| <= 0.61 from 1.02 to 2.12 m; chassis tanks at x +-0.71, 1.50 m ahead, radius 0.34, centre 0.83 m up.
// -------------------------------------------------------------------------------------------------

void AFrequencyHarborSiteActor::EnsureFillerNecks()
{
	if (!FillerNeckComponents.IsEmpty() || !GetWorld() || !GetWorld()->IsGameWorld()) return;
	UStaticMesh* Cylinder = LoadObject<UStaticMesh>(nullptr, HoseTubeMeshPath);
	if (!Cylinder) return;
	UMaterialInstanceDynamic* Chrome = nullptr;
	if (const FFreqKitFinish* Finish = FreqKitFinish::Find(TEXT("Chrome"))) Chrome = FreqKitFinish::Material(*Finish, this);
	// A 9 cm neck, 10 cm long, level and facing out from the tank's outboard side at its centre height, 83 cm up (below the
	// cab's lower body), its opening at the filler point StopHoseInlet's TankFiller names (112 cm out): the line's end sits there.
	auto AddNeck = [&](USceneComponent* Root, const FFreqTerminalSemiAssembly& Assembly, double Lateral, double AheadCm, const FString& Name)
	{
		if (!Root || !Assembly.CabBounds.IsValid || !Assembly.LocalBounds.IsValid) return;
		const FVector Ahead = Assembly.CabBounds.GetCenter() - Assembly.LocalBounds.GetCenter();
		if (FMath::Abs(Ahead.Y) <= FMath::Abs(Ahead.X)) return;
		UStaticMeshComponent* Neck = NewObject<UStaticMeshComponent>(this, FName(*Name), RF_Transient);
		Neck->SetMobility(EComponentMobility::Movable);
		Neck->SetupAttachment(Root);
		Neck->SetStaticMesh(Cylinder);
		// Seen by the coupling's inlet measurement (camera-channel traces), never by the machines' own motion checks:
		// the trucks' route sweeps and the forklifts' guards trace the visibility channel (run 32: a visibility-blocking
		// neck on the truck's own tank stopped both fuel trucks at their bays, "Waiting for route clearance").
		Neck->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
		Neck->SetCollisionResponseToAllChannels(ECR_Ignore);
		Neck->SetCollisionResponseToChannel(ECC_Camera, ECR_Block);
		Neck->SetGenerateOverlapEvents(false);
		if (Chrome) Neck->SetMaterial(0, Chrome);
		Neck->SetRelativeTransform(FTransform(FRotator(90.0, 0.0, 0.0),
			FVector(Lateral * 107.0, FMath::Sign(Ahead.Y) * AheadCm, 83.0), FVector(0.09, 0.09, 0.10)));
		AddInstanceComponent(Neck);
		Neck->RegisterComponent();
		FillerNeckComponents.Add(Neck);
	};
	for (int32 Index = 0; Index < ServiceTrucks.Num(); ++Index)
	{
		AddNeck(ServiceTrucks[Index].Root, ServiceTrucks[Index].Assembly, -1.0, 150.0, FString::Printf(TEXT("FillerNeck_Truck%d_L"), Index));
		AddNeck(ServiceTrucks[Index].Root, ServiceTrucks[Index].Assembly, 1.0, 150.0, FString::Printf(TEXT("FillerNeck_Truck%d_R"), Index));
	}
	for (int32 Index = 0; Index < SemiStations.Num(); ++Index)
		AddNeck(SemiStations[Index].Root, SemiStations[Index].Assembly, -1.0, 160.0, FString::Printf(TEXT("FillerNeck_Semi%d"), Index));
	UE_LOG(LogTemp, Display, TEXT("FREQ fuel couplings: %d filler necks on the chassis tanks (%d trucks x 2, %d semi tractors), chrome=%s"),
		FillerNeckComponents.Num(), ServiceTrucks.Num(), SemiStations.Num(), Chrome ? TEXT("pbr") : TEXT("default"));
}

double AFrequencyHarborSiteActor::ServiceKitMirror(int32 TruckIndex) const
{
	if (CachedServiceKitMirror != 0.0) return CachedServiceKitMirror;
	if (!ServiceTrucks.IsValidIndex(TruckIndex) || !ServiceTrucks[TruckIndex].Root || !GetWorld()) return 1.0;
	// The transfer tank's filler stands 6 cm proud of the tank top 25 cm off the centre line: whichever side a downward
	// trace meets 6 cm higher is the kit's +x.
	const FFreqStaticVehicle& Vehicle = ServiceTrucks[TruckIndex];
	const FVector Ahead = Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter();
	if (!Vehicle.Assembly.CabBounds.IsValid || FMath::Abs(Ahead.Y) <= FMath::Abs(Ahead.X)) return 1.0;
	const FTransform Transform = Vehicle.Root->GetComponentTransform();
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqKitMirror), true);
	auto TopAt = [&](double X)
	{
		FHitResult Hit;
		const FVector Local(X, -FMath::Sign(Ahead.Y) * 115.0, 0.0);
		const FVector Start = Transform.TransformPosition(Local + FVector(0.0, 0.0, 260.0));
		const FVector End = Transform.TransformPosition(Local + FVector(0.0, 0.0, 150.0));
		return GetWorld()->LineTraceSingleByChannel(Hit, Start, End, ECC_Visibility, Params)
			? Transform.InverseTransformPosition(Hit.ImpactPoint).Z : -1.0;
	};
	const double Plus = TopAt(25.0), Minus = TopAt(-25.0);
	CachedServiceKitMirror = Minus > Plus + 3.0 ? -1.0 : 1.0;
	UE_LOG(LogTemp, Display, TEXT("FREQ fuel couplings: transfer-tank filler measured on the kit's %s side (top %.1f cm at x+25, %.1f cm at x-25)"),
		CachedServiceKitMirror > 0.0 ? TEXT("+x") : TEXT("-x (mirrored)"), Plus, Minus);
	return CachedServiceKitMirror;
}

FVector AFrequencyHarborSiteActor::ServiceKitPoint(int32 TruckIndex, double KitXCm, double AheadCm, double UpCm) const
{
	if (!ServiceTrucks.IsValidIndex(TruckIndex) || !ServiceTrucks[TruckIndex].Root) return FVector::ZeroVector;
	const FFreqStaticVehicle& Vehicle = ServiceTrucks[TruckIndex];
	const FVector Ahead = Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter();
	const double Sign = FMath::Abs(Ahead.Y) > FMath::Abs(Ahead.X) ? FMath::Sign(Ahead.Y) : 1.0;
	return Vehicle.Root->GetComponentTransform().TransformPosition(FVector(KitXCm, Sign * AheadCm, UpCm));
}

TArray<FVector> AFrequencyHarborSiteActor::TruckReelLegs(int32 TruckIndex, const FVector& Toward) const
{
	if (!ServiceTrucks.IsValidIndex(TruckIndex) || !ServiceTrucks[TruckIndex].Root) return {};
	const FTransform Transform = ServiceTrucks[TruckIndex].Root->GetComponentTransform();
	// The customer's side in the root frame. The body is symmetric about the centre line except the reel, which sits
	// in the kit's own x (Mirror).
	const double Side = Transform.InverseTransformPosition(Toward).X >= 0.0 ? 1.0 : -1.0;
	const double Mirror = ServiceKitMirror(TruckIndex);
	const double GroundZ = FoundationMatrix.BuildZoneContract().ApronGradeTopZCm + HoseRestAboveApronCm;
	// Off the wraps beside the customer-side flange (kit x +0.02 or -0.52), straight up clear of that flange, over the
	// cap at 2.47 m (the hose rests 1 cm over it) to the cap's outer edge 1.20 m rearward (ahead of the drive tandem,
	// behind the battery box), and down the side 1.36 m out (clear of the door handles) to the apron.
	const double WrapKitX = Side * Mirror > 0.0 ? -5.0 : -45.0;
	FVector Drop = ServiceKitPoint(TruckIndex, Side * 136.0, -120.0, 0.0);
	Drop.Z = GroundZ;
	return {
		ServiceKitPoint(TruckIndex, Mirror * WrapKitX, -290.0, 206.0),
		ServiceKitPoint(TruckIndex, Mirror * WrapKitX, -290.0, 224.0),
		ServiceKitPoint(TruckIndex, Side * 62.0, -290.0, 247.0),
		ServiceKitPoint(TruckIndex, Side * 136.0, -120.0, 247.0),
		Drop };
}

FString AFrequencyHarborSiteActor::MeasureHoseLine(const TArray<FVector>& Points, bool bMeasureInlet, const FFreqForkliftMachine* ValveMachine) const
{
	if (Points.Num() < 2 || !GetWorld()) return TEXT("not measured");
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqHoseClearance), true);
	// The whole line at the hose's own 4 cm radius against every body, the apron included, except within 8 cm of its two
	// ends: there it is coupled to the nozzle and the inlet and must touch them.
	constexpr double HoseRadiusCm = 4.0, CouplingCm = 8.0;
	TArray<FString> Crossings;
	for (int32 Index = 1; Index < Points.Num() && Crossings.Num() < 3; ++Index)
	{
		FVector A = Points[Index - 1], B = Points[Index];
		const FVector Direction = (B - A).GetSafeNormal();
		if (Index == 1) A += Direction * CouplingCm;
		if (Index == Points.Num() - 1) B -= Direction * CouplingCm;
		if (FVector::DotProduct(B - A, Direction) <= 0.0) continue;
		FHitResult Hit;
		if (GetWorld()->SweepSingleByChannel(Hit, A, B, FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(HoseRadiusCm), Params))
			Crossings.Add(FString::Printf(TEXT("segment %d of %d meets %s at (%.0f, %.0f, %.0f)"), Index, Points.Num() - 1,
				Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("unknown"), Hit.ImpactPoint.X, Hit.ImpactPoint.Y, Hit.ImpactPoint.Z));
	}
	FString Seat = TEXT("inlet not traced");
	if (bMeasureInlet && ValveMachine)
	{
		// A forklift's fill valve has no collision for a trace to meet (run 35 read "no inlet opening" at both W shuttles):
		// the line's end is measured against the brass valve's own surface at the machine's present pose.
		const double Gap = ValveMachine->MeasureFuelValveGapCm(Points.Last());
		Seat = Gap < 0.0 ? FString(TEXT("no fill valve on this machine (GAP)"))
			: FString::Printf(TEXT("inlet opening %.2f cm from the line's end on the brass fill valve (%s)"), Gap, Gap <= 0.75 ? TEXT("seated, no gap") : TEXT("GAP"));
	}
	else if (bMeasureInlet)
	{
		// The inlet's opening along the line's last run (down into the deck filler, level into a tank's side neck): the gap
		// is how far past the line's end the opening lies (the segment reaches 0.75 cm past its end, so up to 0.75 cm is
		// closed; a negative gap is the end seated inside the opening). The camera channel: truck bodies (BlockAll) and
		// the filler necks (camera only) both answer it.
		const FVector& End = Points.Last();
		const FVector Along = (End - Points[Points.Num() - 2]).GetSafeNormal();
		FHitResult Hit;
		if (!Along.IsNearlyZero() && GetWorld()->LineTraceSingleByChannel(Hit, End - Along * 12.0, End + Along * 12.0, ECC_Camera, Params))
		{
			const double Gap = FVector::DotProduct(Hit.ImpactPoint - End, Along);
			Seat = FString::Printf(TEXT("inlet opening %.2f cm past the line's end on %s (%s)"), Gap,
				Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("unknown"), Gap <= 0.75 ? TEXT("seated, no gap") : TEXT("GAP"));
		}
		else Seat = TEXT("no inlet opening within 12 cm of the line's end (GAP)");
	}
	return FString::Printf(TEXT("%s; path %s"), *Seat, Crossings.IsEmpty() ? TEXT("clear of every body at the hose's full width")
		: *(TEXT("CROSSES: ") + FString::Join(Crossings, TEXT("; "))));
}

void AFrequencyHarborSiteActor::LayDepotCouplings(const FFreqServiceRun& Run, const FFreqServiceRun::FStop& Stop, bool bMeasure)
{
	const int32 Truck = Run.TruckIndex;
	if (!ServiceTrucks.IsValidIndex(Truck) || !ServiceTrucks[Truck].Root) return;
	EnsureFillerNecks();
	const FTransform Transform = ServiceTrucks[Truck].Root->GetComponentTransform();
	const FVector Spouts[2] = { Stop.HoseTarget, Stop.HoseTargetTwo };
	// The island's side of the truck, in the root frame and in the kit's own x.
	const double Side = Transform.InverseTransformPosition((Spouts[0] + Spouts[1]) * 0.5).X >= 0.0 ? 1.0 : -1.0;
	const double Mirror = ServiceKitMirror(Truck);
	// Deck line: up the island side to 2.47 m, over the compartment cap and the tank top, down into the transfer
	// tank's filler (top 2.23 m). Chassis line: across to the island-side tank's filler neck and level into its opening.
	const FVector DeckFiller = ServiceKitPoint(Truck, Mirror * 25.0, -115.0, 223.0);
	const FVector ChassisFiller = ServiceKitPoint(Truck, Side * 112.0, 150.0, 83.0);
	const int32 DeckSpout = FVector::DistSquared2D(Spouts[0], DeckFiller) <= FVector::DistSquared2D(Spouts[1], DeckFiller) ? 0 : 1;
	const TArray<FVector> DeckPath = {
		Spouts[DeckSpout],
		ServiceKitPoint(Truck, Side * 136.0, -115.0, 247.0),
		ServiceKitPoint(Truck, Side * 62.0, -115.0, 247.0),
		ServiceKitPoint(Truck, Mirror * 25.0, -115.0, 247.0),
		DeckFiller };
	const TArray<double> DeckSag = { 1.0, 0.0, 0.0, 0.0 };
	const TArray<FVector> ChassisPath = {
		Spouts[1 - DeckSpout],
		ServiceKitPoint(Truck, Side * 150.0, 150.0, 83.0),
		ChassisFiller };
	const TArray<double> ChassisSag = { 0.4, 0.0 };
	const TArray<FVector> Deck = LayHosePath(Truck, 0, DeckPath, &DeckSag);
	const TArray<FVector> Chassis = LayHosePath(Truck, 1, ChassisPath, &ChassisSag);
	if (!bMeasure) return;
	// The nozzle end: the depot kit's spout runs up and in from its tip toward the holstered nozzle (6 cm across, 9 cm up),
	// so a trace along that axis from just outside the tip meets the spout where the line starts.
	const FVector TowardIsland = Transform.TransformVectorNoScale(FVector(Side, 0.0, 0.0)).GetSafeNormal2D();
	const FVector SpoutAxis = (TowardIsland * 6.0 + FVector::UpVector * 9.0).GetSafeNormal();
	auto NozzleEnd = [&](const FVector& Spout) -> FString
	{
		FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqHoseNozzle), true);
		FHitResult Hit;
		if (!GetWorld() || !GetWorld()->LineTraceSingleByChannel(Hit, Spout - SpoutAxis * 6.0, Spout + SpoutAxis * 10.0, ECC_Camera, Params))
			return TEXT("nozzle end not traced");
		return FString::Printf(TEXT("nozzle end %.2f cm from the spout tip on %s"), FVector::DotProduct(Hit.ImpactPoint - Spout, SpoutAxis),
			Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("unknown"));
	};
	UE_LOG(LogTemp, Display, TEXT("FREQ fuel coupling %s at %s: dispenser line %d into the deck transfer-tank filler at (%.0f, %.0f, %.0f): %s; %s"),
		*Run.ActorId, *Stop.Label, DeckSpout + 1, DeckFiller.X, DeckFiller.Y, DeckFiller.Z, *NozzleEnd(Spouts[DeckSpout]), *MeasureHoseLine(Deck, true));
	UE_LOG(LogTemp, Display, TEXT("FREQ fuel coupling %s at %s: dispenser line %d into the island-side chassis-tank filler neck at (%.0f, %.0f, %.0f): %s; %s"),
		*Run.ActorId, *Stop.Label, 2 - DeckSpout, ChassisFiller.X, ChassisFiller.Y, ChassisFiller.Z, *NozzleEnd(Spouts[1 - DeckSpout]), *MeasureHoseLine(Chassis, true));
}

void AFrequencyHarborSiteActor::LayStopHoses(const FFreqServiceRun& Run, const FFreqServiceRun::FStop& Stop)
{
	using EKind = FFreqServiceRun::FStop::EKind;
	const int32 Truck = Run.TruckIndex;
	StowHoses(Truck);
	if (Stop.Kind == EKind::Inspection) return;
	if (Stop.Kind == EKind::OwnService)
	{
		// The air line from the tire station's reel to the drive axle; the oil line from the lube bank to the engine.
		FVector Tire = TruckHoseReel(Truck, Stop.HoseTarget);
		Tire.Z -= 50.0;
		LayHose(Truck, 0, Stop.HoseTarget, Tire);
		LayHose(Truck, 1, Stop.HoseTargetTwo, TruckHoseReel(Truck, Stop.HoseTargetTwo));
		return;
	}
	if (Stop.Kind == EKind::DepotLoad)
	{
		// Both dispenser nozzles stay on the truck, each line seated in a real inlet (LayDepotCouplings).
		LayDepotCouplings(Run, Stop, Run.HoseStop != Run.NextStop);
		return;
	}
	// Find the served object first from the truck's centre (which side of the truck it is on), then
	// connect the truck's side to the served object's nearest face.
	const FVector Center = ServiceTrucks.IsValidIndex(Truck) && ServiceTrucks[Truck].WorldFootprint.IsValid ? ServiceTrucks[Truck].WorldFootprint.GetCenter() : FVector::ZeroVector;
	// A fuel customer takes the line at its actual inlet. The line formerly ended on the nearest face of the
	// customer's bounding box, which stands off the body (for a forklift, its wheel and guard extent) and is
	// no inlet at all: the semi's line ended on the cab side 2.8 m up (2026-10-01T05:27Z).
	const FHoseInlet Inlet = StopHoseInlet(Stop, Center);
	if (Inlet.bValid)
	{
		// The truck's end leaves its deck hose reel (part two step 4); from the apron the line runs round the served
		// body and onto its inlet as before. The legs on the truck lie along its body; the rest hang.
		TArray<FVector> Path = TruckReelLegs(Truck, Inlet.Port);
		const int32 TruckLegs = FMath::Max(Path.Num() - 1, 0);
		const TArray<FVector> Rest = HosePathToInlet(Path.IsEmpty() ? TruckHoseReel(Truck, Inlet.Port) : Path.Last(), Inlet);
		if (Path.IsEmpty()) Path = Rest;
		else for (int32 Index = 1; Index < Rest.Num(); ++Index) Path.Add(Rest[Index]);
		// Truck and customer stand still for the whole hold, so the line is routed once, when it goes on. Asked every tick, a
		// forklift crossing the line would drag it aside; asked only here, it lies where it was laid.
		if (Run.HoseStop != Run.NextStop)
		{
			RouteHoseRoundObstacles(Path, TruckLegs);
			HoseRoutes.Add(Truck, Path);
		}
		else if (const TArray<FVector>* Laid = HoseRoutes.Find(Truck)) Path = *Laid;
		TArray<double> LegSag;
		for (int32 Leg = 0; Leg < Path.Num() - 1; ++Leg) LegSag.Add(Leg < TruckLegs || Leg == Path.Num() - 2 ? 0.0 : 1.0);
		const TArray<FVector> Laid = LayHosePath(Truck, 0, Path, &LegSag);
		if (Run.HoseStop != Run.NextStop)
		{
			double Length = 0.0;
			for (int32 Index = 1; Index < Path.Num(); ++Index) Length += FVector::Distance(Path[Index - 1], Path[Index]);
			const FString Reading = MeasureHoseLine(Laid, true, Inlet.ValveMachine);
			UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: hose coupled to %s, %s at (%.0f, %.0f, %.0f): %.0f cm in %d legs from the truck's deck reel (%.0f, %.0f, %.0f); %s"),
				*Run.ActorId, *Stop.Label, *Inlet.Name, Inlet.Port.X, Inlet.Port.Y, Inlet.Port.Z, Length, Path.Num() - 1,
				Path[0].X, Path[0].Y, Path[0].Z, *Reading);
		}
		return;
	}
	const FVector Rough = StopHoseTarget(Stop, Center);
	const FVector Reel = TruckHoseReel(Truck, Rough);
	const FVector Target = StopHoseTarget(Stop, Reel);
	LayHose(Truck, 0, Reel, Target);
	if (Run.HoseStop != Run.NextStop)
		UE_LOG(LogTemp, Display, TEXT("FREQ duty %s: hose laid to %s: %.0f cm (truck side (%.0f, %.0f, %.0f) -> (%.0f, %.0f, %.0f))"),
			*Run.ActorId, *Stop.Label, FVector::Distance(Reel, Target), Reel.X, Reel.Y, Reel.Z, Target.X, Target.Y, Target.Z);
}

// -------------------------------------------------------------------------------------------------
// Painted bay outlines: every place a machine parks by design is marked on the apron.
// -------------------------------------------------------------------------------------------------

void AFrequencyHarborSiteActor::EnsureYardBayMarkings()
{
	if (YardBayMarkings || !SupplyHubRoot || !BerthFrame) return;
	YardBayMarkings = NewObject<UProceduralMeshComponent>(this, TEXT("YardBayMarkings"), RF_Transient);
	YardBayMarkings->SetMobility(EComponentMobility::Movable);
	YardBayMarkings->SetupAttachment(SupplyHubRoot);
	YardBayMarkings->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	YardBayMarkings->SetGenerateOverlapEvents(false);
	YardBayMarkings->SetCastShadow(false);
	YardBayMarkings->bUseAsyncCooking = true;
	AddInstanceComponent(YardBayMarkings);
	YardBayMarkings->RegisterComponent();
	YardBayMarkings->SetWorldTransform(FTransform::Identity);
	const FFreqFirstBerthZoneContract Zones = FoundationMatrix.BuildZoneContract();
	const double MarkZ = Zones.LaneMarkingZCm;
	const FLinearColor BayWhite(0.78f, 0.81f, 0.84f);
	// Each shuttle stand carries its material's colorway, matching its marked lane.
	auto CargoColorway = [](FFreqPalletStock::ECargoKind Kind)
	{
		switch (Kind)
		{
		case FFreqPalletStock::ECargoKind::BerthSupplies: return FLinearColor(0.78f, 0.81f, 0.84f);
		case FFreqPalletStock::ECargoKind::MaintenanceDrums: return FLinearColor(0.80f, 0.28f, 0.02f);
		case FFreqPalletStock::ECargoKind::Totes: return FLinearColor(0.06f, 0.30f, 0.80f);
		default: return FLinearColor(0.06f, 0.30f, 0.80f);
		}
	};
	int32 Section = 0;
	// One rectangle outline (four 12 cm strokes) centred on Center with its long side along YawDeg.
	auto Outline = [&](const FVector2D& Center, double LengthCm, double WidthCm, double YawDeg, const FLinearColor& Color)
	{
		const double Half = 6.0;
		const FVector2D Along(FMath::Cos(FMath::DegreesToRadians(YawDeg)), FMath::Sin(FMath::DegreesToRadians(YawDeg)));
		const FVector2D Across(-Along.Y, Along.X);
		struct FStroke { FVector2D Center; double HalfAlong; double HalfAcross; };
		const FStroke Strokes[4] = {
			{ Center + Across * (WidthCm * 0.5 - Half), LengthCm * 0.5, Half },
			{ Center - Across * (WidthCm * 0.5 - Half), LengthCm * 0.5, Half },
			{ Center + Along * (LengthCm * 0.5 - Half), Half, WidthCm * 0.5 },
			{ Center - Along * (LengthCm * 0.5 - Half), Half, WidthCm * 0.5 },
		};
		for (const FStroke& Stroke : Strokes)
		{
			TArray<FVector> Vertices;
			TArray<int32> Triangles;
			TArray<FVector> Normals;
			TArray<FVector2D> UVs;
			TArray<FProcMeshTangent> Tangents;
			UKismetProceduralMeshLibrary::GenerateBoxMesh(FVector(Stroke.HalfAlong, Stroke.HalfAcross, 1.0), Vertices, Triangles, Normals, UVs, Tangents);
			const FQuat Spin(FVector::UpVector, FMath::DegreesToRadians(YawDeg));
			for (FVector& Vertex : Vertices) Vertex = Spin.RotateVector(Vertex) + FVector(Stroke.Center, MarkZ);
			TArray<FLinearColor> Colors;
			Colors.Init(Color, Vertices.Num());
			YardBayMarkings->CreateMeshSection_LinearColor(Section++, Vertices, Triangles, Normals, UVs, Colors, Tangents, false);
		}
	};
	// Truck bays (the parked outline of the 931 x 278 cm hero truck plus 50 cm) and their stops.
	int32 TruckBays = 0;
	for (const FFreqStaticVehicle& Vehicle : ServiceTrucks)
	{
		if (!Vehicle.bPlaced || !Vehicle.Root) continue;
		const FVector2D Front(Vehicle.Assembly.CabBounds.GetCenter() - Vehicle.Assembly.LocalBounds.GetCenter());
		const double Facing = Vehicle.Root->GetComponentRotation().Yaw + FMath::RadiansToDegrees(FMath::Atan2(Front.Y, Front.X));
		const FBox Placed = Vehicle.Assembly.LocalBounds.TransformBy(Vehicle.Root->GetComponentTransform());
		Outline(FVector2D(Placed.GetCenter()), 1030.0, 380.0, Facing, BayWhite);
		++TruckBays;
	}
	// Service stops: the fuel truck's beside the south corners on its road, the maintenance
	// truck's beside the north corners on its road (the same geometry the runs drive in play, so
	// the editor world shows the marked stops too).
	// One zone per road spans both shuttle stops (the stops are 7 m apart, the truck 9.3 m long).
	Outline(FVector2D(HubEndGateCenterX, FuelRoadY), 700.0 + 1030.0, 380.0, 180.0, BayWhite);
	// The maintenance zone (September 22): its section outline north of the road, the service pad
	// inside it (a machine-sized stand about the serviced machine's front axle at (5100, 9650),
	// facing east) and the truck's stop on the road beside the pad.
	const FLinearColor ZoneWhite(0.85f, 0.85f, 0.80f);
	Outline(FVector2D((MaintenanceZoneMinX + MaintenanceZoneMaxX) * 0.5, (MaintenanceZoneMinY + MaintenanceZoneMaxY) * 0.5),
		MaintenanceZoneMaxX - MaintenanceZoneMinX, MaintenanceZoneMaxY - MaintenanceZoneMinY, 0.0, ZoneWhite);
	Outline(FVector2D(MaintenancePadX + 41.0, MaintenancePadY), 680.0, 320.0, 0.0, BayWhite);
	Outline(FVector2D(MaintenancePadX, MaintenanceRoadY), 1030.0, 380.0, 180.0, BayWhite);
	TruckBays += 1;
	int32 MaintenanceZoneMarks = 2;
	// The two truck service bays (round 5): a white section around each bay's stations and the truck's
	// stop, and the truck's white stop beside the stations. East on the ring's east leg (the truck
	// heading south), west on the west loop's west leg (heading north) — the same marks on both sides.
	int32 ServiceBayMarks = 0;
	{
		const double EastMinX = EastRingEastX - 240.0, EastMaxX = EastServiceBayEquipX + 200.0;
		Outline(FVector2D((EastMinX + EastMaxX) * 0.5, EastServiceBayStopY), 1500.0, EastMaxX - EastMinX, 90.0, ZoneWhite);
		Outline(FVector2D(EastRingEastX, EastServiceBayStopY), 1030.0, 380.0, 90.0, BayWhite);
		const double WestMinX = WestServiceBayEquipX - 200.0, WestMaxX = WestLoopWestX + 240.0;
		Outline(FVector2D((WestMinX + WestMaxX) * 0.5, WestServiceBayStopY), 1500.0, WestMaxX - WestMinX, 90.0, ZoneWhite);
		Outline(FVector2D(WestLoopWestX, WestServiceBayStopY), 1030.0, 380.0, 90.0, BayWhite);
		ServiceBayMarks = 4;
		TruckBays += 2;
	}
	// Fuel truck two's stops: beside terminal semi two's tractor on the loop's east leg (x -7000, the
	// measured cab centre) and at the end of the tote spur behind the tote shuttles' stands.
	int32 WestStops = 0;
	if (SemiStations.IsValidIndex(1) && SemiStations[1].Doorway >= 0 && SemiStations[1].Root && SemiStations[1].Assembly.CabBounds.IsValid)
	{
		const FBox Cab = SemiStations[1].Assembly.CabBounds.TransformBy(SemiStations[1].Root->GetComponentTransform());
		const double StopY = FMath::Clamp(Cab.GetCenter().Y, ToteSpurY + ServiceRingTurnRadiusCm + 100.0, WestLoopNorthY - ServiceRingTurnRadiusCm - 100.0);
		Outline(FVector2D(WestFuelStationX, StopY), 1030.0, 380.0, 90.0, BayWhite);
		++WestStops;
		++TruckBays;
	}
	Outline(FVector2D(ToteSpurStopX, ToteSpurY), 1030.0, 380.0, 0.0, BayWhite);
	++WestStops;
	++TruckBays;
	// Loader homes: each warehouse loader's return parks at its lane's marked apron home — the
	// handoff's ClearU pose (root 170 cm rearward, 409.5 cm of blades ahead), the same pose its
	// Reverse stage completes at. Measured from the station's approach-ramp toe so the paint
	// agrees with the pose the machine actually parks on.
	int32 LoaderHomes = 0;
	for (const FFreqSemiStation& Station : SemiStations)
	{
		FVector2D HomeCenter; double Yaw = 0.0;
		if (!LoaderHomeCenter(Station, HomeCenter, Yaw)) continue;
		Outline(HomeCenter, 680.0, 320.0, Yaw, BayWhite);
		++LoaderHomes;
	}
	// Shuttle stands: the parked machine spans 248.5 cm behind its corner to 331 cm ahead of it
	// (the eight shuttles, the tote pair included).
	int32 Stands = 0;
	for (const FFreqYardShuttleSpec& Spec : YardShuttleSpecs)
	{
		const FVector2D Row(Spec.RowDirection.X, Spec.RowDirection.Y);
		const double Yaw = FMath::RadiansToDegrees(FMath::Atan2(Row.Y, Row.X));
		Outline(Spec.Corner + Row * 41.0, 680.0, 320.0, Yaw, CargoColorway(Spec.Cargo));
		++Stands;
	}
	// Hub delivery zones: one outlined strip per shuttle around the stands it fills inside the
	// gate, in the same material colorway as its source row, lane and parking stand. Derived from
	// the spec so the paint always agrees with the stands the machine actually sets pallets on.
	int32 DeliveryZones = 0;
	for (const FFreqYardShuttleSpec& Spec : YardShuttleSpecs)
	{
		const FVector2D In(Spec.Inward.X, Spec.Inward.Y);
		const double Yaw = FMath::RadiansToDegrees(FMath::Atan2(In.Y, In.X));
		const double FirstFace = Spec.FirstSlotCm - 160.0;
		const double LastFace = Spec.FirstSlotCm + (Spec.PalletCount - 1) * 240.0 + 160.0;
		const FVector2D Center(Spec.GatePoint.X + In.X * 0.5 * (FirstFace + LastFace),
			Spec.GatePoint.Y + In.Y * 0.5 * (FirstFace + LastFace));
		Outline(Center, (LastFace - FirstFace) + 160.0, 480.0, Yaw, CargoColorway(Spec.Cargo));
		++DeliveryZones;
	}
	if (UMaterialInterface* Material = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial")))
		for (int32 Index = 0; Index < YardBayMarkings->GetNumSections(); ++Index) YardBayMarkings->SetMaterial(Index, Material);
	UE_LOG(LogTemp, Display, TEXT("FREQ bay markings: truck_bays_and_stops=%d west_fuel_stops=%d maintenance_zone_marks=%d service_bay_marks=%d shuttle_stands=%d delivery_zones=%d loader_homes=%d sections=%d z=%.1f collision=none"),
		TruckBays, WestStops, MaintenanceZoneMarks, ServiceBayMarks, Stands, DeliveryZones, LoaderHomes, YardBayMarkings->GetNumSections(), MarkZ);
}
