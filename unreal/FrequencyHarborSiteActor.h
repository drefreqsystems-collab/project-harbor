// Copyright FREQ Systems. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "FrequencyHarborAuthorityActor.h"
#include "FreqForkliftHandoff.h"
#include "FreqPalletStock.h"
#include "FreqServiceTruckRoute.h"
#include "FrequencyHarborSiteActor.generated.h"

class UHierarchicalInstancedStaticMeshComponent;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UMeshComponent;
class UBoxComponent;
class UProceduralMeshComponent;
class UPointLightComponent;
class URectLightComponent;
class USplineComponent;
class USpotLightComponent;
class UStaticMeshComponent;
class UFreqHarborSectionDroneComponent;
class FJsonObject;
struct FFreqSectionSnapshot;

/**
 * Harbor site authority: quay/wharf mesh slot, berth frame, bollard/fender HISM
 * instances aligned to foundation-matrix socket layout. Mooring line proxies deferred
 * to M3 visual pass.
 */
UCLASS()
class FREQUENCY_API AFrequencyHarborSiteActor : public AFrequencyHarborAuthorityActor
{
	GENERATED_BODY()

public:
	AFrequencyHarborSiteActor();
	virtual void PostRegisterAllComponents() override;
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void Tick(float DeltaSeconds) override;

	static const TCHAR* GetHarborActorLabel() { return TEXT("FREQ_HarborSite_M25"); }
	static constexpr int32 IndustrialWarehouseModuleCount = 2;
	static constexpr int32 IndustrialWarehouseRoofVentCount = 12;
	static constexpr int32 IndustrialWarehouseExhaustStackCount = 4;
	static constexpr int32 IndustrialCargoUnitCount = 36;
	static constexpr int32 IndustrialTankCount = 8;
	static constexpr int32 IndustrialPipeCorridorCount = 3;
	static constexpr int32 IndustrialLightMastCount = 10;
	static constexpr int32 IndustrialPowerPoleCount = 8;
	static constexpr int32 IndustrialWrappedCargoPocketCount = 8;
	static constexpr int32 IndustrialTarpedPileCount = 8;
	static constexpr int32 IndustrialCableReelCount = 6;
	static constexpr int32 IndustrialBarrelGroupCount = 6;
	static constexpr int32 IndustrialTrafficConeCount = 16;
	static constexpr int32 IndustrialMidgroundOperationalPocketCount = 8;
	static constexpr int32 IndustrialSafetyBarrierCount = 28;
	static constexpr int32 IndustrialConcreteBarrierCount = 12;
	static constexpr int32 IndustrialServiceTruckCount = 6;
	static constexpr int32 IndustrialForkliftCount = 8;
	static constexpr int32 IndustrialPalletBarrelStackCount = 28;
	static constexpr int32 IndustrialUtilityBuildingCount = 4;
	static constexpr int32 IndustrialLoadingDockFacadeCount = 8;
	static constexpr int32 IndustrialWarehouseFacadeFinishCount = 4;
	static constexpr int32 IndustrialSecurityGatehouseCount = 1;
	static constexpr int32 IndustrialApronServiceIslandCount = 3;
	static constexpr int32 IndustrialBollardCount = 12;
	// Task 035: the berth edge carries a continuous rubber-protection cadence. Eighteen
	// vertical fender stations at an exact 9 m pitch, with two stacked tire bumpers in
	// each of the seventeen bays between them.
	static constexpr int32 IndustrialFenderCount = 18;
	static constexpr int32 IndustrialTireBumperCount = 34;
	static constexpr double QuayProtectionEndInsetCm = 350.0;
	static constexpr double QuayFenderTargetWidthCm = 170.0;
	static constexpr double QuayFenderTargetProjectionCm = 120.0;
	static constexpr double QuayFenderTargetHeightCm = 300.0;
	static constexpr double QuayFenderTopLipCm = 30.0;
	static constexpr int32 IndustrialQuaySafetyLadderCount = 6;
	static constexpr int32 IndustrialQuayGuardrailCount = 8;
	static constexpr int32 IndustrialShorePowerCabinetCount = 4;
	static constexpr int32 IndustrialNonRedCargoUnitCount = 18;
	static constexpr int32 IndustrialTankerTruckCount = 3;
	static constexpr int32 IndustrialSemiTrailerCount = 4;
	static constexpr int32 IndustrialWrappedCargoCount = 18;
	static constexpr int32 IndustrialPipeBundleCount = 8;
	static constexpr int32 IndustrialTerminalSignCount = 2;
	// Task 039: a controlled landside exit turns the isolated marine platform into a
	// complete transshipment terminal. The causeway bridges to a reclaimed logistics
	// apron whose outbound road continues beyond the presentation footprint.
	static constexpr double LandTerminalCausewayLengthCm = 15000.0;
	static constexpr double LandTerminalReclaimedLengthCm = 21000.0;
	static constexpr double LandTerminalReclaimedHalfWidthCm = 7000.0;
	static constexpr double LandTerminalCenterlineFromQuayCm = 5200.0;
	static constexpr int32 LandTerminalTruckBayCount = 4;
	static constexpr int32 LandTerminalLightMastCount = 4;
	static constexpr int32 IndustrialSurfaceDetailSectionCount = 24;
	static constexpr int32 IndustrialApronOilStainCount = 4;
	static constexpr int32 IndustrialApronTireWearPairCount = 3;
	static constexpr int32 IndustrialApronExpansionJointCount = 8;
	static constexpr int32 IndustrialApronCrackPatchCount = 6;
	static constexpr double QuayBoundaryCurbDepthCm = 180.0;
	static constexpr double QuayBoundaryCurbHeightCm = 45.0;
	static constexpr double QuaySafetyLineWidthCm = 24.0;
	static constexpr double QuaySafetyLineThicknessCm = 2.0;
	static constexpr double VerticalQuayWallHeightCm = 700.0;
	static constexpr double VerticalQuayWallDepthCm = 150.0;

	virtual void ConfigureFromFoundationMatrix() override;

	/**
	 * Task 044 runtime-safe material refresh for the visible warehouse frontage.
	 * This intentionally does not rebuild instances or reconcile the site actor.
	 */
	void ApplyTask044FrontageFidelityMaterials();

	/**
	 * Task 044B runtime-safe hero binding for placed WaterReset site actors.
	 * Swaps the forklift and open-bay facade meshes while preserving every
	 * parked instance and all authored site transforms.
	 */
	void ApplyTask044BHeroFidelityBindings();

	/**
	 * TASK-044B-R1: keep visual yard props from blocking the two named forklift
	 * corridors, and keep primitive cable reels / tarped piles out of the
	 * investor camera. Safe to call on placed WaterReset actors that never
	 * rerun ConfigureFromFoundationMatrix.
	 */
	void ApplyTask044BR1YardCorridorClearance();

	/**
	 * TASK-044B-R2: hide the repetitive red terminal wall and remaining
	 * blockout cargo in the investor camera cone. Call after R1, WaterReset
	 * only. Collision stays off so later routes use this geometry.
	 */
	void ApplyTask044BR2InvestorYardClearance();

	/**
	 * Task 07: swaps every replaced prop family on a placed WaterReset site actor (containers, pump skids,
	 * pipe racks, utility buildings, barriers, tarps, cones, reels, drum stacks, wrapped cargo, sign) to its
	 * investor-grade mesh in place, re-seating each instance on its old bounds centre and base, and finishes
	 * the slots with the PBR master. Call before the 044B-R1 clearance (the stacks re-seat at the new pitch).
	 */
	void ApplyTask07InvestorPropBindings();

	/**
	 * Task 07 steps 8-12 (September 23, 2026): the investor frame finish on a placed WaterReset site actor.
	 * The level's presentation profile (a higher, softer sun with clean long shadows, more sky fill and a hazier
	 * horizon), light in the warehouse bays and over both barge holds, a weathered apron with slab seams, the
	 * warehouse skin (shell matched to the facade, lighter bay interiors) and lit, dialled-back stand and lane
	 * paint. Runs on load and at SIE start (after the vehicles and markings are presented); idempotent, spawns
	 * no actors and saves nothing. The values are the freq.Harbor.Investor.* console variables, re-applied to
	 * every open WaterReset world by freq.Harbor.Investor.Apply.
	 */
	void ApplyTask07InvestorFrameFinish();
	/** Task 07 r3 item 6: the WaterReset simulation shows the scene only (investor view) from Simulate start to stop. */
	void EnterTask07InvestorViewForPlay();
	void ExitTask07InvestorViewForPlay();

	/** Keeps shared authored ground vehicles out of the clean WaterReset game world. */
	void DisableRetiredGroundVehicles();
	bool AreRetiredGroundVehiclesDisabled() const
	{
		return bRetiredGroundVehiclesDisabled;
	}

	/**
	 * Task 03 (September 11, 2026): present the Foundry-qualified V11 terminal
	 * semi and the parked V11 forklift fleet as static, grounded vehicles in the
	 * WaterReset presentation. Nothing here ticks, animates or simulates; the
	 * placement is runtime-owned, so no level save is involved. Runs last in the
	 * WaterReset registration and BeginPlay paths so it wins over the earlier
	 * retire/hide passes.
	 */
	void PresentStaticVehiclesInWaterReset();

	/** Measured summary of one assembled V11 terminal semi, in root-local space. */
	struct FFreqTerminalSemiAssembly
	{
		int32 PartsRequested = 0;
		int32 PartsLoaded = 0;
		TArray<FName> MissingParts;
		/** Union of every loaded part, root-local (root at identity). */
		FBox LocalBounds = FBox(ForceInit);
		/** Union of the five wheel-set parts; Min.Z is the tyre contact height. */
		FBox WheelBounds = FBox(ForceInit);
		/** Cab part bounds, used to find which way the vehicle faces. */
		FBox CabBounds = FBox(ForceInit);
		/** True when the staged parts share one baked pivot (assembly by identity). */
		bool bSharedPivot = false;
	};

	/**
	 * Loads staged vehicle parts and attaches one static mesh component per part
	 * to Parent at identity. Returns false when any part is missing or the parts
	 * do not share a pivot. Public and static so the focused test can exercise
	 * it without the WaterReset map. Parts whose names contain "WheelSet" define
	 * the tyre contact height; CabPartName defines the facing direction.
	 */
	static bool AssembleStagedVehicleParts(
		AActor* Owner,
		USceneComponent* Parent,
		const TCHAR* StagingRoot,
		const TCHAR* const* PartNames,
		int32 PartCount,
		const TCHAR* CabPartName,
		const TCHAR* ComponentPrefix,
		TArray<TObjectPtr<UStaticMeshComponent>>& OutParts,
		FFreqTerminalSemiAssembly& OutSummary);
	static bool AssembleTerminalSemiParts(
		AActor* Owner,
		USceneComponent* Parent,
		TArray<TObjectPtr<UStaticMeshComponent>>& OutParts,
		FFreqTerminalSemiAssembly& OutSummary);

	/** Staged service truck hero v1 (task 03, September 12, 2026). */
	static const TCHAR* const ServiceTruckV1StagingRoot;
	static constexpr int32 ServiceTruckV1PartCount = 8;
	static const TCHAR* const ServiceTruckV1PartNames[ServiceTruckV1PartCount];
	static constexpr int32 ServiceTruckV1Count = 3;

	/** One presented static vehicle: root, parts and its measured summary. */
	struct FFreqStaticVehicle
	{
		TObjectPtr<USceneComponent> Root;
		TArray<TObjectPtr<UStaticMeshComponent>> Parts;
		FFreqTerminalSemiAssembly Assembly;
		FString Label;
		bool bPlaced = false;
		FBox WorldFootprint = FBox(ForceInit);
	};
	const TArray<FFreqStaticVehicle>& GetServiceTrucks() const { return ServiceTrucks; }
	/** One marked truck bay (warehouse apron task, September 21, 2026): every hero service truck is
	 *  homed under a fuel station canopy or in the maintenance section and leaves only on its checked
	 *  service run. Index order is the ServiceTrucks order: 0 fuel (east station), 1 maintenance,
	 *  2 fuel two (west station; formerly the dispatch truck whose survey standby bay stood 2.9 m
	 *  outside the crane's slewing sweep). */
	struct FFreqServiceTruckBay
	{
		const TCHAR* Label;
		FVector2D Center;
		double FacingYawWorld;
	};
	static const FFreqServiceTruckBay ServiceTruckBays[ServiceTruckV1Count];
	/** The survey supplies its actual run and phase; recorded for the fleet report, never driving a truck. */
	void SetSupportingSurveyContext(const FString& RunId, int32 PhaseIndex, const FString& PhaseState);
	/** One plain-language line for the HUD: the service truck with the most active job right now. */
	FString GetSupportingActorStateText() const;
	/** freq.Harbor.Yard.MidWorkStart: this Simulate opens with the yard already partway through its shift. */
	static bool IsYardMidWorkStart();
	friend class FFreqServiceRunLifecycleTest;
	friend class FFreqServiceRunGateTest;
	friend class FFreqServiceRunStationGateTest;
	friend class FFreqServiceRunWorkUntilGateTest;
	friend class FFreqTruckServiceBayRoundTest;
	friend class FFreqServiceDutyCycleTest;
	friend class FFreqServiceDutyLayoutTest;
	friend class FFreqLaidLineKeepsStationKitsTest;
	friend class FFreqEastFuelRefuelsMaintenanceTest;
	friend class FFreqHoseRoundsAnObstacleTest;

	USceneComponent* GetTerminalSemiRoot() const { return St().Root; }
	const TArray<TObjectPtr<UStaticMeshComponent>>& GetTerminalSemiParts() const { return St().Parts; }
	const FFreqTerminalSemiAssembly& GetTerminalSemiAssembly() const { return St().Assembly; }

	/**
	 * Staged V11 terminal semi part names inside TerminalSemiV11StagingRoot.
	 * Thirteen parts: the rigid V13 ramp (TruckTrailerRampV11) is not loaded;
	 * the V14 folding platform below is the semi's loading hardware.
	 */
	static const TCHAR* const TerminalSemiV11StagingRoot;
	static constexpr int32 TerminalSemiV11PartCount = 13;
	static const TCHAR* const TerminalSemiV11PartNames[TerminalSemiV11PartCount];

	/**
	 * Task 03 step 1 (September 12, 2026): the semi's loading hardware. The two
	 * rear doors swing about their authored post hinges; the rigid V13 ramp —
	 * which has no stow that clears the header, doors or floor — is replaced by
	 * a two-panel folding platform hinged at the rear sill, folding over itself,
	 * with fold-down legs. Every pose is a rotation about a measured axis in the
	 * semi root frame; the sequence is doors → platform → fold → legs and back;
	 * travel readiness is derived from the hinge angles and a swept clearance check.
	 *
	 * Actor task r3 step 2 (September 16, 2026): V15 repairs the V14 panels for
	 * the V11 loader, measured against the runtime machine — the V14 side rails
	 * (x ±95..109) left 190 cm of clear deck under a 208 cm wheel track, so every
	 * wheel would have sat in a rail at any angle. V15 is a plain 224 cm deck with
	 * edge-band fittings (fold knuckles, stow pads at x ±109..112, ≤4 cm) and
	 * 8 mm treads; it deploys LEVEL on its legs, as authored, and the mobile
	 * approach ramp below brings the apron up to its tip. FREQUENCY-owned Blender
	 * build (library/blender/build_semi_folding_platform_v15.py), Foundry staged
	 * with quarantine job, manifest, SHA-256 and UCX collision.
	 */
	static const TCHAR* const TerminalSemiPlatformV15StagingRoot;
	static constexpr int32 TerminalSemiPlatformV15PartCount = 3;
	static const TCHAR* const TerminalSemiPlatformV15PartNames[TerminalSemiPlatformV15PartCount];

	/**
	 * Mobile yard approach ramp (FREQUENCY-owned Blender build,
	 * library/blender/build_yard_approach_ramp_v1.py, Foundry staged with UCX
	 * collision). Measured against the V11 loader: the lowest mast solid is 8.3 cm
	 * above the wheel plane about 64 cm ahead of the front axle, so every relative
	 * angle change on the route stays at or under 5.5 deg — a 5.0 deg lead-in longer
	 * than the 191 cm wheelbase, then 10.5 deg up to a 1.5 cm lip resting 25 cm onto
	 * the level V15 deck. Clear deck 236 cm between 8 cm curbs; the loader is 211 cm
	 * wide with its outer tyre faces at ±104.2.
	 */
	static const TCHAR* const TerminalApproachRampMeshPath;
	struct FFreqApproachRampProfile
	{
		double LeadDeg = 5.0;
		double LeadLengthCm = 230.0;
		double MainDeg = 10.5;
		double ToeTopCm = 1.0;
		double LipThicknessCm = 1.5;
		double LipOverlapCm = 25.0;
		double ClearHalfWidthCm = 118.0;
		double CurbWidthCm = 6.0;
		double CurbHeightCm = 8.0;
		/** Authored: the level V15 deck top above the apron (0.9 root seat + 146 deck). */
		double PlatformDeckTopCm = 146.9;
		/** Overall authored width including the running gear (mesh bounds). */
		double OverallHalfWidthCm = 156.0;
		double KinkTopCm() const;
		/** Lip top above the apron: platform deck top + lip plate. */
		double TopCm() const;
		double MainLengthCm() const;
		/** Toe edge to the platform tip face along the climb. */
		double RunToPlatformTipCm() const;
		/** Surface height above the apron at U cm from the toe along the climb; 0 before the toe,
		 *  the lip plate over the platform deck for LipOverlapCm past the tip. */
		double SurfaceCm(double U) const;
	};
	static const FFreqApproachRampProfile& ApproachRampProfile();
	/**
	 * Creates the staged approach ramp under Parent with its toe edge at ToeWorld (apron
	 * height) climbing along Inward; static, blocking through the mesh's authored UCX
	 * collision. Null when the staged mesh is missing.
	 */
	static UStaticMeshComponent* CreateApproachRamp(AActor* Owner, USceneComponent* Parent,
		const FVector& ToeWorld, const FVector& Inward, const FName& ComponentName);
	/**
	 * Loads the three staged V15 platform parts in their neutral (level, legs down) pose
	 * as static blocking components at RootTransform (the semi root frame). For the
	 * regression that must run the production trailer approach without the whole semi.
	 */
	static int32 CreateLevelPlatformParts(AActor* Owner, USceneComponent* Parent, const FTransform& RootTransform,
		TArray<TObjectPtr<UStaticMeshComponent>>& OutParts);
	/**
	 * Measured trailer structure in the semi root frame (cm): rear posts, header, sill,
	 * floor slab, interior floor, walls, roof, interior ceiling and the front bulkhead,
	 * from build_terminal_semi_v13.py. The staged V13 trailer and portal meshes import
	 * with convex hulls that fill the doorway and the box interior, so those two parts
	 * carry no collision and these boxes are the trailer's blocking structure for every
	 * vehicle, load and hardware query. Shared with the handoff regression.
	 */
	struct FFreqTrailerStructureBox { const TCHAR* Name; FBox Box; };
	static constexpr int32 TerminalTrailerStructureCount = 11;
	static const FFreqTrailerStructureBox* MeasuredTerminalTrailerStructure();
	/** Builds the measured structure as static query-blocking boxes under Parent (at RootTransform for a detached frame). */
	static int32 CreateTerminalTrailerStructure(AActor* Owner, USceneComponent* Parent, const FTransform* RootTransform,
		const TCHAR* ComponentPrefix, TArray<TObjectPtr<UPrimitiveComponent>>& OutBoxes);
	/** Harbor final integration (2026-11-09): the tag on every component the task 07 investor finish builds (its rect
	 *  lights and dressing meshes). */
	static FName Task07BuiltTag();
	/** Destroys Owner's components that carry Tag but are not listed in Built: components the owner inherited with a
	 *  copy of its actor rather than built itself. Returns how many it destroyed. */
	static int32 RetireUnbuiltTaggedComponents(AActor* Owner, FName Tag, const TArray<TObjectPtr<UActorComponent>>& Built);
	/** Semi root frame (cm): platform tip Y, deck top Z and interior floor top Z. */
	static constexpr double TerminalPlatformTipY = -1843.0;
	static constexpr double TerminalPlatformDeckTopZ = 146.0;
	static constexpr double TerminalInteriorFloorTopZ = 145.0;
	static constexpr double TerminalSillY = -1468.0;
	UStaticMeshComponent* GetTerminalApproachRamp() const { return St().ApproachRamp; }

	enum class EFreqSemiHardwareState : uint8
	{
		Travel,
		OpeningDoors,
		LoweringPlatform,
		UnfoldingPlatform,
		DroppingLegs,
		Loading,
		RaisingLegs,
		FoldingPlatform,
		RaisingPlatform,
		ClosingDoors,
		Blocked,
	};
	static const TCHAR* SemiHardwareStateName(EFreqSemiHardwareState State);

	/** One hinge: a measured axis in the semi root frame and its two authorised poses. */
	struct FFreqSemiHardwareHinge
	{
		FVector AxisPointCm = FVector::ZeroVector;
		FVector AxisDirection = FVector::XAxisVector;
		double AngleDeg = 0.0;
		double TravelDeg = 0.0;
		double LoadingDeg = 0.0;
		double RateDegPerSec = 15.0;
	};

	struct FFreqSemiLoadingHardware
	{
		TObjectPtr<USceneComponent> DoorPortHinge;
		TObjectPtr<USceneComponent> DoorStarboardHinge;
		TObjectPtr<USceneComponent> SillHinge;
		TObjectPtr<USceneComponent> FoldHinge;
		TObjectPtr<USceneComponent> LegHinge;
		TObjectPtr<UStaticMeshComponent> DoorPort;
		TObjectPtr<UStaticMeshComponent> DoorStarboard;
		TObjectPtr<UStaticMeshComponent> PlatformInner;
		TObjectPtr<UStaticMeshComponent> PlatformOuter;
		TObjectPtr<UStaticMeshComponent> PlatformLegs;
		FFreqSemiHardwareHinge DoorPortHingeSpec;
		FFreqSemiHardwareHinge DoorStarboardHingeSpec;
		FFreqSemiHardwareHinge Sill;
		FFreqSemiHardwareHinge Fold;
		FFreqSemiHardwareHinge Legs;
		EFreqSemiHardwareState State = EFreqSemiHardwareState::Travel;
		bool bWantLoading = false;
		FString Blocker;
		bool bAssembled = false;
		int32 PlatformPartsLoaded = 0;
		TArray<FName> MissingPlatformParts;
	};

	/** Rotation about the hinge axis by AngleDeg, expressed in the frame the axis point lives in. */
	static FTransform SemiHingeTransform(const FFreqSemiHardwareHinge& Hinge, double AngleDeg);
	/** Names the first obstacle the box penetrates by more than ToleranceCm on every axis, or empty. */
	static FString FirstBoxIntersection(const FBox& Moving, const TArray<TPair<FString, FBox>>& Obstacles, double ToleranceCm);

	/** Creates the semi root under the berth frame, assembles the V13 parts and the loading hardware once; no placement. */
	bool EnsureTerminalSemiAssembled();
	/** Re-parents the two doors to hinge components and loads the V15 platform under the sill hinge. Once per assembly. */
	bool AssembleSemiLoadingHardware();
	/** Sets every hinge to its Loading or Travel pose at once (presentation, no motion). */
	void SetSemiHardwarePoseImmediate(bool bLoading);
	/** Asks the hardware to reach the Loading (doors open, platform deployed) or Travel configuration by motion. */
	void RequestSemiLoadingHardware(bool bLoading);
	/** Advances the active motion by DeltaSeconds with a swept clearance check; holds as Blocked on a penetration. */
	void UpdateSemiLoadingHardware(double DeltaSeconds);
	/** True only when every hinge is at its travel pose and the stowed package clears the closed doors and the header. */
	bool IsSemiTravelReady(FString& OutReason) const;
	FString GetSemiHardwareStateText() const;
	const FFreqSemiLoadingHardware& GetSemiLoadingHardware() const { return St().Hardware; }
	/**
	 * Root-local boxes of one hardware part at the given hinge angles. Doors use
	 * their mesh bounds; platform parts use their authored elements (deck, rails,
	 * treads, pin, knuckles, legs, feet, brace) so a rotated hull does not merge
	 * one element's reach with another's height. bForClearance drops elements
	 * that are seated in the trailer structure by design (the sill pin).
	 */
	TArray<FBox> SemiHardwarePartLocalBoxes(const UStaticMeshComponent* Part, double DoorPortDeg, double DoorStarboardDeg,
		double SillDeg, double FoldDeg, double LegDeg, bool bForClearance) const;
	/** Union of the part's element boxes (reporting and the focused test). */
	FBox SemiHardwarePartLocalBox(const UStaticMeshComponent* Part, double DoorPortDeg, double DoorStarboardDeg,
		double SillDeg, double FoldDeg, double LegDeg) const;
	/** Names the first penetration along one hinge's motion from FromDeg to ToDeg, or empty when the sweep is clear. */
	FString SemiHardwareSweepBlocker(EFreqSemiHardwareState Phase, double FromDeg, double ToDeg) const;

	UStaticMeshComponent* GetQuayMeshSlot() const { return QuayMeshSlot; }
	UHierarchicalInstancedStaticMeshComponent* GetBollardInstances() const { return BollardInstances; }
	UHierarchicalInstancedStaticMeshComponent* GetFenderInstances() const { return FenderInstances; }
	UHierarchicalInstancedStaticMeshComponent* GetTireBumperInstances() const
	{
		return TireBumperInstances;
	}
	UInstancedStaticMeshComponent* GetBarrelInstances() const { return BarrelInstances; }
	UInstancedStaticMeshComponent* GetServiceCompartmentInstances() const { return ServiceCompartmentInstances; }
	UStaticMeshComponent* GetWarehouseMeshSlot() const { return WarehouseMeshSlot; }
	UStaticMeshComponent* GetWarehouseAnnexMeshSlot() const { return WarehouseAnnexMeshSlot; }
	UInstancedStaticMeshComponent* GetWarehouseRoofVentInstances() const { return WarehouseRoofVentInstances; }
	UInstancedStaticMeshComponent* GetWarehouseExhaustStackInstances() const { return WarehouseExhaustStackInstances; }
	UInstancedStaticMeshComponent* GetTerminalContainerInstances() const { return TerminalContainerInstances; }
	UInstancedStaticMeshComponent* GetTankFarmInstances() const { return TankFarmInstances; }
	UInstancedStaticMeshComponent* GetPipeRackInstances() const { return PipeRackInstances; }
	UInstancedStaticMeshComponent* GetPumpServiceBlockInstances() const { return PumpServiceBlockInstances; }
	UInstancedStaticMeshComponent* GetLightingMastInstances() const { return LightingMastInstances; }
	UInstancedStaticMeshComponent* GetPowerPoleInstances() const { return PowerPoleInstances; }
	UInstancedStaticMeshComponent* GetTarpedPileInstances() const { return TarpedPileInstances; }
	UInstancedStaticMeshComponent* GetCableReelInstances() const { return CableReelInstances; }
	UInstancedStaticMeshComponent* GetTrafficConeInstances() const { return TrafficConeInstances; }
	UInstancedStaticMeshComponent* GetSafetyBarrierInstances() const { return SafetyBarrierInstances; }
	UInstancedStaticMeshComponent* GetConcreteBarrierInstances() const { return ConcreteBarrierInstances; }
	UInstancedStaticMeshComponent* GetServiceTruckInstances() const { return ServiceTruckInstances; }
	UInstancedStaticMeshComponent* GetForkliftInstances() const { return ForkliftInstances; }
	UInstancedStaticMeshComponent* GetPalletBarrelStackInstances() const { return PalletBarrelStackInstances; }
	UInstancedStaticMeshComponent* GetUtilityBuildingInstances() const { return UtilityBuildingInstances; }
	UInstancedStaticMeshComponent* GetLoadingDockFacadeInstances() const { return LoadingDockFacadeInstances; }
	UInstancedStaticMeshComponent* GetWarehouseFacadeFinishInstances() const { return WarehouseFacadeFinishInstances; }
	UInstancedStaticMeshComponent* GetWarehouseBayInteriorMaskInstances() const { return WarehouseBayInteriorMaskInstances; }
	const TArray<TObjectPtr<UBoxComponent>>& GetWarehouseBayStructureCollisions() const
	{
		return WarehouseBayStructureCollisions;
	}
	UStaticMeshComponent* GetTask044BClearanceCargoMesh() const
	{
		return Task044BClearanceCargoMesh;
	}
	UInstancedStaticMeshComponent* GetSecurityGatehouseInstances() const { return SecurityGatehouseInstances; }
	UInstancedStaticMeshComponent* GetApronServiceIslandInstances() const { return ApronServiceIslandInstances; }
	UInstancedStaticMeshComponent* GetQuaySafetyLadderInstances() const { return QuaySafetyLadderInstances; }
	UInstancedStaticMeshComponent* GetQuayGuardrailInstances() const { return QuayGuardrailInstances; }
	UInstancedStaticMeshComponent* GetShorePowerCabinetInstances() const { return ShorePowerCabinetInstances; }
	UInstancedStaticMeshComponent* GetBlueCargoInstances() const { return BlueCargoInstances; }
	UInstancedStaticMeshComponent* GetGreenCargoInstances() const { return GreenCargoInstances; }
	UInstancedStaticMeshComponent* GetSpecialCargoInstances() const { return SpecialCargoInstances; }
	UInstancedStaticMeshComponent* GetTankerTruckInstances() const { return TankerTruckInstances; }
	UInstancedStaticMeshComponent* GetSemiTrailerInstances() const { return SemiTrailerInstances; }
	UInstancedStaticMeshComponent* GetWrappedCargoInstances() const { return WrappedCargoInstances; }
	UInstancedStaticMeshComponent* GetPipeBundleInstances() const { return PipeBundleInstances; }
	UInstancedStaticMeshComponent* GetTerminalSignInstances() const { return TerminalSignInstances; }
	UProceduralMeshComponent* GetApronSurfaceDetails() const { return ApronSurfaceDetails; }
	UInstancedStaticMeshComponent* GetApronOilStainInstances() const { return ApronOilStainInstances; }
	UInstancedStaticMeshComponent* GetApronTireWearInstances() const { return ApronTireWearInstances; }
	UInstancedStaticMeshComponent* GetApronExpansionJointInstances() const { return ApronExpansionJointInstances; }
	UInstancedStaticMeshComponent* GetApronCrackPatchInstances() const { return ApronCrackPatchInstances; }
	UProceduralMeshComponent* GetWarehouseShell() const { return WarehouseShell; }
	UProceduralMeshComponent* GetWarehouseRoof() const { return WarehouseRoof; }
	USplineComponent* GetQuayEdgeSpline() const { return QuayEdgeSpline; }

	// --- B3 landside presentation ownership (migrated from the foundation rig) ---
	UProceduralMeshComponent* GetQuayMass() const { return QuayMass; }
	UProceduralMeshComponent* GetBerthApron() const { return BerthApron; }
	UProceduralMeshComponent* GetShorelineRevetment() const { return ShorelineRevetment; }
	UProceduralMeshComponent* GetVerticalQuayWall() const { return VerticalQuayWall; }
	UProceduralMeshComponent* GetQuayBoundaryCurb() const { return QuayBoundaryCurb; }
	UProceduralMeshComponent* GetQuaySafetyLine() const { return QuaySafetyLine; }
	UProceduralMeshComponent* GetTerminalStagingBand() const { return TerminalStagingBand; }
	UProceduralMeshComponent* GetLaneMarkings() const { return LaneMarkings; }
	UProceduralMeshComponent* GetLandTerminalCauseway() const { return LandTerminalCauseway; }
	UProceduralMeshComponent* GetLandTerminalReclaimedGround() const { return LandTerminalReclaimedGround; }
	UProceduralMeshComponent* GetLandTerminalExitRoad() const { return LandTerminalExitRoad; }
	UProceduralMeshComponent* GetLandTerminalMarkings() const { return LandTerminalMarkings; }
	UProceduralMeshComponent* GetLandTerminalCheckpoint() const { return LandTerminalCheckpoint; }
	UInstancedStaticMeshComponent* GetLandTerminalLightInstances() const { return LandTerminalLightInstances; }

protected:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TObjectPtr<USceneComponent> BerthFrame;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TObjectPtr<UStaticMeshComponent> QuayMeshSlot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TObjectPtr<USplineComponent> QuayEdgeSpline;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TObjectPtr<UHierarchicalInstancedStaticMeshComponent> BollardInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TObjectPtr<UHierarchicalInstancedStaticMeshComponent> FenderInstances;

	/** Task 035: stacked rubber tire bumpers filling the bays between vertical fenders. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TObjectPtr<UHierarchicalInstancedStaticMeshComponent> TireBumperInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UProceduralMeshComponent> WarehouseShell;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UProceduralMeshComponent> WarehouseRoof;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UProceduralMeshComponent> WarehouseDetails;

	/** Qualified PSX Shipyard terminal building; procedural shell remains fallback-only. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UStaticMeshComponent> WarehouseMeshSlot;

	/** Second Foundry warehouse module; together the pair forms the terminal frontage. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UStaticMeshComponent> WarehouseAnnexMeshSlot;

	/** Blender-authored roof ventilators seated along both warehouse ridgelines. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> WarehouseRoofVentInstances;

	/** Blender-authored exhaust stacks seated on both warehouse roofs. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> WarehouseExhaustStackInstances;

	/** Dense, bounded landside container field using the installed PSX Shipyard cargo mesh. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> TerminalContainerInstances;

	/** Eight-vessel process and storage tank farm. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> TankFarmInstances;

	/** Overhead process-pipe corridors and their vertical rack supports. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> PipeRackInstances;

	/** Pump skids and terminal service blocks beside the tank farm. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> PumpServiceBlockInstances;

	/** Tall terminal-area light masts defining the circulation edge. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> LightingMastInstances;

	/** Cable-bearing utility poles establishing a vertical industrial apron rhythm. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Operational Clutter")
	TObjectPtr<UInstancedStaticMeshComponent> PowerPoleInstances;

	/** Irregular tarped project-cargo piles placed beside active working zones. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Operational Clutter")
	TObjectPtr<UInstancedStaticMeshComponent> TarpedPileInstances;

	/** Traffic cones protecting both service-lane edges without blocking circulation. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Operational Clutter")
	TObjectPtr<UInstancedStaticMeshComponent> TrafficConeInstances;

	/** High-visibility barriers separating service traffic from process equipment. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> SafetyBarrierInstances;

	/** Shaped concrete barriers protecting the two outer service clusters. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> ConcreteBarrierInstances;

	/** Detailed service trucks operating in the apron circulation lane. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> ServiceTruckInstances;

	/** Detailed forklifts working the container-yard perimeter and warehouse frontage. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> ForkliftInstances;

	/** Palletized barrel cargo arranged outside the marked working lanes. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> PalletBarrelStackInstances;

	/** Detailed utility-building modules at the back of the industrial process apron. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> UtilityBuildingInstances;

	/** Detailed Blender-authored loading bays that replace the warehouse's flat frontage read. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> LoadingDockFacadeInstances;

	/** Four finished industrial facade bays spanning both warehouse fronts. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> WarehouseFacadeFinishInstances;

	/** No-collision dark back liners that keep the white donor shell out of all eight open bay throats. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> WarehouseBayInteriorMaskInstances;

	/**
	 * Explicit jamb/header query volumes. The authored open-bay mesh itself has
	 * no collision so each aperture remains genuinely traversable.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TArray<TObjectPtr<UBoxComponent>> WarehouseBayStructureCollisions;

	/**
	 * Measured concrete members of each open bay: the raised front threshold and
	 * the two recessed side floor slabs. These remain separate from the jambs so
	 * the loading platform can support wheels and block fork penetration without
	 * sealing either doorway.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TArray<TObjectPtr<UBoxComponent>> WarehouseBayPlatformCollisions;

	/** Centered inner/outer concrete transitions matching the repaired warehouse stock. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TArray<TObjectPtr<UProceduralMeshComponent>> WarehouseBayTransitionCollisions;

	/** Raised wrapped load paired with one unassigned parked forklift for the 044B clearance proof. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UStaticMeshComponent> Task044BClearanceCargoMesh;

	/** Warm, shadowed interior illumination for the four C++-owned open loading bays. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TArray<TObjectPtr<USpotLightComponent>> WarehouseBayLights;

	/** Neutral low-shadow fill that makes the static raised-load clearance witness readable in Lit. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UPointLightComponent> Task044BClearanceFillLight;

	/** Landside security checkpoint controlling the terminal entrance. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> SecurityGatehouseInstances;

	/** Emergency and electrical service islands breaking up the open apron. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> ApronServiceIslandInstances;

	/** Quay-face escape ladders from the staged Blender detail kit. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Quay Detail")
	TObjectPtr<UInstancedStaticMeshComponent> QuaySafetyLadderInstances;

	/** Authored guardrail banks protecting the outer quay edge while leaving crane access clear. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Quay Detail")
	TObjectPtr<UInstancedStaticMeshComponent> QuayGuardrailInstances;

	/** Shore-power cabinets positioned behind the waterside stand-off line. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Quay Detail")
	TObjectPtr<UInstancedStaticMeshComponent> ShorePowerCabinetInstances;

	/** Blue ISO cargo variation in the working container clusters. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Detail")
	TObjectPtr<UInstancedStaticMeshComponent> BlueCargoInstances;

	/** Green ISO cargo variation in the working container clusters. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Detail")
	TObjectPtr<UInstancedStaticMeshComponent> GreenCargoInstances;

	/** IBC pallet cargo along terminal service edges. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Detail")
	TObjectPtr<UInstancedStaticMeshComponent> SpecialCargoInstances;

	/** Cable-reel cargo along terminal service edges. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Detail")
	TObjectPtr<UInstancedStaticMeshComponent> CableReelInstances;

	/** Heavy chemical tankers staged in the waterside logistics pocket. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Identity")
	TObjectPtr<UInstancedStaticMeshComponent> TankerTruckInstances;

	/** Full-length semi-trailers using the protected dispatch lane. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Identity")
	TObjectPtr<UInstancedStaticMeshComponent> SemiTrailerInstances;

	/** Bulky wrapped freight marshalled at three warehouse/service edges. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Identity")
	TObjectPtr<UInstancedStaticMeshComponent> WrappedCargoInstances;

	/** Project-cargo pipe stock held in two outer apron clusters. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Identity")
	TObjectPtr<UInstancedStaticMeshComponent> PipeBundleInstances;

	/** Raised-letter terminal identity mounted in front of both warehouse facades. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Cargo Identity")
	TObjectPtr<UInstancedStaticMeshComponent> TerminalSignInstances;

	/** Thin C++-owned expansion joints, tire paths, patches, and safety accents. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> ApronSurfaceDetails;

	/** Textured, low-profile wear overlays that replace the flat blockout surface read. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Surface Fidelity")
	TObjectPtr<UInstancedStaticMeshComponent> ApronOilStainInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Surface Fidelity")
	TObjectPtr<UInstancedStaticMeshComponent> ApronTireWearInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Surface Fidelity")
	TObjectPtr<UInstancedStaticMeshComponent> ApronExpansionJointInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Surface Fidelity")
	TObjectPtr<UInstancedStaticMeshComponent> ApronCrackPatchInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> BarrelInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> PipeInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Infrastructure")
	TObjectPtr<UInstancedStaticMeshComponent> ServiceCompartmentInstances;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Site")
	TArray<TObjectPtr<USceneComponent>> MooringLineAnchors;

	// B3: landside presentation surfaces owned by the site, not the rig. The rig keeps only
	// vessel proxies, splines, sockets, and validation anchors.
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> QuayMass;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> BerthApron;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> ShorelineRevetment;

	/** Narrow full-height industrial quay face replacing the former horizontal shoreline band. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> VerticalQuayWall;

	/** Flush concrete fascia covering the owned shoreline-to-apron seam. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> QuayBoundaryCurb;

	/** Weathered safety-yellow strip marking the working quay edge. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> QuaySafetyLine;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> TerminalStagingBand;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Landside")
	TObjectPtr<UProceduralMeshComponent> LaneMarkings;

	/** Two-lane bridge from the marine apron to the reclaimed landside terminal. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Land Terminal")
	TObjectPtr<UProceduralMeshComponent> LandTerminalCauseway;

	/** Engineered fill that establishes a genuine landside logistics apron beyond the water. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Land Terminal")
	TObjectPtr<UProceduralMeshComponent> LandTerminalReclaimedGround;

	/** Asphalt release road continuing from the checkpoint toward the offsite network. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Land Terminal")
	TObjectPtr<UProceduralMeshComponent> LandTerminalExitRoad;

	/** Lane edges, center dashes, stop line, and four dispatch staging bays. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Land Terminal")
	TObjectPtr<UProceduralMeshComponent> LandTerminalMarkings;

	/** Safety-yellow portal and channelization islands for the controlled gate. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Land Terminal")
	TObjectPtr<UProceduralMeshComponent> LandTerminalCheckpoint;

	/** Dedicated lighting for the gate, dispatch apron, and outbound release lanes. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FREQ|Harbor|Land Terminal")
	TObjectPtr<UInstancedStaticMeshComponent> LandTerminalLightInstances;

	/**
	 * Runtime-owned Task 044B MIDs for the camera-facing garage and parked
	 * forklift fleet. Explicit ownership prevents a reconcile or PIE duplicate
	 * from falling back to stale, slot-misaligned overrides.
	 */
	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Task044BFrontageMids;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Task044BForkliftMids;

	/**
	 * V23 component-owned parked fleet. The rejected single-mesh HISM remains
	 * only as a hidden transform carrier until Task 044C assigns actor routes.
	 */
	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> Task044BGarageInteriorMid;

	/** Stable PBR finish for the measured procedural warehouse side/rear shell and roof. */
	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> Task044BWarehouseShellMid;

	/** Task 07 investor frame finish: runtime-owned lights, apron seams and finishes (never saved). */
	int32 ApplyTask07BayInteriorLights();
	int32 ApplyTrailerLoadingLights();
	int32 ApplyTask07BargeHoldLights();
	int32 ApplyTask07ApronFinish();
	int32 ApplyTask07WarehouseSkin();
	int32 ApplyTask07PaintDialBack();
	URectLightComponent* EnsureTask07RectLight(TArray<TObjectPtr<URectLightComponent>>& Pool, int32 Index, const TCHAR* Prefix);
	/** Task 07 r3 item 1: the service truck's FREQUENCY door wordmark on both cab doors of a station's tractor
	 *  (attached to its TruckCabV11 part; the tractor mesh, paint, route and job are untouched). */
	UStaticMeshComponent* AttachSemiDoorWordmark(const TArray<TObjectPtr<UStaticMeshComponent>>& Parts);

	UPROPERTY(Transient)
	TArray<TObjectPtr<UStaticMeshComponent>> SemiDoorWordmarks;

	UPROPERTY(Transient)
	TArray<TObjectPtr<URectLightComponent>> Task07BayLights;

	UPROPERTY(Transient)
	TArray<TObjectPtr<URectLightComponent>> TrailerLoadingLights;

	UPROPERTY(Transient)
	TArray<TObjectPtr<URectLightComponent>> Task07HoldLights;

	/** Every component this actor's task 07 finish built in its own world. Simulate copies the editor-world actor with all
	 *  of its components but not these transient lists, so the copy used to build a second set of lights and dressing
	 *  beside the inherited one (2026-11-09: 40 rect lights in Simulate against 20 in the editor; the inherited half kept
	 *  its start-up brightness and ignored the look settings, so each trailer held two work lights and only one dimmed). */
	UPROPERTY(Transient)
	TArray<TObjectPtr<UActorComponent>> Task07BuiltComponents;

	/** Tags and lists a component the task 07 finish has just built. */
	void NoteTask07Built(UActorComponent* Component);

	UPROPERTY(Transient)
	TObjectPtr<UInstancedStaticMeshComponent> Task07ApronJoints;

	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> Task07ApronMid;

	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> Task07ApronJointMid;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Task07PaintMids;

	/** Visual-only runtime ISM (no collision, shadow, Lumen card, distance field or ray-tracing entry). */
	UInstancedStaticMeshComponent* EnsureTask07VisualIsm(TObjectPtr<UInstancedStaticMeshComponent>& Slot, const TCHAR* Name);

	UPROPERTY(Transient)
	TArray<TObjectPtr<UInstancedStaticMeshComponent>> Task07ApronSlabs;

	/** +X backdrop (2026-09-29): a clean concrete quay wall with rubber fenders along the container port's water
	 *  faces across the channel, from below the waterline to 20 cm above its deck. The photogrammetry stacks there
	 *  reach down into the water as stretched sheets (the "melt"); the wall covers that band. Visual only, no
	 *  collision, never saved; freq.Harbor.Backdrop.FarQuayWall 0 removes it. */
	int32 ApplyFarQuayBackdropWall();

	UPROPERTY(Transient)
	TObjectPtr<UInstancedStaticMeshComponent> FarQuayWall;

	UPROPERTY(Transient)
	TObjectPtr<UInstancedStaticMeshComponent> FarQuayFenders;

	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> FarQuayWallMid;

	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> FarQuayFenderMid;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Task07ApronSlabMids;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Task07SkinMids;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Task07WearMids;

	UPROPERTY(Transient)
	bool bTask044BFrontageFidelityApplied = false;

	UPROPERTY(Transient)
	bool bTask044BHeroFidelityApplied = false;

	UPROPERTY(Transient)
	bool bRetiredGroundVehiclesDisabled = false;

public:
	/**
	 * One docked terminal semi station: the assembled V11 semi, its loading hardware (doors and the
	 * level V15 platform on hinges), the measured trailer structure, the mobile approach ramp, and
	 * the warehouse loader that fills it. Four stations run the same code: station 0 at the
	 * configured doorway with forklift 2, station 1 at doorway 0 with forklift 5, and (warehouse
	 * apron task, September 21, 2026) station 2 at bay 3 with forklift 8 carrying sandbag pallets
	 * and station 3 at bay 1 with forklift 9 carrying IBC totes. Components are owned by this
	 * actor (OwnedComponents keeps them alive); the play world rebuilds its own.
	 */
	struct FFreqSemiStation
	{
		FString Label;
		/** Unique component-name prefix for this station's parts, hinges, structure and ramp. */
		FString Prefix;
		/** Prefix for the loader machine, its supplies and stands (FFreqForkliftHandoff::FLayout::NamePrefix). */
		FString HandoffPrefix;
		int32 PreferredDoorway = 2;
		int32 LoaderForkliftIndex = 2;
		/** Independent pallet identities queued for this station's trailer shift. */
		int32 TrailerLoadCount = 1;
		/** Loads already aboard when freq.Harbor.Yard.MidWorkStart is on (FLayout::HeadStartLoads). */
		int32 MidWorkLoads = 0;
		FFreqPalletStock::ECargoKind Cargo = FFreqPalletStock::ECargoKind::MaintenanceDrums;
		TObjectPtr<USceneComponent> Root;
		TArray<TObjectPtr<UStaticMeshComponent>> Parts;
		FFreqTerminalSemiAssembly Assembly;
		TArray<TObjectPtr<USceneComponent>> Hinges;
		FFreqSemiLoadingHardware Hardware;
		TObjectPtr<UStaticMeshComponent> ApproachRamp;
		TArray<TObjectPtr<UPrimitiveComponent>> Structure;
		bool bHardwareTicking = false;
		FFreqForkliftHandoff Handoff;
		bool bHandoffTicking = false;
		/** Part two step 4 (2026-11-03): the last load is confirmed with its loader parked clear on the apron, so
		 *  the semi folds its legs and platform and closes its doors for departure (requested once). */
		bool bClosingForDeparture = false;
		int32 Doorway = -1;
		/** Docked at the bay's far (undriven) opening: the site adds the two concrete dock transitions that
		 *  opening lacks (see MeasuredFarDoorRamps) so the loader can leave the bay over the threshold. */
		bool bFarOpening = false;
		TArray<TObjectPtr<UProceduralMeshComponent>> FarDoorTransitions;
		/** Why the station could not dock (empty when placed): reported to the software, never hidden. */
		FString PlacementBlocker;
	};
	static constexpr int32 SemiStationCount = 4;
	TArray<FFreqSemiStation> SemiStations;
	/** Station the per-station member functions act on (0 unless a loop selects another). */
	int32 ActiveSemiStation = 0;
	FFreqSemiStation& St() { return SemiStations[ActiveSemiStation]; }
	const FFreqSemiStation& St() const { return SemiStations[ActiveSemiStation]; }
	/** Scoped selection of a station for the per-station member functions. */
	struct FStationScope
	{
		AFrequencyHarborSiteActor& Site; int32 Previous;
		FStationScope(AFrequencyHarborSiteActor& InSite, int32 Index) : Site(InSite), Previous(InSite.ActiveSemiStation) { Site.ActiveSemiStation = Index; }
		~FStationScope() { Site.ActiveSemiStation = Previous; }
	};
	void EnsureSemiStationsDefined();
protected:
	void UpdateActorTickNeed();
	void ApplySemiHardwareAngles();
	FFreqSemiHardwareHinge* SemiHardwareHingeForPhase(EFreqSemiHardwareState Phase);
	const FFreqSemiHardwareHinge* SemiHardwareHingeForPhase(EFreqSemiHardwareState Phase) const;

	/** Task 03: hero service trucks (static), placed with the same overlap guard. */
	UPROPERTY(Transient)
	TArray<TObjectPtr<USceneComponent>> ServiceTruckRoots;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UStaticMeshComponent>> ServiceTruckPartComponents;

	TArray<FFreqStaticVehicle> ServiceTrucks;

	/** The active survey's identity and phase, as reported by its owner (fleet report context only). */
	FString SupportingSurveyRunId;
	int32 SupportingSurveyPhase = -1;
	FString SupportingSurveyPhaseState;
	/** Shared by the service runs: the pose of Vehicle at DistanceCm along Route on
	 *  the finite apron slab, the first blocker between two footprints (collision sweep, visible parked
	 *  vehicles, and the no-collision level props: masts, poles, islands), and the rolling wheel spin. */
	bool VehicleRoutePose(const FFreqStaticVehicle& Vehicle, const FFreqServiceTruckRoute& Route, double LocalFrontYaw,
		double DistanceCm, FTransform& OutTransform, FBox& OutFootprint, FString& OutReason) const;
	FString VehicleRouteBlocker(const FFreqStaticVehicle& Vehicle, const FBox& From, const FBox& To) const;
	static void SpinVehicleWheels(FFreqStaticVehicle& Vehicle, double LocalFrontYaw, double& WheelAngleRadians, double DistanceCm);

	/** Physical stock at the former seven loading/receiving stations (superseded by the hub rows; retained code). */
	TArray<FFreqPalletStock> LoadingStationStock;
	void EnsureLoadingStationStock();
	/** The placed apron's serialized slab carries blocking collision in this game world. */
	bool bApronBearingSurfaceReady = false;
	static constexpr int32 WarehouseLoaderForkliftIndex = 2;
	static constexpr int32 SecondLoaderForkliftIndex = 5;
	/** Stations 2 and 3 add two loader machines beyond the level's eight parked V11 stand-ins: the
	 *  kinematic loaders are built from the V11 geometry in play; the editor world seats two extra
	 *  stand-in instances at their start poses so both worlds show the same machines. */
	static constexpr int32 ThirdLoaderForkliftIndex = 8;
	static constexpr int32 FourthLoaderForkliftIndex = 9;
	static constexpr int32 LandsideForkliftCount = 12;
	void SetHandoffTicking(bool bTicking);
	void EnsureForkliftHandoff();
	/** The loader's start distance along its lane (root, from the ramp toe toward the trailer): on the
	 *  docked bay's floor slab, measured from the facade instance whose lane centre is the loader lane. */
	double LoaderStartU(const FVector& TipWorld, const FVector& Inward) const;
	/** Editor world: seats each station's loader stand-in at the pose its kinematic machine starts from in play. */
	void SeatLoaderStandIns();
	const FFreqForkliftHandoff& GetForkliftHandoff() const { return St().Handoff; }


	/** Assembles (once) and places the hero service trucks at their apron spots. */
	void PresentServiceTrucks();
	/** World footprint of every placed static vehicle other than Exclude, for overlap checks. */
	FString FirstStaticVehicleOverlap(const FBox& Footprint, double MarginCm, const FFreqStaticVehicle* Exclude) const;

	/** Places the assembled semi at the first clear warehouse doorway, preferring the configured one. */
	void PlaceTerminalSemiAtDoorway();
	/** Facade instance (BerthFrame-local transform) whose bay holds the lane at world x LaneX. */
	bool FindFacadeForLane(double LaneX, FTransform& OutFacadeLocal, int32& OutFacadeIndex, bool& bOutFarSide) const;
	/** Builds the active station's far-door transitions (visible concrete wedges with blocking collision). */
	void EnsureFarDoorTransitions();
	/** Re-seats the two warehouse-frontage forklifts as the semi's dock pair, out of the bays. */
	void SeatDockForkliftsBesideSemi(const FBox& SemiWorldFootprint, double GradeZ);

public:
	/** Names the first visible parked vehicle whose footprint overlaps Footprint (with a margin), or empty. */
	FString FirstVehicleOverlap(const FBox& Footprint, double MarginCm, const TSet<int32>& IgnoredForkliftIndices) const;
	/** Axis-aligned footprint test with a clearance margin; public for the focused check. */
	static bool FootprintsOverlap(const FBox& A, const FBox& B, double MarginCm);
	/** World-space box of one instance: mesh bounds through the instance transform. */
	static FBox InstanceWorldBox(const UInstancedStaticMeshComponent* Component, int32 Index);
	int32 GetPlacedSemiDoorway() const { return St().Doorway; }
	/** The two frontage forklifts plus the tank-farm loner, parked as one dock row. */
	static constexpr int32 DockForkliftIndices[3] = {6, 7, 5};
	/** Local yaw (degrees) of the fork direction, from the mesh bounds' long axis and asymmetry. */
	static double ForkliftForkYawFromBounds(const FBox& LocalBounds);

	/** Task 03 steps 2-3: create/report the warehouse-loader forklift handoff (console + focused check). */
	void EnsureWarehouseLoaderHandoff() { EnsureForkliftHandoff(); }
	const FFreqForkliftHandoff& GetWarehouseLoaderHandoff() const { return St().Handoff; }

	// ---------------------------------------------------------------------------------------------
	// Fleet assignments (September 16, 2026): every machine has a job. The gated supply hub on the
	// apron receives supplies from three outdoor supply rows through six yard shuttles (forklifts
	// 0, 1, 3, 4, 6, 7); forklift 2 remains the warehouse loader at the terminal semi; forklift 5
	// stands at the maintenance stand where service truck two works on it; service truck one fuels
	// at the apron fuel station; the dispatch truck keeps the survey support job; a second terminal
	// semi waits at warehouse one's west doorway for its loading slot.
	// ---------------------------------------------------------------------------------------------
	static const TCHAR* const YardFenceKitStagingRoot;
	static const TCHAR* const YardFuelStationStagingRoot;
	/** Hub compound (apron cm): fence line rectangle and the three 12 m sliding-gate openings (south,
	 *  east, north). It stands east of the fixed crane (whose slewing house sweeps a ~19 m circle about
	 *  (-1440, 4300)) and east of the docked terminal semi (tractor at x -362..-8, nose y 8179), between
	 *  the apron's light masts at (1800, 6550) and (5400, 6550) and the utility poles on y 7650 (x 1200,
	 *  3600, 6000), all of which carry no collision and must never be driven through: x 1300..4300,
	 *  y 5300..8000. The south and north gates share one centreline (x 2500) so the collinear lanes
	 *  stop 5.7 m short of each other; the east lanes end 4 m east of them. */
	static constexpr double HubMinX = 1300.0, HubMaxX = 4300.0, HubMinY = 5300.0, HubMaxY = 8000.0;
	static constexpr double HubCenterX = (HubMinX + HubMaxX) * 0.5;
	static constexpr double HubGateHalfWidthCm = 600.0;
	/** South/north gate centreline (x) and east gate centreline (y). */
	static constexpr double HubEndGateCenterX = 2500.0;
	static constexpr double HubSideGateCenterY = 6800.0;
	/** West gate centreline (y), September 22: 3 m north of the east gate's so the south lane's
	 *  carried tote clears the light mast standing inside the compound at (1800, 6550) by 80 cm. */
	static constexpr double HubWestGateCenterY = 7100.0;
	/** Marked service roads: the fuel truck's on y 3700 south of the south rows (between the quay
	 *  stand-off line and the light mast at (5600, 4100)); the maintenance truck's on y 9150 north of
	 *  the north rows (between the y 8800 lane line and the pump service blocks). */
	static constexpr double FuelRoadY = 3700.0;
	static constexpr double MaintenanceRoadY = 9150.0;
	/** Maintenance zone (September 22, 2026): a marked section north of the maintenance road's east
	 *  end, between the road and the pump skids (y 10090+), holding the service pad the north
	 *  shuttles visit after their shift, the truck's stop on the road beside it and the zone's
	 *  equipment along its east and north sides. The machines reach the pad along the y 8850 lane
	 *  line (clear of the parked north stands and of the road), cross the road on x 4200 (their
	 *  turn at the crossing sweeps 3.35 m about the front axle, 1.4 m short of the truck's nose at
	 *  x 4635 when it stands at its stop) and enter the pad eastbound on y 9650, front axle at
	 *  (5100, 9650). No machine ever stands on the pad without a job in progress; nothing
	 *  is under repair. */
	static constexpr double MaintenanceZoneMinX = 4500.0, MaintenanceZoneMaxX = 6400.0;
	static constexpr double MaintenanceZoneMinY = 9330.0, MaintenanceZoneMaxY = 10020.0;
	static constexpr double MaintenancePadX = 5100.0, MaintenancePadY = 9650.0;
	static constexpr double MaintenanceLaneY = 8850.0;
	static constexpr double MaintenanceCrossingX = 4200.0;
	/** Service truck duty layout (round 5, September 22, 2026). The project owner rejected trucks that drive a
	 *  straight road out, wait, and back the whole road home ("sits in a park zone ... serves only as a
	 *  placeholder"). Every truck now drives a checked circuit forward, turns around with a short two-point
	 *  turn only where a road ends, works at each stop with a hose connected, and keeps a continuous duty
	 *  cycle for the whole run. Every leg below was swept against the placed harbor (masts, poles,
	 *  barriers, stations, parked machines, the crane's slewing sweep) before it was written here.
	 *
	 *  East yard: a one-way ring — west on the fuel road through the east depot's canopy (y 3700), north
	 *  on x 6300, east on y 8200, south on x 10600 — driven only by the east fuel truck, whose home is the
	 *  depot lane (facing west). The east service bay stands on the ring's east leg (the truck's stop at
	 *  (10600, 5400) heading south, the tire & air and lube & oil stations on the east verge). The south
	 *  shuttles are reached by continuing west past the ring's corner: a two-point turn into the emptied
	 *  south row pocket at x 4800 brings the truck about, and it backs 1.5 m and 7 m onto the S2 and S1
	 *  stops and drives out forward. The maintenance truck works the north road on its own: its home is a
	 *  stand on the maintenance road east of the zone (facing west); its round passes the pad, turns about
	 *  north of the road at x 3700, returns east past the north stands and turns about again in the open
	 *  apron north-east of the ring (x 8600) to come home forward. The fuel truck refuels it from the
	 *  ring's north leg, beside its stand. */
	static constexpr double EastRingWestX = 6300.0;
	static constexpr double EastRingNorthY = 8200.0;
	static constexpr double EastRingEastX = 10600.0;
	static constexpr double ServiceRingTurnRadiusCm = 1000.0;
	static constexpr double EastServiceBayStopY = 5400.0;
	/** Centre line of the east service bay's two stations on the ring's east verge (open side west). */
	static constexpr double EastServiceBayEquipX = 11290.0;
	/** The maintenance truck's home stand on the maintenance road (facing west), 10 m east of the zone. */
	static constexpr double MaintenanceHomeX = 7400.0;
	/** Two-point turns: forward 90 deg into a pocket beside the road, backing 90 deg out onto the road the
	 *  other way (the truck ends 2 R along the road from where it started). */
	static constexpr double TwoPointTurnRadiusCm = 900.0;
	static constexpr double SouthTurnStartX = 4800.0;
	static constexpr double NorthTurnStartX = 3700.0;
	/** The maintenance truck's east turnaround: forward-left into the open apron north of the road (its
	 *  nose stops 1.5 m short of the green cargo row at y 10572), backing out onto the road heading west. */
	static constexpr double NorthEastTurnStartX = 8600.0;
	/** East fuel depot (September 17 position; v3 kit since September 22): canopy centre on the fuel road;
	 *  the truck stands under it facing west, the dispenser island on its north side, the bunded bulk
	 *  tank north of the island. */
	static constexpr double EastFuelStationX = 7800.0;
	/** Off-stall standby on the existing fuel road; depot replenishment remains at 7800. */
	static constexpr double EastFuelStandbyX = 6750.0;
	/** West fuel depot (moved September 22 for a drive-through loop): canopy on x -7000 at y 5500, lane
	 *  north-south, the truck passing south under it; island on the east side, tank bund east of that.
	 *  The west loop: south on x -7000 through the depot, west on y 3600 (the wharf deck edge is y 3280),
	 *  north on x -9700 past the west service bay, east on y 10400, south on x -7000 past terminal semi
	 *  two's tractor. The tote spur branches east on y 7200 to the tote shuttles' rears and turns about
	 *  in the pocket south of the spur (backing 90 deg, then forward-left out) clear of the crane. */
	static constexpr double WestFuelStationX = -7000.0;
	static constexpr double WestFuelStationY = 5500.0;
	/** More than one 931 cm truck length clear of the shared depot stall. */
	static constexpr double WestFuelStandbyY = 4400.0;
	static constexpr double WestFuelStationYawDeg = 90.0;
	static constexpr double WestLoopWestX = -9700.0;
	static constexpr double WestLoopNorthY = 10400.0;
	static constexpr double WestLoopSouthY = 3600.0;
	static constexpr double WestServiceBayStopY = 7650.0;
	static constexpr double WestServiceBayEquipX = -10290.0;
	static constexpr double ToteSpurY = 7200.0;
	static constexpr double ToteSpurStopX = -500.0;
	static constexpr double ToteTurnRadiusCm = 800.0;
	/** Crane slewing sweep the service trucks keep clear of: the SlewUpper's counterweight reaches
	 *  sqrt(710^2 + 1700^2) = 1842 cm from the crane actor's origin. */
	static constexpr double CraneSlewAxisX = -1317.0;
	static constexpr double CraneSlewAxisY = 3952.0;
	static constexpr double CraneSlewSweepRadiusCm = 1842.0;
	static constexpr int32 YardShuttleCount = 8;
	struct FFreqYardShuttleSpec
	{
		int32 ForkliftIndex;
		const TCHAR* Prefix;
		const TCHAR* ActorId;
		FVector2D GatePoint;
		FVector Inward;
		FVector2D Corner;
		FVector RowDirection;
		int32 PalletCount;
		FFreqPalletStock::ECargoKind Cargo;
		/** This machine's own job geometry: first pallet centre along its row, nearest hub stand
		 *  centre past its gate, and its turn rate about the front axle. Every machine carries a
		 *  different combination so no two run mirrored copies of one pattern; the turn rate follows
		 *  the load's stability (tall drum stacks turn slower than stacked sacks or cases). */
		double RowFirstPalletCm;
		double FirstSlotCm;
		double PivotRateDegPerSec;
	};
	static const FFreqYardShuttleSpec YardShuttleSpecs[YardShuttleCount];
	const TArray<FFreqForkliftHandoff>& GetYardShuttles() const { return YardShuttles; }
	/** All supporting actors (trucks, semis, forklifts) as software observations, in one stable order. */
	TArray<TSharedRef<FJsonObject>> GetSupportingActorStates() const;
	/** Part two step 4 (project owner, 2026-11-03): the two section drones, over the loading zone (the supply hub with its
	 *  shuttles' rows and stands) and over the 18-wheeler unit storage (the four loading bays), each drawing its section
	 *  from these snapshots of actual job states, pallet bodies and machine poses. */
	UPROPERTY(Transient)
	TArray<TObjectPtr<UFreqHarborSectionDroneComponent>> SectionDrones;
	void EnsureSectionDrones();
	FFreqSectionSnapshot MakeLoadingZoneSnapshot() const;
	FFreqSectionSnapshot MakeTruckBaySnapshot() const;
	/** Console/report: one line per assigned machine with its actual physical state. */
	void ReportFleetAssignments() const;
	/** Focused checks: the hub fence/gate instances, fuel station and yard stock counts. */
	int32 GetHubFenceInstanceCount() const;
	int32 GetHubGateInstanceCount() const;
	int32 GetFuelStationInstanceCount() const;
	int32 GetYardStockCount() const { return YardStaticStock.Num(); }

private:
	/** Fenced compound with three sliding gates, from the staged fence kit (blocking UCX). */
	void EnsureSupplyHub();
	/** Six yard shuttle jobs, one per gate lane, built from the parked machines' identities. */
	void EnsureYardShuttles();
	/** Both apron fuel stations (island, canopy, tank): east on the fuel road, west on x -7000. */
	void EnsureFuelStation();
	/** Retires (parks below the apron) any visible placed prop instance whose footprint lies in a
	 *  docked station's working lane: the semi, its approach ramp or its loader's home. Measured in
	 *  both worlds after the stations are placed; a prop never stands in a working lane. */
	void RetireApronPropsFromLoadingLanes();
	/** Static supplies stacked outside the hub and stock inside it (game world; no transferable inventory). */
	void EnsureYardStock();
	/** The six shuttle machines' parked stand-ins wait at their route corners (editor and play worlds;
	 *  in play the kinematic machines replace them there). */
	void SeatShuttleStandIns();
	UPROPERTY(Transient)
	bool bShuttleStandInsSeated = false;
	UInstancedStaticMeshComponent* YardProps(const FString& Name, const TCHAR* MeshPath, bool bBlocking);
	TSharedRef<FJsonObject> MakeForkliftActorState(int32 ForkliftIndex) const;
	TSharedRef<FJsonObject> MakeTruckActorState(int32 TruckIndex) const;
	TSharedRef<FJsonObject> MakeSemiActorState(int32 StationIndex) const;
public:
	struct FFreqServiceRun;
private:
	/** Plain-language job line for one service run in its current state (dashboard and HUD). */
	FString ServiceRunDescription(const FFreqServiceRun& Run, bool bShort) const;
	/** Centre and facing of a station's painted loader home (the handoff's ClearU park pose). */
	bool LoaderHomeCenter(const FFreqSemiStation& Station, FVector2D& OutCenter, double& OutYawDeg) const;
	/** Fuel truck two's measured stop centres on its west road (semi two's tractor, forklift 5's home). */
	bool FuelTwoStopCenters(FVector2D& OutCabStop, FVector2D& OutLoaderStop) const;

	TArray<FFreqForkliftHandoff> YardShuttles;
	bool bYardShuttlesTicking = false;

public:
	/** One service truck's job (September 17, 2026): a checked car-like route from its marked bay to
	 *  service stops beside parked machines, a timed hold at each stop once that machine has actually
	 *  parked, and the backing return to the same bay. Every state is a physical fact of the truck. */
	struct FFreqServiceRun
	{
		FString ActorId;
		FString JobId;
		FString Description;
		int32 TruckIndex = -1;
		FFreqServiceTruckRoute Route;
		struct FStop
		{
			double DistanceCm = 0.0;
			/** Yard shuttle whose parked machine is serviced here; -1 = no shuttle gate. */
			int32 ShuttleIndex = -1;
			/** Semi station whose loading must be Done (semi loaded, loader parked at its home); -1 = none.
			 *  A stop with neither gate is served as soon as the truck reaches it. */
			int32 StationIndex = -1;
			FString MachineId;
			/** Plain-language names of the served machine for the dashboard and the HUD. */
			FString Label;
			FString ShortLabel;
			/** Keep working at this stop until the next stop's machine has parked (a service job that
			 *  continues instead of an idle wait beside the stand). */
			bool bWorkUntilNextGate = false;
			/** Yard shuttle held at its start pose until this stop's service completes (pre-shift service):
			 *  the site sets the machine's start hold when the run is defined and releases it here. */
			int32 ReleaseShuttleIndex = -1;
			/** The maintenance zone's pad stop: the truck drives here when a machine's service trip
			 *  begins, works while the machine stands on the pad, stays for the next visit and backs
			 *  home only when every visit is complete and the last machine is back on its stand. */
			bool bServicePad = false;
			/** The truck's own service bay: at this stop the truck is the machine being worked on —
			 *  it stands between the tire station and the oil station for the hold, then backs home. */
			bool bTruckServiceBay = false;
			/** Duty rounds (round 5): what the truck does at this stop. */
			enum class EKind : uint8
			{
				Machine,      // the served machine's job (fuel or service) at its stand, hose connected
				DepotLoad,    // the fuel truck loads diesel from its depot's bulk tank at the island
				OwnService,   // the truck is serviced at the service bay (tires, air, oil)
				TruckRefuel,  // the fuel truck refuels another service truck standing at its home
				Inspection,   // the maintenance truck inspects a machine at its stand (pre-shift or PM)
			};
			EKind Kind = EKind::Machine;
			/** Served when its assigned service is unfinished and its machine is ready; an
			 *  optional stop that is not due is driven past, never waited at. */
			bool bOptional = false;
			/** Hold at this stop; negative = the run's HoldSeconds. */
			double HoldSecondsOverride = -1.0;
			/** TruckRefuel: the service truck refuelled here (it must be standing at its home). */
			int32 TargetTruckIndex = -1;
			/** Due-tracking identity (machine id, "own_service:<truck>", "refuel:<truck>", ...). */
			FString CustomerKey;
			/** World point the hose runs to (the machine's inlet, the island's nozzle, the station's
			 *  reel); a second point for a stop that connects two lines (air and oil at the bay). */
			FVector HoseTarget = FVector::ZeroVector;
			FVector HoseTargetTwo = FVector::ZeroVector;
			bool bHoseFromTarget = false;
		};
		TArray<FStop> Stops;
		/** Round 5 duty cycle: a plan-route round that is part of its truck's continuous duty. When it
		 *  completes, the truck's scheduler chooses its next due round (never a finished-and-parked end). */
		bool bDutyRound = false;
		/** The round is driven only when one of these customers is due (all of them when
		 *  bTriggerNeedsAll: the south round waits until both south rows are empty, the pocket it
		 *  turns in included); empty = never chosen alone. The pad stop's key is "pad". */
		TArray<FString> TriggerKeys;
		bool bTriggerNeedsAll = false;
		/** Apron a round's two-point turn swings through; when set, the round leaves only while no pallet stands in it. */
		FBox2D TurnPocket = FBox2D(ForceInit);
		FString RoundName;
		/** Rounds of this truck completed so far (the software's shift counter). */
		int32 CompletedRounds = 0;
		/** Stops actually served on the current lap (optional stops that were due). */
		TArray<int32> ServedStops;
		/** This run starts only once the named earlier run of the same truck is complete (one truck, two
		 *  rounds: pre-shift service from its bay at the start, field service after the machines park). */
		int32 PrerequisiteRunIndex = -1;
		double HoldSeconds = 40.0;
		/** Plain-language identity for descriptions: "Fuel truck", "refuel"/"refuelling"/"refuelled", home. */
		FString DisplayName;
		FString VerbBase;
		FString VerbIng;
		FString VerbPast;
		FString HomeName;
		double MaxSpeedCmPerSec = 150.0;
		double ReturnSpeedCmPerSec = 60.0;
		FString State = TEXT("waiting");
		FString Reason;
		double DistanceCm = 0.0;
		double DriveSpeedCmPerSec = 0.0;
		double MeasuredSpeedCmPerSec = 0.0;
		double LocalFrontYaw = 0.0;
		double WheelAngleRadians = 0.0;
		double HeldSeconds = 0.0;
		int32 NextStop = 0;
		bool bInitialized = false;
		bool bReturning = false;
		FTransform HomeTransform = FTransform::Identity;
		/** Duty rounds: whether the stop the truck stands at is served (decided once on arrival: a required
		 *  stop always, an optional one only when its customer is due and ready), and the stop whose hose
		 *  is laid out (-1 = hoses stowed on the truck). */
		bool bStopDecided = false;
		bool bServeCurrentStop = false;
		int32 HoseStop = -1;
	};
	/** One post-shift visit of a yard shuttle to the maintenance pad, in sequence. */
	struct FFreqServiceVisit
	{
		int32 ShuttleIndex = -1;
		FString ShortName;
		bool bBegun = false;
		bool bServiced = false;
		bool bComplete = false;
		/** Continuous yard storage: the shuttle's storage cycles at its last pad service (due again after the next). */
		int32 ServedCycle = 0;
	};
	const TArray<FFreqServiceVisit>& GetServiceVisits() const { return ServiceVisits; }
	/** The yard shuttle a stop refuels when that shuttle works continuously (due after each full set it stores); else null. */
	const FFreqForkliftHandoff* ContinuousShuttleOf(const FFreqServiceRun::FStop& Stop) const;
	/** Whether a due stop can start or keep a round: a continuous shuttle while it works (it parks when the truck is
	 *  committed to it); any other machine when IsStopReady. */
	bool IsStopServiceable(const FFreqServiceRun::FStop& Stop) const;
	/** No pallet stands in the apron this round's two-point turn swings through. */
	bool IsTurnPocketClear(const FFreqServiceRun& Run) const;
	/** Legs of a shuttle's service trip from its parked stand to the pad (measured from the spec). */
	bool ServiceTripLegsFor(int32 ShuttleIndex, TArray<FFreqForkliftHandoff::FServiceLeg>& OutLegs) const;
	const TArray<FFreqServiceRun>& GetServiceRuns() const { return ServiceRuns; }
	/** Focused checks: define one run directly (test apron) and tick it through the site's controller. */
	FFreqServiceRun& AddServiceRunForTest(const FFreqServiceRun& Run) { bServiceRunsTicking = true; SetActorTickEnabled(true); return ServiceRuns.Add_GetRef(Run); }
	bool InitializeServiceRun(FFreqServiceRun& Run);
	void TickServiceRun(FFreqServiceRun& Run, double DeltaSeconds);
	/** Round 5 duty scheduler (public for the focused checks). */
	int32 GetTruckActiveRound(int32 TruckIndex) const { return TruckActiveRound.IsValidIndex(TruckIndex) ? TruckActiveRound[TruckIndex] : -1; }
	bool IsCustomerDue(const FString& Key) const;
	void MarkCustomerServed(const FString& Key) { CustomerLastServed.Add(Key, ServiceClockSeconds); }
	/** Advances the site's service clock (tests drive due intervals without waiting). */
	void AdvanceServiceClockForTest(double Seconds) { ServiceClockSeconds += Seconds; }
	/** Registers a duty round for a truck (test apron); the scheduler then runs it like the site's own. */
	FFreqServiceRun& AddDutyRoundForTest(const FFreqServiceRun& Run);
	int32 GetVisibleHoseSegmentCount() const;
	/** One duty round's lap for a truck on its plan route (the scheduler ticks only the active round). */
	void TickDutyRound(FFreqServiceRun& Run, double DeltaSeconds);
	/** The truck stands at its home (placed) pose and is not driving a round. */
	bool IsTruckStandingAtHome(int32 TruckIndex) const;
private:
	/** Plain-language standby line for a truck with no due round (what it waits for, and why). */
	FString TruckStandbyText(int32 TruckIndex, bool bShort) const;
	/** The next stop of a duty round that will actually be served (decided, or a required stop, or an
	 *  optional one whose customer is due and ready now); -1 when only the drive home remains. */
	int32 NextServedStop(const FFreqServiceRun& Run) const;
	/** Another truck is refuelling this one (or has committed to it): it stays at its stand. */
	bool IsTruckBeingServed(int32 TruckIndex) const;
	/** Lays the hose line(s) of the stop the truck works at (fuel, depot, air and oil, service line). */
	void LayStopHoses(const FFreqServiceRun& Run, const FFreqServiceRun::FStop& Stop);
	/** Where the stop's hose connects: its fixed point (island nozzle, station reel) or the nearest face
	 *  of the served machine or truck, from the served object's actual bounds at this moment. */
	FVector StopHoseTarget(const FFreqServiceRun::FStop& Stop, const FVector& From) const;
	/** A fuel customer's actual inlet: a forklift's LPG fill valve, the filler on a semi's or a service
	 *  truck's chassis tank. The served body comes with it, so the hose is laid round that body. */
	struct FHoseInlet
	{
		FVector Port = FVector::ZeroVector;
		FVector Outward = FVector::ZeroVector;
		FTransform Body = FTransform::Identity;
		FBox LocalBounds = FBox(ForceInit);
		FString Name;
		bool bValid = false;
		/** The forklift whose fill valve this is; its valve has no collision and is measured from the kit's own surface. */
		const FFreqForkliftMachine* ValveMachine = nullptr;
	};
	FHoseInlet StopHoseInlet(const FFreqServiceRun::FStop& Stop, const FVector& From) const;
	/** From the truck's reel down to the apron, round the served body where the straight run would pass
	 *  under or through it, up the body's side and onto the inlet. */
	TArray<FVector> HosePathToInlet(const FVector& Reel, const FHoseInlet& Inlet) const;
	/** Oriented route checks for plan routes: the truck's own box turns with the chassis, so a truck in
	 *  a turn is judged by the space it occupies (the axis-aligned box of a turning truck is up to 1.5 m
	 *  wider and stopped the ring beside the utility pole's crossarm bounds). Masts and poles are judged
	 *  by their trunks, the parts a truck can meet below its 3.9 m height. */
	FString VehicleRouteBlockerOriented(const FFreqStaticVehicle& Vehicle, const FTransform& From, const FTransform& To) const;
	static bool OrientedBoxOverlapsBox(const FTransform& Pose, const FBox& LocalBounds, const FBox& WorldBox, double MarginCm);
	static bool OrientedBoxesOverlap(const FTransform& PoseA, const FBox& LocalA, const FTransform& PoseB, const FBox& LocalB, double MarginCm);
	/** Each truck's placed home pose (its duty rounds start and end there). */
	TArray<FTransform> TruckHomeTransforms;
	TArray<FFreqServiceRun> ServiceRuns;
	bool bServiceRunsTicking = false;
	TArray<FFreqServiceVisit> ServiceVisits;
	/** Per truck: the round it is driving (index into ServiceRuns), or -1 while it stands by at home. */
	TArray<int32> TruckActiveRound;
	/** Per truck: why it stands at home (nothing due yet; names the next machine it waits for). */
	TArray<FString> TruckStandbyReason;
	/** The service fleet's own clock and each customer's last service (due again after the interval). */
	double ServiceClockSeconds = 0.0;
	TMap<FString, double> CustomerLastServed;
	/** Continuous yard storage: each shuttle customer's storage cycles at its last service. */
	TMap<FString, int32> CustomerServedCycles;
	/** A stop's machine gate (parked, loading finished, truck at home); due = ready and not served
	 *  within the top-up interval. */
	bool IsStopReady(const FFreqServiceRun::FStop& Stop) const;
	bool IsStopDue(const FFreqServiceRun::FStop& Stop) const;
	/** Chooses and starts each idle truck's next due round, in the truck's priority order. */
	void TickServiceDuty(double DeltaSeconds);
	void StartDutyRound(int32 RunIndex);
	/** Hose lines (a sagging chain of thin rubber tubes) shown only while a stop's work is in progress. */
	UPROPERTY(Transient)
	TArray<TObjectPtr<UStaticMeshComponent>> HoseSegmentComponents;
	static constexpr int32 HoseSegmentsPerLine = 14;
	static constexpr int32 HoseLinesPerTruck = 2;
	void EnsureServiceHoses();
	void LayHose(int32 TruckIndex, int32 Line, const FVector& From, const FVector& To);
	/** Lays a line along its anchors and returns the points the segments were laid between. LegSag scales each leg's
	 *  hang (1 hangs, 0 lies straight along a body); without it every leg hangs. */
	TArray<FVector> LayHosePath(int32 TruckIndex, int32 Line, const TArray<FVector>& Anchors, const TArray<double>* LegSag = nullptr);
	/** Steps the apron legs of a line (from FirstApronLeg up to the rise to the inlet) sideways round anything standing in their way. */
	void RouteHoseRoundObstacles(TArray<FVector>& Path, int32 FirstApronLeg) const;
	/** Each truck's line as routed when it went on; it stays there for the hold. */
	TMap<int32, TArray<FVector>> HoseRoutes;
	/** Whether each truck's latest fill line read seated and clear when it went on. */
	const FFreqServiceRun* BusiestServiceRun(int32& OutStandbyTruck) const;
	void StowHoses(int32 TruckIndex);
	/** The truck's hose reel (rear body side facing the served point), in world space. */
	FVector TruckHoseReel(int32 TruckIndex, const FVector& Toward) const;
	/** Part two step 4 (project owner, 2026-11-03: the fuel line must actually connect to the truck, no visible gap). Filler
	 *  necks on the chassis tanks the service truck v2 and terminal semi v20 kits model without one (two per service
	 *  truck, one per semi tractor), on the vehicle root at the measured filler point. */
	UPROPERTY(Transient)
	TArray<TObjectPtr<UStaticMeshComponent>> FillerNeckComponents;
	void EnsureFillerNecks();
	/** +1 when the service truck v2 kit's own x is the root's x, -1 when mirrored: measured once on the deck's
	 *  transfer-tank filler, the one inlet the kit models off its centre line. */
	double ServiceKitMirror(int32 TruckIndex) const;
	mutable double CachedServiceKitMirror = 0.0;
	/** A service truck v2 kit point on the truck as it stands: kit x (cm, before the mirror), ahead of the kit origin
	 *  toward the cab (cm), up from the apron (cm). */
	FVector ServiceKitPoint(int32 TruckIndex, double KitXCm, double AheadCm, double UpCm) const;
	/** The fuel-station fill: one dispenser line into the deck transfer tank's filler, over the island-side
	 *  compartment cap; the other into the island-side chassis tank's filler neck. Measured and logged once. */
	void LayDepotCouplings(const FFreqServiceRun& Run, const FFreqServiceRun::FStop& Stop, bool bMeasure);
	/** The truck's own end of a customer fuel line: off its deck hose reel, over the compartment cap on the
	 *  customer's side and down that side to the apron. */
	TArray<FVector> TruckReelLegs(int32 TruckIndex, const FVector& Toward) const;
	/** A laid line against the world: the surface under its end (the inlet) and its swept path clear of every body. */
	FString MeasureHoseLine(const TArray<FVector>& Points, bool bMeasureInlet, const FFreqForkliftMachine* ValveMachine = nullptr) const;
	/** PBR finish for a staged FREQUENCY kit: every material slot gets the Hopper PBR master with the
	 *  slot's own colour, wear, roughness and metal (the FBX import's flat Phong read as a cartoon). */
	void ApplyKitFinish(UMeshComponent* Component);
	/** Game world: the north shuttles' post-shift visits to the pad, one at a time, gated on the
	 *  truck standing at its stop before a machine crosses the road. */
	void TickServiceVisits(double DeltaSeconds);
	/** The visit whose machine the truck serves or waits for next; -1 when all are complete. */
	int32 CurrentServiceVisit() const;
	/** Game world: the fuel and maintenance trucks' jobs from the placed trucks and the shuttle corners. */
	void EnsureServiceRuns();
	void SetServiceRunState(FFreqServiceRun& Run, const FString& State, const FString& Reason = FString());
	/** Painted bay outlines (no collision) for every truck bay, service stop and shuttle stand. */
	void EnsureYardBayMarkings();
	UPROPERTY(Transient)
	TObjectPtr<UProceduralMeshComponent> YardBayMarkings;
	TArray<FFreqPalletStock> YardStaticStock;
	UPROPERTY(Transient)
	TObjectPtr<USceneComponent> SupplyHubRoot;
	UPROPERTY(Transient)
	TArray<TObjectPtr<UInstancedStaticMeshComponent>> YardPropInstances;
	/** Counts survive PIE duplication so a presented compound is not built twice in the play world. */
	UPROPERTY(Transient)
	int32 HubFenceCount = 0;
	UPROPERTY(Transient)
	int32 HubGateCount = 0;
	UPROPERTY(Transient)
	int32 FuelStationCount = 0;
	UPROPERTY(Transient)
	bool bYardPropsBuilt = false;
	/** Static scenery pallets (props) and the harbor props reused around the hub. */
	void EnsureYardProps();
	void RetirePropsPiercingContainers();

public:
	/** Game world only: gives the apron's existing serialized slab blocking collision so the
	 *  loader's wheels, the pallet and every station's stock actually bear on it. Idempotent;
	 *  rebuilds no geometry and saves nothing. */
	void EnsureApronBearingSurface();
	bool IsApronBearingSurfaceReady() const { return bApronBearingSurfaceReady; }

	/**
	 * Measured solids of the qualified open-bay stock (v12, platform-transition-extended),
	 * in facade-local centimetres before the instance yaw: local -Y is the bay interior,
	 * +Y the apron, the bay's driven door is centred at local X -560 and its floor slab and
	 * guide rails at local X -625. Shared by the placed site's collision construction and
	 * the focused handoff regression so both test the same production geometry.
	 */
	struct FFreqBayPlatformBox
	{
		const TCHAR* Name;
		FVector Center;
		FVector Extent;
	};
	/** One dock-ramp wedge: a prism from the facade base plane up to the surface sloping from
	 *  (TopY, TopZ) to (ToeY, ToeZ) across [CenterX - HalfWidth, CenterX + HalfWidth]. */
	struct FFreqBayPlatformRamp
	{
		const TCHAR* Name;
		double CenterX;
		double HalfWidth;
		double TopY;
		double TopZ;
		double ToeY;
		double ToeZ;
	};
	static constexpr int32 BayPlatformBoxCount = 6;
	static constexpr int32 BayPlatformRampCount = 2;
	/** Measured lateral centre of the bay's drive lane (floor slab / guide rails), facade-local. */
	static constexpr double BayDriveLaneOffsetX = 625.0;
	/** Measured depth of the bay floor slab behind the wall plane, facade-local. */
	static constexpr double BayInteriorSlabDepthCm = 525.0;
	/** Measured front wall: 38 cm thick, centred on the facade's local Y = 0 plane. */
	static constexpr double BayFrontWallHalfDepthCm = 19.0;
	/** Measured clear door opening height above the facade base. */
	static constexpr double BayDoorOpeningHeightCm = 460.0;
	static const FFreqBayPlatformBox* MeasuredBayPlatformBoxes();
	static const FFreqBayPlatformRamp* MeasuredBayPlatformRamps();
	/** The same two transitions mirrored to a bay's far door (local X +560): the driven door's measured
	 *  wedges, added by the site (visible concrete, blocking) when a station docks at the far opening,
	 *  whose flat slab otherwise ends at a bare 24 cm threshold the V11 loader cannot cross. */
	static const FFreqBayPlatformRamp* MeasuredFarDoorRamps();
	/** World-space envelopes a yard shuttle's job occupies outside its gate at grade, each tested on its
	 *  own: the machine's travel strip along its row (248.5 cm behind the corner to the far edge of the
	 *  last pallet, 211 wide) and its turn sweep (335 cm about the corner). Doorway placement measures
	 *  occupancy against them with the same 0.5 m margin as against a parked vehicle. */
	static void YardShuttleJobFootprints(const FFreqYardShuttleSpec& Spec, double GradeZ, TArray<FBox>& OutEnvelopes);
	/** Builds the closed wedge prism (8 vertices, 12 triangles) of one ramp in the frame FacadeTransform maps into. */
	static void BuildBayPlatformRampMesh(const FFreqBayPlatformRamp& Ramp, const FTransform& FacadeTransform,
		TArray<FVector>& OutVertices, TArray<int32>& OutTriangles);

	void ConfigureSplinesAndSockets();
	void ConfigureIndustrialInfrastructure();
	void ConfigureTask044BOpenWarehouseShells();
	void ConfigureTask044BGarageInteriorMasks();
	void ConfigureTask044BGarageStructureCollision();
	void ConfigureTask044BStaticClearanceWitness();
	void ExcludeUnqualifiedInvestorFleetFromPresentation();
	void DisableVisualCargoCollision(UInstancedStaticMeshComponent* Component);
	void RemoveTask044BOrphanedRoofVent();
	void BuildLandsidePresentationGeometry();
	/** Painted material-lane and zone network; the placed actor's serialized sections
	 *  cannot carry it, so the game world rebuilds it at BeginPlay without saving. */
	void BuildLaneMarkingNetwork();
	void BuildLandTerminalGeometry();
	void ConfigureApronWearOverlays();
	void ApplyCatalogMeshes();

	/**
	 * Task 035: rebuilds only the berth-face rubber protection — the vertical fender
	 * cadence and the stacked tire bumpers between them. Every other piece of quay and
	 * terminal hardware stays in ConfigureIndustrialInfrastructure().
	 */
	void ConfigureQuayProtection();

protected:
#if WITH_EDITORONLY_DATA
	/** Flip true in Details / ObjectTools to run ConfigureQuayProtection() once. */
	UPROPERTY(EditAnywhere, Transient, Category = "FREQ|Harbor|Site|Task035")
	bool bEditorRefreshQuayProtection = false;
#endif

#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

public:
#if WITH_EDITOR
	/** Details-panel / MCP trigger for the scoped Task 035 protection rebuild (no reconcile). */
	UFUNCTION(CallInEditor, Category = "FREQ|Harbor|Site|Task035")
	void EditorRefreshQuayProtection();
#endif
};
