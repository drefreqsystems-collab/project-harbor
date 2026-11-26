// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"
#include "FreqForkliftMachine.h"
#include "FreqPalletStock.h"

class AActor;
class USceneComponent;
class UPrimitiveComponent;
class UStaticMeshComponent;
class UMaterialInterface;
class UPhysicalMaterial;
struct FCollisionQueryParams;
struct FHitResult;

/** One existing warehouse loader and one persistent loaded pallet.
 * Machinery is collision-checked kinematic equipment. Pallet and each supply
 * body move only through gravity and contact; the controller never poses them.
 */
struct FREQUENCY_API FFreqForkliftHandoff
{
	enum class EStage : uint8
	{
		Create, SettleSource, Approach, Engage, Lift, CarryUp,
		Deposit, Release, Withdraw, Reverse, Done, Blocked,
		/** Trailer loader, after a deposit that is not the last: empty forks push that load the
		 *  measured distance deeper on the receiving rails (RequiredPushCm, judged on the pallet and
		 *  its supplies together) so the next load's tines pass it, then the machine turns off the lane. */
		PushCargo, SidePivot, SideReturn, LanePivot,
		/** Yard shuttle legs: reverse the lifted pallet to the corner, turn to the hub lane, and after the
		 *  delivery reverse to the corner and turn back to the row. */
		CarryBack, PivotToLane, ReturnToPivot, PivotToRow,
		/** Post-shift service trip (maintenance zone, September 22, 2026): the parked shuttle turns
		 *  and drives checked straight legs to the service pad, holds there while the maintenance
		 *  truck works on it, and comes back along the same legs in reverse to its exact stand. */
		ServiceTurn, ServiceDrive, ServicePad,
	};

	/** One straight leg of a service trip, in world XY: the root moves LengthCm along Direction,
	 *  blades leading (forward) or rear leading (reverse); the machine turns about its front axle
	 *  to the leg's heading before driving it. */
	struct FServiceLeg
	{
		FVector Direction = FVector(1.0, 0.0, 0.0);
		double LengthCm = 0.0;
		bool bReverse = false;
	};

	struct FLayout
	{
		FVector TipWorld = FVector::ZeroVector;
		FVector Inward = FVector(0.0, -1.0, 0.0);
		double GradeZ = 0.0;
		/** Trailer interior floor top (world Z). */
		double FloorZ = 0.0;
		/** Legacy single-incline description (tests, older layouts): used only when ProfileCm is empty. */
		double RampDeg = 23.0;
		double SillRunCm = 0.0;
		/**
		 * Piecewise-linear driving surface along Inward: (u cm from TipWorld, height above GradeZ),
		 * increasing u; two points at one u describe a step. Flat apron before the first point,
		 * flat at the last height after the last point. Seeds the bounded wheel probes only;
		 * the actual blocking surfaces decide every pose.
		 */
		TArray<FVector2D> ProfileCm;
		/** u of the trailer sill (start of the interior floor). Derived from SillRunCm when 0. */
		double SillU = 0.0;
		/** Root u at which the returning machine stands wholly on the apron, its leading tips clear of
		 *  the approach. Derived from the machine's blade reach when 0. The trailer loader parks here
		 *  for Done: this pose is its marked apron home, outlined by the bay paint. */
		double ClearU = 0.0;
		double PalletU = -500.0;
		double StartU = -900.0;
		/**
		 * Pallet centre past the sill at the deposit. Bounded by the machine, not by wish:
		 * the V11 mast (320 cm tall, forward face 142 cm ahead of the root) cannot pass the
		 * trailer header (273 cm clear), so the mast must stop short of the header's near
		 * face 16 cm rearward of the sill pin; with 280 cm of fork reach the pallet centre
		 * lands 115 cm inside (near edge 65 cm past the sill, 15 cm of mast clearance).
		 */
		double DepositInsideCm = 115.0;
		/** Drive-in trailer loading (project owner, 2026-11-08): with a container-height mast (MastTopCm) the loader drives
		 *  into the trailer and sets every load on its own low stand, the first at the far end toward the cab and each
		 *  later one a stand pitch nearer the doors. No load is pushed, and the blades never pass a load already inside.
		 *  Distance from the sill pin to the inner face of the front bulkhead; 0 keeps the doorway deposit above. */
		double FarWallInsideCm = 0.0;
		/** Air between the first load's pallet and the front bulkhead. The 255 cm tines reach 67.5 cm past the far face of
		 *  the pallet they carry, so at 85 their tips stop 17.5 cm short of the bulkhead at the deepest set-down. */
		double FarWallGapCm = 85.0;
		/** Centre pitch of the trailer stands: at 240 the blades, which reach 67.5 cm past the pallet they carry, stop
		 *  52.5 cm short of the load set down before. */
		double StandPitchCm = 240.0;
		/** Mast top above the tyre contact plane for a loader that drives into the trailer (0 keeps the authored mast). */
		double MastTopCm = 0.0;
		/** Loads this trailer loader carries in one shift. 1 keeps the single delivery. Above 1, the
		 *  extra pallets wait beside the apron home. At the doorway deposit each later load slides the one already
		 *  inside deeper as it goes in; drive-in loading (FarWallInsideCm) gives each load its own stand instead. */
		int32 TrailerLoadCount = 1;
		/** Mid-work start (project owner, 2026-11-04): this many of the shift's loads are already in the trailer when the job
		 *  begins, at the depths the shift's pushes leave them. Equal to TrailerLoadCount, the loader starts backing out
		 *  after its last load; fewer, it starts on its apron home and turns to the next staged pallet. They are real
		 *  physical stock but no machine delivered them in this run, so they are never reported as confirmed handoffs.
		 *  0 starts the shift from its first load. */
		int32 HeadStartLoads = 0;
		/** Which side of the apron home the extra pallets are staged on, relative to Up x Inward:
		 *  +1 or -1 chooses it for the site's layout; 0 keeps the default alternation by name. */
		double SideRowSign = 0.0;
		double PalletRestCm = 3.0;
		/** Height of the visible receiving stand above the actual trailer floor. */
		double ReceivingRestCm = 40.0;
		/** Component name prefix: <Prefix>Loader, <Prefix>Supplies, <Prefix>PalletSupportPort, ... so several
		 *  machines can share one owner actor. */
		FString NamePrefix = TEXT("FreqWarehouse");
		/**
		 * Yard shuttle: an L-shaped flat apron route from an outdoor supply row into the gated hub.
		 * TipWorld is the gate line on the hub lane and Inward the lane direction into the hub;
		 * PivotWorld is the L corner outside the gate (the front axle centre when the machine turns)
		 * and RowDirection the supply row's direction from that corner. Facing the row, the machine
		 * drives forward to the nearest queued pallet, engages and lifts it, reverses to the corner,
		 * pivots about its front axle to face the hub, carries the pallet forward through the gate,
		 * sets it on a low hub stand (deepest stand first), backs its blades out, reverses to the
		 * corner and pivots back to the row for the next pallet. Every leg is straight and checked;
		 * no pallet ever stands in a later path. FloorZ, the profile, StartU and the sill are unused.
		 */
		bool bYardShuttle = false;
		int32 PalletCount = 1;
		FVector PivotWorld = FVector::ZeroVector;
		FVector RowDirection = FVector(1.0, 0.0, 0.0);
		/** First queued pallet centre from the corner along RowDirection (blade tips are 331 cm ahead of the
		 *  corner-facing start pose; 500 keeps 109 cm of air before the first near face). */
		double RowFirstPalletCm = 500.0;
		/** Centre-to-centre pitch of the queued pallets (the 255 cm tines protrude 67.6 cm past an engaged
		 *  pallet; the next near face stays 112 cm clear at 240). */
		double PalletPitchCm = 240.0;
		/** Nearest hub stand centre past the gate line and the pitch between stands (deepest filled first,
		 *  so the same 240 keeps the blades clear of the pallet set down before). */
		double FirstSlotCm = 340.0;
		double SlotPitchCm = 240.0;
		/** Turn rate about the front axle; the carried load is judged in the blade frame during the turn. The
		 *  rate ramps at PivotAccelDegPerSec2 so the load (342 cm from the axle) never sees more than about
		 *  120 cm/s^2 tangentially: an instant start would kick a tall drum into rocking. */
		double PivotRateDegPerSec = 8.0;
		double PivotAccelDegPerSec2 = 20.0;
		/** Travel-axis acceleration limit on the flat route (half the trailer job's: free sacks and
		 *  cases keep their seat on the deck through every start and stop). */
		double AccelCmPerSec2 = 120.0;
		FFreqPalletStock::ECargoKind Cargo = FFreqPalletStock::ECargoKind::MaintenanceDrums;
	};

	bool Create(AActor* Owner, USceneComponent* Parent, const FLayout& InLayout,
		const TArray<UMaterialInterface*>& MaterialOverrides = {});
	void Tick(double DeltaSeconds);
	void Destroy();
	bool IsComplete() const;
	bool IsPalletInsideTrailer() const;
	bool IsForkliftClearOnApron() const;
	bool HasSourceSeparation() const;
	bool HasReceivingSupport() const;
	bool AreForksClear() const;
	bool HasUsableForkEngagement() const;
	bool HasForkBearing() const;
	bool HasCargoSupport() const { return ActiveStock().IsCargoSupported(); }
	EStage GetStage() const { return Stage; }
	const TCHAR* GetStageName() const;
	/** The step in plain words, for the presentation panels only; logs and software records keep GetStageName(). */
	const TCHAR* GetYardStepWords() const;
	FString GetLoaderStepWords() const;
	const FString& GetFailureReason() const { return FailureReason; }
	const FFreqForkliftMachine& GetMachine() const { return Machine; }
	const FLayout& GetLayout() const { return Layout; }
	UStaticMeshComponent* GetPalletBody() const { return ActiveStock().GetPalletBody(); }
	const TArray<TWeakObjectPtr<UStaticMeshComponent>>& GetCargoBodies() const { return ActiveStock().GetCargoBodies(); }
	/** Drive-in trailer loading: the loader drives in and sets each load on its own stand (FLayout::FarWallInsideCm). */
	bool IsDriveInTrailer() const { return !Layout.bYardShuttle && Layout.FarWallInsideCm > 0.0; }
	/** Lane position (u from TipWorld) of the centre of the trailer stand that receives load Index (0, the first, deepest). */
	double TrailerStandU(int32 Index) const;
	/** Trailer: the active load has been set down and the loader is withdrawing. The load is counted once it rests settled
	 *  on its stand and the loader is clear on the apron; until then it is placed, not yet confirmed. */
	bool IsPlacedAwaitingClearance() const;
	/** Yard: pallets resting on their hub stands right now with the blades out of them (the current stored total). A pallet
	 *  on the blades, being set down or being picked up again is not stored. */
	int32 GetPalletsRestingInHub() const;
	/** Yard: set-downs on hub stands completed over the whole run (every inbound pass), and pallets carried back to the row. */
	int32 GetHubDeliveries() const { return HubDeliveries; }
	int32 GetRowReturns() const { return RowReturns; }
	/** The survey record keeps a description to this many characters (the application's own limit). */
	static constexpr int32 RecordDescriptionChars = 240;
	/**
	 * A continuous hub forklift's record: "Forklift 7: yard shuttle N2, <cargo> <pass>, <progress>; <counts>; <status>".
	 * Its identity, its two hub counts and the whole status are always kept. When the full wording would pass the
	 * record's limit, the route wording (Pass) is left out first, then the pallet progress, then the cargo words, so a
	 * record never ends in the middle of its status ("...parked at its stand for its refuel by service_truc", 2026-11-13).
	 * Pass and Progress may be empty: a machine on a service trip is on no pass and is handling no pallet.
	 */
	static FString ComposeHubRecord(int32 ForkliftIndex, const FString& ShuttleName, const FString& Cargo, const FString& Pass,
		const FString& Progress, const FString& Counts, const FString& Status, int32 MaxChars = RecordDescriptionChars);
	/** The pallet body this job is handling now (from engagement until the blades are out of it); empty otherwise. */
	FString GetHandledPalletId() const;
	/** Yard shuttle: index of the pallet being handled and how many have been set down on hub stands. */
	int32 GetActivePalletIndex() const { return PalletIndex; }
	int32 GetDeliveredPalletCount() const { return DeliveredCount; }
	/** Actual bodies confirmed at the deposit, withdrawal and clear-park boundary. Only what this job delivered:
	 *  a mid-work start's loads were already aboard and are not confirmations. */
	TArray<FString> GetDeliveredPalletIds() const;
	/** Loads physically in the trailer: those this job delivered and those aboard at a mid-work start. */
	int32 GetLoadsAboard() const { return FMath::Max(DeliveredCount, Layout.HeadStartLoads); }
	TArray<FString> GetAboardPalletIds() const;
	/** Loads already in the trailer when this job began (FLayout::HeadStartLoads). */
	int32 GetHeadStartLoads() const { return Layout.HeadStartLoads; }
	/** Deliveries this job actually made. */
	int32 GetLiveDeliveredCount() const { return FMath::Max(DeliveredCount - Layout.HeadStartLoads, 0); }
	/**
	 * Load weights (project owner, 2026-11-19): read-only telemetry kept beside the handoff count. Nothing in the job reads
	 * it back: DeliveredCount, the stages, the park check and every motion decision are exactly as they were.
	 * A weight is the simulated mass of the pallet body and of every supply body on it, each read from its own physics
	 * body, in kg. It is this simulation's mass, never a scale reading.
	 */
	/** The load the blades are bearing now, from the lift until they have let go at the set-down. Unset while the
	 *  blades carry nothing, or while a body of the load has no readable physics mass. */
	TOptional<double> GetCarriedWeightKg() const;
	/** Trailer loader: the weight recorded for load Index of the shift (0, the first). It is recorded once, in the tick
	 *  both blades come clear of that load after its set-down (the Withdraw stage), while the loader is still inside
	 *  the trailer and before it backs down to the apron. Unset until then, and always unset for a load that was aboard
	 *  before the run began (FLayout::HeadStartLoads): that load was never on these blades in this run. */
	TOptional<double> GetRecordedPalletWeightKg(int32 Index) const;
	/** The recorded weights in load order; a load without a record is left out, never written as zero. */
	TArray<double> GetRecordedPalletWeightsKg() const;
	int32 GetRecordedPalletCount() const;
	/** Shift number (1 = the first load) of the load recorded last; 0 before any is recorded. */
	int32 GetLastRecordedPalletNumber() const { return LastRecordedPalletIndex + 1; }
	/** Sum of the recorded weights: the running total while the trailer is loading. */
	double GetRecordedTotalWeightKg() const;
	/** Mean of the recorded weights; unset before the first is recorded. */
	TOptional<double> GetAveragePalletWeightKg() const;
	/** Every load of the shift has been weighed in this run, so the total and the average are the trailer's final
	 *  figures. Never true after a mid-work start: its earlier loads have no record. */
	bool IsTrailerWeightLocked() const;
	int32 GetPalletCount() const { return Layout.bYardShuttle ? YardStock.Num() : 1 + SideStock.Num(); }
	/** Actual world location of every pallet body this job handles (yard: its stock; trailer: the shift's loads). */
	TArray<FVector> GetPalletLocations() const;
	/** Root position along the lane (cm from TipWorld along Inward). */
	double GetRootU() const { return RootUCm; }
	/** World point the root is driving toward in the current stage (a turn reports its own position);
	 *  unset while the machine holds or is finished. */
	TOptional<FVector> GetTravelTargetWorld() const;
	/** Actual root displacement over the last full engine tick, including the
	 *  motion controller's bounded step. Never report its commanded speed as motion. */
	double GetDriveSpeedCmPerSec() const { return MeasuredDriveSpeedCmPerSec; }
	/** The last full tick moved the root by less than the measurement resolution (a micrometre a frame):
	 *  the machine is at rest, whatever stage it reports. A job enters Done inside the tick of its final
	 *  move, so the frame it becomes Done is usually not yet at rest (September 30, N1: published
	 *  complete at 5.76 cm/s, rejected by the survey application, and the retained record froze the run). */
	bool IsAtRest() const { return MeasuredDriveSpeedCmPerSec < AtRestSpeedCmPerSec; }
	static constexpr double AtRestSpeedCmPerSec = 0.001;
	/** Verdict on a sweep hit whose swept box started within contact tolerance of the obstacle (a start
	 *  penetration no deeper than the guard's 0.25 cm). The engine's normal for such a hit is its
	 *  push-out direction, which is not a trustworthy "into the obstacle" test: on September 30 station 1's
	 *  blade, lowering off the deck of the pallet it had just set down (depth 0.000000, normal up), read as
	 *  moving into it and blocked the job for good. Judge it by the geometry itself: the move obstructs only
	 *  if the box still overlaps the obstacle after it and deeper than before. Sliding along a touching
	 *  surface or leaving it is clear; driving into it is not. */
	static bool ShallowStartOverlapObstructs(const FHitResult& Hit, const FVector& BoxHalfExtent,
		const FQuat& Rotation, const FVector& Start, const FVector& End);
	/** Verdict on a sweep hit whose box was already touching the obstacle when the move began, without
	 *  penetrating it (the engine meets it within contact tolerance of the start). At such an edge contact
	 *  the engine's normal can lean a few degrees off the face, so a move along the face reads as moving
	 *  into it: on October 1 FreqShuttleN1 and FreqShuttleS2, lowering a blade 3 cm straight down beside
	 *  the fork-pocket side of the pallet each had just set down (no penetration, normals within 4.9 deg of
	 *  horizontal), blocked their jobs for good. A move within TangentialContactDeg of the contact plane is
	 *  judged by the geometry, as a shallow start overlap is; any other move keeps the normal's verdict. */
	/** Whether this move is driven into a swept contact. A contact past the end of the move is not reached by it. */
	static bool MovingIntoHit(const FHitResult& Hit, const FVector& Move);
	static bool TouchingContactObstructs(const FHitResult& Hit, const FVector& BoxHalfExtent,
		const FQuat& Rotation, const FVector& Start, const FVector& End);
	/** Set while the machine holds for another machine or a foreign load in its swept path. */
	const FString& GetYieldReason() const { return YieldReason; }
	double GetYieldSeconds() const { return YieldSeconds; }
	/** A start hold keeps the machine at its parked start pose (SettleSource) until the site releases it:
	 *  the maintenance truck's pre-shift service of a shuttle at its stand. Reported as waiting with
	 *  this reason; the settle check keeps running so the release enters Approach at once. */
	void SetStartHold(bool bHeld, const FString& Reason = FString());
	bool IsStartHeld() const { return bStartHeld; }
	const FString& GetStartHoldReason() const { return StartHoldReason; }
	/** Yard shuttle at Done: begin the service trip along Legs (outbound order). The machine holds on
	 *  the pad until ReleaseFromServicePad(), then reverses the legs back to its stand and is Done
	 *  again with the trip recorded. False when the machine is not parked and complete. */
	bool BeginServiceTrip(const TArray<FServiceLeg>& Legs, const FString& PadName);
	/** Site gate before a leg (a truck road crossing): the machine waits at the leg boundary while held. */
	void SetTripHold(bool bHeld, const FString& Reason = FString());
	void ReleaseFromServicePad() { bPadReleased = true; }
	bool IsOnServiceTrip() const { return Stage == EStage::ServiceTurn || Stage == EStage::ServiceDrive || Stage == EStage::ServicePad; }
	bool IsOnServicePad() const { return Stage == EStage::ServicePad; }
	bool IsServiceTripReturning() const { return bServiceReturning; }
	bool HasCompletedServiceTrip() const { return bServiceTripDone; }
	/** Index of the leg the machine is on or about to drive (outbound: 0..N-1; return: N-1..0). */
	int32 GetServiceLegIndex() const { return ServiceLegIndex; }
	const FString& GetServicePadName() const { return ServicePadName; }
	const FString& GetTripHoldReason() const { return TripHoldReason; }
	bool IsTripHeld() const { return bTripHeld; }
	/** Continuous yard storage (part two step 4, project owner, 2026-11-03: the loading zone's forklifts store pallets in their
	 *  dedicated areas continuously, without stopping). After its last pallet is on its hub stand the shuttle carries
	 *  them back to its row (shallowest stand first, to the farthest row place first, so blades never pass a pallet)
	 *  and then in again, cycle after cycle, with every pick, carry and set-down checked as on the inbound pass. */
	void SetContinuous(bool bInContinuous) { bContinuous = bInContinuous; }
	bool IsContinuous() const { return bContinuous; }
	/** On the pass that returns the pallets from the hub stands to the row. */
	bool IsReturnPass() const { return bOutbound; }
	/** Full cycles (in and back) completed. */
	int32 GetCompletedCycles() const { return CompletedCycles; }
	/** Full sets of pallets stored on the hub stands so far: one per inbound pass. */
	int32 GetStoredPasses() const { return StoredPasses; }
	/** A break for a refuel or a service, asked by the site when a truck is committed to the machine: it parks at its
	 *  stand pose (its corner, empty, facing the hub, the pose its service trip legs start from) at the end of its
	 *  current trip and reports Done there until ResumeCycle(). */
	void RequestBreak(const FString& Reason);
	bool IsBreakRequested() const { return bBreakRequested; }
	bool IsOnBreak() const { return bOnBreak; }
	const FString& GetBreakReason() const { return BreakReason; }
	void ResumeCycle();
	/** Front axle centre ahead of the root (the turns pivot about it; a 90 deg turn moves the root by this much). */
	double GetAxleAheadCm() const { return AxleAheadCm; }
	UStaticMeshComponent* GetPalletSupportPort() const { return SupportPort.Get(); }
	UStaticMeshComponent* GetPalletSupportStarboard() const { return SupportStarboard.Get(); }
	UStaticMeshComponent* GetReceivingPort() const { return ReceivingPort.Get(); }
	UStaticMeshComponent* GetReceivingStarboard() const { return ReceivingStarboard.Get(); }
	UStaticMeshComponent* GetReceivingCenter() const { return ReceivingCenter.Get(); }
	void Report() const;

private:
	FTransform RootPoseForU(double InU) const;
	FVector CenterlineAt(double InU, double Z) const;
	double SurfaceZAtU(double InU) const;
	double WheelCenterSupportZ(double InU, double Radius) const;
	/** Actual blocking surface under a world point (ground, platform, ramp, floor), ignoring the
	 *  machine, the stands and the load; -DBL_MAX when nothing bears there. */
	double GroundZUnder(const FVector& WorldPoint, double ProbeUpCm, double ProbeDownCm) const;
	double ForkTopZ() const;
	/** World height of the fork top with the carriage fully lowered at the current root pose. */
	double RestForkTopZ() const;
	/** Fork-top height that keeps the whole blade length clear of the actual surfaces under it
	 *  (heel to tip: bay floor, threshold crest, ramps, apron) and above the machine's own rest
	 *  height (lift stays compensable), while never dropping below the required insertion height. */
	double TravelForkTopZ(double RequiredTopZ) const;
	/** Fork-top height at which both blades clear the highest actual surface under their length. */
	double BladeClearTopZ() const;
	double PalletBottomZ() const;
	FBox GetPalletBounds() const;
	bool PalletOnSupports(bool bReceiver) const;
	/** Rearmost point of the whole active load (pallet and supplies) along the current lane. */
	double StackRearmostU() const;
	/** Slide the push owes before the doorway is provably free for the next load. */
	double RequiredPushCm() const;
	/** Trailer loads already set down inside (indices below the active pallet), nearest the door last. */
	const FFreqPalletStock* DeliveredStock(int32 Index) const;
	/** Rearmost point (along the lane) of the load delivered just before the active one; +inf when none. */
	double DeliveredRearmostU() const;
	/** Every delivered trailer load rests on the rails, upright, with its supplies seated and still. */
	bool DeliveredLoadsSettled() const;
	bool IsLoadStable(double MaxSpeed) const;
	bool WheelsSupportedAt(const FTransform& Pose, FString& Reason) const;
	bool MotionClear(const FTransform& NextRoot, double NextLift, bool bCarry, FString& Reason,
		bool* RollingBearingContact = nullptr) const;
	void IgnoreMachine(FCollisionQueryParams& Params) const;
	bool ServoForkTop(double TargetZ, double DeltaSeconds);
	bool AdvanceRootToward(double TargetU, double DeltaSeconds);
	bool HoldCondition(bool bCondition, double DeltaSeconds, double RequiredSeconds);
	void EnterStage(EStage Next);
	void Block(const FString& Reason);
	/** Measured state of every supply body against the pallet deck (support diagnostics). */
	void LogCargoSupport(const TCHAR* Context) const;
	/** One line per tick through the first moments of a release: the pallet's and the supplies' motion and
	 *  the air between the deck underside and the blade top (the diagnostic for the release transient). */
	void LogReleaseTrace() const;

	/** True when the solid named by the motion guard is another handoff machine or a load it handles. */
	bool IsYieldableBlocker(const FString& Blocker) const;
	/** Yard shuttle: bind the source rails, hub stand and supply pallet of queue entry Index as the active set. */
	void SelectPallet(int32 Index);
	FFreqPalletStock& ActiveStock()
	{
		if (Layout.bYardShuttle && YardStock.IsValidIndex(PalletIndex)) return YardStock[PalletIndex];
		if (PalletIndex > 0 && SideStock.IsValidIndex(PalletIndex - 1)) return SideStock[PalletIndex - 1];
		return Stock;
	}
	const FFreqPalletStock& ActiveStock() const
	{
		if (Layout.bYardShuttle && YardStock.IsValidIndex(PalletIndex)) return YardStock[PalletIndex];
		if (PalletIndex > 0 && SideStock.IsValidIndex(PalletIndex - 1)) return SideStock[PalletIndex - 1];
		return Stock;
	}
	/** Row frame (corner origin, RowDirection): centre of queued pallet Index. */
	double PalletUFor(int32 Index) const { return Layout.RowFirstPalletCm + Index * Layout.PalletPitchCm; }
	/** Lane frame (gate origin, Inward): centre of the hub stand that receives pallet Index (deepest first). */
	double SlotUFor(int32 Index) const { return Layout.FirstSlotCm + (Layout.PalletCount - 1 - Index) * Layout.SlotPitchCm; }
	/** Yard: where pallet Index is picked up and set down on the current pass (the return pass swaps them). */
	double PickUFor(int32 Index) const { return bOutbound ? SlotUFor(Index) : PalletUFor(Index); }
	double DropUFor(int32 Index) const { return bOutbound ? PalletUFor(Index) : SlotUFor(Index); }
	/** At the stand pose between trips (corner, empty, facing the hub): park for a requested break, or go on to Next. */
	void EnterYardTrip(EStage Next);
	/** Yard shuttle: re-express the lane origin/direction and the root position in the row or lane frame. */
	void SwitchToFrame(bool bLane);
	/** Service trip: drive frame with its origin at the root's current XY and the given heading. */
	void SetServiceFrame(const FVector& Heading);
	/** Heading (blade direction) the machine needs for a leg driven outbound or on the return. */
	FVector ServiceLegHeading(int32 Index) const;
	/** Service trip state: legs, position in the sequence, holds. */
	TArray<FServiceLeg> ServiceLegs;
	int32 ServiceLegIndex = 0;
	bool bServiceReturning = false;
	bool bServiceTripDone = false;
	bool bPadReleased = false;
	bool bTripHeld = false;
	FString TripHoldReason;
	FString ServicePadName;
	double ServiceLegTargetU = 0.0;
	/** Lane-frame pose the machine parks on (restored exactly at the end of the trip). */
	FTransform ServiceHomePose = FTransform::Identity;
	double ServiceHomeU = 0.0;
	/** One checked step of the turn about the front axle toward the target heading; true when finished. */
	bool TickPivot(double Dt, const FVector& TargetInward, bool bCarry, bool& bOutFinished, bool bAboutAxle = true);
	/** Which frame the machine currently drives in (yard shuttle). */
	bool bInLaneFrame = false;
	/** Lane-frame origin and direction retained while the machine works in the row frame. */
	FVector LaneGateWorld = FVector::ZeroVector;
	FVector LaneInward = FVector(0.0, 1.0, 0.0);
	/** Front axle centre ahead of the root along the heading (measured from the wheel centres). */
	double AxleAheadCm = 0.0;
	/** Carried pallet pose in the blade frame at the start of a turn (drift check). */
	FTransform PivotLoadInBlades = FTransform::Identity;
	/** Current turn rate (deg/s), ramped from rest at the start of a turn and back to rest at its end. */
	double PivotRateNowDegPerSec = 0.0;
	/** Time this stage has spent holding for another machine; excluded from the stage time limit. */
	double StageYieldSeconds = 0.0;
	/** Named by the motion guard: the last solid that rejected a step. */
	mutable FString LastBlocker;

	TWeakObjectPtr<AActor> OwnerActor;
	TWeakObjectPtr<UStaticMeshComponent> SupportPort, SupportStarboard;
	TWeakObjectPtr<UStaticMeshComponent> ReceivingPort, ReceivingStarboard, ReceivingCenter;
	TWeakObjectPtr<UPhysicalMaterial> GripMaterial;
	FFreqPalletStock Stock;
	/** Yard shuttle queue: supply pallets on the row, their source rails (2 each) and the hub stands (3 rails each). */
	TArray<FFreqPalletStock> YardStock;
	/** Extra trailer loads waiting beside the apron home (the first load stays in Stock, on the lane). */
	TArray<FFreqPalletStock> SideStock;
	TArray<TWeakObjectPtr<UStaticMeshComponent>> SideRails;
	/** Drive-in trailer stands: three rails per load (port, starboard, centre), deepest stand first. */
	TArray<TWeakObjectPtr<UStaticMeshComponent>> TrailerStandRails;
	/** Where each counted trailer load came to rest (world), so a later load provably left it in place. */
	TArray<FVector> RestingLocations;
	/** Weight ledger (2026-11-19): one entry per load of the trailer shift, unset until that load is recorded
	 *  (GetRecordedPalletWeightKg). Written only by RecordActiveLoadWeight; read only by the getters. */
	TArray<TOptional<double>> RecordedPalletWeightsKg;
	int32 LastRecordedPalletIndex = INDEX_NONE;
	/** Simulated mass of one load in kg: its pallet body and every supply body on it, each read from its physics body.
	 *  Unset when a body is gone or is not a simulated body: part of a load is a wrong weight, not a smaller one. */
	static TOptional<double> StockWeightKg(const FFreqPalletStock& Item);
	/** Trailer loader, in the tick the blades come clear of the load they set down: write its weight once. */
	void RecordActiveLoadWeight();
	int32 HubDeliveries = 0;
	int32 RowReturns = 0;
	/** Half the tread width of each tyre (along the axle), from its collision solids. */
	double WheelHalfWidths[4] = {};
	/** Drive-in trailer loader: a sphere-swept tyre contact that lies beside the tyre's real tread. The rolling sphere
	 *  (radius ~50 cm) bulges up to 34 cm past the 16.4 cm half-tread, so inside the trailer it reads the walls (14.6 cm
	 *  beyond the tread) as touching the tyre and at the doorway it meets the door posts. Such a contact is not the tyre's:
	 *  the body, mast and forks keep their own exact checks against those side structures. */
	bool IsBesideTread(int32 Wheel, const FHitResult& Hit, const FVector& Axle) const;
	/** The pallet rests on the given rail pair (traces under its runners at +-Lateral). */
	bool PalletRestsOnRails(const UStaticMeshComponent* Pallet, const UStaticMeshComponent* Port,
		const UStaticMeshComponent* Starboard, double Lateral) const;
	/** Trailer lane position of the active load's deposit (centre): its stand, or the doorway deposit. */
	double TrailerDepositCentreU() const;
	TWeakObjectPtr<UStaticMeshComponent> CenterPort, CenterStarboard;
	bool bSideFrame = false;
	bool bIgnoreLoadClearance = false;
	/** Carry-in of a later trailer load: the tine tips meet the load already inside at its deck face
	 *  and slide it deeper as the new load goes in. Clearance then ignores the delivered loads only. */
	bool bIgnoreDeliveredClearance = false;
	/** Set while the carry-in is close to or pressing the delivered load: slow, steady push speed. */
	bool bCarryPushing = false;
	FVector SideLateral = FVector(1.0, 0.0, 0.0);
	FVector RampTipWorld = FVector::ZeroVector;
	FVector RampInward = FVector(0.0, -1.0, 0.0);
	double PushStartU = 0.0;
	double PushStallSeconds = 0.0;
	/** Set once the mast is at the header and the blades have left the pallet face. */
	bool bPushReleased = false;
	double SidePalletU = 0.0;
	TArray<TWeakObjectPtr<UStaticMeshComponent>> YardSourceRails;
	TArray<TWeakObjectPtr<UStaticMeshComponent>> YardSlotRails;
	int32 PalletIndex = 0;
	int32 DeliveredCount = 0;
	FString YieldReason;
	double YieldSeconds = 0.0;
	bool bStartHeld = false;
	FString StartHoldReason;
	FFreqForkliftMachine Machine;
	FLayout Layout;
	EStage Stage = EStage::Create;
	FString FailureReason;
	FVector WheelCenters[4] = {};
	double WheelRadii[4] = {};
	bool bWheelGeometryReady = false;
	double RootUCm = 0.0;
	double DriveSpeedNowCmPerSec = 0.0;
	double MeasuredDriveSpeedCmPerSec = 0.0;
	double DriveDirection = 0.0;
	double SettleSeconds = 0.0;
	double StageSeconds = 0.0;
	/** How long the carried load has stayed kinematically unsettled; a brief transient is not a failure. */
	double CarryUnstableSeconds = 0.0;
	/** How long a supply body has failed the pallet support check. A fallen or slid drum stays
	 *  unsupported and halts the job; a single-tick solver transient on a resting stack does not. */
	double CargoUnsupportedSeconds = 0.0;
	/** The release transient (supplies unsupported but still over the pallet) is logged once per release. */
	bool bReleaseTransientLogged = false;
	/** How long the carried pallet has failed the fork-bearing check; a bump over a plate edge
	 *  unloads the blades for a tick or two, a dropped or slid pallet stays off them. */
	double CarryBearingLostSeconds = 0.0;
	/** Supply support judged as a sustained fact (see CargoUnsupportedSeconds). */
	bool CargoSupportHeld() const { return CargoUnsupportedSeconds <= CargoLossHoldSeconds; }
	double ReceivingTopCm = 0.0;
	/** Lateral offset of the receiving rails from the lane axis (trailer stand 70; hub stands 58, inboard of the wheels). */
	double ReceivingLateralCm = 70.0;
	/** Continuous yard storage state (SetContinuous): the return pass, cycles, and a requested or current break. */
	bool bContinuous = false;
	bool bOutbound = false;
	int32 CompletedCycles = 0;
	int32 StoredPasses = 0;
	bool bBreakRequested = false;
	bool bOnBreak = false;
	FString BreakReason;
	EStage ResumeStage = EStage::Approach;
	static constexpr double DriveSpeedCmPerSec = 30.0;
	/** Travel-axis acceleration limit keeps carried supplies inside friction. */
	static constexpr double DriveAccelCmPerSec2 = 240.0;
	static constexpr double LiftSpeedCmPerSec = 14.0;
	static constexpr double UAtTargetCm = 0.5;
	static constexpr double ForkTopToleranceCm = 0.3;
	/** While travelling to the pick the blades may lag a moving clearance target by this much
	 *  (the target already carries BladeTravelClearanceCm of air); the tight tolerance applies
	 *  over the final approach where the insertion height must be exact. */
	static constexpr double TravelForkBandCm = 2.0;
	static constexpr double FinalApproachCm = 120.0;
	static constexpr double SettleHoldSeconds = 0.75;
	/** A machine holds this long for another machine or a foreign load in its path before the job is blocked. */
	static constexpr double YieldLimitSeconds = 120.0;
	static constexpr double CargoLossHoldSeconds = 0.3;
	/** After the blades let go the pallet settles its last millimetres onto the rails and Chaos resolves that
	 *  contact over a few frames; the supplies on its deck can bounce for a moment (measured 2026-09-22 and
	 *  2026-09-30: four cases at 91-190 cm/s one tick after release). That window is a settling transient
	 *  for as long as the supplies stay over the pallet; loss of support is real only once it has passed. */
	static constexpr double ReleaseSettleSeconds = 2.0;
	/** A swept start penetration no deeper than this is contact tolerance, not interpenetration. */
	static constexpr double ShallowStartOverlapCm = 0.25;
	/** A move deepens an existing overlap only if the penetration grows by more than this. */
	static constexpr double OverlapGrowthCm = 0.01;
	/** A move this close to a touching contact's plane is a slide along it, checked by the geometry. */
	static constexpr double TangentialContactDeg = 10.0;
	/** Lift kept in hand above the carriage's lowest travel so a rising surface under the root
	 *  (warehouse platform crest) never forces the compensated lift below zero. */
	static constexpr double LiftReserveCm = 2.0;
	/** The wheel query looks this far above/below the analytic route envelope for the actual
	 *  bearing surface. Bounded on purpose: an unbounded sweep from far above reads a door
	 *  header, trailer roof or building roof as the ground. */
	static constexpr double WheelProbeUpCm = 120.0;
	static constexpr double WheelProbeDownCm = 250.0;
	/** Travelling blades keep this much air between their underside and the surface below. */
	static constexpr double BladeTravelClearanceCm = 4.0;
};
