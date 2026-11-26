// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "FreqSC1LoadLogic.h"
#include "FreqCargoMeasurement.h"
#include "FreqDraftSurveyOutbox.h"
#include "FreqHarborScriptedTransferComponent.generated.h"

class AFreqHarborScriptedCraneActor;
class AFrequencyHarborLoadedCargoBargeActor;
class AFrequencyHarborEmptyBargeActor;
class UPrimitiveComponent;
class UPhysicsConstraintComponent;
class UBodySetup;
class FFreqClosedGrabContactCallback;

/**
 * Receiving check measurement (2026-11-08, T03 of SC1-20261108T044736Z-0FA12C41). A grain's only Chaos collider is an analytic
 * sphere of radius 8.25 cm (FREQ_BrownGrainSphereContact), and Chaos stores a sphere's radius as its margin. The check read a
 * grain's lowest point by insetting the grain's faceted inventory hull (face distances 7.7-7.95 cm from the centre) by that
 * whole 8.25 cm margin; the inset passes through the centre and turns inside out, so a resting grain read 0.3-0.57 cm below
 * its sphere. FREQ_Grain_307982 read 1.266 cm deep against the 1.25 cm allowance and stopped the run; its sphere was 0.70 cm
 * deep. The receiving check now measures the collider itself. The allowance, the rule and when it is judged are unchanged;
 * the source floor guard keeps its own measure.
 */
namespace FreqSC1Containment
{
    /** Lowest point (Frame-local Z, cm) of the body's live collider: an analytic sphere's centre minus its radius; any other
     *  collider the inset hull (InsetHullMinimumZ). bOutSphere says which was used. False when it cannot be read. */
    FREQUENCY_API bool ColliderMinimumZ(const UPrimitiveComponent* Body, const FTransform& Frame, double& OutZ, bool* bOutSphere=nullptr);
    /** The cooked inventory hull inset by the live shape's margin, minus that margin (the source floor guard's measure). */
    FREQUENCY_API bool InsetHullMinimumZ(const UPrimitiveComponent* Body, const FTransform& Frame, double& OutZ, double* OutMargin=nullptr);
}

enum class EScriptedTransferState : uint8
{
	Idle, SelectingLoad, ClosingAndCapturing, RejectingLoad, Lifting, Carrying,
	Lowering, Opening, Releasing, Returning, RecoverableFault,
	CompletedTwelve, AwaitingOwnerReview
};

/** One authored plan entry from scripted-transfer-setup.json. */
struct FScriptedTransferEntry
{
	FName TransferId;
	FName TargetId;
	TArray<FName> PlannedCargoIds;   // bite computed on the authored bed; the live bite decides the members
	FVector PickupAnchorCm = FVector::ZeroVector; // x, y: fixed live pickup position
	double ClawYawDeg = 0.0;                      // claw world yaw for the bite
	FVector TargetAnchorCm = FVector::ZeroVector; // x, y: centre of the discharge
};

/** One attempt of one transfer; a commit is recorded at most once per TransferId. */
struct FScriptedTransferRecord
{
	FName TransferId;
	FName TargetId;
	int32 AttemptIndex = 0;
	TArray<FString> CargoIds;
    TArray<FString> ReturnedSourceCargoIds;
    double ReturnedSourceMassKg=0.;
	FString Outcome = TEXT("in_progress");
	FString FaultReason;
	double StartedWorldSeconds = 0.0;
	double CapturedWorldSeconds = -1.0;
	double ReleasedWorldSeconds = -1.0;
	double CommittedWorldSeconds = -1.0;
	FVector PickupAnchorCm = FVector::ZeroVector;
	FVector ReleaseAnchorCm = FVector::ZeroVector;
	int32 PlannedCount = 0;
	double ClawYawDeg = 0.0;
	double BiteHingeZ = 0.0;
	double OpenClearanceCm = 0.0;      // hinge height above the lowest point the open claw could reach untouched
	double NearestLeftBehindCm = 0.0;
		double PredictedRimCover = 0.0, PredictedBulkFill = 0.0;
		double SelectionScore = 0.0; // predicted material at closing height, never acquisition credit  // margin before the closed claw would reach a parcel left in the source
	FreqSC1Load::FFill Fill;           // the load's arrangement in the closed bowl
	bool bQualifiedFull = false;       // actual packed-fullness result, independent of selected counting rule
    bool bQualifiedByMethod = false;   // September: nonempty enclosed original set; physical mode: full reference
	FString QualifyWhy;
	double CapturedMassKg = 0.0;
	double DeliveredMassKg = 0.0;
	int32 RetentionChecks = 0;         // ticks the same retained originals stayed inside the physical bowl
    double RetentionActivationMaxCm = 0.; // physical capture must not move any acquired original
    int32 FloorGuardTicks = 0;         // ticks the source-floor guard held or raised the grab
    double FloorCompressionMaxCm = 0.; // deepest measured compression of an original into the source floor
	FString Delivery = TEXT("pending");
	FString DeliveryWhy;
	double ReleaseSurfaceZ = 0.0;
	double MaxDischargeDropCm = 0.0;
	double MaxDistanceFromTargetCm = 0.0;
	double SettleSeconds = 0.0;        // observation interval until the delivered load was at rest
	TArray<FVector> RestPositionsCm;
};

/** Executes the existing twelve-entry route with contact acquisition and observed-transform scripted retention.
 * The closing jaws gather freely simulated originals. Cooked-hull containment, contact support and the independent
 * full-scoop reference qualify the actual load before current-pose physical retention. Simulation, blocking,
 * original identities and mass stay intact. Retention releases before physical jaw opening and gravity discharge.
 * The grab descends, closes and rises before measurement. The first failed load ends the run.
 */
UCLASS(ClassGroup = (FREQ), meta = (BlueprintSpawnableComponent))
class FREQUENCY_API UFreqHarborScriptedTransferComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UFreqHarborScriptedTransferComponent();
	static constexpr int32 RequiredTransfers = 12;

	bool StartTransferSequence();
	bool BeginNextPendingTransfer();
	bool CaptureSelectedLoad();
	void RecordJawContact(UPrimitiveComponent* Body);
	void RecordAcquisitionGeometry(const FString& Stage);
    bool MeasureClosingObstruction(const UPrimitiveComponent* Body,double& WorldTopZ) const;
    static constexpr double SourceClearanceSpeedCmS=48.;
    /** After the open jaws meet the pile, the grab keeps sinking at this rate to its planned bite (cm/s). */
    static constexpr double BiteSinkSpeedCmS=30.;
    /** An original pressed this far below its starting support stops the grab's descent (cm). Authored value; the
     *  depletion fixture may override it to measure sensitivity, then restores it. Nothing else changes it.
     *  1.25 cm (P1.4, 2026-10-28): the 2.5 cm trip was itself the incursion; run 000EFA4E landed with BulkCargo_570 2.72 cm
     *  below the slab top and re-entered 16 times while closing. Descent stops at half this value (below). */
    inline static double SourceFloorGuardCm=1.25;
    /** A watched original this far below the source floor has left the hold, not pressed into it (cm). Fixture rake-heap35
     *  read BulkCargo_1116 in free fall as 449 m of "compression"; the guard took it for a press, held the open grab at
     *  carry height and the jaws closed in the air. A lost original faults the transfer (P1.2, 2026-10-29). */
    static constexpr double SourceFloorEscapeCm=50.;
    /** Open-grab sink rate while a watched original reads pressed beyond the guard's release level (cm/s). */
    static constexpr double PressedSinkSpeedCmS=8.;
    /** While closing, the guard releases at this fraction of SourceFloorGuardCm and lifts the grab at GuardCloseLiftCmS. The
     *  closing arc's presses come off with about 1 cm of lift; a 3.2 cm lift per entry and a release inside the 0.5-0.9 cm
     *  ambient loading ratcheted the head up 31-42 cm and out of the material (fixtures C2/C4, P1.4 2026-10-28). */
    static constexpr double GuardCloseReleaseFraction=.8;
    static constexpr double GuardCloseLiftCmS=12.;
    /** Working hinge height below the measured material surface for a bite in a deep bed (cm); the floor-scrape height
     *  remains the lower limit. Keeps the open bowl near the surface instead of burying it under the mound. 60 cm: the
     *  closing arc's floor-guard lifts raised the head 42 cm in fixture C2 (148 -> 121 originals in the bowl envelope). */
    static constexpr double SurfaceBurialCm=60.;
    /** Solver iterations given to the watched acquisition neighbourhood (authored 32 position / 16 velocity; 64/32 since P1.4,
     *  2026-10-28: the same bed then bears the open grab 38 cm deeper before the floor guard lands it, fixture c7i64 T01, for
     *  about 10% more wall time per load). Chaos solves an island at its particles' maximum, so these set the whole connected
     *  bed's cost while a pickup runs. Fixture-overridable for measurement only, then restored. */
    inline static int32 AcquisitionPositionIterations=64;
    inline static int32 AcquisitionVelocityIterations=32;
    /** Radius of the source working area that simulates around a pickup (cm). It covers the 650 cm acquisition
     *  neighbourhood and the bed's flow into the crater; grains beyond it rest held in their settled pose. */
    inline static double WorkingAreaRadiusCm=800.;
    static constexpr double AcquisitionRadiusCm=650.;
    /** Swept (CCD) collision for the acquisition neighbourhood (authored on). Fixture-overridable for measurement only. */
    inline static bool AcquisitionCCDEnabled=true;
    /** Deepest current compression of a watched original into the source floor (cm), and its name. */
    double MeasureSourceFloorCompression(FName* OutBody=nullptr) const;
    static constexpr double GravityDrainJawDegrees=30.;
	UFUNCTION() void OnCargoContact(UPrimitiveComponent* HitComp, AActor* OtherActor, UPrimitiveComponent* OtherComp, FVector Impulse, const FHitResult& Hit);
	bool VerifyCapturedLoad() const;
	void PlayFixedPoseSegment(float DeltaSeconds);
	bool ReleaseSelectedLoad();
	bool CommitCompletedTransferOnce();
	bool ResumePendingTransferAfterRecovery();
	void ReportTransferFault(const TCHAR* Reason, const char* File, int32 Line);

	int32 GetCompletedTransfers() const { return Ledger.Count(); }
	EScriptedTransferState GetState() const { return State; }
	const FString& GetRunId() const { return RunId; }
    // Survey link (part two, step 1, 2026-11-03): the six-phase survey's answers for SC1, through the crane.
    bool HasCargoFault() const { return State==EScriptedTransferState::RecoverableFault || bStepRecordFault; }
    /** Crane Position: the open grab holds over the first pickup until the survey's Cargo Load lets it down. */
    bool IsHeldForCargoLoad() const { return bHeldForCargoLoad; }
    /** Cargo Load finished: the sitting's last transfer is committed and the crane is parked. */
    bool IsCargoLoadFinished() const { return bParked && State==EScriptedTransferState::AwaitingOwnerReview && GetCompletedTransfers()>0; }
    /** Every committed transfer is in this run's ledger file and, with a survey run, every transfer step has the survey
     *  service's receipt (step 2). */
    bool AreTransferRecordsStored() const
    {
        return bLedgerStored && GetCompletedTransfers()>0 && (!StepOutbox.IsValid()
            || (!bStepRecordFault && CapturedSteps>0 && CapturedSteps==ConfirmedSteps && PendingSteps.IsEmpty() && !bStepInFlight));
    }
    /** Grain custody by mass: committed deliveries in the receiving hold, the captured load in transit, the rest in the
     *  source. Read-only; one roster pass the first time, then only the delivered and captured grain. */
    FFreqCargoMassMeasurement MeasureCargoCustody(const AFrequencyHarborLoadedCargoBargeActor* InSource,
        const AFrequencyHarborEmptyBargeActor* InReceiver) const;
    /** The survey moved the receiving hull; delivered grain held at rest there follows it in steps of at most
     *  ReceiverFollowStepCm anywhere in the hold, and on the step the hull stops. */
    void FollowReceiverHull(const FTransform& Before, const FTransform& After);
    static constexpr double ReceiverFollowStepCm=.5;
	FString DescribeStatus() const;
	static const TCHAR* StateName(EScriptedTransferState S);

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	friend class FFreqSC1RecordedSupportTest;
    friend class FFreqSC1CurrentTransformRetentionTest;
    friend class FFreqSC1RejectedPickupTest;
    friend class FFreqSC1BelowBowlTest;
	friend class FFreqSC1JawContactFixture; // production acquisition regression in an isolated physical world
    friend class FFreqSC1WholeHoldSelectionTest; // actual source hulls and production pickup selection
    friend class FFreqSC1DepletionSequenceTest; // production acquisition repeated against a physically depleted source
    friend class FFreqSC1PhysicalSequenceTest;
    friend class FFreqSC1NativeFloorFeedbackTest; // the whole twelve-transfer route, driven by the controller's own tick
    friend class FFreqSC1GranularWhatIfTest; // option A measurement: production acquisition on a finer-grained patch
    friend class FFreqSC1ReachBandAuthor; // option D authoring input: the pickup band the production search can reach
	struct FBodySnapshot
	{
		TWeakObjectPtr<UPrimitiveComponent> Body;
        TWeakObjectPtr<UPhysicsConstraintComponent> CarryConstraint;
		FName CargoId;
		bool bSimulate = true;
		bool bGravity = true;
		ECollisionEnabled::Type Collision = ECollisionEnabled::QueryAndPhysics;
		FreqSC1Load::FParcelShape CaptureShape; // same original cooked hull, sampled at capture
        bool bScriptedCarry = false; // preset travel: original held at its unchanged capture pose
        FTransform CarryRelative = FTransform::Identity;
		bool bCaptured = false; // captured original identity
		bool bReleased = false;          // physical escape opening established; simulation remains active
		bool bDampingOverridden = false;
		float LinearDamping = 0.f;
		float AngularDamping = 0.f;
		double CapturedMassKg = 0.0;
		double DischargeStartZ = 0.0;
	};
	struct FSegment
	{
		FName Phase;
		uint8 Kind = 0; // 0 hold, 1 line A->B, 2 curve A->C->B (through C)
		FVector A = FVector::ZeroVector, B = FVector::ZeroVector, C = FVector::ZeroVector;
		double Duration = 1.0;
		double Elapsed = 0.0;
		double JawFrom = 0.0, JawTo = 0.0;
		double JawDelay = 0.0;          // fraction of the segment before the jaws start moving
		double ContactSweep = 0.0;      // reached source stroke, driven by measured physical jaw opening
		double YawFrom = 0.0, YawTo = 0.0;
	};
	struct FBiteMember
	{
		UPrimitiveComponent* Body = nullptr;
		int32 Candidate = INDEX_NONE;
		FBox ClawBox = FBox(ForceInit); // claw-frame bounds: X along the jaw opening, Y along the hinge, Z world
		FVector Placed = FVector::ZeroVector; // seat: claw-frame component origin (X, Y) and hull bottom above the hinge (Z)
		double PlacedYawDeg = 0.0;
		bool bCrossesHinge = false;
	};
	struct FBite
	{
		TArray<FBiteMember> Members;
		FVector2D Centre = FVector2D::ZeroVector;
		double YawDeg = 0.0;
		double HingeZ = 0.0;
		double OpenFloorZ = 0.0;           // lowest hinge height the opened claw may reach untouched
		double NearestLeftBehindCm = 0.0;
		double PredictedRimCover = 0.0, PredictedBulkFill = 0.0;
		double SelectionScore = 0.0; // predicted material at closing height, never acquisition credit
		double SurfaceZ = 0.0;             // median of the highest original top per bowl-footprint cell (world cm)
		double LipSurfaceZ = -1.e12;       // the same along the higher open-lip line, where the open grab first bears
		int32 Candidates = 0;
		FreqSC1Load::FFill Fill;
		bool bSeated = false;
		bool bQualified = false;
		FString QualifyWhy;
	};

	bool LoadPlan(FString& OutFailure);
	bool BindHarbor();
	UPrimitiveComponent* FindCargo(FName Id) const;
	bool IsCargoAvailable(const UPrimitiveComponent* Body) const;
	bool IsInSourceHold(const UPrimitiveComponent* Body) const;
	bool IsInsideReceivingHold(const UPrimitiveComponent* Body) const;
	static bool ParcelShapeOf(const UPrimitiveComponent* Body, FreqSC1Load::FParcelShape& Out);
    static bool IsPhysicallyBelowBowl(const UPrimitiveComponent* Body, const FTransform& Hinge, const FreqSC1Load::FBowl& Bowl);
	bool ObserveClosedLoad(FString& OutWhy);
    /** Load-check speed fix (2026-11-03): one grain's supporting hull planes in component space, per cooked body setup. */
    const TArray<FPlane>& ComponentHullPlanes(const UPrimitiveComponent* Body, const FreqSC1Load::FParcelShape& Shape);
    TMap<const UBodySetup*, TArray<FPlane>> HullPlaneCache;
    bool bHullPlaneFillChecked=false, bUseHullPlaneCache=true;
    /** Lip-seam fix (2026-11-02), targeted 2026-11-03: with the closed grab still in the bed, grain stuck between the
     *  lips - at the seam, failing the lift check's own containment by at most 12 cm, or inside the grab steel there.
     *  Counts every one in OutStuck and names the deepest. Read-only. */
    bool FindSeamPinchedGrain(FName& OutGrain, FString& OutWhy, int32& OutStuck);
    int32 SeamRegrips = 0;
    bool HasClosedSourceContact(FString* OutWhy=nullptr) const;
	bool HasPresentBowlSupport(const TArray<UPrimitiveComponent*>& Members,FString& OutWhy) const;
	bool BitePlacementInHold(const FVector2D& Centre, double YawDeg) const;
	bool ComputeBite(const FScriptedTransferEntry& Entry, FBite& Out, FString& OutWhy) const;
	bool VerifyBiteUnchanged(FString& OutWhy) const;
	bool HasMeasuredBiteContact(double DeltaSeconds);
    double LimitSourceDescent(double DesiredZ,double DeltaSeconds) const;
	bool ComputeFullScoopReference();
	double SourceFloorTopZ() const;
	double ReceiverSurfaceZ(const FVector& Target) const;
	FVector PathPoint(const FSegment& S, double E) const;
	double PathLength(const FSegment& S) const;
	FSegment& Enqueue(FName Phase, uint8 Kind, const FVector& A, const FVector& B, const FVector& C, double Duration,
		double JawFrom, double JawTo);
	FSegment& EnqueueTravel(FName Phase, const FVector& From, const FVector& To, double MinSeconds, double MaxSeconds, double Jaw);
	void SetState(EScriptedTransferState NewState);
	void OnSegmentsComplete();
	bool VerifyRetained(FString& OutWhy) const;
	bool IsLoadResting() const;
	FreqSC1Load::EDelivery ReconcileDischargedLoad(FString& OutWhy, double& OutMaxDrop, double& OutMaxDistance, double& OutMassKg) const;
	void RestoreLoadOverrides();
    void ClearCarryConstraints();
    bool BeginLoadOpening();
    bool bCarryConstraintsActive=false;
    /** Locked scoop (project owner approved 2026-11-03 02:45 CT): once the full-scoop check passes, the scooped grain rides fixed
     *  in the closed grab, out of the solver, until BeginLoadOpening returns it to physics over the receiver. */
    void LockScoopForSwing();
    /** Moves each locked grain with the carry anchor, once per frame after the crane pose is applied. */
    void FollowLockedScoop();
    bool bScoopLocked=false;
    /** Survey gates (part two, step 1): cargo control from Crane Position on, pickups only in Cargo Load. */
    bool IsCargoControlAllowed() const;
    /** The crane's move out over the pile as the sitting opens; touches no cargo and selects no load. */
    void TickOpeningMove(double DeltaSeconds);
    static constexpr double OpeningPileX = -1800.0;
    static constexpr double OpeningPileY = 600.0;
    static constexpr double OpeningMoveSeconds = 8.0;
    double OpeningMoveElapsed = -1.0;
    bool bOpeningMoveDone = false;
    FVector OpeningMoveFrom = FVector::ZeroVector;
    FVector OpeningMoveTo = FVector::ZeroVector;
    bool IsCargoPickupAllowed() const;
    /** Grab speed-up (2026-11-03): every captured grain released, clear of the open jaws and inside the receiving hold. */
    bool HasLoadLeftGrab() const;
    double NextDischargeCheckSeconds=0.;
    int32 DischargeClearCount=0;
    bool bHeldForCargoLoad=false;
    bool bLedgerStored=false;
    /** Custody roster, built once from the source: grain index by name, physical mass and solid volume. */
    bool EnsureCustodyRoster(const AFrequencyHarborLoadedCargoBargeActor* InSource, FString& OutFailure) const;
    mutable TMap<FName,int32> CustodyIndex;
    mutable TArray<TWeakObjectPtr<UPrimitiveComponent>> CustodyBodies;
    mutable TArray<double> CustodyMassKg, CustodyVolumeCm3;
    mutable double CustodyTotalKg=0.;
    mutable TWeakObjectPtr<const AFrequencyHarborLoadedCargoBargeActor> CustodySource;
    bool bReceiverMovePending=false;
    FTransform ReceiverMoveFrom, ReceiverMoveTo;
    /** Transfer steps (part two, step 2, 2026-11-03): each transfer's six survey steps go to the survey service in order,
     *  one at a time, under the native survey run: the drone's source scan, target accepted, loaded lift, receiver release,
     *  cargo settled, empty return. Same service contract as the retired crane. */
    struct FStepRecord
    {
        bool bScan=false;
        FFreqCargoScanEvent Scan;
        FFreqCargoPhaseEvent Phase;
        const FString& EventId() const { return bScan?Scan.EventId:Phase.EventId; }
        const FString& OperationId() const { return bScan?Scan.OperationId:Phase.OperationId; }
        FString PhaseId() const { return bScan?FString(TEXT("source_scan_ready")):Phase.PhaseId; }
    };
    bool OpenStepOutbox();
    /** Before the descent: the drone sweeps the source cargo, then the crane accepts the target. False while it holds. */
    bool HoldForSourceScan(double DeltaSeconds);
    bool BeginSourceScan();
    void FinishSourceScan();
    void RegisterTransferStep(const TCHAR* PhaseId, const FString& Detail);
    void PumpTransferSteps();
    TSharedPtr<FFreqDraftSurveyClient> StepClient;
    TSharedPtr<FFreqDraftSurveyOutbox> StepOutbox;
    TArray<FStepRecord> PendingSteps;
    FString StepOperationId, StepCargoId, InFlightStepEventId;
    bool bStepInFlight=false, bStepScanRegistered=false, bStepTargetAccepted=false, bSourceScanRunning=false, bStepRecordFault=false;
    int32 CapturedSteps=0, ConfirmedSteps=0, StepFailures=0;
    double StepPumpElapsed=0.;
    bool IsOriginalAtRest(const UPrimitiveComponent* Body,FString& OutWhy) const;
    /** Measured motion of an original between rest checks: its actual displacement and rotation, averaged over
     *  RestMotionWindowS (P1.4, 2026-10-28). A squeezed original in the closed bowl (fixture C6 T03, BulkCargo_4644
     *  against BulkCargo_4775 at a 0.55-0.72 cm overlap) reported 3-6 cm/s solver velocity while it moved 0.7 cm in 10 s. */
    struct FRestSample { FVector Pos=FVector::ZeroVector; FQuat Rot=FQuat::Identity; double Time=-1., First=-1.; FVector Vel=FVector::ZeroVector, Spin=FVector::ZeroVector; };
    mutable TMap<TWeakObjectPtr<const UPrimitiveComponent>,FRestSample> RestSamples;
    static constexpr double RestMotionWindowS=.25;
    bool IsClosedLoadSettled(FString& OutWhy) const;
    void WriteSettlingDiagnostic(UPrimitiveComponent* Body, const FString& Why) const;
    mutable double NextSettlingDiagnosticSeconds = 0.;
    mutable int32 SettlingDiagnosticSamples = 0;
	void SetAcquisitionCCD(bool bEnable);
	void ReleaseClosedGrabContacts();
    /** Speed fix (2026-11-02): every 0.5 s, hold the source and delivered grain the crane has finished with once it rests.
     *  The grab's neighbourhood, the current load and, until the load is carried away, the pickup's working area keep simulating. */
    void SettleFinishedGrain();
    FBox CurrentWorkBounds=FBox(ForceInit);
    double NextSettleSweepSeconds=0.;
    /** After the cargo load is finished the sweep runs every 2 s of harbor time until no grain simulates (pacing, 2026-11-10). */
    bool bFinishedGrainSettled=false;
    /** Diagnostic only (-SC1ClosureTrace or freq.SC1.ClosureTrace 1): one compact line per 0.25 s from descent through closure; no state is touched. */
    void WriteClosureTrace(FName Phase, const FVector& CommandedAnchor, double CommandedJawDeg);
    double NextClosureTraceSeconds = 0.;
    /** P1.3 diagnostic: originals inside the closed-bowl envelope at the previous closure-trace sample. */
    TSet<FName> ClosureTraceInBowl;
    /** Diagnostic (P1.3, 2026-10-27), written beside the ledger and read-only: floor-guard entry/hold/release samples
     *  (.guard.jsonl) and the discharge containment trace (.release.jsonl), bounded to transitions, crossings and 0.25 s summaries. */
    void AppendDiagnosticLine(const TCHAR* Suffix, const FString& Line) const;
    void WriteFloorGuardSample(const TCHAR* Event, FName Phase, double DeltaSeconds, double CommandedJawDeg, double TargetAnchorZ);
    /** Worst signed distance (cm) of a cooked-hull point inside the volume IsInsideReceivingHold checks; negative exactly when it fails. */
    double HoldPlaneMargin(const UPrimitiveComponent* Body, double* OutFloorMargin=nullptr, int32* OutVertex=nullptr,
        const TCHAR** OutPlane=nullptr, FVector* OutReceiverLocal=nullptr, FVector* OutComponentPoint=nullptr) const;
    FString DescribeDischargeBody(const UPrimitiveComponent* Body) const;
    void BeginDischargeTrace();
    void WriteDischargeTrace();
    void WriteReleaseSettings(const TCHAR* Stage) const;
    double GuardHoldStartSeconds = -1., NextGuardHoldSampleSeconds = 0., NextDischargeSummarySeconds = 0.;
    TArray<TWeakObjectPtr<const UPrimitiveComponent>> DischargeWatched;
    TSet<FName> DischargeDeep, DischargeBeyond;
    mutable TMap<FName,TArray<FVector>> DiagnosticHullPoints;
	FVector CurrentAnchor() const;
	double CurrentYaw() const;
	void AbandonAttemptAndRetry(const FString& Why);
    bool BeginRejectedLoadReturn(const FString& Why);
	void WriteLedger();
	FScriptedTransferRecord& CurrentRecord();

	TWeakObjectPtr<AFreqHarborScriptedCraneActor> Crane;
	TWeakObjectPtr<AFrequencyHarborLoadedCargoBargeActor> Source;
	TWeakObjectPtr<AFrequencyHarborEmptyBargeActor> Receiver;

	TArray<FScriptedTransferEntry> Plan;
	TMap<FName, int32> Attempts;
	FreqSC1Load::FCommitLedger Ledger{ RequiredTransfers };
	TSet<FName> DeliveredCargo;
	TArray<FScriptedTransferRecord> Records;
	TArray<FBodySnapshot> Active;
	TSet<FString> AcquisitionGeometryStages;
    TArray<FBodySnapshot> RejectedSourceLoad;
    TMap<FName,TArray<FVector2D>> RejectedBiteCentres;
	TArray<FSegment> Queue;
	FBite CurrentBite;
    double SourceDrawStrokeCm=0.; // one geometry-bounded contact-gathering stroke, before qualification
    FName EscapedSourceOriginal;  // a watched original found below the source floor; faults on the next segment tick
	TMap<FName, double> JawContacts;
	struct FContactEdge { FName A, B; double Time; };
	TArray<FContactEdge> CargoContacts;
    TMap<uint64,int32> CargoContactIndices;
	TMap<TWeakObjectPtr<UPrimitiveComponent>,bool> AcquisitionCCD;
    /** Speed fix (2026-11-02): what the per-frame acquisition check still has to look at, built once by SetAcquisitionCCD:
     *  simulating neighbourhood grains still waiting for the acquisition CCD setting (each leaves once set), and the
     *  non-grain neighbourhood bodies. Held grains cannot start simulating while a pickup runs, so none is missed. */
    TArray<TWeakObjectPtr<UPrimitiveComponent>> AcquisitionCCDPending, AcquisitionOtherBodies;
	FFreqClosedGrabContactCallback* ClosedGrabContacts = nullptr;
	TWeakObjectPtr<UWorld> ClosedGrabContactWorld;
    struct FSteelOverlapDefaults { bool bOverride=false; float Speed=0.f; };
    TMap<TWeakObjectPtr<UPrimitiveComponent>,FSteelOverlapDefaults> SteelOverlapDefaults;
	TMap<TWeakObjectPtr<UPrimitiveComponent>,bool> AcquisitionNotify;   // prior hit-event flag of each neighbourhood body
	TMap<TWeakObjectPtr<UPrimitiveComponent>,FVector2f> AcquisitionDamping; // prior linear/angular damping of each neighbourhood body
    /** Watched acquisition neighbourhood: cooked hull points (component space) and the starting support level (world Z). */
    struct FFloorGuardBody { TWeakObjectPtr<UPrimitiveComponent> Body; TArray<FVector> HullPoints; double SupportZ=0.; };
    TArray<FFloorGuardBody> FloorGuardBodies;
    bool bFloorGuardLanded=false;      // an open-descent guard trip occurred on this attempt
    double LowerGuardBestAnchorZ=1.e12, LowerGuardProgressSeconds=-1.;
    bool bFloorGuardHolding=false;     // closure paused and grab rising while an original is pressed into the floor
    double GuardHoldStartAnchorZ=-1.e12; // anchor after the first lift of the current hold
    /** Rise during one hold after which an original still reading compressed is not being pressed by the grab. */
    static constexpr double GuardRebaselineRiseCm=40.;
    /** Below the entry level, a held reading that changes by no more than GuardResponseCm while the grab rises GuardStaticRiseCm
     *  is not a press by the grab (P1.4, 2026-10-28): fixture c7i64 T02 held 3.7 s at a steady 1.20-1.23 cm on BulkCargo_1147
     *  while the grab rose 54 cm and the bowl fell from 156 to 112 originals. */
    static constexpr double GuardStaticRiseCm=6., GuardStaticAboveEntryRiseCm=15., GuardResponseCm=.1;
    /** Closure anchor height before the current series of guard lifts; once a press clears below the release level the
     *  grab settles back toward it at PressedSinkSpeedCmS. */
    double GuardSettleTargetZ=-1.e12;
    double GuardTrendCompressionCm=0., GuardTrendAnchorZ=-1.e12; // held reading and anchor when that reading last changed
    /** Solved jaw angle below which the closing grab stops descending toward the floor curve. */
    static constexpr double ClosedBowlNoDescentDeg=8.;
    /** Height of the guard's last lift, kept as a lower bound until the solved jaws close GuardBoundReleaseDeg further. */
    double GuardBoundZ=-1.e12, GuardBoundJawDeg=0.;
    static constexpr double GuardBoundReleaseDeg=3.;
    /** Authored closing speed of the physical jaws (the crane's drive clamp, 12 deg/s); the closure command never leads it. */
    static constexpr double JawCloseDegPerSecond=12.;
    /** Solved jaw angle above which that closing-rate limit applies; the final closure runs at the drive's speed. */
    static constexpr double JawCloseRateLimitAboveDeg=20.;
    /** Closing lead below JawCloseRateLimitAboveDeg; twice the authored rate, still under the drive's own 30-48 deg/s. */
    static constexpr double FinalCloseDegPerSecond=24.;
    /** Takes the current lowest cooked point of every watched original still above the release level as its support baseline. */
    int32 RebaselineSourceFloorGuard(FString& OutBodies);
    bool bReleaseDrainOpened=false;    // the jaws were opened fully over the receiver because originals still rested on the grab
    double ReleaseDrainLiftCm=0.;      // slow lift of the fully open grab off originals still resting on it, before withdrawal
    static constexpr double MaxReleaseDrainLiftCm=150.;
    /** Captured originals whose load path runs down to the grab (resting on a grab part, or on such an original). */
    int32 CountCapturedOnGrab(FString* OutDetail=nullptr) const;
    /** Records the attempt's deepest compression and each tick the guard holds or raises the grab. */
    void NoteSourceFloorCompression(double CompressionCm, FName Body, FName Phase);

	EScriptedTransferState State = EScriptedTransferState::Idle;
	FString RunId;
	FString LedgerPath;
	int32 CurrentEntry = INDEX_NONE;
	int32 CurrentRecordIndex = INDEX_NONE;
	bool bArmed = false;
	bool bSequenceStarted = false;
	bool bCaptureComplete = false;
	bool bLoadRetained = false;        // same acquired originals retained at observed transforms inside the closed jaws
	bool bDischarged = false;
	bool bJawsCleared = false;
	bool bFinalRest = false;          // the complete deposit remains supported after the empty grab withdraws
	bool bCarryVerified = true;
	bool bAttemptAbandoned = false;
	bool bParked = false;
	double ArmedSeconds = 0.0;
	double StateSeconds = 0.0;
    double ClosedStillSeconds=0.;
    double LatchedSettleSeconds=0.;
    double ClosedSourceClearanceCm=0.;
    double SourceRegripSeconds=-1.;
    bool bSourceRegripUsed=false;
    double ClosureAnchorZ=0.;
    double ClosureContactAnchorZ=0.;
    bool bSettlingJawLatched=false;
    double MaterialStillSeconds=0.;
    FString MaterialSettleWhy;
	double BiteReactionSeconds=0.;
    bool bBiteSinking=false;
	int32 EvidenceFrame=0;
	double NextEvidenceSeconds=0.;
	double SettleSeconds = 0.0;
	double StableSeconds = 0.0;
	FString LastFault;
	int32 RepeatedFaults = 0;
	double ReleaseSurfaceZ = 0.0;

	// full-scoop reference: the actual bowl packed with the actual cargo (setup "load.fullScoop")
	FreqSC1Load::FBowl Bowl;
	FreqSC1Load::FFullScoopReference FullRef;
	int32 RefFirst = 0, RefCount = 64;

	// plan settings (scripted-transfer-setup.json overrides)
	double CarryAnchorZ = 1150.0;
	FVector Crossing = FVector(-3150.0, 374.0, 1150.0);
	FVector ParkAnchor = FVector(-1200.0, 600.0, 1450.0);
	double JawOpen = 66.0;
	/** Jaw opening held through the descent onto the pile (degrees); JawOpen unless a measurement run overrides it
	 *  (-SC1PickupOpenDeg=). The approach, release and return keep JawOpen. */
	double PickupOpenDeg = 66.0;
	double TargetYaw = 0.0;
	double TApproach = 6.0, TLowerPick = 3.0, TClose = 3.0, TLift = 4.0;
	double TOpen = 12.0;
	double TCarryMin = 10.0, TCarryMax = 22.0, CarrySpeed = 500.0, TLower = 4.0;
	double TBowlRelease = 0.4, TDischarge = 6.0, TSettleMin = 1.0, TSettleMax = 15.0, TClearSettle = 0.6, TReturnLift = 2.5;
	double TSettleStart = 6.0;
	double StableSpeed = 5.0;          // cm/s: a delivered parcel at rest
	double StableSpin = 15.0;          // deg/s
	double StableHold = 1.0;           // s every delivered parcel must stay at rest
};
