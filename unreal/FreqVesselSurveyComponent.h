#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FreqCargoMeasurement.h"
#include "FreqVesselHydrostatics.h"
#include "FreqVesselBallastModel.h"
#include "FreqHarborLidarScanComponent.h"
#include "FreqVesselSurveyComponent.generated.h"

class AFrequencyHarborLoadedCargoBargeActor;
class AFrequencyHarborEmptyBargeActor;
class AFrequencyHarborSiteActor;
class FFreqDraftSurveyClient;
class IFreqSurveyCraneLink;
class FFreqDraftSurveyOutbox;
class FJsonObject;
class FJsonValue;

struct FFreqSurveyDraftStation
{
	FFreqLidarHullStationSnapshot Scan;
	FVector KeelWorldCm = FVector::ZeroVector;
	double WaterZCm = 0.0;
	TOptional<double> WaterSurfaceZCm;
	TOptional<double> WaveHeightCm;
	double DraftM = 0.0;
	bool bValid = false;
	FString Reason = TEXT("Hull station not scanned.");
};

/** Measurements and durable survey observations owned by the existing crane (any crane with the survey link). */
UCLASS()
class FREQUENCY_API UFreqVesselSurveyComponent : public UActorComponent
{
	GENERATED_BODY()
public:
	UFreqVesselSurveyComponent();
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction) override;
	const FFreqCargoMassMeasurement& GetCargoMeasurement() const { return Cargo; }
	const FFreqVesselHydrostaticsGeometry& GetHullGeometry() const { return HullGeometry; }
	FString GetPhaseName() const;
	FString GetPhaseStatus() const { return PhaseStatus; }
	FString GetBlocker() const { return Blocker; }
	FString GetDeliveryError() const { return DeliveryError; }
	int32 GetPhaseIndex() const { return PhaseIndex; }
	int32 GetStoredObservationCount() const { return StoredObservationCount; }
	bool HasInitialCargoMeasurement() const { return bHaveInitialCargo; }
	double GetCargoChangeTonnes() const { return Cargo.ReceiverTonnes - InitialReceiverTonnes; }
	bool AllowsCargoControl() const { return (PhaseIndex == 2 || PhaseIndex == 3) && PhaseStatus == TEXT("running") && bRunningStored && Cargo.bValid && bModelsReady && !HasFault(); }
	bool AllowsCargoPickup() const { return PhaseIndex == 3 && AllowsCargoControl(); }
	bool IsComplete() const { return bFinalStored; }
	bool IsEnabledForRun() const { return !RunId.IsEmpty(); }
	/** The native survey run and its surveyed vessel; the crane's transfer steps are stored under them. */
	const FString& GetRunId() const { return RunId; }
	const FString& GetVesselId() const { return VesselId; }
	bool HasFault() const { return PhaseStatus == TEXT("fault"); }
	/** 0 continues until empty or stopped; a positive count wraps a demonstration sitting. */
	int32 GetDemoSittingTransfers() const;
	bool ShouldWrapCargoLoad(int32 CompletedDeliveries) const;
	FString GetCargoLoadWrapReason(int32 CompletedDeliveries) const;
	void RequestFinishCargoLoad();
	const TArray<FFreqSurveyDraftStation>& GetDraftReadings() const { return DraftReadings; }
	bool HasCompleteDraftScan() const { return DraftReadings.Num()==6 && DraftReadings.ContainsByPredicate([](const FFreqSurveyDraftStation& R){return !R.bValid;})==false; }
	double GetMeanDraftM() const;
	double GetTrimM() const;
	double GetListDeg() const;
	/** The placed hull has found its waterline, so a live draft means something. */
	bool IsHullBaselineSettled() const { return bInitialHullSettlementComplete; }
	bool HasLiveDraftReadings() const { return LiveDrafts.Num()==6 && !LiveDrafts.ContainsByPredicate([](const FFreqVesselDraftReading& R){return !R.bValid;}); }
	double GetHoldFillPercent() const { return HoldFillPercent; }
	bool HasHoldFill() const { return bHoldFillValid; }
	double GetLastObservationAge() const;
	/**
	 * Task 03: the drone's current job, stored with every observation as the
	 * `sensor` block and shown on both displays. Role, state, station progress,
	 * actual sensor position and flight target come from the scanner; nothing
	 * here is inferred from timers.
	 */
	TSharedRef<FJsonObject> MakeSensorState() const;
	FString GetSensorStateText() const;
	/** Live supporting jobs owned by the site, associated with this survey observation. */
	TArray<TSharedPtr<FJsonValue>> MakeSupportingActorStates() const;
	FString GetSupportingActorStateText() const;
	/** The ground the two surveyed barges cover; invalid until both are found. */
	FBox2D GetVesselAreaXY() const;
	TArray<FString> GetSupportingActorStateLines() const;

private:
	friend class FFreqTugSurveyLifecycleTest;
	friend class FFreqVesselSurveyEvidenceTest;
	friend class FFreqVesselSurveyWaterQueryTest;
	friend class FFreqVesselSurveyCargoWrapTest;
	friend class FFreqCraneDemoSittingWrapTest;
	friend class FFreqSupportingSurveyObservationTest;
	friend class FFreqVesselSurveyEquilibriumReuseTest;
	friend class FFreqVesselSurveyEquilibriumWarmStartTest;
	friend class FFreqDroneHoldWordingTest;
	bool ResolveParticipants();
	/** The hosting crane's survey link (part two, step 1, 2026-11-03). */
	IFreqSurveyCraneLink* GetCraneLink() const;
	bool IsSourceMoored() const;
	/** One bounded hull response step: the receiver always, the source unless it is moored. */
	bool ApproachHullEquilibrium(double DeltaSeconds, FString& Failure);
	void UpdateSupportingActors();
	void TickHullSurvey(double DeltaSeconds);
	void TickSurvey(double DeltaSeconds);
	void CheckCargoSafety();
	void RefreshMeasurements();
	bool RefreshLiveDrafts(bool bRequireImmersion=true);
	bool InitializeVesselModels();
	void UpdateEquilibrium();
	/** Returns true only when new physical inputs required an actual solve. */
	static bool RefreshEquilibrium(const FFreqVesselHydrostaticsGeometry& Geometry,
		const FFreqVesselBallastInput& Input, TOptional<FFreqVesselBallastInput>& SolvedInput,
		FFreqVesselEquilibriumResult& Equilibrium);
	void CorrectTrim(double DeltaSeconds);
	void CompletePhase();
	void AdvancePhase();
	void Fault(const FString& Reason);
	bool QueryWater(const FVector& Location, double& WaterZCm, double* SurfaceZCm = nullptr, double* WaveHeightCm = nullptr) const;
	TSharedRef<FJsonObject> MakeObservation() const;
	void CaptureObservation();
	void PumpObservations();
	TWeakObjectPtr<AFrequencyHarborLoadedCargoBargeActor> Source;
	TWeakObjectPtr<AFrequencyHarborEmptyBargeActor> Receiver;
	TWeakObjectPtr<AFrequencyHarborSiteActor> SupportingSite;
	FFreqCargoMassMeasurement Cargo;
	FFreqVesselHydrostaticsGeometry HullGeometry;
	FFreqVesselHydrostaticsGeometry SourceGeometry;
	FFreqVesselBallastInput ReceiverModel;
	FFreqVesselBallastInput SourceModel;
	FFreqVesselEquilibriumResult ReceiverEquilibrium;
	FFreqVesselEquilibriumResult SourceEquilibrium;
	// Each vessel retains its own exact physical inputs. Geometry is immutable
	// after InitializeVesselModels; the live hull pose remains a separate reading.
	TOptional<FFreqVesselBallastInput> ReceiverEquilibriumInput;
	TOptional<FFreqVesselBallastInput> SourceEquilibriumInput;
	TArray<FFreqVesselDraftReading> LiveDrafts;
	bool bModelsReady=false;
	bool bInitialHullSettlementComplete=false;
	bool bFinalStored=false;
	FString ModelProvenance;
	mutable FString WaterQueryFailure;
	bool bEquilibriumDirty=true;
	bool bHullSettled=false;
	bool bSourceSettled=false;
	bool bRunningStored=false;
	bool bReturningDrone=false;
	bool bHoldFillValid=false;
	double HoldFillPercent=0.0;
	double ForeVolumeSinceObservation=0.0;
	double AftVolumeSinceObservation=0.0;
	double FlowObservationSeconds=0.0;
	double ForeFlow=0.0;
	double AftFlow=0.0;
	double StableHullSeconds=0.0;
	double TrimControlElapsed=0.0;
	double BaselineDisplacementTonnes=0.0;
	double BaselineBallastTonnes=0.0;
	double FinalDisplacementTonnes=0.0;
	double FinalCalculatedCargoTonnes=0.0;
	bool bFinalResultValid=false;
	double LastObservationWorldSeconds=-1.0;
	FDateTime PendingObservedAt;
	FDateTime LastStoredObservedAt;
	FString PendingPhaseStatus;
	int32 PendingPhaseIndex=-1;
	TSharedPtr<FFreqDraftSurveyClient> Client;
	TSharedPtr<FFreqDraftSurveyOutbox> Outbox;
	/** Activity-only registration (2026-11-03): the last observation handed to the service, and how many unchanged ones were not sent. */
	TSharedPtr<FJsonObject> LastRegisteredObservation;
	int64 SkippedIdleObservations = 0;
	FString RunId;
	FString VesselId;
	FString PendingEventId;
	FString PhaseStatus = TEXT("waiting");
	FString Blocker = TEXT("Initial hull survey and ballast configuration are not yet available.");
	FString DeliveryError;
	bool bFinishCargoLoadRequested = false;
	int32 PhaseIndex = 0;
	int32 Sequence = 1;
	int32 StoredObservationCount = 0;
	double MeasureElapsed = 1.0;
	double PumpElapsed = 0.0;
	double InitialReceiverTonnes = 0.0;
	double InitialTotalTonnes = 0.0;
	bool bHaveInitialCargo = false;
	bool bGeometryLoaded = false;
	bool bDraftScanStarted = false;
	bool bStationDispatched = false;
	int32 NextDraftStation = 0;
	FDateTime ScanStartedAt;
	FDateTime ScanCompletedAt;
	FTransform SurveyHullPose;
	TArray<FFreqSurveyDraftStation> DraftReadings;
};
