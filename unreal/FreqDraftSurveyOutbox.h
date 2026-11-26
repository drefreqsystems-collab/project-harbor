#pragma once

#include "FreqDraftSurveyClient.h"
#include "FreqDraftSurveyOutboxCore.h"

struct FFreqSimulatedSiteStatus
{
	FString EventId;
	FString SurveyId;
	FString VesselId;
	FString SourceTimestamp;
	FString Status;
};

// One bounded LiDAR scan of the real source cargo. Geometry only: the point
// count and bounds are a sensor result, never a draft-survey tonnage.
struct FFreqCargoScanEvent
{
	FString EventId;
	FString SurveyId;
	FString VesselId;
	FString SourceTimestamp;
	FString OperationId;
	FString CargoId;
	FString ScanSchemaVersion = TEXT("freq-lidar-v1");
	FVector BoundsMinCm = FVector::ZeroVector;
	FVector BoundsMaxCm = FVector::ZeroVector;
	int32 PointCount = 0;
	TArray<FVector> PointsCm;
	double SurfaceTopZCm = 0.0;
};

// One of the six cargo survey phases, registered when its physical event happens.
struct FFreqCargoPhaseEvent
{
	FString EventId;
	FString SurveyId;
	FString VesselId;
	FString SourceTimestamp;
	FString OperationId;
	FString CargoId;
	FString PhaseId;
	FString Detail;
};

struct FFreqDraftOutboxStatus
{
	FString EventId;
	FString State;
	int32 Attempts = 0;
	FString LastError;
};

// STAGED: UE compilation and callbacks remain unverified. No actor, automatic
// startup, timer, editor access, or cargo control. The existing integration owner
// explicitly enqueues observations and calls Pump; this creates no measurements.
// Game-thread-only. Retain with MakeShared and Cancel before module teardown.
class FFreqDraftSurveyOutbox : public TSharedFromThis<FFreqDraftSurveyOutbox>
{
public:
	explicit FFreqDraftSurveyOutbox(TSharedRef<FFreqDraftSurveyClient> InClient, FreqSurveyOutbox::Options Options = {}) : Client(InClient), Queue(Options) {}
	~FFreqDraftSurveyOutbox();
	bool Open(const FString& QueueId, FString& Error);
	bool EnqueueMeasurement(const FFreqSimulatedDraftMeasurement& Input, FString& Error);
	bool EnqueueSiteStatus(const FFreqSimulatedSiteStatus& Input, FString& Error);
	// Structured actual-world observations have their own API and no survey dependency.
	bool EnqueueHarborObservation(const TSharedRef<FJsonObject>& Event, FString& Error);
	/** Actual six-phase survey observation. Run identity is kept in the durable envelope. */
	bool EnqueueVesselSurveyObservation(const TSharedRef<FJsonObject>& Observation, FString& Error);
	// Measured Unreal geometry and physical cargo phases. Both send source "simulated".
	bool EnqueueCargoScan(const FFreqCargoScanEvent& Input, FString& Error);
	bool EnqueueCargoPhase(const FFreqCargoPhaseEvent& Input, FString& Error);
	// At most one bounded asynchronous request; false when idle, busy, or faulted.
	// Completion success means a fully matched, durably recorded event receipt.
	// A missing event advances to POST on a later Pump, never to reported delivery.
	bool Pump(FFreqDraftSurveyClient::FCompletion Completion, FString& Error);
	bool Cancel(FString& Error);
	bool ArchiveDelivered(FString& Error);
	TArray<FFreqDraftOutboxStatus> GetStatus() const;
	bool IsStorageFaulted() const { return Queue.IsFaulted(); }

private:
	bool Enqueue(const TSharedRef<FJsonObject>& Event, const FString& Id, FString& Error);
	static uint64 NowMs();
	TSharedRef<FFreqDraftSurveyClient> Client;
	FreqSurveyOutbox::Outbox Queue;
};
