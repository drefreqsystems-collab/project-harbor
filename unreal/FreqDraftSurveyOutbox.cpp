#include "FreqDraftSurveyOutbox.h"

#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "HAL/PlatformTime.h"
#include "Misc/DateTime.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

namespace FreqDraftSurveyQueue
{
	std::string Utf8(const FString& Value)
	{
		FTCHARToUTF8 Converted(*Value);
		return std::string(Converted.Get(), Converted.Length());
	}
	bool Timestamp(const FString& Value)
	{
		// Match API v1's explicit UTC representation and millisecond precision.
		const int32 Length = Value.Len();
		if (!(Length == 20 || (Length >= 22 && Length <= 24)) || Value[Length - 1] != 'Z') return false;
		for (int32 Index = 0; Index < Length - 1; ++Index)
		{
			TCHAR Separator = 0;
			if (Index == 4 || Index == 7) Separator = '-';
			else if (Index == 10) Separator = 'T';
			else if (Index == 13 || Index == 16) Separator = ':';
			else if (Index == 19) Separator = '.';
			if (Separator ? Value[Index] != Separator : (Value[Index] < '0' || Value[Index] > '9')) return false;
		}
		FDateTime Parsed;
		return FDateTime::ParseIso8601(*Value, Parsed);
	}
	bool BaseEvent(const FString& Id, const FString& Survey, const FString& Vessel,
		const FString& Time, TSharedRef<FJsonObject> Body, FString& Error)
	{
		Error.Reset();
		if (!FreqSurveyOutbox::Outbox::ValidId(Utf8(Id)) || !FreqSurveyOutbox::Outbox::ValidId(Utf8(Survey))
			|| !FreqSurveyOutbox::Outbox::ValidId(Utf8(Vessel)) || !Timestamp(Time))
		{
			Error = TEXT("Stable event, survey and vessel IDs and an ISO UTC source timestamp are required.");
			return false;
		}
		Body->SetStringField(TEXT("eventId"), Id);
		Body->SetStringField(TEXT("jobId"), Survey);
		Body->SetStringField(TEXT("vesselId"), Vessel);
		Body->SetStringField(TEXT("source"), TEXT("simulated"));
		Body->SetStringField(TEXT("sourceTimestamp"), Time);
		return true;
	}
	bool Parse(const FString& Json, TSharedPtr<FJsonObject>& Value)
	{
		return FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Value) && Value.IsValid();
	}
	// A matching ID alone cannot acknowledge a conflicting receipt. Compare all
	// original fields recursively; the server may add only its receipt timestamp.
	FreqSurveyOutbox::Outcome Classify(const FFreqDraftSurveyReply& Reply,
		const TSharedPtr<FJsonObject>& Expected, FreqSurveyOutbox::Verb Operation)
	{
		using namespace FreqSurveyOutbox;
		if (Reply.HttpStatus >= 200 && Reply.HttpStatus < 300)
		{
			TSharedPtr<FJsonObject> Root;
			const TSharedPtr<FJsonObject>* Event = nullptr;
			FString ObservationSource;
			const bool bVesselSurvey = Expected->TryGetStringField(TEXT("source"), ObservationSource)
				&& ObservationSource == TEXT("unreal_simulation") && Expected->HasField(TEXT("runId"));
			if (!Parse(Reply.Json, Root) || !Root->TryGetObjectField(bVesselSurvey ? TEXT("observation") : TEXT("event"), Event)
				|| !Event || !Event->IsValid()) return Outcome::Retryable;
			FString ReceivedAt;
			if (!(*Event)->TryGetStringField(TEXT("receivedAt"), ReceivedAt) || !Timestamp(ReceivedAt)) return Outcome::Retryable;
			if ((*Event)->Values.Num() != Expected->Values.Num() + 1) return Outcome::Conflict;
			for (const auto& Field : Expected->Values)
			{
				const TSharedPtr<FJsonValue> Actual = (*Event)->TryGetField(Field.Key);
				if (!Actual.IsValid() || !Field.Value.IsValid()
					|| !FJsonValue::CompareEqual(*Field.Value, *Actual)) return Outcome::Conflict;
			}
			return Outcome::MatchingReceipt;
		}
		if (Operation == Verb::Reconcile && Reply.HttpStatus == 404
			&& (Reply.ErrorCode == TEXT("EVENT_NOT_FOUND") || Reply.ErrorCode == TEXT("OBSERVATION_NOT_FOUND")
				|| Reply.ErrorCode == TEXT("SURVEY_OBSERVATION_NOT_FOUND")
				|| Reply.ErrorCode == TEXT("SURVEY_RUN_NOT_FOUND"))) return Outcome::Missing;
		if (Reply.HttpStatus == 409) return Outcome::Conflict;
		if (Reply.bOutcomeUnknown || Reply.HttpStatus == 0 || Reply.HttpStatus == 408
			|| Reply.HttpStatus == 429 || Reply.HttpStatus >= 500) return Outcome::Retryable;
		return Outcome::Rejected;
	}
}

uint64 FFreqDraftSurveyOutbox::NowMs()
{
	return static_cast<uint64>(FPlatformTime::Seconds() * 1000.0);
}

FFreqDraftSurveyOutbox::~FFreqDraftSurveyOutbox()
{
	check(IsInGameThread());
	// The core persisted the active attempt before dispatch. Teardown can leave
	// it pending; the next owner reconciles it and retains the consumed attempt.
	if (Queue.IsBusy()) Client->Cancel();
}

bool FFreqDraftSurveyOutbox::Open(const FString& QueueId, FString& Error)
{
	check(IsInGameThread());
	if (!FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(QueueId)))
	{
		Error = TEXT("Use a stable queue ID; path components are not allowed."); return false;
	}
	const FString Directory = FPaths::ConvertRelativePathToFull(
		FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("FrequencyDraftSurveyOutbox"), QueueId));
	std::string Detail;
	const bool Ok = Queue.Open(FreqDraftSurveyQueue::Utf8(Directory), NowMs(), Detail);
	Error = UTF8_TO_TCHAR(Detail.c_str()); return Ok;
}

bool FFreqDraftSurveyOutbox::Enqueue(const TSharedRef<FJsonObject>& Event, const FString& Id, FString& Error)
{
	FString Json;
	if (!FJsonSerializer::Serialize(Event, TJsonWriterFactory<>::Create(&Json)))
	{
		Error = TEXT("Event serialization failed; no event was accepted."); return false;
	}
	std::string Detail;
	const bool Ok = Queue.Enqueue(FreqDraftSurveyQueue::Utf8(Id), FreqDraftSurveyQueue::Utf8(Json), Detail);
	Error = UTF8_TO_TCHAR(Detail.c_str()); return Ok;
}

bool FFreqDraftSurveyOutbox::EnqueueMeasurement(const FFreqSimulatedDraftMeasurement& Input, FString& Error)
{
	check(IsInGameThread());
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	if (!FreqDraftSurveyQueue::BaseEvent(Input.EventId, Input.SurveyId, Input.VesselId, Input.SourceTimestamp, Body, Error)) return false;
	if (!Input.bAssumptionsConfirmed || !FMath::IsFinite(Input.CorrectedDisplacementTonnes)
		|| !FMath::IsFinite(Input.NonCargoWeightTonnes) || Input.NonCargoWeightTonnes < 0.0
		|| Input.CorrectedDisplacementTonnes < Input.NonCargoWeightTonnes || Input.CorrectedDisplacementTonnes > 1e9)
	{
		Error = TEXT("Confirmed corrected displacement and valid accounted weights in tonnes are required."); return false;
	}
	TSharedRef<FJsonObject> Payload = MakeShared<FJsonObject>();
	Payload->SetStringField(TEXT("observation"), Input.bInitial ? TEXT("initial") : TEXT("final"));
	Payload->SetNumberField(TEXT("correctedDisplacement"), Input.CorrectedDisplacementTonnes);
	Payload->SetNumberField(TEXT("nonCargoWeight"), Input.NonCargoWeightTonnes);
	Payload->SetStringField(TEXT("unit"), TEXT("tonne"));
	Payload->SetBoolField(TEXT("assumptionsConfirmed"), true);
	Body->SetStringField(TEXT("kind"), TEXT("measurement"));
	Body->SetObjectField(TEXT("payload"), Payload);
	return Enqueue(Body, Input.EventId, Error);
}

bool FFreqDraftSurveyOutbox::EnqueueSiteStatus(const FFreqSimulatedSiteStatus& Input, FString& Error)
{
	check(IsInGameThread());
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	if (!FreqDraftSurveyQueue::BaseEvent(Input.EventId, Input.SurveyId, Input.VesselId, Input.SourceTimestamp, Body, Error)) return false;
	if (Input.Status.TrimStartAndEnd().IsEmpty() || Input.Status.Len() > 240)
	{
		Error = TEXT("An explicit site status of at most 240 characters is required."); return false;
	}
	TSharedRef<FJsonObject> Payload = MakeShared<FJsonObject>();
	Payload->SetStringField(TEXT("status"), Input.Status);
	Body->SetStringField(TEXT("kind"), TEXT("site_status"));
	Body->SetObjectField(TEXT("payload"), Payload);
	return Enqueue(Body, Input.EventId, Error);
}

bool FFreqDraftSurveyOutbox::EnqueueCargoScan(const FFreqCargoScanEvent& Input, FString& Error)
{
	check(IsInGameThread());
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	if (!FreqDraftSurveyQueue::BaseEvent(Input.EventId, Input.SurveyId, Input.VesselId, Input.SourceTimestamp, Body, Error)) return false;
	if (!FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Input.OperationId))
		|| !FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Input.CargoId)))
	{ Error = TEXT("A scan needs stable operation and cargo identities."); return false; }
	if (Input.PointCount <= 0)
	{ Error = TEXT("A LiDAR scan must carry the points it actually measured."); return false; }
	if (Input.BoundsMaxCm.X < Input.BoundsMinCm.X || Input.BoundsMaxCm.Y < Input.BoundsMinCm.Y
		|| Input.BoundsMaxCm.Z < Input.BoundsMinCm.Z || Input.BoundsMinCm.ContainsNaN() || Input.BoundsMaxCm.ContainsNaN()
		|| !FMath::IsFinite(Input.SurfaceTopZCm))
	{ Error = TEXT("Scan bounds must be a real measured box."); return false; }
	if (Input.ScanSchemaVersion.TrimStartAndEnd().IsEmpty() || Input.ScanSchemaVersion.Len() > 40)
	{ Error = TEXT("A scan schema version is required."); return false; }
	TSharedRef<FJsonObject> Bounds = MakeShared<FJsonObject>();
	Bounds->SetNumberField(TEXT("minX"), Input.BoundsMinCm.X); Bounds->SetNumberField(TEXT("minY"), Input.BoundsMinCm.Y);
	Bounds->SetNumberField(TEXT("minZ"), Input.BoundsMinCm.Z); Bounds->SetNumberField(TEXT("maxX"), Input.BoundsMaxCm.X);
	Bounds->SetNumberField(TEXT("maxY"), Input.BoundsMaxCm.Y); Bounds->SetNumberField(TEXT("maxZ"), Input.BoundsMaxCm.Z);
	TSharedRef<FJsonObject> Payload = MakeShared<FJsonObject>();
	Payload->SetStringField(TEXT("operationId"), Input.OperationId);
	Payload->SetStringField(TEXT("cargoId"), Input.CargoId);
	Payload->SetStringField(TEXT("phaseId"), TEXT("source_scan_ready"));
	Payload->SetStringField(TEXT("scanSchemaVersion"), Input.ScanSchemaVersion);
	Payload->SetObjectField(TEXT("sourceBounds"), Bounds);
	Payload->SetNumberField(TEXT("pointCount"), Input.PointCount);
	if (!Input.PointsCm.IsEmpty())
	{
		if (Input.PointsCm.Num() != Input.PointCount || Input.PointsCm.Num() > 65536)
		{ Error = TEXT("Stored return count must match the actual scan."); return false; }
		TArray<TSharedPtr<FJsonValue>> Points;
		const FBox MeasuredBounds(Input.BoundsMinCm, Input.BoundsMaxCm);
		for (const FVector& Point : Input.PointsCm)
		{
			if (Point.ContainsNaN() || !MeasuredBounds.ExpandBy(0.01).IsInsideOrOn(Point))
			{ Error = TEXT("Scan return is outside the measured bounds."); return false; }
			TArray<TSharedPtr<FJsonValue>> XYZ;
			XYZ.Add(MakeShared<FJsonValueNumber>(Point.X));
			XYZ.Add(MakeShared<FJsonValueNumber>(Point.Y));
			XYZ.Add(MakeShared<FJsonValueNumber>(Point.Z));
			Points.Add(MakeShared<FJsonValueArray>(XYZ));
		}
		Payload->SetArrayField(TEXT("pointsCm"), Points);
	}
	Payload->SetNumberField(TEXT("surfaceTopZCm"), Input.SurfaceTopZCm);
	Body->SetStringField(TEXT("source"), TEXT("simulated"));
	Body->SetStringField(TEXT("kind"), TEXT("lidar_scan"));
	Body->SetObjectField(TEXT("payload"), Payload);
	return Enqueue(Body, Input.EventId, Error);
}

bool FFreqDraftSurveyOutbox::EnqueueCargoPhase(const FFreqCargoPhaseEvent& Input, FString& Error)
{
	check(IsInGameThread());
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	if (!FreqDraftSurveyQueue::BaseEvent(Input.EventId, Input.SurveyId, Input.VesselId, Input.SourceTimestamp, Body, Error)) return false;
	if (!FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Input.OperationId))
		|| !FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Input.CargoId)))
	{ Error = TEXT("A phase needs stable operation and cargo identities."); return false; }
	if (Input.PhaseId.TrimStartAndEnd().IsEmpty() || Input.Detail.TrimStartAndEnd().IsEmpty() || Input.Detail.Len() > 240)
	{ Error = TEXT("A phase needs its phase ID and a short physical detail."); return false; }
	TSharedRef<FJsonObject> Payload = MakeShared<FJsonObject>();
	Payload->SetStringField(TEXT("operationId"), Input.OperationId);
	Payload->SetStringField(TEXT("cargoId"), Input.CargoId);
	Payload->SetStringField(TEXT("phaseId"), Input.PhaseId);
	Payload->SetStringField(TEXT("detail"), Input.Detail);
	Body->SetStringField(TEXT("source"), TEXT("simulated"));
	Body->SetStringField(TEXT("kind"), TEXT("cargo_phase"));
	Body->SetObjectField(TEXT("payload"), Payload);
	return Enqueue(Body, Input.EventId, Error);
}

bool FFreqDraftSurveyOutbox::EnqueueHarborObservation(const TSharedRef<FJsonObject>& Event, FString& Error)
{
	check(IsInGameThread());
	FString Id, Kind, Source, Time;
	if (!Event->TryGetStringField(TEXT("eventId"), Id) || !FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Id))
		|| !Event->TryGetStringField(TEXT("kind"), Kind) || Kind != TEXT("harbor_observation")
		|| !Event->TryGetStringField(TEXT("source"), Source) || Source != TEXT("simulated")
		|| !Event->TryGetStringField(TEXT("sourceTimestamp"), Time) || !FreqDraftSurveyQueue::Timestamp(Time))
	{ Error = TEXT("An actual-world observation needs its original native identity, time and simulated source label."); return false; }
	FString Body;
	if (!FJsonSerializer::Serialize(Event, TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&Body)))
	{ Error = TEXT("Harbor observation serialization failed."); return false; }
	std::string Detail;
	const bool Ok = Queue.Enqueue(FreqDraftSurveyQueue::Utf8(Id), FreqDraftSurveyQueue::Utf8(Body), Detail);
	Error = UTF8_TO_TCHAR(Detail.c_str()); return Ok;
}

bool FFreqDraftSurveyOutbox::EnqueueVesselSurveyObservation(const TSharedRef<FJsonObject>& Observation, FString& Error)
{
	FString Id, Run, Vessel, Source, Time;
	double Sequence = 0.0, Schema = 0.0;
	if (!Observation->TryGetStringField(TEXT("eventId"), Id)
		|| !Observation->TryGetStringField(TEXT("runId"), Run)
		|| !Observation->TryGetStringField(TEXT("vesselId"), Vessel)
		|| !FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Id))
		|| !FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Run))
		|| !FreqSurveyOutbox::Outbox::ValidId(FreqDraftSurveyQueue::Utf8(Vessel))
		|| !Observation->TryGetStringField(TEXT("source"), Source) || Source != TEXT("unreal_simulation")
		|| !Observation->TryGetStringField(TEXT("observedAt"), Time) || !FreqDraftSurveyQueue::Timestamp(Time)
		|| !Observation->TryGetNumberField(TEXT("schemaVersion"), Schema) || Schema != 1.0
		|| !Observation->TryGetNumberField(TEXT("sequence"), Sequence) || !FMath::IsFinite(Sequence)
		|| Sequence < 1.0 || FMath::FloorToDouble(Sequence) != Sequence)
	{
		Error = TEXT("A vessel survey observation needs stable identities, source time, schema and sequence.");
		return false;
	}
	return Enqueue(Observation, Id, Error);
}

bool FFreqDraftSurveyOutbox::Pump(FFreqDraftSurveyClient::FCompletion Completion, FString& Error)
{
	check(IsInGameThread());
	Error.Reset();
	if (Client->IsRequestInFlight()) { Error = TEXT("The shared HTTP client is busy."); return false; }
	FreqSurveyOutbox::Action Action;
	std::string Detail;
	const auto Ready = Queue.Next(NowMs(), Action, Detail);
	Error = UTF8_TO_TCHAR(Detail.c_str());
	if (Ready != FreqSurveyOutbox::Poll::Ready) return false;
	TSharedPtr<FJsonObject> Expected;
	if (!FreqDraftSurveyQueue::Parse(UTF8_TO_TCHAR(Action.Body.c_str()), Expected))
	{
		const bool Recorded = Queue.Complete(FreqSurveyOutbox::Outcome::Rejected,
			"saved body is not valid event JSON", NowMs(), Detail);
		Error = Recorded ? TEXT("Saved event needs review.") : UTF8_TO_TCHAR(Detail.c_str());
		return false;
	}
	const TWeakPtr<FFreqDraftSurveyOutbox> WeakSelf = AsShared();
	auto OnReply = [WeakSelf, Expected, Operation = Action.Operation,
		EventId = FString(UTF8_TO_TCHAR(Action.Id.c_str())), Completion = MoveTemp(Completion)]
		(const FFreqDraftSurveyReply& Reply)
	{
		const auto Self = WeakSelf.Pin();
		if (!Self.IsValid()) return;
		const auto Result = FreqDraftSurveyQueue::Classify(Reply, Expected, Operation);
		FFreqDraftSurveyReply Final = Reply;
		Final.EventId = EventId;
		Final.RequestVerb = Operation == FreqSurveyOutbox::Verb::Reconcile ? TEXT("GET") : TEXT("POST");
		std::string StoreError;
		FString Detail = Reply.ErrorMessage;
		if (Result == FreqSurveyOutbox::Outcome::Conflict) Detail = TEXT("Receipt conflicts with the original event; review required.");
		else if (Result == FreqSurveyOutbox::Outcome::Retryable && Detail.IsEmpty()) Detail = TEXT("No usable receipt; reconcile before retry.");
		if (!Self->Queue.Complete(Result, FreqDraftSurveyQueue::Utf8(Detail), NowMs(), StoreError))
		{
			Final.bSucceeded = false; Final.bOutcomeUnknown = true;
			Final.ErrorCode = TEXT("outbox_storage_failed"); Final.ErrorMessage = UTF8_TO_TCHAR(StoreError.c_str());
		}
		else
		{
			Final.bSucceeded = Result == FreqSurveyOutbox::Outcome::MatchingReceipt;
			if (Result == FreqSurveyOutbox::Outcome::Conflict)
			{
				Final.ErrorCode = TEXT("event_receipt_conflict");
				Final.ErrorMessage = TEXT("Saved receipt differs from the complete original event; retained for review.");
			}
		}
		if (Completion) Completion(Final);
	};
	const FString Id = UTF8_TO_TCHAR(Action.Id.c_str());
	FString ObservationSource, Run;
	if (Expected->TryGetStringField(TEXT("source"), ObservationSource) && ObservationSource == TEXT("unreal_simulation")
		&& Expected->TryGetStringField(TEXT("runId"), Run))
	{
		const FString Path = TEXT("/v1/survey-runs/") + Run + TEXT("/observations");
		if (Action.Operation == FreqSurveyOutbox::Verb::Reconcile)
			return Client->Send(TEXT("GET"), Path + TEXT("/") + Id, nullptr, TEXT("observation"), Id, 0, MoveTemp(OnReply));
		const TSharedRef<FJsonObject> Request = MakeShared<FJsonObject>(*Expected);
		Request->RemoveField(TEXT("runId")); // The route supplies this; retain it in the local receipt comparison.
		return Client->Send(TEXT("POST"), Path, Request, TEXT("observation"), Id, 0, MoveTemp(OnReply));
	}
	FString Kind;
	if (Expected->TryGetStringField(TEXT("kind"), Kind) && Kind == TEXT("harbor_observation"))
	{
		if (Action.Operation == FreqSurveyOutbox::Verb::Reconcile)
			return Client->Send(TEXT("GET"), TEXT("/v1/harbor/observations/") + Id, nullptr, TEXT("event"), Id, 0, MoveTemp(OnReply));
		return Client->Send(TEXT("POST"), TEXT("/v1/harbor/observations"), Expected, TEXT("event"), Id, 0, MoveTemp(OnReply));
	}
	if (Action.Operation == FreqSurveyOutbox::Verb::Reconcile) return Client->GetEvent(Id, MoveTemp(OnReply));
	return Client->Send(TEXT("POST"), TEXT("/v1/events"), Expected, TEXT("event"), Id, 0, MoveTemp(OnReply));
}

bool FFreqDraftSurveyOutbox::Cancel(FString& Error)
{
	check(IsInGameThread());
	if (Queue.IsBusy()) Client->Cancel();
	std::string Detail;
	const bool Ok = Queue.Cancel(NowMs(), Detail);
	Error = UTF8_TO_TCHAR(Detail.c_str()); return Ok;
}

TArray<FFreqDraftOutboxStatus> FFreqDraftSurveyOutbox::GetStatus() const
{
	check(IsInGameThread());
	TArray<FFreqDraftOutboxStatus> Result;
	for (const auto& Pair : Queue.Records())
	{
		const auto& Entry = Pair.second;
		FFreqDraftOutboxStatus Item;
		Item.EventId = UTF8_TO_TCHAR(Entry.Id.c_str()); Item.Attempts = static_cast<int32>(Entry.Attempts);
		Item.LastError = UTF8_TO_TCHAR(Entry.LastError.c_str());
		switch (Entry.Status)
		{
		case FreqSurveyOutbox::State::Pending: Item.State = TEXT("pending"); break;
		case FreqSurveyOutbox::State::Delivered: Item.State = TEXT("delivered"); break;
		case FreqSurveyOutbox::State::NeedsReview: Item.State = TEXT("needs_review"); break;
		case FreqSurveyOutbox::State::RetryExhausted: Item.State = TEXT("retry_exhausted"); break;
		}
		Result.Add(MoveTemp(Item));
	}
	return Result;
}

bool FFreqDraftSurveyOutbox::ArchiveDelivered(FString& Error)
{
	check(IsInGameThread());
	std::string Detail;
	const bool Ok = Queue.ArchiveDelivered(Detail);
	Error = UTF8_TO_TCHAR(Detail.c_str()); return Ok;
}
