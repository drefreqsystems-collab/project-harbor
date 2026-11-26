#pragma once

#include "CoreMinimal.h"
#include "Templates/Function.h"
#include "Templates/SharedPointer.h"

class FJsonObject;
class IHttpRequest;

// Plain transport client: no actor, subsystem, tick, sensor, or machinery owner.
struct FFreqDraftSurveyReply
{
	bool bSucceeded = false;
	bool bOutcomeUnknown = false;
	int32 HttpStatus = 0;
	FString Json;
	FString ErrorCode;
	FString ErrorMessage;
	// Durable outbox attempts retain correlation even when no HTTP body arrives.
	FString EventId;
	FString RequestVerb;
};

struct FFreqSimulatedDraftMeasurement
{
	// Keep EventId and every value unchanged when reconciling an uncertain send.
	FString EventId;
	FString SurveyId;
	FString VesselId;
	FString SourceTimestamp;
	bool bInitial = true;
	double CorrectedDisplacementTonnes = 0.0;
	double NonCargoWeightTonnes = 0.0;
	bool bAssumptionsConfirmed = false;
};

struct FFreqSampleSurveyInput
{
	FString SurveyId;
	FString VesselId;
	FString SourceTimestamp;
	FString VesselDataRevision;
	bool bDischarge = true;
	bool bAssumptionsConfirmed = false;
	double InitialCorrectedDisplacementTonnes = 0.0;
	double InitialNonCargoWeightTonnes = 0.0;
	double FinalCorrectedDisplacementTonnes = 0.0;
	double FinalNonCargoWeightTonnes = 0.0;
};

// Construct using MakeShared<FFreqDraftSurveyClient>() and keep it alive while
// a request is running. Calls and callbacks belong to the game thread.
// Destroy/cancel before module unload. Cancellation deliberately emits no callback.
// If a callback references a UObject, the caller must capture a TWeakObjectPtr.
class FFreqDraftSurveyClient : public TSharedFromThis<FFreqDraftSurveyClient>
{
public:
	using FCompletion = TFunction<void(const FFreqDraftSurveyReply&)>;

	// Only a port is configurable: isolated tests still use the real loopback API.
	explicit FFreqDraftSurveyClient(int32 InLoopbackPort = 9630) : LoopbackPort(InLoopbackPort) {}
	~FFreqDraftSurveyClient();
	bool GetHealth(FCompletion Completion);
	/** The same health check, naming the survey run this simulation is recording, so the software can tell a connected
	 *  run with nothing new to record from one whose simulation has stopped answering (project owner, 2026-11-08). */
	bool GetHealthForRun(const FString& RunId, FCompletion Completion);
	bool CreateSampleSurvey(const FFreqSampleSurveyInput& Input, FCompletion Completion);
	bool GetSurvey(const FString& SurveyId, FCompletion Completion);
	bool CalculateSurvey(const FString& SurveyId, int32 InputRevision, FCompletion Completion);
	bool SubmitSimulatedMeasurement(const FFreqSimulatedDraftMeasurement& Input, FCompletion Completion);
	bool GetEvent(const FString& EventId, FCompletion Completion);
	bool GetReport(const FString& SurveyId, int32 InputRevision, FCompletion Completion);
	// Read-only presentation totals for one survey run; RunIdOrLatest may be "latest".
	bool GetSurveyRunTotals(const FString& RunIdOrLatest, FCompletion Completion);
	bool IsRequestInFlight() const { return ActiveRequest.IsValid(); }
	void Cancel();

private:
	// The optional staged outbox reuses this same serialized HTTP client.
	friend class FFreqDraftSurveyOutbox;
	bool Send(const FString& Verb, const FString& Path, const TSharedPtr<FJsonObject>& Body,
		const FString& RequiredResponseField, const FString& ExpectedIdentity, int32 ExpectedRevision,
		FCompletion Completion);
	static bool Reject(const TCHAR* Code, const TCHAR* Message, FCompletion Completion);
	int32 LoopbackPort;
	TSharedPtr<IHttpRequest, ESPMode::ThreadSafe> ActiveRequest;
};
