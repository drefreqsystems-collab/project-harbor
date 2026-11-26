#include "FreqDraftSurveyClient.h"

#include "Dom/JsonObject.h"
#include "HttpModule.h"
#include "Interfaces/IHttpRequest.h"
#include "Interfaces/IHttpResponse.h"
#include "Misc/DateTime.h"
#include "PlatformHttp.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

namespace FreqDraftSurveyTransport
{
	// This initial service is unauthenticated. Do not expose, tunnel, or replace
	// this with a caller-controlled remote URL. API.md owns the service contract.
	constexpr float TimeoutSeconds = 10.0f;
	constexpr int32 MaxResponseBytes = 1024 * 1024;

	bool ValidMasses(double CorrectedDisplacement, double NonCargoWeight)
	{
		return FMath::IsFinite(CorrectedDisplacement) && FMath::IsFinite(NonCargoWeight)
			&& NonCargoWeight >= 0.0 && CorrectedDisplacement >= NonCargoWeight;
	}
}

FFreqDraftSurveyClient::~FFreqDraftSurveyClient()
{
	Cancel();
}

void FFreqDraftSurveyClient::Cancel()
{
	check(IsInGameThread());
	if (ActiveRequest.IsValid())
	{
		// Detach first: completion must not call into an owner being torn down.
		TSharedPtr<IHttpRequest, ESPMode::ThreadSafe> Request = ActiveRequest;
		ActiveRequest.Reset();
		Request->OnProcessRequestComplete().Unbind();
		Request->CancelRequest();
	}
}

bool FFreqDraftSurveyClient::Reject(const TCHAR* Code, const TCHAR* Message, FCompletion Completion)
{
	FFreqDraftSurveyReply Reply;
	Reply.ErrorCode = Code;
	Reply.ErrorMessage = Message;
	if (Completion)
	{
		Completion(Reply);
	}
	return false;
}

bool FFreqDraftSurveyClient::GetHealth(FCompletion Completion)
{
	return Send(TEXT("GET"), TEXT("/health"), nullptr, TEXT("service"), FString(), 0, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::GetHealthForRun(const FString& RunId, FCompletion Completion)
{
	if (RunId.IsEmpty()) return GetHealth(MoveTemp(Completion));
	return Send(TEXT("GET"), TEXT("/health?runId=") + FPlatformHttp::UrlEncode(RunId), nullptr, TEXT("service"), FString(), 0, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::CreateSampleSurvey(const FFreqSampleSurveyInput& Input, FCompletion Completion)
{
	check(IsInGameThread());
	FDateTime Timestamp;
	if (Input.SurveyId.IsEmpty() || Input.VesselId.IsEmpty() || Input.VesselDataRevision.IsEmpty()
		|| !Input.bAssumptionsConfirmed || !FDateTime::ParseIso8601(*Input.SourceTimestamp, Timestamp)
		|| !FreqDraftSurveyTransport::ValidMasses(Input.InitialCorrectedDisplacementTonnes, Input.InitialNonCargoWeightTonnes)
		|| !FreqDraftSurveyTransport::ValidMasses(Input.FinalCorrectedDisplacementTonnes, Input.FinalNonCargoWeightTonnes))
	{
		return Reject(TEXT("invalid_sample_survey"),
			TEXT("Sample survey requires stable IDs, data revision, ISO8601 time, confirmed assumptions, and valid tonne masses."),
			MoveTemp(Completion));
	}
	TSharedRef<FJsonObject> Initial = MakeShared<FJsonObject>();
	Initial->SetNumberField(TEXT("correctedDisplacement"), Input.InitialCorrectedDisplacementTonnes);
	Initial->SetNumberField(TEXT("nonCargoWeight"), Input.InitialNonCargoWeightTonnes);
	TSharedRef<FJsonObject> Final = MakeShared<FJsonObject>();
	Final->SetNumberField(TEXT("correctedDisplacement"), Input.FinalCorrectedDisplacementTonnes);
	Final->SetNumberField(TEXT("nonCargoWeight"), Input.FinalNonCargoWeightTonnes);
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	Body->SetStringField(TEXT("id"), Input.SurveyId);
	Body->SetStringField(TEXT("vesselId"), Input.VesselId);
	Body->SetStringField(TEXT("direction"), Input.bDischarge ? TEXT("discharge") : TEXT("loading"));
	Body->SetStringField(TEXT("unit"), TEXT("tonne"));
	Body->SetBoolField(TEXT("sample"), true);
	Body->SetStringField(TEXT("source"), TEXT("simulated"));
	Body->SetStringField(TEXT("sourceTimestamp"), Input.SourceTimestamp);
	Body->SetStringField(TEXT("vesselDataRevision"), Input.VesselDataRevision);
	Body->SetBoolField(TEXT("assumptionsConfirmed"), true);
	Body->SetObjectField(TEXT("initial"), Initial);
	Body->SetObjectField(TEXT("final"), Final);
	return Send(TEXT("POST"), TEXT("/v1/surveys"), Body, TEXT("survey"), Input.SurveyId, 1, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::GetSurvey(const FString& SurveyId, FCompletion Completion)
{
	if (SurveyId.IsEmpty())
	{
		return Reject(TEXT("invalid_survey_id"), TEXT("SurveyId is required."), MoveTemp(Completion));
	}
	return Send(TEXT("GET"), TEXT("/v1/surveys/") + FPlatformHttp::UrlEncode(SurveyId),
		nullptr, TEXT("survey"), SurveyId, 0, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::GetSurveyRunTotals(const FString& RunIdOrLatest, FCompletion Completion)
{
	if (RunIdOrLatest.IsEmpty())
	{
		return Reject(TEXT("invalid_run_id"), TEXT("RunId is required; use latest for the latest run."), MoveTemp(Completion));
	}
	return Send(TEXT("GET"), TEXT("/v1/survey-runs/") + FPlatformHttp::UrlEncode(RunIdOrLatest) + TEXT("/totals"),
		nullptr, TEXT("totals"), RunIdOrLatest == TEXT("latest") ? FString() : RunIdOrLatest, 0, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::CalculateSurvey(const FString& SurveyId, int32 InputRevision, FCompletion Completion)
{
	if (SurveyId.IsEmpty() || InputRevision < 1)
	{
		return Reject(TEXT("invalid_calculation"),
			TEXT("SurveyId and an explicit positive input revision are required."), MoveTemp(Completion));
	}
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	Body->SetNumberField(TEXT("inputRevision"), InputRevision);
	const FString Path = TEXT("/v1/surveys/") + FPlatformHttp::UrlEncode(SurveyId) + TEXT("/calculate");
	return Send(TEXT("POST"), Path, Body, TEXT("report"), SurveyId, InputRevision, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::SubmitSimulatedMeasurement(
	const FFreqSimulatedDraftMeasurement& Input, FCompletion Completion)
{
	check(IsInGameThread());
	FDateTime Timestamp;
	if (Input.EventId.IsEmpty() || Input.SurveyId.IsEmpty() || Input.VesselId.IsEmpty()
		|| !FDateTime::ParseIso8601(*Input.SourceTimestamp, Timestamp)
		|| !Input.bAssumptionsConfirmed
		|| !FreqDraftSurveyTransport::ValidMasses(Input.CorrectedDisplacementTonnes, Input.NonCargoWeightTonnes))
	{
		return Reject(TEXT("invalid_measurement"),
			TEXT("IDs, ISO8601 time, confirmed assumptions, and valid nonnegative tonne masses are required."),
			MoveTemp(Completion));
	}

	TSharedRef<FJsonObject> Payload = MakeShared<FJsonObject>();
	Payload->SetStringField(TEXT("observation"), Input.bInitial ? TEXT("initial") : TEXT("final"));
	Payload->SetNumberField(TEXT("correctedDisplacement"), Input.CorrectedDisplacementTonnes);
	Payload->SetNumberField(TEXT("nonCargoWeight"), Input.NonCargoWeightTonnes);
	Payload->SetStringField(TEXT("unit"), TEXT("tonne"));
	Payload->SetBoolField(TEXT("assumptionsConfirmed"), true);

	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	Body->SetStringField(TEXT("eventId"), Input.EventId);
	Body->SetStringField(TEXT("jobId"), Input.SurveyId);
	Body->SetStringField(TEXT("vesselId"), Input.VesselId);
	// Simulated inputs can never be promoted to sensor or field observations here.
	Body->SetStringField(TEXT("source"), TEXT("simulated"));
	Body->SetStringField(TEXT("sourceTimestamp"), Input.SourceTimestamp);
	Body->SetStringField(TEXT("kind"), TEXT("measurement"));
	Body->SetObjectField(TEXT("payload"), Payload);
	return Send(TEXT("POST"), TEXT("/v1/events"), Body, TEXT("event"), Input.EventId, 0, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::GetEvent(const FString& EventId, FCompletion Completion)
{
	if (EventId.IsEmpty())
	{
		return Reject(TEXT("invalid_event_id"), TEXT("EventId is required."), MoveTemp(Completion));
	}
	return Send(TEXT("GET"), TEXT("/v1/events/") + FPlatformHttp::UrlEncode(EventId),
		nullptr, TEXT("event"), EventId, 0, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::GetReport(const FString& SurveyId, int32 InputRevision, FCompletion Completion)
{
	if (SurveyId.IsEmpty() || InputRevision < 1)
	{
		return Reject(TEXT("invalid_report_query"),
			TEXT("SurveyId and an explicit positive input revision are required."), MoveTemp(Completion));
	}
	const FString Path = FString::Printf(TEXT("/v1/surveys/%s/report?revision=%d"),
		*FPlatformHttp::UrlEncode(SurveyId), InputRevision);
	return Send(TEXT("GET"), Path, nullptr, TEXT("report"), SurveyId, InputRevision, MoveTemp(Completion));
}

bool FFreqDraftSurveyClient::Send(const FString& Verb, const FString& Path,
	const TSharedPtr<FJsonObject>& Body, const FString& RequiredResponseField,
	const FString& ExpectedIdentity, int32 ExpectedRevision, FCompletion Completion)
{
	check(IsInGameThread());
	if (LoopbackPort < 1024 || LoopbackPort > 65535)
	{
		return Reject(TEXT("invalid_loopback_port"), TEXT("Use a loopback service port from 1024 through 65535."), MoveTemp(Completion));
	}
	if (ActiveRequest.IsValid())
	{
		return Reject(TEXT("request_in_flight"), TEXT("Wait for or cancel the current request."), MoveTemp(Completion));
	}
	if (!FHttpModule::Get().IsHttpEnabled() || FHttpModule::Get().IsNullHttpEnabled())
	{
		return Reject(TEXT("http_unavailable"), TEXT("Real HTTP must be enabled for an exchange."), MoveTemp(Completion));
	}

	const TSharedRef<IHttpRequest, ESPMode::ThreadSafe> Request = FHttpModule::Get().CreateRequest();
	Request->SetURL(FString::Printf(TEXT("http://127.0.0.1:%d"), LoopbackPort) + Path);
	Request->SetVerb(Verb);
	Request->SetHeader(TEXT("Accept"), TEXT("application/json"));
	Request->SetTimeout(FreqDraftSurveyTransport::TimeoutSeconds);
	Request->SetDelegateThreadPolicy(EHttpRequestDelegateThreadPolicy::CompleteOnGameThread);
	if (Body.IsValid())
	{
		FString Json;
		const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Json);
		if (!FJsonSerializer::Serialize(Body.ToSharedRef(), Writer))
		{
			return Reject(TEXT("serialization_failed"), TEXT("Could not serialize the request."), MoveTemp(Completion));
		}
		Request->SetHeader(TEXT("Content-Type"), TEXT("application/json"));
		Request->SetContentAsString(Json);
	}

	const TWeakPtr<FFreqDraftSurveyClient> WeakSelf = AsShared();
	// Share the callback so ProcessRequest=false and its possible synchronous
	// delegate cannot deliver a duplicate result. No callback captures this raw.
	const TSharedRef<FCompletion> Callback = MakeShared<FCompletion>(MoveTemp(Completion));
	const TSharedRef<bool> Delivered = MakeShared<bool>(false);
	const bool bStateChanging = Verb != TEXT("GET");
	Request->OnProcessRequestComplete().BindLambda(
		[WeakSelf, Callback, Delivered, RequiredResponseField, ExpectedIdentity, ExpectedRevision, bStateChanging]
		(FHttpRequestPtr Completed, FHttpResponsePtr Response, bool bProcessedSuccessfully)
		{
			const TSharedPtr<FFreqDraftSurveyClient> Self = WeakSelf.Pin();
			if (!Self.IsValid() || *Delivered || Self->ActiveRequest != Completed)
			{
				return;
			}
			*Delivered = true;
			Self->ActiveRequest.Reset();
			FFreqDraftSurveyReply Reply;
			Reply.HttpStatus = Response.IsValid() ? Response->GetResponseCode() : 0;
			if (!bProcessedSuccessfully || !Response.IsValid())
			{
				Reply.bOutcomeUnknown = bStateChanging;
				Reply.ErrorCode = TEXT("transport_failure");
				Reply.ErrorMessage = TEXT("No usable response. A POST may have persisted; reconcile the original survey/event ID or report revision before replay.");
			}
			else if (Response->GetContent().Num() > FreqDraftSurveyTransport::MaxResponseBytes)
			{
				Reply.bOutcomeUnknown = bStateChanging;
				Reply.ErrorCode = TEXT("response_too_large");
				Reply.ErrorMessage = TEXT("Response exceeded the one MiB parsing limit.");
			}
			else
			{
				Reply.Json = Response->GetContentAsString();
				TSharedPtr<FJsonObject> Parsed;
				const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Reply.Json);
				const bool bJsonObject = FJsonSerializer::Deserialize(Reader, Parsed) && Parsed.IsValid();
				if (Reply.HttpStatus >= 200 && Reply.HttpStatus < 300 && bJsonObject)
				{
					if (RequiredResponseField == TEXT("service"))
					{
						FString Service, Status;
						double SchemaVersion = 0.0;
						Reply.bSucceeded = Parsed->TryGetStringField(TEXT("service"), Service)
							&& Service == TEXT("frequency-draft-survey")
							&& Parsed->TryGetStringField(TEXT("status"), Status) && Status == TEXT("ok")
							&& Parsed->TryGetNumberField(TEXT("schemaVersion"), SchemaVersion)
							&& (SchemaVersion == 1.0 || SchemaVersion == 2.0 || SchemaVersion == 3.0);
					}
					else if (RequiredResponseField == TEXT("totals"))
					{
						// Read-only totals: the root object carries the run identity as a string field.
						FString RunIdField;
						Reply.bSucceeded = Parsed->TryGetStringField(TEXT("runId"), RunIdField)
							&& (ExpectedIdentity.IsEmpty() || RunIdField == ExpectedIdentity);
					}
					else
					{
						const TSharedPtr<FJsonObject>* Value = nullptr;
						Reply.bSucceeded = Parsed->TryGetObjectField(RequiredResponseField, Value)
							&& Value && Value->IsValid();
						if (Reply.bSucceeded)
						{
							FString Identity;
							const TCHAR* IdentityField = (RequiredResponseField == TEXT("event") || RequiredResponseField == TEXT("observation")) ? TEXT("eventId")
								: RequiredResponseField == TEXT("survey") ? TEXT("id") : TEXT("surveyId");
							Reply.bSucceeded = (*Value)->TryGetStringField(IdentityField, Identity)
								&& Identity == ExpectedIdentity;
							if (Reply.bSucceeded && ExpectedRevision > 0)
							{
								double Revision = 0.0;
								const TCHAR* RevisionField = RequiredResponseField == TEXT("survey")
									? TEXT("revision") : TEXT("inputRevision");
								Reply.bSucceeded = (*Value)->TryGetNumberField(RevisionField, Revision)
									&& Revision == ExpectedRevision;
							}
						}
					}
				}
				if (!Reply.bSucceeded)
				{
					Reply.bOutcomeUnknown = bStateChanging && (Reply.HttpStatus >= 500 || !bJsonObject
						|| (Reply.HttpStatus >= 200 && Reply.HttpStatus < 300));
					Reply.ErrorCode = TEXT("unexpected_response");
					Reply.ErrorMessage = TEXT("HTTP status or JSON contract did not match the expected response.");
					const TSharedPtr<FJsonObject>* Error = nullptr;
					if (bJsonObject && Parsed->TryGetObjectField(TEXT("error"), Error) && Error && Error->IsValid())
					{
						(*Error)->TryGetStringField(TEXT("code"), Reply.ErrorCode);
						(*Error)->TryGetStringField(TEXT("message"), Reply.ErrorMessage);
					}
				}
			}
			if (*Callback)
			{
				(*Callback)(Reply);
			}
		});
	ActiveRequest = Request;
	if (!Request->ProcessRequest())
	{
		if (!*Delivered)
		{
			*Delivered = true;
			Request->OnProcessRequestComplete().Unbind();
			ActiveRequest.Reset();
			return Reject(TEXT("request_not_started"), TEXT("HTTP rejected the request before dispatch."), MoveTemp(*Callback));
		}
		return false;
	}
	return true;
}
