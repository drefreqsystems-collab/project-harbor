// Copyright FREQ Systems. All Rights Reserved.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "FreqVesselSurveyComponent.h"
#include "FrequencyHarborSiteActor.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"
#include "Tests/AutomationCommon.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSupportingSurveyObservationTest,
	"FREQUENCY.Harbor.Vehicles.SupportingSurveyObservation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqSupportingSurveyObservationTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper Fixture;
	if (!Fixture.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = Fixture.GetTestWorld();
	AActor* Owner = World->SpawnActor<AActor>();
	auto* Survey = NewObject<UFreqVesselSurveyComponent>(Owner);
	Survey->RegisterComponent();
	Survey->RunId = TEXT("supporting-survey-fixture");
	Survey->VesselId = TEXT("fixture-receiver");
	Survey->PhaseIndex = 0;
	Survey->PhaseStatus = TEXT("waiting");
	Survey->UpdateSupportingActors();
	TestTrue(TEXT("Missing site produces no invented truck observation"), Survey->MakeSupportingActorStates().IsEmpty());

	// This unticked fixture has no WaterReset truck assembly or live survey.
	// It verifies ownership and missing geometry, not visible motion.
	auto* Site = World->SpawnActor<AFrequencyHarborSiteActor>();
	Survey->UpdateSupportingActors();
	const auto Observation = Survey->MakeObservation();
	TestEqual(TEXT("Supporting snapshot uses the existing survey run"),
		Observation->GetStringField(TEXT("runId")), Survey->RunId);
	TestEqual(TEXT("Supporting snapshot keeps existing vessel identity"),
		Observation->GetStringField(TEXT("vesselId")), Survey->VesselId);
	const auto& Actors = Observation->GetArrayField(TEXT("supportingActors"));
	// One site reports its whole landside fleet: three service trucks, four semis and twelve working
	// forklifts (the tug is a separate owner), each with a stable identity; an unbuilt fixture can
	// claim no job for any of them. No machine is reported as scenery or "under repair".
	if (TestEqual(TEXT("One site contributes its nineteen landside actors"), Actors.Num(), 19))
	{
		const auto State = Actors[0]->AsObject();
		TestEqual(TEXT("Fuel truck identity is stable"), State->GetStringField(TEXT("actorId")), FString(TEXT("service_truck_fuel")));
		TestEqual(TEXT("Fuel truck assignment is recorded as mobile refuelling"), State->GetStringField(TEXT("jobId")), FString(TEXT("mobile_refuelling")));
		TestEqual(TEXT("Unassembled truck cannot claim a working job"), State->GetStringField(TEXT("state")), FString(TEXT("unavailable")));
		TestTrue(TEXT("Unavailable geometry has an explicit reason"), !State->GetStringField(TEXT("reason")).IsEmpty());
		TestTrue(TEXT("No synthetic position is supplied"), State->HasTypedField<EJson::Null>(TEXT("positionCm")));
		const auto Second = Actors[1]->AsObject();
		TestEqual(TEXT("Fuel truck two replaced the retired dispatch job"), Second->GetStringField(TEXT("actorId")), FString(TEXT("service_truck_fuel_two")));
		TestEqual(TEXT("Fuel truck two carries its own refuelling job identity"), Second->GetStringField(TEXT("jobId")), FString(TEXT("mobile_refuelling_two")));
		TSet<FString> Ids;
		for (const auto& Value : Actors)
		{
			const auto Actor = Value->AsObject();
			Ids.Add(Actor->GetStringField(TEXT("actorId")));
			const FString ActorState = Actor->GetStringField(TEXT("state"));
			TestTrue(FString::Printf(TEXT("%s claims no work in an unbuilt fixture (%s)"), *Actor->GetStringField(TEXT("actorId")), *ActorState),
				ActorState == TEXT("unavailable") || ActorState == TEXT("waiting") || ActorState == TEXT("blocked"));
			TestTrue(TEXT("Every unfinished state carries a reason"), !Actor->GetStringField(TEXT("reason")).IsEmpty());
			TestFalse(TEXT("No actor claims the retired survey standby job"), Actor->GetStringField(TEXT("jobId")) == TEXT("survey_support"));
			// Load weights (2026-11-19) belong to the semis alone, and a semi nobody has loaded states no weight:
			// an empty list, with no total and no average written beside it.
			const bool bSemi = Actor->GetStringField(TEXT("role")) == TEXT("terminal_semi");
			const TArray<TSharedPtr<FJsonValue>>* Weights = nullptr;
			TestEqual(FString::Printf(TEXT("%s: only a semi carries the pallet weight list"), *Actor->GetStringField(TEXT("actorId"))),
				Actor->TryGetArrayField(TEXT("palletWeightsKg"), Weights), bSemi);
			if (bSemi && Weights) TestEqual(TEXT("An unloaded semi has no recorded pallet weight"), Weights->Num(), 0);
			TestFalse(TEXT("No total weight is stated before a pallet is weighed"), Actor->HasField(TEXT("totalWeightKg")));
			TestFalse(TEXT("No average weight is stated before a pallet is weighed"), Actor->HasField(TEXT("averagePalletWeightKg")));
		}
		TestEqual(TEXT("Identities are unique"), Ids.Num(), 19);
		TestTrue(TEXT("Fleet identities are present"), Ids.Contains(TEXT("service_truck_fuel")) && Ids.Contains(TEXT("service_truck_maintenance"))
			&& Ids.Contains(TEXT("service_truck_fuel_two")) && Ids.Contains(TEXT("terminal_semi")) && Ids.Contains(TEXT("terminal_semi_two"))
			&& Ids.Contains(TEXT("terminal_semi_three")) && Ids.Contains(TEXT("terminal_semi_four")) && Ids.Contains(TEXT("forklift_2"))
			&& Ids.Contains(TEXT("forklift_7")) && Ids.Contains(TEXT("forklift_8")) && Ids.Contains(TEXT("forklift_9")));
		TestTrue(TEXT("The tote shuttles are reported as working machines, not a stand"), Ids.Contains(TEXT("forklift_10")) && Ids.Contains(TEXT("forklift_11")));
		TestFalse(TEXT("The retired dispatch identity is gone"), Ids.Contains(TEXT("service_truck_dispatch")));
	}
	TestEqual(TEXT("Supporting job cannot advance the survey phase"), Survey->GetPhaseIndex(), 0);
	TestEqual(TEXT("Supporting job cannot complete the survey"), Survey->GetPhaseStatus(), FString(TEXT("waiting")));
	Site->Destroy();
	TestTrue(TEXT("Destroyed site is not reported as current"), Survey->MakeSupportingActorStates().IsEmpty());
	return true;
}
#endif
