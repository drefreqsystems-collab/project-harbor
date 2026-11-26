#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "FreqVesselSurveyComponent.h"
#include "FrequencyHarborEmptyBargeActor.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"
#include "Tests/AutomationCommon.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqVesselSurveyEvidenceTest,
	"FREQUENCY.Harbor.Survey.RetainedStationEvidenceAndReceiptGates",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqVesselSurveyEvidenceTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	AActor* Owner = World->SpawnActor<AActor>();
	auto* Survey = NewObject<UFreqVesselSurveyComponent>(Owner);
	Survey->RegisterComponent();
	// An unticked observation fixture: no scanner, cargo controller, water,
	// equilibrium solve, HTTP operation, or physical acceptance is simulated here.
	Survey->RunId = TEXT("retained-station-evidence-fixture");
	Survey->VesselId = TEXT("fixture-receiver");
	Survey->Blocker.Reset();
	Survey->ScanStartedAt = FDateTime(2026, 9, 9, 12, 0, 0);
	Survey->ScanCompletedAt = Survey->ScanStartedAt + FTimespan::FromSeconds(70.0);
	Survey->bDraftScanStarted = true;
	Survey->NextDraftStation = 6;
	Survey->DraftReadings.SetNum(6);
	Survey->LiveDrafts.SetNum(6);
	for (int32 Index = 0; Index < 6; ++Index)
	{
		auto& Reading = Survey->DraftReadings[Index];
		const double X = 2000.0 - 2000.0 * (Index / 2);
		const double Side = Index % 2 == 0 ? -1.0 : 1.0;
		Reading.bValid = true;
		Reading.DraftM = 1.0 + 0.2 * Index;
		Reading.WaterZCm = 100.0;
		Reading.WaveHeightCm = Index % 2 == 0 ? 25.125 : -73.75;
		Reading.WaterSurfaceZCm = Reading.WaterZCm + Reading.WaveHeightCm.GetValue();
		Reading.KeelWorldCm = FVector(X, Side * 500.0, 100.0 - Reading.DraftM * 100.0);
		Reading.Scan.SensorOriginCm = Reading.KeelWorldCm + FVector(0, Side * 600.0, 600);
		Reading.Scan.HitPointCm = Reading.KeelWorldCm + FVector(0, 0, 300);
		Reading.Scan.TimestampUtc = Survey->ScanStartedAt + FTimespan::FromSeconds(10.0 * (Index + 1));
		Reading.Scan.bHasBlockingHit = true;
		Reading.Scan.bValid = true;
		Reading.Reason.Reset();
		auto& Live = Survey->LiveDrafts[Index];
		Live.bValid = true;
		Live.DraftCm = 500.0 + 50.0 * Index;
		Live.KeelReferenceWorldCm = FVector(X, Side * 1000.0, 0);
	}
	const double RetainedList = FMath::RadiansToDegrees(FMath::Atan2(0.2, 10.0));
	for (const int32 Phase : {0, 5})
	{
		Survey->PhaseIndex = Phase;
		Survey->PhaseStatus = TEXT("complete");
		TestTrue(TEXT("Completed scan uses its six original draft samples"), FMath::IsNearlyEqual(Survey->GetMeanDraftM(), 1.5, 1e-9));
		TestTrue(TEXT("Completed scan trim uses original fore and aft pairs"), FMath::IsNearlyEqual(Survey->GetTrimM(), 0.8, 1e-9));
		TestTrue(TEXT("Completed scan list uses original draft difference and keel spacing"), FMath::IsNearlyEqual(Survey->GetListDeg(), RetainedList, 1e-9));
	}
	// Later live water/pose observations cannot rewrite the retained survey.
	for (int32 Index = 0; Index < 6; ++Index) Survey->LiveDrafts[Index].DraftCm = 900.0 + 70.0 * Index;
	TestTrue(TEXT("Changed live drafts leave final scan mean unchanged"), FMath::IsNearlyEqual(Survey->GetMeanDraftM(), 1.5, 1e-9));
	TestTrue(TEXT("Changed live drafts leave final scan trim unchanged"), FMath::IsNearlyEqual(Survey->GetTrimM(), 0.8, 1e-9));
	Survey->PhaseIndex = 3;
	Survey->PhaseStatus = TEXT("running");
	TestTrue(TEXT("Cargo Load mean follows current live measurements"), FMath::IsNearlyEqual(Survey->GetMeanDraftM(), 10.75, 1e-9));
	TestTrue(TEXT("Cargo Load trim follows current live measurements"), FMath::IsNearlyEqual(Survey->GetTrimM(), 2.8, 1e-9));
	TestTrue(TEXT("Cargo Load list follows current live spacing and measurements"),
		FMath::IsNearlyEqual(Survey->GetListDeg(), FMath::RadiansToDegrees(FMath::Atan2(0.7, 20.0)), 1e-9));

	Survey->bModelsReady = true;
	Survey->Cargo.bValid = true;
	Survey->bRunningStored = false;
	TestFalse(TEXT("Cargo motion waits for the running phase receipt"), Survey->AllowsCargoControl());
	Survey->bRunningStored = true;
	TestTrue(TEXT("Valid model, physical mass and running receipt authorize Cargo Load"), Survey->AllowsCargoControl());
	TestTrue(TEXT("Cargo Load authorizes pickup"), Survey->AllowsCargoPickup());
	Survey->Cargo.bValid = false;
	TestFalse(TEXT("Invalid physical cargo revokes control despite stored phase"), Survey->AllowsCargoControl());
	Survey->Cargo.bValid = true;
	Survey->bModelsReady = false;
	TestFalse(TEXT("An unavailable vessel model revokes control"), Survey->AllowsCargoControl());
	Survey->bModelsReady = true;
	Survey->PhaseIndex = 2;
	TestTrue(TEXT("Crane Position permits entry with valid receipt and measurement"), Survey->AllowsCargoControl());
	TestFalse(TEXT("Crane Position cannot start cargo pickup"), Survey->AllowsCargoPickup());
	Survey->PhaseStatus = TEXT("fault");
	TestFalse(TEXT("Fault status revokes cargo motion"), Survey->AllowsCargoControl());
	Survey->PhaseIndex = 5;
	Survey->PhaseStatus = TEXT("complete");
	Survey->bFinalStored = false;
	Survey->PendingEventId.Reset();
	TestFalse(TEXT("Empty pending queue is not a final survey receipt"), Survey->IsComplete());
	Survey->PendingEventId = TEXT("final-observation-awaiting-receipt");
	TestFalse(TEXT("Pending final observation is not completion"), Survey->IsComplete());
	Survey->PendingEventId.Reset();
	TestFalse(TEXT("Removing pending identity cannot manufacture completion"), Survey->IsComplete());
	Survey->bFinalStored = true;
	TestTrue(TEXT("Explicit final durable receipt completes the survey"), Survey->IsComplete());

	Survey->bModelsReady = false;
	Survey->Cargo.bValid = false;
	Survey->bFinalResultValid = false;
	Survey->LiveDrafts.Reset();
	const auto Unconfigured = Survey->MakeObservation();
	TestEqual(TEXT("Observation identifies the simulated measurement source honestly"), Unconfigured->GetStringField(TEXT("source")), FString(TEXT("unreal_simulation")));
	TestEqual(TEXT("Original scan start is retained"), Unconfigured->GetStringField(TEXT("scanStartedAt")), Survey->ScanStartedAt.ToIso8601());
	TestEqual(TEXT("Original scan completion is retained"), Unconfigured->GetStringField(TEXT("scanCompletedAt")), Survey->ScanCompletedAt.ToIso8601());
	TestTrue(TEXT("Configured model definition stays null while unavailable"), Unconfigured->HasTypedField<EJson::Null>(TEXT("modelDefinition")));
	TestTrue(TEXT("Actual hull pose stays null while unavailable"), Unconfigured->HasTypedField<EJson::Null>(TEXT("hullPose")));
	TestTrue(TEXT("Final result stays null before its actual calculation"), Unconfigured->HasTypedField<EJson::Null>(TEXT("surveyResult")));
	const auto UnconfiguredModel = Unconfigured->GetObjectField(TEXT("model"));
	TestFalse(TEXT("Unavailable model is explicitly invalid"), UnconfiguredModel->GetBoolField(TEXT("valid")));
	for (const TCHAR* Field : {TEXT("waterDensityKgM3"), TEXT("lightshipTonnes"), TEXT("otherWeightTonnes")})
		TestTrue(TEXT("Unavailable model numbers stay null"), UnconfiguredModel->HasTypedField<EJson::Null>(Field));
	const auto RetainedValues = Unconfigured->GetObjectField(TEXT("measurements"));
	TestTrue(TEXT("Retained mean remains serializable without a live sample"),
		FMath::IsNearlyEqual(RetainedValues->GetNumberField(TEXT("meanDraftM")), 1.5, 1e-9));
	TestTrue(TEXT("Invalid physical cargo quantity stays null"), RetainedValues->HasTypedField<EJson::Null>(TEXT("receiverCargoTonnes")));
	auto CheckPoint = [this](const FJsonObject& Json, const TCHAR* Field, const FVector& Expected)
	{
		const auto& Values = Json.GetArrayField(Field);
		if (!TestEqual(TEXT("A retained point has three coordinates"), Values.Num(), 3)) return;
		TestTrue(TEXT("Serialized point retains actual fixture coordinates"),
			FVector(Values[0]->AsNumber(), Values[1]->AsNumber(), Values[2]->AsNumber()).Equals(Expected, 0.0001));
	};
	const auto& Stations = Unconfigured->GetArrayField(TEXT("draftStations"));
	if (!TestEqual(TEXT("All six station records are retained"), Stations.Num(), 6)) return false;
	for (int32 Index = 0; Index < 6; ++Index)
	{
		const auto Station = Stations[Index]->AsObject();
		const auto& Original = Survey->DraftReadings[Index];
		TestTrue(TEXT("Station's retained validity is preserved"), Station->GetBoolField(TEXT("valid")));
		TestEqual(TEXT("Sample time is retained rather than replaced by observation time"),
			Station->GetStringField(TEXT("sampledAt")), Original.Scan.TimestampUtc.ToIso8601());
		TestTrue(TEXT("Retained station draft is unchanged"), FMath::IsNearlyEqual(Station->GetNumberField(TEXT("draftM")), Original.DraftM, 1e-9));
		TestEqual(TEXT("Station retains its water reference separately from waves"), Station->GetNumberField(TEXT("waterZCm")), Original.WaterZCm);
		TestEqual(TEXT("Station retains the original instantaneous surface"), Station->GetNumberField(TEXT("waterSurfaceZCm")), Original.WaterSurfaceZCm.GetValue());
		TestEqual(TEXT("Station retains the original signed wave height"), Station->GetNumberField(TEXT("waveHeightCm")), Original.WaveHeightCm.GetValue());
		CheckPoint(*Station, TEXT("sensorOriginCm"), Original.Scan.SensorOriginCm);
		CheckPoint(*Station, TEXT("hullReturnCm"), Original.Scan.HitPointCm);
		CheckPoint(*Station, TEXT("keelWorldCm"), Original.KeelWorldCm);
	}

	// Supply an explicit observation-model fixture. Serialization must use these
	// values and distinguish the physical cargo total from the calculated result.
	// This unticked serialization fixture deliberately supplies its model below.
	// Expect exactly the constructor's missing authored mesh diagnostic.
	AddExpectedErrorPlain(TEXT("FREQ receiving hull: authored hopper mesh is unavailable; the berth has no hull"),
		EAutomationExpectedErrorFlags::Contains, 1);
	Survey->Receiver = World->SpawnActor<AFrequencyHarborEmptyBargeActor>();
	if (!TestNotNull(TEXT("Model observation has an existing hull owner"), Survey->Receiver.Get())) return false;
	Survey->bModelsReady = true;
	Survey->ModelProvenance = TEXT("Explicit survey evidence test inputs; no field calibration claim.");
	Survey->HullGeometry.UsableHoldVolumeM3 = 1200.0;
	Survey->HullGeometry.Method = TEXT("fixture geometry method");
	Survey->ReceiverModel.WaterDensityKgM3 = 1000.0;
	Survey->ReceiverModel.Lightship.MassTonnes = 980.0;
	Survey->ReceiverModel.Lightship.CenterOfMassLocalCm = FVector(0, 0, 200);
	Survey->ReceiverModel.OtherWeight.MassTonnes = 0.0;
	Survey->ReceiverModel.OtherWeight.CenterOfMassLocalCm = FVector::ZeroVector;
	for (int32 Index = 0; Index < 2; ++Index)
	{
		auto& Tank = Index == 0 ? Survey->ReceiverModel.Fore : Survey->ReceiverModel.Aft;
		const FVector Center(Index == 0 ? 2600 : -2600, 0, 200);
		Tank.InteriorBoundsLocalCm = FBox(Center - FVector(100), Center + FVector(100));
		Tank.GeometryCenterLocalCm = Center;
		Tank.CapacityM3 = 8.0;
		Tank.ContentM3 = Index == 0 ? 5.0 : 3.0;
		Tank.MaximumFlowM3PerSec = 0.1;
	}
	Survey->Cargo.bValid = true;
	Survey->Cargo.ReceiverTonnes = 42.25;
	Survey->InitialReceiverTonnes = 0.0;
	Survey->BaselineDisplacementTonnes = 1000.0;
	Survey->BaselineBallastTonnes = 8.0;
	Survey->FinalDisplacementTonnes = 1042.2;
	Survey->FinalCalculatedCargoTonnes = 42.2;
	Survey->bFinalResultValid = true;
	const auto Configured = Survey->MakeObservation();
	TestTrue(TEXT("Configured model is serialized as available"), Configured->GetObjectField(TEXT("model"))->GetBoolField(TEXT("valid")));
	TestEqual(TEXT("Actual configured density is retained"), Configured->GetObjectField(TEXT("model"))->GetNumberField(TEXT("waterDensityKgM3")), 1000.0);
	TestEqual(TEXT("Model provenance is retained without substitution"), Configured->GetObjectField(TEXT("modelDefinition"))->GetStringField(TEXT("description")), Survey->ModelProvenance);
	CheckPoint(*Configured->GetObjectField(TEXT("hullPose")), TEXT("positionCm"), Survey->Receiver->GetHullTransform().GetLocation());
	const auto Result = Configured->GetObjectField(TEXT("surveyResult"));
	TestEqual(TEXT("Result retains the actual calculated cargo quantity"), Result->GetNumberField(TEXT("calculatedCargoChangeTonnes")), 42.2);
	TestEqual(TEXT("Result separately retains physical cargo quantity"), Result->GetNumberField(TEXT("physicalCargoChangeTonnes")), 42.25);
	TestTrue(TEXT("Difference is preserved rather than rounded into agreement"), FMath::IsNearlyEqual(Result->GetNumberField(TEXT("differenceTonnes")), -0.05, 1e-9));
	TestEqual(TEXT("Result retains unchanged ballast as an explicit zero"), Result->GetNumberField(TEXT("ballastChangeTonnes")), 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqVesselSurveyCargoWrapTest,
	"FREQUENCY.Harbor.Survey.CargoLoadDemoAndCompleteProcessWrap",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqVesselSurveyCargoWrapTest::RunTest(const FString& Parameters)
{
	FTestWorldWrapper TestWorld;
	if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
	UWorld* World = TestWorld.GetTestWorld();
	AActor* Owner = World->SpawnActor<AActor>();
	auto* Survey = NewObject<UFreqVesselSurveyComponent>(Owner);
	Survey->RegisterComponent();
	IConsoleVariable* CVar = IConsoleManager::Get().FindConsoleVariable(TEXT("freq.Harbor.Survey.DemoSittingTransfers"));
	if (!TestNotNull(TEXT("Demonstration sitting console variable exists"), CVar)) return false;
	const int32 PreviousSitting = CVar->GetInt();
	CVar->Set(TEXT("12"));
	Survey->PhaseIndex = 3;
	Survey->PhaseStatus = TEXT("running");
	TestFalse(TEXT("Zero deliveries never wrap a sitting"), Survey->ShouldWrapCargoLoad(0));
	TestFalse(TEXT("Eleven transfers stay in Cargo Load during a 12-transfer sitting"), Survey->ShouldWrapCargoLoad(11));
	TestTrue(TEXT("Twelve transfers wrap the demonstration sitting"), Survey->ShouldWrapCargoLoad(12));
	TestTrue(TEXT("Fifteen transfers also wrap that demonstration sitting"), Survey->ShouldWrapCargoLoad(15));
	CVar->Set(TEXT("15"));
	TestFalse(TEXT("A 15-transfer sitting does not wrap at twelve"), Survey->ShouldWrapCargoLoad(12));
	TestTrue(TEXT("A 15-transfer sitting wraps at fifteen"), Survey->ShouldWrapCargoLoad(15));
	CVar->Set(TEXT("0"));
	TestFalse(TEXT("Complete process does not wrap at twelve transfers"), Survey->ShouldWrapCargoLoad(12));
	TestFalse(TEXT("Complete process does not wrap at a large remaining hold"), Survey->ShouldWrapCargoLoad(200));
	Survey->RequestFinishCargoLoad();
	TestTrue(TEXT("Manual stop wraps the complete process after the current transfer"), Survey->ShouldWrapCargoLoad(1));
	Survey->bFinishCargoLoadRequested = false;
	Survey->PhaseIndex = 2;
	Survey->PhaseStatus = TEXT("running");
	Survey->RequestFinishCargoLoad();
	Survey->PhaseIndex = 3;
	TestFalse(TEXT("Finish before Cargo Load does not arm a later wrap"), Survey->ShouldWrapCargoLoad(12));
	CVar->Set(*FString::FromInt(PreviousSitting));
	return true;
}

#endif
