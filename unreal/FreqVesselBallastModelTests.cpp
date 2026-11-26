// Copyright FREQ Systems. All Rights Reserved.
#include "FreqVesselBallastModel.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
	/** Independent analytical fixture only, never a source for a production hull dimension. */
	FFreqVesselHydrostaticsGeometry AnalyticalBox()
	{
		// 20 m long (+X fore), 10 m wide (+Y starboard), keel Z=0, deck Z=4 m.
		FFreqVesselHydrostaticsGeometry Geometry;
		Geometry.Source = TEXT("Isolated analytical test box: 20 x 10 x 4 metres");
		Geometry.Method = TEXT("Six exact outward planes; expected volume from L*B*T, independent of clipping");
		Geometry.DeckLocalZCm = 400.0;
		FFreqHydroConvexCell Cell;
		Geometry.bAnalyticalEnvelopeValid = FreqVesselHydrostatics::BuildConvexCell(
			{FPlane(1, 0, 0, 1000), FPlane(-1, 0, 0, 1000),
			 FPlane(0, 1, 0, 500), FPlane(0, -1, 0, 500),
			 FPlane(0, 0, 1, 400), FPlane(0, 0, -1, 0)}, Cell);
		if (Geometry.bAnalyticalEnvelopeValid) Geometry.DisplacementCells.Add(Cell);
		return Geometry;
	}

	FFreqVesselWeightInput Weight(double Tonnes, const FVector& CG)
	{
		FFreqVesselWeightInput Result; Result.MassTonnes = Tonnes; Result.CenterOfMassLocalCm = CG;
		Result.Source = TEXT("Explicit isolated analytical fixture weight and CG"); return Result;
	}

	FFreqVesselBallastTank Tank(const FBox& Interior, double Content)
	{
		FFreqVesselBallastTank Result; Result.InteriorBoundsLocalCm = Interior;
		Result.GeometryCenterLocalCm = Interior.GetCenter(); Result.CapacityM3 = 4.0;
		Result.ContentM3 = Content; Result.MaximumFlowM3PerSec = 0.25;
		Result.Source = TEXT("Explicit isolated 2 x 2 x 1 metre rectangular tank fixture"); return Result;
	}

	FFreqVesselBallastInput BoxInput()
	{
		FFreqVesselBallastInput Input;
		Input.Lightship = Weight(200.0, FVector(0, 0, 50));
		Input.OtherWeight = Weight(0.0, FVector(0, 0, 0));
		Input.Cargo = Weight(0.0, FVector(0, 0, 0));
		Input.Fore = Tank(FBox(FVector(600, -100, 0), FVector(800, 100, 100)), 0.0);
		Input.Aft = Tank(FBox(FVector(-800, -100, 0), FVector(-600, 100, 100)), 0.0);
		Input.WaterDensityKgM3 = 1000.0; Input.WaterSurfaceZCm = 0.0;
		// A dry initial guess, translated and yawed, must not become an invented draft.
		Input.InitialMeshToWorld = FTransform(FQuat(FVector::UpVector, FMath::DegreesToRadians(35.0)), FVector(1200, 2300, 123), FVector::OneVector);
		return Input;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqBallastAnalyticalBoxTest,
	"FREQUENCY.Harbor.Survey.Ballast.AnalyticalBoxEquilibrium", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqBallastAnalyticalBoxTest::RunTest(const FString&)
{
	const FFreqVesselHydrostaticsGeometry Geometry = AnalyticalBox();
	if (!TestTrue(TEXT("Independent box fixture is geometrically valid"), Geometry.bAnalyticalEnvelopeValid)) return false;
	const FFreqVesselBallastInput Input = BoxInput();
	const FFreqVesselEquilibriumResult Result = FreqVesselBallastModel::Solve(Geometry, Input);
	if (!TestTrue(*FString::Printf(TEXT("Centered box equilibrium converges: %s"), *Result.Failure), Result.bValid)) return false;
	// Archimedes: 200 tonnes / (1 tonne/m3 * 20 m * 10 m) = 1 metre draft.
	TestTrue(TEXT("Independent one-metre draft is recovered without a target-draft input"), FMath::IsNearlyEqual(Result.MeshToWorld.GetTranslation().Z, -100.0, 0.001));
	TestTrue(TEXT("Independent displacement is 200 cubic metres"), FMath::IsNearlyEqual(Result.Hydrostatics.DisplacedVolumeM3, 200.0, 0.001));
	TestTrue(TEXT("Symmetry gives zero roll"), FMath::Abs(Result.RollDegrees) < 1.e-6);
	TestTrue(TEXT("Symmetry gives zero pitch"), FMath::Abs(Result.PitchDegrees) < 1.e-6);
	TestTrue(TEXT("Buoyancy equals the supplied total mass"), FMath::Abs(Result.BuoyantMassResidualTonnes) <= 0.001);
	TestTrue(TEXT("CB and CG have matching horizontal coordinates"), Result.HorizontalCenterResidualCm.Size2D() <= 0.1);
	TestTrue(TEXT("Vertical sides give waterplane area 200 m2"), FMath::IsNearlyEqual(Result.Hydrostatics.WaterplaneAreaM2, 200.0, 1.e-5));
	TestEqual(TEXT("Fixed X remains unchanged"), Result.MeshToWorld.GetTranslation().X, 1200.0);
	TestEqual(TEXT("Fixed Y remains unchanged"), Result.MeshToWorld.GetTranslation().Y, 2300.0);
	TestTrue(TEXT("Yaw remains unchanged"), Result.MeshToWorld.GetRotation().Equals(Input.InitialMeshToWorld.GetValue().GetRotation(), 1.e-8));
	TestEqual(TEXT("Input pose was not mutated"), Input.InitialMeshToWorld.GetValue().GetTranslation().Z, 123.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqBallastPumpConservationTest,
	"FREQUENCY.Harbor.Survey.Ballast.ConservationAndTankLimits", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqBallastPumpConservationTest::RunTest(const FString&)
{
	FFreqVesselBallastInput Input = BoxInput(); Input.Fore.ContentM3 = 4.0;
	const FFreqBallastPumpResult Pumped = FreqVesselBallastModel::TransferBetweenTanks(Input.Fore, Input.Aft, 1.0, 2.0);
	if (!TestTrue(TEXT("Explicit internal pump request is valid"), Pumped.bValid)) return false;
	TestEqual(TEXT("2 seconds at 0.25 m3/s moves 0.5 m3"), Pumped.TransferredM3, 0.5);
	TestEqual(TEXT("Total fore/aft volume is conserved"), Pumped.Fore.ContentM3.GetValue() + Pumped.Aft.ContentM3.GetValue(), 4.0);
	TestEqual(TEXT("Fore records its actual signed outflow"), Pumped.ForeFlowM3PerSec, -0.25);
	TestEqual(TEXT("Aft records its actual signed inflow"), Pumped.AftFlowM3PerSec, 0.25);
	TestEqual(TEXT("Actual requested interval is retained"), Pumped.ElapsedSeconds, 2.0);
	TestTrue(TEXT("Pump maximum caps requested flow"), Pumped.bLimitedByFlow);
	TestEqual(TEXT("Input tank was not mutated"), Input.Fore.ContentM3.GetValue(), 4.0);
	FFreqVesselBallastTank Fore = Input.Fore, Aft = Input.Aft; Fore.ContentM3 = 0.1; Aft.ContentM3 = 3.9;
	const FFreqBallastPumpResult Limited = FreqVesselBallastModel::TransferBetweenTanks(Fore, Aft, 0.25, 2.0);
	TestTrue(TEXT("Small remaining capacity produces a measured limited transfer"), Limited.bValid && Limited.bLimitedByCapacityOrContent);
	TestTrue(TEXT("Destination capacity is not exceeded"), Limited.Aft.ContentM3.GetValue() <= 4.0);
	TestTrue(TEXT("Source never becomes negative"), Limited.Fore.ContentM3.GetValue() >= 0.0);
	TestTrue(TEXT("Capacity-limited average flow uses actual volume and elapsed time"), FMath::IsNearlyEqual(Limited.AftFlowM3PerSec, 0.05, 1.e-12));
	TestTrue(TEXT("Limited transfer conserves total volume"), FMath::IsNearlyEqual(Limited.Fore.ContentM3.GetValue() + Limited.Aft.ContentM3.GetValue(), 4.0, 1.e-12));
	const FFreqBallastPumpResult Reverse = FreqVesselBallastModel::TransferBetweenTanks(Pumped.Fore, Pumped.Aft, -0.25, 2.0);
	TestTrue(TEXT("Negative request reverses transfer"), Reverse.bValid && Reverse.TransferredM3 == -0.5);
	TestEqual(TEXT("Reverse transfer returns original fore contents"), Reverse.Fore.ContentM3.GetValue(), 4.0);
	const FFreqBallastPumpResult Empty = FreqVesselBallastModel::TransferBetweenTanks(BoxInput().Fore, BoxInput().Aft, 0.25, 2.0);
	TestTrue(TEXT("Empty tanks cannot manufacture ballast"), Empty.bValid && Empty.TransferredM3 == 0.0);
	const FFreqBallastExternalExchangeResult Fill = FreqVesselBallastModel::ExchangeWithEnvironment(BoxInput().Fore, 0.25, 8.0);
	TestTrue(TEXT("Only a separate explicit fill action changes total water"), Fill.bValid && Fill.ExchangedM3 == 2.0);
	const FFreqBallastExternalExchangeResult Drain = FreqVesselBallastModel::ExchangeWithEnvironment(Fill.Tank, -0.25, 20.0);
	TestTrue(TEXT("Explicit drain stops at empty without negative contents"), Drain.bValid && Drain.ExchangedM3 == -2.0 && Drain.Tank.ContentM3.GetValue() == 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqBallastTrimDirectionTest,
	"FREQUENCY.Harbor.Survey.Ballast.LoadAndTrimDirection", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqBallastTrimDirectionTest::RunTest(const FString&)
{
	const FFreqVesselHydrostaticsGeometry Geometry = AnalyticalBox();
	FFreqVesselBallastInput Input = BoxInput(); Input.Fore.ContentM3 = 4.0;
	const FFreqVesselEquilibriumResult Before = FreqVesselBallastModel::Solve(Geometry, Input);
	if (!TestTrue(*FString::Printf(TEXT("Fore-loaded equilibrium converges: %s"), *Before.Failure), Before.bValid)) return false;
	TestTrue(TEXT("Positive local-X fore loading lowers the fore end: positive axis-angle pitch"), Before.PitchDegrees > 0.0);
	const FFreqBallastPumpResult Transfer = FreqVesselBallastModel::TransferBetweenTanks(Input.Fore, Input.Aft, 0.25, 8.0);
	Input.Fore = Transfer.Fore; Input.Aft = Transfer.Aft;
	const FFreqVesselEquilibriumResult After = FreqVesselBallastModel::Solve(Geometry, Input);
	if (!TestTrue(*FString::Printf(TEXT("Balanced contents converge: %s"), *After.Failure), After.bValid)) return false;
	TestTrue(TEXT("Moving actual fore water aft removes trim"), FMath::Abs(After.PitchDegrees) < 0.001 && FMath::Abs(After.PitchDegrees) < FMath::Abs(Before.PitchDegrees));
	TestEqual(TEXT("Internal ballast transfer conserves vessel mass"), After.TotalMassTonnes, Before.TotalMassTonnes);
	TestTrue(TEXT("Two half-full measured rectangular tanks have liquid CG halfway up the fill"), FMath::IsNearlyEqual(After.ForeWaterCenterOfMassLocalCm.Z, 25.0, 0.001));
	// 204 tonnes / 200 m2 / 1 tonne/m3 = 1.02 metres draft.
	TestTrue(TEXT("Balanced ballast produces independently known 1.02 m draft"), FMath::IsNearlyEqual(After.MeshToWorld.GetTranslation().Z, -102.0, 0.001));
	Input.Cargo = Weight(20.0, FVector(700, 0, 100));
	const FFreqVesselEquilibriumResult Cargo = FreqVesselBallastModel::Solve(Geometry, Input);
	TestTrue(TEXT("Actual added fore cargo increases immersion and creates fore-down trim"), Cargo.bValid && Cargo.TotalMassTonnes == 224.0 && Cargo.PitchDegrees > 0.0 && Cargo.MeshToWorld.GetTranslation().Z < After.MeshToWorld.GetTranslation().Z);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqBallastMissingAndUnstableTest,
	"FREQUENCY.Harbor.Survey.Ballast.MissingInputsAndNoSolution", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqBallastMissingAndUnstableTest::RunTest(const FString&)
{
	const FFreqVesselHydrostaticsGeometry Geometry = AnalyticalBox();
	FFreqVesselBallastInput Input = BoxInput(); Input.WaterDensityKgM3.Reset();
	TestFalse(TEXT("Missing water density is not zero or an assumed default"), FreqVesselBallastModel::Solve(Geometry, Input).bValid);
	Input = BoxInput(); Input.OtherWeight.MassTonnes.Reset();
	TestFalse(TEXT("Missing other weight is not zero"), FreqVesselBallastModel::Solve(Geometry, Input).bValid);
	Input = BoxInput(); Input.Cargo.CenterOfMassLocalCm.Reset();
	TestFalse(TEXT("Missing zero-mass cargo CG remains an incomplete input"), FreqVesselBallastModel::Solve(Geometry, Input).bValid);
	Input = BoxInput(); Input.Fore.ContentM3.Reset();
	TestFalse(TEXT("Unknown tank contents are not empty"), FreqVesselBallastModel::Solve(Geometry, Input).bValid);
	Input = BoxInput(); Input.Aft.CapacityM3 = 5.0;
	TestFalse(TEXT("Capacity cannot exceed actual tank cavity geometry"), FreqVesselBallastModel::Solve(Geometry, Input).bValid);
	Input = BoxInput(); Input.Lightship = Weight(900.0, FVector(0, 0, 50));
	const FFreqVesselEquilibriumResult Overloaded = FreqVesselBallastModel::Solve(Geometry, Input);
	TestTrue(TEXT("900 tonnes cannot float in an 800 m3 box before deck flooding"), !Overloaded.bValid && Overloaded.Status == EFreqVesselEquilibriumStatus::NoSolution);
	Input = BoxInput(); Input.Lightship = Weight(200.0, FVector(0, 0, 10000));
	const FFreqVesselEquilibriumResult Unstable = FreqVesselBallastModel::Solve(Geometry, Input);
	TestTrue(TEXT("Zero torque with CG above metacenter is rejected as unstable"), !Unstable.bValid && Unstable.Status == EFreqVesselEquilibriumStatus::UnstableEquilibrium);
	Input = BoxInput(); Input.Fore.MaximumFlowM3PerSec.Reset();
	TestFalse(TEXT("Unknown pump rate cannot move water"), FreqVesselBallastModel::TransferBetweenTanks(Input.Fore, Input.Aft, 1.0, 2.0).bValid);
	TestFalse(TEXT("A nonpositive interval cannot fabricate average flow"), FreqVesselBallastModel::TransferBetweenTanks(BoxInput().Fore, BoxInput().Aft, 1.0, 0.0).bValid);
	return true;
}
#endif
