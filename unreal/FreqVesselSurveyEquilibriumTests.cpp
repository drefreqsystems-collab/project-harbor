#include "FreqVesselSurveyComponent.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/StaticMesh.h"
#include "FreqOpenHopperBargeAuthority.h"
#include "FreqVesselSimulationSetup.h"
#include "Misc/AutomationTest.h"
#include "UObject/SoftObjectPath.h"
#include <limits>

namespace
{
	bool InstalledInputs(FAutomationTestBase& Test, FFreqVesselHydrostaticsGeometry& Geometry,
		FFreqVesselBallastInput& Empty, FFreqVesselBallastInput& Loaded)
	{
		auto* Mesh=Cast<UStaticMesh>(FSoftObjectPath(FreqOpenHopperBarge::MeshObjectPath).TryLoad());
		if (!Test.TestNotNull(TEXT("Installed production hopper hull resolves"),Mesh)) return false;
		Geometry=FreqVesselHydrostatics::BuildImportedHopper(Mesh);
		if (!Test.TestTrue(*Geometry.StructureFailure,Geometry.bStructureMassGeometryValid)) return false;
		// Real measured hull geometry; explicit fixture loads, not a claimed live run.
		const FTransform Pose(FQuat::Identity,FVector(12000,-4000,700));
		const auto EmptySetup=FreqVesselSimulationSetup::BuildFromStructure(Geometry,Pose,100,0,Pose.GetLocation());
		const auto LoadedSetup=FreqVesselSimulationSetup::BuildFromStructure(Geometry,Pose,100,600000,
			Pose.TransformPosition(FVector(150,0,300)));
		if (!Test.TestTrue(*EmptySetup.Failure,EmptySetup.bValid)
			|| !Test.TestTrue(*LoadedSetup.Failure,LoadedSetup.bValid)) return false;
		Empty=EmptySetup.Input; Loaded=LoadedSetup.Input;
		return true;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqVesselSurveyEquilibriumReuseTest,
	"FREQUENCY.Harbor.Survey.EquilibriumReusesOnlyUnchangedPhysicalInputs",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqVesselSurveyEquilibriumReuseTest::RunTest(const FString& Parameters)
{
	FFreqVesselHydrostaticsGeometry Geometry;
	FFreqVesselBallastInput Empty,Loaded;
	if (!InstalledInputs(*this,Geometry,Empty,Loaded)) return false;
	auto* Survey=NewObject<UFreqVesselSurveyComponent>();
	Survey->HullGeometry=Geometry; Survey->SourceGeometry=Geometry;
	Survey->ReceiverModel=Empty; Survey->SourceModel=Loaded;
	Survey->bModelsReady=true;
	Survey->UpdateEquilibrium();
	if (!TestTrue(*Survey->ReceiverEquilibrium.Failure,Survey->ReceiverEquilibrium.bValid)
		|| !TestTrue(*Survey->SourceEquilibrium.Failure,Survey->SourceEquilibrium.bValid)) return false;

	const auto OriginalReceiver=Survey->ReceiverEquilibrium;
	// A physically moving hull is still observed, but moving toward a fixed
	// equilibrium does not change its measured mass, water, tank or cargo inputs.
	Survey->ReceiverModel.InitialMeshToWorld=FTransform(FRotator(0.02,0,-0.01),FVector(12000,-4000,650));
	TestFalse(TEXT("Transient hull heave and attitude do not repeat an unchanged receiver solve"),
		Survey->RefreshEquilibrium(Geometry,Survey->ReceiverModel,Survey->ReceiverEquilibriumInput,Survey->ReceiverEquilibrium));
	TestEqual(TEXT("The current live hull pose remains available unchanged by reuse"),
		Survey->ReceiverModel.InitialMeshToWorld.GetValue().GetLocation().Z,650.0);
	TestTrue(TEXT("Reused receiver equilibrium is the original physical result"),
		Survey->ReceiverEquilibrium.MeshToWorld.Equals(OriginalReceiver.MeshToWorld,0.0));

	Survey->SourceModel.Cargo.MassTonnes=590.0;
	Survey->bEquilibriumDirty=true;
	Survey->UpdateEquilibrium();
	if (!TestTrue(*Survey->SourceEquilibrium.Failure,Survey->SourceEquilibrium.bValid)
		|| !TestTrue(TEXT("Updated source retains its valid solved inputs"),Survey->SourceEquilibriumInput.IsSet())) return false;
	TestEqual(TEXT("Source-only cargo change reaches its own solved input"),
		Survey->SourceEquilibriumInput.GetValue().Cargo.MassTonnes.GetValue(),590.0);
	TestEqual(TEXT("Source-only change does not solve the receiver again from its new transient pose"),
		Survey->ReceiverEquilibriumInput.GetValue().InitialMeshToWorld.GetValue().GetLocation().Z,700.0);

	const auto Changed=[&](const TCHAR* Label)
	{
		const bool bSolved=Survey->RefreshEquilibrium(Geometry,Survey->SourceModel,
			Survey->SourceEquilibriumInput,Survey->SourceEquilibrium);
		TestTrue(Label,bSolved);
		return TestTrue(*Survey->SourceEquilibrium.Failure,Survey->SourceEquilibrium.bValid);
	};
	Survey->SourceModel.Cargo.CenterOfMassLocalCm=FVector(160,0,300);
	if (!Changed(TEXT("Changed actual cargo center invalidates reuse"))) return false;
	Survey->SourceModel.WaterSurfaceZCm=100.0+1.e-9;
	if (!Changed(TEXT("Even a sub-tolerance physical water change is not rounded away"))) return false;
	Survey->SourceModel.Fore.ContentM3=Survey->SourceModel.Fore.ContentM3.GetValue()+0.25;
	Survey->SourceModel.Aft.ContentM3=Survey->SourceModel.Aft.ContentM3.GetValue()-0.25;
	if (!Changed(TEXT("Changed tank contents invalidate the previous equilibrium"))) return false;
	Survey->SourceModel.WaterDensityKgM3=1025.0;
	if (!Changed(TEXT("Changed measured water density invalidates reuse"))) return false;

	const FFreqVesselBallastInput ValidInput=Survey->SourceModel;
	FBox InvalidBounds=ValidInput.Fore.InteriorBoundsLocalCm.GetValue(); InvalidBounds.IsValid=0;
	Survey->SourceModel.Fore.InteriorBoundsLocalCm=InvalidBounds;
	TestTrue(TEXT("Invalidated tank bounds cannot reuse a valid result with equal corners"),
		Survey->RefreshEquilibrium(Geometry,Survey->SourceModel,Survey->SourceEquilibriumInput,Survey->SourceEquilibrium));
	TestFalse(TEXT("Original solver rejects invalid tank geometry"),Survey->SourceEquilibrium.bValid);
	TestFalse(TEXT("A rejected input clears the reusable result input"),Survey->SourceEquilibriumInput.IsSet());
	Survey->SourceModel=ValidInput;
	if (!Changed(TEXT("Restored valid physical inputs require a new solve"))) return false;
	Survey->SourceModel.Cargo.MassTonnes=std::numeric_limits<double>::quiet_NaN();
	TestTrue(TEXT("Nonfinite mass cannot reuse the previous physical result"),
		Survey->RefreshEquilibrium(Geometry,Survey->SourceModel,Survey->SourceEquilibriumInput,Survey->SourceEquilibrium));
	TestFalse(TEXT("Nonfinite cargo mass retains the solver's original rejection"),Survey->SourceEquilibrium.bValid);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqVesselSurveyEquilibriumWarmStartTest,
	"FREQUENCY.Harbor.Survey.EquilibriumWarmStartPreservesMeasuredSolution",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqVesselSurveyEquilibriumWarmStartTest::RunTest(const FString& Parameters)
{
	FFreqVesselHydrostaticsGeometry Geometry;
	FFreqVesselBallastInput Empty,Input;
	if (!InstalledInputs(*this,Geometry,Empty,Input)) return false;
	TOptional<FFreqVesselBallastInput> SolvedInput;
	FFreqVesselEquilibriumResult Warm;
	UFreqVesselSurveyComponent::RefreshEquilibrium(Geometry,Input,SolvedInput,Warm);
	if (!TestTrue(*Warm.Failure,Warm.bValid)) return false;
	const FFreqVesselEquilibriumOptions Limits;
	for (int32 Case=0; Case<3; ++Case)
	{
		if (Case==0) { Input.Cargo.MassTonnes=580.0; Input.Cargo.CenterOfMassLocalCm=FVector(175,5,300); }
		if (Case==1)
		{
			Input.WaterSurfaceZCm=103.0;
			Input.InitialMeshToWorld=FTransform(FRotator(0,37,0),FVector(14000,-3000,625));
		}
		if (Case==2)
		{
			Input.Fore.ContentM3=Input.Fore.ContentM3.GetValue()+0.5;
			Input.Aft.ContentM3=Input.Aft.ContentM3.GetValue()-0.5;
		}
		const auto Cold=FreqVesselBallastModel::Solve(Geometry,Input);
		TestTrue(TEXT("Changed measured physical inputs trigger an actual warm solve"),
			UFreqVesselSurveyComponent::RefreshEquilibrium(Geometry,Input,SolvedInput,Warm));
		if (!TestTrue(*Cold.Failure,Cold.bValid) || !TestTrue(*Warm.Failure,Warm.bValid)) return false;
		TestTrue(TEXT("Warm solution retains the original mass residual tolerance"),
			FMath::Abs(Warm.BuoyantMassResidualTonnes)<=Limits.MassToleranceTonnes);
		TestTrue(TEXT("Warm solution retains the original horizontal balance tolerance"),
			Warm.HorizontalCenterResidualCm.Size2D()<=Limits.HorizontalCGToleranceCm);
		TestEqual(TEXT("Warm and cold solves use the identical total physical mass"),Warm.TotalMassTonnes,Cold.TotalMassTonnes);
		TestEqual(TEXT("Protected horizontal position remains exact"),Warm.MeshToWorld.GetLocation().X,Input.InitialMeshToWorld.GetValue().GetLocation().X);
		TestEqual(TEXT("Protected second horizontal coordinate remains exact"),Warm.MeshToWorld.GetLocation().Y,Input.InitialMeshToWorld.GetValue().GetLocation().Y);
		TestTrue(TEXT("Warm seed preserves the current protected yaw"),FMath::Abs(FMath::FindDeltaAngleDegrees(
			Warm.MeshToWorld.Rotator().Yaw,Input.InitialMeshToWorld.GetValue().Rotator().Yaw))<1.e-8);
		const auto ColdDrafts=FreqVesselHydrostatics::ReadDraftStations(Geometry,Cold.MeshToWorld,Input.WaterSurfaceZCm.GetValue());
		const auto WarmDrafts=FreqVesselHydrostatics::ReadDraftStations(Geometry,Warm.MeshToWorld,Input.WaterSurfaceZCm.GetValue());
		if (!TestEqual(TEXT("Cold result measures all six actual hull stations"),ColdDrafts.Num(),6)
			|| !TestEqual(TEXT("Warm result measures all six actual hull stations"),WarmDrafts.Num(),6)) return false;
		for (int32 Station=0; Station<6; ++Station)
			TestTrue(TEXT("Warm and cold draft solutions agree within the existing hull settlement tolerance"),
				ColdDrafts[Station].bValid && WarmDrafts[Station].bValid
				&& FMath::Abs(ColdDrafts[Station].DraftCm-WarmDrafts[Station].DraftCm)<=0.05);
		AddInfo(FString::Printf(TEXT("Installed hopper case %d: cold/warm iterations %d/%d, mass residual %.9f t, horizontal residual %.9f cm."),
			Case,Cold.Iterations,Warm.Iterations,Warm.BuoyantMassResidualTonnes,Warm.HorizontalCenterResidualCm.Size2D()));
	}
	return true;
}
#endif
