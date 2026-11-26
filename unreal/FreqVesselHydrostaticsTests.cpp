// Copyright FREQ Systems. All Rights Reserved.
#include "FreqVesselHydrostatics.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/StaticMesh.h"
#include "FreqOpenHopperBargeAuthority.h"
#include "MeshDescription.h"
#include "Misc/AutomationTest.h"
#include "StaticMeshAttributes.h"
#include "UObject/SoftObjectPath.h"
#include <limits>

namespace
{
	FFreqHydroConvexCell TestBox(const FVector& Min, const FVector& Max)
	{
		FFreqHydroConvexCell Cell;
		FreqVesselHydrostatics::BuildConvexCell({
			FPlane(1, 0, 0, Max.X), FPlane(-1, 0, 0, -Min.X),
			FPlane(0, 1, 0, Max.Y), FPlane(0, -1, 0, -Min.Y),
			FPlane(0, 0, 1, Max.Z), FPlane(0, 0, -1, -Min.Z)}, Cell);
		return Cell;
	}

	// Independent integration of the four measured inward slope planes.
	// Length and width vary linearly over height, so Simpson is exact here.
	double SlopedHoldCapacityM3()
	{
		const double A0 = 4484.0 * 1124.0;
		const double AMid = 4574.0 * 1214.0;
		const double A1 = 4664.0 * 1304.0;
		return 478.0 * (A0 + 4.0 * AMid + A1) / 6.0 / 1.e6;
	}

	double FiveImportedRibsM3()
	{
		// Each 12 cm slab lies inside the longitudinal cavity bounds. Its
		// transverse intersection grows with the slope until reaching 1300 cm.
		const double Z0 = 110.0, Z1 = 570.0;
		const double ZCrossover = 102.0 + (650.0 - 562.0) * 478.0 / 90.0;
		const auto Integral = [](double Z) { return 1124.0 * Z + 90.0 / 478.0 * (Z - 102.0) * (Z - 102.0); };
		return 5.0 * 12.0 * (Integral(ZCrossover) - Integral(Z0) + 1300.0 * (Z1 - ZCrossover)) / 1.e6;
	}

	UStaticMesh* MakeExistingRuntimeLayout(UStaticMesh* Imported, bool bReplaceFloor, int32& OutRemoved, bool bRemoveSlopeTriangle = false)
	{
		const FMeshDescription* Original = Imported ? Imported->GetMeshDescription(0) : nullptr;
		if (!Original) return nullptr;
		FMeshDescription Description(*Original);
		const auto Positions = Description.GetVertexPositions();
		const auto Slots = FStaticMeshAttributes(Description).GetPolygonGroupMaterialSlotNames();
		TArray<FTriangleID> Removed;
		bool bSlopeTriangleRemoved = false;
		for (const FTriangleID Triangle : Description.Triangles().GetElementIDs())
		{
			if (Slots[Description.GetTrianglePolygonGroup(Triangle)] != FName(TEXT("M_FREQ_HopperHold_Interior"))) continue;
			bool bFloor = bReplaceFloor;
			for (const FVertexID Vertex : Description.GetTriangleVertices(Triangle))
			{
				const FVector P(Positions[Vertex]);
				bFloor &= FMath::IsNearlyEqual(FMath::Abs(P.X), 2260.0, 0.1)
					&& FMath::IsNearlyEqual(FMath::Abs(P.Y), 580.0, 0.1)
					&& (FMath::IsNearlyEqual(P.Z, 90.0, 0.1) || FMath::IsNearlyEqual(P.Z, 102.0, 0.1));
			}
			bool bRib = false;
			for (const double X : {-1400.0, -700.0, 0.0, 700.0, 1400.0})
			{
				bool bInside = true;
				for (const FVertexID Vertex : Description.GetTriangleVertices(Triangle))
				{
					const FVector P(Positions[Vertex]);
					bInside &= FMath::Abs(P.X - X) <= 6.1 && FMath::Abs(P.Y) <= 650.1 && P.Z >= 109.9 && P.Z <= 570.1;
				}
				bRib |= bInside;
			}
			bool bPortSlopeTop = bRemoveSlopeTriangle && !bSlopeTriangleRemoved;
			for (const FVertexID Vertex : Description.GetTriangleVertices(Triangle))
			{
				const FVector P(Positions[Vertex]);
				bPortSlopeTop &= FMath::IsNearlyEqual(FMath::Abs(P.X), 2350.0, 0.1)
					&& (FMath::IsNearlyEqual(P.Y, 652.0, 0.1) || FMath::IsNearlyEqual(P.Y, 670.0, 0.1))
					&& FMath::IsNearlyEqual(P.Z, 580.0, 0.1);
			}
			if (bFloor || bRib || bPortSlopeTop) Removed.Add(Triangle);
			bSlopeTriangleRemoved |= bPortSlopeTop;
		}
		OutRemoved = Removed.Num();
		Description.DeleteTriangles(Removed);
		FElementIDRemappings Remappings;
		Description.Compact(Remappings);
		UStaticMesh* Mesh = NewObject<UStaticMesh>(GetTransientPackage(), NAME_None, RF_Transient);
		Mesh->GetStaticMaterials() = Imported->GetStaticMaterials();
		UStaticMesh::FBuildMeshDescriptionsParams Params;
		Params.bFastBuild = true;
		Params.bMarkPackageDirty = false;
		Params.bAllowCpuAccess = true;
		return Mesh->BuildFromMeshDescriptions({&Description}, Params) ? Mesh : nullptr;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHydroAnalyticalCasesTest,
	"FREQUENCY.Harbor.Survey.HydrostaticsAnalyticalCases",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqHydroAnalyticalCasesTest::RunTest(const FString& Parameters)
{
	FFreqVesselHydrostaticsGeometry Geometry;
	Geometry.bAnalyticalEnvelopeValid = true;
	Geometry.DeckLocalZCm = 500;
	Geometry.DisplacementCells.Add(TestBox(FVector(-1000, -200, 0), FVector(1000, 200, 500)));
	const FFreqVesselHydrostaticResult Level = FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, 100);
	TestTrue(*Level.Failure, Level.bValid);
	TestTrue(TEXT("Box displaced volume is 80 cubic metres"), FMath::IsNearlyEqual(Level.DisplacedVolumeM3, 80.0, 1.e-6));
	TestTrue(TEXT("Box waterplane area is 80 square metres"), FMath::IsNearlyEqual(Level.WaterplaneAreaM2, 80.0, 1.e-6));
	TestTrue(TEXT("Box buoyancy center is half immersion"), Level.CenterOfBuoyancyWorldCm.Equals(FVector(0, 0, 50), 1.e-5));
	TestTrue(TEXT("Longitudinal second moment agrees with rectangle integration"), FMath::IsNearlyEqual(Level.WaterplaneLongitudinalSecondMomentM4, 80.0 * 400.0 / 12.0, 1.e-5));
	TestTrue(TEXT("Transverse second moment agrees with rectangle integration"), FMath::IsNearlyEqual(Level.WaterplaneTransverseSecondMomentM4, 80.0 * 16.0 / 12.0, 1.e-5));
	TestTrue(TEXT("Symmetric waterplane product moment is zero"), FMath::IsNearlyZero(Level.WaterplaneProductMomentM4, 1.e-5));

	const FTransform Pose(FRotator(0, 37, 5), FVector(120000, -56000, 200));
	const FFreqVesselHydrostaticResult Tilted = FreqVesselHydrostatics::Evaluate(Geometry, Pose, 300);
	const double CosRoll = FMath::Cos(FMath::DegreesToRadians(5.0));
	TestTrue(*Tilted.Failure, Tilted.bValid);
	TestTrue(TEXT("Rolled rectangular prism matches independent sloped-water integration"), FMath::IsNearlyEqual(Tilted.DisplacedVolumeM3, 80.0 / CosRoll, 1.e-5));
	TestTrue(TEXT("Rolled waterplane area uses the horizontal plane"), FMath::IsNearlyEqual(Tilted.WaterplaneAreaM2, 80.0 / CosRoll, 1.e-5));
	TestTrue(TEXT("Yaw and translation preserve longitudinal waterplane moment"), FMath::IsNearlyEqual(Tilted.WaterplaneLongitudinalSecondMomentM4, 80.0 / CosRoll * 400.0 / 12.0, 1.e-4));
	TestTrue(TEXT("Roll expands transverse waterplane moment correctly"), FMath::IsNearlyEqual(Tilted.WaterplaneTransverseSecondMomentM4, 80.0 / CosRoll * FMath::Square(4.0 / CosRoll) / 12.0, 1.e-4));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHydroImportedHullTest,
	"FREQUENCY.Harbor.Survey.HydrostaticsImportedHull",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqHydroImportedHullTest::RunTest(const FString& Parameters)
{
	UStaticMesh* Mesh = Cast<UStaticMesh>(FSoftObjectPath(FreqOpenHopperBarge::MeshObjectPath).TryLoad());
	TestNotNull(TEXT("Actual imported hopper resolves"), Mesh);
	if (!Mesh) return false;
	const FFreqVesselHydrostaticsGeometry Geometry = FreqVesselHydrostatics::BuildImportedHopper(Mesh);
	TestFalse(TEXT("Raw steel assembly is not misrepresented as watertight"), Geometry.bRawHullWatertight);
	TestTrue(*Geometry.HullFailure, Geometry.bAnalyticalEnvelopeValid);
	TestTrue(TEXT("Only the measured two-centimetre bottom/side seam is sealed analytically"), FMath::IsNearlyEqual(Geometry.MaximumBridgedSeamCm, 2.0, 0.02));
	TestTrue(*Geometry.StationFailure, Geometry.bDraftStationsValid);
	TestEqual(TEXT("Six actual draft boards"), Geometry.DraftStations.Num(), 6);
	TestTrue(*Geometry.HoldFailure, Geometry.bHoldVolumeValid);
	TestTrue(TEXT("Floor and slope slabs sharing corners retain separate measured surfaces and exclude actual ribs"), FMath::IsNearlyEqual(Geometry.UsableHoldVolumeM3, SlopedHoldCapacityM3() - FiveImportedRibsM3(), 0.02));
	TestTrue(TEXT("Hold is smaller than the old bounding-box quantity"), Geometry.UsableHoldVolumeM3 < 47.0 * 13.4 * 4.9);

	const FFreqVesselHydrostaticResult Lower = FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, 100);
	const FFreqVesselHydrostaticResult Upper = FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, 300);
	TestTrue(*Lower.Failure, Lower.bValid);
	TestTrue(*Upper.Failure, Upper.bValid);
	TestTrue(TEXT("Enclosed central air contributes displacement, not only steel solids"), Lower.DisplacedVolumeM3 > 50.4 * 16.2 * 1.0);
	TestTrue(TEXT("Measured bow/stern taper and flooded exterior pockets stay below whole-mesh box"), Upper.DisplacedVolumeM3 < 60.0 * 16.2 * 3.0);
	TestTrue(TEXT("Immersion increases actual displaced volume"), Upper.DisplacedVolumeM3 > Lower.DisplacedVolumeM3);
	TestTrue(TEXT("Symmetric native hull has centered buoyancy"), FMath::Abs(Upper.CenterOfBuoyancyWorldCm.X) < 0.02 && FMath::Abs(Upper.CenterOfBuoyancyWorldCm.Y) < 0.02);
	const double DeltaCm = 0.1;
	const FFreqVesselHydrostaticResult Below = FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, 300 - DeltaCm);
	const FFreqVesselHydrostaticResult Above = FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, 300 + DeltaCm);
	TestTrue(TEXT("Volume derivative agrees with independently integrated waterplane area"), FMath::IsNearlyEqual((Above.DisplacedVolumeM3 - Below.DisplacedVolumeM3) / (2.0 * DeltaCm / 100.0), Upper.WaterplaneAreaM2, 0.02));

	const FTransform Pose(FRotator(0.4, 21.0, -0.7), FVector(12345, -4567, -150));
	const auto Readings = FreqVesselHydrostatics::ReadDraftStations(Geometry, Pose, 0);
	TestEqual(TEXT("Six draft references survive vessel pose"), Readings.Num(), 6);
	for (int32 I = 0; I < Readings.Num(); ++I)
	{
		TestTrue(TEXT("Station reference is valid"), Readings[I].bValid);
		TestTrue(TEXT("Station uses the actual transformed keel reference"), FMath::IsNearlyEqual(Readings[I].DraftCm, -Pose.TransformPosition(Geometry.DraftStations[I].KeelReferenceLocalCm).Z, 1.e-8));
		TestTrue(TEXT("Board intersection lies on the water plane"), FMath::Abs(Readings[I].WaterlineAtMarkWorldCm.Z) < 1.e-8);
	}
	AddInfo(FString::Printf(TEXT("Imported hull: hold %.6f m3; displaced %.6f m3 at local water 300 cm; waterplane %.6f m2; partition cells %d; seam %.3f cm."), Geometry.UsableHoldVolumeM3, Upper.DisplacedVolumeM3, Upper.WaterplaneAreaM2, Geometry.DisplacementCells.Num(), Geometry.MaximumBridgedSeamCm));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHydroRuntimeHoldTest,
	"FREQUENCY.Harbor.Survey.HydrostaticsRuntimeHold",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqHydroRuntimeHoldTest::RunTest(const FString& Parameters)
{
	UStaticMesh* Imported = Cast<UStaticMesh>(FSoftObjectPath(FreqOpenHopperBarge::MeshObjectPath).TryLoad());
	if (!Imported) { AddError(TEXT("Actual imported hopper missing.")); return false; }
	int32 Removed = 0;
	UStaticMesh* ReceiverMesh = MakeExistingRuntimeLayout(Imported, false, Removed);
	TestNotNull(TEXT("Existing receiver layout can be measured without asset saves"), ReceiverMesh);
	TestEqual(TEXT("Only five imported ribs removed"), Removed, 60);
	if (!ReceiverMesh) return false;
	FFreqVesselHydrostaticsGeometry Receiver = FreqVesselHydrostatics::BuildImportedHopper(ReceiverMesh);
	TestTrue(*Receiver.HullFailure, Receiver.bAnalyticalEnvelopeValid);
	TestTrue(*Receiver.HoldFailure, Receiver.bHoldVolumeValid);
	TestTrue(*Receiver.StructureFailure, Receiver.bStructureMassGeometryValid);
	TestTrue(TEXT("Removed ribs no longer reduce runtime capacity"), FMath::IsNearlyEqual(Receiver.UsableHoldVolumeM3, SlopedHoldCapacityM3(), 0.02));
	TArray<FFreqHydroConvexCell> Dividers;
	for (const double X : {-2350.0 / 3.0, 2350.0 / 3.0}) Dividers.Add(TestBox(FVector(X - 15, -670, 90), FVector(X + 15, 670, 580)));
	TestTrue(TEXT("Actual two runtime divider solids are excluded"), FreqVesselHydrostatics::ExcludeHoldObstructions(Receiver, Dividers));
	const double TwoDividersM3 = 2.0 * 30.0 * 478.0 * (1124.0 + 1304.0) / 2.0 / 1.e6;
	TestTrue(TEXT("Sloped walls clip divider volume correctly"), FMath::IsNearlyEqual(Receiver.UsableHoldVolumeM3, SlopedHoldCapacityM3() - TwoDividersM3, 0.02));
	const double Once = Receiver.UsableHoldVolumeM3;
	TestTrue(TEXT("Overlapping/repeated obstructions cannot double-subtract volume"), FreqVesselHydrostatics::ExcludeHoldObstructions(Receiver, Dividers));
	TestTrue(TEXT("Capacity is unchanged by repeat exclusion"), FMath::IsNearlyEqual(Receiver.UsableHoldVolumeM3, Once, 1.e-6));

	UStaticMesh* SourceMesh = MakeExistingRuntimeLayout(Imported, true, Removed);
	TestNotNull(TEXT("Existing source layout is available"), SourceMesh);
	TestEqual(TEXT("Source removes ribs and replaces the floor only"), Removed, 72);
	if (!SourceMesh) return false;
	const auto WithoutFloor = FreqVesselHydrostatics::BuildImportedHopper(SourceMesh);
	TestTrue(TEXT("Source exterior remains independently valid"), WithoutFloor.bAnalyticalEnvelopeValid);
	TestFalse(TEXT("Missing source floor is not guessed"), WithoutFloor.bHoldVolumeValid);
	const auto WithFloor = FreqVesselHydrostatics::BuildImportedHopper(SourceMesh, FBox(FVector(-2260, -580, 90), FVector(2260, 580, 102)));
	TestTrue(*WithFloor.HoldFailure, WithFloor.bHoldVolumeValid);
	TestTrue(TEXT("Measured source floor restores sloped usable hold"), FMath::IsNearlyEqual(WithFloor.UsableHoldVolumeM3, SlopedHoldCapacityM3(), 0.02));
	TestTrue(*WithFloor.StructureFailure, WithFloor.bStructureMassGeometryValid);
	TestTrue(TEXT("Source replacement floor and receiver's original floor yield the same common dry structure"),
		FMath::IsNearlyEqual(WithFloor.StructureVolumeM3,Receiver.StructureVolumeM3,1.e-6)
		&& WithFloor.StructureCenterOfMassLocalCm.Equals(Receiver.StructureCenterOfMassLocalCm,1.e-5));

	UStaticMesh* DamagedSlopeMesh = MakeExistingRuntimeLayout(Imported, false, Removed, true);
	TestNotNull(TEXT("Incomplete slope fixture is available without changing the installed asset"), DamagedSlopeMesh);
	TestEqual(TEXT("Damaged layout removes the ribs and exactly one port slope triangle"), Removed, 61);
	if (!DamagedSlopeMesh) return false;
	const auto DamagedSlope = FreqVesselHydrostatics::BuildImportedHopper(DamagedSlopeMesh);
	TestTrue(TEXT("Missing interior triangle does not invalidate the independently measured exterior"), DamagedSlope.bAnalyticalEnvelopeValid);
	TestFalse(TEXT("Known panel corner signatures cannot reconstruct a missing slope face"), DamagedSlope.bHoldVolumeValid);
	TestFalse(TEXT("Missing slope surface cannot yield structural mass geometry"), DamagedSlope.bStructureMassGeometryValid);
	TestTrue(TEXT("Incomplete measured slope has a specific failure reason"), DamagedSlope.HoldFailure.Contains(TEXT("port slope")));
	TestEqual(TEXT("Failed hold has no substituted capacity"), DamagedSlope.UsableHoldVolumeM3, 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHydroStructureGeometryTest,
	"FREQUENCY.Harbor.Survey.HydrostaticsStructureGeometry",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqHydroStructureGeometryTest::RunTest(const FString& Parameters)
{
	UStaticMesh* Mesh=Cast<UStaticMesh>(FSoftObjectPath(FreqOpenHopperBarge::MeshObjectPath).TryLoad());
	if (!TestNotNull(TEXT("Actual imported hopper is available"),Mesh)) return false;
	const auto Full=FreqVesselHydrostatics::BuildImportedHopper(Mesh);
	TestTrue(*Full.StructureFailure,Full.bStructureMassGeometryValid);
	TestTrue(TEXT("Modeled material is a positive strict subset of oversized render solids"),
		Full.StructureVolumeM3>0.0 && Full.StructureVolumeM3<Full.RawStructureSolidVolumeM3);
	TestEqual(TEXT("Default configured plate gauge is twenty millimetres"),Full.StructurePlateGaugeCm,2.0);
	TestTrue(TEXT("Measured symmetric structural panels retain centered longitudinal/transverse material moments"),
		FMath::Abs(Full.StructureCenterOfMassLocalCm.X)<0.02 && FMath::Abs(Full.StructureCenterOfMassLocalCm.Y)<0.02);
	TestTrue(TEXT("Derived vertical material center lies inside the actual hull depth"),
		Full.StructureCenterOfMassLocalCm.Z>0.0 && Full.StructureCenterOfMassLocalCm.Z<Full.DeckLocalZCm);
	TestTrue(TEXT("Structure method retains hollow rake and exclusion assumptions"),
		Full.StructureMethod.Contains(TEXT("hollow")) && Full.StructureMethod.Contains(TEXT("Excludes")));
	const auto Half=FreqVesselHydrostatics::BuildImportedHopper(Mesh,TOptional<FBox>(),1.0);
	TestTrue(*Half.StructureFailure,Half.bStructureMassGeometryValid);
	TestTrue(TEXT("Halving gauge reduces material almost linearly, including exact corner/overlap corrections"),
		Full.StructureVolumeM3/Half.StructureVolumeM3>1.9 && Full.StructureVolumeM3/Half.StructureVolumeM3<2.1);
	TestTrue(TEXT("Gauge cannot change the literal rendered solid diagnostic"),
		FMath::IsNearlyEqual(Full.RawStructureSolidVolumeM3,Half.RawStructureSolidVolumeM3,1.e-7));
	const auto FullDisplacement=FreqVesselHydrostatics::Evaluate(Full,FTransform::Identity,300.0);
	const auto HalfDisplacement=FreqVesselHydrostatics::Evaluate(Half,FTransform::Identity,300.0);
	TestTrue(TEXT("Configured material gauge cannot alter measured enclosed displacement"),
		FullDisplacement.bValid && HalfDisplacement.bValid
		&& FMath::IsNearlyEqual(FullDisplacement.DisplacedVolumeM3,HalfDisplacement.DisplacedVolumeM3,1.e-7));
	const auto Invalid=FreqVesselHydrostatics::BuildImportedHopper(Mesh,TOptional<FBox>(),0.0);
	TestFalse(TEXT("Zero plate gauge cannot produce a dry structure"),Invalid.bStructureMassGeometryValid);
	TestTrue(TEXT("Invalid material gauge does not invalidate independent displacement"),Invalid.bAnalyticalEnvelopeValid);
	AddInfo(FString::Printf(TEXT("Measured structural interpretation: raw solid union %.9f m3, modeled material %.9f m3 at %.3f cm gauge, centroid %s. %s"),
		Full.RawStructureSolidVolumeM3,Full.StructureVolumeM3,Full.StructurePlateGaugeCm,*Full.StructureCenterOfMassLocalCm.ToString(),*Full.StructureMethod));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqHydroMissingInputTest,
	"FREQUENCY.Harbor.Survey.HydrostaticsRejectsUnsupportedInputs",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FFreqHydroMissingInputTest::RunTest(const FString& Parameters)
{
	const auto Missing = FreqVesselHydrostatics::BuildImportedHopper(nullptr);
	TestFalse(TEXT("No guessed hull for missing asset"), Missing.bAnalyticalEnvelopeValid);
	TestFalse(TEXT("No guessed stations for missing asset"), Missing.bDraftStationsValid);
	TestFalse(TEXT("No box hold for missing asset"), Missing.bHoldVolumeValid);
	TestFalse(TEXT("Invalid hull cannot yield displacement"), FreqVesselHydrostatics::Evaluate(Missing, FTransform::Identity, 100).bValid);
	FFreqHydroConvexCell Unbounded;
	TestFalse(TEXT("Open halfspaces cannot become a made-up closed volume"), FreqVesselHydrostatics::BuildConvexCell({FPlane(1, 0, 0, 100), FPlane(-1, 0, 0, 100), FPlane(0, 1, 0, 100), FPlane(0, -1, 0, 100), FPlane(0, 0, -1, 0)}, Unbounded));
	FFreqVesselHydrostaticsGeometry Geometry;
	Geometry.bAnalyticalEnvelopeValid = true;
	Geometry.DeckLocalZCm = 500;
	Geometry.DisplacementCells.Add(TestBox(FVector(-1000, -200, 0), FVector(1000, 200, 500)));
	TestFalse(TEXT("Above-deck flooding stays explicitly unsupported"), FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, 501).bValid);
	TestFalse(TEXT("Dry hull has no invented waterplane"), FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, -1).bValid);
	TestFalse(TEXT("Non-finite water level is invalid"), FreqVesselHydrostatics::Evaluate(Geometry, FTransform::Identity, std::numeric_limits<double>::quiet_NaN()).bValid);
	TestFalse(TEXT("A scaled hull is not silently accepted as native geometry"), FreqVesselHydrostatics::Evaluate(Geometry, FTransform(FQuat::Identity, FVector::ZeroVector, FVector(2)), 100).bValid);
	return true;
}
#endif
