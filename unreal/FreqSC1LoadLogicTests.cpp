// Copyright FREQ Systems. All Rights Reserved.
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "FreqSC1LoadLogic.h"
#include "Misc/AutomationTest.h"
#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "FreqHarborScriptedCrane.h"
#include "FreqHarborScriptedTransferComponent.h"
#include "Misc/Paths.h"
#include "FrequencyHarborLoadedCargoBargeActor.h"
#include "FrequencyHarborEmptyBargeActor.h"
#include "Chaos/Convex.h"
#include "Chaos/Defines.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "FrequencyHarborAssetCatalog.h"
#include "Engine/StaticMesh.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Serialization/JsonSerializer.h"
#include "ProceduralMeshComponent.h"
#include "HAL/IConsoleManager.h"
#include "Tests/AutomationCommon.h"

// SC1 full-load regressions on real geometry: the production parcel hulls (the cargo barge's chip generator, mirrored
// as in FreqCargoSourceShapeTests) seated in the actual closed-bowl cavity, a full-scoop reference packed from that
// cargo, and the delivery/commit rules the controller applies before counting a transfer.
namespace FreqSC1LoadTests
{
	using namespace FreqSC1Load;

	/** Production parcel hull for cargo index Index: six-point outline, 0.94 shoulder at 0.72 h, offset 0.80 crown at h. */
	FParcelShape Chip(int32 Index)
	{
		static const FVector2D UnitPlans[2][6] = {
			{ FVector2D(-1.00, -0.55), FVector2D(-0.38, -1.00), FVector2D(0.72, -0.82),
			  FVector2D(1.00, 0.35), FVector2D(0.40, 1.00), FVector2D(-0.80, 0.62) },
			{ FVector2D(-0.92, -0.62), FVector2D(-0.20, -0.98), FVector2D(0.86, -0.70),
			  FVector2D(0.98, 0.52), FVector2D(0.18, 1.00), FVector2D(-1.00, 0.40) },
		};
		const FVector2D(&Plan)[6] = UnitPlans[Index % 2];
		const double HalfL = 0.85 * (70.0 + 2.0 * (Index % 5));
		const double HalfW = 0.85 * (52.0 + 2.0 * ((Index * 3) % 4));
		const double Height = 0.85 * (76.8 + 6.4 * ((Index * 5) % 4));
		const double LengthScale = 1.0 + 0.015 * double((Index * 7) % 5 - 2);
		const double WidthScale = 1.0 + 0.015 * double((Index * 11) % 5 - 2);
		const double CrownOffsetX = double((Index * 13) % 9 - 4), CrownOffsetY = double((Index * 7) % 7 - 3);
		TArray<FVector> Bottom, Shoulder, Crown, Points;
		for (const FVector2D& P : Plan)
		{
			const FVector2D O(P.X * HalfL * LengthScale, P.Y * HalfW * WidthScale);
			Bottom.Add(FVector(O.X, O.Y, 0.0));
			Shoulder.Add(FVector(O.X * 0.94, O.Y * 0.94, Height * 0.72));
			Crown.Add(FVector(O.X * 0.80 + CrownOffsetX, O.Y * 0.80 + CrownOffsetY, Height));
		}
		const FVector BottomCenter(0.0, 0.0, 0.0), CrownCenter(CrownOffsetX, CrownOffsetY, Height);
		double Volume = 0.0;
		auto Tri = [&Volume](const FVector& A, const FVector& B, const FVector& C) { Volume += FVector::DotProduct(A, FVector::CrossProduct(B, C)) / 6.0; };
		for (int32 I = 0; I < 6; ++I)
		{
			const int32 N = (I + 1) % 6;
			Tri(BottomCenter, Bottom[N], Bottom[I]);
			Tri(Bottom[I], Bottom[N], Shoulder[N]); Tri(Bottom[I], Shoulder[N], Shoulder[I]);
			Tri(Shoulder[I], Shoulder[N], Crown[N]); Tri(Shoulder[I], Crown[N], Crown[I]);
			Tri(CrownCenter, Crown[I], Crown[N]);
		}
		Points.Append(Bottom); Points.Append(Shoulder); Points.Append(Crown);
		FParcelShape S;
		FParcelShape::FromHullPoints(Points, FMath::Abs(Volume), S);
		return S;
	}

	TArray<FParcelShape> Cargo(int32 First, int32 Count)
	{
		TArray<FParcelShape> Out;
		for (int32 I = 0; I < Count; ++I) Out.Add(Chip(First + I));
		return Out;
	}

	FFullScoopReference Reference(const FBowl& Bowl, TArray<FSeat>* OutSeats = nullptr)
	{
		const TArray<FParcelShape> Shapes = Cargo(0, 64);
		TArray<int32> Order;
		PackingOrder(Shapes, Order);
		TArray<FSeat> Seats;
		FFullScoopReference Ref;
		PackBowl(Bowl, Shapes, Order, false, Seats, Ref.Reference);
		if (OutSeats) *OutSeats = Seats;
		return Ref;
	}

	/** Packed fixture for delivery/ledger tests only; it is not physical acquisition evidence. */
	bool PackedFixture(const FBowl& Bowl, int32 First, int32 MaxCount, FFill& OutFill, TArray<FName>& OutIds)
	{
		for (int32 N = MaxCount; N >= 1; --N)
		{
			const TArray<FParcelShape> Shapes = Cargo(First, N);
			TArray<int32> Order;
			PackingOrder(Shapes, Order);
			TArray<FSeat> Seats;
			if (PackBowl(Bowl, Shapes, Order, true, Seats, OutFill))
			{
				OutIds.Reset();
				for (int32 I = 0; I < N; ++I) OutIds.Add(FName(*FString::Printf(TEXT("BulkCargo_%d"), First + I)));
				return true;
			}
		}
		return false;
	}

	bool OutlinesOverlap(const TArray<FVector2D>& A, const TArray<FVector2D>& B)
	{
		for (const TArray<FVector2D>* Poly : { &A, &B })
			for (int32 K = 0; K < Poly->Num(); ++K)
			{
				const FVector2D E = (*Poly)[(K + 1) % Poly->Num()] - (*Poly)[K];
				const FVector2D Ax(-E.Y, E.X);
				double A0 = TNumericLimits<double>::Max(), A1 = -A0, B0 = A0, B1 = -A0;
				for (const FVector2D& P : A) { const double D = FVector2D::DotProduct(P, Ax); A0 = FMath::Min(A0, D); A1 = FMath::Max(A1, D); }
				for (const FVector2D& P : B) { const double D = FVector2D::DotProduct(P, Ax); B0 = FMath::Min(B0, D); B1 = FMath::Max(B1, D); }
				if (A1 <= B0 || B1 <= A0) return false;
			}
		return true;
	}

	TArray<FMemberState> Delivered(const TArray<FName>& Ids)
	{
		TArray<FMemberState> Out;
		for (int32 I = 0; I < Ids.Num(); ++I)
		{
			FMemberState S;
			S.Id = Ids[I]; S.bFound = true; S.bInsideHold = true; S.bResting = true;
			S.CapturedMassKg = S.MassKg = 400.0 + 7.0 * I;
			Out.Add(S);
		}
		return Out;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1PackerSeatsWithoutOverlapTest, "FREQ.SC1.FullScoop.PackerSeatsInsideBowlWithoutOverlap",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1PackerSeatsWithoutOverlapTest::RunTest(const FString&)
{
	using namespace FreqSC1LoadTests;
	const FBowl Bowl;
	TArray<FSeat> Seats;
	const FFullScoopReference Ref = Reference(Bowl, &Seats);
	TestTrue(TEXT("The reference seats original parcels"), Ref.IsValid() && Seats.Num() == Ref.Reference.Seated);
	for (int32 A = 0; A < Seats.Num(); ++A)
	{
		const FSeat& S = Seats[A];
		TestTrue(*FString::Printf(TEXT("Seat %d top under the working rim"), A), S.Top <= Bowl.WorkingRimTop + 1e-6);
		for (const FVector2D& P : S.Outline)
		{
			TestTrue(*FString::Printf(TEXT("Seat %d inside the end plates"), A), FMath::Abs(P.Y) <= Bowl.HalfV + 1e-6);
			TestTrue(*FString::Printf(TEXT("Seat %d above the shell"), A), S.Base >= Bowl.FloorZ(FMath::Min(Bowl.Radius, FMath::Abs(P.X))) - 1e-6);
			if (S.Top > 0.0) TestTrue(*FString::Printf(TEXT("Seat %d inside the shells at its top"), A), P.X * P.X + S.Top * S.Top <= Bowl.Radius * Bowl.Radius + 1e-3);
		}
		for (int32 B = A + 1; B < Seats.Num(); ++B)
		{
			const FSeat& T = Seats[B];
			const bool bZ = FMath::Min(S.Top, T.Top) - FMath::Max(S.Base, T.Base) > 1e-3;
			TestFalse(*FString::Printf(TEXT("Seats %d and %d do not overlap"), A, B), bZ && OutlinesOverlap(S.Outline, T.Outline));
		}
	}
	// One layer of eight (the earlier load) fills a small fraction of the cavity the reference fills.
	FFill Layer; TArray<FName> Ids;
	PackedFixture(Bowl, 0, 8, Layer, Ids);
	TestTrue(TEXT("The reference fills the bowl far beyond a single layer"), Ref.Reference.BulkFill > 1.8 * Layer.BulkFill && Ref.Reference.RimCover > Layer.RimCover);
	AddInfo(FString::Printf(TEXT("Full-scoop reference: %s"), *Ref.ToString()));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1ShortLoadRejectedTest, "FREQ.SC1.FullScoop.ShortLoadRejectedBeforeLift",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1ShortLoadRejectedTest::RunTest(const FString&)
{
	using namespace FreqSC1LoadTests;
	const FBowl Bowl;
	const FFullScoopReference Ref = Reference(Bowl);
	FFill Short; TArray<FName> Ids;
	TestTrue(TEXT("A one-layer load seats"), PackedFixture(Bowl, 0, 8, Short, Ids));
	FString Why;
	TestFalse(TEXT("A one-layer load is not a full scoop"), Qualifies(Ref, Short, &Why));
	TestFalse(TEXT("The rejection names the shortfall"), Why.IsEmpty());
	FFill Half;
	TestTrue(TEXT("A half load seats"), PackedFixture(Bowl, 0, FMath::Max(1, Ref.Reference.Seated / 2), Half, Ids));
	TestFalse(TEXT("A half load is not a full scoop"), Qualifies(Ref, Half));
	FFill Unseated = Half;
	Unseated.Requested = Unseated.Seated + 1;
	TestFalse(TEXT("A load with a parcel that does not fit in the bowl never qualifies"), Qualifies(Ref, Unseated));
	FFill Full;
	TestTrue(TEXT("A full live load seats completely"), PackedFixture(Bowl, 64, Ref.Reference.Seated + 4, Full, Ids));
	TestTrue(*FString::Printf(TEXT("A full live load qualifies (%s)"), *Full.ToString()), Qualifies(Ref, Full, &Why));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1LostMemberInvalidatesTest, "FREQ.SC1.Delivery.LostMemberInvalidatesAttempt",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1LostMemberInvalidatesTest::RunTest(const FString&)
{
	using namespace FreqSC1LoadTests;
	const FBowl Bowl;
	const FFullScoopReference Ref = Reference(Bowl);
	FFill Full; TArray<FName> Ids;
	TestTrue(TEXT("A full live load seats"), PackedFixture(Bowl, 64, Ref.Reference.Seated + 4, Full, Ids));
	TArray<FMemberState> Obs = Delivered(Ids);
	Obs[Obs.Num() / 2].bFound = false;
	FString Why;
	TestEqual(TEXT("One lost member fails the delivery"), int32(ReconcileDelivery(Ids, Obs, &Why)), int32(EDelivery::MemberLost));
	TArray<FMemberState> Fewer = Delivered(Ids);
	Fewer.RemoveAt(0);
	TestEqual(TEXT("A member missing from the observation fails the delivery"), int32(ReconcileDelivery(Ids, Fewer)), int32(EDelivery::MemberLost));
	FCommitLedger Ledger(12);
	TestFalse(TEXT("A lost-member attempt never commits"), Ledger.Commit(FName(TEXT("T01")), Qualifies(Ref, Full), ReconcileDelivery(Ids, Obs)));
	TestEqual(TEXT("Nothing counted"), Ledger.Count(), 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1PartialReleaseTest, "FREQ.SC1.Delivery.PartialReleaseCannotCommit",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1PartialReleaseTest::RunTest(const FString&)
{
	using namespace FreqSC1LoadTests;
	const FBowl Bowl;
	const FFullScoopReference Ref = Reference(Bowl);
	FFill Full; TArray<FName> Ids;
	TestTrue(TEXT("A full live load seats"), PackedFixture(Bowl, 64, Ref.Reference.Seated + 4, Full, Ids));
	const bool bFull = Qualifies(Ref, Full);
	FCommitLedger Ledger(12);
	TArray<FMemberState> Carried = Delivered(Ids); Carried.Last().bStillCarried = true;
	TestEqual(TEXT("A member left on the claw"), int32(ReconcileDelivery(Ids, Carried)), int32(EDelivery::StillCarried));
	TArray<FMemberState> Coaming = Delivered(Ids); Coaming[1].bInsideHold = false;
	TestEqual(TEXT("A member on the coaming"), int32(ReconcileDelivery(Ids, Coaming)), int32(EDelivery::OutsideHold));
	TArray<FMemberState> Moving = Delivered(Ids); Moving[2].bResting = false;
	TestEqual(TEXT("A member still moving"), int32(ReconcileDelivery(Ids, Moving)), int32(EDelivery::NotResting));
	TArray<FMemberState> Mass = Delivered(Ids); Mass[3].MassKg += 25.0;
	TestEqual(TEXT("A member whose mass changed"), int32(ReconcileDelivery(Ids, Mass)), int32(EDelivery::MassMismatch));
	for (const TArray<FMemberState>* Obs : { &Carried, &Coaming, &Moving, &Mass })
		TestFalse(TEXT("A partial delivery never commits"), Ledger.Commit(FName(TEXT("T02")), bFull, ReconcileDelivery(Ids, *Obs)));
	TestEqual(TEXT("Nothing counted"), Ledger.Count(), 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1CompleteCommitsOnceTest, "FREQ.SC1.Delivery.CompleteDeliveryCommitsOnce",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1CompleteCommitsOnceTest::RunTest(const FString&)
{
	using namespace FreqSC1LoadTests;
	const FBowl Bowl;
	const FFullScoopReference Ref = Reference(Bowl);
	FFill Full; TArray<FName> Ids;
	TestTrue(TEXT("A full live load seats"), PackedFixture(Bowl, 64, Ref.Reference.Seated + 4, Full, Ids));
	const TArray<FMemberState> Obs = Delivered(Ids);
	FCommitLedger Ledger(12);
	TestTrue(TEXT("A full, completely delivered load commits"), Ledger.Commit(FName(TEXT("T03")), Qualifies(Ref, Full), ReconcileDelivery(Ids, Obs)));
	TestFalse(TEXT("The same transfer never commits twice"), Ledger.Commit(FName(TEXT("T03")), Qualifies(Ref, Full), ReconcileDelivery(Ids, Obs)));
	FFill Short; TArray<FName> ShortIds;
	PackedFixture(Bowl, 200, 8, Short, ShortIds);
	TestFalse(TEXT("A completely delivered short load does not commit"), Ledger.Commit(FName(TEXT("T04")), Qualifies(Ref, Short), ReconcileDelivery(ShortIds, Delivered(ShortIds))));
	TestEqual(TEXT("One transfer counted"), Ledger.Count(), 1);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1TwelveUniqueTest, "FREQ.SC1.Sequence.TwelveUniqueFullTransfersComplete",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1TwelveUniqueTest::RunTest(const FString&)
{
	using namespace FreqSC1LoadTests;
	const FBowl Bowl;
	const FFullScoopReference Ref = Reference(Bowl);
	FCommitLedger Ledger(12);
	for (int32 T = 1; T <= 12; ++T)
	{
		const FName Id(*FString::Printf(TEXT("T%02d"), T));
		FFill Full; TArray<FName> Ids;
		TestTrue(*FString::Printf(TEXT("%s full load seats"), *Id.ToString()), PackedFixture(Bowl, 64 * T, Ref.Reference.Seated + 4, Full, Ids));
		TestTrue(*FString::Printf(TEXT("%s load qualifies (%s)"), *Id.ToString(), *Full.ToString()), Qualifies(Ref, Full));
		if (T == 5)
		{
			TArray<FMemberState> Lost = Delivered(Ids); Lost[0].bFound = false;
			TestFalse(TEXT("A failed attempt does not count"), Ledger.Commit(Id, true, ReconcileDelivery(Ids, Lost)));
		}
		if (T == 11) TestFalse(TEXT("Eleven transfers do not complete the sequence"), Ledger.IsComplete());
		TestTrue(*FString::Printf(TEXT("%s commits"), *Id.ToString()), Ledger.Commit(Id, Qualifies(Ref, Full), ReconcileDelivery(Ids, Delivered(Ids))));
		if (T == 3) TestFalse(TEXT("A repeated transfer does not count"), Ledger.Commit(Id, true, EDelivery::Complete));
	}
	TestEqual(TEXT("Twelve distinct transfers counted"), Ledger.Count(), 12);
	TestTrue(TEXT("The sequence is complete"), Ledger.IsComplete());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSC1ObservedHull, "FREQUENCY.SC1.Acquisition.WholeCookedHullRequired", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FSC1ObservedHull::RunTest(const FString&)
{
	using namespace FreqSC1Load;
	FBowl Bowl; FObservedHull H; H.SolidCm3=8000;
	for (double X : {-10.,10.}) for (double Y : {-10.,10.}) for (double Z : {-210.,-190.}) H.Points.Add(FVector(X,Y,Z));
	TestTrue(TEXT("whole body within cavity"),HullInsideBowl(Bowl,H));
	FBowl PanelBowl=Bowl; PanelBowl.Radius=260.; PanelBowl.CollisionPanelDegrees=4.;
	FObservedHull PanelFixture; PanelFixture.SolidCm3=1;
	PanelFixture.Points={FVector(-.1,-.1,-260.1),FVector(.1,-.1,-260.1),FVector(0,.1,-260.1),FVector(0,0,-259.0)};
	TestTrue(TEXT("actual tangent-panel cavity includes its physical low face"),HullInsideBowl(PanelBowl,PanelFixture));
	PanelFixture.Points[0].Z=-261.0;
	TestFalse(TEXT("a point through the real panel still fails"),HullInsideBowl(PanelBowl,PanelFixture));
	H.Points[0].Y=200;
	TestFalse(TEXT("center inside does not permit a corner through an end plate"),HullInsideBowl(Bowl,H));
	H.Points[0]=FVector(0,0,-300);
	TestFalse(TEXT("point below shell fails"),HullInsideBowl(Bowl,H));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSC1HiddenVoid, "FREQUENCY.SC1.Acquisition.TopLayerCannotHideEmptyBowl", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FSC1HiddenVoid::RunTest(const FString&)
{
	using namespace FreqSC1Load;
	FBowl Bowl; FObservedHull H; H.SolidCm3=160.*120.*20.;
	for (double X : {-80.,80.}) for (double Y : {-60.,60.}) for (double Z : {-30.,-10.}) H.Points.Add(FVector(X,Y,Z));
	const FFill F=MeasureObservedLoad(Bowl,{H});
	TestEqual(TEXT("lower cavity is empty beneath hovering top layer"),F.LowerOccupancy,0.0);
	TestEqual(TEXT("middle cavity is empty beneath hovering top layer"),F.MiddleOccupancy,0.0);
	TestTrue(TEXT("top layer has a visible surface and actual volume"),F.RimCover>0 && F.SolidM3>0);
	FFullScoopReference R; R.Reference=F; R.Reference.LowerOccupancy=.2; R.Reference.MiddleOccupancy=.2;
	TestTrue(TEXT("surface-only criteria would incorrectly pass"),Qualifies(R,F));
	TestFalse(TEXT("production observed-load gate rejects hidden void"),QualifiesObserved(R,F));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSC1DuplicateIdentity, "FREQUENCY.SC1.Delivery.DuplicateCannotReplaceMissingOriginal", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FSC1DuplicateIdentity::RunTest(const FString&)
{
	using namespace FreqSC1Load;
	TArray<FName> Ids={FName(TEXT("originalA")),FName(TEXT("originalB"))};
	auto Observed=FreqSC1LoadTests::Delivered(Ids); Observed[1]=Observed[0];
	TestTrue(TEXT("duplicated observed member cannot satisfy complete delivery"),ReconcileDelivery(Ids,Observed)!=EDelivery::Complete);
	return true;
}



IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1ConjunctiveSupplyTest,
    "FREQUENCY.SC1.Acquisition.SupplyCannotTradeBulkForMissingRim", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1ConjunctiveSupplyTest::RunTest(const FString&)
{
    using namespace FreqSC1Load;
    FFullScoopReference Ref;
    Ref.Reference.Seated=Ref.Reference.Requested=1; Ref.Reference.CavityM3=20.; Ref.Reference.SolidM3=10.;
    Ref.Reference.BulkFill=Ref.Reference.RimCover=1.;
    Ref.Reference.LowerOccupancy=Ref.Reference.MiddleOccupancy=.4;
    FFill Shallow=Ref.Reference; Shallow.BulkFill=.98; Shallow.RimCover=.60;
    FFill Balanced=Ref.Reference; Balanced.BulkFill=.85; Balanced.RimCover=.70;
    FFill Skin=Ref.Reference; Skin.BulkFill=.99; Skin.RimCover=.90; Skin.LowerOccupancy=Skin.MiddleOccupancy=.01;
    TestFalse(TEXT("Bulk-rich source is still below the independent rim requirement"),QualifiesObserved(Ref,Shallow));
    TestTrue(TEXT("Balanced source satisfies every unchanged independent fill requirement"),QualifiesObserved(Ref,Balanced));
    TestFalse(TEXT("An upper skin cannot replace lower and middle material"),QualifiesObserved(Ref,Skin));
    TestTrue(TEXT("Production pickup ranking cannot trade extra bulk or cheap obstruction for a missing rim"),
        PreferEstimatedSourceSupply(Ref,Balanced,-100.,Shallow,100.));
    TestTrue(TEXT("Production pickup ranking cannot prefer a skin above empty interior"),
        PreferEstimatedSourceSupply(Ref,Balanced,0.,Skin,0.));
    TestTrue(TEXT("Obstruction cost breaks a true supply-quality tie only"),
        PreferEstimatedSourceSupply(Ref,Balanced,1.,Balanced,0.));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1WholeHoldSelectionTest,
    "FREQUENCY.SC1.Acquisition.WholeHoldUpperSupplyBeforePickup", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1WholeHoldSelectionTest::RunTest(const FString&)
{
    // Break caught: a nonempty but shallow planned neighbourhood suppresses the
    // search of unchanged source material elsewhere in the same actual hold.
    // This is selection evidence only, never a physically qualified acquisition.
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld(); World->bShouldSimulatePhysics=true;
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source);
    auto& Row=Catalog->Rows.AddDefaulted_GetRef(); Row.RoleId=TEXT("loaded_cargo_barge");
    Row.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath);
    if (Row.MeshSoft.IsNull()) { AddError(TEXT("Authored source hull unavailable")); return false; }
    Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Failure;
    if (!Source->EnsureCargoBedReady(&Failure)) { AddError(Failure); return false; }
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) { TestWorld.ForwardErrorMessages(this); return false; }
    // Settle the production bed, without moving/repacking/resizing any original.
    for (int32 I=0;I<90;++I) if (!TestWorld.TickTestWorld(1.f/15.f)) return false;
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source;
    if (!Controller->LoadPlan(Failure) || !Controller->ComputeFullScoopReference()) { AddError(Failure); return false; }
    const auto Units=Source->GetCargoUnits();
    TArray<FTransform> Before; TArray<float> Masses;
    for (UPrimitiveComponent* Body:Units) { Before.Add(Body->GetComponentTransform()); Masses.Add(Body->GetMass()); }
    UFreqHarborScriptedTransferComponent::FBite Bite;
    const bool bSelected=Controller->ComputeBite(Controller->Plan[0],Bite,Failure);
    TestTrue(TEXT("Production picker finds an original-material footprint"),bSelected);
    if (!bSelected) { AddError(Failure); return false; }
    AddInfo(FString::Printf(TEXT("Whole-hold selection: centre=%s yaw=%.3f bulk=%.6f rim=%.6f min_actual_rim=%.6f originals=%d"),
        *Bite.Centre.ToString(),Bite.YawDeg,Bite.PredictedBulkFill,Bite.PredictedRimCover,Controller->FullRef.MinRimCover(),Units.Num()));
    // The unchanged authored bed has upper supply near its centre; the planned
    // end neighbourhood has bulk volume but almost no supply at the working rim.
    TestTrue(TEXT("A shallow nonempty local list cannot hide usable upper supply in the same hold"),Bite.PredictedRimCover>=0.31);
    TestEqual(TEXT("Selection does not add or delete originals"),Source->GetCargoUnits().Num(),Units.Num());
    for (int32 I=0;I<Units.Num();++I)
    {
        TestTrue(TEXT("Selection cannot move an original into the bowl"),Units[I]->GetComponentTransform().Equals(Before[I],0.));
        TestEqual(TEXT("Selection preserves original mass"),Units[I]->GetMass(),Masses[I]);
        TestTrue(TEXT("Selection keeps source physics, gravity and blocking"),Units[I]->IsSimulatingPhysics() && Units[I]->IsGravityEnabled()
            && Units[I]->GetCollisionEnabled()==ECollisionEnabled::QueryAndPhysics);
    }
    TestTrue(TEXT("Selection cannot pre-qualify or retain a load"),!Bite.bQualified && Controller->Active.IsEmpty() && !Controller->bCaptureComplete);
    TestEqual(TEXT("Selection cannot count a transfer"),Controller->GetCompletedTransfers(),0);
    return true;
}

// Option D authoring input (user decision 2026-10-27): where in the source hold can the grab take a pickup? Every 30 cm
// barge-local point and every heading the production search tries (each plan entry's claw yaw with its turns) is tested
// exactly as ComputeBite does: the open jaw footprint inside the hold, and both the floor-level pick pose and the carry
// pose solvable. Writes Saved/Tests/SourceReachBand.csv (or -FreqReachOut=) and logs the band. No cargo is moved.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1ReachBandAuthor,
    "FREQUENCY.Authoring.SourceReachBand", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1ReachBandAuthor::RunTest(const FString&)
{
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld();
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source);
    auto& Row=Catalog->Rows.AddDefaulted_GetRef(); Row.RoleId=TEXT("loaded_cargo_barge");
    Row.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath);
    if (Row.MeshSoft.IsNull()) { AddError(TEXT("Authored source hull unavailable")); return false; }
    Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Failure;
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source;
    if (!Controller->LoadPlan(Failure)) { AddError(Failure); return false; }
    TArray<double> Yaws;
    for (const auto& Entry:Controller->Plan)
        for (double Turn:{-45.,-30.,-15.,0.,15.,30.,45.,90.}) Yaws.AddUnique(FRotator::NormalizeAxis(Entry.ClawYawDeg+Turn));
    Yaws.Sort();
    const FTransform Hull=Source->GetHullTransform();
    const double ClosedHinge=AFreqHarborScriptedCraneActor::ScoopAnchorZ(Controller->SourceFloorTopZ(),0.)+AFreqHarborScriptedCraneActor::AnchorBelowHinge();
    const double LowAnchorZ=ClosedHinge-AFreqHarborScriptedCraneActor::SourceExtractionRiseCm-AFreqHarborScriptedCraneActor::AnchorBelowHinge();
    const double HalfL=FreqOpenHopperBarge::HoldLengthCm*.5, HalfW=FreqOpenHopperBarge::HoldWidthCm*.5;
    FString Csv=TEXT("local_x,local_y,world_x,world_y,reachable_yaws,yaws\n");
    int32 Cells=0, Reachable=0;
    TMap<int32,FVector2D> RowSpan;   // local y (cm) -> reachable local x range
    for (double LX=-HalfL;LX<=HalfL;LX+=30.) for (double LY=-HalfW;LY<=HalfW;LY+=30.)
    {
        ++Cells;
        const FVector W=Hull.TransformPosition(FVector(LX,LY,0.));
        const FVector2D Centre(W.X,W.Y);
        FString List; int32 Count=0;
        for (double Yaw:Yaws)
        {
            if (!Controller->BitePlacementInHold(Centre,Yaw)) continue;
            AFreqHarborScriptedCraneActor::FPose Hint=Crane->GetPose(), Solved;
            Hint.ClawYawDeg=Yaw; Hint.JawDeg=Controller->JawOpen;
            if (!Crane->SolveAnchorPose(FVector(W.X,W.Y,LowAnchorZ),Hint,Solved)
                || !Crane->SolveAnchorPose(FVector(W.X,W.Y,Controller->CarryAnchorZ),Hint,Solved)) continue;
            ++Count; List+=FString::Printf(TEXT("%s%.0f"),List.IsEmpty()?TEXT(""):TEXT(" "),Yaw);
        }
        if (Count>0)
        {
            ++Reachable;
            FVector2D& Span=RowSpan.FindOrAdd(FMath::RoundToInt(LY),FVector2D(TNumericLimits<double>::Max(),-TNumericLimits<double>::Max()));
            Span.X=FMath::Min(Span.X,LX); Span.Y=FMath::Max(Span.Y,LX);
        }
        Csv+=FString::Printf(TEXT("%.0f,%.0f,%.1f,%.1f,%d,%s\n"),LX,LY,W.X,W.Y,Count,*List);
    }
    FString Path=FPaths::ProjectSavedDir()/TEXT("Tests/SourceReachBand.csv");
    FParse::Value(FCommandLine::Get(),TEXT("FreqReachOut="),Path);
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path),true);
    TestTrue(TEXT("Write the reach band"),FFileHelper::SaveStringToFile(Csv,*Path));
    RowSpan.KeySort([](int32 A,int32 B){ return A<B; });
    for (const auto& Pair:RowSpan)
        UE_LOG(LogTemp,Display,TEXT("FREQ reach band row: local_y=%d local_x=[%.0f, %.0f]"),Pair.Key,Pair.Value.X,Pair.Value.Y);
    UE_LOG(LogTemp,Display,TEXT("FREQ reach band: cells=%d reachable=%d (%.1f m2 of %.1f m2) yaws=%d low_anchor_z=%.1f carry_anchor_z=%.1f output=%s"),
        Cells,Reachable,Reachable*.09,Cells*.09,Yaws.Num(),LowAnchorZ,Controller->CarryAnchorZ,*Path);
    TestTrue(TEXT("The grab reaches some of the source hold"),Reachable>0);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1JawContactFixture,
    "FREQUENCY.SC1.Physics.JawClosureContact", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1JawContactFixture::RunTest(const FString& Parameters)
{
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    using namespace FreqSC1Load;
    // Real source owner: its original cooked hulls, physics, material, authored bed and native slab.
    // Only the production grab moves. No cargo transform, velocity, sleep or capture commands follow BeginPlay.
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld(); World->bShouldSimulatePhysics=true;
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source);
    auto& SourceRow=Catalog->Rows.AddDefaulted_GetRef(); SourceRow.RoleId=TEXT("loaded_cargo_barge");
    SourceRow.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath);
    if (SourceRow.MeshSoft.IsNull()) { AddError(TEXT("Authored source hull unavailable")); return false; }
    Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Failure;
    if (!Source->EnsureCargoBedReady(&Failure)) { AddError(Failure); return false; }
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) { TestWorld.ForwardErrorMessages(this); return false; }
    const double FloorZ=Source->GetHoldFloorCollision()->Bounds.GetBox().Max.Z;
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source;
    if (!Controller->LoadPlan(Failure) || !Controller->ComputeFullScoopReference()) { AddError(Failure); return false; }
    Controller->CurrentEntry=0;
    Controller->CurrentRecordIndex=Controller->Records.AddDefaulted();
    Controller->Records.Last().TransferId=Controller->Plan[0].TransferId;
    Controller->Records.Last().AttemptIndex=1;
    Controller->Attempts.Add(Controller->Plan[0].TransferId,1);
    Controller->CurrentBite.Centre=FVector2D(-1740,500); Controller->CurrentBite.OpenFloorZ=FloorZ;
    Controller->LedgerPath=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("FreqScriptedCrane/isolated-acquisition-test"));
    Controller->SetState(EScriptedTransferState::SelectingLoad);
    FVector Above(-1740,500,1150);
    double DiagnosticHinge=0.; FParse::Value(FCommandLine::Get(),TEXT("SC1FixtureHinge="),DiagnosticHinge);
    FVector Pick(-1740,500,DiagnosticHinge>0.?DiagnosticHinge-27.:AFreqHarborScriptedCraneActor::ScoopAnchorZ(FloorZ,66));
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=66; Hint.ClawYawDeg=0;
    const auto SetPose=[&](const FVector& Anchor,double Jaw)
    {
        Hint.JawDeg=Jaw;
        if (!Crane->SolveAnchorPose(Anchor,Hint,Pose)) return false;
        Crane->ApplyPose(Pose); return true;
    };
    SetPose(Above,66); Crane->SetJawCollision(true);
    constexpr float Dt=1.f/15.f;
    for (int I=0;I<90;++I) if (!TestWorld.TickTestWorld(Dt)) return false;
    const auto FloorDepth=[&](UPrimitiveComponent* Body)
    {
        const auto* Floor=Source->GetHoldFloorCollision();
        const FTransform FloorPose=Floor->GetComponentTransform();
        const FVector Point=FloorPose.TransformPosition(FVector(0,0,Floor->GetStaticMesh()->GetBoundingBox().Max.Z));
        const FVector Normal=FloorPose.GetUnitAxis(EAxis::Z);
        double Depth=0.;
        if (const UBodySetup* Setup=Body->GetBodySetup())
            for (const FKConvexElem& Hull:Setup->AggGeom.ConvexElems)
                for (const FVector& V:Hull.VertexData)
                    Depth=FMath::Max(Depth,-FVector::DotProduct(Body->GetComponentTransform().TransformPosition(Hull.GetTransform().TransformPosition(V))-Point,Normal));
        return Depth;
    };
    double InitialDepth=0.; FName InitialDeepest; int32 InitialOver=0;
    for (UPrimitiveComponent* Body:Source->GetCargoUnits())
    {
        const double Depth=FloorDepth(Body); InitialOver+=Depth>1.25;
        if (Depth>InitialDepth) { InitialDepth=Depth; InitialDeepest=Body->GetFName(); }
    }
    AddInfo(FString::Printf(TEXT("Before jaw contact at15Hz: floor_depth_max_cm=%.4f deepest=%s count_above1.25cm=%d"),InitialDepth,*InitialDeepest.ToString(),InitialOver));
    TestEqual(TEXT("Originals start above the fixed floor before acquisition at15Hz"),InitialOver,0);
    if (!Controller->ComputeBite(Controller->Plan[0],Controller->CurrentBite,Failure)) { AddError(Failure); return false; }
    Pick.X=Controller->CurrentBite.Centre.X; Pick.Y=Controller->CurrentBite.Centre.Y;
    if (DiagnosticHinge<=0.) Pick.Z=Controller->CurrentBite.HingeZ-Crane->AnchorBelowHinge();
    TestTrue(TEXT("Open entry does not descend below the pre-extraction closed cutting height"),
        Pick.Z>=Crane->ScoopAnchorZ(FloorZ,0.)-Crane->SourceExtractionRiseCm-.001);
    Above.X=Pick.X; Above.Y=Pick.Y; Hint.ClawYawDeg=Controller->CurrentBite.YawDeg;
    SetPose(Above,66);
    AddInfo(FString::Printf(TEXT("Production selected bite: x=%.3f y=%.3f yaw=%.3f predicted_material=%.3f score=%.3f"),
        Pick.X,Pick.Y,Hint.ClawYawDeg,Controller->CurrentBite.Fill.SolidM3,Controller->CurrentBite.SelectionScore));
    TArray<double> SurfaceHeights;
    for (UPrimitiveComponent* B:Source->GetCargoUnits())
        if (FMath::Abs(B->Bounds.Origin.X-Pick.X)<240. && FMath::Abs(B->Bounds.Origin.Y-Pick.Y)<145.) SurfaceHeights.Add(B->Bounds.GetBox().Max.Z);
    SurfaceHeights.Sort();
    if (!SurfaceHeights.IsEmpty()) AddInfo(FString::Printf(TEXT("Settled bite surface: bodies=%d low=%.3f median=%.3f p80=%.3f high=%.3f"),SurfaceHeights.Num(),SurfaceHeights[0],SurfaceHeights[SurfaceHeights.Num()/2],SurfaceHeights[FMath::FloorToInt(.8*(SurfaceHeights.Num()-1))],SurfaceHeights.Last()));
    Controller->SetAcquisitionCCD(true);
    FString Trace=TEXT("frame,jaw,hinge_z,body,x,y,z,speed,awake,deepest_cm,collider\n"); int32 TraceFrame=0;
    TSet<FName> FloorIntrusions;
    TArray<UBoxComponent*> Boxes; Crane->GetComponents(Boxes);
    const auto TraceBodies=[&]()
    {
        ++TraceFrame;
        for (UPrimitiveComponent* B:Source->GetCargoUnits())
        {
            const double SourceDepth=FloorDepth(B);
            if (SourceDepth>1.25 && !FloorIntrusions.Contains(B->GetFName()))
            {
                FloorIntrusions.Add(B->GetFName());
                if (FloorIntrusions.Num()<=8)
                    AddInfo(FString::Printf(TEXT("First acquisition floor intrusion: frame=%d jaw=%.4f anchor_z=%.4f body=%s depth_cm=%.4f pos=%s velocity=%s"),
                        TraceFrame,Crane->GetPose().JawDeg,Crane->AnchorForPose(Crane->GetPose()).Z,*B->GetName(),SourceDepth,*B->GetComponentLocation().ToString(),*B->GetPhysicsLinearVelocity().ToString()));
            }
            if (B->GetFName()!=TEXT("BulkCargo_042") && B->GetFName()!=TEXT("BulkCargo_261")) continue;
            double Depth=0.; FString Part;
            for (UBoxComponent* Box:Boxes)
            {
                if (!Box->GetName().StartsWith(TEXT("Jaw"))) continue;
                FMTDResult M;
                if (B->GetBodyInstance()->OverlapTest(Box->GetComponentLocation(),Box->GetComponentQuat(),Box->GetCollisionShape(),&M) && M.Distance>Depth) { Depth=M.Distance; Part=Box->GetName(); }
            }
            const FVector P=B->GetComponentLocation();
            Trace+=FString::Printf(TEXT("%d,%.4f,%.4f,%s,%.4f,%.4f,%.4f,%.4f,%d,%.4f,%s\n"),TraceFrame,Crane->GetPose().JawDeg,Crane->AnchorForPose(Crane->GetPose()).Z+27.,*B->GetName(),P.X,P.Y,P.Z,B->GetPhysicsLinearVelocity().Size(),B->IsAnyRigidBodyAwake(),Depth,*Part);
        }
    };

    double ContactAnchorZ=Pick.Z;
    for (int I=1;I<=900;++I)
    {
        const double T=FMath::Min(I/90.,1.); FVector Goal=FMath::Lerp(Above,Pick,T*T*(3.-2.*T));
        Goal.Z=Controller->LimitSourceDescent(Goal.Z,Dt); SetPose(Goal,66);
        if (!TestWorld.TickTestWorld(Dt)) return false; TraceBodies();
        ContactAnchorZ=Crane->AnchorForPose(Crane->GetPose()).Z;
        if (FMath::Abs(ContactAnchorZ-Pick.Z)<.1 || Controller->HasMeasuredBiteContact(Dt)) break;
    }
    TestTrue(TEXT("Open cutting lips reach measured floor clearance before closing"),FMath::Abs(ContactAnchorZ-Pick.Z)<.1);
    AddInfo(TEXT("Native source contact: ")+Crane->DescribeJawPhysics());
    Controller->OnSegmentsComplete();
    for (int I=0;I<1800 && !Controller->bCaptureComplete;++I)
    {
        if (!TestWorld.TickTestWorld(Dt)) return false;
        Controller->StateSeconds+=Dt;
        Controller->PlayFixedPoseSegment(Dt);
        TraceBodies();
        if (Controller->State==EScriptedTransferState::RejectingLoad || Controller->State==EScriptedTransferState::RecoverableFault) break;
    }
    AddInfo(TEXT("Production acquisition path result: ")+Controller->DescribeStatus());
    TestTrue(TEXT("Actual production closure, separation and full-load gates reach physical capture"),Controller->bCaptureComplete);
    int32 UnresolvedFloorIntrusions=0,FloorStableFrames=0;
    for (int I=0;I<150;++I)
    {
        if (!TestWorld.TickTestWorld(Dt)) return false;
        UnresolvedFloorIntrusions=0;
        for (UPrimitiveComponent* Body:Source->GetCargoUnits()) UnresolvedFloorIntrusions+=FloorDepth(Body)>1.25;
        FloorStableFrames=UnresolvedFloorIntrusions==0?FloorStableFrames+1:0;
        if (FloorStableFrames>=15) break;
    }
    AddInfo(FString::Printf(TEXT("Original-floor geometry after production separation: transient_contacts=%d unresolved_depth_above1.25cm=%d"),FloorIntrusions.Num(),UnresolvedFloorIntrusions));
    int32 FloorDetails=0;
    for (UPrimitiveComponent* Body:Source->GetCargoUnits()) if (FloorDepth(Body)>1.25 && FloorDetails++<8)
        AddInfo(FString::Printf(TEXT("Unresolved source support: body=%s cooked_depth_cm=%.4f speed=%.4f spin=%.4f pos=%s"),
            *Body->GetName(),FloorDepth(Body),Body->GetPhysicsLinearVelocity().Size(),Body->GetPhysicsAngularVelocityInDegrees().Size(),*Body->GetComponentLocation().ToString()));
    TestEqual(TEXT("Source originals are supported above the fixed floor after separation"),UnresolvedFloorIntrusions,0);
    FString TracePath; if (FParse::Value(FCommandLine::Get(),TEXT("SC1TracePath="),TracePath)) FFileHelper::SaveStringToFile(Trace,*TracePath);
    AddInfo(TEXT("Native closed pickup: ")+Crane->DescribeJawPhysics());
    const FVector Hinge=Crane->AnchorForPose(Crane->GetPose())+FVector(0,0,27);
    const FTransform BowlFrame(FRotator(0,Crane->GetPose().ClawYawDeg,0),Hinge);
    // The head underside is not a full-width ceiling. Use its measured top
    // beside the central hardware; IntersectsGrabSolids below still rejects
    // actual head, hinge, and jaw material, as the head-freeboard fixture proves.
    FBowl B; B.Radius=260; B.HalfV=162; B.CollisionPanelDegrees=4;
    B.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;
    B.EndPlateOuterHalfV=167; B.CuttingFaceHalfU=110; B.CuttingTipDrop=267.; B.EndPlateBevelU=20;
    TArray<FObservedHull> Contained; int32 Crossing=0,Hardware=0; FString First;
    for (UPrimitiveComponent* Body : Source->GetCargoUnits())
    {
        if (FVector::DistSquared2D(Body->Bounds.Origin,Hinge)>600.*600.) continue;
        FObservedHull H;
        const UBodySetup* Setup=Body->GetBodySetup(); H.SolidCm3=Setup->AggGeom.GetScaledVolume(FVector::OneVector);
        int32 Inside=0; FBox Bounds(ForceInit);
        for (const FKConvexElem& E : Setup->AggGeom.ConvexElems)
            for (const FVector& V : E.VertexData)
            {
                const FVector P=BowlFrame.InverseTransformPosition(Body->GetComponentTransform().TransformPosition(E.GetTransform().TransformPosition(V)));
                H.Points.Add(P); Bounds+=P;
                if (FMath::Abs(P.X)<B.Radius && FMath::Abs(P.Y)<B.HalfV && P.Z<B.WorkingRimTop && P.Z>B.FloorZ(P.X)) ++Inside;
            }
        if (HullInsideBowl(B,H)) { Contained.Add(H); if (Crane->IntersectsGrabSolids(Body)) { ++Hardware; AddInfo(TEXT("Hardware: ")+Body->GetName()); } }
        else if (Inside>0)
        {
            ++Crossing;
            double Radial=-1.e9; for (const FVector& P:H.Points) Radial=FMath::Max(Radial,FMath::Sqrt(P.X*P.X+FMath::Min(P.Z,0.)*FMath::Min(P.Z,0.))-260.);
            AddInfo(FString::Printf(TEXT("Crossing %s radial=%.4f end=%.4f rim=%.4f speed=%.3f"),*Body->GetName(),Radial,FMath::Max(FMath::Abs(Bounds.Min.Y),FMath::Abs(Bounds.Max.Y))-162.,Bounds.Max.Z-20.,Body->GetPhysicsLinearVelocity().Size()));
            if (First.IsEmpty()) First=FString::Printf(TEXT("%s hull=%s speed=%.3f"),*Body->GetName(),*Bounds.ToString(),Body->GetPhysicsLinearVelocity().Size());
        }
    }
    const FFill Fill=MeasureObservedLoad(B,Contained);
    AddInfo(FString::Printf(TEXT("Production jaw contact: floor=%.3f hinge=%.3f whole=%d crossing=%d hardware=%d %s first=%s"),
        FloorZ,Hinge.Z,Contained.Num(),Crossing,Hardware,*Fill.ToString(),*First));
    TestTrue(TEXT("Closure leaves no original straddling the measured bowl"),Crossing==0);
    TestTrue(TEXT("Contained originals clear the real grab head and hinge"),Hardware==0);
    TestTrue(TEXT("The physical closure gathers originals"),!Contained.IsEmpty());
    const FScriptedTransferRecord& Acquisition=Controller->Records[Controller->CurrentRecordIndex];
    const bool bAcquired=Controller->bCaptureComplete && Acquisition.bQualifiedFull && QualifiesObserved(Controller->FullRef,Acquisition.Fill);
    AddInfo(FString::Printf(TEXT("Production acquisition gate: qualified=%d reason=%s"),bAcquired,*Acquisition.QualifyWhy));
    TestTrue(TEXT("Actual production closed-load contact, support and fullness gate qualifies"),bAcquired);
    if (bAcquired)
    {
        TestTrue(TEXT("Qualified physical load is retained by the actual first production capture"),Controller->bLoadRetained);
        TestTrue(TEXT("Capture activation preserves acquired original transforms"),Acquisition.RetentionActivationMaxCm<=.001);
        for (int I=0;I<Controller->Active.Num();++I)
        {
            const auto* Body=Controller->Active[I].Body.Get();
            double ObstructionTop=0.;
            TestFalse(TEXT("Measured pinch relief never classifies a wholly contained acquired original as an obstruction"),
                Controller->MeasureClosingObstruction(Body,ObstructionTop));
            TestTrue(TEXT("Capture keeps original simulation, gravity and blocking collision"),Body && Body->IsSimulatingPhysics()
                && Body->IsGravityEnabled() && Body->GetCollisionEnabled()==ECollisionEnabled::QueryAndPhysics);
            TestTrue(TEXT("Physical capture does not attach or repack an original"),Body && !Body->GetAttachParent());
        }
        const FVector Start=Crane->AnchorForPose(Crane->GetPose());
        bool bHeld=true; FString HoldFailure;
        for (int I=1;I<=60;++I)
        {
            const double T=I/60.;
            SetPose(FMath::Lerp(Start,FVector(Start.X,Start.Y,1150),T*T*(3.-2.*T)),0.);
            if (!TestWorld.TickTestWorld(Dt)) return false;
            if (!Controller->VerifyRetained(HoldFailure)) { bHeld=false; break; }
        }
        AddInfo(TEXT("Production retained lift: ")+HoldFailure);
        TestTrue(TEXT("The same complete captured set stays in the physical bowl through vertical lift"),bHeld);
        if (bHeld)
        {
            // Exercise release of this genuinely acquired full set. The isolated
            // fixture drops back over its source bed and never claims a delivery.
            const FVector ReleaseAt=Crane->AnchorForPose(Crane->GetPose());
            TestTrue(TEXT("Physical release unlocks only the jaw mechanism"),Controller->BeginLoadOpening());
            for (int I=0;I<90 && Crane->MinimumJawOpening()<17.8;++I)
            {
                SetPose(ReleaseAt,18.);
                if (!TestWorld.TickTestWorld(Dt)) return false;
            }
            TestTrue(TEXT("Full acquired set enters gravity discharge at the physical escape opening"),Controller->ReleaseSelectedLoad());
            int32 Remaining=Controller->Active.Num(), ClearFrames=0;
            for (int I=0;I<180;++I)
            {
                SetPose(ReleaseAt,UFreqHarborScriptedTransferComponent::GravityDrainJawDegrees);
                if (!TestWorld.TickTestWorld(Dt)) return false;
                if (Crane->MinimumJawOpening()>UFreqHarborScriptedTransferComponent::GravityDrainJawDegrees-.3)
                    Controller->RecordAcquisitionGeometry(TEXT("fixture-discharge-drain-open"));
                const double LowestJaw=Crane->GetClosedBowlTransform().GetLocation().Z
                    -Crane->JawLowestDropCm(Crane->MinimumJawOpening())-Crane->GrabContactSkinCm;
                Remaining=0;
                for (const auto& Snapshot:Controller->Active)
                {
                    const auto* Original=Snapshot.Body.Get();
                    double Top=-TNumericLimits<double>::Max();
                    if (!Original) { ++Remaining; continue; }
                    for (const FVector& V:Snapshot.CaptureShape.HullPoints)
                        Top=FMath::Max(Top,Original->GetComponentTransform().TransformPosition(V).Z);
                    Remaining+=Top>=LowestJaw;
                }
                ClearFrames=Crane->MinimumJawOpening()>UFreqHarborScriptedTransferComponent::GravityDrainJawDegrees-.3
                    && Remaining==0?ClearFrames+1:0;
                if (ClearFrames>=15) break;
            }
            AddInfo(FString::Printf(TEXT("Full original gravity discharge: remaining_above_open_cutting_edge=%d"),Remaining));
            if (Remaining)
            {
                Controller->RecordAcquisitionGeometry(TEXT("fixture-discharge-stopped"));
                AddInfo(TEXT("Open-jaw support contacts: ")+Crane->DescribeJawPhysics());
                for (const auto& Snapshot:Controller->Active) if (const auto* Original=Snapshot.Body.Get())
                {
                    double Top=-TNumericLimits<double>::Max();
                    for (const FVector& V:Snapshot.CaptureShape.HullPoints)
                        Top=FMath::Max(Top,Original->GetComponentTransform().TransformPosition(V).Z);
                    if (Top>ReleaseAt.Z+Crane->AnchorBelowHinge()-Crane->JawLowestDropCm(Crane->MinimumJawOpening()))
                        AddInfo(FString::Printf(TEXT("Open-jaw retained original: %s top_z=%.3f pose=%s"),
                            *Snapshot.CargoId.ToString(),Top,*Original->GetComponentTransform().ToString()));
                }
            }
            TestEqual(TEXT("Every original in the acquired full load clears the open jaw under gravity"),Remaining,0);
            TestTrue(TEXT("The complete load stays below the physical drain opening"),ClearFrames>=15);
            if (ClearFrames>=15)
            {
                for (int I=0;I<90 && Crane->MinimumJawOpening()<65.7;++I)
                {
                    SetPose(ReleaseAt,66.);
                    if (!TestWorld.TickTestWorld(Dt)) return false;
                }
                TestTrue(TEXT("The empty grab fully opens after the complete load drains"),Crane->MinimumJawOpening()>=65.7);
            }
        }
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1NativeHingeTest,
    "FREQUENCY.SC1.Physics.NativeHingeEmptyCycle",EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1NativeHingeTest::RunTest(const FString& Parameters)
{
    FTestWorldWrapper TestWorld; if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* W=TestWorld.GetTestWorld(); W->bShouldSimulatePhysics=true;
    auto* C=W->SpawnActor<AFreqHarborScriptedCraneActor>(); C->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    TestEqual(TEXT("Jaw status is safe before initialization"),C->DescribeJawPhysics(),FString(TEXT("physical jaws not initialized")));
    if (!TestWorld.BeginPlayInTestWorld()) return false;
    TestEqual(TEXT("Jaw status is safe before physical bodies are created"),C->DescribeJawPhysics(),FString(TEXT("physical jaws not initialized")));
    C->SetJawCollision(true); TestTrue(TEXT("Two physical jaw bodies and native hinges were initialized"),C->ArePhysicsJawsReady());
    TestTrue(TEXT("Initialized jaw status reads both physical bodies"),C->DescribeJawPhysics().Contains(TEXT("L[angle=")) && C->DescribeJawPhysics().Contains(TEXT("R[angle=")));
    TArray<UProceduralMeshComponent*> CollisionParts; C->GetComponents(CollisionParts);
    for (const auto* Part:CollisionParts)
        if (Part->GetName().StartsWith(TEXT("JawPlate")) || Part->GetName().StartsWith(TEXT("JawBlade")))
        {
            TestEqual(TEXT("Hidden jaw collision owns no procedural render section"),Part->GetNumSections(),0);
            TestTrue(TEXT("Collision-only jaw part retains cooked convex geometry"),const_cast<UProceduralMeshComponent*>(Part)->GetBodySetup()->AggGeom.ConvexElems.Num()>0);
        }
    TArray<UStaticMeshComponent*> Meshes; C->GetComponents(Meshes);
    for (UStaticMeshComponent* M:Meshes) if (M->GetName()==TEXT("JawLMesh") || M->GetName()==TEXT("JawRMesh"))
    {
        const FBox B=M->GetStaticMesh()->GetBoundingBox();
        AddInfo(FString::Printf(TEXT("Native jaw asset local bounds %s: %s"),*M->GetName(),*B.ToString()));
        const bool Right=M->GetName()==TEXT("JawRMesh");
        TestTrue(TEXT("Visible jaw mesh uses the same X closing plane and Y hinge axis as native collision"),
            (Right?B.Min.X>-30. && B.Max.X>270.:B.Max.X<30. && B.Min.X<-270.) && B.Min.Y<-160. && B.Max.Y>160. && FMath::Abs(B.Min.Z+267.)<1.);
    }
    auto P=C->GetPose(); P.JawDeg=66.; C->ApplyPose(P);
    constexpr float Dt=1.f/30.f;
    for (int I=0;I<120;++I) { C->ApplyPose(P); if (!TestWorld.TickTestWorld(Dt)) return false; }
    FVector2D A=C->GetPhysicsJawAngles(); AddInfo(FString::Printf(TEXT("Native open angles: %.4f %.4f"),A.X,A.Y));
    TestTrue(TEXT("Both empty jaws hold the requested open pose"),FMath::Abs(A.X-66.)<.5 && FMath::Abs(A.Y-66.)<.5);
    P.JawDeg=0.; C->ApplyPose(P);
    // A full angular error must not turn position correction into a rotation
    // faster than the authored motor rate. Measure real physical angles.
    double PeakFreeClosingRate=0.;
    for (int I=0;I<360;++I)
    {
        const FVector2D Before=C->GetPhysicsJawAngles();
        C->ApplyPose(P); if (!TestWorld.TickTestWorld(Dt)) return false;
        const FVector2D After=C->GetPhysicsJawAngles();
        for (int Side=0;Side<2;++Side)
        {
            const double Prior=Side?Before.Y:Before.X, Reached=Side?After.Y:After.X;
            if (Prior>1.) PeakFreeClosingRate=FMath::Max(PeakFreeClosingRate,(Prior-Reached)/Dt);
        }
    }
    AddInfo(FString::Printf(TEXT("Measured unloaded closing rate under full target error: %.6f deg/s (authored12)"),PeakFreeClosingRate));
    TestTrue(TEXT("The actual free closing motion respects the 12 degree/second motor rate"),PeakFreeClosingRate<=12.5);
    A=C->GetPhysicsJawAngles(); AddInfo(FString::Printf(TEXT("Native closed angles: %.4f %.4f"),A.X,A.Y));
    TestTrue(TEXT("Both empty jaws reach the mechanical closed pose"),FMath::Abs(A.X)<.1 && FMath::Abs(A.Y)<.1);
    if (!C->AreJawsClosed()) return false;
    const FTransform ClosedFrame=C->GetClosedBowlTransform();
    TArray<UBoxComponent*> Shells; C->GetComponents(Shells);
    for (int Side=0;Side<2;++Side)
    {
        const FString S=Side?TEXT("R"):TEXT("L");
        auto** Shell=Shells.FindByPredicate([&](const UBoxComponent* Q){return Q->GetName()==TEXT("JawShell")+S+TEXT("_06");});
        auto** Blade=CollisionParts.FindByPredicate([&](const UProceduralMeshComponent* Q){return Q->GetName()==TEXT("JawBlade")+S;});
        if (!Shell || !Blade) { AddError(TEXT("Measured blade/shell junction is missing")); return false; }
        const FVector Half=(*Shell)->GetScaledBoxExtent(); int BackVertices=0;
        for (const FKConvexElem& Hull:(*Blade)->GetBodySetup()->AggGeom.ConvexElems) for (const FVector& V:Hull.VertexData)
        {
            const FVector WorldVertex=(*Blade)->GetComponentTransform().TransformPosition(Hull.GetTransform().TransformPosition(V));
            if (FMath::Abs(FMath::Abs(ClosedFrame.InverseTransformPosition(WorldVertex).X)-110.)>.1) continue;
            ++BackVertices;
            const FVector InShell=(*Shell)->GetComponentTransform().InverseTransformPosition(WorldVertex);
            TestTrue(TEXT("Blade back face is fully buried in the adjacent shell, leaving no discharge shelf"),
                FMath::Abs(InShell.X)<=Half.X+.01 && FMath::Abs(InShell.Y)<=Half.Y+.01 && FMath::Abs(InShell.Z)<=Half.Z+.01);
        }
        TestEqual(TEXT("Both faces of the actual blade back edge were checked"),BackVertices,4);
    }
    // Regression for the saved T01 BulkCargo_964 hull: wholly within the
    // visible R260 cavity, but falsely blocked by extra inward shell padding.
    auto* ProbeOwner=W->SpawnActor<AActor>();
    auto* Probe=NewObject<UProceduralMeshComponent>(ProbeOwner,TEXT("ShellMaterialProbe"));
    ProbeOwner->SetRootComponent(Probe); ProbeOwner->AddInstanceComponent(Probe);
    Probe->bUseComplexAsSimpleCollision=false; Probe->bUseAsyncCooking=false;
    TArray<FVector> ProbeHull;
    for (double X:{-.2,.2}) for (double Y:{-5.,5.}) for (double Z:{-1.,1.}) ProbeHull.Add(FVector(X,Y,Z));
    Probe->AddCollisionConvexMesh(ProbeHull); Probe->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Probe->SetCollisionResponseToAllChannels(ECR_Block); Probe->RegisterComponent();
    const FTransform ClosedHinge=C->GetClosedBowlTransform();
    for (int Side=0;Side<2;++Side) for (int K=6;K<24;++K)
    {
        const double Angle=-88.+4.*K, Radians=FMath::DegreesToRadians(Angle), Sign=Side?1.:-1.;
        const FVector Radial(Sign*FMath::Cos(Radians),0,FMath::Sin(Radians));
        const FQuat Rotation=ClosedHinge.GetRotation()*FRotator(Side?Angle:180.-Angle,0,0).Quaternion();
        Probe->SetWorldLocationAndRotation(ClosedHinge.TransformPosition(Radial*259.),Rotation);
        if (K<23)
            TestFalse(FString::Printf(TEXT("Empty cavity remains clear at shell %d/%d"),Side,K),C->IntersectsGrabSolids(Probe));
        else
        {
            // The R263 / 10 cm top rim at 6 degrees occupies this last
            // panel's upper cavity. Its solid must remain blocking as well.
            TestTrue(TEXT("Upper cavity probe correctly detects the existing solid rim"),C->IntersectsGrabSolids(Probe));
            Probe->SetWorldLocationAndRotation(ClosedHinge.TransformPosition(Radial*248.),Rotation);
            TestFalse(TEXT("Free space inward of the solid rim remains clear"),C->IntersectsGrabSolids(Probe));
        }
        Probe->SetWorldLocationAndRotation(ClosedHinge.TransformPosition(Radial*262.),Rotation);
        TestTrue(FString::Printf(TEXT("Real shell material remains blocking at shell %d/%d"),Side,K),C->IntersectsGrabSolids(Probe));
    }
    ProbeOwner->Destroy();
    TestTrue(TEXT("Closed physical jaws latch at their acquired angle"),C->SetJawLatch(true));
    const FVector2D Latched=A; P.JawDeg=5.; C->ApplyPose(P);
    for (int I=0;I<30;++I) { C->ApplyPose(P); if (!TestWorld.TickTestWorld(Dt)) return false; }
    A=C->GetPhysicsJawAngles(); TestTrue(TEXT("Latch holds the observed pose under a changed motor target"),(A-Latched).Size()<.01);
    TestTrue(TEXT("Physical latch releases before escape opening"),C->SetJawLatch(false));
    P.JawDeg=18.; C->ApplyPose(P);
    for (int I=0;I<120;++I) { C->ApplyPose(P); if (!TestWorld.TickTestWorld(Dt)) return false; }
    A=C->GetPhysicsJawAngles(); AddInfo(FString::Printf(TEXT("Native release escape angles: %.4f %.4f"),A.X,A.Y));
    TestTrue(TEXT("Both physical jaws make the release opening"),A.X>17.8 && A.Y>17.8);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1IndependentJawContactTest,
    "FREQUENCY.SC1.Physics.OneBlockedJawDoesNotBrakeFreeJaw",EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1IndependentJawContactTest::RunTest(const FString& Parameters)
{
    FTestWorldWrapper TW; if (!TW.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* W=TW.GetTestWorld(); W->bShouldSimulatePhysics=true;
    auto* C=W->SpawnActor<AFreqHarborScriptedCraneActor>(); C->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TW.BeginPlayInTestWorld()) return false;
    C->SetJawCollision(true); if (!C->ArePhysicsJawsReady()) return false;
    constexpr float Dt=1.f/30.f; auto P=C->GetPose(); P.JawDeg=66.;
    for (int32 I=0;I<90;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    auto* Owner=W->SpawnActor<AActor>();
    auto* Stop=NewObject<UBoxComponent>(Owner,TEXT("OneJawMaterialStop"));
    Owner->SetRootComponent(Stop); Owner->AddInstanceComponent(Stop);
    Stop->SetBoxExtent(FVector(25.,120.,22.5)); Stop->SetCollisionResponseToAllChannels(ECR_Block);
    Stop->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Stop->RegisterComponent();
    const FTransform H=C->GetClosedBowlTransform();
    Stop->SetWorldTransform(FTransform(H.GetRotation(),H.TransformPosition(FVector(155.,0.,-207.5))));
    P.JawDeg=0.;
    for (int32 I=0;I<330;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    const FVector2D Paired=C->GetPhysicsJawAngles();
    AddInfo(FString::Printf(TEXT("Paired closing with one material stop: L=%.4f R=%.4f"),Paired.X,Paired.Y));
    TestTrue(TEXT("Normal closing keeps the two cutting tips together when one is resisted"),
        Paired.X>20. && Paired.Y>20. && FMath::Abs(Paired.X-Paired.Y)<3.5);
    TestFalse(TEXT("A balanced but obstructed mechanism cannot report physical closure"),C->AreJawsClosed());
    FVector FullForce,FullTorque; C->PhysicsJawHinges[1]->GetConstraintForce(FullForce,FullTorque);
    C->SetClosingRateScale(.1);
    for (int32 I=0;I<60;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    FVector SlowForce,SlowTorque; C->PhysicsJawHinges[1]->GetConstraintForce(SlowForce,SlowTorque);
    AddInfo(FString::Printf(TEXT("Loaded motor effort: full_speed_native=%.3f slow_speed_native=%.3f ratio=%.6f"),FullTorque.Size(),SlowTorque.Size(),SlowTorque.Size()/FMath::Max(1.,FullTorque.Size())));
    TestTrue(TEXT("Requesting one-tenth speed preserves finite stalled motor effort against the same material"),
        FullTorque.Size()>1.e6 && SlowTorque.Size()>=.8*FullTorque.Size());
    C->SetClosingRateScale(1.);
    // Isolate the two real actuators for the separate guard/backdrive/release
    // controls below. The production pickup keeps paired closing enabled.
    C->bKeepClosingTipsTogether=false;
    for (int32 I=0;I<180;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    const FVector2D A=C->GetPhysicsJawAngles();
    AddInfo(FString::Printf(TEXT("One-sided stop: L=%.4f R=%.4f"),A.X,A.Y));
    TestTrue(TEXT("The physical stop genuinely resists the right jaw"),A.Y>20.);
    TestTrue(TEXT("The unobstructed left jaw can close independently"),FMath::Abs(A.X)<.1);
    C->SetClosureGuardHold(true); P.JawDeg=FMath::Max(FMath::Abs(A.X),FMath::Abs(A.Y));
    for (int32 I=0;I<20;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    const FVector2D Held=C->GetPhysicsJawAngles();
    TestTrue(TEXT("A floor hold does not drive the closed leading jaw open to the obstructed side"),FMath::Abs(Held.X)<.1 && Held.Y>20.);
    // Advance the blocking surface into the already resisted jaw. A pressure
    // guard must allow native contact to unload it without a head withdrawal.
    const FVector BeforeHead=C->GetClosedBowlTransform().GetLocation();
    Stop->AddWorldOffset(H.GetUnitAxis(EAxis::X)*5.);
    for (int32 I=0;I<30;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    const FVector2D Yielded=C->GetPhysicsJawAngles();
    AddInfo(FString::Printf(TEXT("Guard backdrive: before_R=%.4f after_R=%.4f head_move_cm=%.6f"),Held.Y,Yielded.Y,(C->GetClosedBowlTransform().GetLocation()-BeforeHead).Size()));
    TestTrue(TEXT("Blocking material can back-drive the guarded jaw while the head remains fixed"),Yielded.Y>Held.Y+.2 && C->GetClosedBowlTransform().GetLocation().Equals(BeforeHead,.01));
    C->SetClosureGuardHold(false); P.JawDeg=0.;
    C->bUnilateralReliefUsed=true; C->bPinchReliefUsed=true;
    C->UnilateralReliefTargets=FVector2D(0.,Yielded.Y+3.); C->JawReliefTargetDeg=Yielded.Y+3.; C->JawReliefElapsed=0.;
    for (int32 I=0;I<18;++I)
    {
        C->MeasuredScoopAnchorZ(157.450646,Dt,C->GetCarryAnchor()->GetComponentLocation().Z);
        C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false;
    }
    const FVector2D Unclamped=C->GetPhysicsJawAngles();
    AddInfo(FString::Printf(TEXT("One-sided release: before_R=%.4f after_R=%.4f closed_L=%.4f lift_cm=%.6f"),Yielded.Y,Unclamped.Y,Unclamped.X,C->GetStallExtractionCm()));
    TestTrue(TEXT("The one-time release opens only the obstructed half by three degrees without a hoist withdrawal"),
        Unclamped.Y>Yielded.Y+2.5 && FMath::Abs(Unclamped.X)<.1 && C->GetStallExtractionCm()<.01);
    for (int32 I=0;I<14;++I)
    {
        C->MeasuredScoopAnchorZ(157.450646,Dt,C->GetCarryAnchor()->GetComponentLocation().Z);
        C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false;
    }
    Stop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    for (int32 I=0;I<180;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false; }
    TestTrue(TEXT("Both unchanged force-limited jaws close after the obstruction clears"),C->AreJawsClosed());
    C->bKeepClosingTipsTogether=true;
    auto* Probe=NewObject<UBoxComponent>(Owner,TEXT("BulkCargo_ContactCacheControl"));
    Owner->AddInstanceComponent(Probe); Probe->SetCollisionEnabled(ECollisionEnabled::NoCollision); Probe->RegisterComponent();
    UPrimitiveComponent* LeftBlade=nullptr; UPrimitiveComponent* RightBlade=nullptr;
    for (UPrimitiveComponent* Part:C->GetJawCollisionBodies())
    {
        if (Part->GetFName()==FName(TEXT("JawBladeL"))) LeftBlade=Part;
        if (Part->GetFName()==FName(TEXT("JawBladeR"))) RightBlade=Part;
    }
    if (!LeftBlade || !RightBlade) return false;
    FHitResult OldHit; OldHit.ImpactNormal=FVector(1,0,0);
    C->OnJawContact(RightBlade,nullptr,Probe,FVector(100,0,0),OldHit);
    FHitResult CurrentHit; CurrentHit.ImpactNormal=FVector(0,0,1);
    for (int32 I=0;I<8;++I)
    {
        C->ApplyPose(P); if (!TW.TickTestWorld(Dt)) return false;
        C->OnJawContact(LeftBlade,nullptr,Probe,FVector(1,0,0),CurrentHit);
    }
    double Age=0.,Peak=0.; FName PartName; FVector Point,Normal;
    const bool Recent=C->FindJawContact(Probe->GetFName(),Age,PartName,Point,Normal,Peak);
    TestTrue(TEXT("Continuous recent contact cannot retain an old peak normal or the wrong jaw beyond its 0.1 second window"),
        Recent && Age<.01 && PartName==LeftBlade->GetFName() && Normal.Equals(CurrentHit.ImpactNormal) && Peak<2.);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1OpenEntryMaterialTest,
    "FREQUENCY.SC1.Acquisition.OpenEntryUsesActualMaterialAtProposedPose",EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1OpenEntryMaterialTest::RunTest(const FString& Parameters)
{
    FTestWorldWrapper TW; if (!TW.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* W=TW.GetTestWorld(); W->bShouldSimulatePhysics=true;
    auto* C=W->SpawnActor<AFreqHarborScriptedCraneActor>(); C->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TW.BeginPlayInTestWorld()) return false;
    C->SetJawCollision(true); auto P=C->GetPose(); P.JawDeg=66.;
    for (int32 I=0;I<90;++I) { C->ApplyPose(P); if (!TW.TickTestWorld(1.f/30.f)) return false; }
    const FTransform Current=C->GetClosedBowlTransform();
    const FTransform Proposed(FRotator(0,27,0),Current.GetLocation()+FVector(1200,-800,50));
    UPrimitiveComponent* Blade=nullptr; for (UPrimitiveComponent* Part:C->GetJawCollisionBodies()) if (Part && Part->GetFName()==FName(TEXT("JawBladeR"))) Blade=Part;
    if (!Blade) return false;
    auto* Owner=W->SpawnActor<AActor>(); auto* Body=NewObject<UBoxComponent>(Owner,TEXT("EntryOriginal"));
    Owner->SetRootComponent(Body); Owner->AddInstanceComponent(Body); Body->SetBoxExtent(FVector(5.));
    Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Body->SetCollisionResponseToAllChannels(ECR_Block); Body->RegisterComponent();
    Body->SetWorldLocation(Proposed.TransformPosition(Current.InverseTransformPosition(Blade->GetComponentLocation())));
    const FTransform Before=Body->GetComponentTransform(); const FTransform CraneBefore=C->GetActorTransform();
    int32 Crossings=0; const double Cut=C->MeasureOpenEntryDisplacement({Body},Proposed,&Crossings);
    TestTrue(TEXT("The proposed translated and rotated jaw material actually crosses the original"),Cut>1. && Crossings==1);
    FTransform Clear=Proposed; Clear.AddToTranslation(FVector(1000,0,0));
    TestTrue(TEXT("An entry with no material intersection has no displacement cost"),C->MeasureOpenEntryDisplacement({Body},Clear)<1.e-6);
    TestTrue(TEXT("The selection query moves neither original nor crane"),Body->GetComponentTransform().Equals(Before) && C->GetActorTransform().Equals(CraneBefore));
    Body->SetWorldLocation(Proposed.TransformPosition(FVector(0,0,-150.)));
    TestTrue(TEXT("Empty space between the open jaws is not solid material"),C->MeasureOpenEntryDisplacement({Body},Proposed)<1.e-6);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1ClosureIntentTest,
    "FREQUENCY.SC1.Physics.ClosureIntentStallAndGuardHold",EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1ClosureIntentTest::RunTest(const FString& Parameters)
{
    // The production stall/relief owner (MeasuredScoopAnchorZ) on the real physical jaws, called every tick before the drive
    // command as PlayFixedPoseSegment calls it: idle, genuine progress, floor-guard holds above and below 20 degrees, closures
    // resisted by fixed steel above and below 20 degrees, a deliberate opening and the source return (P1.6, 2026-10-28).
    FTestWorldWrapper TestWorld; if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* W=TestWorld.GetTestWorld(); W->bShouldSimulatePhysics=true;
    auto* C=W->SpawnActor<AFreqHarborScriptedCraneActor>(); C->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) return false;
    C->SetJawCollision(true);
    if (!C->ArePhysicsJawsReady()) { AddError(TEXT("Physical jaws were not initialized")); return false; }
    constexpr float Dt=1.f/30.f;
    auto P=C->GetPose();
    const auto Jaw=[&]{ const FVector2D A=C->GetPhysicsJawAngles(); return FMath::Max(FMath::Abs(A.X),FMath::Abs(A.Y)); };
    const auto Run=[&](double Seconds,TFunctionRef<double()> Command,bool bGuard)
    {
        for (int32 I=0;I<FMath::RoundToInt(Seconds/Dt);++I)
        {
            C->SetClosureGuardHold(bGuard);
            C->MeasuredScoopAnchorZ(157.450646,Dt,0.);
            P.JawDeg=Command(); C->ApplyPose(P);
            if (!TestWorld.TickTestWorld(Dt)) return false;
        }
        return true;
    };
    const auto Open=[&]{ return 66.; };
    const auto Lead=[&]{ return FMath::Max(0.,Jaw()-12.*Dt); };   // the authored closing lead
    const auto Held=[&]{ return Jaw(); };                         // the guard's hold at the solved angle
    double OpenTo=66.;
    const auto Opening=[&]{ return OpenTo; };                      // a deliberate opening to a fixed angle
    // Fixed steel in the bowl, in the closed-bowl frame (X across the mouth, Z up from the hinge axis).
    auto* StopOwner=W->SpawnActor<AActor>();
    auto* Stop=NewObject<UProceduralMeshComponent>(StopOwner,TEXT("ClosureStop"));
    StopOwner->SetRootComponent(Stop); StopOwner->AddInstanceComponent(Stop);
    Stop->bUseComplexAsSimpleCollision=false; Stop->bUseAsyncCooking=false;
    Stop->SetCollisionResponseToAllChannels(ECR_Block); Stop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Stop->RegisterComponent();
    const FTransform Hinge=C->GetClosedBowlTransform();
    const auto PlaceStop=[&](double HalfX,double Z0,double Z1)
    {
        TArray<FVector> Hull;
        for (double X:{-HalfX,HalfX}) for (double Y:{-150.,150.}) for (double Z:{Z0,Z1}) Hull.Add(FVector(X,Y,Z));
        Stop->ClearCollisionConvexMeshes(); Stop->AddCollisionConvexMesh(Hull);
        Stop->SetWorldTransform(Hinge); Stop->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    };

    if (!Run(4.,Open,false)) return false;
    TestTrue(TEXT("Idle open jaws: no closure intent, stall timer and lift at zero"),
        !C->IsClosureCommanded() && C->GetClosingStallSeconds()==0. && C->GetStallExtractionCm()==0.);
    if (!Run(2.,Lead,false)) return false;
    AddInfo(FString::Printf(TEXT("Progress: jaw %.2f stall %.3f s lift %.1f cm"),Jaw(),C->GetClosingStallSeconds(),C->GetStallExtractionCm()));
    TestTrue(TEXT("Genuine progress above 20 degrees is commanded closure that keeps resetting the stall timer"),
        Jaw()<50. && C->IsClosureCommanded() && C->GetClosingStallSeconds()<.5 && C->GetStallExtractionCm()==0.);
    const double HeldFrom=C->GetClosingStallSeconds();
    if (!Run(1.5,Held,true)) return false;
    AddInfo(FString::Printf(TEXT("Guard hold above 20: jaw %.2f stall %.3f s lift %.1f cm"),Jaw(),C->GetClosingStallSeconds(),C->GetStallExtractionCm()));
    TestTrue(TEXT("A floor-guard hold above 20 degrees neither advances the stall timer nor lifts"),
        Jaw()>20. && C->GetClosingStallSeconds()<=HeldFrom+1.e-9 && C->GetStallExtractionCm()==0.);
    OpenTo=Jaw()+3.;
    if (!Run(.5,Opening,false)) return false;
    TestTrue(TEXT("A deliberate opening is not closure intent and resets the stall timer"),
        !C->IsClosureCommanded() && C->GetClosingStallSeconds()==0.);
    PlaceStop(140.,-250.,-210.);   // the lips meet it near 32.6 degrees, about a second of closing from here
    for (int32 Q=0;Q<8;++Q)
    {
        if (!Run(.5,Lead,false)) return false;
        const FVector2D A=C->GetPhysicsJawAngles();
        AddInfo(FString::Printf(TEXT("Resisted above 20 at %.1f s: L %.3f R %.3f intent %d stall %.3f s lift %.1f cm"),
            .5*(Q+1),A.X,A.Y,C->IsClosureCommanded()?1:0,C->GetClosingStallSeconds(),C->GetStallExtractionCm()));
    }
    AddInfo(FString::Printf(TEXT("Resisted above 20: jaw %.2f stall %.3f s lift %.1f cm"),Jaw(),C->GetClosingStallSeconds(),C->GetStallExtractionCm()));
    TestTrue(TEXT("A closure resisted above 20 degrees is detected and starts the resisted-closure lift"),
        Jaw()>20. && C->IsClosureCommanded() && C->GetStallExtractionCm()>0.);
    Stop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    if (!Run(4.,Open,false)) return false;
    TestTrue(TEXT("The source return opens fully and clears the timer and the lift"),
        Jaw()>65. && C->GetClosingStallSeconds()==0. && C->GetStallExtractionCm()==0.);
    for (int32 I=0;I<240 && Jaw()>16.;++I) if (!Run(Dt,Lead,false)) return false;
    const double BeforeYieldLift=C->GetStallExtractionCm(), BeforeYieldStall=C->GetClosingStallSeconds();
    if (!Run(1.,Held,true)) return false;
    AddInfo(FString::Printf(TEXT("Guard yield below 20: jaw %.2f stall %.3f s lift %.1f cm"),Jaw(),C->GetClosingStallSeconds(),C->GetStallExtractionCm()));
    TestTrue(TEXT("An intentionally unpowered floor yield below 20 degrees does not accumulate a false motor stall or withdrawal"),
        Jaw()<20. && C->GetStallExtractionCm()<=BeforeYieldLift+1.e-6 && C->GetClosingStallSeconds()<=BeforeYieldStall+1.e-6);
    if (!Run(4.,Open,false)) return false;
    PlaceStop(60.,-270.,-254.);    // the lips meet it near 13 degrees
    if (!Run(6.,Lead,false)) return false;
    AddInfo(FString::Printf(TEXT("Resisted below 20: jaw %.2f stall %.3f s lift %.1f cm"),Jaw(),C->GetClosingStallSeconds(),C->GetStallExtractionCm()));
    TestTrue(TEXT("A final closure resisted below 20 degrees is detected and lifts"),
        Jaw()>5. && Jaw()<20. && C->IsClosureCommanded() && C->GetStallExtractionCm()>0.);
    StopOwner->Destroy();
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1CuttingPathTest,
    "FREQUENCY.SC1.Physics.CuttingLipClearsFixedFloorDuringExtraction", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1CuttingPathTest::RunTest(const FString& Parameters)
{
    double Previous=0;
    for (int I=66;I>=0;--I)
    {
        const double Z=AFreqHarborScriptedCraneActor::ScoopAnchorZ(157.450646,I)+27;
        const double Lowest=Z-AFreqHarborScriptedCraneActor::JawLowestDropCm(I);
        TestTrue(TEXT("No visible jaw point enters the fixed source floor"),Lowest>=157.950646-1.e-6);
        if (I>=40) TestTrue(TEXT("Open approach retains its measured cutting depth"),FMath::IsNearlyEqual(Lowest,157.950646,1.e-6));
        TestTrue(TEXT("Extraction keeps the cutting lip above the unchanged floor"),Lowest<=177.950646+1.e-6);
        if (I<=22) TestTrue(TEXT("Closed approach completes its authored 20 cm extraction"),FMath::IsNearlyEqual(Lowest,177.950646,1.e-6));
        if (I<66) TestTrue(TEXT("Hinge rises continuously as the cutting lips close"),Z>=Previous);
        Previous=Z;
    }
    const double ClosedAnchor=AFreqHarborScriptedCraneActor::ScoopAnchorZ(157.450646,0.);
    TestTrue(TEXT("Closed extraction cap bounds maximum stall extraction within 16 cm of closed anchor"),ClosedAnchor+16.<=434.);
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1BeveledPlateTest,
    "FREQUENCY.SC1.Acquisition.BeveledPlateUsesRealMaterialBoundary", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1BeveledPlateTest::RunTest(const FString& Parameters)
{
    using namespace FreqSC1Load;
    FBowl B; B.Radius=260; B.HalfV=162; B.EndPlateOuterHalfV=167; B.EndPlateBevelU=20; B.HeapClearanceTop=65;
    FObservedHull H; H.SolidCm3=100;
    H.Points={FVector(0,166,-100),FVector(10,163,-90),FVector(10,160,-110),FVector(-10,160,-90)};
    TestTrue(TEXT("A whole original can occupy the actual beveled opening"),HullInsideBowl(B,H));
    H.Points[1]=FVector(40,161,-100);
    TestFalse(TEXT("A hull chord through plate material still fails even with valid endpoints"),HullInsideBowl(B,H));
    H.Points[0]=FVector(0,168,-100);
    TestFalse(TEXT("The bevel does not permit escape beyond the fixed outer plate face"),HullInsideBowl(B,H));
    TestEqual(TEXT("Reference bowl keeps its original straight end-wall envelope"),FBowl().EndPlateBevelU,0.);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1HeapEnvelopeTest,
    "FREQUENCY.SC1.Acquisition.MeasuredFreeboardKeepsMaterialBounds", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1HeapEnvelopeTest::RunTest(const FString& Parameters)
{
    using namespace FreqSC1Load;
    FBowl B; B.Radius=260; B.HalfV=162; B.CollisionPanelDegrees=4; B.HeapClearanceTop=65; B.EndPlateOuterHalfV=167;
    FObservedHull H; H.SolidCm3=100;
    H.Points={FVector(50,160,30),FVector(50,166,50),FVector(55,160,50),FVector(50,160,-10)};
    TestTrue(TEXT("Supported heap can occupy measured freeboard above the working rim"),HullInsideBowl(B,H));
    H.Points[1].Z=-10;
    TestFalse(TEXT("A corner through the solid end plate remains forbidden"),HullInsideBowl(B,H));
    H.Points[1]=FVector(20,168,30);
    TestFalse(TEXT("The entire upper body must stay within the outer jaw footprint"),HullInsideBowl(B,H));
    H.Points[1]=FVector(20,160,66);
    TestFalse(TEXT("The upper envelope stops below the measured head"),HullInsideBowl(B,H));
    H.Points={FVector(50,160,-10),FVector(50,166,30),FVector(55,160,35),FVector(45,160,40)};
    TestFalse(TEXT("An edge through the plate fails even when both endpoints clear the material"),HullInsideBowl(B,H));
    TestEqual(TEXT("Working-rim fullness reference is unchanged"),B.WorkingRimTop,20.0);
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1HeadFreeboardTest,
    "FREQUENCY.SC1.Acquisition.HeadFreeboardUsesActualHeadSolid", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1HeadFreeboardTest::RunTest(const FString& Parameters)
{
    using namespace FreqSC1Load;
    FTestWorldWrapper TW; if (!TW.CreateTestWorld(EWorldType::Game)) return false;
    auto* World=TW.GetTestWorld();
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TW.BeginPlayInTestWorld()) return false;
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=0.; Hint.ClawYawDeg=0.;
    if (!Crane->SolveAnchorPose(FVector(-1680,530,700),Hint,Pose)) return false;
    Crane->ApplyPose(Pose); Crane->SetJawCollision(true);
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    auto* Fixture=World->SpawnActor<AActor>();
    auto* Body=NewObject<UProceduralMeshComponent>(Fixture,TEXT("HeadFreeboardProbe"));
    Fixture->SetRootComponent(Body); Fixture->AddInstanceComponent(Body);
    Body->bUseComplexAsSimpleCollision=false; Body->bUseAsyncCooking=false;
    TArray<FVector> Corners;
    for (double X:{-10.,10.}) for (double Y:{-10.,10.}) for (double Z:{-10.,10.}) Corners.Add(FVector(X,Y,Z));
    Body->AddCollisionConvexMesh(Corners); Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Body->SetCollisionResponseToAllChannels(ECR_Block); Body->RegisterComponent();
    FBowl B; B.Radius=260.; B.HalfV=162.; B.EndPlateOuterHalfV=167.;
    B.HeapClearanceTop=AFreqHarborScriptedCraneActor::HeadBlockTopAboveHinge;
    const auto Place=[&](const FVector& Centre)
    {
        Body->SetWorldTransform(FTransform(Hinge.GetRotation(),Hinge.TransformPosition(Centre)));
        FObservedHull H; H.SolidCm3=8000.;
        for (const FVector& V:Corners) H.Points.Add(Centre+V);
        return H;
    };
    // R37 stopped with a stationary original at X=146..258, Z=-32..98 cm.
    // The 65 cm head underside was incorrectly treated as a full-width ceiling.
    const auto Beside=Place(FVector(175,0,90));
    TestTrue(TEXT("The side heap fits below the measured head top"),HullInsideBowl(B,Beside));
    TestFalse(TEXT("The side heap occupies real free space beside head hardware"),Crane->IntersectsGrabSolids(Body));
    Place(FVector(0,0,90));
    TestTrue(TEXT("The same heap height inside the central head remains blocked"),Crane->IntersectsGrabSolids(Body));
    const auto Outside=Place(FVector(265,0,90));
    TestFalse(TEXT("The complete original still cannot cross the jaw footprint"),HullInsideBowl(B,Outside));
    const auto Above=Place(FVector(175,0,130));
    TestFalse(TEXT("Freeboard remains bounded by the actual head top"),HullInsideBowl(B,Above));
    TestEqual(TEXT("Working rim and fullness reference stay unchanged"),B.WorkingRimTop,20.);
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1RejectedPickupTest,
    "FREQUENCY.SC1.Acquisition.RejectedPickupIsBoundedAndUncounted", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1RejectedPickupTest::RunTest(const FString& Parameters)
{
    TestTrue(TEXT("A 44-degree jam receives an opening target, not the former 30-degree closure target"),
        AFreqHarborScriptedCraneActor::ReliefOpeningDegrees(44.)>44.);
    TestEqual(TEXT("The relief remains an eight-degree physical opening"),AFreqHarborScriptedCraneActor::ReliefOpeningDegrees(44.),52.);
    TestEqual(TEXT("Relief cannot exceed the existing mechanical open limit"),AFreqHarborScriptedCraneActor::ReliefOpeningDegrees(64.),66.);
    FTestWorldWrapper TW; if (!TW.CreateTestWorld(EWorldType::Game)) return false;
    auto* World=TW.GetTestWorld();
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TW.BeginPlayInTestWorld()) return false;
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=0.; Hint.ClawYawDeg=0.;
    if (!Crane->SolveAnchorPose(FVector(-1680,530,700),Hint,Pose)) return false;
    Crane->ApplyPose(Pose); Crane->SetJawCollision(true); Crane->SetJawLatch(true);
    auto* C=Crane->GetTransfer(); C->Crane=Crane;
    FScriptedTransferEntry E; E.TransferId=TEXT("T01"); E.TargetId=TEXT("Receiver");
    C->Plan.Add(E); C->CurrentEntry=0; C->CurrentRecordIndex=C->Records.AddDefaulted();
    C->Records[0].TransferId=E.TransferId; C->Records[0].AttemptIndex=1;
    C->Attempts.Add(E.TransferId,1); C->CurrentBite.Centre=FVector2D(-1680,530);
    C->CurrentBite.bQualified=false;
    auto* Fixture=World->SpawnActor<AActor>(); auto* Body=NewObject<UBoxComponent>(Fixture);
    Fixture->SetRootComponent(Body); Fixture->AddInstanceComponent(Body); Body->InitBoxExtent(FVector(20));
    Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Body->RegisterComponent();
    Body->SetWorldLocation(Crane->GetCarryAnchor()->GetComponentLocation()+FVector(0,0,-100));
    Body->SetSimulatePhysics(true); Body->SetEnableGravity(true);
    UFreqHarborScriptedTransferComponent::FBodySnapshot S;
    S.Body=Body; S.CargoId=Body->GetFName(); S.CapturedMassKg=Body->GetMass(); C->RejectedSourceLoad.Add(S);
    const FTransform Before=Body->GetComponentTransform(); const double Mass=Body->GetMass();
    TestTrue(TEXT("A short scoop begins a physical return"),C->BeginRejectedLoadReturn(TEXT("rim cover below full reference")));
    TestTrue(TEXT("Source return leaves the original transform untouched"),Body->GetComponentTransform().Equals(Before));
    TestTrue(TEXT("Original gravity and simulation remain enabled"),Body->IsSimulatingPhysics() && Body->IsGravityEnabled());
    TestEqual(TEXT("Original mass stays unchanged"),double(Body->GetMass()),Mass);
    TestEqual(TEXT("No short scoop advances the transfer count"),C->GetCompletedTransfers(),0);
    TestTrue(TEXT("No carry constraints or captured set activate"),!C->bCarryConstraintsActive && C->Active.IsEmpty());
    TestTrue(TEXT("Return first withdraws vertically before sweeping the jaws through source cargo"),
        !C->Queue.IsEmpty() && C->Queue[0].Phase==TEXT("RejectClear"));
    if (!C->Queue.IsEmpty())
    {
        const auto& Withdraw=C->Queue[0];
        TestTrue(TEXT("Withdrawal rises to source clearance"),Withdraw.B.Z>Withdraw.A.Z && Withdraw.B.Z>=C->CarryAnchorZ);
        TestEqual(TEXT("Withdrawal does not close or reopen a jammed jaw"),Withdraw.JawFrom,Withdraw.JawTo);
        TestTrue(TEXT("Withdrawal is slow enough for freely simulated material"),
            Withdraw.Duration>=(Withdraw.B.Z-Withdraw.A.Z)/C->SourceClearanceSpeedCmS);
    }
    TestTrue(TEXT("The jaws open only after source clearance"),C->Queue.Num()>1 && C->Queue[1].Phase==TEXT("RejectOpen")
        && C->Queue[1].A.Z>=C->CarryAnchorZ && C->Queue[1].B.Equals(C->Queue[1].A));
    for (const auto& Segment:C->Queue)
        TestTrue(TEXT("Every return segment stays above the same source footprint"),
            FVector2D::Distance(FVector2D(Segment.A),FVector2D(-1680,530))<.01 && FVector2D::Distance(FVector2D(Segment.B),FVector2D(-1680,530))<.01);
    C->Attempts[E.TransferId]=3;
    TestFalse(TEXT("A third failed pickup cannot create an endless retry"),C->BeginRejectedLoadReturn(TEXT("still short")));
    TestEqual(TEXT("Bounded failure still has no delivery credit"),C->GetCompletedTransfers(),0);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1CookedGeometryTest,
    "FREQUENCY.SC1.Physics.CookedOriginalMatchesMeasuredHull", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1CookedGeometryTest::RunTest(const FString& Parameters)
{
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    FTestWorldWrapper W; if (!W.CreateTestWorld(EWorldType::Game)) return false;
    const FTransform SourcePose=FTransform::Identity;
    auto* Source=W.GetTestWorld()->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source); auto& Row=Catalog->Rows.AddDefaulted_GetRef(); Row.RoleId=TEXT("loaded_cargo_barge");
    Row.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath); Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose); FString Why;
    if (!Source->EnsureCargoBedReady(&Why)) { AddError(Why); return false; }
    double Worst=-1.e9; FString WorstBody;
    for (UPrimitiveComponent* B:Source->GetCargoUnits())
    {
        auto* Setup=B->GetBodySetup(); Setup->CreatePhysicsMeshes();
        for (const FKConvexElem& E:Setup->AggGeom.ConvexElems)
        {
            const auto& C=E.GetChaosConvexMesh(); if (!C) { AddError(B->GetName()+TEXT(" missing cooked shape")); return false; }
            for (const FVector& V:E.VertexData)
            {
                Chaos::FVec3 N; const double Phi=C->PhiWithNormal(Chaos::FVec3(V),N);
                if (Phi>Worst) { Worst=Phi; WorstBody=B->GetName(); }
            }
        }
    }
    AddInfo(FString::Printf(TEXT("Original input-to-cooked convex surface: max outside=%.9f cm body=%s"),Worst,*WorstBody));
    TestTrue(TEXT("Whole measured input hull is represented by the actual cooked convex"),Worst<.01);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1RecordedSupportTest,
    "FREQUENCY.SC1.Physics.RecordedLiveContactSupport", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1RecordedSupportTest::RunTest(const FString& Parameters)
{
    FString Replay; if (!FParse::Value(FCommandLine::Get(),TEXT("SC1SupportReplay="),Replay)) { AddInfo(TEXT("No recorded snapshot requested; physical acquisition is exercised separately.")); return true; }
    FString Text; if (!FFileHelper::LoadFileToString(Text,*Replay)) return false;
    TSharedPtr<FJsonObject> Data; if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Data)) return false;
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    FTestWorldWrapper W; if (!W.CreateTestWorld(EWorldType::Game)) return false; auto* World=W.GetTestWorld(); World->bShouldSimulatePhysics=true;
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source); auto& Row=Catalog->Rows.AddDefaulted_GetRef(); Row.RoleId=TEXT("loaded_cargo_barge");
    Row.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath); Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Why; if (!Source->EnsureCargoBedReady(&Why)) { AddError(Why); return false; }
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>(); Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!W.BeginPlayInTestWorld()) return false;
    // Finish native particle creation before replaying the saved dynamic transforms.
    if (!W.TickTestWorld(1.f/120.f)) return false;
    TMap<FString,UPrimitiveComponent*> Units; for (auto* B:Source->GetCargoUnits()) Units.Add(B->GetName(),B);
    // Test initialization only: reproduce the exact stopped live state to test contact queries.
    // This replay cannot qualify pickup or count a transfer.
    for (const auto& V:Data->GetArrayField(TEXT("poses")))
    {
        const auto& A=V->AsArray(); auto* B=Units.FindRef(A[0]->AsString()); if (!B) return false;
        B->SetWorldLocationAndRotation(FVector(A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber()),
            FRotator(A[4]->AsNumber(),A[5]->AsNumber(),A[6]->AsNumber()),false,nullptr,ETeleportType::TeleportPhysics);
    }
    const FVector Hinge(-1740,500,443.950646); AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=0; Hint.ClawYawDeg=0;
    if (!Crane->SolveAnchorPose(Hinge-FVector(0,0,27),Hint,Pose)) return false; Crane->ApplyPose(Pose); Crane->SetJawCollision(true);
    const FVector Before=Units.FindRef(TEXT("BulkCargo_340"))->GetComponentLocation();
    if (!W.TickTestWorld(1.f/120.f)) return false;
    const FVector After=Units.FindRef(TEXT("BulkCargo_340"))->GetComponentLocation();
    AddInfo(FString::Printf(TEXT("Replay pose sanity: before=%s after=%s displacement=%.4f cm"),*Before.ToString(),*After.ToString(),FVector::Distance(Before,After)));
    TestTrue(TEXT("Native replay preserves the measured body position"),FVector::Distance(Before,After)<2.5);
    FreqSC1Load::FBowl Bowl; Bowl.Radius=260; Bowl.HalfV=162; Bowl.CollisionPanelDegrees=4; Bowl.HeapClearanceTop=65; Bowl.EndPlateOuterHalfV=167;
    TArray<UPrimitiveComponent*> Inside;
    for (auto* B:Source->GetCargoUnits())
    {
        FreqSC1Load::FObservedHull H; auto* Setup=B->GetBodySetup(); H.SolidCm3=Setup->AggGeom.GetScaledVolume(FVector::OneVector);
        for (const auto& E:Setup->AggGeom.ConvexElems) for (const FVector& V:E.VertexData) H.Points.Add(B->GetComponentTransform().TransformPosition(E.GetTransform().TransformPosition(V))-Hinge);
        if (FreqSC1Load::HullInsideBowl(Bowl,H)) Inside.Add(B);
    }
    TestTrue(TEXT("Recorded unsupported original remains in the measured bowl"),Inside.Contains(Units.FindRef(TEXT("BulkCargo_340"))));
    const bool Supported=Crane->GetTransfer()->HasPresentBowlSupport(Inside,Why);
    AddInfo(FString::Printf(TEXT("Recorded live state: contained=%d supported=%d why=%s; no acquisition credit"),Inside.Num(),Supported,*Why));
    TestTrue(TEXT("Current contacts connect the actual stopped live set to bowl support"),Supported);
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1BelowBowlTest,
    "FREQUENCY.SC1.Acquisition.LooseBelowBowlIsNotAStraddler", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1BelowBowlTest::RunTest(const FString& Parameters)
{
    using namespace FreqSC1Load;
    // Recorded live BulkCargo_113, in the hinge frame. Its one sharp corner is
    // 0.156 cm above the bevel, while the actual rounded body is wholly below it.
    const TArray<FVector> Points={
        FVector(32.57085408904059,6.001741627850719,-357.910608239313),
        FVector(56.25134163232105,-43.01550736910698,-312.4371475255393),
        FVector(25.01938363941565,18.03604346992504,-361.4190594730361),
        FVector(13.53172993273917,-39.24426919132202,-382.1315093088741),
        FVector(52.71037665156708,0.4384490412513902,-301.8129827209657),
        FVector(46.86320517175417,-52.29128502867363,-321.2627304843794),
        FVector(56.05541916001674,-44.15799028799997,-295.8864891359575),
        FVector(12.97166243496764,-41.58272994053695,-380.3410038030799),
        FVector(1.988345852459071,-18.79385740386787,-385.5489720750222),
        FVector(24.23701361789098,18.66008851754411,-357.0657044114715),
        FVector(10.21569509397265,-41.54203223672248,-381.447237094047),
        FVector(-32.64915838113846,-0.07370508324458847,-374.6354198410622),
        FVector(44.17569296415596,-54.19216890615297,-323.4578553415264),
        FVector(42.96618509995023,6.537371234821086,-298.6720860245308),
        FVector(34.62061038133283,-46.66072869555236,-278.5664488979086),
        FVector(-7.232579022955615,21.21753887419937,-331.4909941521288),
        FVector(18.57478281042582,-58.29680433695707,-302.6280452645723),
        FVector(40.22657615860085,6.224555927629046,-297.0184226624139),
        FVector(-35.29637890315223,-27.70464589240294,-362.5911195521842),
        FVector(-15.71780413477353,-50.95346304852846,-351.7319558350387),
        FVector(40.87532281050974,-0.7997709199286094,-292.7753913113478),
        FVector(27.72015268664542,-47.59547027662273,-280.163837537052),
        FVector(-0.4246052204838766,-58.25408751062522,-326.3723186158065),
        FVector(-5.14123327825835,-2.462350256934012,-300.7271524595435),
        FVector(-39.38688296513224,-13.05092862628027,-362.2871447361256),
        FVector(-19.51647162927816,-49.49199488302474,-342.5399525180823),
        FVector(14.63295174614036,-49.55550108995992,-262.6649069216368),
        FVector(-4.477646363040173,-65.11206873420784,-300.1062443294127),
        FVector(-38.90583118940405,-49.81119064957083,-361.120022706848),
        FVector(-48.26948258959117,3.37776277960345,-370.4295727762394),
        FVector(-29.88986890355551,27.83881117471196,-333.0088867188694),
        FVector(7.7661801127211,3.094683732274492,-267.4646461102836)
    };
    FTestWorldWrapper TestWorld; if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* W=TestWorld.GetTestWorld();
    AActor* A=W->SpawnActor<AActor>();
    auto* Body=NewObject<UProceduralMeshComponent>(A);
    A->SetRootComponent(Body); A->AddInstanceComponent(Body);
    Body->bUseComplexAsSimpleCollision=false; Body->bUseAsyncCooking=false;
    Body->AddCollisionConvexMesh(Points); Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Body->SetSimulatePhysics(true);
    IConsoleVariable* Margin=IConsoleManager::Get().FindConsoleVariable(TEXT("p.Chaos.Collision.MarginMax"));
    if (!Margin) { AddError(TEXT("Native convex margin control unavailable")); return false; }
    const float Previous=Margin->GetFloat(); Margin->Set(1.25f,ECVF_SetByCode);
    Body->RegisterComponent();
    const bool Began=TestWorld.BeginPlayInTestWorld(); Margin->Set(Previous,ECVF_SetByCode);
    if (!Began) return false;
    FBowl B; B.Radius=260.; B.HalfV=162.; B.CuttingFaceHalfU=110.; B.CuttingTipDrop=267.;
    FObservedHull Sharp; Sharp.Points=Points; Sharp.SolidCm3=1000.;
    TestFalse(TEXT("The loose original is never a whole contained or acquired load"),HullInsideBowl(B,Sharp));
    TestTrue(TEXT("Native rounded geometry proves the recorded original wholly below the bowl"),
        UFreqHarborScriptedTransferComponent::IsPhysicallyBelowBowl(Body,FTransform::Identity,B));
    Body->SetWorldLocation(FVector(0,0,2));
    TestFalse(TEXT("A body crossing the physical cutting plane cannot be excluded as loose source"),
        UFreqHarborScriptedTransferComponent::IsPhysicallyBelowBowl(Body,FTransform::Identity,B));
    Body->SetWorldScale3D(FVector(1.01,1,1));
    TestFalse(TEXT("Unaccounted nonuniform scale cannot produce a separation certificate"),
        UFreqHarborScriptedTransferComponent::IsPhysicallyBelowBowl(Body,FTransform::Identity,B));
    TestFalse(TEXT("Missing original cannot produce a separation certificate"),
        UFreqHarborScriptedTransferComponent::IsPhysicallyBelowBowl(nullptr,FTransform::Identity,B));
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1CurrentTransformRetentionTest,
    "FREQUENCY.SC1.Retention.PhysicalCarryAndGravityRelease",EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1CurrentTransformRetentionTest::RunTest(const FString& Parameters)
{
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld(); World->bShouldSimulatePhysics=true;
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) return false;
    auto* Controller=Crane->GetTransfer();
    Controller->CurrentRecordIndex=Controller->Records.AddDefaulted();
    const auto SetPose=[&](const FVector& Anchor,double Yaw,double Jaw)
    {
        auto Hint=Crane->GetPose(); Hint.ClawYawDeg=Yaw; Hint.JawDeg=Jaw;
        AFreqHarborScriptedCraneActor::FPose Pose;
        if (!Crane->SolveAnchorPose(Anchor,Hint,Pose)) return false;
        Crane->ApplyPose(Pose); return true;
    };
    if (!SetPose(FVector(-1680,530,450),0,0)) return false;
    Crane->SetJawCollision(true);
    const auto MakeOriginal=[&](const TCHAR* Name,const FVector& Location)
    {
        auto* Actor=World->SpawnActor<AActor>();
        auto* Body=NewObject<UProceduralMeshComponent>(Actor,Name);
        Actor->SetRootComponent(Body); Actor->AddInstanceComponent(Body);
        Body->bUseComplexAsSimpleCollision=false; Body->bUseAsyncCooking=false;
        TArray<FVector> Points;
        for (double X:{-20.,20.}) for (double Y:{-25.,25.}) for (double Z:{-30.,30.}) Points.Add(FVector(X,Y,Z));
        Body->AddCollisionConvexMesh(Points); Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
        Body->SetWorldLocationAndRotation(Location,FRotator(8,17,-5));
        Body->SetSimulatePhysics(true); Body->SetEnableGravity(true); Body->RegisterComponent();
        return Body;
    };
    const FVector Inside=Crane->GetCarryAnchor()->GetComponentLocation()+FVector(-45,16,-90);
    auto* Body=MakeOriginal(TEXT("RetainedOriginal"),Inside);
    auto* Loose=MakeOriginal(TEXT("UnselectedOriginal"),Inside+FVector(800,0,0));
    FString Why;
    Body->SetPhysicsLinearVelocity(FVector(30,0,0));
    TestFalse(TEXT("Still-moving cargo must not pass the production settling prerequisite"),Controller->IsOriginalAtRest(Body,Why));
    TestTrue(TEXT("Settling rejection reports actual motion separately from physics state"),Why.Contains(TEXT("still settling")));
    for (int I=0;I<300;++I) if (!TestWorld.TickTestWorld(1.f/60.f)) return false;
    if (!TestTrue(TEXT("The original settles on the actual closed jaw collision"),Controller->IsOriginalAtRest(Body,Why)))
    { AddError(Why); return false; }
    UFreqHarborScriptedTransferComponent::FBodySnapshot Snapshot;
    Snapshot.Body=Body; Snapshot.CargoId=Body->GetFName(); Snapshot.CapturedMassKg=Body->GetMass();
    Controller->Active.Add(Snapshot);
    TestFalse(TEXT("A load without full-scoop qualification cannot activate capture"),Controller->CaptureSelectedLoad());
    Controller->CurrentBite.bQualified=true;
    const FTransform Before=Body->GetComponentTransform(), LooseBefore=Loose->GetComponentTransform();
    const double Mass=Body->GetMass();
    if (!TestTrue(TEXT("Closed contained original qualifies for physical carry"),Controller->CaptureSelectedLoad())) return false;
    TestTrue(TEXT("Capture leaves the contact-produced transform unchanged"),Body->GetComponentTransform().Equals(Before,1.e-5));
    // Since 2026-10-25 capture creates no carry constraint: the setup's "heldBy" is closed jaw geometry, blocking contact,
    // friction and the physical hinge latch only. Assert that design (no hidden joint holds the cargo).
    TestFalse(TEXT("No carry constraint holds the qualified original; the closed jaws and hinge latch carry it"),
        Controller->Active[0].CarryConstraint.IsValid() || Controller->bCarryConstraintsActive);
    TestTrue(TEXT("Cargo remains simulated, blocking and gravity loaded"),Body->IsSimulatingPhysics()
        && Body->IsGravityEnabled() && !Body->GetAttachParent() && Body->GetCollisionEnabled()==ECollisionEnabled::QueryAndPhysics);
    TestTrue(TEXT("Capture leaves unselected cargo alone"),Loose->GetComponentTransform().Equals(LooseBefore,1.e-5)
        && Loose->IsSimulatingPhysics() && !Loose->GetAttachParent());
    bool bHeld=true;
    for (int I=1;I<=240;++I)
    {
        const double T=I/240., E=T*T*(3.-2.*T);
        if (!SetPose(FVector(-1680-350*E,530-150*E,450+700*E),35*E,0)) return false;
        if (!TestWorld.TickTestWorld(1.f/60.f)) return false;
        if (!Controller->VerifyRetained(Why) || !Body->IsSimulatingPhysics() || Body->GetAttachParent()) { bHeld=false; break; }
    }
    TestTrue(TEXT("The qualified original is retained at its acquired pose through a full-height lift, translation and yaw"),bHeld);
    if (!bHeld) { AddError(Why); return false; }
    TestTrue(TEXT("Same original mass survives carry"),FMath::IsNearlyEqual(double(Body->GetMass()),Mass,.001));
    Controller->Active[0].Body.Reset();
    TestFalse(TEXT("A lost original still invalidates carry"),Controller->VerifyRetained(Why));
    Controller->Active[0].Body=Body;
    TestFalse(TEXT("Closed jaws cannot claim release"),Controller->ReleaseSelectedLoad());
    TestTrue(TEXT("Production opening releases the physical grip before rotating the jaws"),Controller->BeginLoadOpening());
    TestFalse(TEXT("No cargo carry constraint remains during jaw opening"),Controller->Active[0].CarryConstraint.IsValid());
    for (int I=0;I<600 && Crane->MinimumJawOpening()<18.;++I)
    {
        SetPose(FVector(-2030,380,1150),35,66);
        if (!TestWorld.TickTestWorld(1.f/60.f)) return false;
    }
    const FTransform BeforeRelease=Body->GetComponentTransform();
    TestTrue(TEXT("Physical escape opening permits production release"),Controller->ReleaseSelectedLoad());
    TestFalse(TEXT("Release removes the carry constraint before gravity discharge"),Controller->Active[0].CarryConstraint.IsValid());
    TestTrue(TEXT("Release keeps continuous physics without a transform command"),Body->IsSimulatingPhysics()
        && Body->IsGravityEnabled() && !Body->GetAttachParent() && Body->GetComponentTransform().Equals(BeforeRelease,.001));
    for (int I=0;I<240;++I)
    {
        SetPose(FVector(-2030,380,1150),35,66);
        if (!TestWorld.TickTestWorld(1.f/60.f)) return false;
    }
    TestTrue(TEXT("The released original descends under gravity"),Body->GetComponentLocation().Z<BeforeRelease.GetLocation().Z-100.);
    TestTrue(TEXT("Released original preserves blocking collision and mass"),Body->GetCollisionEnabled()==ECollisionEnabled::QueryAndPhysics
        && FMath::IsNearlyEqual(double(Body->GetMass()),Mass,.001));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1DepletionSequenceTest,
    "FREQUENCY.SC1.Physics.DepletedAcquisitionSequence", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1DepletionSequenceTest::RunTest(const FString& Parameters)
{
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    using namespace FreqSC1Load;
    // Production acquisition (pickup selection, approach, descent, closure, separation and the unchanged fullness gate)
    // repeated against the source as each load physically leaves it. The first twelve-transfer failures were all at the
    // fourth pickup, after the dense central mound had been taken, so a single untouched-pile fixture cannot catch them.
    // The receiver is the only stand-in: a captured load is removed from the source exactly as a completed delivery
    // removes it. No original is moved, repacked or resized by selection, closure or the gate, and nothing here counts
    // as a delivery for the live ledger. The run stops at the first load the production gate rejects.
    int32 Loads=UFreqHarborScriptedTransferComponent::RequiredTransfers, Required=0; double SettleSeconds=15.; FString Tag=TEXT("baseline");
    FParse::Value(FCommandLine::Get(),TEXT("SC1DepletionLoads="),Loads);
    FParse::Value(FCommandLine::Get(),TEXT("SC1DepletionRequire="),Required);
    FParse::Value(FCommandLine::Get(),TEXT("SC1DepletionSettleSeconds="),SettleSeconds);
    FParse::Value(FCommandLine::Get(),TEXT("SC1DepletionTag="),Tag);
    Loads=FMath::Clamp(Loads,1,UFreqHarborScriptedTransferComponent::RequiredTransfers);
    // Closure-height law sensitivity: authored values unless overridden on the command line; always restored.
    struct FClosureLawGuard
    {
        double Rise=AFreqHarborScriptedCraneActor::SourceExtractionRiseCm, Outer=AFreqHarborScriptedCraneActor::OuterClearanceCm,
            Stall=AFreqHarborScriptedCraneActor::MaxStallExtractionCm, Floor=UFreqHarborScriptedTransferComponent::SourceFloorGuardCm;
        int32 AcqPos=UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations, AcqVel=UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations;
        ~FClosureLawGuard()
        {
            AFreqHarborScriptedCraneActor::SourceExtractionRiseCm=Rise; AFreqHarborScriptedCraneActor::OuterClearanceCm=Outer;
            AFreqHarborScriptedCraneActor::MaxStallExtractionCm=Stall; UFreqHarborScriptedTransferComponent::SourceFloorGuardCm=Floor;
            UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations=AcqPos; UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations=AcqVel;
        }
    } ClosureLawGuard;
    FParse::Value(FCommandLine::Get(),TEXT("SC1RiseCm="),AFreqHarborScriptedCraneActor::SourceExtractionRiseCm);
    FParse::Value(FCommandLine::Get(),TEXT("SC1OuterClearanceCm="),AFreqHarborScriptedCraneActor::OuterClearanceCm);
    FParse::Value(FCommandLine::Get(),TEXT("SC1MaxStallCm="),AFreqHarborScriptedCraneActor::MaxStallExtractionCm);
    FParse::Value(FCommandLine::Get(),TEXT("SC1FloorGuardCm="),UFreqHarborScriptedTransferComponent::SourceFloorGuardCm);
    // Cost/convergence measurement only (restored on exit), as in the sequence fixture.
    FParse::Value(FCommandLine::Get(),TEXT("SC1AcqPosIters="),UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations);
    FParse::Value(FCommandLine::Get(),TEXT("SC1AcqVelIters="),UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations);
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld(); World->bShouldSimulatePhysics=true;
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source);
    auto& SourceRow=Catalog->Rows.AddDefaulted_GetRef(); SourceRow.RoleId=TEXT("loaded_cargo_barge");
    SourceRow.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath);
    if (SourceRow.MeshSoft.IsNull()) { AddError(TEXT("Authored source hull unavailable")); return false; }
    Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Failure;
    if (!Source->EnsureCargoBedReady(&Failure)) { AddError(Failure); return false; }
    // Optional authored arrangement for what-if measurement only: the same identities at poses written by the offline
    // authoring test (FREQUENCY.Authoring.SourcePacking), applied through the barge-local transform the production bed uses.
    // The checked-in packing table is untouched; without the switch the production arrangement runs.
    FString PackingCsv;
    if (FParse::Value(FCommandLine::Get(),TEXT("SC1PackingCsv="),PackingCsv))
    {
        TArray<FString> Lines; const TArray<UPrimitiveComponent*> Units=Source->GetCargoUnits();
        if (!FFileHelper::LoadFileToStringArray(Lines,*PackingCsv) || Lines.Num()!=Units.Num()+1) { AddError(TEXT("Packing file unreadable or not one row per original")); return false; }
        for (int32 I=0;I<Units.Num();++I)
        {
            TArray<FString> V; Lines[I+1].ParseIntoArray(V,TEXT(","),false);
            if (V.Num()!=8 || V[0]!=Units[I]->GetName()) { AddError(FString::Printf(TEXT("Packing row %d does not match %s"),I+1,*Units[I]->GetName())); return false; }
            Units[I]->SetRelativeLocation(FVector(FCString::Atod(*V[1]),FCString::Atod(*V[2]),FCString::Atod(*V[3])));
            Units[I]->SetRelativeRotation(FRotator(FCString::Atod(*V[4]),FCString::Atod(*V[5]),FCString::Atod(*V[6])));
        }
        AddInfo(TEXT("What-if arrangement applied from ")+PackingCsv);
    }
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) { TestWorld.ForwardErrorMessages(this); return false; }
    // Optional floor what-if for measurement only: -SC1FloorThicknessCm=T thickens this test world's source floor
    // collision downward into the hull space, keeping its top surface where it is. Production geometry is untouched.
    double FloorThicknessCm=0.;
    if (FParse::Value(FCommandLine::Get(),TEXT("SC1FloorThicknessCm="),FloorThicknessCm) && FloorThicknessCm>12.)
    {
        TArray<UStaticMeshComponent*> Meshes; Source->GetComponents(Meshes);
        UStaticMeshComponent* Floor=nullptr;
        for (UStaticMeshComponent* M:Meshes) if (M && M->GetName()==TEXT("WorkingHoldFloor")) Floor=M;
        if (!Floor) { AddError(TEXT("Source floor component unavailable for the thickness what-if")); return false; }
        const FVector Scale=Floor->GetRelativeScale3D(), Location=Floor->GetRelativeLocation();
        const double Top=Location.Z+Scale.Z*50.;
        Floor->SetRelativeScale3D(FVector(Scale.X,Scale.Y,FloorThicknessCm/100.));
        Floor->SetRelativeLocation(FVector(Location.X,Location.Y,Top-FloorThicknessCm*.5));
        AddInfo(FString::Printf(TEXT("What-if source floor collision thickness %.1f cm, top unchanged at local %.2f cm"),FloorThicknessCm,Top));
    }
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source;
    if (!Controller->LoadPlan(Failure) || !Controller->ComputeFullScoopReference()) { AddError(Failure); return false; }
    AddInfo(FString::Printf(TEXT("Closure law: rise=%.1f outer_clearance=%.1f max_stall=%.1f cm"),AFreqHarborScriptedCraneActor::SourceExtractionRiseCm,
        AFreqHarborScriptedCraneActor::OuterClearanceCm,AFreqHarborScriptedCraneActor::MaxStallExtractionCm));
    Controller->RunId=FString::Printf(TEXT("FIXTURE-DEPLETION-%s"),*Tag);
    Controller->LedgerPath=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("FreqScriptedCrane"),FString::Printf(TEXT("depletion-%s"),*Tag));
    const FString SummaryPath=Controller->LedgerPath+TEXT(".depletion.jsonl");
    IFileManager::Get().Delete(*(Controller->LedgerPath+TEXT(".acquisition.jsonl")),false,true,true);
    IFileManager::Get().Delete(*(Controller->LedgerPath+TEXT(".closure.jsonl")),false,true,true);
    IFileManager::Get().Delete(*SummaryPath,false,true,true);
    // Tick rate is a parameter so a result can be checked for sensitivity to frame timing (the live editor does not run at 15 Hz).
    double TickHz=15.; FParse::Value(FCommandLine::Get(),TEXT("SC1TickHz="),TickHz); TickHz=FMath::Clamp(TickHz,10.,120.);
    const float Dt=float(1./TickHz);
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=66; Hint.ClawYawDeg=0;
    const auto SetPose=[&](const FVector& Anchor,double Jaw,double Yaw)
    {
        Hint.JawDeg=Jaw; Hint.ClawYawDeg=Yaw;
        if (!Crane->SolveAnchorPose(Anchor,Hint,Pose)) return false;
        Crane->ApplyPose(Pose); return true;
    };
    if (!SetPose(Controller->ParkAnchor,66,0)) { AddError(TEXT("Park pose is unreachable")); return false; }
    Crane->SetJawCollision(true);
    for (int32 I=0;I<FMath::RoundToInt(6./Dt);++I) if (!TestWorld.TickTestWorld(Dt)) return false; // settle the authored bed, as the other fixtures do
    const auto Json=[](FString S){ S.ReplaceInline(TEXT("\""),TEXT("'")); S.ReplaceInline(TEXT("\n"),TEXT(" ")); return S; };
    // Floor crossing: an original whose cooked hull reaches more than 20 cm below the hold floor top has been driven
    // into or through the 12 cm floor plate. Counted over every original still in the source barge.
    const auto BelowFloor=[&](FString& OutIds)
    {
        int32 N=0; const double FloorTop=Controller->SourceFloorTopZ();
        for (UPrimitiveComponent* B:Source->GetCargoUnits())
        {
            if (!B || Controller->DeliveredCargo.Contains(B->GetFName())) continue;
            FreqSC1Load::FParcelShape Shape; if (!UFreqHarborScriptedTransferComponent::ParcelShapeOf(B,Shape)) continue;
            double Lowest=TNumericLimits<double>::Max();
            for (const FVector& V:Shape.HullPoints) Lowest=FMath::Min(Lowest,B->GetComponentTransform().TransformPosition(V).Z);
            if (Lowest<FloorTop-20.) { ++N; OutIds+=B->GetName()+TEXT(" "); }
        }
        return N;
    };
    FString InitialBelowIds; const int32 InitialBelow=BelowFloor(InitialBelowIds);
    AddInfo(FString::Printf(TEXT("Originals below the source floor before the first pickup: %d %s"),InitialBelow,*InitialBelowIds));
    int32 Qualified=0, WorstBelow=InitialBelow; FString FirstFailure; double TotalMassKg=0.;
    for (int32 Load=0;Load<Loads;++Load)
    {
        if (!Controller->BeginNextPendingTransfer())
        {
            FirstFailure=FString::Printf(TEXT("load %d: pickup selection failed: %s"),Load+1,Controller->Records.IsEmpty()?TEXT("no record"):*Controller->Records.Last().FaultReason);
            break;
        }
        const int32 RecordIndex=Controller->CurrentRecordIndex;
        const FString TransferId=Controller->Plan[Controller->CurrentEntry].TransferId.ToString();
        const double Started=World->GetTimeSeconds();
        bool bCaptured=false;
        for (int32 I=0;I<int32(800./Dt);++I) // at most 800 simulated seconds per pickup
        {
            if (!TestWorld.TickTestWorld(Dt)) return false;
            Controller->StateSeconds+=Dt;
            Controller->PlayFixedPoseSegment(Dt);
            if (Controller->bCaptureComplete) { bCaptured=true; break; }
            if (Controller->State==EScriptedTransferState::RejectingLoad || Controller->State==EScriptedTransferState::RecoverableFault) break;
        }
        const FScriptedTransferRecord Rec=Controller->Records[RecordIndex];
        const double HingeZ=Crane->GetClosedBowlTransform().GetLocation().Z;
        const double LipGap=HingeZ-267.-Controller->SourceFloorTopZ();
        const TCHAR* Outcome=bCaptured?TEXT("captured"):Controller->State==EScriptedTransferState::RejectingLoad?TEXT("rejected"):TEXT("fault");
        FString BelowIds; const int32 Below=BelowFloor(BelowIds); WorstBelow=FMath::Max(WorstBelow,Below);
        const FString Line=FString::Printf(TEXT("{\"load\":%d,\"transfer\":\"%s\",\"attempt\":%d,\"outcome\":\"%s\",\"why\":\"%s\",\"fault\":\"%s\",\"siteXcm\":%.1f,\"siteYcm\":%.1f,\"yawDeg\":%.1f,\"members\":%d,\"seated\":%d,\"solidM3\":%.4f,\"bulkFill\":%.4f,\"rimCover\":%.4f,\"meanBelowRimCm\":%.1f,\"lower\":%.4f,\"middle\":%.4f,\"upper\":%.4f,\"hingeZ\":%.2f,\"lipGapCm\":%.2f,\"simSeconds\":%.1f,\"completed\":%d,\"floorGuardTicks\":%d,\"floorCompressionMaxCm\":%.2f,\"belowFloor\":%d,\"belowFloorIds\":\"%s\"}\n"),
            Load+1,*TransferId,Rec.AttemptIndex,Outcome,*Json(Rec.QualifyWhy),*Json(Rec.FaultReason),Rec.PickupAnchorCm.X,Rec.PickupAnchorCm.Y,Rec.ClawYawDeg,
            Rec.CargoIds.Num(),Rec.Fill.Seated,Rec.Fill.SolidM3,Rec.Fill.BulkFill,Rec.Fill.RimCover,Rec.Fill.MeanBelowRimCm,
            Rec.Fill.LowerOccupancy,Rec.Fill.MiddleOccupancy,Rec.Fill.UpperOccupancy,HingeZ,LipGap,World->GetTimeSeconds()-Started,Qualified,
            Rec.FloorGuardTicks,Rec.FloorCompressionMaxCm,Below,*BelowIds.TrimEnd());
        FFileHelper::SaveStringToFile(Line,*SummaryPath,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,&IFileManager::Get(),FILEWRITE_Append);
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 depletion fixture: %s"),*Line.TrimEnd());
        AddInfo(Line.TrimEnd());
        if (!bCaptured)
        {
            FirstFailure=FString::Printf(TEXT("load %d (%s): %s %s"),Load+1,*TransferId,Outcome,Rec.QualifyWhy.IsEmpty()?*Rec.FaultReason:*Rec.QualifyWhy);
            break;
        }
        // Receiver stand-in: the captured originals leave the source exactly as a completed delivery removes them.
        Controller->BeginLoadOpening(); // physical jaw latch only; no carry constraint exists
        Controller->RestoreLoadOverrides();
        Controller->SetAcquisitionCCD(false);
        int32 Slot=0; double Mass=0.;
        for (auto& S:Controller->Active)
            if (UPrimitiveComponent* B=S.Body.Get())
            {
                Mass+=B->GetMass();
                Controller->DeliveredCargo.Add(S.CargoId);
                B->SetSimulatePhysics(false);
                B->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                B->SetWorldLocation(FVector(-300000.+300.*(Slot%48),300000.+300.*(Slot/48),-60000.),false,nullptr,ETeleportType::TeleportPhysics);
                ++Slot;
            }
        TotalMassKg+=Mass;
        Controller->Ledger.Commit(Controller->Plan[Controller->CurrentEntry].TransferId,true,EDelivery::Complete);
        Controller->CurrentRecord().Outcome=TEXT("committed");
        Controller->Active.Reset(); Controller->Queue.Reset(); Controller->bCaptureComplete=false; Controller->bLoadRetained=false;
        Controller->SetState(EScriptedTransferState::Returning);
        ++Qualified;
        // Reopen over the source and withdraw to carry height, then give the disturbed pile the time the real crossing gives it.
        const FVector Here=Controller->CurrentAnchor(); const double Yaw=Controller->CurrentYaw();
        for (int32 I=0;I<FMath::RoundToInt(12./Dt) || (Crane->MinimumJawOpening()<65.7 && I<FMath::RoundToInt(28./Dt));++I)
        {
            const double E=FMath::Min(1.,I*Dt/6.);
            if (!SetPose(FVector(Here.X,Here.Y,FMath::Lerp(Here.Z,Controller->CarryAnchorZ,E*E*(3.-2.*E))),66,Yaw)) { AddError(TEXT("Withdrawal pose unreachable")); return false; }
            if (!TestWorld.TickTestWorld(Dt)) return false;
        }
        for (int32 I=0;I<FMath::RoundToInt(SettleSeconds/Dt);++I)
        {
            SetPose(FVector(Here.X,Here.Y,Controller->CarryAnchorZ),66,Yaw);
            if (!TestWorld.TickTestWorld(Dt)) return false;
        }
    }
    AddInfo(FString::Printf(TEXT("Depleted-source acquisition: qualified_first_attempt_loads=%d of %d requested; total_mass_kg=%.0f; first_failure=%s"),
        Qualified,Loads,TotalMassKg,FirstFailure.IsEmpty()?TEXT("none"):*FirstFailure));
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 depletion fixture result: tag=%s qualified=%d requested=%d below_floor=%d first_failure=%s"),*Tag,Qualified,Loads,WorstBelow,FirstFailure.IsEmpty()?TEXT("none"):*FirstFailure);
    if (Required>0) TestTrue(FString::Printf(TEXT("The depleted source supplies %d first-attempt full loads"),Required),Qualified>=Required);
    TestEqual(TEXT("No acquisition drives an original into or through the source floor"),WorstBelow,InitialBelow);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1PhysicalSequenceTest,
    "FREQUENCY.SC1.Sequence.PhysicalTwelveFromProductionController", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1PhysicalSequenceTest::RunTest(const FString& Parameters)
{
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ receiving hull: authored hopper mesh is unavailable; the berth has no hull"),EAutomationExpectedErrorFlags::Contains,1); // deferred fixture assigns its hull immediately after construction
    using namespace FreqSC1Load;
    // The whole route (selection, approach, closure, qualification, lift, carry across the water gap, lowering, release,
    // withdrawal, receiver support, once-only commit, return) driven by the controller's own tick against the production
    // source bed and a receiving barge, with no stand-in anywhere but the missing harbour scenery. Headless evidence for a
    // candidate before the watched run; it neither replaces that run nor counts toward the live ledger.
    FString Tag=TEXT("sequence"); const int32 Required=12; double MaxSeconds=3000.;
    const bool bFullPickup=FParse::Param(FCommandLine::Get(),TEXT("SC1RequireFullPickup"));
    FParse::Value(FCommandLine::Get(),TEXT("SC1SequenceTag="),Tag);
    FParse::Value(FCommandLine::Get(),TEXT("SC1SequenceMaxSeconds="),MaxSeconds);
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld(); World->bShouldSimulatePhysics=true;
    UStaticMesh* HullMesh=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath);
    if (!HullMesh) { AddError(TEXT("Authored hopper hull unavailable")); return false; }
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source);
    auto& SourceRow=Catalog->Rows.AddDefaulted_GetRef(); SourceRow.RoleId=TEXT("loaded_cargo_barge");
    SourceRow.MeshSoft=HullMesh;
    Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Failure;
    if (!Source->EnsureCargoBedReady(&Failure)) { AddError(Failure); return false; }
    // The receiving barge as the harbour places it: hold centred between the twelve release anchors (x -6300, y 374),
    // hull origin such that the hold floor top is the setup's receiverFloorTopZ (179.2 cm).
    auto* Receiver=World->SpawnActor<AFrequencyHarborEmptyBargeActor>(AFrequencyHarborEmptyBargeActor::StaticClass(),
        FTransform(FRotator::ZeroRotator,FVector(-6300.,374.,0.)));
    Receiver->GetBargeMeshSlot()->SetStaticMesh(HullMesh);
    // Place the actor so the hold floor top, read through the accessor the controller itself uses, is exactly 179.2 cm.
    Receiver->SetActorLocation(Receiver->GetActorLocation()+FVector(0,0,179.2-(Receiver->GetHoldFloorSurfaceWorldZ()+12.)));
    Receiver->EnsureHoldPhysics();
    AddInfo(FString::Printf(TEXT("Receiver: actor=%s hold_floor_top_z=%.2f"),*Receiver->GetActorLocation().ToCompactString(),Receiver->GetHoldFloorSurfaceWorldZ()+12.));
    if (!Receiver->HasBlockingHold()) { AddError(TEXT("Receiver has no blocking hold")); return false; }
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) { TestWorld.ForwardErrorMessages(this); return false; }
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source; Controller->Receiver=Receiver;
    if (!Controller->LoadPlan(Failure) || !Controller->ComputeFullScoopReference()) { AddError(Failure); return false; }
    Controller->RunId=FString::Printf(TEXT("FIXTURE-SEQUENCE-%s"),*Tag);
    Controller->LedgerPath=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("FreqScriptedCrane"),FString::Printf(TEXT("sequence-%s"),*Tag));
    const FString SummaryPath=Controller->LedgerPath+TEXT(".sequence.jsonl");
    IFileManager::Get().Delete(*(Controller->LedgerPath+TEXT(".acquisition.jsonl")),false,true,true);
    IFileManager::Get().Delete(*(Controller->LedgerPath+TEXT(".closure.jsonl")),false,true,true);
    IFileManager::Get().Delete(*SummaryPath,false,true,true);
    const double TickHz=15.;
    const float Dt=float(1./TickHz);
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=66; Hint.ClawYawDeg=0;
    if (!Crane->SolveAnchorPose(Controller->ParkAnchor,Hint,Pose)) { AddError(TEXT("Park pose is unreachable")); return false; }
    Crane->ApplyPose(Pose); Crane->SetJawCollision(true);
    TestTrue(TEXT("Production acquisition uses the requested collision-shape pose path"),Crane->IsPresetJawPath() && !Crane->ArePhysicsJawsReady());
    for (int32 I=0;I<FMath::RoundToInt(6./Dt);++I) if (!TestWorld.TickTestWorld(Dt)) return false; // settle the authored bed, as the other fixtures do
    // The controller arms itself only in the named level; arm it here and let its own tick run the route.
    Controller->bArmed=true; Controller->bSequenceStarted=true; Controller->SetComponentTickEnabled(true);
    if (!Controller->BeginNextPendingTransfer()) { AddError(TEXT("First pickup selection failed")); return false; }
    // Regress the real production queue's open-to-close handoff. The previous
    // open-lip offset queued a pose where the closed bowl would cross the floor;
    // reaching it required a locked-open plunge before the gather phase existed.
    const auto* PickupSegment=Controller->Queue.FindByPredicate([](const auto& Segment)
        { return Segment.Phase==TEXT("LowerToPick"); });
    if (!PickupSegment) { AddError(TEXT("Production queue has no LowerToPick segment")); return false; }
    const double HandoffClosedBottomZ=PickupSegment->B.Z+AFreqHarborScriptedCraneActor::AnchorBelowHinge()
        -AFreqHarborScriptedCraneActor::JawLowestDropCm(0.);
    if (!TestTrue(TEXT("The production queue ends straight descent at the locked closure-floor height"),
        FMath::IsNearlyEqual(HandoffClosedBottomZ, 177.950646, .001))) return false;
    TestTrue(TEXT("The descent holds the selected spot and open pose"),
        FMath::IsNearlyEqual(PickupSegment->A.X, PickupSegment->B.X)
        && FMath::IsNearlyEqual(PickupSegment->A.Y, PickupSegment->B.Y)
        && FMath::IsNearlyEqual(PickupSegment->B.X, Controller->CurrentBite.Centre.X)
        && FMath::IsNearlyEqual(PickupSegment->B.Y, Controller->CurrentBite.Centre.Y)
        && PickupSegment->JawFrom == Controller->JawOpen && PickupSegment->JawTo == Controller->JawOpen);
    const TArray<UPrimitiveComponent*> Originals = Source->GetCargoUnits();
    TestEqual(TEXT("The replacement grain roster is complete"), Originals.Num(), AFrequencyHarborLoadedCargoBargeActor::CargoUnitCount);
    TestTrue(TEXT("The pre-replacement full-load volume threshold is unchanged"), FMath::IsNearlyEqual(Controller->FullRef.MinSolidM3(),12.241460374999999,1.e-10));
    TestTrue(TEXT("The pre-replacement fill reference is unchanged"), FMath::IsNearlyEqual(Controller->FullRef.Reference.BulkFill,.620174880775745,1.e-12)
        && FMath::IsNearlyEqual(Controller->FullRef.Reference.RimCover,.5616698292220114,1.e-12));
    TArray<UProceduralMeshComponent*> SourceMeshes; Source->GetComponents(SourceMeshes);
    for (const auto* Body:SourceMeshes) TestFalse(TEXT("No former rock cargo component remains"),Body->GetName().StartsWith(TEXT("BulkCargo_")));
    TMap<FName, double> OriginalMasses;
    for (UPrimitiveComponent* Body : Originals) OriginalMasses.Add(Body->GetFName(), Body->GetBodyInstance()->GetBodyMass());
    const double Started=World->GetTimeSeconds(); int32 LastReported=0;
    for (int32 I=0;I<int32(MaxSeconds/Dt);++I)
    {
        if (!TestWorld.TickTestWorld(Dt)) return false;
        const EScriptedTransferState S=Controller->State;
        if (Controller->GetCompletedTransfers()!=LastReported)
        {
            LastReported=Controller->GetCompletedTransfers();
            UE_LOG(LogTemp,Display,TEXT("FREQ SC1 sequence fixture: completed=%d/12 sim_seconds=%.1f"),LastReported,World->GetTimeSeconds()-Started);
        }
        if (bFullPickup && Controller->bCaptureComplete) break;
        if (S==EScriptedTransferState::AwaitingOwnerReview || S==EScriptedTransferState::RecoverableFault
            || S==EScriptedTransferState::RejectingLoad) break; // retain the first failed attempt
    }
    const EScriptedTransferState Final=Controller->State;
    if (bFullPickup)
    {
        TestTrue(TEXT("The production pickup captures a genuinely full contained supported load"),
            Controller->bCaptureComplete && Controller->Records.Num()==1 && Controller->Records[0].bQualifiedFull
            && Controller->CurrentBite.bQualified && Controller->Active.Num()>0);
        if (!Controller->bCaptureComplete)
            AddInfo(TEXT("Full pickup failed; no acceptance credit. ")+Controller->DescribeStatus());
    }
    FString Summary;
    for (const FScriptedTransferRecord& R:Controller->Records)
    {
        const FString Line=FString::Printf(TEXT("{\"transfer\":\"%s\",\"attempt\":%d,\"outcome\":\"%s\",\"fault\":\"%s\",\"lumps\":%d,\"solidM3\":%.3f,\"bulkFill\":%.3f,\"rimCover\":%.3f,\"capturedKg\":%.0f,\"deliveredKg\":%.0f,\"delivery\":\"%s\",\"deliveryWhy\":\"%s\",\"pickupX\":%.0f,\"pickupY\":%.0f,\"startedS\":%.1f,\"capturedS\":%.1f,\"releasedS\":%.1f,\"committedS\":%.1f}\n"),
            *R.TransferId.ToString(),R.AttemptIndex,*R.Outcome,*R.FaultReason.Replace(TEXT("\""),TEXT("'")),R.CargoIds.Num(),R.Fill.SolidM3,R.Fill.BulkFill,R.Fill.RimCover,
            R.CapturedMassKg,R.DeliveredMassKg,*R.Delivery,*R.DeliveryWhy.Replace(TEXT("\""),TEXT("'")),R.PickupAnchorCm.X,R.PickupAnchorCm.Y,
            R.StartedWorldSeconds-Started,R.CapturedWorldSeconds-Started,R.ReleasedWorldSeconds-Started,R.CommittedWorldSeconds-Started);
        Summary+=Line;
    }
    FFileHelper::SaveStringToFile(Summary,*SummaryPath,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    AddInfo(FString::Printf(TEXT("Physical sequence: completed=%d/12 final_state=%s sim_seconds=%.1f records=%d status=%s"),
        Controller->GetCompletedTransfers(),UFreqHarborScriptedTransferComponent::StateName(Final),World->GetTimeSeconds()-Started,
        Controller->Records.Num(),*Controller->DescribeStatus()));
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 sequence fixture result: tag=%s completed=%d final=%s"),*Tag,Controller->GetCompletedTransfers(),UFreqHarborScriptedTransferComponent::StateName(Final));
    if (!bFullPickup) TestTrue(FString::Printf(TEXT("The production controller completes %d full transfers headlessly"),Required),Controller->GetCompletedTransfers()>=Required);
    TestEqual(TEXT("No originals were created or removed"), Source->GetCargoUnits().Num(), Originals.Num());
    for (UPrimitiveComponent* Body : Source->GetCargoUnits())
    {
        const double* Mass = OriginalMasses.Find(Body->GetFName());
        TestTrue(TEXT("Every original keeps its identity and exact mass"), Mass && *Mass == Body->GetBodyInstance()->GetBodyMass());
    }
    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1GranularWhatIfTest,
    "FREQUENCY.SC1.Physics.GranularAcquisitionWhatIf", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1GranularWhatIfTest::RunTest(const FString& Parameters)
{
    AddExpectedErrorPlain(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedErrorPlain(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    using namespace FreqSC1Load;
    // Option A measurement (user decision 2026-10-26): inside a patch of the authored bed, each original is replaced by
    // n^3 grains of its own shape at 1/n scale that tile its volume, so the patch keeps exactly its mass and macro shape
    // with a finer grain. The production guarded acquisition then runs on it. Measurement only: the production roster,
    // packing table and gates are unchanged, and the full-scoop reference is computed from the authored parcels first.
    int32 Subdivision=2, Loads=1; double PatchRadius=550., SettleSeconds=20.; FString Tag=TEXT("granular");
    FVector2D PatchCentre(-161.16,215.588);   // the authored mound's world centre
    FParse::Value(FCommandLine::Get(),TEXT("SC1GrainSubdivision="),Subdivision);
    // -SC1GrainSplit=XxYxZ splits each original's box into X bands along its length, Y across, Z layers (uniform n by default).
    FIntVector Split(Subdivision,Subdivision,Subdivision);
    {
        FString SplitText; TArray<FString> Parts;
        if (FParse::Value(FCommandLine::Get(),TEXT("SC1GrainSplit="),SplitText) && SplitText.ParseIntoArray(Parts,TEXT("x")) == 3)
            Split=FIntVector(FCString::Atoi(*Parts[0]),FCString::Atoi(*Parts[1]),FCString::Atoi(*Parts[2]));
    }
    Split=FIntVector(FMath::Clamp(Split.X,1,4),FMath::Clamp(Split.Y,1,4),FMath::Clamp(Split.Z,1,4));
    Subdivision=Split.X*Split.Y*Split.Z;
    FParse::Value(FCommandLine::Get(),TEXT("SC1GrainPatchRadius="),PatchRadius);
    FParse::Value(FCommandLine::Get(),TEXT("SC1GrainSettleSeconds="),SettleSeconds);
    FParse::Value(FCommandLine::Get(),TEXT("SC1DepletionLoads="),Loads);
    FParse::Value(FCommandLine::Get(),TEXT("SC1DepletionTag="),Tag);
    {
        FString Centre, X, Y;
        if (FParse::Value(FCommandLine::Get(),TEXT("SC1GrainPatchCentre="),Centre) && Centre.Split(TEXT(":"),&X,&Y))
            PatchCentre=FVector2D(FCString::Atod(*X),FCString::Atod(*Y));
    }
    Loads=FMath::Clamp(Loads,1,12);
    // Cost attribution (measurement only): -SC1GrainPosIters= / -SC1GrainVelIters= replace the grains' 16/16 solver
    // iterations; -SC1GrainNotify=1 turns hit events on for every body (the pre-option-A behaviour) and =0 removes them
    // entirely, while the default follows production (events only in the acquisition neighbourhood); -SC1AcqPosIters= /
    // -SC1AcqVelIters= replace the 32/16 the controller gives that neighbourhood; -SC1GrainSettleOnly stops after the settle.
    int32 GrainPosIters=0, GrainVelIters=0, GrainNotify=-1;
    FParse::Value(FCommandLine::Get(),TEXT("SC1GrainPosIters="),GrainPosIters);
    FParse::Value(FCommandLine::Get(),TEXT("SC1GrainVelIters="),GrainVelIters);
    FParse::Value(FCommandLine::Get(),TEXT("SC1GrainNotify="),GrainNotify);
    const bool bSettleOnly=FParse::Param(FCommandLine::Get(),TEXT("SC1GrainSettleOnly"));
    struct FAcquisitionIterationGuard
    {
        int32 Pos=UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations, Vel=UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations;
        ~FAcquisitionIterationGuard()
        {
            UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations=Pos; UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations=Vel;
        }
    } AcquisitionIterationGuard;
    FParse::Value(FCommandLine::Get(),TEXT("SC1AcqPosIters="),UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations);
    FParse::Value(FCommandLine::Get(),TEXT("SC1AcqVelIters="),UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations);
    FTestWorldWrapper TestWorld;
    if (!TestWorld.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TestWorld.GetTestWorld(); World->bShouldSimulatePhysics=true;
    const FTransform SourcePose(FVector(0,374,55.450646));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source);
    auto& SourceRow=Catalog->Rows.AddDefaulted_GetRef(); SourceRow.RoleId=TEXT("loaded_cargo_barge");
    SourceRow.MeshSoft=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath);
    if (SourceRow.MeshSoft.IsNull()) { AddError(TEXT("Authored source hull unavailable")); return false; }
    Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    FString Failure;
    if (!Source->EnsureCargoBedReady(&Failure)) { AddError(Failure); return false; }
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TestWorld.BeginPlayInTestWorld()) { TestWorld.ForwardErrorMessages(this); return false; }
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source;
    if (!Controller->LoadPlan(Failure) || !Controller->ComputeFullScoopReference()) { AddError(Failure); return false; }
    AddInfo(FString::Printf(TEXT("Reference from the authored parcels (unchanged gates): %s"),*Controller->FullRef.ToString()));
    const double Dt=1./15.;
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=66; Hint.ClawYawDeg=0;
    const auto SetPose=[&](const FVector& Anchor,double Jaw,double Yaw)
    {
        Hint.JawDeg=Jaw; Hint.ClawYawDeg=Yaw;
        if (!Crane->SolveAnchorPose(Anchor,Hint,Pose)) return false;
        Crane->ApplyPose(Pose); return true;
    };
    if (!SetPose(Controller->ParkAnchor,66,0)) { AddError(TEXT("Park pose is unreachable")); return false; }
    Crane->SetJawCollision(true);
    for (int32 I=0;I<FMath::RoundToInt(6./Dt);++I) if (!TestWorld.TickTestWorld(Dt)) return false; // the authored bed settles first

    // Grain dimensions mirror the production builder (ParcelHalfLengthCm, ParcelHalfWidthCm, ParcelBodyHeightCm).
    const auto HalfLength=[](int32 I){ return .85*(70.+2.*(I%5)); };
    const auto HalfWidth=[](int32 I){ return .85*(52.+2.*((I*3)%4)); };
    const auto BodyHeight=[](int32 I){ return .85*(76.8+6.4*((I*5)%4)); };
    // Since option A the production roster is itself grains of the authored parcels (GrainSplit*); a further split here
    // starts from each body's own shape index and scale, so the replaced mass is still exactly preserved.
    using ASource=AFrequencyHarborLoadedCargoBargeActor;
    const FVector RosterScale(1./ASource::GrainSplitX,1./ASource::GrainSplitY,1./ASource::GrainSplitZ);
    const TArray<UPrimitiveComponent*> Authored=Source->GetCargoUnits();
    TArray<UProceduralMeshComponent*> Roster; int32 Replaced=0; double PatchMassKg=0., GrainMassKg=0.;
    const FVector Scale=RosterScale*FVector(1./Split.X,1./Split.Y,1./Split.Z);
    for (int32 Index=0;Index<Authored.Num();++Index)
    {
        auto* Original=Cast<UProceduralMeshComponent>(Authored[Index]);
        if (!Original) continue;
        const FVector C=Original->Bounds.Origin;
        if (Subdivision==1 || FVector2D::Distance(FVector2D(C.X,C.Y),PatchCentre)>PatchRadius) { Roster.Add(Original); continue; }
        // The grains tile the original's own local box: X bands along its length, Y across, Z layers from its base.
        const FTransform T=Original->GetComponentTransform();
        PatchMassKg+=Original->GetMass();
        const int32 ShapeIndex=ASource::AuthoredParcelOf(Index);
        for (int32 IX=0;IX<Split.X;++IX) for (int32 IY=0;IY<Split.Y;++IY) for (int32 IZ=0;IZ<Split.Z;++IZ)
        {
            const FVector Local((-1.+(2.*IX+1.)/Split.X)*HalfLength(ShapeIndex)*RosterScale.X,(-1.+(2.*IY+1.)/Split.Y)*HalfWidth(ShapeIndex)*RosterScale.Y,
                IZ*BodyHeight(ShapeIndex)*RosterScale.Z/Split.Z);
            UProceduralMeshComponent* Grain=Source->BuildGrainForTest(ShapeIndex,Scale,
                FName(*FString::Printf(TEXT("%s_g%d%d%d"),*Original->GetName(),IX,IY,IZ)),Failure);
            if (!Grain) { AddError(Failure); return false; }
            Grain->SetWorldTransform(FTransform(T.GetRotation(),T.TransformPosition(Local)));
            if (GrainPosIters>0 || GrainVelIters>0)
            {
                Grain->BodyInstance.SetOverrideIterationCounts(true);
                if (GrainPosIters>0) Grain->BodyInstance.SetPositionSolverIterationCount(GrainPosIters);
                if (GrainVelIters>0) Grain->BodyInstance.SetVelocitySolverIterationCount(GrainVelIters);
            }
            Grain->BodyInstance.SetMaxDepenetrationVelocity(15.f);
            Grain->SetSimulatePhysics(true);
            Grain->WakeAllRigidBodies();
            GrainMassKg+=Grain->GetMass();
            Roster.Add(Grain);
        }
        Original->SetSimulatePhysics(false);
        Original->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Original->SetVisibility(false);
        Original->SetWorldLocation(FVector(-300000.+300.*(Replaced%48),-300000.-300.*(Replaced/48),-60000.),false,nullptr,ETeleportType::TeleportPhysics);
        ++Replaced;
    }
    if (!Source->SetCargoUnitsForTest(Roster,Failure)) { AddError(Failure); return false; }
    // Cost attribution only: -SC1NoContactRefresh removes the source floor/original manifold refresh callback.
    const bool bNoContactRefresh=FParse::Param(FCommandLine::Get(),TEXT("SC1NoContactRefresh"));
    if (bNoContactRefresh) Source->ShutdownSourceFloorContactRefresh();
    for (UProceduralMeshComponent* B:Roster)
    {
        B->SetNotifyRigidBodyCollision(GrainNotify==1);
        if (GrainNotify!=0) B->OnComponentHit.AddUniqueDynamic(Controller,&UFreqHarborScriptedTransferComponent::OnCargoContact);
    }
    AddInfo(FString::Printf(TEXT("Granular patch: split=%dx%dx%d grains_per_original=%d originals_replaced=%d roster=%d patch_mass_kg=%.3f grain_mass_kg=%.3f centre=%s radius=%.0f"),
        Split.X,Split.Y,Split.Z,Subdivision,Replaced,Roster.Num(),PatchMassKg,GrainMassKg,*PatchCentre.ToString(),PatchRadius));
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 granular patch: split=%dx%dx%d originals_replaced=%d roster=%d patch_mass_kg=%.3f grain_mass_kg=%.3f"),
        Split.X,Split.Y,Split.Z,Replaced,Roster.Num(),PatchMassKg,GrainMassKg);
    TestTrue(TEXT("Grains carry exactly the replaced originals' mass"),FMath::IsNearlyEqual(PatchMassKg,GrainMassKg,FMath::Max(1.,PatchMassKg*1.e-6)));
    const double SettleWall0=FPlatformTime::Seconds();
    for (int32 I=0;I<FMath::RoundToInt(SettleSeconds/Dt);++I)
    {
        SetPose(Controller->ParkAnchor,66,0);
        // Settle-only cost probes hold every body awake, so they measure the bed as a pickup sees it (one woken island).
        if (bSettleOnly) for (UProceduralMeshComponent* B:Roster) if (B) B->WakeAllRigidBodies();
        if (!TestWorld.TickTestWorld(Dt)) return false;
    }
    for (UProceduralMeshComponent* B:Roster) B->BodyInstance.SetMaxDepenetrationVelocity(0.f); // engine default after the settle
    const double SettleWallSeconds=FPlatformTime::Seconds()-SettleWall0;
    {
        int32 Awake=0; for (UProceduralMeshComponent* B:Roster) if (B && B->RigidBodyIsAwake()) ++Awake;
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 granular settle: tag=%s split=%dx%dx%d roster=%d sim_seconds=%.1f wall_seconds=%.1f wall_per_sim=%.2f awake=%d grain_iters=%d/%d notify=%d contact_refresh=%d acquisition_iters=%d/%d"),
            *Tag,Split.X,Split.Y,Split.Z,Roster.Num(),SettleSeconds,SettleWallSeconds,SettleWallSeconds/FMath::Max(1.,SettleSeconds),Awake,
            GrainPosIters,GrainVelIters,GrainNotify,bNoContactRefresh?0:1,UFreqHarborScriptedTransferComponent::AcquisitionPositionIterations,UFreqHarborScriptedTransferComponent::AcquisitionVelocityIterations);
        if (bSettleOnly) return true;
    }

    Controller->RunId=FString::Printf(TEXT("FIXTURE-GRANULAR-%s"),*Tag);
    Controller->LedgerPath=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("FreqScriptedCrane"),FString::Printf(TEXT("granular-%s"),*Tag));
    const FString SummaryPath=Controller->LedgerPath+TEXT(".granular.jsonl");
    IFileManager::Get().Delete(*SummaryPath,false,true,true);
    IFileManager::Get().Delete(*(Controller->LedgerPath+TEXT(".closure.jsonl")),false,true,true);
    const double FloorTop=Controller->SourceFloorTopZ();
    const auto BelowFloor=[&]()
    {
        int32 N=0;
        for (UProceduralMeshComponent* B:Roster)
        {
            if (!B || Controller->DeliveredCargo.Contains(B->GetFName())) continue;
            FreqSC1Load::FParcelShape Shape; if (!UFreqHarborScriptedTransferComponent::ParcelShapeOf(B,Shape)) continue;
            double Lowest=TNumericLimits<double>::Max();
            for (const FVector& V:Shape.HullPoints) Lowest=FMath::Min(Lowest,B->GetComponentTransform().TransformPosition(V).Z);
            if (Lowest<FloorTop-20.) ++N;
        }
        return N;
    };
    const int32 InitialBelow=BelowFloor();
    int32 Qualified=0, WorstBelow=InitialBelow; FString FirstFailure;
    for (int32 Load=0;Load<Loads;++Load)
    {
        if (!Controller->BeginNextPendingTransfer())
        {
            FirstFailure=FString::Printf(TEXT("load %d: pickup selection failed"),Load+1);
            break;
        }
        const int32 RecordIndex=Controller->CurrentRecordIndex;
        const double Started=World->GetTimeSeconds(), Wall0=FPlatformTime::Seconds();
        bool bCaptured=false;
        for (int32 I=0;I<int32(800./Dt);++I)
        {
            if (!TestWorld.TickTestWorld(Dt)) return false;
            Controller->StateSeconds+=Dt;
            Controller->PlayFixedPoseSegment(Dt);
            if (Controller->bCaptureComplete) { bCaptured=true; break; }
            if (Controller->State==EScriptedTransferState::RejectingLoad || Controller->State==EScriptedTransferState::RecoverableFault) break;
        }
        const FScriptedTransferRecord Rec=Controller->Records[RecordIndex];
        const double SimSeconds=World->GetTimeSeconds()-Started, WallSeconds=FPlatformTime::Seconds()-Wall0;
        const int32 Below=BelowFloor(); WorstBelow=FMath::Max(WorstBelow,Below);
        int32 Grains=0; for (const FString& Id:Rec.CargoIds) if (Id.Contains(TEXT("_g"))) ++Grains;
        const TCHAR* Outcome=bCaptured?TEXT("captured"):Controller->State==EScriptedTransferState::RejectingLoad?TEXT("rejected"):TEXT("fault");
        const FString Line=FString::Printf(TEXT("{\"load\":%d,\"subdivision\":%d,\"outcome\":\"%s\",\"why\":\"%s\",\"fault\":\"%s\",\"siteXcm\":%.1f,\"siteYcm\":%.1f,\"yawDeg\":%.1f,\"bodies\":%d,\"grains\":%d,\"seated\":%d,\"capturedKg\":%.1f,\"solidM3\":%.4f,\"bulkFill\":%.4f,\"rimCover\":%.4f,\"lower\":%.4f,\"middle\":%.4f,\"upper\":%.4f,\"floorGuardTicks\":%d,\"floorCompressionMaxCm\":%.2f,\"belowFloor\":%d,\"simSeconds\":%.1f,\"wallSeconds\":%.1f,\"settleWallSeconds\":%.1f}\n"),
            Load+1,Subdivision,Outcome,*Rec.QualifyWhy.Replace(TEXT("\""),TEXT("'")),*Rec.FaultReason.Replace(TEXT("\""),TEXT("'")),Rec.PickupAnchorCm.X,Rec.PickupAnchorCm.Y,
            Rec.ClawYawDeg,Rec.CargoIds.Num(),Grains,Rec.Fill.Seated,Rec.CapturedMassKg,Rec.Fill.SolidM3,Rec.Fill.BulkFill,Rec.Fill.RimCover,
            Rec.Fill.LowerOccupancy,Rec.Fill.MiddleOccupancy,Rec.Fill.UpperOccupancy,Rec.FloorGuardTicks,Rec.FloorCompressionMaxCm,Below,SimSeconds,WallSeconds,SettleWallSeconds);
        FFileHelper::SaveStringToFile(Line,*SummaryPath,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,&IFileManager::Get(),FILEWRITE_Append);
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 granular fixture: %s"),*Line.TrimEnd());
        AddInfo(Line.TrimEnd());
        if (!bCaptured)
        {
            FirstFailure=FString::Printf(TEXT("load %d: %s %s"),Load+1,Outcome,Rec.QualifyWhy.IsEmpty()?*Rec.FaultReason:*Rec.QualifyWhy);
            break;
        }
        // Receiver stand-in, as in the depletion fixture: the captured bodies leave the source like a completed delivery.
        Controller->BeginLoadOpening(); Controller->RestoreLoadOverrides(); Controller->SetAcquisitionCCD(false);
        int32 Slot=0;
        for (auto& S:Controller->Active) if (UPrimitiveComponent* B=S.Body.Get())
        {
            Controller->DeliveredCargo.Add(S.CargoId);
            B->SetSimulatePhysics(false); B->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            B->SetWorldLocation(FVector(300000.+300.*(Slot%48),300000.+300.*(Slot/48),-60000.),false,nullptr,ETeleportType::TeleportPhysics);
            ++Slot;
        }
        Controller->Ledger.Commit(Controller->Plan[Controller->CurrentEntry].TransferId,true,EDelivery::Complete);
        Controller->CurrentRecord().Outcome=TEXT("committed");
        Controller->Active.Reset(); Controller->Queue.Reset(); Controller->bCaptureComplete=false; Controller->bLoadRetained=false;
        Controller->SetState(EScriptedTransferState::Returning);
        ++Qualified;
        const FVector Here=Controller->CurrentAnchor(); const double Yaw=Controller->CurrentYaw();
        for (int32 I=0;I<FMath::RoundToInt(12./Dt) || (Crane->MinimumJawOpening()<65.7 && I<FMath::RoundToInt(28./Dt));++I)
        {
            const double E=FMath::Min(1.,I*Dt/6.);
            if (!SetPose(FVector(Here.X,Here.Y,FMath::Lerp(Here.Z,Controller->CarryAnchorZ,E*E*(3.-2.*E))),66,Yaw)) { AddError(TEXT("Withdrawal pose unreachable")); return false; }
            if (!TestWorld.TickTestWorld(Dt)) return false;
        }
        for (int32 I=0;I<FMath::RoundToInt(15./Dt);++I) { SetPose(FVector(Here.X,Here.Y,Controller->CarryAnchorZ),66,Yaw); if (!TestWorld.TickTestWorld(Dt)) return false; }
        // Rest audit after the withdrawal: how much of the source sleeps, and (with -SC1FloaterCheck) whether any sleeping
        // body was left unsupported. Every remaining body is woken for 2 s; a body that then drops more than 5 cm was
        // hanging asleep. Measurement only: it shows whether a sleep setting can leave cargo floating where the grab dug.
        int32 Asleep=0, Remaining=0, Floaters=0; double WorstDropCm=0.;
        for (UProceduralMeshComponent* B:Roster)
            if (B && !Controller->DeliveredCargo.Contains(B->GetFName())) { ++Remaining; if (!B->RigidBodyIsAwake()) ++Asleep; }
        if (FParse::Param(FCommandLine::Get(),TEXT("SC1FloaterCheck")))
        {
            TArray<TPair<UProceduralMeshComponent*,double>> Heights;
            for (UProceduralMeshComponent* B:Roster)
                if (B && !Controller->DeliveredCargo.Contains(B->GetFName())) { Heights.Emplace(B,B->GetComponentLocation().Z); B->WakeAllRigidBodies(); }
            for (int32 I=0;I<FMath::RoundToInt(2./Dt);++I) { SetPose(FVector(Here.X,Here.Y,Controller->CarryAnchorZ),66,Yaw); if (!TestWorld.TickTestWorld(Dt)) return false; }
            for (const auto& H:Heights)
            {
                const double Drop=H.Value-H.Key->GetComponentLocation().Z;
                WorstDropCm=FMath::Max(WorstDropCm,Drop); if (Drop>5.) ++Floaters;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("FREQ SC1 granular rest: load=%d remaining=%d asleep=%d floaters=%d worst_drop_cm=%.2f"),
            Load+1,Remaining,Asleep,Floaters,WorstDropCm);
    }
    UE_LOG(LogTemp,Display,TEXT("FREQ SC1 granular fixture result: tag=%s subdivision=%d qualified=%d requested=%d below_floor=%d first_failure=%s"),
        *Tag,Subdivision,Qualified,Loads,WorstBelow,FirstFailure.IsEmpty()?TEXT("none"):*FirstFailure);
    TestEqual(TEXT("No acquisition drives a grain or original into or through the source floor"),WorstBelow,InitialBelow);
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1ExactSourceClearanceTest,
    "FREQUENCY.SC1.Acquisition.SourceClearanceUsesCookedMaterial", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1ExactSourceClearanceTest::RunTest(const FString& Parameters)
{
    FTestWorldWrapper TW; if (!TW.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TW.GetTestWorld(); auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    Crane->SetActorLocation(AFreqHarborScriptedCraneActor::StationLocationCm());
    if (!TW.BeginPlayInTestWorld()) return false;
    AFreqHarborScriptedCraneActor::FPose Hint,Pose; Hint.JawDeg=0.; Hint.ClawYawDeg=0.;
    if (!Crane->SolveAnchorPose(FVector(-1500,260,718),Hint,Pose)) return false;
    TestTrue(TEXT("Use production preset geometry"),Crane->UsePresetJawPath());
    Crane->ApplyPose(Pose); Crane->SetJawCollision(true);
    const FTransform Hinge=Crane->GetClosedBowlTransform();
    auto* Fixture=World->SpawnActor<AActor>(); auto* Body=NewObject<UProceduralMeshComponent>(Fixture,TEXT("ExactSourceClearanceProbe"));
    Fixture->SetRootComponent(Body); Fixture->AddInstanceComponent(Body); Body->bUseComplexAsSimpleCollision=false; Body->bUseAsyncCooking=false;
    TArray<FVector> Hull={
        FVector(232.992554238,-198.308740701,-355.744561158),
        FVector(262.479079926,-158.697971646,-342.692045873),
        FVector(276.342806924,-146.841351822,-329.731818442),
        FVector(228.567466793,-207.710488391,-306.929335370),
        FVector(258.319497729,-167.535614475,-296.805733632),
        FVector(272.802736969,-154.362749974,-290.679637812),
        FVector(254.682013122,-239.071146405,-249.997459346),
        FVector(282.867171277,-197.014633008,-243.289770170),
        FVector(293.694374032,-179.451276385,-245.134136993),
        FVector(305.506783426,-268.322759978,-265.462551013),
        FVector(330.642455363,-224.511149767,-257.826956336),
        FVector(334.354190275,-202.852567244,-257.506210326),
        FVector(313.646190058,-259.606664632,-321.176750942),
        FVector(338.293497597,-216.318020142,-310.198304269),
        FVector(340.865715580,-195.879690967,-302.077570269),
        FVector(272.961604980,-218.460166531,-379.237962149),
        FVector(300.049987624,-177.640311927,-364.775842804),
        FVector(308.318047518,-162.962492486,-348.526539235)
    };
    Body->AddCollisionConvexMesh(Hull); Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Body->SetCollisionResponseToAllChannels(ECR_Block); Body->RegisterComponent(); Body->SetWorldTransform(Hinge);
    FBox B(ForceInit); for (const FVector& P:Hull) B+=P;
    TestTrue(TEXT("Live BulkCargo_1078 overlaps the old box-only clearance test"),B.Min.X<267. && B.Max.X>-267. && B.Min.Y<172. && B.Max.Y>-172. && B.Max.Z>-272.);
    TestFalse(TEXT("Its complete cooked hull is clear of the actual curved grab plus unchanged 5 cm gap"),Crane->HasPhysicalGrabContact(Body,5.));
    TArray<FVector> Cube; for (double X:{-1.,1.}) for (double Y:{-1.,1.}) for (double Z:{-1.,1.}) Cube.Add(FVector(X,Y,Z));
    Body->ClearCollisionConvexMeshes(); Body->AddCollisionConvexMesh(Cube);
    const FVector Direction(FMath::Cos(FMath::DegreesToRadians(-30.)),0,FMath::Sin(FMath::DegreesToRadians(-30.)));
    Body->SetWorldLocation(Hinge.TransformPosition(Direction*263.));
    TestTrue(TEXT("Actual shell contact still blocks clearance"),Crane->HasPhysicalGrabContact(Body,5.));
    Body->SetWorldLocation(Hinge.TransformPosition(Direction*245.));
    TestFalse(TEXT("A probe clear inside the cavity is not shell contact"),Crane->HasPhysicalGrabContact(Body,5.));
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1FullSupplyClearancePriorityTest,
    "FREQ.SC1.FullScoop.ReferenceSupplyPrefersClearCut", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1FullSupplyClearancePriorityTest::RunTest(const FString& Parameters)
{
    using namespace FreqSC1Load;
    FFullScoopReference Ref;
    Ref.Reference.Seated=Ref.Reference.Requested=1; Ref.Reference.CavityM3=20.; Ref.Reference.SolidM3=10.;
    Ref.Reference.BulkFill=Ref.Reference.RimCover=1.; Ref.Reference.LowerOccupancy=Ref.Reference.MiddleOccupancy=.4;
    const FFill Full=Ref.Reference;
    FFill Excess=Full; Excess.BulkFill*=1.4; Excess.RimCover*=1.4; Excess.SolidM3*=1.4;
    Excess.LowerOccupancy*=1.4; Excess.MiddleOccupancy*=1.4;
    TestTrue(TEXT("Both choices satisfy unchanged full qualification"),QualifiesObserved(Ref,Full)&&QualifiesObserved(Ref,Excess));
    TestTrue(TEXT("A clear full-reference cut beats excess supply through obstructing originals"),PreferEstimatedSourceSupply(Ref,Full,10.,Excess,-10.));
    TestFalse(TEXT("Excess fill cannot undo that clearance preference"),PreferEstimatedSourceSupply(Ref,Excess,-10.,Full,10.));
    FFill Short=Full; Short.SolidM3=1.;
    TestFalse(TEXT("A cheap cutting path cannot qualify short material"),QualifiesObserved(Ref,Short));
    TestFalse(TEXT("Short material cannot displace full supply even with a cheaper path"),PreferEstimatedSourceSupply(Ref,Short,100.,Full,-100.));
    FFill MissingRim=Full; MissingRim.RimCover=.1;
    TestFalse(TEXT("A clear path cannot replace missing rim fill"),PreferEstimatedSourceSupply(Ref,MissingRim,100.,Full,-100.));
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqSC1NativeFloorFeedbackTest,
    "FREQUENCY.SC1.Acquisition.FloorFeedbackUsesFixedSolverPlane", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqSC1NativeFloorFeedbackTest::RunTest(const FString& Parameters)
{
    FTestWorldWrapper TW; if (!TW.CreateTestWorld(EWorldType::Game)) return false;
    UWorld* World=TW.GetTestWorld();
    UStaticMesh* Hull=LoadObject<UStaticMesh>(nullptr,FreqOpenHopperBarge::MeshObjectPath); if (!Hull) return false;
    AddExpectedError(TEXT("FREQ source hull: authored hopper mesh is unavailable; cargo has no hull"),EAutomationExpectedErrorFlags::Contains,1);
    AddExpectedError(TEXT("FREQ hold water cutout: ocean or material is unavailable"),EAutomationExpectedErrorFlags::Contains,1);
    const FTransform SourcePose(FRotator(0,25,0),FVector(-100,200,50));
    auto* Source=World->SpawnActorDeferred<AFrequencyHarborLoadedCargoBargeActor>(AFrequencyHarborLoadedCargoBargeActor::StaticClass(),SourcePose);
    auto* Catalog=NewObject<UFrequencyHarborAssetCatalog>(Source); auto& Row=Catalog->Rows.AddDefaulted_GetRef();
    Row.RoleId=TEXT("loaded_cargo_barge"); Row.MeshSoft=Hull; Source->BindAssetCatalog(Catalog); Source->FinishSpawning(SourcePose);
    auto* Crane=World->SpawnActor<AFreqHarborScriptedCraneActor>();
    if (!TW.BeginPlayInTestWorld()) return false;
    auto* Controller=Crane->GetTransfer(); Controller->Source=Source;
    TestTrue(TEXT("Bound fixture has an actual authored hull after deferred construction"),Source->GetBargeMeshSlot()->GetStaticMesh()!=nullptr);
    const TArray<UPrimitiveComponent*> Units=Source->GetCargoUnits();
    if (Units.IsEmpty()) { AddError(TEXT("Native floor fixture has no original bodies")); return false; }
    TArray<UStaticMeshComponent*> FloorParts; Source->GetComponents(FloorParts);
    UStaticMeshComponent* FloorBody=nullptr;
    for (UStaticMeshComponent* Part:FloorParts) if (Part && Part->GetFName()==FName(TEXT("WorkingHoldFloor"))) FloorBody=Part;
    if (!FloorBody || !FloorBody->GetBodyInstance() || !FloorBody->GetBodyInstance()->IsValidBodyInstance())
    { AddError(TEXT("Native floor fixture has no actual blocking floor body")); return false; }
    UPrimitiveComponent* Body=Units[0];
    const UPhysicalMaterial* CargoMaterial=Body->GetBodyInstance()->GetSimplePhysicalMaterial();
    const UPhysicalMaterial* FloorMaterial=FloorBody->GetBodyInstance()->GetSimplePhysicalMaterial();
    if (!CargoMaterial || !FloorMaterial) return false;
    using FChaosMaterial=Chaos::FChaosPhysicsMaterial;
    const auto CargoMode=static_cast<FChaosMaterial::ECombineMode>(uint8(CargoMaterial->FrictionCombineMode));
    const auto FloorMode=static_cast<FChaosMaterial::ECombineMode>(uint8(FloorMaterial->FrictionCombineMode));
    const auto PairMode=FChaosMaterial::ChooseCombineMode(CargoMode,FloorMode);
    TestTrue(TEXT("Original/original sliding friction remains 0.80"),FMath::IsNearlyEqual(double(FChaosMaterial::CombineHelper(CargoMaterial->Friction,CargoMaterial->Friction,CargoMode)),.8,1.e-6));
    TestTrue(TEXT("Original/original static friction remains 0.95"),FMath::IsNearlyEqual(double(FChaosMaterial::CombineHelper(CargoMaterial->StaticFriction,CargoMaterial->StaticFriction,CargoMode)),.95,1.e-6));
    TestTrue(TEXT("The actual floor surface keeps its configured sliding friction at the cargo interface"),FMath::IsNearlyEqual(double(FChaosMaterial::CombineHelper(CargoMaterial->Friction,FloorMaterial->Friction,PairMode)),.42,1.e-6));
    TestTrue(TEXT("The actual floor surface keeps its configured static friction at the cargo interface"),FMath::IsNearlyEqual(double(FChaosMaterial::CombineHelper(CargoMaterial->StaticFriction,FloorMaterial->StaticFriction,PairMode)),.50,1.e-6));
    FreqSC1Load::FParcelShape Shape; if (!Controller->ParcelShapeOf(Body,Shape)) return false;
    Body->SetSimulatePhysics(false);
    const FTransform Frame=Source->GetHullTransform();
    const double Floor=FreqOpenHopperBarge::HoldFloorZCm+12.;
    const FVector Local(0,0,Floor-Shape.MinZ);
    Body->SetWorldTransform(FTransform(Frame.GetRotation(),Frame.TransformPosition(Local)));
    auto& Guard=Controller->FloorGuardBodies.AddDefaulted_GetRef(); Guard.Body=Body; Guard.HullPoints=Shape.HullPoints;
    Guard.SupportZ=Frame.TransformPosition(FVector(0,0,Floor-2.)).Z;
    TestTrue(TEXT("An original level on the translated rotated floor is within normal contact precision"),Controller->MeasureSourceFloorCompression()<.05);
    const FKConvexElem& Elem=Body->GetBodySetup()->AggGeom.ConvexElems[0];
    const auto& NativeConvex=Elem.GetChaosConvexMesh();
    double WorstSupportError=0.; FRotator WorstRotation;
    for (double Pitch:{-80.,-50.,-20.,10.,40.,70.}) for (double Roll:{0.,25.,50.,75.,100.,125.,150.,175.})
    {
        const FRotator Rotation(Pitch,13.,Roll);
        const FTransform Rotated=Elem.GetTransform()*FTransform(Rotation);
        const FVector Direction=Rotated.InverseTransformVectorNoScale(FVector(0,0,-1));
        int32 SupportIndex=INDEX_NONE;
        const auto Core=NativeConvex->SupportCore(Chaos::FVec3(Direction),AFreqHarborScriptedCraneActor::GrabContactSkinCm,nullptr,SupportIndex);
        const double NativeBottom=Rotated.TransformPosition(FVector(Core)).Z-AFreqHarborScriptedCraneActor::GrabContactSkinCm;
        Body->SetWorldTransform(FTransform(Rotation,FVector(0,0,Floor-NativeBottom-.9))*Frame);
        const double Error=Controller->MeasureSourceFloorCompression()-.9;
        if (FMath::Abs(Error)>FMath::Abs(WorstSupportError)) { WorstSupportError=Error; WorstRotation=Rotation; }
    }
    AddInfo(FString::Printf(TEXT("Native directional support comparison: worst_reading_error_cm=%.8f rotation=%s"),WorstSupportError,*WorstRotation.ToString()));
    TestTrue(TEXT("A tilted original at 0.9 cm native floor penetration is measured at that depth"),FMath::Abs(WorstSupportError)<1.e-3);
    Body->SetWorldTransform(FTransform(Frame.GetRotation(),Frame.TransformPosition(Local)));
    Body->SetWorldLocation(Frame.TransformPosition(Local-FVector(0,0,2.)));
    TestTrue(TEXT("A true two-centimetre floor penetration exceeds the unchanged guard"),Controller->MeasureSourceFloorCompression()>UFreqHarborScriptedTransferComponent::SourceFloorGuardCm);
    FString Details;
    TestEqual(TEXT("Floor pressure cannot be normalized away by changing a starting baseline"),Controller->RebaselineSourceFloorGuard(Details),0);
    TestTrue(TEXT("The same true penetration is still rejected after a baseline request"),Controller->MeasureSourceFloorCompression()>UFreqHarborScriptedTransferComponent::SourceFloorGuardCm);
    // A temporary mechanical withdrawal may return only on real closure
    // progress and a clear fixed floor; this does not move any test cargo.
    Crane->StallExtractionCm=80.; Crane->StallBaseAnchorZ=500.; Crane->ClosingStallSeconds=0.;
    Crane->LastExtractionJawDeg=31.; Crane->DrivenFromJawDeg=31.; Crane->DrivenJawTarget=0.; Crane->Pose.JawDeg=30.;
    Crane->bClosureGuardHold=true;
    Crane->MeasuredScoopAnchorZ(Frame.TransformPosition(FVector(0,0,Floor)).Z,.1,500.);
    TestEqual(TEXT("A true floor pressure hold prevents stall-lift descent"),Crane->StallExtractionCm,80.);
    // 0.8 cm is below the controller's unchanged 1.0 cm release level,
    // although the old separate 0.625 cm return rule treated it as held.
    Body->SetWorldLocation(Frame.TransformPosition(Local-FVector(0,0,.8)));
    Crane->bClosureGuardHold=false;
    Crane->DrivenFromJawDeg=31.; Crane->Pose.JawDeg=30.;
    Crane->MeasuredScoopAnchorZ(Frame.TransformPosition(FVector(0,0,Floor)).Z,.1,500.);
    TestTrue(TEXT("Temporary withdrawal returns on the same released-floor condition used by the controller"),Crane->StallExtractionCm<80.);
    Body->SetWorldLocation(Frame.TransformPosition(Local));
    const double WorkingFloor=Frame.TransformPosition(FVector(0,0,Floor)).Z;
    for (int32 Step=0;Step<20;++Step)
    {
        Crane->DrivenFromJawDeg=31.-Step; Crane->Pose.JawDeg=30.-Step;
        Crane->MeasuredScoopAnchorZ(WorkingFloor,.1,500.);
    }
    TestTrue(TEXT("Resumed closure over a clear floor returns the temporary withdrawal instead of preserving an elevated empty pickup"),Crane->StallExtractionCm<1.e-3);
    TestTrue(TEXT("The finished recovery no longer pins the working curve above the original contact height"),Crane->StallBaseAnchorZ<1.e-3);
    return true;
}

#endif
