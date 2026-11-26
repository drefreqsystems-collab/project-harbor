// Copyright FREQ Systems. All Rights Reserved.
#include "FreqForkliftHandoff.h"
#include "FreqPhysicsStep.h"

#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/ScopeExit.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PhysicsEngine/BodyInstance.h"
#include "ProceduralMeshComponent.h"

namespace
{
	constexpr double PalletLength = 120.0;
	constexpr double PalletWidth = 170.0;
	constexpr double PalletHeight = 30.0;
	constexpr double DeckUnderside = 26.0;
	constexpr double InsertionTop = 23.0;
	constexpr double ForkReach = 282.0;
	constexpr double CarryClearance = 12.0;
	constexpr double ContactSlack = 1.5;
	/** How far the tine tip reaches past the carried pallet's own centre: the V12 tine contact
	 *  box runs from lift-frame local X -409.5 (tip) to -154.5 (heel), and the engaged pallet
	 *  centre sits at X -282, so the tip leads the pallet centre by 127.5 cm. Taken from
	 *  FFreqForkliftMachine::ForkTineLocalBounds, which owns those numbers. */
	constexpr double TineBeyondCentreCm = 127.5;
	/** Air the next load keeps from the stack it is pushed past. */
	constexpr double PushClearanceCm = 10.0;
	/** Mid-work start: the backing loader's tine tips stand this far short of the last pallet's near face. */
	constexpr double HeadStartTipClearCm = 18.0;
	/** At this speed the 0.06-friction receiving rails carry less than 14 cm of coast after release. */
	constexpr double PushTravelSpeedCapCmPerSec = 40.0;
	/** Carry-in push (a later trailer load sliding the one already inside deeper as it goes in).
	 *  The separate 40 cm/s push left the pushed drums about 25 cm/s behind their own pallet
	 *  (measured 2026-09-28, HandoffThreeLoadTransfer); at this speed the supplies ride their deck. */
	constexpr double CarryPushSpeedCapCmPerSec = 15.0;
	/** Tine top above the delivered pallet's bottom: bites its deck's near face, 2 cm into it. */
	constexpr double DeckFaceBiteCm = DeckUnderside + 2.0;
	/** Park stop between trailer loads: the loader is seen standing clear on the apron before it turns
	 *  to the next staged pallet. */
	constexpr double ParkHoldSeconds = 3.0;

	UStaticMeshComponent* MakeStandRail(AActor* Owner, USceneComponent* Parent,
		const TCHAR* Name, const FVector& Size, const FVector& Center, const FQuat& Rotation)
	{
		UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
		if (!Cube) return nullptr;
		UStaticMeshComponent* Rail = NewObject<UStaticMeshComponent>(Owner, FName(Name), RF_Transient);
		Rail->SetMobility(EComponentMobility::Movable);
		Rail->SetupAttachment(Parent);
		Rail->SetStaticMesh(Cube);
		Rail->SetCollisionProfileName(TEXT("BlockAll"));
		Rail->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Rail->SetCollisionObjectType(ECC_WorldDynamic);
		Owner->AddInstanceComponent(Rail);
		Rail->RegisterComponent();
		Rail->SetWorldTransform(FTransform(Rotation, Center, Size / 100.0));
		return Rail;
	}

	FBox BoxInFrame(const UBoxComponent* Box, const FTransform& Frame)
	{
		FBox Bounds(ForceInit);
		const FVector E = Box->GetUnscaledBoxExtent();
		for (int32 X : {-1, 1}) for (int32 Y : {-1, 1}) for (int32 Z : {-1, 1})
			Bounds += Frame.InverseTransformPosition(Box->GetComponentTransform().TransformPosition(E * FVector(X, Y, Z)));
		return Bounds;
	}

	// For a swept sphere the true contact normal points from the impact point to the
	// sphere centre at the hit, whatever the struck face's winding reports (a trimesh
	// ramp's face normal, or a crest edge's vertical side). Unit vector; Z is the
	// bearing quality: 1 = resting on a level surface, 0 = touching a wall.
	FVector SphereBearing(const FHitResult& Hit)
	{
		return (Hit.Location - Hit.ImpactPoint).GetSafeNormal();
	}

}

bool FFreqForkliftHandoff::MovingIntoHit(const FHitResult& Hit, const FVector& Move)
{
	if (!Hit.bBlockingHit) return false;
	// Existing surface bearing may remain tangential or separate. Penetration
	// is never excused merely because the body has already reached an overlap.
	if (Hit.bStartPenetrating && Hit.PenetrationDepth > 0.25) return true;
	if (FVector::DotProduct(Move, Hit.ImpactNormal) >= -0.001) return false;
	// A contact past the end of the move is not reached by it. The engine's sweep can report one: on 2026-11-04
	// FreqShuttleE2's blade, lowering 0.93 cm inside its pallet's fork pocket, got a side-face contact at time 8.06
	// (7.5 cm further on, below where the blade ever goes) and a 0.008 cm drift along that normal read as moving
	// into it, which blocked the shuttle for good. Every contact inside the move still stops the machine.
	if (!Hit.bStartPenetrating && Hit.Time > 1.0f)
	{
		UE_LOG(LogTemp, Display, TEXT("FREQ box contact past the move's end: against=%s time=%.3f normal=(%.4f,%.4f,%.4f) move=(%.4f,%.4f,%.4f): not reached by this move"),
			Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"), Hit.Time, Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z, Move.X, Move.Y, Move.Z);
		return false;
	}
	return true;
}

bool FFreqForkliftHandoff::ShallowStartOverlapObstructs(const FHitResult& Hit, const FVector& BoxHalfExtent,
	const FQuat& Rotation, const FVector& Start, const FVector& End)
{
	UPrimitiveComponent* Obstacle = Hit.GetComponent();
	if (!Obstacle) return true;
	const FCollisionShape Box = FCollisionShape::MakeBox(BoxHalfExtent);
	// The move leaves the obstacle altogether: nothing is driven into anything.
	FMTDResult AtEnd;
	if (!Obstacle->ComputePenetration(AtEnd, Box, End, Rotation)) return false;
	// Still overlapping at the end: it obstructs only if the overlap has grown. Sliding along a touching
	// surface keeps the same depth; driving into it deepens it.
	FMTDResult AtStart;
	const double DepthAtStart = Obstacle->ComputePenetration(AtStart, Box, Start, Rotation) ? static_cast<double>(AtStart.Distance) : 0.0;
	return static_cast<double>(AtEnd.Distance) > DepthAtStart + OverlapGrowthCm;
}

bool FFreqForkliftHandoff::TouchingContactObstructs(const FHitResult& Hit, const FVector& BoxHalfExtent,
	const FQuat& Rotation, const FVector& Start, const FVector& End)
{
	const FVector Move = End - Start;
	const double Length = Move.Size();
	// Only a contact that was there when the move began: no start penetration, met within contact tolerance.
	if (!Hit.bBlockingHit || Hit.bStartPenetrating || Length <= UE_KINDA_SMALL_NUMBER
		|| Hit.Time * Length > ShallowStartOverlapCm) return true;
	// A move heading into the reported face is no slide along it: the normal's verdict stands.
	if (FVector::DotProduct(Move / Length, Hit.ImpactNormal) < -FMath::Sin(FMath::DegreesToRadians(TangentialContactDeg)))
		return true;
	return ShallowStartOverlapObstructs(Hit, BoxHalfExtent, Rotation, Start, End);
}

bool FFreqForkliftHandoff::Create(AActor* Owner, USceneComponent* Parent, const FLayout& InLayout,
	const TArray<UMaterialInterface*>& MaterialOverrides)
{
	if (Machine.GetRoot()) { FailureReason = TEXT("The handoff is already created"); return false; }
	if (!IsValid(Owner) || !IsValid(Parent))
	{ FailureReason = TEXT("The handoff needs an owner and parent frame"); return false; }
	if ((!InLayout.bYardShuttle && InLayout.FloorZ <= InLayout.GradeZ) || InLayout.PalletRestCm < 0.0
		|| InLayout.ReceivingRestCm <= 0.0 || InLayout.Inward.ContainsNaN())
	{ FailureReason = TEXT("The ramp and physical stand dimensions are invalid"); return false; }
	if (InLayout.bYardShuttle && (InLayout.PalletCount < 1 || InLayout.PalletCount > 8
		|| !(InLayout.PalletPitchCm >= PalletLength + 100.0) || !(InLayout.SlotPitchCm >= PalletLength + 100.0)
		|| !(InLayout.FirstSlotCm >= 200.0) || !(InLayout.RowFirstPalletCm >= 450.0)
		|| InLayout.PivotWorld.ContainsNaN() || InLayout.RowDirection.ContainsNaN()
		|| !(InLayout.PivotRateDegPerSec > 0.5 && InLayout.PivotRateDegPerSec <= 20.0)))
	{ FailureReason = TEXT("The yard shuttle queue, stand pitch, corner or turn rate is invalid"); return false; }
	Destroy();
	OwnerActor = Owner;
	Layout = InLayout;
	Layout.Inward.Z = 0.0;
	if (!Layout.Inward.Normalize()) { FailureReason = TEXT("The inward axis is degenerate"); return false; }
	const int32 ShiftLoads = FMath::Clamp(Layout.TrailerLoadCount, 1, 3);
	Layout.HeadStartLoads = Layout.bYardShuttle || ShiftLoads < 2 ? 0 : FMath::Clamp(Layout.HeadStartLoads, 0, ShiftLoads);
	if (IsDriveInTrailer())
	{
		// Drive-in stands are low (the source rails' 3 cm), so the loader straddles the empty nearer stands on its way to
		// a deeper one, as the yard shuttles do in the hub, and sets down at the height it picks up at.
		Layout.ReceivingRestCm = Layout.PalletRestCm;
		// The tine tips lead the carried pallet's far face by TineBeyondCentreCm - PalletLength / 2: they must stop short of
		// the bulkhead at the deepest stand and of the load before at every later one.
		const double TipOverhangCm = TineBeyondCentreCm - PalletLength * 0.5;
		if (!(Layout.StandPitchCm >= PalletLength + TipOverhangCm + 40.0) || !(Layout.FarWallGapCm >= TipOverhangCm + 10.0)
			|| Layout.MastTopCm <= 0.0 || TrailerStandU(ShiftLoads - 1) - PalletLength * 0.5 < Layout.SillU + 60.0)
		{ FailureReason = TEXT("The drive-in trailer stands do not fit inside the trailer with blade clearance and a container mast"); return false; }
	}
	if (Layout.bYardShuttle)
	{
		// Flat apron route: the actual apron slab bears every wheel; the seed profile is level and the
		// "floor" is the apron itself. Delivered pallets rest on low hub stands, like the source rails.
		Layout.FloorZ = Layout.GradeZ;
		Layout.ProfileCm = { FVector2D(0.0, 0.0) };
		Layout.SillU = 0.0;
		Layout.ReceivingRestCm = Layout.PalletRestCm;
		Layout.RowDirection.Z = 0.0;
		if (!Layout.RowDirection.Normalize() || FMath::Abs(FVector::DotProduct(Layout.RowDirection, Layout.Inward)) > 0.02)
		{ FailureReason = TEXT("The supply row must run perpendicular to the hub lane"); return false; }
		// The corner sits on the lane axis outside the gate.
		const FVector CornerOffset = Layout.PivotWorld - Layout.TipWorld;
		const double Lateral2D = FVector::DotProduct(FVector(CornerOffset.X, CornerOffset.Y, 0.0), FVector::CrossProduct(FVector::UpVector, Layout.Inward));
		if (FMath::Abs(Lateral2D) > 1.0 || FVector::DotProduct(CornerOffset, Layout.Inward) > -300.0)
		{ FailureReason = TEXT("The corner must lie on the hub lane axis at least 300 cm outside the gate"); return false; }
		LaneGateWorld = FVector(Layout.TipWorld.X, Layout.TipWorld.Y, 0.0);
		LaneInward = Layout.Inward;
		Layout.PivotWorld.Z = 0.0;
	}
	else if (Layout.ProfileCm.IsEmpty())
	{
		// Legacy single incline from the toe to the sill, then the floor.
		if (!FMath::IsFinite(Layout.SillRunCm) || Layout.SillRunCm <= 0.0)
		{ FailureReason = TEXT("The ramp run is invalid"); return false; }
		const double RampRise = Layout.SillRunCm * FMath::Tan(FMath::DegreesToRadians(Layout.RampDeg));
		if (!FMath::IsNearlyEqual(RampRise, Layout.FloorZ - Layout.GradeZ, 2.0))
		{ FailureReason = TEXT("Ramp angle, run and floor height do not describe one supported surface"); return false; }
		Layout.ProfileCm = { FVector2D(0.0, 0.0), FVector2D(Layout.SillRunCm, Layout.FloorZ - Layout.GradeZ) };
		if (Layout.SillU == 0.0) Layout.SillU = Layout.SillRunCm;
	}
	for (int32 Index = 0; Index < Layout.ProfileCm.Num(); ++Index)
	{
		const FVector2D& Point = Layout.ProfileCm[Index];
		if (!FMath::IsFinite(Point.X) || !FMath::IsFinite(Point.Y) || (Index > 0 && Point.X < Layout.ProfileCm[Index - 1].X - 1e-6))
		{ FailureReason = TEXT("The driving profile must be finite and ordered along the route"); return false; }
	}
	if (!Layout.bYardShuttle)
	{
		if (Layout.SillU <= 0.0 || !FMath::IsFinite(Layout.SillU))
		{ FailureReason = TEXT("The sill position along the route is invalid"); return false; }
		if (!FMath::IsNearlyEqual(SurfaceZAtU(Layout.SillU + 1.0), Layout.FloorZ, 3.0))
		{ FailureReason = TEXT("The driving profile does not reach the trailer floor at the sill"); return false; }
	}

	const FQuat StockRotation = FRotationMatrix::MakeFromXZ(Layout.Inward, FVector::UpVector).ToQuat();
	const FVector Lateral = FVector::CrossProduct(FVector::UpVector, Layout.Inward);
	const FString Prefix = Layout.NamePrefix;
	// The source stand is deliberately low and inboard of the drive wheels: just
	// high enough to raise the pallet clear of the tine section, and low enough
	// that the wheels, fork blades and mast cross-member all pass over it.
	const double SourceTop = Layout.GradeZ + Layout.PalletRestCm;
	// Mid-work start: where the shift's pushes leave load Index on the rails. The last load aboard stands at the deposit
	// depth, the one before it was slid once by the next load's tines, the one before that twice.
	auto AboardU = [this](int32 Index)
	{
		// Drive-in: each load aboard rests on its own stand.
		if (IsDriveInTrailer()) return TrailerStandU(Index);
		static constexpr double PushedDepthCm[] = { 0.0, 199.3, 328.3 };
		return Layout.SillU + Layout.DepositInsideCm + PushedDepthCm[FMath::Clamp(Layout.HeadStartLoads - 1 - Index, 0, 2)];
	};
	if (Layout.bYardShuttle)
	{
		// Queue of supply pallets on the outdoor row (row frame: corner origin, RowDirection), each
		// on its own pair of low rails, and one low three-rail stand per delivered pallet on the hub
		// lane inside the gate (lane frame: gate origin, Inward; deepest stand filled first).
		ReceivingTopCm = Layout.FloorZ + Layout.ReceivingRestCm;
		const FQuat RowRotation = FRotationMatrix::MakeFromXZ(Layout.RowDirection, FVector::UpVector).ToQuat();
		const FVector RowLateral = FVector::CrossProduct(FVector::UpVector, Layout.RowDirection);
		for (int32 Index = 0; Index < Layout.PalletCount; ++Index)
		{
			const double PalletU = PalletUFor(Index);
			const FVector Source = Layout.PivotWorld + Layout.RowDirection * PalletU + FVector(0, 0, Layout.GradeZ + Layout.PalletRestCm * 0.5);
			YardSourceRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sSourceRailPort_%d"), *Prefix, Index),
				FVector(PalletLength, 6, Layout.PalletRestCm), Source + RowLateral * 68, RowRotation));
			YardSourceRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sSourceRailStarboard_%d"), *Prefix, Index),
				FVector(PalletLength, 6, Layout.PalletRestCm), Source - RowLateral * 68, RowRotation));
			// Hub stands use the source stand's geometry: 6 cm rails at +-68 under the pallet's outer
			// runners, inboard of the tyres' inner faces (+-71.8), so the machine straddles the empty
			// nearer stands on its way to a deeper one exactly as it straddles the row's rails.
			ReceivingLateralCm = 68.0;
			const FVector Slot = CenterlineAt(SlotUFor(Index), Layout.FloorZ + Layout.ReceivingRestCm * 0.5);
			const FVector RailSize(PalletLength, 6, Layout.ReceivingRestCm);
			YardSlotRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sHubStandPort_%d"), *Prefix, Index), RailSize, Slot + Lateral * ReceivingLateralCm, StockRotation));
			YardSlotRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sHubStandStarboard_%d"), *Prefix, Index), RailSize, Slot - Lateral * ReceivingLateralCm, StockRotation));
			YardSlotRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sHubStandCenter_%d"), *Prefix, Index), FVector(PalletLength, 14, Layout.ReceivingRestCm), Slot, StockRotation));
			FFreqPalletStock Queued;
			// Carried loads are one layer high: a second layer of sacks rocks on the rounded sacks
			// beneath it when the machine starts moving, and a rocking load is not a stable carry.
			if (!Queued.Create(Owner, Parent, FTransform(RowRotation, Layout.PivotWorld + Layout.RowDirection * PalletU + FVector(0, 0, SourceTop + 0.2)),
				FString::Printf(TEXT("%sSupplies_%d"), *Prefix, Index), Layout.Cargo, true, true))
			{ FailureReason = Queued.GetFailureReason(); return false; }
			YardStock.Add(MoveTemp(Queued));
		}
		for (const TWeakObjectPtr<UStaticMeshComponent>& Rail : YardSourceRails)
			if (!Rail.IsValid()) { FailureReason = TEXT("The physical source rails could not be built"); return false; }
		for (const TWeakObjectPtr<UStaticMeshComponent>& Rail : YardSlotRails)
			if (!Rail.IsValid()) { FailureReason = TEXT("The physical hub stands could not be built"); return false; }
		DeliveredCount = 0;
		SelectPallet(0);
	}
	else
	{
		SupportPort = MakeStandRail(Owner, Parent, *(Prefix + TEXT("PalletSupportPort")),
			FVector(PalletLength, 6, Layout.PalletRestCm),
			CenterlineAt(Layout.PalletU, Layout.GradeZ + Layout.PalletRestCm * 0.5) + Lateral * 68, StockRotation);
		SupportStarboard = MakeStandRail(Owner, Parent, *(Prefix + TEXT("PalletSupportStarboard")),
			FVector(PalletLength, 6, Layout.PalletRestCm),
			CenterlineAt(Layout.PalletU, Layout.GradeZ + Layout.PalletRestCm * 0.5) - Lateral * 68, StockRotation);
		ReceivingTopCm = Layout.FloorZ + Layout.ReceivingRestCm;
		ReceivingLateralCm = 70.0;
		if (IsDriveInTrailer())
		{
			// One low stand per load inside the trailer, deepest first: the hub stand's geometry (6 cm rails at +-68 under
			// the pallet's outer runners, inboard of the tyres' inner faces at +-71.8, and a 14 cm centre rail).
			ReceivingLateralCm = 68.0;
			for (int32 Index = 0; Index < ShiftLoads; ++Index)
			{
				const FVector Slot = CenterlineAt(TrailerStandU(Index), Layout.FloorZ + Layout.ReceivingRestCm * 0.5);
				const FVector RailSize(PalletLength, 6, Layout.ReceivingRestCm);
				TrailerStandRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sTrailerStandPort_%d"), *Prefix, Index), RailSize, Slot + Lateral * ReceivingLateralCm, StockRotation));
				TrailerStandRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sTrailerStandStarboard_%d"), *Prefix, Index), RailSize, Slot - Lateral * ReceivingLateralCm, StockRotation));
				TrailerStandRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sTrailerStandCenter_%d"), *Prefix, Index), FVector(PalletLength, 14, Layout.ReceivingRestCm), Slot, StockRotation));
			}
			for (const TWeakObjectPtr<UStaticMeshComponent>& Rail : TrailerStandRails)
				if (!Rail.IsValid()) { FailureReason = TEXT("The trailer's physical stands could not be built"); return false; }
			ReceivingPort = TrailerStandRails[0];
			ReceivingStarboard = TrailerStandRails[1];
			ReceivingCenter = TrailerStandRails[2];
		}
		// One load sits on a pallet-length stand. Further loads need the same rails to run deeper into
		// the trailer, so each deposited load can be pushed its measured clearance in and the doorway
		// is free again.
		const bool bLongRails = !IsDriveInTrailer() && Layout.TrailerLoadCount > 1;
		const double RailLength = bLongRails ? 480.0 : PalletLength;
		const double RailCenterU = Layout.SillU + Layout.DepositInsideCm + (bLongRails ? 160.0 : 0.0);
		const FVector Receiver = CenterlineAt(RailCenterU, Layout.FloorZ + Layout.ReceivingRestCm * 0.5);
		const FVector RailSize(RailLength, 14, Layout.ReceivingRestCm);
		if (!IsDriveInTrailer())
		{
			ReceivingPort = MakeStandRail(Owner, Parent, *(Prefix + TEXT("PalletReceivingPort")), RailSize, Receiver + Lateral * 70, StockRotation);
			ReceivingStarboard = MakeStandRail(Owner, Parent, *(Prefix + TEXT("PalletReceivingStarboard")), RailSize, Receiver - Lateral * 70, StockRotation);
			ReceivingCenter = MakeStandRail(Owner, Parent, *(Prefix + TEXT("PalletReceivingCenter")), RailSize, Receiver, StockRotation);
		}
		if (bLongRails && ReceivingPort.IsValid() && ReceivingStarboard.IsValid() && ReceivingCenter.IsValid())
		{
			// Steel rails, not the pallet's rubber grip. Min combine keeps the pallet/supply
			// grip for the carry and lets a pushed pallet finish its slide after the mast stops.
			UPhysicalMaterial* Slide = NewObject<UPhysicalMaterial>(Owner, NAME_None, RF_Transient);
			Slide->Friction = 0.06f;
			Slide->StaticFriction = 0.35f;
			Slide->Restitution = 0.f;
			Slide->FrictionCombineMode = EFrictionCombineMode::Min;
			Slide->bOverrideFrictionCombineMode = true;
			ReceivingPort->SetPhysMaterialOverride(Slide);
			ReceivingStarboard->SetPhysMaterialOverride(Slide);
			ReceivingCenter->SetPhysMaterialOverride(Slide);
		}
		if (!SupportPort.IsValid() || !SupportStarboard.IsValid() || !ReceivingPort.IsValid()
			|| !ReceivingStarboard.IsValid() || !ReceivingCenter.IsValid())
		{ FailureReason = TEXT("The physical source/receiving stands could not be built"); return false; }
		// A carried load is one layer high (a second layer of sacks rocks on the sacks beneath it as
		// the machine starts and climbs the ramp); drums, cases and a tote are single-layer anyway.
		if (!Stock.Create(Owner, Parent, FTransform(StockRotation, Layout.HeadStartLoads > 0
				? CenterlineAt(AboardU(0), ReceivingTopCm + 0.2) : CenterlineAt(Layout.PalletU, SourceTop + 0.2)),
			Prefix + TEXT("Supplies"), Layout.Cargo, true, true))
		{ FailureReason = Stock.GetFailureReason(); return false; }
	}

	if (Layout.bYardShuttle)
	{
		// Start in the row frame at the corner, blades toward the supply row. The root's exact offset
		// behind the front axle is measured once the wheel geometry is known (below).
		Layout.TipWorld = Layout.PivotWorld;
		Layout.Inward = Layout.RowDirection;
		bInLaneFrame = false;
		Layout.StartU = 0.0;
	}
	RootUCm = Layout.StartU;
	DriveSpeedNowCmPerSec = 0.0;
	MeasuredDriveSpeedCmPerSec = 0.0;
	DriveDirection = 0.0;
	if (IsDriveInTrailer()) Machine.SetMastTopCm(Layout.MastTopCm);
	if (!Machine.Create(Owner, Parent, RootPoseForU(RootUCm), *(Layout.NamePrefix + TEXT("Loader")), MaterialOverrides))
	{ FailureReason = Machine.GetFailureReason(); return false; }
	if (IsDriveInTrailer())
	{
		FString Stands;
		for (int32 Index = 0; Index < ShiftLoads; ++Index)
			Stands += FString::Printf(TEXT("%s%.0f"), Index > 0 ? TEXT(", ") : TEXT(""), TrailerStandU(Index) - Layout.SillU);
		UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s drive-in loader: container mast top %.1f cm, overhead guard %.1f cm above the tyres; stand centres %s cm past the sill (first load deepest)"),
			*Layout.NamePrefix, Machine.GetMastTopCm(), Machine.GetBodyTopCm(), *Stands);
	}
	for (int32 W = 0; W < 4; ++W)
	{
		UProceduralMeshComponent* Part = Machine.GetPart(static_cast<FFreqForkliftMachine::EPart>(FFreqForkliftMachine::FrontLeftWheel + W));
		WheelCenters[W] = Machine.GetRoot()->GetComponentTransform().InverseTransformPosition(Part->GetComponentLocation());
		// The rolling radius is the collision solid's own half-extent, so the wheel
		// rests exactly tangent to the ground instead of sinking by the difference
		// between the mesh bounds and the support radius.
		double Radius = FMath::Max(Part->CalcBounds(FTransform::Identity).BoxExtent.X,
			Part->CalcBounds(FTransform::Identity).BoxExtent.Z);
		double HalfTread = Part->CalcBounds(FTransform::Identity).BoxExtent.Y;
		for (const FBox& Member : Machine.GetPartMemberBounds(static_cast<FFreqForkliftMachine::EPart>(FFreqForkliftMachine::FrontLeftWheel + W)))
		{
			Radius = FMath::Max(Radius, FMath::Max(Member.GetExtent().X, Member.GetExtent().Z));
			HalfTread = FMath::Max(HalfTread, Member.GetExtent().Y);
		}
		WheelRadii[W] = Radius;
		WheelHalfWidths[W] = HalfTread;
	}
	bWheelGeometryReady = true;
	// Front axle centre ahead of the root (the root frame's X points rearward, see RootPoseForU).
	AxleAheadCm = -0.5 * (WheelCenters[0].X + WheelCenters[1].X);
	if (Layout.bYardShuttle)
	{
		// The corner is the front axle centre while turning, so the root waits AxleAheadCm short of it.
		Layout.StartU = -AxleAheadCm;
		RootUCm = Layout.StartU;
	}
	Machine.SetRootWorldTransform(RootPoseForU(RootUCm));
	// Clear on the apron: the leading blade tips 60 cm short of the approach toe.
	{
		const double TipAhead = FVector::DotProduct(Machine.GetForkTipWorld() - Machine.GetRoot()->GetComponentLocation(), Layout.Inward);
		if (Layout.ClearU == 0.0) Layout.ClearU = -(FMath::Max(TipAhead, 0.0) + 60.0);
	}
	if (!Layout.bYardShuttle && Layout.TrailerLoadCount > 1)
	{
		RampTipWorld = Layout.TipWorld;
		RampInward = Layout.Inward;
		CenterPort = SupportPort;
		CenterStarboard = SupportStarboard;
		SideLateral = FVector::CrossProduct(FVector::UpVector, Layout.Inward).GetSafeNormal();
		// Neighboring bays are about 10 m apart. Alternating the side, and keeping the queue
		// inside 6 m, stops one loader's extra pallets from standing on the next loader's lane.
		// The site can choose the side for its measured layout (SideRowSign); 0 keeps the alternation.
		if (Layout.SideRowSign != 0.0) SideLateral *= FMath::Sign(Layout.SideRowSign);
		else if (Layout.NamePrefix.Contains(TEXT("Two")) || Layout.NamePrefix.Contains(TEXT("Four"))) SideLateral *= -1.0;
		const FQuat SideRotation = FRotationMatrix::MakeFromXZ(SideLateral, FVector::UpVector).ToQuat();
		const int32 Extra = FMath::Clamp(Layout.TrailerLoadCount, 1, 3) - 1;
		for (int32 Index = 0; Index < Extra; ++Index)
		{
			// Beside the apron home, off the ramp centerline, nearest first. The approach along
			// SideLateral reaches this pallet without crossing the ramp or a later pallet.
			// Blade tips stand 410 cm ahead of the apron home. A pallet at 380 cm is already
			// on the blades when the machine turns to face it, so the queue starts past the tips.
			const double Along = 560.0 + Index * 200.0;
			const FVector Source = CenterlineAt(Layout.ClearU, Layout.GradeZ + Layout.PalletRestCm * 0.5) + SideLateral * Along;
			SideRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sSideRailPort_%d"), *Prefix, Index),
				FVector(PalletLength, 6, Layout.PalletRestCm), Source + FVector::CrossProduct(FVector::UpVector, SideLateral) * 68, SideRotation));
			SideRails.Add(MakeStandRail(Owner, Parent, *FString::Printf(TEXT("%sSideRailStarboard_%d"), *Prefix, Index),
				FVector(PalletLength, 6, Layout.PalletRestCm), Source - FVector::CrossProduct(FVector::UpVector, SideLateral) * 68, SideRotation));
			FFreqPalletStock Queued;
			// Load Index + 1 of the shift. A load aboard at a mid-work start stands inside on the rails instead,
			// turned along the lane as the carry leaves it; its side rails stay on the apron, empty.
			const FTransform Staged = Index + 1 < Layout.HeadStartLoads
				? FTransform(StockRotation, CenterlineAt(AboardU(Index + 1), ReceivingTopCm + 0.2))
				: FTransform(SideRotation, CenterlineAt(Layout.ClearU, SourceTop + 0.2) + SideLateral * Along);
			if (!Queued.Create(Owner, Parent, Staged,
				FString::Printf(TEXT("%sSideSupplies_%d"), *Prefix, Index), Layout.Cargo, true, true))
			{ FailureReason = Queued.GetFailureReason(); return false; }
			SideStock.Add(MoveTemp(Queued));
		}
	}
	// Mid-work start: the loader stands where its shift has reached. With every load aboard it is backing out, its tips
	// just clear of the last pallet at the rail-side fork height; otherwise it is on its apron home. The active load is
	// the last one aboard, and the delivered count is what the next stage expects to find at that point of the shift.
	const bool bBackingOut = Layout.HeadStartLoads > 0 && Layout.HeadStartLoads == ShiftLoads;
	if (Layout.HeadStartLoads > 0)
	{
		const double TipAhead = FVector::DotProduct(Machine.GetForkTipWorld() - Machine.GetRoot()->GetComponentLocation(), Layout.Inward);
		RootUCm = bBackingOut ? TrailerDepositCentreU() - PalletLength * 0.5 - TipAhead - HeadStartTipClearCm : Layout.ClearU;
		if (bBackingOut && IsDriveInTrailer()) RootUCm = TrailerStandU(Layout.HeadStartLoads - 1) - PalletLength * 0.5 - TipAhead - HeadStartTipClearCm;
		Machine.SetRootWorldTransform(RootPoseForU(RootUCm));
		DeliveredCount = bBackingOut ? ShiftLoads - 1 : Layout.HeadStartLoads;
		SelectPallet(Layout.HeadStartLoads - 1);
	}
	// Measurement before any correction: report the layout and the actual surface
	// under each wheel at the starting pose, not the expected one.
	{
		FString Profile;
		for (const FVector2D& Point : Layout.ProfileCm) Profile += FString::Printf(TEXT("(%.1f,%.1f) "), Point.X, Point.Y);
		UE_LOG(LogTemp, Display, TEXT("FREQ handoff layout: tip_world=(%.1f,%.1f,%.1f) inward=(%.2f,%.2f,%.2f) grade_z=%.1f floor_z=%.1f sill_u=%.1f clear_u=%.1f start_u=%.1f pallet_u=%.1f profile=%s"),
			Layout.TipWorld.X, Layout.TipWorld.Y, Layout.TipWorld.Z, Layout.Inward.X, Layout.Inward.Y, Layout.Inward.Z,
			Layout.GradeZ, Layout.FloorZ, Layout.SillU, Layout.ClearU, Layout.StartU, Layout.PalletU, *Profile.TrimEnd());
	}
	if (UWorld* World = Owner->GetWorld())
	{
		const FTransform Park = RootPoseForU(RootUCm);
		FCollisionQueryParams Probe(SCENE_QUERY_STAT(FreqLoaderWheelMeasurement), false);
		IgnoreMachine(Probe);
		for (int32 W = 0; W < 4; ++W)
		{
			const FVector Center = Park.TransformPosition(WheelCenters[W]);
			FHitResult Hit;
			// Bounded like the pose query: the measurement must read the surface the wheel rests on,
			// not a header or roof far above it.
			const bool bHit = World->SweepSingleByChannel(Hit, Center + FVector(0, 0, WheelProbeUpCm), Center - FVector(0, 0, WheelProbeDownCm),
				FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(WheelRadii[W]), Probe);
			UE_LOG(LogTemp, Display, TEXT("FREQ loader wheel measure: wheel=%d center=(%.1f,%.1f,%.1f) radius=%.1f hit=%d component=%s start_penetrating=%d penetration=%.2f surface_z=%.1f bearing_z=%.3f centre_at_hit_z=%.1f"),
				W, Center.X, Center.Y, Center.Z, WheelRadii[W], bHit ? 1 : 0,
				bHit && Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("none"),
				bHit && Hit.bStartPenetrating ? 1 : 0, bHit ? Hit.PenetrationDepth : 0.0,
				bHit ? Hit.ImpactPoint.Z : -9999.0, bHit ? SphereBearing(Hit).Z : 0.0,
				bHit ? Hit.Location.Z : -9999.0);
		}
		TArray<USceneComponent*> Inventory;
		Machine.GetRoot()->GetChildrenComponents(true, Inventory);
		for (USceneComponent* Child : Inventory)
		{
			const UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(Child);
			if (!Primitive) continue;
			const FVector Extent = Primitive->Bounds.BoxExtent;
			UE_LOG(LogTemp, Display, TEXT("FREQ loader part: %s collision=%d loc=(%.1f,%.1f,%.1f) extent=(%.1f,%.1f,%.1f)"),
				*Primitive->GetName(), static_cast<int32>(Primitive->GetCollisionEnabled()),
				Primitive->GetComponentLocation().X, Primitive->GetComponentLocation().Y, Primitive->GetComponentLocation().Z,
				Extent.X, Extent.Y, Extent.Z);
		}
	}
	Machine.SetLiftFrameWorldRotation(FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat());
	GripMaterial = NewObject<UPhysicalMaterial>(Owner, *(Layout.NamePrefix + TEXT("ForkGrip")), RF_Transient);
	GripMaterial->Friction = 0.8f;
	GripMaterial->StaticFriction = 0.9f;
	GripMaterial->Restitution = 0.0f;
	for (UBoxComponent* Fork : Machine.GetForkContactComponents()) Fork->SetPhysMaterialOverride(GripMaterial.Get());
	FailureReason.Reset();
	// Staged blade height: the machine is created with its carriage at the approach travel
	// height, never with the tines resting across whatever solid lies ahead of the start
	// pose (the raised warehouse platform sits inside the fork reach of a machine standing
	// on the bay floor). The height is a machine parameter, not a load attachment.
	const double SourceTopZ = Layout.GradeZ + Layout.PalletRestCm;
	const double InitialTop = bBackingOut ? ReceivingTopCm + InsertionTop : TravelForkTopZ(SourceTopZ + InsertionTop);
	const double InitialLift = FMath::Clamp(InitialTop - RestForkTopZ(), 0.0, FFreqForkliftMachine::MaxLiftHeightCm);
	Machine.SetLiftHeightCm(InitialLift);
	// The initial pose is checked like every later pose: every wheel must bear on an actual
	// blocking surface and no wheel, blade, mast, carriage or body solid may start inside
	// the platform, the stands, the load or the building. An invalid start rejects motion
	// instead of letting the machine drive out of an intersecting placement. A mid-work start stands on the ramp, whose
	// collision need not answer queries yet in the frame it was built: its pose is checked when the settle ends instead.
	if (Layout.HeadStartLoads == 0)
	{
		FString Reason;
		const FTransform Park = Machine.GetRoot()->GetComponentTransform();
		FTransform Nudged = Park;
		Nudged.SetLocation(Park.GetLocation() + Layout.Inward * 0.01);
		if (!WheelsSupportedAt(Park, Reason) || !MotionClear(Nudged, InitialLift, false, Reason))
		{
			Block(FString::Printf(TEXT("the initial warehouse pose is not physically valid: %s"), *Reason));
			return true;
		}
	}
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: initial pose %s at u=%.1f root_z=%.1f lift=%.1f fork_top=%.1f rest_fork_top=%.1f"),
		Layout.HeadStartLoads > 0 ? TEXT("set, checked after the settle,") : TEXT("valid"),
		RootUCm, Machine.GetRoot()->GetComponentLocation().Z, InitialLift, ForkTopZ(), RestForkTopZ());
	EnterStage(EStage::SettleSource);
	return true;
}

FVector FFreqForkliftHandoff::CenterlineAt(double U, double Z) const
{
	return FVector(Layout.TipWorld.X, Layout.TipWorld.Y, Z) + Layout.Inward * U;
}

double FFreqForkliftHandoff::SurfaceZAtU(double U) const
{
	// The side leg is flat apron beside the lane. The ramp profile belongs to the trailer lane only.
	if (bSideFrame) return Layout.GradeZ;
	const TArray<FVector2D>& P = Layout.ProfileCm;
	if (P.IsEmpty()) return Layout.GradeZ;
	if (U < P[0].X) return Layout.GradeZ;
	for (int32 Index = 0; Index + 1 < P.Num(); ++Index)
	{
		if (U > P[Index + 1].X) continue;
		const double Span = P[Index + 1].X - P[Index].X;
		// A step (two points at one u) reports its upper height at that u.
		if (Span <= 1e-6) return Layout.GradeZ + FMath::Max(P[Index].Y, P[Index + 1].Y);
		return Layout.GradeZ + FMath::Lerp(P[Index].Y, P[Index + 1].Y, (U - P[Index].X) / Span);
	}
	return Layout.GradeZ + P.Last().Y;
}

double FFreqForkliftHandoff::WheelCenterSupportZ(double U, double Radius) const
{
	// Upper envelope of a wheel circle against every finite surface segment of the
	// route profile (and the flats before and after it). At a toe, kink or sill the
	// contact may lie ahead of or behind the axle, not directly below it.
	double Result = -DBL_MAX;
	const TArray<FVector2D>& P = Layout.ProfileCm;
	auto Consider = [&](double Start, double End, double Slope)
	{
		const double T = FMath::Clamp(U + Radius * Slope / FMath::Sqrt(1 + Slope * Slope), Start, End);
		if (FMath::Abs(T - U) > Radius) return;
		Result = FMath::Max(Result, SurfaceZAtU(T) + FMath::Sqrt(FMath::Max(0.0, Radius * Radius - FMath::Square(T - U))));
	};
	if (P.IsEmpty()) { Consider(-DBL_MAX, DBL_MAX, 0.0); return Result; }
	Consider(-DBL_MAX, P[0].X, 0.0);
	for (int32 Index = 0; Index + 1 < P.Num(); ++Index)
	{
		const double Span = P[Index + 1].X - P[Index].X;
		if (Span <= 1e-6)
		{
			// A vertical step: the wheel may rest on its upper edge.
			const double EdgeZ = Layout.GradeZ + FMath::Max(P[Index].Y, P[Index + 1].Y);
			if (FMath::Abs(P[Index].X - U) <= Radius)
				Result = FMath::Max(Result, EdgeZ + FMath::Sqrt(FMath::Max(0.0, Radius * Radius - FMath::Square(P[Index].X - U))));
			continue;
		}
		Consider(P[Index].X, P[Index + 1].X, (P[Index + 1].Y - P[Index].Y) / Span);
	}
	Consider(P.Last().X, DBL_MAX, 0.0);
	return Result;
}

FTransform FFreqForkliftHandoff::RootPoseForU(double U) const
{
	if (!bWheelGeometryReady)
		return FTransform(FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat(), CenterlineAt(U, Layout.GradeZ + 0.9));
	auto RequiredRootZ = [&](int32 Wheel, double Pitch, bool bLogFallback)
	{
		const FVector& C = WheelCenters[Wheel];
		const double WheelU = U - C.X * FMath::Cos(Pitch) - C.Z * FMath::Sin(Pitch);
		const FVector Forward = Layout.Inward * FMath::Cos(Pitch) + FVector::UpVector * FMath::Sin(Pitch);
		const FVector Normal = FVector::UpVector * FMath::Cos(Pitch) - Layout.Inward * FMath::Sin(Pitch);
		const FTransform ProbePose(FRotationMatrix::MakeFromXZ(-Forward, Normal).ToQuat(), CenterlineAt(U, 0.0));
		const FVector WheelAtZero = ProbePose.TransformPosition(C);
		// Analytic route envelope (apron -> ramp -> trailer floor) for this wheel: the actual
		// surface is searched in a bounded band around it, so a raised platform or a lip is
		// found while a door header, trailer roof or building roof above the lane is not.
		const double AnalyticRootZ = WheelCenterSupportZ(WheelU, WheelRadii[Wheel])
			+ C.X * FMath::Sin(Pitch) - C.Z * FMath::Cos(Pitch);
		if (OwnerActor.IsValid() && OwnerActor->GetWorld())
		{
			FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqLoaderActualWheelSupport), false);
			IgnoreMachine(Query);
			Query.AddIgnoredComponent(SupportPort.Get());
			Query.AddIgnoredComponent(SupportStarboard.Get());
			Query.AddIgnoredComponent(ReceivingPort.Get());
			Query.AddIgnoredComponent(ReceivingStarboard.Get());
			Query.AddIgnoredComponent(ReceivingCenter.Get());
			Query.AddIgnoredComponent(GetPalletBody());
			for (const auto& Cargo : ActiveStock().GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());

			FHitResult Hit;
			const FVector Expected = WheelAtZero + FVector(0.0, 0.0, AnalyticRootZ);
			bool bHit = false;
			// The first thing the descending sphere meets may be an edge too steep for a
			// wheel to roll over (a curb, a step face). That is an obstacle for the motion
			// guard to name, not a bearing surface: the wheel's true support is what lies
			// beneath, so the probe looks past such a component (a bounded number of times).
			// A drive-in loader inside the trailer also looks past a wall or door post beside the tread.
			const FVector Axle = FVector::CrossProduct(FVector::UpVector, Layout.Inward).GetSafeNormal();
			for (int32 Attempt = 0; Attempt < 5; ++Attempt)
			{
				bHit = OwnerActor->GetWorld()->SweepSingleByChannel(
					Hit,
					Expected + FVector(0.0, 0.0, WheelProbeUpCm),
					Expected - FVector(0.0, 0.0, WheelProbeDownCm),
					FQuat::Identity,
					ECC_Visibility,
					FCollisionShape::MakeSphere(WheelRadii[Wheel]),
					Query);
				if (bHit && Hit.GetComponent() && IsBesideTread(Wheel, Hit, Axle))
				{
					Query.AddIgnoredComponent(Hit.GetComponent());
					continue;
				}
				if (!bHit || Hit.bStartPenetrating || SphereBearing(Hit).Z >= 0.8 || !Hit.GetComponent()) break;
				Query.AddIgnoredComponent(Hit.GetComponent());
			}
			if (bHit && !Hit.bStartPenetrating && SphereBearing(Hit).Z >= 0.8)
			{
				// The sweep returns the rolling sphere centre at first contact. Solving
				// from that world point makes the loader follow a real raised platform,
				// ramp or apron instead of assuming the apron plane under every wheel.
				return Hit.Location.Z - WheelAtZero.Z;
			}
			// Diagnostic: a rejected probe falls back to the analytic envelope, which can seat
			// a wheel inside real geometry; record why so the interface can be corrected.
			if (bLogFallback)
			{
				UE_LOG(LogTemp, Warning, TEXT("FREQ wheel pose probe fallback: wheel=%d u=%.1f expected_centre=(%.1f,%.1f,%.1f) hit=%d component=%s start_pen=%d depth=%.2f impact=(%.1f,%.1f,%.1f) face_normal=(%.2f,%.2f,%.2f) bearing_z=%.3f location_z=%.1f"),
					Wheel, U, Expected.X, Expected.Y, Expected.Z, bHit ? 1 : 0,
					bHit && Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("none"),
					bHit && Hit.bStartPenetrating ? 1 : 0, bHit ? Hit.PenetrationDepth : 0.0,
					Hit.ImpactPoint.X, Hit.ImpactPoint.Y, Hit.ImpactPoint.Z,
					Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z, bHit ? SphereBearing(Hit).Z : 0.0, Hit.Location.Z);
			}
		}
		// Synthetic handoff tests and an unbuilt world retain the analytic route
		// envelope. Production uses the measured blocking surface whenever present.
		return AnalyticRootZ;
	};
	double Low = -FMath::DegreesToRadians(30.0), High = FMath::DegreesToRadians(30.0);
	for (int32 I = 0; I < 28; ++I)
	{
		const double Mid = (Low + High) * 0.5;
		if (RequiredRootZ(0, Mid, false) > RequiredRootZ(2, Mid, false)) Low = Mid; else High = Mid;
	}
	const double Pitch = (Low + High) * 0.5;
	const FVector Forward = Layout.Inward * FMath::Cos(Pitch) + FVector::UpVector * FMath::Sin(Pitch);
	const FVector Normal = FVector::UpVector * FMath::Cos(Pitch) - Layout.Inward * FMath::Sin(Pitch);
	const double Z = FMath::Max(RequiredRootZ(0, Pitch, true), RequiredRootZ(2, Pitch, true)) + 0.15;
	return FTransform(FRotationMatrix::MakeFromXZ(-Forward, Normal).ToQuat(), CenterlineAt(U, Z));
}

FBox FFreqForkliftHandoff::GetPalletBounds() const
{
	return GetPalletBody() ? GetPalletBody()->Bounds.GetBox() : FBox(ForceInit);
}

double FFreqForkliftHandoff::PalletBottomZ() const
{
	const FBox B = GetPalletBounds();
	return B.IsValid ? B.Min.Z : -DBL_MAX;
}

double FFreqForkliftHandoff::ForkTopZ() const { return Machine.GetForkContactBoundsWorld().Max.Z; }

double FFreqForkliftHandoff::RestForkTopZ() const
{
	// The lift frame rises along the root's up axis; with the carriage fully lowered the
	// fork top sits this much lower than it does now.
	return ForkTopZ() - Machine.GetLiftHeightCm() * FMath::Max(Machine.GetRoot() ? Machine.GetRoot()->GetUpVector().Z : 1.0, 0.5);
}

double FFreqForkliftHandoff::BladeClearTopZ() const
{
	// Sample the actual surface under each blade from heel to tip (the tips reach 4 m
	// ahead of the root, over the threshold crest while the machine still stands on
	// the bay floor). The pallet, supplies and stands are not surfaces to clear.
	const FBox Tines[2] = { FFreqForkliftMachine::ForkTineLocalBounds(0), FFreqForkliftMachine::ForkTineLocalBounds(1) };
	const FTransform LiftXf = Machine.GetLiftFrame() ? Machine.GetLiftFrame()->GetComponentTransform() : FTransform::Identity;
	double Highest = -DBL_MAX;
	for (const FBox& Tine : Tines)
	{
		const double Y = Tine.GetCenter().Y;
		for (double X : { Tine.Max.X, (2.0 * Tine.Max.X + Tine.Min.X) / 3.0, (Tine.Max.X + 2.0 * Tine.Min.X) / 3.0, Tine.Min.X })
		{
			const FVector Under = LiftXf.TransformPosition(FVector(X, Y, Tine.Min.Z));
			Highest = FMath::Max(Highest, GroundZUnder(Under, 60.0, 400.0));
		}
	}
	if (Highest <= -DBL_MAX) return -DBL_MAX;
	return Highest + (Tines[0].Max.Z - Tines[0].Min.Z) + BladeTravelClearanceCm;
}

double FFreqForkliftHandoff::TravelForkTopZ(double RequiredTopZ) const
{
	// Never below the height the job needs, never so low that the machine's own rest
	// height on a rising surface (bay floor -> threshold crest) would need negative lift,
	// and never so low that a blade would cross the actual surface under its length.
	return FMath::Max(FMath::Max(RequiredTopZ, RestForkTopZ() + LiftReserveCm), BladeClearTopZ());
}

double FFreqForkliftHandoff::GroundZUnder(const FVector& WorldPoint, double ProbeUpCm, double ProbeDownCm) const
{
	if (!OwnerActor.IsValid() || !OwnerActor->GetWorld()) return -DBL_MAX;
	FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqLoaderGroundUnder), false);
	IgnoreMachine(Query);
	Query.AddIgnoredComponent(SupportPort.Get());
	Query.AddIgnoredComponent(SupportStarboard.Get());
	Query.AddIgnoredComponent(ReceivingPort.Get());
	Query.AddIgnoredComponent(ReceivingStarboard.Get());
	Query.AddIgnoredComponent(ReceivingCenter.Get());
	// Every drive-in stand, not only the active one: the carried load and the blades pass over the empty nearer stands.
	for (const TWeakObjectPtr<UStaticMeshComponent>& Rail : TrailerStandRails) Query.AddIgnoredComponent(Rail.Get());
	Query.AddIgnoredComponent(GetPalletBody());
	for (const auto& Cargo : ActiveStock().GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());
	FHitResult Hit;
	const FVector Start(WorldPoint.X, WorldPoint.Y, WorldPoint.Z + ProbeUpCm);
	const FVector End(WorldPoint.X, WorldPoint.Y, WorldPoint.Z - ProbeDownCm);
	if (OwnerActor->GetWorld()->LineTraceSingleByChannel(Hit, Start, End, ECC_Visibility, Query)
		&& Hit.bBlockingHit && !Hit.bStartPenetrating && Hit.ImpactNormal.Z >= 0.5)
	{
		return Hit.ImpactPoint.Z;
	}
	return -DBL_MAX;
}

bool FFreqForkliftHandoff::HasUsableForkEngagement() const
{
	UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet || !CargoSupportHeld()) return false;
	const TArray<UBoxComponent*> Forks = Machine.GetForkContactComponents();
	if (Forks.Num() != 2) return false;
	bool Sides[2] = {};
	for (const UBoxComponent* Fork : Forks)
	{
		const FBox B = BoxInFrame(Fork, Pallet->GetComponentTransform());
		const int32 Side = B.GetCenter().Y < 0 ? 0 : 1;
		const double PocketY = Side == 0 ? -47.0 : 47.0;
		const double Depth = FMath::Min(60.0, B.Max.X) - FMath::Max(-60.0, B.Min.X);
		if (Sides[Side] || Depth < 100.0 || B.Min.Y < PocketY - 12.0 || B.Max.Y > PocketY + 12.0
			|| B.Min.Z < 4.5 || B.Max.Z > DeckUnderside + ContactSlack) return false;
		Sides[Side] = true;
	}
	return Sides[0] && Sides[1];
}

bool FFreqForkliftHandoff::HasForkBearing() const
{
	if (!HasUsableForkEngagement()) return false;
	UStaticMeshComponent* Pallet = GetPalletBody();
	for (const UBoxComponent* Fork : Machine.GetForkContactComponents())
	{
		const FBox B = BoxInFrame(Fork, Pallet->GetComponentTransform());
		if (FMath::Abs(B.Max.Z - DeckUnderside) > ContactSlack) return false;
		for (double X : {-30.0, 30.0})
		{
			const FVector Local(X, B.GetCenter().Y, B.Max.Z);
			FHitResult Hit;
			if (!Pallet->LineTraceComponent(Hit,
				Pallet->GetComponentTransform().TransformPosition(Local - FVector(0, 0, 2.0)),
				Pallet->GetComponentTransform().TransformPosition(Local + FVector(0, 0, 2.0)), FCollisionQueryParams())
				|| FVector::DotProduct(Hit.ImpactNormal, Pallet->GetUpVector()) > -0.8) return false;
		}
	}
	return true;
}

bool FFreqForkliftHandoff::PalletOnSupports(bool bReceiver) const
{
	const UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet || !Pallet->GetWorld()) return false;
	UStaticMeshComponent* Rails[] = {bReceiver ? ReceivingPort.Get() : SupportPort.Get(),
		bReceiver ? ReceivingStarboard.Get() : SupportStarboard.Get()};
	const double Lateral = bReceiver ? ReceivingLateralCm : 68.0;
	for (int32 Side = 0; Side < 2; ++Side)
	{
		if (!Rails[Side]) return false;
		for (double X : {-30.0, 30.0})
		{
			const FVector Bottom = Pallet->GetComponentTransform().TransformPosition(FVector(X, Side == 0 ? Lateral : -Lateral, 0));
			FHitResult Hit;
			if (!Rails[Side]->LineTraceComponent(Hit, Bottom + FVector(0, 0, 2), Bottom - FVector(0, 0, 2), FCollisionQueryParams())
				|| Hit.ImpactNormal.Z < 0.9 || FMath::Abs(Bottom.Z - Hit.ImpactPoint.Z) > ContactSlack) return false;
		}
	}
	return true;
}

bool FFreqForkliftHandoff::HasSourceSeparation() const
{
	return GetPalletBody() && PalletBottomZ() >= Layout.GradeZ + 8.0
		&& !PalletOnSupports(false) && HasForkBearing() && ActiveStock().IsCargoSupported();
}

bool FFreqForkliftHandoff::HasReceivingSupport() const { return PalletOnSupports(true) && ActiveStock().IsCargoSupported(); }

bool FFreqForkliftHandoff::IsLoadStable(double MaxSpeed) const
{
	const UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet || !ActiveStock().IsCargoSupported() || Pallet->GetUpVector().Z < 0.985
		|| Pallet->GetPhysicsLinearVelocity().Size() > MaxSpeed
		|| Pallet->GetPhysicsAngularVelocityInDegrees().Size() > 6.0) return false;
	for (const auto& Cargo : ActiveStock().GetCargoBodies())
		if (!Cargo.IsValid() || Cargo->GetPhysicsLinearVelocity().Size() > MaxSpeed
			|| Cargo->GetPhysicsAngularVelocityInDegrees().Size() > 6.0) return false;
	return true;
}

void FFreqForkliftHandoff::IgnoreMachine(FCollisionQueryParams& Params) const
{
	if (!Machine.GetRoot()) return;
	TArray<USceneComponent*> Parts;
	Machine.GetRoot()->GetChildrenComponents(true, Parts);
	for (USceneComponent* Part : Parts)
		if (UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(Part)) Params.AddIgnoredComponent(Primitive);
}

bool FFreqForkliftHandoff::WheelsSupportedAt(const FTransform& Pose, FString& Reason) const
{
	if (!OwnerActor.IsValid() || !OwnerActor->GetWorld()) return false;
	FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqLoaderWheelSupport), false);
	IgnoreMachine(Query);
	bool bSupported = true;
	const FVector Axle = Pose.GetUnitAxis(EAxis::Y);
	for (int32 W = 0; W < 4; ++W)
	{
		const FVector Center = Pose.TransformPosition(WheelCenters[W]);
		FHitResult Hit;
		bool bHit = false;
		// A drive-in loader's tyre bears on what lies under its tread, never on a wall or post beside it.
		FCollisionQueryParams WheelQuery = Query;
		for (int32 Attempt = 0; Attempt < 4; ++Attempt)
		{
			bHit = OwnerActor->GetWorld()->SweepSingleByChannel(Hit, Center + FVector(0, 0, 8), Center - FVector(0, 0, 8),
				FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(WheelRadii[W]), WheelQuery);
			if (!bHit || !Hit.GetComponent() || !IsBesideTread(W, Hit, Axle)) break;
			WheelQuery.AddIgnoredComponent(Hit.GetComponent());
		}
		if (!bHit || Hit.bStartPenetrating || SphereBearing(Hit).Z < 0.8 || FMath::Abs(Hit.Location.Z - Center.Z) > 2.0)
		{
			bSupported = false;
			if (Reason.IsEmpty())
			{
				const UProceduralMeshComponent* WheelPart = Machine.GetPart(static_cast<FFreqForkliftMachine::EPart>(FFreqForkliftMachine::FrontLeftWheel + W));
				// The wheel met a solid whose edge or face is too steep to roll over: name it
				// as the obstruction rather than as missing ground.
				if (bHit && !Hit.bStartPenetrating && SphereBearing(Hit).Z < 0.8 && Hit.GetComponent())
					Reason = FString::Printf(TEXT("the machine is obstructed: %s against %s"),
						WheelPart ? *WheelPart->GetName() : TEXT("wheel"), *Hit.GetComponent()->GetName());
				else
					Reason = FString::Printf(TEXT("wheel %d lacks the actual ground/ramp bearing at the proposed pose"), W);
			}
			UE_LOG(LogTemp, Warning, TEXT("FREQ wheel support reject: wheel=%d center=(%.1f,%.1f,%.1f) radius=%.1f hit=%d component=%s start_penetrating=%d penetration=%.2f surface_z=%.1f bearing_z=%.3f centre_at_hit_z=%.1f"),
				W, Center.X, Center.Y, Center.Z, WheelRadii[W], bHit ? 1 : 0,
				bHit && Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("none"),
				bHit && Hit.bStartPenetrating ? 1 : 0, bHit ? Hit.PenetrationDepth : 0.0,
				bHit ? Hit.ImpactPoint.Z : -9999.0, bHit ? SphereBearing(Hit).Z : 0.0,
				bHit ? Hit.Location.Z : -9999.0);
		}
	}
	return bSupported;
}

bool FFreqForkliftHandoff::MotionClear(const FTransform& NextRoot, double NextLift, bool bCarry, FString& Reason,
	bool* RollingBearingContact) const
{
	if (RollingBearingContact) *RollingBearingContact = false;
	if (!OwnerActor.IsValid() || !OwnerActor->GetWorld() || !Machine.GetRoot()) return false;
	UWorld* World = OwnerActor->GetWorld();
	const FTransform CurrentRoot = Machine.GetRoot()->GetComponentTransform();
	const FTransform CurrentLift = Machine.GetLiftFrame()->GetComponentTransform();
	const FQuat Level = FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat();
	const FTransform NextFrame(Level, NextRoot.TransformPosition(FVector(0, 0, NextLift)));
	FCollisionQueryParams Query(SCENE_QUERY_STAT(FreqLoaderSweptMotion));
	IgnoreMachine(Query);
	LastBlocker.Reset();
	if (bIgnoreLoadClearance)
	{
		// The push drives the forks into a pallet that is already on the rails. Clearance ignores
		// those bodies so the kinematic forks can meet them; the physics contact is what moves them.
		auto IgnoreStock = [&Query](const FFreqPalletStock& Item)
		{
			Query.AddIgnoredComponent(Item.GetPalletBody());
			for (const auto& Cargo : Item.GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());
		};
		IgnoreStock(Stock);
		for (const FFreqPalletStock& Item : SideStock) IgnoreStock(Item);
	}
	if (bIgnoreDeliveredClearance)
	{
		// A later trailer load goes in against the load already inside: the tine tips meet that
		// pallet's deck face and the contact slides it deeper. Only the delivered loads are ignored;
		// the trailer structure, door leaves, header and everything else still reject the motion.
		for (int32 Index = 0; Index < PalletIndex; ++Index)
		{
			if (const FFreqPalletStock* Item = DeliveredStock(Index))
			{
				Query.AddIgnoredComponent(Item->GetPalletBody());
				for (const auto& Cargo : Item->GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());
			}
		}
	}
	if (bCarry)
	{
		Query.AddIgnoredComponent(GetPalletBody());
		for (const auto& Cargo : ActiveStock().GetCargoBodies()) Query.AddIgnoredComponent(Cargo.Get());
	}
	TArray<USceneComponent*> Parts;
	Machine.GetRoot()->GetChildrenComponents(true, Parts);
	for (USceneComponent* Part : Parts)
	{
		UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(Part);
		if (!Primitive || Primitive->GetCollisionEnabled() == ECollisionEnabled::NoCollision) continue;
		const bool bLiftPart = Primitive->IsAttachedTo(Machine.GetLiftFrame());
		const FTransform Candidate = Primitive->GetComponentTransform().GetRelativeTransform(bLiftPart ? CurrentLift : CurrentRoot)
			* (bLiftPart ? NextFrame : NextRoot);
		// Sweep explicit shapes, not a component sweep: the engine's component
		// sweep discards every actor welded to the swept shape's owner, and here
		// the loader, the stands and the building structure can share one actor.
		// Wheels use their rolling sphere; every other part uses its actual
		// closed-solid bounds so the part envelope cannot overlap the ground slab.
		const int32 PartIndex = Machine.FindPartIndex(Primitive);
		// A round wheel rests tangent on the surface it rolls on. Sweeping its full
		// closed-solid box digs the box corners a few millimetres into that surface
		// and reads as a false start-penetration against the ground slab, so wheels
		// sweep the rolling sphere WheelsSupportedAt already validates. This still
		// blocks a real obstacle the wheel drives into (wall, post, ramp step) but
		// not the ground it rides on.
		if (PartIndex >= FFreqForkliftMachine::FrontLeftWheel && PartIndex <= FFreqForkliftMachine::RearRightWheel)
		{
			const int32 Wheel = PartIndex - FFreqForkliftMachine::FrontLeftWheel;
			const FVector WheelStart = Primitive->GetComponentLocation();
			const FVector WheelEnd = Candidate.GetLocation();
			const FVector WheelMove = WheelEnd - WheelStart;
			// The pose solver lifts a rolling sphere over any edge lower than its radius, so
			// the current-to-next sweep never meets a step face. A wheel actually rolls over
			// an edge only while the contact direction stays within the bearing limit (a
			// step under ~20 % of the radius); a steeper edge or a face is a solid obstacle.
			// Sweep the wheel at its current height along the planar move to find it.
			const FVector PlanarMove(WheelMove.X, WheelMove.Y, 0.0);
			// A drive-in loader's tyre meets only what lies in front of or under its tread: a contact beside the tread
			// (a trailer wall or door post that the rolling sphere's bulge reaches) is looked past and the sweep repeated
			// without it. The body, mast and forks still sweep their exact solids against those side structures.
			const FVector Axle = Primitive->GetComponentTransform().GetUnitAxis(EAxis::Y);
			FCollisionQueryParams WheelQuery = Query;
			auto SweepTread = [&](TArray<FHitResult>& Out, const FVector& From, const FVector& To)
			{
				for (int32 Attempt = 0; Attempt < 4; ++Attempt)
				{
					Out.Reset();
					World->SweepMultiByChannel(Out, From, To, FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(WheelRadii[Wheel]), WheelQuery);
					const FHitResult* Beside = Out.FindByPredicate([&](const FHitResult& H)
						{ return H.bBlockingHit && H.GetComponent() && IsBesideTread(Wheel, H, Axle); });
					if (!Beside) return;
					WheelQuery.AddIgnoredComponent(Beside->GetComponent());
				}
			};
			if (!PlanarMove.IsNearlyZero(0.001))
			{
				// One centimetre of look-ahead: a contact that would land exactly at the end
				// of this step reads as a tangent touch and is otherwise not reported.
				const FVector PlanarProbe = PlanarMove + PlanarMove.GetSafeNormal() * 1.0;
				TArray<FHitResult> ClimbHits;
				SweepTread(ClimbHits, WheelStart, WheelStart + PlanarProbe);
				for (const FHitResult& Hit : ClimbHits)
				{
					if (!Hit.bBlockingHit || IsBesideTread(Wheel, Hit, Axle)) continue;
					const FVector Bearing = SphereBearing(Hit);
					if (Bearing.Z >= 0.8) continue;
					const bool bInto = Hit.bStartPenetrating ? Hit.PenetrationDepth > 0.25
						: FVector::DotProduct(PlanarMove, Bearing) < -0.001;
					if (!bInto) continue;
					UE_LOG(LogTemp, Warning, TEXT("FREQ wheel obstacle: part=%s u=%.1f against=%s bearing_z=%.3f impact=(%.1f,%.1f,%.1f) start_pen=%d depth=%.2f"),
						*Primitive->GetName(), RootUCm, Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"),
						Bearing.Z, Hit.ImpactPoint.X, Hit.ImpactPoint.Y, Hit.ImpactPoint.Z, Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth);
					LastBlocker = Hit.GetComponent() ? Hit.GetComponent()->GetName() : FString(TEXT("world collision"));
					Reason = FString::Printf(TEXT("the machine is obstructed: %s against %s"), *Primitive->GetName(),
						Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world collision"));
					return false;
				}
			}
			TArray<FHitResult> Hits;
			SweepTread(Hits, WheelStart, WheelEnd);
			for (const FHitResult& Hit : Hits)
			{
				UE_LOG(LogTemp, Verbose, TEXT("FREQ motion sweep: part=%s(wheel) u=%.1f against=%s move_dot=%.3f start_pen=%d depth=%.2f"),
					*Primitive->GetName(), RootUCm, Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"),
					FVector::DotProduct(WheelMove, Hit.ImpactNormal), Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth);
				if (IsBesideTread(Wheel, Hit, Axle) || !MovingIntoHit(Hit, WheelMove)) continue;
				const FVector Bearing = SphereBearing(Hit);
				// A long-frame chord can cut the rolling arc at a supported crest. Tell the
				// motor to shorten that move; never approve this intersecting sweep.
				if (RollingBearingContact && !Hit.bStartPenetrating && Bearing.Z >= 0.8)
					*RollingBearingContact = true;
				UE_LOG(LogTemp, Verbose, TEXT("FREQ rolling sweep reject: part=%s u=%.3f against=%s start_pen=%d depth=%.6f time=%.6f face=(%.6f,%.6f,%.6f) bearing=(%.6f,%.6f,%.6f) move=(%.6f,%.6f,%.6f)"),
					*Primitive->GetName(), RootUCm, Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"),
					Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth, Hit.Time,
					Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z, Bearing.X, Bearing.Y, Bearing.Z,
					WheelMove.X, WheelMove.Y, WheelMove.Z);
				LastBlocker = Hit.GetComponent() ? Hit.GetComponent()->GetName() : FString(TEXT("world collision"));
				Reason = FString::Printf(TEXT("the machine is obstructed: %s against %s"), *Primitive->GetName(),
					Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world collision"));
				return false;
			}
			continue;
		}
	// Member bounds (the swept broad-phase shape) and the actual closed-solid
	// vertices are index-aligned per part; keep both so a rejection can be
	// checked against the real geometry instead of the box that encloses it.
	static const TArray<FBox> EmptyBounds;
	static const TArray<TArray<FVector>> EmptyConvex;
	const TArray<FBox>* MemberBoundsPtr = &EmptyBounds;
	const TArray<TArray<FVector>>* MemberConvexPtr = &EmptyConvex;
	if (PartIndex != INDEX_NONE)
	{
		const auto PartEnum = static_cast<FFreqForkliftMachine::EPart>(PartIndex);
		MemberBoundsPtr = &Machine.GetPartMemberBounds(PartEnum);
		MemberConvexPtr = &Machine.GetPartMemberConvex(PartEnum);
	}
	TArray<FBox> FallbackBounds;
	if (MemberBoundsPtr->IsEmpty())
	{
		const FBox LocalBox = Primitive->CalcBounds(FTransform::Identity).GetBox();
		if (LocalBox.IsValid) FallbackBounds.Add(LocalBox);
		MemberBoundsPtr = &FallbackBounds;
		MemberConvexPtr = &EmptyConvex;
	}
	for (int32 MemberIndex = 0; MemberIndex < MemberBoundsPtr->Num(); ++MemberIndex)
	{
		const FBox& Member = (*MemberBoundsPtr)[MemberIndex];
		const FVector MemberStart = Primitive->GetComponentTransform().TransformPosition(Member.GetCenter());
		const FVector MemberEnd = Candidate.TransformPosition(Member.GetCenter());
		const FVector MemberMove = MemberEnd - MemberStart;
		TArray<FHitResult> Hits;
		World->SweepMultiByChannel(Hits, MemberStart, MemberEnd, Candidate.GetRotation(),
			ECC_Visibility, FCollisionShape::MakeBox(Member.GetExtent()), Query);
		for (const FHitResult& Hit : Hits)
		{
			if (!MovingIntoHit(Hit, MemberMove)) continue;
			// The swept shape is this member's axis-aligned box. On a shaped member
			// such as a mast rail its corners are empty space, so a corner can report
			// contact the actual metal never makes. Measure the member's real closed
			// solid against the reported contact plane before rejecting. This uses the
			// true geometry; it never shrinks a solid or ignores a real contact.
			// Evaluate at the interpolated contact position (not the end position) so
			// a blade that sweeps through a thin platform member in one tick is still
			// caught: the end-position vertices may have passed through the obstacle
			// and show zero penetration against the impact plane.
			const TArray<FVector>* Solid = MemberConvexPtr->IsValidIndex(MemberIndex)
				? &(*MemberConvexPtr)[MemberIndex] : nullptr;
			if (Solid && Solid->Num() >= 4)
			{
				const FVector ContactLocation = FMath::Lerp(
					Primitive->GetComponentLocation(), Candidate.GetLocation(), (double)Hit.Time);
				const FTransform ContactPrimitiveXf(Candidate.GetRotation(), ContactLocation);
				double DeepestReal = 0.0;
				for (const FVector& Local : *Solid)
				{
					DeepestReal = FMath::Min(DeepestReal, FVector::DotProduct(
						ContactPrimitiveXf.TransformPosition(Local) - Hit.ImpactPoint, Hit.ImpactNormal));
				}
				UE_LOG(LogTemp, Warning,
					TEXT("FREQ motion contact: part=%s member=%d/%d u=%.1f against=%s box_extent=(%.1f,%.1f,%.1f) verts=%d deepest_real=%.2f start_pen=%d depth=%.2f hit_time=%.3f normal=(%.2f,%.2f,%.2f)"),
					*Primitive->GetName(), MemberIndex, MemberBoundsPtr->Num(), RootUCm,
					Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"),
					Member.GetExtent().X, Member.GetExtent().Y, Member.GetExtent().Z,
					Solid->Num(), DeepestReal, Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth,
					Hit.Time,
					Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z);
				// No real vertex crosses the contact plane: the box corner reported it.
				if (DeepestReal > -0.25) continue;
			}
			else
			{
				const UStaticMeshComponent* Pallet = GetPalletBody();
				const FVector Normal = Hit.ImpactNormal;
				// A box that starts within contact tolerance of the obstacle (the blade resting under the
				// deck of the pallet it carries or has just set down) is judged by the geometry, not by
				// the sign of the engine's push-out normal: station 1's first release on 2026-09-30 read a
				// downward move away from the deck as moving into it (depth 0.000000, normal up) and
				// blocked the job for good.
				if (Hit.bStartPenetrating && Hit.PenetrationDepth <= ShallowStartOverlapCm
					&& !ShallowStartOverlapObstructs(Hit, Member.GetExtent(), Candidate.GetRotation(), MemberStart, MemberEnd))
				{
					UE_LOG(LogTemp, Display,
						TEXT("FREQ box start overlap clear: part=%s against=%s stage=%s depth_cm=%.6f normal=(%.6f,%.6f,%.6f) move=(%.6f,%.6f,%.6f) pallet_bottom=%.6f fork_top=%.6f: the move leaves or slides along the contact, not into it"),
						*Primitive->GetName(), Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"), GetStageName(),
						Hit.PenetrationDepth, Normal.X, Normal.Y, Normal.Z, MemberMove.X, MemberMove.Y, MemberMove.Z, PalletBottomZ(), ForkTopZ());
					continue;
				}
				// The same geometric verdict for a blade already touching the side of the pallet it is setting
				// down or leaving: lowering or withdrawing along its fork pocket slides, it does not obstruct.
				if (Pallet && Hit.GetComponent() == Pallet
					&& !TouchingContactObstructs(Hit, Member.GetExtent(), Candidate.GetRotation(), MemberStart, MemberEnd))
				{
					UE_LOG(LogTemp, Display,
						TEXT("FREQ box touching contact clear: part=%s against=%s stage=%s hit_time=%.6f normal=(%.6f,%.6f,%.6f) move=(%.6f,%.6f,%.6f) pallet_bottom=%.6f fork_top=%.6f: the move slides along the contact, not into it"),
						*Primitive->GetName(), *Pallet->GetName(), GetStageName(), Hit.Time,
						Normal.X, Normal.Y, Normal.Z, MemberMove.X, MemberMove.Y, MemberMove.Z, PalletBottomZ(), ForkTopZ());
					continue;
				}
				UE_LOG(LogTemp, Warning,
					TEXT("FREQ box motion contact: part=%s against=%s stage=%s start_pen=%d depth_cm=%.6f hit_time=%.6f normal=(%.6f,%.6f,%.6f) move=(%.6f,%.6f,%.6f) pallet_bottom=%.6f pallet_up=%.6f fork_top=%.6f"),
					*Primitive->GetName(), Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world"), GetStageName(),
					Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth, Hit.Time, Normal.X, Normal.Y, Normal.Z,
					MemberMove.X, MemberMove.Y, MemberMove.Z, PalletBottomZ(), Pallet ? Pallet->GetUpVector().Z : 0.0, ForkTopZ());
			}
			LastBlocker = Hit.GetComponent() ? Hit.GetComponent()->GetName() : FString(TEXT("world collision"));
			Reason = FString::Printf(TEXT("the machine is obstructed: %s against %s"), *Primitive->GetName(),
				Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world collision"));
			return false;
		}
	}
	}
	if (bCarry)
	{
		// Query the proposed load displacement; never apply it to the bodies.
		const FVector Move = NextFrame.GetLocation() - CurrentLift.GetLocation();
		TArray<UStaticMeshComponent*> Bodies{GetPalletBody()};
		for (const auto& Cargo : ActiveStock().GetCargoBodies()) Bodies.Add(Cargo.Get());
		for (UStaticMeshComponent* Body : Bodies)
		{
			if (!Body) { Reason = TEXT("a required load body is missing"); return false; }
			const FBoxSphereBounds BodyBounds = Body->CalcBounds(FTransform::Identity);
			const FVector BodyCenter = Body->GetComponentTransform().TransformPosition(BodyBounds.Origin);
			TArray<FHitResult> Hits;
			World->SweepMultiByChannel(Hits, BodyCenter, BodyCenter + Move,
				Body->GetComponentQuat(), ECC_Visibility, FCollisionShape::MakeBox(BodyBounds.BoxExtent), Query);
			for (const FHitResult& Hit : Hits)
			{
				// During controlled descent, the named receiving stand is the intended contact:
				// the descent is servoed and the set-down is judged afterwards by the pallet's
				// actual support on those rails (PalletOnSupports), never by this sweep. A pallet
				// carried a degree off level meets a rail's top edge with a slanted normal first
				// (September 22: S2's first pallet against its stand's centre rail at u 778), which
				// is the same intended contact, not an obstruction.
				const bool bReceivingRail = Hit.GetComponent() == ReceivingPort.Get() || Hit.GetComponent() == ReceivingStarboard.Get()
					|| Hit.GetComponent() == ReceivingCenter.Get();
				// Likewise the pallet's own source rails while the blades engage and lift it off them
				// (N2's third pallet against its port rail at the lift, September 22): the pallet is
				// leaving those rails, and HasSourceSeparation judges when the carry may begin.
				const bool bSourceRail = Hit.GetComponent() == SupportPort.Get() || Hit.GetComponent() == SupportStarboard.Get();
				const bool bReceivingContact = (Stage == EStage::Deposit && bReceivingRail)
					|| ((Stage == EStage::Engage || Stage == EStage::Lift) && bSourceRail);
				if (bReceivingContact && Hit.ImpactNormal.Z <= 0.9 && MovingIntoHit(Hit, Move))
					UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s %s meets %s with a slanted normal (%.2f, %.2f, %.2f) at u=%.1f; judged by support"),
						*Layout.NamePrefix, GetStageName(), *Hit.GetComponent()->GetName(), Hit.ImpactNormal.X, Hit.ImpactNormal.Y, Hit.ImpactNormal.Z, RootUCm);
				if (!bReceivingContact && MovingIntoHit(Hit, Move))
				{
					LastBlocker = Hit.GetComponent() ? Hit.GetComponent()->GetName() : FString(TEXT("world collision"));
					Reason = FString::Printf(TEXT("the load is obstructed: %s against %s"), *Body->GetName(),
						Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("world collision"));
					return false;
				}
			}
		}
	}
	return true;
}

bool FFreqForkliftHandoff::ServoForkTop(double TargetZ, double Dt)
{
	const double Error = TargetZ - ForkTopZ();
	// Deposit needs the contact plane itself: a travel-height dead band can hold the pallet
	// just above its rails and still pass their proximity probes. Other lift stages keep it.
	const double StopTolerance = Stage == EStage::Deposit ? UE_KINDA_SMALL_NUMBER : ForkTopToleranceCm;
	if (FMath::Abs(Error) <= StopTolerance) return true;
	const double Step = FMath::Clamp(Error, -LiftSpeedCmPerSec * Dt, LiftSpeedCmPerSec * Dt);
	const double CosPitch = FMath::Max(Machine.GetRoot()->GetUpVector().Z, 0.5);
	const double Lift = Machine.GetLiftHeightCm() + Step / CosPitch;
	if (Lift < 0 || Lift > FFreqForkliftMachine::MaxLiftHeightCm)
	{ Block(TEXT("the required fork height is outside the actual lift envelope")); return false; }
	const bool Carry = Stage == EStage::Engage || Stage == EStage::Lift || Stage == EStage::CarryUp || Stage == EStage::Deposit
		|| Stage == EStage::CarryBack || Stage == EStage::PivotToLane;
	FString Reason;
	if (!MotionClear(Machine.GetRoot()->GetComponentTransform(), Lift, Carry, Reason)) { Block(Reason); return false; }
	Machine.SetLiftHeightCm(Lift);
	return true;
}

bool FFreqForkliftHandoff::AdvanceRootToward(double TargetU, double Dt)
{
	const double Remaining = TargetU - RootUCm;
	const double Direction = FMath::Sign(Remaining);
	if (Direction == 0.0) { DriveSpeedNowCmPerSec = 0.0; return true; }
	if (Direction != DriveDirection) DriveSpeedNowCmPerSec = 0.0;
	DriveDirection = Direction;
	// Ease in and out along the travel axis. A step change in speed would shear
	// the free supplies off the pallet; limiting acceleration to well under the
	// grip friction keeps the whole load seated without any attachment.
	const double Accel = Layout.bYardShuttle ? Layout.AccelCmPerSec2 : DriveAccelCmPerSec2;
	const double StopSpeed = FMath::Sqrt(FMath::Max(0.0, 2.0 * Accel * FMath::Abs(Remaining)));
	// The load must coast only a short, predictable distance after the blades release; the old
	// 100 cm/s empty-blade speed sent the second pushed pallet beyond the trailer's rear limit.
	const double SpeedCap = (Stage == EStage::PushCargo && Direction > 0.0) ? PushTravelSpeedCapCmPerSec
		: (bCarryPushing && Direction > 0.0) ? CarryPushSpeedCapCmPerSec : DriveSpeedCmPerSec;
	const double DesiredSpeed = Direction * FMath::Min(SpeedCap, StopSpeed);
	DriveSpeedNowCmPerSec = FMath::FInterpConstantTo(DriveSpeedNowCmPerSec, DesiredSpeed, Dt, Accel);
	double Step = FMath::Clamp(Remaining, -FMath::Abs(DriveSpeedNowCmPerSec) * Dt, FMath::Abs(DriveSpeedNowCmPerSec) * Dt);
	// After the side-to-lane turn the root sits off the ramp line. Creep onto that line. A single
	// correction of the whole gap is the throw measured when this carry began.
	if (Stage == EStage::CarryUp && !bSideFrame && Machine.GetRoot())
	{
		const FTransform Analytic = RootPoseForU(RootUCm);
		const FVector Gap = Analytic.GetLocation() - Machine.GetRoot()->GetComponentLocation();
		if (Gap.Size() > 12.0)
		{
			// Drive toward the trailer and ease onto the ramp line in the same motion. The offset
			// left by the pivot puts a front wheel through the empty lane stand near u=-90.
			// Heading stays as the pivot left it; a yaw under the pallet walks the tines out.
			FTransform NextRoot = Machine.GetRoot()->GetComponentTransform();
			const double Along = FMath::Max(DriveSpeedNowCmPerSec, 12.0) * Dt;
			const FVector Lateral = Gap - Layout.Inward * FVector::DotProduct(Gap, Layout.Inward);
			NextRoot.AddToTranslation(Layout.Inward * Along + Lateral.GetClampedToMaxSize(12.0 * Dt));
			RootUCm += Along;
			const FQuat Level = Machine.GetLiftFrame()->GetComponentQuat();
			const double DesiredFrameZ = Machine.GetLiftFrame()->GetComponentLocation().Z;
			const double Lift = (DesiredFrameZ - NextRoot.GetLocation().Z) / FMath::Max(NextRoot.GetRotation().GetUpVector().Z, 0.5);
			if (Lift < 0.0 || Lift > FFreqForkliftMachine::MaxLiftHeightCm)
			{ Block(TEXT("the ramp pose exceeds the lift compensation envelope")); return false; }
			FString Reason;
			if (!MotionClear(NextRoot, Lift, true, Reason))
			{
				if (IsYieldableBlocker(LastBlocker))
				{
					YieldSeconds += Dt;
					StageYieldSeconds += Dt;
					DriveSpeedNowCmPerSec = 0.0;
					if (YieldSeconds > YieldLimitSeconds) { Block(FString::Printf(TEXT("held %.0f s for a shared lane: %s"), YieldSeconds, *Reason)); return false; }
					return true;
				}
				Block(Reason); return false;
			}
			if (!WheelsSupportedAt(NextRoot, Reason)) { Block(Reason); return false; }
			YieldSeconds = 0.0;
			Machine.SetRootWorldTransform(NextRoot);
			Machine.SetLiftFrameWorldRotation(Level);
			Machine.SetLiftHeightCm(Lift);
			return true;
		}
	}
	if (FMath::Abs(Step) < UE_SMALL_NUMBER) return true;
	FTransform NextRoot = RootPoseForU(RootUCm + Step);
	const FQuat Level = FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat();
	// Preserve the world fork plane during chassis pitch transitions. Lift servo
	// moves only the carriage; compensation cannot impart a rotation to the load.
	const double DesiredFrameZ = Machine.GetLiftFrame()->GetComponentLocation().Z;
	double Lift = (DesiredFrameZ - NextRoot.GetLocation().Z) / FMath::Max(NextRoot.GetRotation().GetUpVector().Z, 0.5);
	if (Lift < 0.0 || Lift > FFreqForkliftMachine::MaxLiftHeightCm)
	{ Block(TEXT("the ramp pose exceeds the lift compensation envelope")); return false; }
	FString Reason;
	// Swept obstacles first so a rejection names the solid the machine met; then the
	// proposed pose must still bear every wheel on an actual surface.
	// The loaded trip back from the side pallet is a carry: the tines are in that pallet.
	// Treating it as an empty move makes the fork sweep block on the load it is holding.
	const bool bCarry = Stage == EStage::CarryUp || Stage == EStage::CarryBack
		|| (Stage == EStage::SideReturn && bSideFrame);
	bool bRollingBearingContact = false;
	bool bMotionClear = MotionClear(NextRoot, Lift, bCarry, Reason, &bRollingBearingContact);
	// One physical motor move per world tick. At a real bearing contact, bound the
	// proposed travel distance until its straight sweep clears the curved wheel path.
	// Each proposal retains all obstacle, body and support checks; no elapsed-time
	// catch-up, altered collision tolerance or movement through a rejected contact.
	int32 RollingRefinements = 0;
	for (; !bMotionClear && bRollingBearingContact && RollingRefinements < 8; ++RollingRefinements)
	{
		Step *= 0.5;
		NextRoot = RootPoseForU(RootUCm + Step);
		Lift = (DesiredFrameZ - NextRoot.GetLocation().Z) / FMath::Max(NextRoot.GetRotation().GetUpVector().Z, 0.5);
		if (Lift < 0.0 || Lift > FFreqForkliftMachine::MaxLiftHeightCm)
		{ Block(TEXT("the rolling pose exceeds the lift compensation envelope")); return false; }
		Reason.Reset();
		bMotionClear = MotionClear(NextRoot, Lift, bCarry, Reason, &bRollingBearingContact);
	}
	if (!bMotionClear)
	{
		// Another machine, or a load another machine is handling, in the swept path is a shared-lane
		// yield: hold at rest and try again; only a sustained hold becomes a blocked job. A fixed
		// solid (fence, stand, building, stock) still rejects the motion at once.
		if (IsYieldableBlocker(LastBlocker))
		{
			if (YieldSeconds == 0.0)
				UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s yielding at u=%.1f: %s"), *Layout.NamePrefix, RootUCm, *Reason);
			YieldReason = Reason;
			YieldSeconds += Dt;
			StageYieldSeconds += Dt;
			DriveSpeedNowCmPerSec = 0.0;
			if (YieldSeconds > YieldLimitSeconds) { Block(FString::Printf(TEXT("held %.0f s for a shared lane: %s"), YieldSeconds, *Reason)); return false; }
			return true;
		}
		Block(Reason); return false;
	}
	if (!WheelsSupportedAt(NextRoot, Reason)) { Block(Reason); return false; }
	if (RollingRefinements > 0) DriveSpeedNowCmPerSec = Step / Dt;
	YieldSeconds = 0.0;
	YieldReason.Reset();
	Machine.SetRootWorldTransform(NextRoot);
	Machine.SetLiftFrameWorldRotation(Level);
	Machine.SetLiftHeightCm(Lift);
	Machine.AdvanceWheels(Step);
	RootUCm += Step;
	return true;
}

bool FFreqForkliftHandoff::HoldCondition(bool Condition, double Dt, double Required)
{
	SettleSeconds = Condition ? SettleSeconds + Dt : 0.0;
	return SettleSeconds >= Required;
}

void FFreqForkliftHandoff::EnterStage(EStage Next)
{
	Stage = Next;
	PivotRateNowDegPerSec = 0.0;
	SettleSeconds = StageSeconds = StageYieldSeconds = PushStallSeconds = 0.0;
	bPushReleased = false;
	CarryUnstableSeconds = CarryBearingLostSeconds = 0.0;
	bReleaseTransientLogged = false;
	YieldSeconds = 0.0;
	YieldReason.Reset();
	// Each stage begins from rest; the travel ramp then eases the new move in.
	DriveSpeedNowCmPerSec = 0.0;
	DriveDirection = 0.0;
	// The push is measured against the whole load's rearmost solid (pallet and supplies), so the
	// slide this stage owes is the clearance the next load's tines need, not a fixed pallet length.
	if (Next == EStage::PushCargo && GetPalletBody())
		PushStartU = StackRearmostU();
	// The yard turn records this pose when the carry-back ends. The trailer turn starts from a side
	// carry, so record the blade-frame pose here or the first tick reads an empty baseline as drift.
	if (Next == EStage::LanePivot && GetPalletBody() && Machine.GetLiftFrame())
		PivotLoadInBlades = GetPalletBody()->GetComponentTransform().GetRelativeTransform(Machine.GetLiftFrame()->GetComponentTransform());
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s stage=%s u=%.1f pallet_bottom=%.1f fork_top=%.1f"),
		*Layout.NamePrefix, GetStageName(), RootUCm, PalletBottomZ(), ForkTopZ());
}

void FFreqForkliftHandoff::Block(const FString& Reason)
{
	FailureReason = Reason;
	Stage = EStage::Blocked;
	UE_LOG(LogTemp, Error, TEXT("FREQ forklift handoff BLOCKED: %s: %s (u=%.1f pallet_bottom=%.1f fork_top=%.1f)"),
		*Layout.NamePrefix, *Reason, RootUCm, PalletBottomZ(), ForkTopZ());
}

void FFreqForkliftHandoff::Tick(double DeltaSeconds)
{
	MeasuredDriveSpeedCmPerSec = 0.0;
	const TWeakObjectPtr<USceneComponent> Root = Machine.GetRoot();
	if (!Root.IsValid() || !FMath::IsFinite(DeltaSeconds) || DeltaSeconds <= 0.0) return;
	const FVector Before = Root->GetComponentLocation();
	ON_SCOPE_EXIT
	{
		if (Root.IsValid())
			MeasuredDriveSpeedCmPerSec = FVector::Distance(Before, Root->GetComponentLocation()) / DeltaSeconds;
	};
	if (Stage == EStage::Create || Stage == EStage::Done || Stage == EStage::Blocked
		|| !FMath::IsFinite(DeltaSeconds) || DeltaSeconds <= 0.0) return;
	if (!IsComplete()) { Block(TEXT("a required pallet, supply, machine or support body is missing")); return; }
	const double Dt = FreqPhysicsStep::SynchronousSeconds(DeltaSeconds);
	if (Dt <= 0.0) return;
	bIgnoreLoadClearance = Stage == EStage::PushCargo;
	// From the carry-in through the withdrawal of a later trailer load the tines are at, or leave,
	// the face of the load delivered before it (lane frame only; the side-row pick never meets it).
	// Drive-in loading never meets a delivered load: every one stays a solid the machine must clear.
	bIgnoreDeliveredClearance = !Layout.bYardShuttle && !IsDriveInTrailer() && !bSideFrame && PalletIndex > 0
		&& (Stage == EStage::CarryUp || Stage == EStage::Deposit || Stage == EStage::Release || Stage == EStage::Withdraw);
	StageSeconds += Dt;
	// Time spent holding for another machine is a shared-lane fact, not this stage failing its
	// own prerequisites; a stage that cannot satisfy them on its own still ends at 90 s.
	// A service leg is up to 22.5 m at 30 cm/s and the pad hold lasts as long as the truck's
	// work (the site releases it), so those stages carry their own limits. The push owes a
	// measured slide of about 2 m of rail, which the machine can only make by driving in and
	// then letting the rails carry the rest, so it carries its own limit too.
	// A drive-in loader carries its load up to 28 m, from the apron to the trailer's far end, and backs the same way
	// out, at 30 cm/s with the carriage raised or lowered over the ramp on the way: those legs carry their own limit.
	const bool bDriveInLeg = IsDriveInTrailer() && (Stage == EStage::CarryUp || Stage == EStage::Reverse || Stage == EStage::Withdraw);
	const double StageLimitSeconds = Stage == EStage::ServiceDrive ? 240.0
		: Stage == EStage::ServicePad ? 900.0 : Stage == EStage::PushCargo ? 180.0 : bDriveInLeg ? 300.0 : 90.0;
	if (StageSeconds - StageYieldSeconds > StageLimitSeconds) { Block(TEXT("the current physical stage did not satisfy its prerequisites")); return; }
	const bool bYard = Layout.bYardShuttle;
	// Row frame (yard) or the trailer lane: where the blades meet the active pallet. The yard's return pass picks
	// from the hub stand (lane frame) and sets down in the row; source rails and hub stands both stand 3 cm high
	// (GradeZ + PalletRestCm == FloorZ + ReceivingRestCm), so the pick and set-down heights do not change.
	const double PickU = (bYard ? PickUFor(PalletIndex) : (bSideFrame ? SidePalletU : Layout.PalletU)) - ForkReach;
	// Lane frame (yard): the hub stand for this pallet; trailer: the receiving stand past the sill.
	const double DepositU = (bYard ? DropUFor(PalletIndex) : TrailerDepositCentreU()) - ForkReach;
	// Yard: root position at the corner in the current frame (row frame: -AxleAheadCm; lane frame:
	// the corner's distance before the gate less the axle offset).
	const double CornerU = bYard
		? (bInLaneFrame ? FVector::DotProduct(Layout.PivotWorld - LaneGateWorld, LaneInward) - AxleAheadCm : -AxleAheadCm)
		: Layout.ClearU;
	const double SourceTop = Layout.GradeZ + Layout.PalletRestCm;
	const double CarryTop = ReceivingTopCm + DeckUnderside + CarryClearance;
	// Supply support is judged as a sustained physical fact. A drum that has fallen, slid
	// off the deck or lifted away stays unsupported and stops the job; one tick in which
	// a resting body reports a solver transient (wake-up kick, a long frame) does not.
	if (Stage != EStage::SettleSource)
	{
		// The release settling window: as the blades let go the pallet takes its weight on the rails and
		// the supplies on its deck can bounce for a moment (N2's four cases at 91-190 cm/s, 2026-09-30,
		// settled and supported again within the hour). The Release stage already waits that transient out
		// for the pallet's own support; the supplies get the same window for as long as they are still over
		// the pallet. A drum that has left it, or a load still unsupported when the window ends, is a loss.
		const bool bReleaseSettling = Stage == EStage::Release && StageSeconds - StageYieldSeconds < ReleaseSettleSeconds
			&& ActiveStock().IsCargoOnPallet();
		if (ActiveStock().IsCargoSupported()) CargoUnsupportedSeconds = 0.0;
		else if (bReleaseSettling)
		{
			if (!bReleaseTransientLogged)
			{
				bReleaseTransientLogged = true;
				LogCargoSupport(TEXT("release transient; supplies still over the pallet"));
			}
		}
		else
		{
			if (CargoUnsupportedSeconds == 0.0) LogCargoSupport(TEXT("first unsupported tick"));
			CargoUnsupportedSeconds += Dt;
			if (CargoUnsupportedSeconds > CargoLossHoldSeconds)
			{
				LogCargoSupport(TEXT("sustained loss"));
				Block(TEXT("the supplies lost support on the pallet"));
				return;
			}
		}
	}
	const bool bCargoSupportHeld = CargoUnsupportedSeconds <= CargoLossHoldSeconds;

	// Loaded travel (trailer carry up the ramp, yard carry back to the corner and forward into the
	// hub): critical losses stop the carry; brief settling transients do not.
	auto CarryHealthy = [&](double MaxSpeed) -> bool
	{
		UStaticMeshComponent* Pallet = GetPalletBody();
		auto LogCarry = [&]()
		{
			double MaxCargoV = 0.0, MaxCargoW = 0.0;
			for (const auto& Cargo : ActiveStock().GetCargoBodies())
			{
				if (!Cargo.IsValid()) continue;
				MaxCargoV = FMath::Max(MaxCargoV, Cargo->GetPhysicsLinearVelocity().Size());
				MaxCargoW = FMath::Max(MaxCargoW, Cargo->GetPhysicsAngularVelocityInDegrees().Size());
			}
			UE_LOG(LogTemp, Warning, TEXT("FREQ %s reject: separation=%d usable=%d bearing=%d cargo=%d up_z=%.3f v=%.1f w=%.1f cargo_v=%.1f cargo_w=%.1f unstable_s=%.2f drive=%.1f"),
				GetStageName(), HasSourceSeparation() ? 1 : 0, HasUsableForkEngagement() ? 1 : 0, HasForkBearing() ? 1 : 0,
				ActiveStock().IsCargoSupported() ? 1 : 0,
				Pallet ? Pallet->GetUpVector().Z : -1.0,
				Pallet ? Pallet->GetPhysicsLinearVelocity().Size() : -1.0,
				Pallet ? Pallet->GetPhysicsAngularVelocityInDegrees().Size() : -1.0,
				MaxCargoV, MaxCargoW, CarryUnstableSeconds, DriveSpeedNowCmPerSec);
		};
		// Bearing is judged as a sustained fact: the blades are rigid and a wheel bumping over a
		// plate edge unloads a free pallet for a tick, which is not a dropped load.
		const bool bBearingNow = Pallet && PalletBottomZ() >= Layout.GradeZ + 8.0
			&& !PalletOnSupports(false) && HasForkBearing() && bCargoSupportHeld;
		if (bBearingNow) CarryBearingLostSeconds = 0.0;
		else
		{
			if (CarryBearingLostSeconds == 0.0) LogCarry();
			CarryBearingLostSeconds += Dt;
		}
		if (CarryBearingLostSeconds > CargoLossHoldSeconds || !Pallet || Pallet->GetUpVector().Z < 0.985)
		{ LogCarry(); Block(TEXT("the loaded pallet lost stable fork bearing or source clearance")); return false; }
		// A free supply settles slightly as the loaded machine eases up to drive speed;
		// that transient is not instability. Require the kinematic disturbance to persist
		// before failing, so a settling wobble does not abort a physically stable carry.
		if (IsLoadStable(MaxSpeed)) CarryUnstableSeconds = 0.0;
		else CarryUnstableSeconds += Dt;
		if (CarryUnstableSeconds > 0.6)
		{ LogCarry(); Block(TEXT("the loaded supplies did not settle to a stable carry")); return false; }
		return true;
	};
	// Empty blades ride 32 cm above the highest of: the apron, the analytic ramp/floor under the
	// tips and the actual measured surface under the tips, never below the compensable rest height.
	auto EmptyTravelTop = [&]() -> double
	{
		const double TipU = FVector::DotProduct(Machine.GetForkTipWorld() - Layout.TipWorld, Layout.Inward);
		const double ActualUnderTips = GroundZUnder(Machine.GetForkTipWorld(), 60.0, 400.0);
		return TravelForkTopZ(FMath::Max(FMath::Max(Layout.GradeZ + 32.0, SurfaceZAtU(TipU) + 32.0),
			ActualUnderTips > -DBL_MAX ? ActualUnderTips + 32.0 : -DBL_MAX));
	};
	// Drive-in carry: the load rides the yard's carry height over the ground actually beneath it (both pallet ends, its
	// centre and the blade tips; stands, the machine and the load ignored), so the carriage rises with the ramp ahead of
	// the machine and settles back on the level deck and trailer floor, instead of being held at the floor's height
	// across the whole apron. On the trailer floor the height equals the deposit's carry height above the stands.
	auto LoadedTravelTop = [&]() -> double
	{
		double Highest = GroundZUnder(Machine.GetForkTipWorld(), 60.0, 400.0);
		if (const UStaticMeshComponent* Pallet = GetPalletBody())
			for (const double Along : { -PalletLength * 0.5, 0.0, PalletLength * 0.5 })
				Highest = FMath::Max(Highest, GroundZUnder(Pallet->GetComponentLocation() + Layout.Inward * Along, 60.0, 400.0));
		const double Ground = FMath::Max(Highest > -DBL_MAX ? Highest : Layout.GradeZ, Layout.GradeZ);
		return TravelForkTopZ(Ground + Layout.PalletRestCm + DeckUnderside + CarryClearance);
	};
	// A turn carries the pallet on kinematic blades: the load is judged in the blade frame (bearing,
	// engagement, supplies on the deck, no drift), not by its world speed, which the turn sets.
	auto TurnLoadHealthy = [&]() -> bool
	{
		UStaticMeshComponent* Pallet = GetPalletBody();
		if (!Pallet || !HasForkBearing() || !HasUsableForkEngagement() || !bCargoSupportHeld
			|| Pallet->GetUpVector().Z < 0.985) return false;
		const FTransform InBlades = Pallet->GetComponentTransform().GetRelativeTransform(Machine.GetLiftFrame()->GetComponentTransform());
		const double Drift = (InBlades.GetLocation() - PivotLoadInBlades.GetLocation()).Size();
		const double Twist = FMath::RadiansToDegrees(InBlades.GetRotation().AngularDistance(PivotLoadInBlades.GetRotation()));
		return Drift <= 4.0 && Twist <= 2.0;
	};

	switch (Stage)
	{
	case EStage::SettleSource:
	{
		// A mid-work start's active load rests on the trailer rails, with the loads before it deeper in.
		const bool bHeadStart = Layout.HeadStartLoads > 0;
		bool bAllSettled = PalletOnSupports(bHeadStart) && IsLoadStable(3.0) && (!bHeadStart || DeliveredLoadsSettled());
		if (bYard)
		{
			// Every queued pallet must rest on its own rails before the first trip.
			const int32 Active = PalletIndex;
			for (int32 Index = 0; Index < YardStock.Num() && bAllSettled; ++Index)
			{
				SelectPallet(Index);
				bAllSettled = PalletOnSupports(false) && IsLoadStable(3.0) && ActiveStock().IsCargoSupported();
			}
			SelectPallet(Active);
		}
		if (bStartHeld)
		{
			// Held at the parked start pose for the site (pre-shift service): the settle hold keeps
			// running and the stage clock does not count the held time as a failed settle.
			HoldCondition(bAllSettled, Dt, SettleHoldSeconds);
			StageSeconds = FMath::Min(StageSeconds, 1.0);
			break;
		}
		if (HoldCondition(bAllSettled, Dt, SettleHoldSeconds))
		{
			const bool bBackingOut = Layout.HeadStartLoads >= Layout.TrailerLoadCount;
			if (bHeadStart)
			{
				// The start pose is checked like every later pose, against the surfaces as they stand now: seated again on
				// the actual ramp, every wheel bearing and nothing started inside a solid, or the job does not move.
				Machine.SetRootWorldTransform(RootPoseForU(RootUCm));
				if (bBackingOut) Machine.SetLiftHeightCm(FMath::Clamp(ReceivingTopCm + InsertionTop - RestForkTopZ(), 0.0, FFreqForkliftMachine::MaxLiftHeightCm));
				FString Reason;
				const FTransform Park = Machine.GetRoot()->GetComponentTransform();
				FTransform Nudged = Park;
				Nudged.SetLocation(Park.GetLocation() + Layout.Inward * (bBackingOut ? -0.01 : 0.01));
				if (!WheelsSupportedAt(Park, Reason) || !MotionClear(Nudged, Machine.GetLiftHeightCm(), false, Reason))
				{
					Block(FString::Printf(TEXT("the mid-work start pose is not physically valid: %s"), *Reason));
					return;
				}
				UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s mid-work start: %d of %d loads already aboard and settled, none counted; %s at u=%.1f fork_top=%.1f"),
					*Layout.NamePrefix, Layout.HeadStartLoads, Layout.TrailerLoadCount,
					bBackingOut ? TEXT("backing out") : TEXT("turning to the next staged pallet"), RootUCm, ForkTopZ());
			}
			// A yard machine asked to wait before its first trip (a mid-work start's first refuel) parks here; every other job goes straight on.
			EnterYardTrip(!bHeadStart ? EStage::Approach : bBackingOut ? EStage::Reverse : EStage::SidePivot);
		}
		else if (StageSeconds > 6.0) Block(TEXT("the loaded pallet did not settle on its source stand"));
		break;
	}
	case EStage::Approach:
	{
		// The blades cannot reach below their own rest height on the apron; a
		// ground pallet's channel is entered at that rest height. Over the raised
		// warehouse platform the rest height rises with the machine, so the blades
		// track it (plus the lift reserve) and settle back to the insertion height
		// once the route descends again.
		const double ApproachTop = TravelForkTopZ(SourceTop + InsertionTop);
		if (!ServoForkTop(ApproachTop, Dt)) return;
		// A driver raises the blades while rolling: the machine advances while the blades
		// follow the surface-clearance target within a small band, and holds for the exact
		// insertion height only over the final approach to the pallet.
		const double ForkError = FMath::Abs(ForkTopZ() - ApproachTop);
		const bool bFinalApproach = FMath::Abs(PickU - RootUCm) <= FinalApproachCm;
		if (!bYard)
		{
			// Measurement: the blade servo and travel state, throttled to about once a second.
			static int32 ApproachTicks = 0;
			if ((ApproachTicks++ % 30) == 0)
				UE_LOG(LogTemp, Display, TEXT("FREQ approach: u=%.1f target=%.2f fork_top=%.2f rest=%.2f blade_clear=%.2f lift=%.2f drive=%.1f final=%d"),
					RootUCm, ApproachTop, ForkTopZ(), RestForkTopZ(), BladeClearTopZ(), Machine.GetLiftHeightCm(), DriveSpeedNowCmPerSec, bFinalApproach ? 1 : 0);
		}
		if (ForkError > (bFinalApproach ? ForkTopToleranceCm : TravelForkBandCm)) break;
		if (!AdvanceRootToward(PickU, Dt)) return;
		if (FMath::Abs(RootUCm - PickU) <= UAtTargetCm)
		{
			if (!HasUsableForkEngagement())
			{
				UStaticMeshComponent* Pallet = GetPalletBody();
				for (UBoxComponent* Fork : Machine.GetForkContactComponents())
				{
					const FBox B = BoxInFrame(Fork, Pallet->GetComponentTransform());
					UE_LOG(LogTemp, Warning, TEXT("FREQ engagement reject: fork=%s min=(%.1f,%.1f,%.1f) max=(%.1f,%.1f,%.1f) pallet_bottom=%.1f"),
						*Fork->GetName(), B.Min.X, B.Min.Y, B.Min.Z, B.Max.X, B.Max.Y, B.Max.Z, PalletBottomZ());
				}
				for (double Y = -85.0; Y <= 85.0; Y += 5.0)
				{
					FHitResult H;
					const FVector P = Pallet->GetComponentTransform().TransformPosition(FVector(0, Y, 20));
					const bool bHit = Pallet->LineTraceComponent(H, P, P - FVector(0, 0, 30), FCollisionQueryParams());
					UE_LOG(LogTemp, Warning, TEXT("FREQ pallet bottom: Y=%.0f hit=%d localZ=%.1f"),
						Y, bHit ? 1 : 0, bHit ? Pallet->GetComponentTransform().InverseTransformPosition(H.ImpactPoint).Z : -999.0);
				}
				Block(TEXT("both forks must enter the actual pallet pockets without piercing members")); return;
			}
			EnterStage(EStage::Engage);
		}
		break;
	}
	case EStage::Engage:
		if (!HasUsableForkEngagement()) { Block(TEXT("usable fork-pocket engagement was lost before lifting")); return; }
		if (!ServoForkTop(SourceTop + DeckUnderside + 0.5, Dt)) return;
		if (HoldCondition(HasForkBearing(), Dt, SettleHoldSeconds)) EnterStage(EStage::Lift);
		break;
	case EStage::Lift:
	{
		if (!HasForkBearing()) { Block(TEXT("both blades must bear under the pallet deck before lift")); return; }
		// A drive-in loader lifts to the carry height over the ground it stands on, as a yard shuttle does.
		const double LiftTop = IsDriveInTrailer() ? LoadedTravelTop() : CarryTop;
		if (!ServoForkTop(LiftTop, Dt)) return;
		if (HoldCondition(FMath::Abs(ForkTopZ() - LiftTop) <= ForkTopToleranceCm
			&& HasSourceSeparation() && IsLoadStable(3.0), Dt, SettleHoldSeconds))
			EnterStage(bYard ? EStage::CarryBack : (bSideFrame ? EStage::SideReturn : EStage::CarryUp));
		break;
	}
	case EStage::CarryBack:
		// Yard: reverse the lifted pallet from the row to the corner.
		if (!CarryHealthy(DriveSpeedCmPerSec + 12.0)) return;
		if (!AdvanceRootToward(CornerU, Dt)) return;
		if (FMath::Abs(RootUCm - CornerU) <= UAtTargetCm && HoldCondition(IsLoadStable(3.0), Dt, SettleHoldSeconds))
		{
			PivotLoadInBlades = GetPalletBody()->GetComponentTransform().GetRelativeTransform(Machine.GetLiftFrame()->GetComponentTransform());
			EnterStage(EStage::PivotToLane);
		}
		break;
	case EStage::PivotToLane:
	{
		if (!TurnLoadHealthy()) { Block(TEXT("the carried pallet shifted on the blades during the turn")); return; }
		bool bFinished = false;
		// The carried turn faces the set-down: the hub lane inbound, the row on the return pass.
		if (!TickPivot(Dt, bOutbound ? Layout.RowDirection : LaneInward, true, bFinished)) return;
		if (bFinished && HoldCondition(IsLoadStable(3.0), Dt, SettleHoldSeconds))
		{
			SwitchToFrame(!bOutbound);
			EnterStage(EStage::CarryUp);
		}
		break;
	}
	case EStage::CarryUp:
	{
		if (!CarryHealthy(DriveSpeedCmPerSec + 12.0)) return;
		// A later trailer load clears its own way: the load delivered before it stands at the same
		// deposit depth, so as this one goes in its tine tips meet that pallet's deck face and slide
		// it deeper along the 0.06-friction rails. No separate empty trip back up the ramp (the old
		// PushCargo stage), and the machine never goes past the deposit pose that cycle 1 reached
		// (the push past it met the trailer's starboard door leaf live, 2026-09-29T01:52Z).
		bCarryPushing = false;
		// Drive-in loading: the load goes onto its own stand nearer the doors than every load already inside; nothing is pushed.
		if (!Layout.bYardShuttle && !IsDriveInTrailer() && !bSideFrame && PalletIndex > 0)
		{
			const FFreqPalletStock* Previous = DeliveredStock(PalletIndex - 1);
			const UStaticMeshComponent* PreviousPallet = Previous ? Previous->GetPalletBody() : nullptr;
			const double PreviousRearU = DeliveredRearmostU();
			if (PreviousPallet && PreviousRearU < TNumericLimits<double>::Max() * 0.5)
			{
				const double TineTipU = RootUCm + ForkReach + TineBeyondCentreCm;
				// Lower from carry height to the deck face before the tips arrive (the carried pallet
				// then rides 2 cm above the rails); the advance waits while the carriage settles.
				if (TineTipU >= PreviousRearU - 60.0
					&& !ServoForkTop(PreviousPallet->Bounds.GetBox().Min.Z + DeckFaceBiteCm, Dt)) return;
				bCarryPushing = TineTipU >= PreviousRearU - 40.0;
			}
		}
		if (IsDriveInTrailer() && !bSideFrame)
		{
			// The carriage follows the ground under the load; the machine holds while the load is still below its
			// height (the ground ahead rises before the machine does), so the lift never falls behind the ramp.
			const double Target = LoadedTravelTop();
			if (!ServoForkTop(Target, Dt)) return;
			if (ForkTopZ() < Target - TravelForkBandCm) break;
		}
		if (!AdvanceRootToward(DepositU, Dt)) return;
		if (bCarryPushing)
		{
			// The kinematic tines meet the delivered pallet with the machine's own velocity, and the
			// delivered loads are woken so the contact moves them (the method the push stage used).
			const FVector PushVelocity = Layout.Inward * FMath::Max(DriveSpeedNowCmPerSec, 0.0);
			for (UBoxComponent* Fork : Machine.GetForkContactComponents())
			{
				if (FBodyInstance* Body = Fork ? Fork->GetBodyInstance() : nullptr)
					Body->SetLinearVelocity(PushVelocity, false, true);
			}
			for (int32 Index = 0; Index < PalletIndex; ++Index)
			{
				const FFreqPalletStock* Item = DeliveredStock(Index);
				UStaticMeshComponent* Pallet = Item ? Item->GetPalletBody() : nullptr;
				if (Pallet && Pallet->IsSimulatingPhysics()) Pallet->WakeRigidBody();
			}
		}
		if (FMath::Abs(RootUCm - DepositU) <= UAtTargetCm && HoldCondition(IsLoadStable(3.0), Dt, SettleHoldSeconds))
		{
			bCarryPushing = false;
			if (IsDriveInTrailer())
				UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s at stand %d, %.0f cm past the sill: %s; floor z=%.1f, mast top z=%.1f"),
					*Layout.NamePrefix, PalletIndex + 1, TrailerDepositCentreU() - Layout.SillU, *GetHandledPalletId(),
					Layout.FloorZ, Machine.GetRoot()->GetComponentLocation().Z + Machine.GetMastTopCm());
			EnterStage(EStage::Deposit);
		}
		break;
	}
	case EStage::Deposit:
		// Stop at the rail contact plane before transferring the load. The old half-centimetre
		// under-travel left N1's pallet below its rails at release in SIE (September 30).
		// Release still lowers the blades and requires stable receiving support with no fork bearing.
		if (!ServoForkTop(ReceivingTopCm + DeckUnderside, Dt)) return;
		if (HoldCondition(FMath::Abs(ForkTopZ() - ReceivingTopCm - DeckUnderside) <= UE_KINDA_SMALL_NUMBER
			&& HasReceivingSupport() && IsLoadStable(3.0), Dt, SettleHoldSeconds)) EnterStage(EStage::Release);
		else if (StageSeconds > 6.0 && FMath::Fmod(StageSeconds, 5.0) < Dt)
		{
			// Measurement while the set-down is not accepted: where the pallet and the stand really are.
			const UStaticMeshComponent* Pallet = GetPalletBody();
			const FVector P = Pallet ? Pallet->GetComponentLocation() : FVector::ZeroVector;
			const FVector RP = ReceivingPort.IsValid() ? ReceivingPort->GetComponentLocation() : FVector::ZeroVector;
			const FVector RS = ReceivingStarboard.IsValid() ? ReceivingStarboard->GetComponentLocation() : FVector::ZeroVector;
			UE_LOG(LogTemp, Warning, TEXT("FREQ deposit hold: %s u=%.1f pallet=(%.1f,%.1f,%.1f) bottom=%.2f up_z=%.3f v=%.1f fork_top=%.2f target=%.2f rails=(%.1f,%.1f,%.1f)/(%.1f,%.1f,%.1f) on_supports=%d cargo=%d stable=%d"),
				*Layout.NamePrefix, RootUCm, P.X, P.Y, P.Z, PalletBottomZ(), Pallet ? Pallet->GetUpVector().Z : 0.0,
				Pallet ? Pallet->GetPhysicsLinearVelocity().Size() : 0.0, ForkTopZ(), ReceivingTopCm + DeckUnderside,
				RP.X, RP.Y, RP.Z, RS.X, RS.Y, RS.Z, PalletOnSupports(true) ? 1 : 0, ActiveStock().IsCargoSupported() ? 1 : 0, IsLoadStable(3.0) ? 1 : 0);
		}
		break;
	case EStage::Release:
		if (StageSeconds < 1.5) LogReleaseTrace();
		if (!HasReceivingSupport())
		{
			// The pallet drops its last millimetres onto the rails as the blades let go and Chaos
			// resolves that contact over a few frames (measured 2026-09-17: a 45 kg drum pallet at
			// 14 cm/s sat 1.8 cm into 3 cm rails for one frame). A loss of support is real only once
			// the load has stopped moving, or if it persists beyond the settle window. The load is the
			// pallet and every body on it (measured 2026-09-22: S2's pallet already at rest at 123.0 cm
			// while its four drums were still moving at 116-174 cm/s one tick after the blades let go;
			// judging the pallet alone blocked the shuttle on that transient).
			bool bLoadMoving = false;
			if (const UStaticMeshComponent* Settling = GetPalletBody()) bLoadMoving = Settling->GetPhysicsLinearVelocity().Size() > 3.0;
			for (const auto& Cargo : ActiveStock().GetCargoBodies())
				if (Cargo.IsValid() && Cargo->GetPhysicsLinearVelocity().Size() > 3.0) bLoadMoving = true;
			if (StageSeconds < ReleaseSettleSeconds && bLoadMoving) break;
			LogCargoSupport(TEXT("release"));
			Block(TEXT("receiving support was lost before unloading the blades")); return;
		}
		if (!ServoForkTop(ReceivingTopCm + InsertionTop, Dt)) return;
		if (HoldCondition(FMath::Abs(ForkTopZ() - ReceivingTopCm - InsertionTop) <= ForkTopToleranceCm
			&& !HasForkBearing() && IsLoadStable(3.0), Dt, SettleHoldSeconds)) EnterStage(EStage::Withdraw);
		break;
	case EStage::Withdraw:
		if (!HasReceivingSupport() || !IsLoadStable(3.0)) { Block(TEXT("the deposited supplies moved during fork withdrawal")); return; }
		if (AreForksClear())
		{
			if (bYard)
			{
				++DeliveredCount;
				// The run's own totals: set-downs on hub stands (every inbound pass) and returns to the row.
				++(bOutbound ? RowReturns : HubDeliveries);
			}
			// Trailer: the load's weight goes on the ledger here, once, in the tick both blades come clear of it. The
			// loader is still inside the trailer; the handoff itself is counted later, at the apron park (Reverse).
			else RecordActiveLoadWeight();
			EnterStage(bYard ? EStage::ReturnToPivot : EStage::Reverse);
			break;
		}
		// Trailer: back toward the apron; yard: back along the lane past the stand.
		if (!AdvanceRootToward(bYard ? DepositU - (PalletLength + 120.0) : Layout.ClearU, Dt)) return;
		break;
	case EStage::ReturnToPivot:
	{
		// Yard: empty blades up, reverse out of the hub to the corner.
		if (!AreForksClear() || !HasReceivingSupport()) { Block(TEXT("fork separation or stable deposit was lost during return")); return; }
		if (!ServoForkTop(EmptyTravelTop(), Dt) || !AdvanceRootToward(CornerU, Dt)) return;
		if (FMath::Abs(RootUCm - CornerU) <= UAtTargetCm && HoldCondition(IsPalletInsideTrailer(), Dt, 0.5))
		{
			if (bOutbound)
			{
				// Return pass, back at the corner facing the row with the pallet set down in it.
				if (PalletIndex > 0) { EnterStage(EStage::PivotToRow); break; }
				// Every pallet is back in its row: the cycle is complete and the next inbound pass starts here.
				++CompletedCycles;
				bOutbound = false;
				DeliveredCount = 0;
				SelectPallet(0);
				UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s storage cycle %d complete; %d pallets back in the row, carrying them in again"),
					*Layout.NamePrefix, CompletedCycles, YardStock.Num());
				EnterStage(EStage::Approach);
				break;
			}
			const bool bMore = PalletIndex + 1 < YardStock.Num();
			if (bMore) { EnterYardTrip(EStage::PivotToRow); break; }
			if (!bContinuous) { EnterStage(EStage::Done); break; }
			// Every pallet is on its hub stand: return them to the row, shallowest stand first.
			++StoredPasses;
			bOutbound = true;
			DeliveredCount = 0;
			SelectPallet(YardStock.Num() - 1);
			UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s %d pallets stored in the hub; returning them to the row (cycle %d)"),
				*Layout.NamePrefix, YardStock.Num(), CompletedCycles + 1);
			EnterYardTrip(EStage::Approach);
		}
		break;
	}
	case EStage::PivotToRow:
	{
		// The empty turn faces the next pick: the row inbound, the hub lane on the return pass.
		bool bFinished = false;
		if (!TickPivot(Dt, bOutbound ? LaneInward : Layout.RowDirection, false, bFinished)) return;
		if (bFinished)
		{
			SwitchToFrame(bOutbound);
			if (!bOutbound)
			{
				SelectPallet(PalletIndex + 1);
				EnterStage(EStage::Approach);
				break;
			}
			SelectPallet(PalletIndex - 1);
			EnterYardTrip(EStage::Approach);
		}
		break;
	}
	case EStage::ServiceTurn:
	{
		// Face the heading the next leg needs (outbound: the leg's own heading; return: the same
		// heading, driven backwards), turning about the front axle with empty blades.
		if (!ServiceLegs.IsValidIndex(ServiceLegIndex)) { Block(TEXT("the service trip has no leg to drive")); return; }
		if (bTripHeld) { HoldCondition(true, Dt, 1.0); StageSeconds = FMath::Min(StageSeconds, 1.0); break; }
		bool bFinished = false;
		if (!ServoForkTop(EmptyTravelTop(), Dt)) return;
		if (!TickPivot(Dt, ServiceLegHeading(ServiceLegIndex), false, bFinished)) return;
		if (bFinished && HoldCondition(true, Dt, 0.25))
		{
			const FServiceLeg& Leg = ServiceLegs[ServiceLegIndex];
			SetServiceFrame(ServiceLegHeading(ServiceLegIndex));
			// Outbound: forward legs increase u, reverse legs decrease it; the return drives every
			// leg the opposite way, so the machine ends on the exact stand it left.
			const double Sense = (Leg.bReverse ? -1.0 : 1.0) * (bServiceReturning ? -1.0 : 1.0);
			ServiceLegTargetU = Sense * Leg.LengthCm;
			EnterStage(EStage::ServiceDrive);
		}
		break;
	}
	case EStage::ServiceDrive:
		if (!ServoForkTop(EmptyTravelTop(), Dt) || !AdvanceRootToward(ServiceLegTargetU, Dt)) return;
		if (FMath::Abs(RootUCm - ServiceLegTargetU) <= UAtTargetCm && HoldCondition(true, Dt, 0.25))
		{
			if (!bServiceReturning)
			{
				if (ServiceLegIndex + 1 < ServiceLegs.Num()) { ++ServiceLegIndex; EnterStage(EStage::ServiceTurn); }
				else { bPadReleased = false; EnterStage(EStage::ServicePad); }
			}
			else
			{
				if (ServiceLegIndex > 0) { --ServiceLegIndex; EnterStage(EStage::ServiceTurn); }
				else
				{
					// Back on the stand: restore the lane frame and the exact parked pose.
					Layout.TipWorld = LaneGateWorld;
					Layout.Inward = LaneInward;
					bInLaneFrame = true;
					RootUCm = ServiceHomeU;
					Machine.SetRootWorldTransform(ServiceHomePose);
					Machine.SetLiftFrameWorldRotation(FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat());
					DriveSpeedNowCmPerSec = 0.0;
					DriveDirection = 0.0;
					bServiceTripDone = true;
					UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s service trip complete; parked on its stand again (u=%.1f)"), *Layout.NamePrefix, RootUCm);
					EnterStage(EStage::Done);
				}
			}
		}
		break;
	case EStage::ServicePad:
		// Held on the pad, blades lowered, until the site's maintenance truck has finished its work.
		if (!ServoForkTop(RestForkTopZ() + LiftReserveCm, Dt)) return;
		if (bPadReleased && HoldCondition(true, Dt, 0.5))
		{
			bServiceReturning = true;
			ServiceLegIndex = ServiceLegs.Num() - 1;
			EnterStage(EStage::ServiceTurn);
		}
		break;
	case EStage::Reverse:
		if (!AreForksClear() || !HasReceivingSupport()) { Block(TEXT("fork separation or stable deposit was lost during return")); return; }
		{
			// The delivered result is the loader clear on the apron with the pallet inside;
			// the return does not re-enter the warehouse.
			if (!ServoForkTop(EmptyTravelTop(), Dt) || !AdvanceRootToward(Layout.ClearU, Dt)) return;
			// Retract and park: clear on the apron with this load inside and every earlier load resting
			// settled on the rails. With loads still queued the loader then turns to the next staged
			// pallet; it never drives back up the ramp empty (the project owner's cycle-2 bar, 2026-09-27).
			const bool bMoreLoads = Layout.TrailerLoadCount > 1 && DeliveredCount + 1 < Layout.TrailerLoadCount;
			if (HoldCondition(IsForkliftClearOnApron() && IsPalletInsideTrailer() && DeliveredLoadsSettled(), Dt,
				bMoreLoads ? ParkHoldSeconds : 1.0))
			{
				++DeliveredCount;
				const UStaticMeshComponent* Placed = GetPalletBody();
				if (Placed)
				{
					RestingLocations.SetNum(FMath::Max(RestingLocations.Num(), PalletIndex + 1));
					RestingLocations[PalletIndex] = Placed->GetComponentLocation();
				}
				UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s parked after load %d of %d at u=%.1f%s; counted %s at %.1f cm past the sill"),
					*Layout.NamePrefix, DeliveredCount, FMath::Max(Layout.TrailerLoadCount, 1), RootUCm,
					bMoreLoads ? TEXT("; next staged pallet") : TEXT("; trailer loaded"), Placed ? *Placed->GetName() : TEXT("none"),
					Placed ? FVector::DotProduct(Placed->GetComponentLocation() - Layout.TipWorld, Layout.Inward) - Layout.SillU : -1.0);
				EnterStage(bMoreLoads ? EStage::SidePivot : EStage::Done);
			}
		}
		break;
	case EStage::PushCargo:
	{
		bIgnoreLoadClearance = true;
		UStaticMeshComponent* Pallet = GetPalletBody();
		if (!Pallet) { Block(TEXT("the pallet to push deeper is missing")); return; }
		// Judge the push on the whole load, not the pallet alone: a pallet that slides out from
		// under its supplies leaves the doorway exactly as occupied as before, and the next load
		// then jams on them. StackRearmostU follows the rearmost supply body as well.
		const double RearU = StackRearmostU();
		const double Required = RequiredPushCm();
		const double SlideCm = RearU - PushStartU;
		// Pocket height (bottom + 18) passes through the fork opening and never meets wood.
		// The tine top has to bite the deck's near face. The mast cannot follow a full pallet
		// length past the header, so the rails carry the rest of the slide after the blades lift off.
		const double DeckFaceZ = PalletBottomZ() + DeckUnderside + 2.0;
		if (!ServoForkTop(bPushReleased ? EmptyTravelTop() : DeckFaceZ, Dt)) return;
		// The supplies must still be seated on the pallet and travelling with it before the
		// doorway is called clear; a stack left behind is a failed push, not a delivered one.
		if (SlideCm >= Required
			&& HoldCondition(IsLoadStable(8.0) && HasReceivingSupport() && HasCargoSupport(), Dt, 0.4))
		{
			bIgnoreLoadClearance = false;
			UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s push complete: stack slid %.1f cm (required %.1f) rearmost u=%.1f"),
				*Layout.NamePrefix, SlideCm, Required, RearU);
			EnterStage(EStage::SideReturn);
			break;
		}
		const double DoorU = Layout.SillU + Layout.DepositInsideCm - ForkReach;
		// The automation reproduction measured 196.0 cm at DoorU, 1.5 cm short of the 197.5 cm
		// clearance owed. The stage releases three centimetres before this limit, so four extra
		// centimetres place the release about one centimetre past the already-used deposit root.
		// The pusher speed cap bounds the following rail coast; MotionClear still sweeps every step
		// against the real header and trailer structure.
		const double PushLimitU = DoorU + 4.0;
		if (!bPushReleased && RootUCm >= PushLimitU - 3.0)
		{
			bPushReleased = true;
			UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s push released at the header u=%.1f slide=%.1f"),
				*Layout.NamePrefix, RootUCm, SlideCm);
		}
		if (bPushReleased)
		{
			if (!AdvanceRootToward(PushLimitU - 25.0, Dt)) return;
			const double SlideSpeed = FVector::DotProduct(Pallet->GetPhysicsLinearVelocity(), Layout.Inward);
			const bool bNeverMet = SlideCm < 15.0;
			const bool bStoppedShort = SlideSpeed < 3.0 && SlideCm < Required;
			if (bNeverMet || bStoppedShort)
			{
				PushStallSeconds += Dt;
				if (PushStallSeconds > (bNeverMet ? 2.0 : 1.5))
				{
					Block(bNeverMet
						? TEXT("the deposited load did not slide deeper along the trailer rails")
						: FString::Printf(TEXT("the deposited load stopped short of a clear doorway: slid %.1f cm of the %.1f cm owed"),
							SlideCm, Required));
					return;
				}
			}
			else PushStallSeconds = 0.0;
		}
		else
		{
			PushStallSeconds = 0.0;
			if (!AdvanceRootToward(PushLimitU, Dt)) return;
			const FVector PushVelocity = Layout.Inward * FMath::Max(DriveSpeedNowCmPerSec, 0.0);
			for (UBoxComponent* Fork : Machine.GetForkContactComponents())
			{
				if (FBodyInstance* Body = Fork ? Fork->GetBodyInstance() : nullptr)
					Body->SetLinearVelocity(PushVelocity, false, true);
			}
			if (Pallet->IsSimulatingPhysics()) Pallet->WakeRigidBody();
		}
		break;
	}
	case EStage::SideReturn:
		if (bSideFrame)
		{
			if (!CarryHealthy(DriveSpeedCmPerSec + 12.0)) return;
			if (!AdvanceRootToward(0.0, Dt)) return;
			if (FMath::Abs(RootUCm) <= UAtTargetCm && HoldCondition(IsLoadStable(3.0), Dt, 0.4))
				EnterStage(EStage::LanePivot);
		}
		else
		{
			if (!ServoForkTop(EmptyTravelTop(), Dt) || !AdvanceRootToward(Layout.ClearU, Dt)) return;
			if (FMath::Abs(RootUCm - Layout.ClearU) <= UAtTargetCm
				&& HoldCondition(AreForksClear() && IsPalletInsideTrailer(), Dt, 0.4))
				EnterStage(EStage::SidePivot);
		}
		break;
	case EStage::SidePivot:
	{
		bool bFinished = false;
		if (!ServoForkTop(EmptyTravelTop(), Dt) || !TickPivot(Dt, SideLateral, false, bFinished)) return;
		if (bFinished && HoldCondition(true, Dt, 0.25))
		{
			bSideFrame = true;
			Layout.TipWorld = RampTipWorld + RampInward * Layout.ClearU;
			Layout.TipWorld.Z = 0.0;
			Layout.Inward = SideLateral;
			RootUCm = 0.0;
			Machine.SetRootWorldTransform(RootPoseForU(0.0));
			Machine.SetLiftFrameWorldRotation(FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat());
			SelectPallet(DeliveredCount);
			EnterStage(EStage::Approach);
		}
		break;
	}
	case EStage::LanePivot:
	{
		bool bFinished = false;
		if (!TurnLoadHealthy()) { Block(TEXT("the carried pallet shifted on the blades during the turn back to the trailer")); return; }
		if (!TickPivot(Dt, RampInward, true, bFinished, false)) return;
		if (bFinished && HoldCondition(IsLoadStable(3.0), Dt, 0.4))
		{
			bSideFrame = false;
			Layout.TipWorld = RampTipWorld;
			Layout.Inward = RampInward;
			const FVector RootWorld = Machine.GetRoot()->GetComponentLocation();
			RootUCm = FVector::DotProduct(FVector(RootWorld.X - Layout.TipWorld.X, RootWorld.Y - Layout.TipWorld.Y, 0.0), Layout.Inward);
			// Leave the machine where the pivot put it. Snapping onto the ramp line here throws the
			// pallet off the blades (measured at about 13 m/s with the drive still at rest).
			EnterStage(EStage::CarryUp);
		}
		break;
	}
	default: break;
	}
}

TArray<FString> FFreqForkliftHandoff::GetDeliveredPalletIds() const
{
	TArray<FString> Ids;
	for (int32 Count = Layout.HeadStartLoads; Count < DeliveredCount; ++Count)
	{
		// The return pass sets the pallets down in the row from the last one carried in.
		const int32 Index = Layout.bYardShuttle && bOutbound ? YardStock.Num() - 1 - Count : Count;
		const FFreqPalletStock* Item = Layout.bYardShuttle
			? (YardStock.IsValidIndex(Index) ? &YardStock[Index] : nullptr)
			: Index == 0 ? &Stock : (SideStock.IsValidIndex(Index - 1) ? &SideStock[Index - 1] : nullptr);
		if (Item && Item->GetPalletBody()) Ids.Add(Item->GetPalletBody()->GetName());
	}
	return Ids;
}

TOptional<double> FFreqForkliftHandoff::StockWeightKg(const FFreqPalletStock& Item)
{
	// Each body's own mass as the physics scene holds it. A body that is gone, or is not a simulated body, has no
	// reading, and then the load has none.
	const auto BodyKg = [](const UStaticMeshComponent* Body) -> TOptional<double>
	{
		if (!Body || !Body->IsSimulatingPhysics()) return {};
		const double Kg = Body->GetMass();
		return FMath::IsFinite(Kg) && Kg > 0.0 ? TOptional<double>(Kg) : TOptional<double>();
	};
	const TOptional<double> PalletKg = BodyKg(Item.GetPalletBody());
	if (!PalletKg.IsSet() || Item.GetCargoBodies().IsEmpty()) return {};
	double TotalKg = PalletKg.GetValue();
	for (const TWeakObjectPtr<UStaticMeshComponent>& Cargo : Item.GetCargoBodies())
	{
		const TOptional<double> CargoKg = BodyKg(Cargo.Get());
		if (!CargoKg.IsSet()) return {};
		TotalKg += CargoKg.GetValue();
	}
	return TotalKg;
}

void FFreqForkliftHandoff::RecordActiveLoadWeight()
{
	const int32 ShiftLoads = FMath::Clamp(Layout.TrailerLoadCount, 1, 3);
	if (Layout.bYardShuttle || PalletIndex < 0 || PalletIndex >= ShiftLoads) return;
	if (RecordedPalletWeightsKg.Num() < ShiftLoads) RecordedPalletWeightsKg.SetNum(ShiftLoads);
	// Once per load: the first reading stands.
	if (RecordedPalletWeightsKg[PalletIndex].IsSet()) return;
	const TOptional<double> Kg = StockWeightKg(ActiveStock());
	if (!Kg.IsSet())
	{
		UE_LOG(LogTemp, Warning, TEXT("FREQ forklift handoff: %s pallet %d of %d has no readable physics mass as the forks cleared it; its weight is left unrecorded"),
			*Layout.NamePrefix, PalletIndex + 1, ShiftLoads);
		return;
	}
	RecordedPalletWeightsKg[PalletIndex] = Kg;
	LastRecordedPalletIndex = PalletIndex;
	const TOptional<double> Average = GetAveragePalletWeightKg();
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s weighed pallet %d of %d as the forks cleared it: %.3f kg simulated mass, loader %.1f cm past the sill; %d weighed, running total %.3f kg, average %.3f kg%s"),
		*Layout.NamePrefix, PalletIndex + 1, ShiftLoads, Kg.GetValue(), RootUCm - Layout.SillU, GetRecordedPalletCount(),
		GetRecordedTotalWeightKg(), Average.Get(0.0), IsTrailerWeightLocked() ? TEXT("; trailer weight locked") : TEXT(""));
}

TOptional<double> FFreqForkliftHandoff::GetCarriedWeightKg() const
{
	switch (Stage)
	{
	case EStage::Lift: case EStage::CarryBack: case EStage::PivotToLane: case EStage::CarryUp:
	case EStage::Deposit: case EStage::Release: case EStage::LanePivot:
		break;
	// A loaded side return carries the pallet; the empty one after a doorway push does not.
	case EStage::SideReturn:
		if (bSideFrame) break;
		return {};
	default: return {};
	}
	return StockWeightKg(ActiveStock());
}

TOptional<double> FFreqForkliftHandoff::GetRecordedPalletWeightKg(int32 Index) const
{
	return RecordedPalletWeightsKg.IsValidIndex(Index) ? RecordedPalletWeightsKg[Index] : TOptional<double>();
}

TArray<double> FFreqForkliftHandoff::GetRecordedPalletWeightsKg() const
{
	TArray<double> Weights;
	for (const TOptional<double>& Kg : RecordedPalletWeightsKg) if (Kg.IsSet()) Weights.Add(Kg.GetValue());
	return Weights;
}

int32 FFreqForkliftHandoff::GetRecordedPalletCount() const
{
	int32 Count = 0;
	for (const TOptional<double>& Kg : RecordedPalletWeightsKg) Count += Kg.IsSet() ? 1 : 0;
	return Count;
}

double FFreqForkliftHandoff::GetRecordedTotalWeightKg() const
{
	double TotalKg = 0.0;
	for (const TOptional<double>& Kg : RecordedPalletWeightsKg) if (Kg.IsSet()) TotalKg += Kg.GetValue();
	return TotalKg;
}

TOptional<double> FFreqForkliftHandoff::GetAveragePalletWeightKg() const
{
	const int32 Count = GetRecordedPalletCount();
	return Count > 0 ? TOptional<double>(GetRecordedTotalWeightKg() / Count) : TOptional<double>();
}

bool FFreqForkliftHandoff::IsTrailerWeightLocked() const
{
	return !Layout.bYardShuttle && Layout.HeadStartLoads == 0
		&& GetRecordedPalletCount() == FMath::Clamp(Layout.TrailerLoadCount, 1, 3);
}

TArray<FString> FFreqForkliftHandoff::GetAboardPalletIds() const
{
	if (Layout.bYardShuttle) return GetDeliveredPalletIds();
	TArray<FString> Ids;
	for (int32 Index = 0; Index < GetLoadsAboard(); ++Index)
	{
		const FFreqPalletStock* Item = Index == 0 ? &Stock : (SideStock.IsValidIndex(Index - 1) ? &SideStock[Index - 1] : nullptr);
		if (Item && Item->GetPalletBody()) Ids.Add(Item->GetPalletBody()->GetName());
	}
	return Ids;
}

TOptional<FVector> FFreqForkliftHandoff::GetTravelTargetWorld() const
{
	if (!Machine.GetRoot()) return {};
	const double RootZ = Machine.GetRoot()->GetComponentLocation().Z;
	const bool bYard = Layout.bYardShuttle;
	const double CornerU = bYard
		? (bInLaneFrame ? FVector::DotProduct(Layout.PivotWorld - LaneGateWorld, LaneInward) - AxleAheadCm : -AxleAheadCm)
		: Layout.ClearU;
	switch (Stage)
	{
	case EStage::Approach: return CenterlineAt((bYard ? PickUFor(PalletIndex) : Layout.PalletU) - ForkReach, RootZ);
	case EStage::CarryUp: return CenterlineAt((bYard ? DropUFor(PalletIndex) : TrailerDepositCentreU()) - ForkReach, RootZ);
	case EStage::CarryBack: case EStage::ReturnToPivot: return CenterlineAt(CornerU, RootZ);
	case EStage::Withdraw: return CenterlineAt(bYard ? DropUFor(PalletIndex) - ForkReach - (PalletLength + 120.0) : Layout.ClearU, RootZ);
	case EStage::Reverse: case EStage::SideReturn: return CenterlineAt(bSideFrame ? 0.0 : Layout.ClearU, RootZ);
	case EStage::PushCargo: return CenterlineAt(Layout.SillU + Layout.DepositInsideCm - ForkReach - 8.0, RootZ);
	case EStage::SidePivot: case EStage::LanePivot: return Machine.GetRoot()->GetComponentLocation();
	case EStage::PivotToLane: case EStage::PivotToRow: case EStage::ServiceTurn: return Machine.GetRoot()->GetComponentLocation();
	case EStage::ServiceDrive: return CenterlineAt(ServiceLegTargetU, RootZ);
	default: return {};
	}
}

bool FFreqForkliftHandoff::IsComplete() const
{
	// A load is at least one supply body on the pallet (an IBC tote is one body; sacks, drums and
	// cases are four); any body that has vanished fails the check below.
	if (!Machine.IsComplete() || !GetPalletBody() || !SupportPort.IsValid() || !SupportStarboard.IsValid()
		|| !ReceivingPort.IsValid() || !ReceivingStarboard.IsValid() || !ReceivingCenter.IsValid()
		|| ActiveStock().GetCargoBodies().Num() < 1) return false;
	for (const auto& Cargo : ActiveStock().GetCargoBodies()) if (!Cargo.IsValid()) return false;
	if (Layout.bYardShuttle)
	{
		// Every queued pallet, its supplies and every stand must still exist: a vanished body is a
		// missing physical fact, never an implied delivery.
		if (YardStock.Num() != Layout.PalletCount || YardSourceRails.Num() != 2 * YardStock.Num()
			|| YardSlotRails.Num() != 3 * YardStock.Num()) return false;
		for (const FFreqPalletStock& Queued : YardStock)
		{
			// Sacks, drums and cases ride as a 2x2 layer. An IBC tote is one body on the pallet;
			// requiring two made every tote job fail on the first tick and sit as static stock.
			const int32 MinimumCargoBodies = Layout.Cargo == FFreqPalletStock::ECargoKind::Totes ? 1 : 2;
			if (!Queued.GetPalletBody() || Queued.GetCargoBodies().Num() < MinimumCargoBodies) return false;
			for (const auto& Cargo : Queued.GetCargoBodies()) if (!Cargo.IsValid()) return false;
		}
		for (const auto& Rail : YardSourceRails) if (!Rail.IsValid()) return false;
		for (const auto& Rail : YardSlotRails) if (!Rail.IsValid()) return false;
	}
	return true;
}

bool FFreqForkliftHandoff::AreForksClear() const
{
	UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet) return false;
	for (const UBoxComponent* Fork : Machine.GetForkContactComponents())
		if (BoxInFrame(Fork, Pallet->GetComponentTransform()).Max.X >= -PalletLength * 0.5 - 3.0) return false;
	return Machine.GetForkContactComponents().Num() == 2;
}

bool FFreqForkliftHandoff::IsPalletInsideTrailer() const
{
	UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet || !HasReceivingSupport() || !IsLoadStable(3.0)) return false;
	if (Layout.bYardShuttle)
	{
		// The return pass delivers into the row: resting on its own row place.
		if (bOutbound)
		{
			const FVector FromCorner = Pallet->GetComponentLocation() - Layout.PivotWorld;
			const double U = FVector::DotProduct(FVector(FromCorner.X, FromCorner.Y, 0.0), Layout.RowDirection);
			return FMath::Abs(U - PalletUFor(PalletIndex)) < 40.0;
		}
		// Delivered means resting on its hub stand wholly past the gate line.
		const double U = FVector::DotProduct(Pallet->GetComponentLocation() - LaneGateWorld, LaneInward);
		return U - PalletLength * 0.5 > 0.0 && FMath::Abs(U - SlotUFor(PalletIndex)) < 40.0;
	}
	const double U = FVector::DotProduct(Pallet->GetComponentLocation() - Layout.TipWorld, Layout.Inward);
	// Drive-in: resting on its own stand, wholly inside between the sill and the front bulkhead. The doorway deposit's
	// 520 cm reach limit does not apply to a load the machine carried in.
	if (IsDriveInTrailer())
		return U - PalletLength * 0.5 > Layout.SillU && U + PalletLength * 0.5 < Layout.SillU + Layout.FarWallInsideCm
			&& FMath::Abs(U - TrailerStandU(PalletIndex)) < 15.0;
	const double InsideLimit = Layout.TrailerLoadCount > 1 ? 520.0 : 400.0;
	return U - PalletLength * 0.5 > Layout.SillU && U + PalletLength * 0.5 < Layout.SillU + InsideLimit;
}

double FFreqForkliftHandoff::TrailerStandU(int32 Index) const
{
	// The first load's stack keeps FarWallGapCm from the front bulkhead; every later stand is one pitch nearer the doors.
	return Layout.SillU + Layout.FarWallInsideCm - Layout.FarWallGapCm - PalletLength * 0.5 - Index * Layout.StandPitchCm;
}

double FFreqForkliftHandoff::TrailerDepositCentreU() const
{
	return IsDriveInTrailer() ? TrailerStandU(PalletIndex) : Layout.SillU + Layout.DepositInsideCm;
}

bool FFreqForkliftHandoff::IsPlacedAwaitingClearance() const
{
	// Set down and released on its stand; the machine is withdrawing its blades or backing out. It is counted at the
	// Reverse stage's park check, once, when the load rests settled and the loader is clear on the apron.
	return !Layout.bYardShuttle && !bSideFrame && (Stage == EStage::Withdraw || Stage == EStage::Reverse);
}

FString FFreqForkliftHandoff::GetHandledPalletId() const
{
	switch (Stage)
	{
	case EStage::Engage: case EStage::Lift: case EStage::CarryBack: case EStage::PivotToLane: case EStage::CarryUp:
	case EStage::Deposit: case EStage::Release: case EStage::SideReturn: case EStage::LanePivot:
		break;
	case EStage::Withdraw:
		if (!AreForksClear()) break;
		return FString();
	default: return FString();
	}
	// A loaded side return carries the pallet; the empty one after a doorway push does not.
	if (Stage == EStage::SideReturn && !bSideFrame) return FString();
	const UStaticMeshComponent* Pallet = GetPalletBody();
	return Pallet ? Pallet->GetName() : FString();
}

bool FFreqForkliftHandoff::IsBesideTread(int32 Wheel, const FHitResult& Hit, const FVector& Axle) const
{
	// Scoped to the drive-in trailer loader, the only machine that drives between walls and posts this close to its tyres.
	if (!IsDriveInTrailer() || Wheel < 0 || Wheel > 3 || WheelHalfWidths[Wheel] <= 0.0) return false;
	const double Tread = WheelHalfWidths[Wheel] + 1.0;
	// An initial overlap: judged by the solid's own nearest point to the wheel centre. At a door post's corner the push-out
	// direction leans along the travel (measured 2026-11-08: a 0.09-0.56 cm overlap at the post's inner edge), so the
	// direction alone cannot say whether the solid reaches the tread; its nearest point does.
	if (Hit.bStartPenetrating)
	{
		const UPrimitiveComponent* Solid = Hit.GetComponent();
		FVector Nearest = FVector::ZeroVector;
		const float Distance = Solid ? Solid->GetClosestPointOnCollision(Hit.Location, Nearest) : -1.f;
		if (Distance > 0.f)
			return FMath::Abs(FVector::DotProduct(Nearest - Hit.Location, Axle)) > Tread;
		// No measurable nearest point: a sideways push-out shallower than the sphere's bulge past the tread.
		return FMath::Abs(FVector::DotProduct(Hit.ImpactNormal, Axle)) > 0.7 && Hit.PenetrationDepth < WheelRadii[Wheel] - Tread;
	}
	// A swept contact: the contact point lies farther along the axle from the wheel centre than the tread reaches.
	return FMath::Abs(FVector::DotProduct(Hit.ImpactPoint - Hit.Location, Axle)) > Tread;
}

bool FFreqForkliftHandoff::PalletRestsOnRails(const UStaticMeshComponent* Pallet, const UStaticMeshComponent* Port,
	const UStaticMeshComponent* Starboard, double Lateral) const
{
	if (!Pallet || !Port || !Starboard) return false;
	// LineTraceComponent is not a const query on the component.
	UStaticMeshComponent* Rails[] = { const_cast<UStaticMeshComponent*>(Port), const_cast<UStaticMeshComponent*>(Starboard) };
	for (int32 Side = 0; Side < 2; ++Side)
		for (const double X : { -30.0, 30.0 })
		{
			const FVector Bottom = Pallet->GetComponentTransform().TransformPosition(FVector(X, Side == 0 ? Lateral : -Lateral, 0));
			FHitResult Hit;
			if (!Rails[Side]->LineTraceComponent(Hit, Bottom + FVector(0, 0, 2), Bottom - FVector(0, 0, 2), FCollisionQueryParams())
				|| Hit.ImpactNormal.Z < 0.9 || FMath::Abs(Bottom.Z - Hit.ImpactPoint.Z) > ContactSlack) return false;
		}
	return true;
}

int32 FFreqForkliftHandoff::GetPalletsRestingInHub() const
{
	if (!Layout.bYardShuttle) return 0;
	int32 Resting = 0;
	for (int32 Index = 0; Index < YardStock.Num(); ++Index)
	{
		const UStaticMeshComponent* Pallet = YardStock[Index].GetPalletBody();
		const UStaticMeshComponent* Port = YardSlotRails.IsValidIndex(3 * Index) ? YardSlotRails[3 * Index].Get() : nullptr;
		const UStaticMeshComponent* Starboard = YardSlotRails.IsValidIndex(3 * Index + 1) ? YardSlotRails[3 * Index + 1].Get() : nullptr;
		if (!PalletRestsOnRails(Pallet, Port, Starboard, 68.0) || !YardStock[Index].IsCargoSupported()) continue;
		// The pallet being handled is stored only once the blades are out of it (after its set-down) or not yet in it
		// (before its pick on the return pass); while the blades bear it, it is on the move.
		if (Index == PalletIndex && !GetHandledPalletId().IsEmpty()) continue;
		++Resting;
	}
	return Resting;
}

double FFreqForkliftHandoff::StackRearmostU() const
{
	// The rearmost point of the whole load, pallet and supplies together, measured along the
	// current lane. The pallet's own centre is not the load: the supply bodies stand on its deck
	// and can overhang its ends, and the tines of the next load are what they must clear.
	double Rearmost = TNumericLimits<double>::Max();
	const FVector Axis = Layout.Inward;
	auto Consider = [&Rearmost, &Axis, this](UStaticMeshComponent* Body)
	{
		if (!Body) return;
		const FVector Extent = Body->CalcBounds(FTransform::Identity).BoxExtent;
		const FTransform& Pose = Body->GetComponentTransform();
		for (int32 Corner = 0; Corner < 8; ++Corner)
		{
			const FVector Local((Corner & 1) ? Extent.X : -Extent.X,
				(Corner & 2) ? Extent.Y : -Extent.Y, (Corner & 3) ? Extent.Z : -Extent.Z);
			const double U = FVector::DotProduct(Pose.TransformPosition(Local) - Layout.TipWorld, Axis);
			if (U < Rearmost) Rearmost = U;
		}
	};
	Consider(GetPalletBody());
	for (const auto& Cargo : ActiveStock().GetCargoBodies()) Consider(Cargo.Get());
	return Rearmost;
}

double FFreqForkliftHandoff::RequiredPushCm() const
{
	// A deposited load cannot be passed beside. The next load's tines ride at the pocket height
	// and reach TineBeyondCentreCm past its own pallet centre, so the tine tip has to finish
	// deeper than the rearmost solid already in the trailer or the tine sweeps through it. The
	// deposit pose puts both pallet centres at the same u, so ForkReach cancels and the slide
	// the push owes is the tine reach plus half a pallet, plus clearance.
	//
	// The previous fixed 120 cm was exactly one pallet length. That left the second load's tines
	// 7.5 cm inside the first load, which is how all four stations came to jam in the doorway
	// with the second pallet still on the blades.
	return TineBeyondCentreCm + PalletLength * 0.5 + PushClearanceCm;
}

const FFreqPalletStock* FFreqForkliftHandoff::DeliveredStock(int32 Index) const
{
	// Trailer loads are delivered in queue order: the lane pallet first, then the side row.
	if (Layout.bYardShuttle || Index < 0 || Index >= PalletIndex) return nullptr;
	if (Index == 0) return &Stock;
	return SideStock.IsValidIndex(Index - 1) ? &SideStock[Index - 1] : nullptr;
}

double FFreqForkliftHandoff::DeliveredRearmostU() const
{
	// The tines of the next load ride at deck height, below the supplies on the delivered deck, so
	// what they meet first is that pallet's own rear face (nearest the door of every load inside).
	const FFreqPalletStock* Previous = DeliveredStock(PalletIndex - 1);
	const UStaticMeshComponent* Pallet = Previous ? Previous->GetPalletBody() : nullptr;
	if (!Pallet) return TNumericLimits<double>::Max();
	const FVector Extent = Pallet->CalcBounds(FTransform::Identity).BoxExtent;
	const FTransform& Pose = Pallet->GetComponentTransform();
	double Rearmost = TNumericLimits<double>::Max();
	for (int32 Corner = 0; Corner < 8; ++Corner)
	{
		const FVector Local((Corner & 1) ? Extent.X : -Extent.X, (Corner & 2) ? Extent.Y : -Extent.Y, (Corner & 4) ? Extent.Z : -Extent.Z);
		Rearmost = FMath::Min(Rearmost, FVector::DotProduct(Pose.TransformPosition(Local) - Layout.TipWorld, Layout.Inward));
	}
	return Rearmost;
}

bool FFreqForkliftHandoff::DeliveredLoadsSettled() const
{
	const double InsideLimit = Layout.TrailerLoadCount > 1 ? 520.0 : 400.0;
	const double RailTopZ = Layout.FloorZ + Layout.ReceivingRestCm;
	for (int32 Index = 0; Index < PalletIndex; ++Index)
	{
		const FFreqPalletStock* Item = DeliveredStock(Index);
		const UStaticMeshComponent* Pallet = Item ? Item->GetPalletBody() : nullptr;
		if (!Pallet || !Item->IsCargoSupported()) return false;
		// Upright, at rest, wholly inside and seated on the rails (not dropped between or off them).
		if (Pallet->GetUpVector().Z < 0.99 || Pallet->GetPhysicsLinearVelocity().Size() > 3.0) return false;
		for (const auto& Cargo : Item->GetCargoBodies())
			if (Cargo.IsValid() && Cargo->GetPhysicsLinearVelocity().Size() > 3.0) return false;
		const double U = FVector::DotProduct(Pallet->GetComponentLocation() - Layout.TipWorld, Layout.Inward);
		if (IsDriveInTrailer())
		{
			// Each earlier load stays on its own stand, wholly inside, and where it was when it was counted: nothing the
			// later loads did may have moved it (project owner, 2026-11-08).
			if (U - PalletLength * 0.5 <= Layout.SillU || U + PalletLength * 0.5 >= Layout.SillU + Layout.FarWallInsideCm
				|| FMath::Abs(U - TrailerStandU(Index)) > 15.0) return false;
			if (RestingLocations.IsValidIndex(Index) && !RestingLocations[Index].IsNearlyZero()
				&& FVector::Dist(RestingLocations[Index], Pallet->GetComponentLocation()) > 3.0) return false;
		}
		else if (U - PalletLength * 0.5 <= Layout.SillU || U + PalletLength * 0.5 >= Layout.SillU + InsideLimit) return false;
		if (FMath::Abs(Pallet->Bounds.GetBox().Min.Z - RailTopZ) > 2.0) return false;
	}
	return true;
}

bool FFreqForkliftHandoff::IsForkliftClearOnApron() const
{
	if (!Machine.GetRoot()) return false;
	if (Layout.bYardShuttle)
	{
		// Clear means standing at the corner outside the gate with its blades out of every pallet.
		const double U = FVector::DotProduct(Machine.GetRoot()->GetComponentLocation() - LaneGateWorld, LaneInward);
		return U + AxleAheadCm + 60.0 < 0.0 && AreForksClear();
	}
	return RootUCm <= Layout.ClearU + UAtTargetCm && AreForksClear();
}

bool FFreqForkliftHandoff::IsYieldableBlocker(const FString& Blocker) const
{
	if (Blocker.IsEmpty() || Blocker == TEXT("world collision")) return false;
	// Other kinematic machines and the loads they handle carry the shared FREQUENCY handoff naming
	// (<Prefix>Loader_<part>, <Prefix>Supplies[_n]_Pallet / _Supply_nn); stands, fences, buildings,
	// stock and this machine's own bodies never do.
	if (Blocker.StartsWith(Layout.NamePrefix)) return false;
	return Blocker.Contains(TEXT("Loader_")) || Blocker.Contains(TEXT("Supplies"));
}

void FFreqForkliftHandoff::SelectPallet(int32 Index)
{
	// Drive-in: load Index is set down on its own trailer stand (deepest first).
	if (IsDriveInTrailer() && TrailerStandRails.IsValidIndex(3 * Index + 2))
	{
		ReceivingPort = TrailerStandRails[3 * Index];
		ReceivingStarboard = TrailerStandRails[3 * Index + 1];
		ReceivingCenter = TrailerStandRails[3 * Index + 2];
	}
	if (!Layout.bYardShuttle && Index > 0 && SideStock.IsValidIndex(Index - 1) && SideRails.IsValidIndex(2 * (Index - 1) + 1))
	{
		PalletIndex = Index;
		SupportPort = SideRails[2 * (Index - 1)];
		SupportStarboard = SideRails[2 * (Index - 1) + 1];
		SidePalletU = 560.0 + (Index - 1) * 200.0;
		return;
	}
	if (!Layout.bYardShuttle && Index == 0)
	{
		PalletIndex = 0;
		if (CenterPort.IsValid()) SupportPort = CenterPort;
		if (CenterStarboard.IsValid()) SupportStarboard = CenterStarboard;
		return;
	}
	if (!Layout.bYardShuttle || !YardStock.IsValidIndex(Index)) return;
	PalletIndex = Index;
	UStaticMeshComponent* SourcePort = YardSourceRails.IsValidIndex(2 * Index) ? YardSourceRails[2 * Index].Get() : nullptr;
	UStaticMeshComponent* SourceStarboard = YardSourceRails.IsValidIndex(2 * Index + 1) ? YardSourceRails[2 * Index + 1].Get() : nullptr;
	UStaticMeshComponent* StandPort = YardSlotRails.IsValidIndex(3 * Index) ? YardSlotRails[3 * Index].Get() : nullptr;
	UStaticMeshComponent* StandStarboard = YardSlotRails.IsValidIndex(3 * Index + 1) ? YardSlotRails[3 * Index + 1].Get() : nullptr;
	// The pallet is picked from its support rails and set down on its receiving rails. The return pass picks from the
	// hub stand and sets down on the row's source rails (both pairs 68 cm off the pallet's centre line).
	SupportPort = bOutbound ? StandPort : SourcePort;
	SupportStarboard = bOutbound ? StandStarboard : SourceStarboard;
	ReceivingPort = bOutbound ? SourcePort : StandPort;
	ReceivingStarboard = bOutbound ? SourceStarboard : StandStarboard;
	ReceivingCenter = YardSlotRails.IsValidIndex(3 * Index + 2) ? YardSlotRails[3 * Index + 2] : nullptr;
}

TArray<FVector> FFreqForkliftHandoff::GetPalletLocations() const
{
	TArray<FVector> Locations;
	auto Add = [&Locations](const FFreqPalletStock& Item)
	{
		if (const UStaticMeshComponent* Pallet = Item.GetPalletBody()) Locations.Add(Pallet->GetComponentLocation());
	};
	if (Layout.bYardShuttle) { for (const FFreqPalletStock& Item : YardStock) Add(Item); return Locations; }
	Add(Stock);
	for (const FFreqPalletStock& Item : SideStock) Add(Item);
	return Locations;
}

void FFreqForkliftHandoff::RequestBreak(const FString& Reason)
{
	if (!Layout.bYardShuttle || !bContinuous || bBreakRequested || bOnBreak) return;
	bBreakRequested = true;
	BreakReason = Reason;
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s will park at its stand after this trip: %s"), *Layout.NamePrefix, *Reason);
}

void FFreqForkliftHandoff::ResumeCycle()
{
	bBreakRequested = false;
	if (!bOnBreak) return;
	bOnBreak = false;
	// A service trip taken on this break is recorded; the next cycle may take another.
	bServiceTripDone = false;
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s back to work after its stop (%s)"), *Layout.NamePrefix, *BreakReason);
	BreakReason.Reset();
	EnterStage(ResumeStage);
}

void FFreqForkliftHandoff::EnterYardTrip(EStage Next)
{
	if (!bBreakRequested) { EnterStage(Next); return; }
	ResumeStage = Next;
	bOnBreak = true;
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s parked at its stand for %s"), *Layout.NamePrefix, *BreakReason);
	EnterStage(EStage::Done);
}

void FFreqForkliftHandoff::SwitchToFrame(bool bLane)
{
	if (!Layout.bYardShuttle || !Machine.GetRoot()) return;
	bInLaneFrame = bLane;
	Layout.TipWorld = bLane ? LaneGateWorld : FVector(Layout.PivotWorld.X, Layout.PivotWorld.Y, 0.0);
	Layout.Inward = bLane ? LaneInward : Layout.RowDirection;
	// The root position is measured in the new frame, never assumed: the turn ends on the axle
	// centre, so the root's lateral offset from the new axis is its actual small residual.
	const FVector RootWorld = Machine.GetRoot()->GetComponentLocation();
	RootUCm = FVector::DotProduct(FVector(RootWorld.X - Layout.TipWorld.X, RootWorld.Y - Layout.TipWorld.Y, 0.0), Layout.Inward);
	Machine.SetRootWorldTransform(RootPoseForU(RootUCm));
	Machine.SetLiftFrameWorldRotation(FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat());
	DriveSpeedNowCmPerSec = 0.0;
	DriveDirection = 0.0;
}

bool FFreqForkliftHandoff::TickPivot(double Dt, const FVector& TargetInward, bool bCarry, bool& bOutFinished, bool bAboutAxle)
{
	bOutFinished = false;
	if (!Machine.GetRoot() || !Machine.GetLiftFrame()) return false;
	const FTransform Current = Machine.GetRoot()->GetComponentTransform();
	// Heading: the root frame's X points rearward (RootPoseForU), so the blades point along -X.
	FVector Heading = -Current.GetRotation().GetAxisX();
	Heading.Z = 0.0;
	if (!Heading.Normalize()) return false;
	const double Remaining = FMath::RadiansToDegrees(FMath::Atan2(
		FVector::CrossProduct(Heading, TargetInward).Z, FVector::DotProduct(Heading, TargetInward)));
	if (FMath::Abs(Remaining) <= 0.05) { bOutFinished = true; PivotRateNowDegPerSec = 0.0; return true; }
	// Ease the turn in and out: the rate ramps at the angular acceleration limit and is capped so the
	// remaining angle can still be stopped at that limit.
	const double StopRate = FMath::Sqrt(FMath::Max(0.0, 2.0 * Layout.PivotAccelDegPerSec2 * FMath::Abs(Remaining)));
	const double DesiredRate = FMath::Min(Layout.PivotRateDegPerSec, StopRate);
	PivotRateNowDegPerSec = FMath::FInterpConstantTo(PivotRateNowDegPerSec, DesiredRate, Dt, Layout.PivotAccelDegPerSec2);
	const double StepDeg = FMath::Clamp(Remaining, -PivotRateNowDegPerSec * Dt, PivotRateNowDegPerSec * Dt);
	if (FMath::Abs(StepDeg) < 1e-6) return true;
	// Turn about the front axle centre: rear-steer geometry at full lock turns the chassis about a
	// point on the drive axle line.
	// The loaded turn back to the trailer stays on the ramp line. Turning that carry about the
	// axle leaves the root off the line, and correcting it either throws the pallet or puts a
	// wheel through the empty lane stand.
	const FVector PivotWorld = bAboutAxle
		? Current.TransformPosition(FVector(-AxleAheadCm, 0.0, 0.0))
		: Current.GetLocation();
	const FQuat Delta(FVector::UpVector, FMath::DegreesToRadians(StepDeg));
	FTransform Next = Current;
	Next.SetRotation((Delta * Current.GetRotation()).GetNormalized());
	Next.SetLocation(PivotWorld + Delta.RotateVector(Current.GetLocation() - PivotWorld));
	const double Lift = Machine.GetLiftHeightCm();
	FString Reason;
	if (!MotionClear(Next, Lift, bCarry, Reason))
	{
		if (IsYieldableBlocker(LastBlocker))
		{
			if (YieldSeconds == 0.0)
				UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s yielding in the turn: %s"), *Layout.NamePrefix, *Reason);
			YieldReason = Reason; YieldSeconds += Dt; StageYieldSeconds += Dt;
			if (YieldSeconds > YieldLimitSeconds) { Block(FString::Printf(TEXT("held %.0f s in the turn: %s"), YieldSeconds, *Reason)); return false; }
			return true;
		}
		Block(Reason); return false;
	}
	if (!WheelsSupportedAt(Next, Reason)) { Block(Reason); return false; }
	YieldSeconds = 0.0;
	YieldReason.Reset();
	FVector NewHeading = -Next.GetRotation().GetAxisX();
	NewHeading.Z = 0.0;
	NewHeading.Normalize();
	Machine.SetRootWorldTransform(Next);
	Machine.SetLiftFrameWorldRotation(FRotationMatrix::MakeFromXZ(-NewHeading, FVector::UpVector).ToQuat());
	// The steer wheels roll through the turn; the drive axle centre is the turn centre.
	Machine.AdvanceWheels(FMath::DegreesToRadians(FMath::Abs(StepDeg)) * WheelCenters[2].X * 0.5);
	return true;
}

void FFreqForkliftHandoff::SetStartHold(bool bHeld, const FString& Reason)
{
	if (bStartHeld == bHeld && (!bHeld || StartHoldReason == Reason)) return;
	bStartHeld = bHeld;
	StartHoldReason = bHeld ? Reason : FString();
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s start hold %s%s%s"), *Layout.NamePrefix,
		bHeld ? TEXT("set") : TEXT("released"), bHeld ? TEXT(": ") : TEXT(""), bHeld ? *Reason : TEXT(""));
}

bool FFreqForkliftHandoff::BeginServiceTrip(const TArray<FServiceLeg>& Legs, const FString& PadName)
{
	if (!Layout.bYardShuttle || Stage != EStage::Done || bServiceTripDone || Legs.IsEmpty() || !Machine.GetRoot()) return false;
	for (const FServiceLeg& Leg : Legs)
		if (Leg.LengthCm <= 0.0 || Leg.Direction.Size2D() < 0.5) return false;
	ServiceLegs = Legs;
	for (FServiceLeg& Leg : ServiceLegs) { Leg.Direction.Z = 0.0; Leg.Direction.Normalize(); }
	ServicePadName = PadName;
	ServiceLegIndex = 0;
	bServiceReturning = false;
	bPadReleased = false;
	// The parked pose is a lane-frame fact (Done ends at the corner facing the hub); it is restored
	// exactly when the trip ends.
	ServiceHomePose = Machine.GetRoot()->GetComponentTransform();
	ServiceHomeU = RootUCm;
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s service trip to %s begins: %d legs from (%.0f, %.0f)"),
		*Layout.NamePrefix, *PadName, ServiceLegs.Num(), ServiceHomePose.GetLocation().X, ServiceHomePose.GetLocation().Y);
	EnterStage(EStage::ServiceTurn);
	return true;
}

void FFreqForkliftHandoff::SetTripHold(bool bHeld, const FString& Reason)
{
	// A release compares only the flag: the caller passes its hold text on every tick.
	if (bTripHeld == bHeld && (!bHeld || TripHoldReason == Reason)) return;
	bTripHeld = bHeld;
	TripHoldReason = bHeld ? Reason : FString();
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s trip hold %s%s%s"), *Layout.NamePrefix,
		bHeld ? TEXT("set") : TEXT("released"), bHeld ? TEXT(": ") : TEXT(""), bHeld ? *Reason : TEXT(""));
}

FVector FFreqForkliftHandoff::ServiceLegHeading(int32 Index) const
{
	if (!ServiceLegs.IsValidIndex(Index)) return Layout.Inward;
	// A forward leg is driven blades first along its direction; a reverse leg rear first, so the
	// blades face the opposite way. The return drives each leg the other way round without turning
	// the machine about: the heading is the same in both directions of travel.
	const FServiceLeg& Leg = ServiceLegs[Index];
	return Leg.bReverse ? -Leg.Direction : Leg.Direction;
}

void FFreqForkliftHandoff::SetServiceFrame(const FVector& Heading)
{
	if (!Machine.GetRoot()) return;
	const FVector RootWorld = Machine.GetRoot()->GetComponentLocation();
	FVector Axis = Heading;
	Axis.Z = 0.0;
	Axis.Normalize();
	Layout.TipWorld = FVector(RootWorld.X, RootWorld.Y, 0.0);
	Layout.Inward = Axis;
	bInLaneFrame = false;
	RootUCm = 0.0;
	Machine.SetRootWorldTransform(RootPoseForU(0.0));
	Machine.SetLiftFrameWorldRotation(FRotationMatrix::MakeFromXZ(-Layout.Inward, FVector::UpVector).ToQuat());
	DriveSpeedNowCmPerSec = 0.0;
	DriveDirection = 0.0;
}

FString FFreqForkliftHandoff::ComposeHubRecord(int32 ForkliftIndex, const FString& ShuttleName, const FString& Cargo, const FString& Pass,
	const FString& Progress, const FString& Counts, const FString& Status, int32 MaxChars)
{
	const auto Compose = [&](bool bPass, bool bProgress, bool bCargo)
	{
		FString Text = FString::Printf(TEXT("Forklift %d: yard shuttle %s"), ForkliftIndex, *ShuttleName);
		if (bCargo && !Cargo.IsEmpty())
		{
			Text += TEXT(", ") + Cargo;
			if (bPass && !Pass.IsEmpty()) Text += TEXT(" ") + Pass;
		}
		if (bProgress && !Progress.IsEmpty()) Text += TEXT(", ") + Progress;
		return Text + TEXT("; ") + Counts + TEXT("; ") + Status;
	};
	FString Text = Compose(true, true, true);
	if (Text.Len() > MaxChars) Text = Compose(false, true, true);
	if (Text.Len() > MaxChars) Text = Compose(false, false, true);
	if (Text.Len() > MaxChars) Text = Compose(false, false, false);
	return Text;
}

const TCHAR* FFreqForkliftHandoff::GetYardStepWords() const
{
	switch (Stage)
	{
	case EStage::Approach: case EStage::Engage: case EStage::Lift: return TEXT("Picking up");
	case EStage::CarryBack: case EStage::PivotToLane: case EStage::CarryUp: return bOutbound ? TEXT("Carrying back") : TEXT("Carrying in");
	case EStage::Deposit: case EStage::Release: return TEXT("Setting down");
	case EStage::Withdraw: case EStage::ReturnToPivot: case EStage::PivotToRow: return TEXT("Driving back");
	default: return TEXT("Getting ready");
	}
}

FString FFreqForkliftHandoff::GetLoaderStepWords() const
{
	const int32 Load = FMath::Min(GetLoadsAboard() + 1, FMath::Max(Layout.TrailerLoadCount, 1));
	switch (Stage)
	{
	case EStage::SidePivot: case EStage::Approach: case EStage::Engage: case EStage::Lift:
		return FString::Printf(TEXT("picking up pallet %d"), Load);
	case EStage::LanePivot: case EStage::CarryUp: case EStage::Deposit:
		return FString::Printf(TEXT("carrying pallet %d in"), Load);
	case EStage::SideReturn:
		// Loaded on its way back from the staged row; empty when it comes off the trailer after a push.
		return bSideFrame ? FString::Printf(TEXT("carrying pallet %d in"), Load) : FString(TEXT("forklift backing out"));
	case EStage::Release: return FString::Printf(TEXT("setting down pallet %d"), Load);
	case EStage::PushCargo: return TEXT("forklift seating the load");
	// Set down and released; counted once it rests settled and the loader is clear (project owner, 2026-11-08).
	case EStage::Withdraw: case EStage::Reverse: return FString::Printf(TEXT("pallet %d placed; forklift clearing"), Load);
	default: return TEXT("forklift getting ready");
	}
}

const TCHAR* FFreqForkliftHandoff::GetStageName() const
{
	switch (Stage)
	{
	case EStage::Create: return TEXT("create");
	case EStage::SettleSource: return TEXT("settle_source");
	case EStage::Approach: return TEXT("approach");
	case EStage::Engage: return TEXT("engage");
	case EStage::Lift: return TEXT("lift");
	case EStage::CarryUp: return TEXT("carry_up");
	case EStage::Deposit: return TEXT("deposit");
	case EStage::Release: return TEXT("release");
	case EStage::Withdraw: return TEXT("withdraw");
	case EStage::Reverse: return TEXT("reverse");
	case EStage::PushCargo: return TEXT("push_cargo");
	case EStage::SidePivot: return TEXT("side_pivot");
	case EStage::SideReturn: return TEXT("side_return");
	case EStage::LanePivot: return TEXT("lane_pivot");
	case EStage::Done: return TEXT("done");
	case EStage::Blocked: return TEXT("blocked");
	case EStage::CarryBack: return TEXT("carry_back");
	// The return pass turns the other way round: carrying toward the row, empty toward the hub lane.
	case EStage::PivotToLane: return bOutbound ? TEXT("pivot_to_row") : TEXT("pivot_to_lane");
	case EStage::ReturnToPivot: return TEXT("return_to_pivot");
	case EStage::PivotToRow: return bOutbound ? TEXT("pivot_to_lane") : TEXT("pivot_to_row");
	case EStage::ServiceTurn: return bServiceReturning ? TEXT("service_turn_back") : TEXT("service_turn");
	case EStage::ServiceDrive: return bServiceReturning ? TEXT("service_return") : TEXT("service_drive");
	case EStage::ServicePad: return TEXT("service_pad");
	}
	return TEXT("unknown");
}

void FFreqForkliftHandoff::Report() const
{
	UE_LOG(LogTemp, Display, TEXT("FREQ forklift handoff: %s stage=%s u=%.1f pallet=%d/%d delivered=%d frame=%s pallet_bottom=%.1f fork_top=%.1f supplies=%d cargo_supported=%s fork_bearing=%s receiving_support=%s inside=%s clear=%s reason=%s"),
		*Layout.NamePrefix, GetStageName(), RootUCm, PalletIndex + 1, GetPalletCount(), DeliveredCount,
		Layout.bYardShuttle ? (bInLaneFrame ? TEXT("lane") : TEXT("row")) : TEXT("trailer"),
		PalletBottomZ(), ForkTopZ(), ActiveStock().GetCargoBodies().Num(),
		ActiveStock().IsCargoSupported() ? TEXT("true") : TEXT("false"), HasForkBearing() ? TEXT("true") : TEXT("false"),
		HasReceivingSupport() ? TEXT("true") : TEXT("false"), IsPalletInsideTrailer() ? TEXT("true") : TEXT("false"),
		IsForkliftClearOnApron() ? TEXT("true") : TEXT("false"), FailureReason.IsEmpty() ? TEXT("none") : *FailureReason);
}

void FFreqForkliftHandoff::LogCargoSupport(const TCHAR* Context) const
{
	UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet) { UE_LOG(LogTemp, Warning, TEXT("FREQ cargo support (%s): no pallet body"), Context); return; }
	const FTransform PalletXf = Pallet->GetComponentTransform();
	UE_LOG(LogTemp, Warning, TEXT("FREQ cargo support (%s): stage=%s u=%.1f pallet_up_z=%.3f pallet_v=%.1f pallet_bottom=%.1f supported=%d"),
		Context, GetStageName(), RootUCm, Pallet->GetUpVector().Z, Pallet->GetPhysicsLinearVelocity().Size(), PalletBottomZ(),
		ActiveStock().IsCargoSupported() ? 1 : 0);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqCargoSupportDiag), false);
	for (const auto& Weak : ActiveStock().GetCargoBodies())
	{
		const UStaticMeshComponent* Item = Weak.Get();
		if (!Item) { UE_LOG(LogTemp, Warning, TEXT("  supply: <invalid>")); continue; }
		const FBox B = Item->Bounds.GetBox();
		const FVector Bottom(B.GetCenter().X, B.GetCenter().Y, B.Min.Z);
		const FVector InPallet = PalletXf.InverseTransformPosition(Bottom);
		FHitResult Hit;
		const bool bHit = Pallet->LineTraceComponent(Hit, Bottom + FVector(0, 0, 2), Bottom - FVector(0, 0, 4), Params);
		UE_LOG(LogTemp, Warning, TEXT("  supply=%s bottom_z=%.2f in_pallet=(%.1f,%.1f,%.2f) up_z=%.3f v=%.1f w=%.1f deck_hit=%d hit_z=%.2f normal_z=%.3f sleeping=%d"),
			*Item->GetName(), Bottom.Z, InPallet.X, InPallet.Y, InPallet.Z, Item->GetUpVector().Z,
			Item->GetPhysicsLinearVelocity().Size(), Item->GetPhysicsAngularVelocityInDegrees().Size(),
			bHit ? 1 : 0, bHit ? Hit.ImpactPoint.Z : -9999.0, bHit ? Hit.ImpactNormal.Z : 0.0,
			Item->IsSimulatingPhysics() && !Item->RigidBodyIsAwake() ? 1 : 0);
	}
}

void FFreqForkliftHandoff::LogReleaseTrace() const
{
	const UStaticMeshComponent* Pallet = GetPalletBody();
	if (!Pallet) return;
	const FTransform PalletXf = Pallet->GetComponentTransform();
	double MaxCargoV = 0.0, MaxAboveDeck = -1.0e9;
	for (const auto& Weak : ActiveStock().GetCargoBodies())
	{
		const UStaticMeshComponent* Item = Weak.Get();
		if (!Item) continue;
		const FBox B = Item->Bounds.GetBox();
		MaxCargoV = FMath::Max(MaxCargoV, static_cast<double>(Item->GetPhysicsLinearVelocity().Size()));
		MaxAboveDeck = FMath::Max(MaxAboveDeck, PalletXf.InverseTransformPosition(FVector(B.GetCenter().X, B.GetCenter().Y, B.Min.Z)).Z - FFreqPalletStock::DeckTopCm);
	}
	// deck_to_blade is the air between the deck underside and the blade top: negative means the blade is
	// pressed into the deck by that much, positive that it has let go.
	UE_LOG(LogTemp, Display, TEXT("FREQ release trace: %s t=%.3f pallet_bottom=%.4f pallet_v=%.1f cargo_v_max=%.1f cargo_above_deck_max=%.2f deck_to_blade=%.4f fork_top=%.4f"),
		*Layout.NamePrefix, StageSeconds, PalletBottomZ(), Pallet->GetPhysicsLinearVelocity().Size(), MaxCargoV, MaxAboveDeck,
		PalletBottomZ() + DeckUnderside - ForkTopZ(), ForkTopZ());
}

void FFreqForkliftHandoff::Destroy()
{
	Stock.Destroy();
	for (FFreqPalletStock& Queued : SideStock) Queued.Destroy();
	SideStock.Reset();
	for (FFreqPalletStock& Queued : YardStock) Queued.Destroy();
	YardStock.Reset();
	auto Remove = [this](TWeakObjectPtr<UStaticMeshComponent>& Component)
	{
		if (Component.IsValid())
		{
			if (OwnerActor.IsValid()) OwnerActor->RemoveInstanceComponent(Component.Get());
			Component->DestroyComponent();
		}
		Component.Reset();
	};
	if (Layout.bYardShuttle)
	{
		// The active pointers alias entries of the queue arrays; remove each rail once.
		SupportPort.Reset(); SupportStarboard.Reset();
		ReceivingPort.Reset(); ReceivingStarboard.Reset(); ReceivingCenter.Reset();
	}
	Remove(SupportPort); Remove(SupportStarboard);
	Remove(ReceivingPort); Remove(ReceivingStarboard); Remove(ReceivingCenter);
	for (TWeakObjectPtr<UStaticMeshComponent>& Rail : SideRails) Remove(Rail);
	SideRails.Reset();
	bSideFrame = false;
	for (TWeakObjectPtr<UStaticMeshComponent>& Rail : YardSourceRails) Remove(Rail);
	for (TWeakObjectPtr<UStaticMeshComponent>& Rail : YardSlotRails) Remove(Rail);
	YardSourceRails.Reset();
	YardSlotRails.Reset();
	PalletIndex = DeliveredCount = 0;
	RecordedPalletWeightsKg.Reset();
	LastRecordedPalletIndex = INDEX_NONE;
	bInLaneFrame = false;
	YieldSeconds = StageYieldSeconds = 0.0;
	YieldReason.Reset();
	Machine.Destroy();
	GripMaterial.Reset();
	OwnerActor.Reset();
	bWheelGeometryReady = false;
	Stage = EStage::Create;
	RootUCm = SettleSeconds = StageSeconds = 0.0;
	CarryUnstableSeconds = CargoUnsupportedSeconds = CarryBearingLostSeconds = 0.0;
	DriveSpeedNowCmPerSec = DriveDirection = 0.0;
	MeasuredDriveSpeedCmPerSec = 0.0;
}
