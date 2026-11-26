// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"

/**
 * SC1 full-scoop logic, free of engine objects so it can be checked with real geometry: seating original parcels in the
 * closed bowl, measuring how full the bowl is against a reference packed from the actual cargo, qualifying a load
 * before lift, reconciling a delivery member by member, and counting each transfer at most once.
 *
 * Claw frame: U across the jaws, V along the hinge axis, Z up; heights are relative to the jaw hinge axis (cm).
 */
namespace FreqSC1Load
{
	/** One original parcel's collision hull in its own component frame (cm). */
	struct FParcelShape
	{
		TArray<FVector> HullPoints;    // complete cooked hull, including tilt when transformed
		TArray<FVector2D> Footprint;   // convex outline of the hull projected on local XY, counter-clockwise
		double MinZ = 0.0;             // local Z of the hull's lowest point
		double MaxZ = 0.0;             // local Z of the hull's highest point
		double SolidCm3 = 0.0;         // hull volume
		double Height() const { return MaxZ - MinZ; }
		double FootprintArea() const;
		/** Convex hull of the projected points (counter-clockwise); false if degenerate. */
		static bool FromHullPoints(const TArray<FVector>& LocalPoints, double SolidCm3, FParcelShape& Out);
	};

	/** The closed bowl's usable cavity, from the jaw geometry (shell inner face at 260 cm about the hinge). */
	struct FBowl
	{
		double EndPlateBevelU = 0.0; // actual leading-edge bevel; zero for the unchanged capacity reference
        double CuttingFaceHalfU = 0.0; // measured blade/curved-shell junction; zero preserves the original reference
        double CuttingTipDrop = 283.0;
		double CollisionPanelDegrees = 0.0; // zero for the analytical capacity reference, 4 for the real jaw boxes
		double Radius = 255.0;         // 5 cm inside the jaw collision's inner face
		double HalfV = 158.0;          // 4 cm inside the end plates
		double WorkingRimTop = 20.0;   // fullness datum below the visible +27 cm rim
		double HeapClearanceTop = 0.0; // actual head underside, only for physical containment; never changes the fill datum
		double EndPlateOuterHalfV = 0.0; // above the sloping end-plate edge, a supported heap stays inside the outer jaw footprint
		double Cell = 10.0;            // height-map resolution
		int32 Yaws = 12;               // parcel headings tried, over a full turn
		double RimDepth = 60.0;        // a column counts as filled to the rim when its surface is within this of the working rim
		// parts inside the cavity with no collision that a seated parcel must avoid
		double PinHalfU = 15.0, PinHalfZ = 13.0;                          // main hinge pin along the hinge axis
		double LugHalfU = 40.0, LugV0 = 138.0, LugDepth = 34.0;           // hinge lugs at both ends
		double HeadHalfU = 66.0, HeadHalfV = 152.0, HeadUnderside = 58.0; // head block above the load
		double FloorZ(double U) const;       // bowl surface under column U (relative to the hinge)
		double CavityCm3() const;            // usable volume up to the working rim
	};

	struct FSeat
	{
		int32 Index = INDEX_NONE;      // into the shape array
		double U = 0.0, V = 0.0;       // component origin in the claw frame
		double Base = 0.0, Top = 0.0;  // hull bottom and top relative to the hinge
		double YawDeg = 0.0;           // component yaw relative to the claw
		TArray<FVector2D> Outline;     // footprint in the claw frame
	};

	struct FFill
	{
		int32 Requested = 0;
		int32 Seated = 0;
		double SolidM3 = 0.0;
		double CavityM3 = 0.0;
		double BulkFill = 0.0;         // volume under the load surface / cavity volume (to the working rim)
		double RimCover = 0.0;         // share of the opening whose load surface is within RimDepth of the working rim
		double LowerOccupancy = 0.0, MiddleOccupancy = 0.0, UpperOccupancy = 0.0;
		double MeanBelowRimCm = 0.0;   // mean depth of the load surface below the working rim
		FString ToString() const;
	};

	/** Deterministic packing order used only for the independent capacity reference: tallest first, then largest footprint. */
	void PackingOrder(const TArray<FParcelShape>& Shapes, TArray<int32>& OutOrder);

	/** Seats the parcels in order: each rests on the highest point under its footprint, at the lowest base found over
	 *  positions and headings, inside the cavity and clear of the pin, lugs and head. With bAllRequired a parcel that
	 *  cannot be seated fails the pack; otherwise it is skipped (used for the reference capacity). */
	bool PackBowl(const FBowl& Bowl, const TArray<FParcelShape>& Shapes, const TArray<int32>& Order, bool bAllRequired,
		TArray<FSeat>& OutSeats, FFill& OutFill);

	/** The full-scoop reference: the actual bowl packed with the actual cargo, and the thresholds derived from it. */
	struct FFullScoopReference
	{
		FFill Reference;
		// A full grab of lump cargo: every reached parcel seated and at least these fractions of the bowl's packed
		// capacity (a clamshell's usual fill factor in lumps is 0.8 to 1.0; a live bite cannot choose its parcels the way
		// the reference packing does, which costs it 10 to 15 % of packing efficiency).
		double BulkFraction = 0.82, SolidFraction = 0.80, RimFraction = 0.62;
		double MinBulkFill() const { return Reference.BulkFill * BulkFraction; }
		double MinSolidM3() const { return Reference.SolidM3 * SolidFraction; }
		double MinRimCover() const { return Reference.RimCover * RimFraction; }
		bool IsValid() const { return Reference.Seated > 0 && Reference.CavityM3 > 0.0; }
		FString ToString() const;
	};
	bool Qualifies(const FFullScoopReference& Ref, const FFill& Fill, FString* OutWhy = nullptr);

	/** Observed original hull at its current transform. Never a desired placement. */
	struct FObservedHull
	{
		TArray<FVector> Points;
		double SolidCm3 = 0.0;
	};
	bool HullInsideBowl(const FBowl& PhysicalBowl, const FObservedHull& Hull);
	/** Integrates convex-hull vertical intervals; voids under a top layer remain empty. */
	FFill MeasureObservedLoad(const FBowl& Bowl, const TArray<FObservedHull>& Hulls);
	/** The supporting planes (n.p <= w) of a convex point set, exactly as MeasureObservedLoad builds them. */
	void HullPlanes(const TArray<FVector>& Points, TArray<FPlane>& OutPlanes);
	/** A convex solid already reduced to its planes and box, in the bowl frame. */
	struct FObservedSolid
	{
		TArray<FPlane> Planes;
		FBox Box = FBox(ForceInit);
		double SolidCm3 = 0.0;
	};
	/** MeasureObservedLoad on solids whose planes are known; Requested counts every hull offered, Solids only the seated
	 *  ones (four or more planes). Used where the same rigid hulls are measured many times, e.g. supply estimates. */
	FFill MeasureObservedSolids(const FBowl& Bowl, const TArray<FObservedSolid>& Solids, int32 Requested);
	bool QualifiesObserved(const FFullScoopReference& Ref, const FFill& Fill, FString* OutWhy = nullptr);
    /** Target-selection preference only. It never acquires, qualifies, retains or counts a live load. */
    bool PreferEstimatedSourceSupply(const FFullScoopReference& Ref, const FFill& Candidate, double CandidateTieScore,
        const FFill& Current, double CurrentTieScore);

	/** Delivery state of one captured member, observed after the discharge has settled. */
	struct FMemberState
	{
		FName Id;
		bool bFound = false;           // the original body still exists
		bool bStillCarried = false;    // still attached to the claw
		bool bInsideHold = false;      // inside the receiving hold (not on a coaming, deck or in the water)
		bool bResting = false;         // at rest (supported) through the observation interval
		double CapturedMassKg = 0.0;
		double MassKg = 0.0;
	};
	enum class EDelivery : uint8 { Complete, Empty, MemberLost, StillCarried, OutsideHold, NotResting, MassMismatch };
	const TCHAR* DeliveryName(EDelivery D);
	EDelivery ReconcileDelivery(const TArray<FName>& Captured, const TArray<FMemberState>& Observed, FString* OutWhy = nullptr);

	/** Twelve distinct transfers, each counted at most once and only when full and completely delivered. */
	class FCommitLedger
	{
	public:
		explicit FCommitLedger(int32 InRequired = 12) : Required(InRequired) {}
		bool Commit(FName TransferId, bool bQualifiedFull, EDelivery Delivery);
		bool Contains(FName TransferId) const { return Done.Contains(TransferId); }
		int32 Count() const { return Done.Num(); }
		bool IsComplete() const { return Done.Num() >= Required; }
		void Reset() { Done.Reset(); }
	private:
		int32 Required = 12;
		TSet<FName> Done;
	};
}
