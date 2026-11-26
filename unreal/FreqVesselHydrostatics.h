// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"

class UStaticMesh;

/** All geometry is in the imported mesh's native centimetres. No actor or world mutation. */
struct FFreqHydroConvexCell
{
	/** Unit outward normals: dot(N, P) <= W is inside. */
	TArray<FPlane> Planes;
	TArray<FVector> Vertices;
};

struct FFreqVesselDraftStation
{
	FName Name;
	FVector KeelReferenceLocalCm = FVector::ZeroVector;
	FVector MarkBottomLocalCm = FVector::ZeroVector;
	FVector MarkTopLocalCm = FVector::ZeroVector;
};

struct FFreqVesselHydrostaticsGeometry
{
	/** Raw plating forms separate solids with construction seams, not a sealed hull cavity. */
	bool bRawHullWatertight = false;
	bool bAnalyticalEnvelopeValid = false;
	bool bDraftStationsValid = false;
	bool bHoldVolumeValid = false;
	bool bStructureMassGeometryValid = false;
	FString Source;
	FString Method;
	FString RawHullFailure;
	FString HullFailure;
	FString StationFailure;
	FString HoldFailure;
	FString StructureFailure;
	FString StructureMethod;
	/** Diagnostic literal union of the oversized rendered structural solids; never displacement or modeled steel mass. */
	double RawStructureSolidVolumeM3 = 0.0;
	/** Material volume of the explicitly configured thin-plate/shell interpretation. */
	double StructureVolumeM3 = 0.0;
	FVector StructureCenterOfMassLocalCm = FVector::ZeroVector;
	double StructurePlateGaugeCm = 0.0;
	/** Only measured adjoining plate seams may be bridged; this is reported, never hidden. */
	double MaximumBridgedSeamCm = 0.0;
	double DeckLocalZCm = 0.0;
	double UsableHoldVolumeM3 = 0.0;
	/** Capacity is limited to the measured weather-deck opening, excluding coaming headroom. */
	double HoldCapacityTopLocalZCm = 0.0;
	/** Disjoint convex pieces enclose hull air/structure, not just material steel volume. */
	TArray<FFreqHydroConvexCell> DisplacementCells;
	TArray<FFreqHydroConvexCell> UsableHoldCells;
	/** Forward port, forward starboard, middle port/starboard, aft port/starboard. */
	TArray<FFreqVesselDraftStation> DraftStations;
};

struct FFreqVesselHydrostaticResult
{
	bool bValid = false;
	FString Failure;
	double DisplacedVolumeM3 = 0.0;
	FVector CenterOfBuoyancyWorldCm = FVector::ZeroVector;
	double WaterplaneAreaM2 = 0.0;
	FVector CenterOfFlotationWorldCm = FVector::ZeroVector;
	/** Integral of longitudinal coordinate squared about flotation center (pitch stiffness). */
	double WaterplaneLongitudinalSecondMomentM4 = 0.0;
	/** Integral of transverse coordinate squared about flotation center (roll stiffness). */
	double WaterplaneTransverseSecondMomentM4 = 0.0;
	double WaterplaneProductMomentM4 = 0.0;
};

struct FFreqVesselDraftReading
{
	FName Name;
	bool bValid = false;
	bool bWithinAuthoredMarks = false;
	FString Failure;
	FVector KeelReferenceWorldCm = FVector::ZeroVector;
	FVector WaterlineAtMarkWorldCm = FVector::ZeroVector;
	/** Vertical water-to-keel-reference separation, not a LiDAR return or invented measurement. */
	double DraftCm = 0.0;
};

namespace FreqVesselHydrostatics
{
	/**
	 * Read-only adapter for the imported v3 hopper and its existing runtime hulls. Derives geometry
	 * from source triangles, checks the authored component and mark layout,
	 * reports raw plate seams, and independently validates stations/hold volume.
	 * Uses source triangles or an explicitly CPU-readable runtime mesh. The
	 * optional replacement floor must be measured from the existing source
	 * floor component, expressed in hull mesh coordinates. Never inferred.
	 * A separately configured plate gauge derives a simplified dry structure
	 * from actual plate mid-surfaces and hollow rake shells. It never changes
	 * the mesh, enclosed displacement, density, ballast or a target draft.
	 */
	FREQUENCY_API FFreqVesselHydrostaticsGeometry BuildImportedHopper(
		UStaticMesh* Mesh,
		const TOptional<FBox>& ReplacementFloorBoundsLocalCm = TOptional<FBox>(),
		double ModeledStructurePlateGaugeCm = 2.0);

	/** Flat world water plane; accepts rigid pose and unit scale only. No mass assumptions. */
	FREQUENCY_API FFreqVesselHydrostaticResult Evaluate(
		const FFreqVesselHydrostaticsGeometry& Geometry,
		const FTransform& MeshToWorld,
		double WaterSurfaceZCm);

	/** Geometric reference readings. Caller must separately associate genuine sensor observations. */
	FREQUENCY_API TArray<FFreqVesselDraftReading> ReadDraftStations(
		const FFreqVesselHydrostaticsGeometry& Geometry,
		const FTransform& MeshToWorld,
		double WaterSurfaceZCm);

	/** Subtract measured runtime dividers/supports once; supplied cells must use mesh-local cm. */
	FREQUENCY_API bool ExcludeHoldObstructions(
		FFreqVesselHydrostaticsGeometry& Geometry,
		const TArray<FFreqHydroConvexCell>& MeasuredObstructions);

	/** Pure geometry primitives used by the adapter and independent analytical-case checks. */
	FREQUENCY_API bool BuildConvexCell(const TArray<FPlane>& OutwardPlanes, FFreqHydroConvexCell& OutCell);
	FREQUENCY_API double VolumeCm3(const FFreqHydroConvexCell& Cell, FVector* OutCentroidCm = nullptr);
}
