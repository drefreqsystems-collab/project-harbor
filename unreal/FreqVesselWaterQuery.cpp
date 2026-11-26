#include "FreqVesselWaterQuery.h"

#include "Engine/World.h"
#include "EngineUtils.h"
#include "WaterBodyOceanActor.h"
#include "WaterBodyComponent.h"
#include "WaterBodyTypes.h"
#include "WaterZoneActor.h"

FFreqVesselWaterSample FreqVesselWaterQuery::Sample(const UWorld* World, const FVector& WorldLocation)
{
	FFreqVesselWaterSample Result;
	if (!World || WorldLocation.ContainsNaN())
	{
		Result.Failure = TEXT("A live world and finite water-sampling position are required.");
		return Result;
	}
	// Verified existing WaterReset objects. The legacy basin is geographically
	// separate and its closest-point query is not water beneath these barges.
	AWaterBodyOcean* Ocean = nullptr;
	for (TActorIterator<AWaterBodyOcean> It(const_cast<UWorld*>(World)); It; ++It)
	{
		if (It->GetFName() != FName(TEXT("WaterBodyOcean_1"))) continue;
		if (Ocean) { Result.Failure = TEXT("The configured harbor ocean is ambiguous."); return Result; }
		Ocean = *It;
	}
	UWaterBodyComponent* Component = Ocean ? Ocean->GetWaterBodyComponent() : nullptr;
	AWaterZone* Zone = Component ? Component->GetWaterZone() : nullptr;
	if (!Ocean || Ocean->IsHidden() || !Component || !Component->IsRegistered()
		|| !Component->IsVisible() || Component->bHiddenInGame || !Zone || Zone->IsHidden()
		|| Zone->GetFName() != FName(TEXT("WaterZone_2")))
	{
		Result.Failure = TEXT("The configured harbor ocean and its rendering zone are unavailable.");
		return Result;
	}
	Result.BodyPath = Ocean->GetPathName();
	if (!Component->Bounds.GetBox().IsInsideOrOnXY(WorldLocation))
	{
		Result.Failure = TEXT("The sampling position is outside the configured harbor ocean.");
		return Result;
	}
	const auto Query = Component->TryQueryWaterInfoClosestToWorldLocation(WorldLocation,
		EWaterBodyQueryFlags::ComputeLocation | EWaterBodyQueryFlags::IncludeWaves);
	if (!Query.HasValue())
	{
		Result.Failure = Query.GetError() == EWaterBodyQueryError::NullWaterSplineMetadata
			? TEXT("The harbor ocean's water metadata is unavailable.")
			: TEXT("The harbor ocean is not ready for a water query.");
		return Result;
	}
	if (Query.GetValue().IsInExclusionVolume())
	{
		Result.Failure = TEXT("The water-sampling position is inside an ocean exclusion volume.");
		return Result;
	}
	Result.ReferencePlaneZCm = Query.GetValue().GetWaterPlaneLocation().Z;
	Result.InstantaneousSurfaceZCm = Query.GetValue().GetWaterSurfaceLocation().Z;
	Result.WaveHeightCm = Result.InstantaneousSurfaceZCm - Result.ReferencePlaneZCm;
	Result.SampledAt = FDateTime::UtcNow();
	Result.bValid = FMath::IsFinite(Result.ReferencePlaneZCm)
		&& FMath::IsFinite(Result.InstantaneousSurfaceZCm) && FMath::IsFinite(Result.WaveHeightCm);
	if (!Result.bValid) Result.Failure = TEXT("The harbor ocean returned a non-finite water height.");
	return Result;
}
