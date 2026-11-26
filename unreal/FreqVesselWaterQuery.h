#pragma once

#include "CoreMinimal.h"

class UWorld;

struct FFreqVesselWaterSample
{
	bool bValid = false;
	FString Failure;
	FString BodyPath;
	double ReferencePlaneZCm = 0.0;
	double InstantaneousSurfaceZCm = 0.0;
	double WaveHeightCm = 0.0;
	FDateTime SampledAt;
};

namespace FreqVesselWaterQuery
{
	/** Reads WaterReset's existing ocean/zone pair. Does not change or spawn water.
	 * The native reference plane is the quasi-static hydrostatic datum. The
	 * instantaneous wave surface remains a separate measured simulation value.
	 */
	FREQUENCY_API FFreqVesselWaterSample Sample(const UWorld* World, const FVector& WorldLocation);
}
