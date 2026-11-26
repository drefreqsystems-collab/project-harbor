// Copyright FREQ Systems. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "FreqCargoMeasurement.h"
#include "FreqSurveyCraneLink.generated.h"

class AFrequencyHarborLoadedCargoBargeActor;
class AFrequencyHarborEmptyBargeActor;

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UFreqSurveyCraneLink : public UInterface
{
	GENERATED_BODY()
};

/**
 * Part two, step 1 (2026-11-03): what the six-phase vessel survey reads from the crane that hosts it, so the same
 * survey runs on the retired wide-grab crane and on the SC1 grain crane. Each crane answers from its own state.
 */
class FREQUENCY_API IFreqSurveyCraneLink
{
	GENERATED_BODY()
public:
	/** The crane's cargo controller stopped on a fault; the survey holds. */
	virtual bool HasCargoOperationFault() const = 0;
	/** Any crane fault, for the monitor's attention line. */
	virtual bool HasOperationFault() const = 0;
	/** Crane Position is reached: the crane waits over its first pickup for Cargo Load. */
	virtual bool IsCargoPositioned() const = 0;
	/** Cargo Load is finished: the last transfer is delivered and the crane is parked. */
	virtual bool IsCargoOperationComplete() const = 0;
	/** Every completed transfer's record is durably stored. */
	virtual bool AreCargoRecordsStored() const = 0;
	/** Prefix shared by this run's cargo records, or empty before the run starts. */
	virtual FString GetCargoSessionPrefix() const = 0;
	virtual int32 GetCompletedDeliveries() const = 0;
	/** What the crane is doing right now in plain words for the scanner; PlannedLoads above zero says "load N of M". */
	virtual FString GetCraneStepWords(int32 PlannedLoads) const { return FString(); }
	/** Physical cargo mass by custody: source, in transit, receiver. */
	virtual FFreqCargoMassMeasurement MeasureSurveyCargo(const AFrequencyHarborLoadedCargoBargeActor* Source,
		const AFrequencyHarborEmptyBargeActor* Receiver) const = 0;
	/** True when the crane's own transfer checks hold every cargo body's custody and its measurement checks that delivered
	 *  cargo stays in the receiving hold; the survey then skips its per-body sweep, which was sized for parcels. */
	virtual bool VerifiesCargoCustody() const { return false; }
	/** False keeps the source barge moored where it lies: the survey moves only the receiving hull. */
	virtual bool AllowsSourceSurveyMotion() const { return true; }
	/** The survey moved the receiving hull from Before to After; cargo the crane holds at rest in it moves with it. */
	virtual void OnReceiverHullMoved(const FTransform& Before, const FTransform& After) {}
};
