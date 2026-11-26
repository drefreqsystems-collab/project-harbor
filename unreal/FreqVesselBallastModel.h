// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"
#include "FreqVesselHydrostatics.h"

/** Explicit measured/configured simulation weight. Zero is valid only when supplied. */
struct FFreqVesselWeightInput
{
	TOptional<double> MassTonnes;
	TOptional<FVector> CenterOfMassLocalCm;
	FString Source;
};

/**
 * Measured rectangular tank interior in hull mesh-local cm. Capacity may be
 * less than geometric cavity volume (a stated operating fill limit).
 * GeometryCenterLocalCm is the supplied interior centroid, NOT a fixed liquid
 * CG. The solver clips the actual cavity at a horizontal internal water plane
 * to find its liquid CG at each candidate hull attitude. Tank structure mass
 * belongs in Lightship/OtherWeight; it is not added again here.
 */
struct FFreqVesselBallastTank
{
	TOptional<FBox> InteriorBoundsLocalCm;
	TOptional<FVector> GeometryCenterLocalCm;
	TOptional<double> CapacityM3;
	TOptional<double> ContentM3;
	TOptional<double> MaximumFlowM3PerSec;
	FString Source;
};

struct FFreqVesselBallastInput
{
	FFreqVesselWeightInput Lightship;
	FFreqVesselWeightInput OtherWeight;
	/** Only cargo actually supported by this vessel, expressed in mesh-local cm. */
	FFreqVesselWeightInput Cargo;
	FFreqVesselBallastTank Fore;
	FFreqVesselBallastTank Aft;
	TOptional<double> WaterDensityKgM3;
	TOptional<double> WaterSurfaceZCm;
	TOptional<FTransform> InitialMeshToWorld;
};

struct FFreqBallastPumpResult
{
	bool bValid = false;
	FString Failure;
	FFreqVesselBallastTank Fore;
	FFreqVesselBallastTank Aft;
	double ElapsedSeconds = 0.0;
	/** Positive is fore -> aft, negative is aft -> fore. */
	double TransferredM3 = 0.0;
	/** Signed contents change / actual elapsed time; positive enters that tank. */
	double ForeFlowM3PerSec = 0.0;
	double AftFlowM3PerSec = 0.0;
	bool bLimitedByCapacityOrContent = false;
	bool bLimitedByFlow = false;
};

struct FFreqBallastExternalExchangeResult
{
	bool bValid = false;
	FString Failure;
	FFreqVesselBallastTank Tank;
	double ElapsedSeconds = 0.0;
	/** Positive enters from the environment; negative leaves this vessel. */
	double ExchangedM3 = 0.0;
	double ActualFlowM3PerSec = 0.0;
};

enum class EFreqVesselEquilibriumStatus : uint8
{
	InvalidInput, NoSolution, NotConverged, UnstableEquilibrium, Converged
};

/** Numerical search limits/tolerances, not authored draft targets or runtime damping. */
struct FFreqVesselEquilibriumOptions
{
	int32 MaximumIterations = 32;
	int32 MaximumHeaveIterations = 64;
	int32 MaximumTankFillIterations = 64;
	double MassToleranceTonnes = 0.001;
	double HorizontalCGToleranceCm = 0.1;
	double AttitudeProbeDegrees = 0.05;
	double MaximumAttitudeDegrees = 20.0;
	double MaximumAttitudeStepDegrees = 3.0;
	double MinimumDeckClearanceCm = 0.05;
};

struct FFreqVesselEquilibriumResult
{
	bool bValid = false;
	EFreqVesselEquilibriumStatus Status = EFreqVesselEquilibriumStatus::InvalidInput;
	FString Failure;
	int32 Iterations = 0;
	/** Output only. Caller owns smooth physical motion; no actor is touched. */
	FTransform MeshToWorld = FTransform::Identity;
	FFreqVesselHydrostaticResult Hydrostatics;
	double TotalMassTonnes = 0.0;
	double BallastMassTonnes = 0.0;
	FVector CenterOfMassWorldCm = FVector::ZeroVector;
	FVector ForeWaterCenterOfMassLocalCm = FVector::ZeroVector;
	FVector AftWaterCenterOfMassLocalCm = FVector::ZeroVector;
	double BuoyantMassResidualTonnes = 0.0;
	/** World horizontal CB-CG, in cm; zero means roll/pitch torque balance. */
	FVector HorizontalCenterResidualCm = FVector::ZeroVector;
	/** About total CG; gravity adds no moment there. Physical N*m, world XYZ. */
	FVector BuoyancyTorqueNm = FVector::ZeroVector;
	/** Axis-angle convention: yaw * Q(local +Y,pitch) * Q(local +X,roll). */
	double RollDegrees = 0.0;
	double PitchDegrees = 0.0;
};

namespace FreqVesselBallastModel
{
	/** Conserves total contents exactly; only requested transfer and supplied pump limits apply. */
	FREQUENCY_API FFreqBallastPumpResult TransferBetweenTanks(
		const FFreqVesselBallastTank& Fore, const FFreqVesselBallastTank& Aft,
		double RequestedForeToAftM3PerSec, double ElapsedSeconds);

	/** Separate explicit fill/drain action. Never called implicitly by transfer or equilibrium. */
	FREQUENCY_API FFreqBallastExternalExchangeResult ExchangeWithEnvironment(
		const FFreqVesselBallastTank& Tank, double RequestedInflowM3PerSec, double ElapsedSeconds);

	/**
	 * Solve vertical buoyancy and roll/pitch moment balance against the actual
	 * displacement envelope, including freely moving water in supplied tank
	 * cavities. X/Y and yaw remain fixed; heave and attitude are search outputs.
	 * Requires every weight/CG, tank property, water property and unit-scale pose.
	 * Missing data, deck immersion, unstable equilibrium and bounded failure are
	 * explicit results. This is an ideal static simulation model, not field calibration.
	 */
	FREQUENCY_API FFreqVesselEquilibriumResult Solve(
		const FFreqVesselHydrostaticsGeometry& Geometry, const FFreqVesselBallastInput& Input,
		const FFreqVesselEquilibriumOptions& Options = FFreqVesselEquilibriumOptions());
}
