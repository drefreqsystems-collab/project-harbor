// Copyright FREQ Systems. All Rights Reserved.
#include "FreqVesselBallastModel.h"

namespace
{
	constexpr double KgPerTonne = 1000.0;
	constexpr double Cm3PerM3 = 1.e6;
	constexpr double GravityMPerSec2 = 9.80665;
	constexpr double GeometryToleranceCm = 0.02;

	bool FiniteVector(const FVector& V)
	{
		return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z);
	}

	bool ValidTank(const FFreqVesselBallastTank& Tank, FString& Failure)
	{
		if (!Tank.InteriorBoundsLocalCm.IsSet() || !Tank.GeometryCenterLocalCm.IsSet()
			|| !Tank.CapacityM3.IsSet() || !Tank.ContentM3.IsSet() || !Tank.MaximumFlowM3PerSec.IsSet()
			|| Tank.Source.TrimStartAndEnd().IsEmpty())
		{
			Failure = TEXT("Tank geometry, geometry CG, capacity, contents, flow limit and provenance must all be supplied."); return false;
		}
		const FBox& B = Tank.InteriorBoundsLocalCm.GetValue();
		const FVector Size = B.GetSize();
		const double CavityVolumeM3 = Size.X * Size.Y * Size.Z / Cm3PerM3;
		const double Capacity = Tank.CapacityM3.GetValue(), Content = Tank.ContentM3.GetValue();
		const double Flow = Tank.MaximumFlowM3PerSec.GetValue();
		if (!B.IsValid || !FiniteVector(B.Min) || !FiniteVector(B.Max) || Size.GetMin() <= 0.0
			|| !FiniteVector(Tank.GeometryCenterLocalCm.GetValue())
			|| !B.GetCenter().Equals(Tank.GeometryCenterLocalCm.GetValue(), GeometryToleranceCm)
			|| !FMath::IsFinite(CavityVolumeM3) || CavityVolumeM3 <= 0.0
			|| !FMath::IsFinite(Capacity) || Capacity <= 0.0 || Capacity > CavityVolumeM3 + 1.e-9
			|| !FMath::IsFinite(Content) || Content < 0.0 || Content > Capacity
			|| !FMath::IsFinite(Flow) || Flow < 0.0)
		{
			Failure = TEXT("Tank bounds/centroid, capacity, contents or flow limit contradict the supplied rectangular cavity."); return false;
		}
		return true;
	}

	bool ValidWeight(const FFreqVesselWeightInput& Weight, FString& Failure)
	{
		if (!Weight.MassTonnes.IsSet() || !Weight.CenterOfMassLocalCm.IsSet() || Weight.Source.TrimStartAndEnd().IsEmpty()
			|| !FMath::IsFinite(Weight.MassTonnes.GetValue()) || Weight.MassTonnes.GetValue() < 0.0
			|| !FiniteVector(Weight.CenterOfMassLocalCm.GetValue()))
		{
			Failure = TEXT("Every lightship, other-weight and supported-cargo input needs an explicit nonnegative mass, finite CG and provenance."); return false;
		}
		return true;
	}

	TArray<FVector> Corners(const FBox& B)
	{
		TArray<FVector> Result;
		for (int32 I = 0; I < 8; ++I)
			Result.Add(FVector((I & 1) ? B.Max.X : B.Min.X, (I & 2) ? B.Max.Y : B.Min.Y, (I & 4) ? B.Max.Z : B.Min.Z));
		return Result;
	}

	TArray<FPlane> BoxPlanes(const FBox& B)
	{
		return {FPlane(1, 0, 0, B.Max.X), FPlane(-1, 0, 0, -B.Min.X),
			FPlane(0, 1, 0, B.Max.Y), FPlane(0, -1, 0, -B.Min.Y),
			FPlane(0, 0, 1, B.Max.Z), FPlane(0, 0, -1, -B.Min.Z)};
	}

	/** A tank's own horizontal free surface follows its actual volume, not the exterior waterline. */
	bool LiquidCenter(const FFreqVesselBallastTank& Tank, const FQuat& Rotation, int32 MaximumIterations,
		FVector& CenterLocalCm, FString& Failure)
	{
		const FBox& B = Tank.InteriorBoundsLocalCm.GetValue();
		const double TargetCm3 = Tank.ContentM3.GetValue() * Cm3PerM3;
		CenterLocalCm = Tank.GeometryCenterLocalCm.GetValue();
		// Empty water has no mass or physical CG. Keep the explicitly measured cavity
		// centroid as a reporting reference only; it contributes exactly zero moment.
		if (TargetCm3 == 0.0) return true;
		const FVector Size = B.GetSize();
		const double FullCm3 = Size.X * Size.Y * Size.Z;
		if (FMath::Abs(TargetCm3 - FullCm3) <= 1.e-6) return true;
		const FVector Normal = Rotation.UnrotateVector(FVector::UpVector);
		double Low = TNumericLimits<double>::Max(), High = -TNumericLimits<double>::Max();
		for (const FVector& Point : Corners(B))
		{
			const double H = FVector::DotProduct(Normal, Point); Low = FMath::Min(Low, H); High = FMath::Max(High, H);
		}
		const TArray<FPlane> CavityPlanes = BoxPlanes(B);
		const double VolumeToleranceCm3 = FMath::Max(0.01, TargetCm3 * 1.e-10);
		for (int32 I = 0; I < MaximumIterations; ++I)
		{
			const double H = (Low + High) * 0.5;
			TArray<FPlane> Planes = CavityPlanes; Planes.Add(FPlane(Normal, H));
			FFreqHydroConvexCell Liquid;
			double Volume = 0.0; FVector Center = CenterLocalCm;
			if (FreqVesselHydrostatics::BuildConvexCell(Planes, Liquid)) Volume = FreqVesselHydrostatics::VolumeCm3(Liquid, &Center);
			if (!FMath::IsFinite(Volume) || !FiniteVector(Center)) break;
			if (Volume > 0.0 && FMath::Abs(Volume - TargetCm3) <= VolumeToleranceCm3) { CenterLocalCm = Center; return true; }
			if (Volume < TargetCm3) Low = H; else High = H;
		}
		Failure = TEXT("Tank liquid volume/CG did not converge inside the measured cavity."); return false;
	}

	struct FSearchContext
	{
		const FFreqVesselHydrostaticsGeometry& Geometry;
		const FFreqVesselBallastInput& Input;
		const FFreqVesselEquilibriumOptions& Options;
		FQuat Yaw;
		FVector FixedLocation;
		double TotalMassTonnes = 0.0;
		double BallastMassTonnes = 0.0;
	};

	struct FState
	{
		FTransform Pose = FTransform::Identity;
		FFreqVesselHydrostaticResult Hydro;
		FVector CG = FVector::ZeroVector;
		FVector ForeCG = FVector::ZeroVector;
		FVector AftCG = FVector::ZeroVector;
		FVector TorqueNm = FVector::ZeroVector;
		double Lever[2] = {0.0, 0.0};
		double MassResidual = 0.0;
	};

	/** Heave is bracketed by the actual keel/deck vertices, never a prescribed draft. */
	bool EvaluateState(const FSearchContext& C, double Roll, double Pitch, FState& State, FString& Failure)
	{
		const FQuat Rotation = C.Yaw * FQuat(FVector::RightVector, Pitch) * FQuat(FVector::ForwardVector, Roll);
		double Lowest = TNumericLimits<double>::Max(), LowestDeck = TNumericLimits<double>::Max();
		bool bFoundDeck = false;
		for (const FFreqHydroConvexCell& Cell : C.Geometry.DisplacementCells)
			for (const FVector& Point : Cell.Vertices)
			{
				const double Z = Rotation.RotateVector(Point).Z; Lowest = FMath::Min(Lowest, Z);
				if (FMath::IsNearlyEqual(Point.Z, C.Geometry.DeckLocalZCm, GeometryToleranceCm))
				{
					LowestDeck = FMath::Min(LowestDeck, Z); bFoundDeck = true;
				}
			}
		if (!bFoundDeck || !FMath::IsFinite(Lowest) || LowestDeck <= Lowest)
		{
			Failure = TEXT("The measured envelope has no usable keel-to-weather-deck heave bracket."); return false;
		}
		const double Water = C.Input.WaterSurfaceZCm.GetValue();
		double Low = Water - LowestDeck + C.Options.MinimumDeckClearanceCm;
		double High = Water - Lowest + C.Options.MinimumDeckClearanceCm;
		const auto AtHeight = [&](double Height)
		{
			FVector Location = C.FixedLocation; Location.Z = Height;
			State.Pose = FTransform(Rotation, Location, FVector::OneVector);
			State.Hydro = FreqVesselHydrostatics::Evaluate(C.Geometry, State.Pose, Water);
			return State.Hydro.bValid;
		};
		if (!AtHeight(Low)) { Failure = State.Hydro.Failure; return false; }
		const double DensityTonnesM3 = C.Input.WaterDensityKgM3.GetValue() / KgPerTonne;
		if (State.Hydro.DisplacedVolumeM3 * DensityTonnesM3 < C.TotalMassTonnes - C.Options.MassToleranceTonnes)
		{
			Failure = TEXT("Required mass exceeds buoyancy available before weather-deck immersion at this attitude."); return false;
		}
		bool bHeaveConverged = false;
		for (int32 I = 0; I < C.Options.MaximumHeaveIterations; ++I)
		{
			const double Height = (Low + High) * 0.5;
			if (!AtHeight(Height)) { Failure = State.Hydro.Failure; return false; }
			State.MassResidual = State.Hydro.DisplacedVolumeM3 * DensityTonnesM3 - C.TotalMassTonnes;
			if (FMath::Abs(State.MassResidual) <= C.Options.MassToleranceTonnes) { bHeaveConverged = true; break; }
			if (State.MassResidual > 0.0) Low = Height; else High = Height;
		}
		if (!bHeaveConverged) { Failure = TEXT("Vertical buoyancy did not converge within the bounded heave search."); return false; }
		if (!LiquidCenter(C.Input.Fore, Rotation, C.Options.MaximumTankFillIterations, State.ForeCG, Failure)
			|| !LiquidCenter(C.Input.Aft, Rotation, C.Options.MaximumTankFillIterations, State.AftCG, Failure)) return false;
		FVector MomentLocal = FVector::ZeroVector;
		for (const FFreqVesselWeightInput* Weight : {&C.Input.Lightship, &C.Input.OtherWeight, &C.Input.Cargo})
			MomentLocal += Weight->MassTonnes.GetValue() * Weight->CenterOfMassLocalCm.GetValue();
		MomentLocal += C.Input.Fore.ContentM3.GetValue() * DensityTonnesM3 * State.ForeCG;
		MomentLocal += C.Input.Aft.ContentM3.GetValue() * DensityTonnesM3 * State.AftCG;
		State.CG = State.Pose.TransformPosition(MomentLocal / C.TotalMassTonnes);
		const FVector Delta = State.Hydro.CenterOfBuoyancyWorldCm - State.CG;
		const FVector LeverWorld(Delta.Y, -Delta.X, 0.0);
		const FVector RollAxis = (C.Yaw * FQuat(FVector::RightVector, Pitch)).RotateVector(FVector::ForwardVector);
		State.Lever[0] = FVector::DotProduct(LeverWorld, RollAxis);
		State.Lever[1] = FVector::DotProduct(LeverWorld, C.Yaw.RotateVector(FVector::RightVector));
		State.TorqueNm = LeverWorld * (State.Hydro.DisplacedVolumeM3 * C.Input.WaterDensityKgM3.GetValue() * GravityMPerSec2 / 100.0);
		if (!FiniteVector(State.CG) || !FiniteVector(State.TorqueNm)) { Failure = TEXT("Combined mass/CG or buoyancy moment is nonfinite."); return false; }
		return true;
	}

	double ResidualNorm(const FState& State) { return FMath::Square(State.Lever[0]) + FMath::Square(State.Lever[1]); }

	bool Jacobian(const FSearchContext& C, double Roll, double Pitch, const FState& State, double Out[2][2], FString& Failure)
	{
		const double Probe = FMath::DegreesToRadians(C.Options.AttitudeProbeDegrees);
		const double Limit = FMath::DegreesToRadians(C.Options.MaximumAttitudeDegrees);
		for (int32 Axis = 0; Axis < 2; ++Axis)
		{
			FState Plus, Minus; FString ProbeFailure;
			const double Angle = Axis == 0 ? Roll : Pitch;
			const bool bPlus = Angle + Probe <= Limit && EvaluateState(C, Roll + (Axis == 0 ? Probe : 0.0), Pitch + (Axis == 1 ? Probe : 0.0), Plus, ProbeFailure);
			const bool bMinus = Angle - Probe >= -Limit && EvaluateState(C, Roll - (Axis == 0 ? Probe : 0.0), Pitch - (Axis == 1 ? Probe : 0.0), Minus, ProbeFailure);
			if (!bPlus && !bMinus) { Failure = TEXT("Cannot resolve attitude stiffness inside the supported dry-deck envelope: ") + ProbeFailure; return false; }
			for (int32 Row = 0; Row < 2; ++Row)
				Out[Row][Axis] = bPlus && bMinus ? (Plus.Lever[Row] - Minus.Lever[Row]) / (2.0 * Probe)
					: bPlus ? (Plus.Lever[Row] - State.Lever[Row]) / Probe : (State.Lever[Row] - Minus.Lever[Row]) / Probe;
		}
		return true;
	}

	void RetainState(FFreqVesselEquilibriumResult& Result, const FSearchContext& C, const FState& State, double Roll, double Pitch)
	{
		Result.MeshToWorld = State.Pose; Result.Hydrostatics = State.Hydro;
		Result.TotalMassTonnes = C.TotalMassTonnes; Result.BallastMassTonnes = C.BallastMassTonnes;
		Result.CenterOfMassWorldCm = State.CG; Result.ForeWaterCenterOfMassLocalCm = State.ForeCG; Result.AftWaterCenterOfMassLocalCm = State.AftCG;
		Result.BuoyantMassResidualTonnes = State.MassResidual;
		const FVector Delta = State.Hydro.CenterOfBuoyancyWorldCm - State.CG;
		Result.HorizontalCenterResidualCm = FVector(Delta.X, Delta.Y, 0.0); Result.BuoyancyTorqueNm = State.TorqueNm;
		Result.RollDegrees = FMath::RadiansToDegrees(Roll); Result.PitchDegrees = FMath::RadiansToDegrees(Pitch);
	}
}

FFreqBallastPumpResult FreqVesselBallastModel::TransferBetweenTanks(
	const FFreqVesselBallastTank& Fore, const FFreqVesselBallastTank& Aft, double RequestedForeToAftM3PerSec, double ElapsedSeconds)
{
	FFreqBallastPumpResult Result; Result.Fore = Fore; Result.Aft = Aft;
	if (!ValidTank(Fore, Result.Failure) || !ValidTank(Aft, Result.Failure)) return Result;
	if (!FMath::IsFinite(RequestedForeToAftM3PerSec) || !FMath::IsFinite(ElapsedSeconds) || ElapsedSeconds <= 0.0)
	{
		Result.Failure = TEXT("Transfer requires a finite requested flow and positive elapsed time."); return Result;
	}
	const double Limit = FMath::Min(Fore.MaximumFlowM3PerSec.GetValue(), Aft.MaximumFlowM3PerSec.GetValue());
	const double Flow = FMath::Clamp(RequestedForeToAftM3PerSec, -Limit, Limit);
	const double RequestedVolume = Flow * ElapsedSeconds;
	if (!FMath::IsFinite(RequestedVolume)) { Result.Failure = TEXT("Transfer volume overflowed."); return Result; }
	const double Minimum = -FMath::Min(Aft.ContentM3.GetValue(), Fore.CapacityM3.GetValue() - Fore.ContentM3.GetValue());
	const double Maximum = FMath::Min(Fore.ContentM3.GetValue(), Aft.CapacityM3.GetValue() - Aft.ContentM3.GetValue());
	const double Volume = FMath::Clamp(RequestedVolume, Minimum, Maximum);
	Result.Fore.ContentM3 = Fore.ContentM3.GetValue() - Volume;
	Result.Aft.ContentM3 = Aft.ContentM3.GetValue() + Volume;
	Result.ElapsedSeconds = ElapsedSeconds; Result.TransferredM3 = Volume;
	Result.ForeFlowM3PerSec = -Volume / ElapsedSeconds; Result.AftFlowM3PerSec = Volume / ElapsedSeconds;
	Result.bLimitedByFlow = Flow != RequestedForeToAftM3PerSec;
	Result.bLimitedByCapacityOrContent = Volume != RequestedVolume;
	Result.bValid = true; return Result;
}

FFreqBallastExternalExchangeResult FreqVesselBallastModel::ExchangeWithEnvironment(
	const FFreqVesselBallastTank& Tank, double RequestedInflowM3PerSec, double ElapsedSeconds)
{
	FFreqBallastExternalExchangeResult Result; Result.Tank = Tank;
	if (!ValidTank(Tank, Result.Failure)) return Result;
	if (!FMath::IsFinite(RequestedInflowM3PerSec) || !FMath::IsFinite(ElapsedSeconds) || ElapsedSeconds <= 0.0)
	{
		Result.Failure = TEXT("External water exchange requires explicit finite flow and positive elapsed time."); return Result;
	}
	const double Limit = Tank.MaximumFlowM3PerSec.GetValue();
	const double RequestedVolume = FMath::Clamp(RequestedInflowM3PerSec, -Limit, Limit) * ElapsedSeconds;
	if (!FMath::IsFinite(RequestedVolume)) { Result.Failure = TEXT("External exchange volume overflowed."); return Result; }
	Result.ExchangedM3 = FMath::Clamp(RequestedVolume, -Tank.ContentM3.GetValue(), Tank.CapacityM3.GetValue() - Tank.ContentM3.GetValue());
	Result.Tank.ContentM3 = Tank.ContentM3.GetValue() + Result.ExchangedM3;
	Result.ElapsedSeconds = ElapsedSeconds; Result.ActualFlowM3PerSec = Result.ExchangedM3 / ElapsedSeconds;
	Result.bValid = true; return Result;
}

FFreqVesselEquilibriumResult FreqVesselBallastModel::Solve(
	const FFreqVesselHydrostaticsGeometry& Geometry, const FFreqVesselBallastInput& Input, const FFreqVesselEquilibriumOptions& Options)
{
	FFreqVesselEquilibriumResult Result;
	if (!ValidWeight(Input.Lightship, Result.Failure) || !ValidWeight(Input.OtherWeight, Result.Failure) || !ValidWeight(Input.Cargo, Result.Failure)
		|| !ValidTank(Input.Fore, Result.Failure) || !ValidTank(Input.Aft, Result.Failure)) return Result;
	if (!Input.WaterDensityKgM3.IsSet() || !Input.WaterSurfaceZCm.IsSet() || !Input.InitialMeshToWorld.IsSet()
		|| !FMath::IsFinite(Input.WaterDensityKgM3.GetValue()) || Input.WaterDensityKgM3.GetValue() <= 0.0
		|| !FMath::IsFinite(Input.WaterSurfaceZCm.GetValue()))
	{
		Result.Failure = TEXT("Water density, world water height and initial mesh pose must be explicitly supplied."); return Result;
	}
	const FTransform& Initial = Input.InitialMeshToWorld.GetValue();
	if (!FiniteVector(Initial.GetTranslation()) || Initial.GetRotation().ContainsNaN() || !Initial.GetRotation().IsNormalized()
		|| !Initial.GetScale3D().Equals(FVector::OneVector, 1.e-8))
	{
		Result.Failure = TEXT("Equilibrium requires a finite rigid unit-scale mesh pose."); return Result;
	}
	if (!Geometry.bAnalyticalEnvelopeValid || Geometry.DisplacementCells.IsEmpty())
	{
		Result.Failure = Geometry.HullFailure.IsEmpty() ? TEXT("No valid measured displacement envelope.") : Geometry.HullFailure; return Result;
	}
	if (Options.MaximumIterations < 1 || Options.MaximumIterations > 1000 || Options.MaximumHeaveIterations < 1 || Options.MaximumHeaveIterations > 1000
		|| Options.MaximumTankFillIterations < 1 || Options.MaximumTankFillIterations > 1000)
	{
		Result.Failure = TEXT("Numerical iteration bounds must be finite positive bounded counts."); return Result;
	}
	for (double Value : {Options.MassToleranceTonnes, Options.HorizontalCGToleranceCm, Options.AttitudeProbeDegrees,
		Options.MaximumAttitudeDegrees, Options.MaximumAttitudeStepDegrees, Options.MinimumDeckClearanceCm})
		if (!FMath::IsFinite(Value) || Value <= 0.0) { Result.Failure = TEXT("Numerical tolerances and limits must be finite and positive."); return Result; }
	if (Options.MaximumAttitudeDegrees >= 80.0 || Options.AttitudeProbeDegrees >= Options.MaximumAttitudeDegrees)
	{
		Result.Failure = TEXT("Attitude limits must retain a supported upright hydrostatic frame."); return Result;
	}
	const FVector Forward = Initial.GetRotation().RotateVector(FVector::ForwardVector);
	const FVector Right = Initial.GetRotation().RotateVector(FVector::RightVector);
	const FVector Up = Initial.GetRotation().RotateVector(FVector::UpVector);
	const double YawRadians = FMath::Atan2(Forward.Y, Forward.X);
	double Roll = FMath::Atan2(Right.Z, Up.Z), Pitch = FMath::Atan2(-Forward.Z, FMath::Sqrt(Forward.X * Forward.X + Forward.Y * Forward.Y));
	const double Limit = FMath::DegreesToRadians(Options.MaximumAttitudeDegrees);
	if (FMath::Abs(Roll) > Limit || FMath::Abs(Pitch) > Limit) { Result.Failure = TEXT("Initial attitude is outside the declared equilibrium search bounds."); return Result; }
	FSearchContext C{Geometry, Input, Options, FQuat(FVector::UpVector, YawRadians), Initial.GetTranslation()};
	C.BallastMassTonnes = (Input.Fore.ContentM3.GetValue() + Input.Aft.ContentM3.GetValue()) * Input.WaterDensityKgM3.GetValue() / KgPerTonne;
	C.TotalMassTonnes = Input.Lightship.MassTonnes.GetValue() + Input.OtherWeight.MassTonnes.GetValue() + Input.Cargo.MassTonnes.GetValue() + C.BallastMassTonnes;
	if (!FMath::IsFinite(C.TotalMassTonnes) || C.TotalMassTonnes <= 0.0) { Result.Failure = TEXT("Combined supported mass must be positive and finite."); return Result; }
	FState State;
	if (!EvaluateState(C, Roll, Pitch, State, Result.Failure))
	{
		// One bounded level-attitude seed may recover a tilted, deck-limited initial
		// guess. This is a numerical search seed, never a commanded hull reset.
		if ((Roll == 0.0 && Pitch == 0.0) || !EvaluateState(C, 0.0, 0.0, State, Result.Failure))
		{
			Result.Status = EFreqVesselEquilibriumStatus::NoSolution; return Result;
		}
		Roll = 0.0; Pitch = 0.0;
	}
	for (int32 I = 0; I < Options.MaximumIterations; ++I)
	{
		Result.Iterations = I + 1; RetainState(Result, C, State, Roll, Pitch);
		double J[2][2];
		if (!Jacobian(C, Roll, Pitch, State, J, Result.Failure)) { Result.Status = EFreqVesselEquilibriumStatus::NotConverged; return Result; }
		if (Result.HorizontalCenterResidualCm.Size2D() <= Options.HorizontalCGToleranceCm)
		{
			// Symmetric restoring stiffness must be positive; zero torque at an
			// unstable upright pose is not accepted as a floating equilibrium.
			const double A = -J[0][0], D = -J[1][1], B = -0.5 * (J[0][1] + J[1][0]);
			const double MinimumEigenvalue = 0.5 * (A + D - FMath::Sqrt(FMath::Square(A - D) + 4.0 * B * B));
			if (!FMath::IsFinite(MinimumEigenvalue) || MinimumEigenvalue <= 1.e-6)
			{
				Result.Status = EFreqVesselEquilibriumStatus::UnstableEquilibrium;
				Result.Failure = TEXT("Zero-moment candidate has no positive restoring roll/pitch stiffness, including tank free surfaces."); return Result;
			}
			Result.Status = EFreqVesselEquilibriumStatus::Converged; Result.bValid = true; Result.Failure.Reset(); return Result;
		}
		const double Determinant = J[0][0] * J[1][1] - J[0][1] * J[1][0];
		if (!FMath::IsFinite(Determinant) || FMath::Abs(Determinant) < 1.e-10)
		{
			Result.Status = EFreqVesselEquilibriumStatus::NoSolution; Result.Failure = TEXT("Attitude moment equations are singular inside the supported envelope."); return Result;
		}
		double DRoll = (-State.Lever[0] * J[1][1] + J[0][1] * State.Lever[1]) / Determinant;
		double DPitch = (-J[0][0] * State.Lever[1] + J[1][0] * State.Lever[0]) / Determinant;
		const double MaximumStep = FMath::DegreesToRadians(Options.MaximumAttitudeStepDegrees);
		const double StepScale = FMath::Max(1.0, FMath::Max(FMath::Abs(DRoll), FMath::Abs(DPitch)) / MaximumStep);
		DRoll /= StepScale; DPitch /= StepScale;
		bool bImproved = false;
		for (int32 Trial = 0; Trial < 12; ++Trial)
		{
			const double Scale = FMath::Pow(0.5, Trial), NextRoll = Roll + DRoll * Scale, NextPitch = Pitch + DPitch * Scale;
			if (FMath::Abs(NextRoll) > Limit || FMath::Abs(NextPitch) > Limit) continue;
			FState Candidate; FString CandidateFailure;
			if (EvaluateState(C, NextRoll, NextPitch, Candidate, CandidateFailure) && ResidualNorm(Candidate) < ResidualNorm(State))
			{
				State = Candidate; Roll = NextRoll; Pitch = NextPitch; bImproved = true; break;
			}
		}
		if (!bImproved) { Result.Status = EFreqVesselEquilibriumStatus::NotConverged; Result.Failure = TEXT("Bounded attitude search cannot reduce the physical moment residual."); return Result; }
	}
	RetainState(Result, C, State, Roll, Pitch);
	Result.Status = EFreqVesselEquilibriumStatus::NotConverged; Result.Failure = TEXT("Equilibrium iteration budget exhausted with an unresolved physical moment."); return Result;
}
