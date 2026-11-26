// Copyright FREQ Systems. All Rights Reserved.
#include "FreqServiceTruckRoute.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "CollisionQueryParams.h"
#include "CollisionShape.h"

void FFreqServiceTruckRoute::Build(const FVector2D& HomeCenter)
{
	Home = HomeCenter;
	Segments.Reset();
	bPlan = false;
	TotalDistanceCm = 0.0;
	constexpr double Radius = 1100.0;
	auto Line = [this](FVector2D A, FVector2D B, double Yaw)
	{
		const double Length = (B - A).Size();
		Segments.Add({Home + A, Home + B, Yaw, Length, false});
		TotalDistanceCm += Length;
	};
	auto Turn = [this](FVector2D Start, FVector2D Center, double Yaw)
	{
		constexpr double Length = Radius * UE_PI * 0.25;
		Segments.Add({Home + Start, Home + Center, Yaw, Length, true, -1.0});
		TotalDistanceCm += Length;
	};
	// The parked V11 forklifts occupy the lower apron. Use a 6 m departure
	// and a 45-degree, 11 m radius approach entirely above that row. After
	// survey support, backing retraces the same checked space at reduced speed.
	Line({0, 0}, {600, 0}, 0);
	Turn({600, 0}, {600, -1100}, 0);
	StationDistanceCm = TotalDistanceCm;
	TotalDistanceCm = 2.0 * StationDistanceCm;
}

void FFreqServiceTruckRoute::BuildLegs(const FVector2D& HomeCenter, double HomeYawDeg, const TArray<FLeg>& Legs)
{
	Home = HomeCenter;
	Segments.Reset();
	bPlan = false;
	TotalDistanceCm = 0.0;
	FVector2D Position = HomeCenter;
	double Yaw = HomeYawDeg;
	for (const FLeg& Leg : Legs)
	{
		const FVector2D Heading(FMath::Cos(FMath::DegreesToRadians(Yaw)), FMath::Sin(FMath::DegreesToRadians(Yaw)));
		if (Leg.LineCm > 0.0)
		{
			const FVector2D End = Position + Heading * Leg.LineCm;
			Segments.Add({Position, End, Yaw, Leg.LineCm, false, 1.0});
			TotalDistanceCm += Leg.LineCm;
			Position = End;
		}
		if (FMath::Abs(Leg.ArcDeg) > 1e-6 && Leg.RadiusCm > 0.0)
		{
			const double Sign = Leg.ArcDeg > 0.0 ? 1.0 : -1.0;
			// The turn centre lies to the left of the heading for a left turn, to the right otherwise.
			const FVector2D Left(-Heading.Y, Heading.X);
			const FVector2D Center = Position + Left * (Sign * Leg.RadiusCm);
			const double Length = Leg.RadiusCm * FMath::DegreesToRadians(FMath::Abs(Leg.ArcDeg));
			Segments.Add({Position, Center, Yaw, Length, true, Sign});
			TotalDistanceCm += Length;
			// End of the arc: rotate the radial vector by the signed angle.
			const FVector2D Radial = Position - Center;
			const double Angle = FMath::DegreesToRadians(Leg.ArcDeg);
			Position = Center + FVector2D(Radial.X * FMath::Cos(Angle) - Radial.Y * FMath::Sin(Angle),
				Radial.X * FMath::Sin(Angle) + Radial.Y * FMath::Cos(Angle));
			Yaw += Leg.ArcDeg;
		}
	}
	StationDistanceCm = TotalDistanceCm;
	TotalDistanceCm = 2.0 * StationDistanceCm;
}

void FFreqServiceTruckRoute::BuildPlan(const FVector2D& Start, double StartYawDeg, const TArray<FPlanLeg>& Legs)
{
	Home = Start;
	Segments.Reset();
	bPlan = true;
	TotalDistanceCm = 0.0;
	FVector2D Position = Start;
	double Yaw = StartYawDeg;
	for (const FPlanLeg& Leg : Legs)
	{
		const double Direction = Leg.bReverse ? -1.0 : 1.0;
		if (Leg.LineCm > 0.0)
		{
			const FVector2D Heading(FMath::Cos(FMath::DegreesToRadians(Yaw)), FMath::Sin(FMath::DegreesToRadians(Yaw)));
			const FVector2D End = Position + Heading * (Direction * Leg.LineCm);
			FSegment Segment{Position, End, Yaw, Leg.LineCm, false, 1.0};
			Segment.bReverse = Leg.bReverse;
			Segments.Add(Segment);
			TotalDistanceCm += Leg.LineCm;
			Position = End;
		}
		if (FMath::Abs(Leg.ArcDeg) > 1e-6 && Leg.RadiusCm > 0.0)
		{
			const FVector2D Heading(FMath::Cos(FMath::DegreesToRadians(Yaw)), FMath::Sin(FMath::DegreesToRadians(Yaw)));
			const FVector2D Left(-Heading.Y, Heading.X);
			const double TurnSign = Leg.ArcDeg > 0.0 ? 1.0 : -1.0;
			// Forward, the centre lies on the side the chassis turns toward. Backing with the same heading
			// change moves the truck the other way round, so the centre lies on the other side.
			const FVector2D Center = Position + Left * (TurnSign * Direction * Leg.RadiusCm);
			const double Length = Leg.RadiusCm * FMath::DegreesToRadians(FMath::Abs(Leg.ArcDeg));
			FSegment Segment{Position, Center, Yaw, Length, true, TurnSign};
			Segment.bReverse = Leg.bReverse;
			Segment.SweepDeg = Leg.ArcDeg;
			Segments.Add(Segment);
			TotalDistanceCm += Length;
			// In both cases the position turns about the centre by the chassis' own heading change.
			const FVector2D Radial = Position - Center;
			const double Angle = FMath::DegreesToRadians(Leg.ArcDeg);
			Position = Center + FVector2D(Radial.X * FMath::Cos(Angle) - Radial.Y * FMath::Sin(Angle),
				Radial.X * FMath::Sin(Angle) + Radial.Y * FMath::Cos(Angle));
			Yaw += Leg.ArcDeg;
		}
	}
	StationDistanceCm = TotalDistanceCm;
}

FFreqServiceTruckRoute::FPose FFreqServiceTruckRoute::At(double DistanceCm) const
{
	if (bPlan)
	{
		// A plan is driven once, leg by leg; nothing is retraced.
		double Along = FMath::Clamp(DistanceCm, 0.0, TotalDistanceCm);
		for (int32 Index = 0; Index < Segments.Num(); ++Index)
		{
			const FSegment& Segment = Segments[Index];
			if (Along > Segment.Length && Index + 1 < Segments.Num())
			{
				Along -= Segment.Length;
				continue;
			}
			const double Fraction = Segment.Length > 0.0 ? FMath::Clamp(Along / Segment.Length, 0.0, 1.0) : 1.0;
			if (!Segment.bArc)
			{
				return {FMath::Lerp(Segment.Start, Segment.EndOrCenter, Fraction), Segment.StartYaw, Segment.bReverse};
			}
			const double Angle = FMath::DegreesToRadians(Segment.SweepDeg * Fraction);
			const FVector2D Radial = Segment.Start - Segment.EndOrCenter;
			const FVector2D Rotated(Radial.X * FMath::Cos(Angle) - Radial.Y * FMath::Sin(Angle),
				Radial.X * FMath::Sin(Angle) + Radial.Y * FMath::Cos(Angle));
			return {Segment.EndOrCenter + Rotated, Segment.StartYaw + Segment.SweepDeg * Fraction, Segment.bReverse};
		}
		return {Home, 0.0, false};
	}
	double Remaining = FMath::Clamp(DistanceCm, 0.0, TotalDistanceCm);
	// Distance remains monotonic for job progress, but the return traverses
	// the approach backwards with the original chassis heading preserved.
	if (Remaining > StationDistanceCm) Remaining = TotalDistanceCm - Remaining;
	for (const FSegment& Segment : Segments)
	{
		if (Remaining <= Segment.Length)
		{
			if (!Segment.bArc)
			{
				return {FMath::Lerp(Segment.Start, Segment.EndOrCenter,
					Segment.Length > 0.0 ? Remaining / Segment.Length : 0.0), Segment.StartYaw};
			}
			const double Angle = Segment.ArcSign * Remaining / (Segment.Start - Segment.EndOrCenter).Size();
			const FVector2D Radial = Segment.Start - Segment.EndOrCenter;
			const FVector2D Rotated(Radial.X * FMath::Cos(Angle) - Radial.Y * FMath::Sin(Angle),
				Radial.X * FMath::Sin(Angle) + Radial.Y * FMath::Cos(Angle));
			return {Segment.EndOrCenter + Rotated, Segment.StartYaw + FMath::RadiansToDegrees(Angle)};
		}
		Remaining -= Segment.Length;
	}
	return {Home, 0.0};
}

double FFreqServiceTruckRoute::NextDirectionChange(double DistanceCm) const
{
	if (!bPlan) return TotalDistanceCm;
	double Start = 0.0;
	for (int32 Index = 0; Index < Segments.Num(); ++Index)
	{
		const double End = Start + Segments[Index].Length;
		// The leg the truck is on (a distance exactly at a leg's end belongs to the next leg).
		if (DistanceCm < End - 1e-6 || Index + 1 == Segments.Num())
		{
			const bool bReverse = Segments[Index].bReverse;
			double Run = End;
			for (int32 Next = Index + 1; Next < Segments.Num() && Segments[Next].bReverse == bReverse; ++Next) Run += Segments[Next].Length;
			return FMath::Min(Run, TotalDistanceCm);
		}
		Start = End;
	}
	return TotalDistanceCm;
}

bool FFreqServiceTruckRoute::SweepClear(UWorld* World, const FBox& From, const FBox& To,
	const TArray<TObjectPtr<UStaticMeshComponent>>& OwnParts, FString& OutBlocker)
{
	OutBlocker.Reset();
	if (!World || !From.IsValid || !To.IsValid)
	{
		OutBlocker = TEXT("route collision bounds unavailable");
		return false;
	}
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqServiceTruckRoute), false);
	for (const TObjectPtr<UStaticMeshComponent>& Part : OwnParts) if (Part) Params.AddIgnoredComponent(Part.Get());
	const FVector A = From.GetCenter(), B = To.GetCenter();
	FVector Extent = From.GetExtent().ComponentMax(To.GetExtent());
	// The tyre support plane is checked independently. Trim just its contact
	// strip so a flat floor does not block a correctly seated vehicle.
	Extent += FVector(25.0, 25.0, -10.0);
	FHitResult Hit;
	if (World->SweepSingleByChannel(Hit, A + FVector(0, 0, 10), B + FVector(0, 0, 10),
		FQuat::Identity, ECC_Visibility, FCollisionShape::MakeBox(Extent), Params))
	{
		OutBlocker = Hit.GetComponent() ? Hit.GetComponent()->GetName() : TEXT("route obstacle");
		return false;
	}
	return true;
}

bool FFreqServiceTruckRoute::OrientedSweepClear(UWorld* World, const FBox& LocalBounds, const FTransform& From, const FTransform& To,
	const TArray<TObjectPtr<UStaticMeshComponent>>& OwnParts, FString& OutBlocker)
{
	OutBlocker.Reset();
	if (!World || !LocalBounds.IsValid)
	{
		OutBlocker = TEXT("route collision bounds unavailable");
		return false;
	}
	FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqServiceTruckRouteOriented), false);
	for (const TObjectPtr<UStaticMeshComponent>& Part : OwnParts) if (Part) Params.AddIgnoredComponent(Part.Get());
	// The truck's own box in its own frame, 25 cm of side clearance, the tyre contact strip trimmed so
	// the apron it stands on does not block it (the same allowances as SweepClear).
	const FVector Extent = LocalBounds.GetExtent() + FVector(25.0, 25.0, -10.0);
	const FVector LocalCenter = LocalBounds.GetCenter();
	const FVector A = From.TransformPosition(LocalCenter) + FVector(0.0, 0.0, 10.0);
	const FVector B = To.TransformPosition(LocalCenter) + FVector(0.0, 0.0, 10.0);
	// One tick turns the chassis by a fraction of a degree: sweep the box at the mean heading.
	const FQuat Rotation = FQuat::Slerp(From.GetRotation(), To.GetRotation(), 0.5);
	FHitResult Hit;
	if (World->SweepSingleByChannel(Hit, A, B, Rotation, ECC_Visibility, FCollisionShape::MakeBox(Extent), Params))
	{
		OutBlocker = Hit.GetComponent() ? Hit.GetComponent()->GetName() : TEXT("route obstacle");
		return false;
	}
	return true;
}
