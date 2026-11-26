// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"

class UWorld;
class UPrimitiveComponent;
class UStaticMeshComponent;

/** One flat-apron approach, measured from the existing dispatch parking centre.
 * The truck drives forward to support, then backs along the same route without
 * pivoting its chassis. No route crosses a bay, gate, or parked forklift row.
 *
 * September 22, 2026: plan routes. A service round can also be a closed driving plan — forward
 * straights and arcs, short backing legs for a two- or three-point turn — that comes back to the bay
 * forward instead of retracing the road in reverse (project owner: a truck that backs the whole road home
 * reads as a placeholder, not a job). */
struct FREQUENCY_API FFreqServiceTruckRoute
{
	struct FPose
	{
		FVector2D Center = FVector2D::ZeroVector;
		double FacingYaw = 0.0;
		/** Plan routes only: the truck is backing along this part of the plan (chassis facing unchanged). */
		bool bReverse = false;
	};

	FVector2D Home = FVector2D::ZeroVector;
	double StationDistanceCm = 0.0;
	double TotalDistanceCm = 0.0;
	void Build(const FVector2D& HomeCenter);
	/** One leg of a checked car-like route: a straight run, or an arc of ArcDeg about a centre RadiusCm
	 *  off the current heading. Positive ArcDeg rotates the heading toward its +Y side (increasing
	 *  yaw: a right turn in Unreal's left-handed frame), negative toward its -Y side. */
	struct FLeg
	{
		double LineCm = 0.0;
		double ArcDeg = 0.0;
		double RadiusCm = 0.0;
	};
	/** Builds the outbound route from HomeCenter facing HomeYawDeg through Legs; the station is the
	 *  route's end and the return retraces it backwards with the chassis heading preserved. */
	void BuildLegs(const FVector2D& HomeCenter, double HomeYawDeg, const TArray<FLeg>& Legs);
	/** One leg of a driving plan: a straight or an arc, driven forward or backing. ArcDeg is the signed
	 *  change of the chassis heading over the leg (positive toward the heading's +Y side, as in FLeg). A
	 *  backing arc turns the chassis the same way round as a forward arc of the same sign while the truck
	 *  moves backward, so its turn centre lies on the opposite side of the chassis. */
	struct FPlanLeg
	{
		double LineCm = 0.0;
		double ArcDeg = 0.0;
		double RadiusCm = 0.0;
		bool bReverse = false;
	};
	/** A closed driving plan from Start: the legs are driven in order and never retraced;
	 *  StationDistanceCm equals TotalDistanceCm. */
	void BuildPlan(const FVector2D& Start, double StartYawDeg, const TArray<FPlanLeg>& Legs);
	bool IsPlan() const { return bPlan; }
	/** Pose at the end of the route (plan closure checks). */
	FPose End() const { return At(TotalDistanceCm); }
	/** Plans: the distance where the drive direction next changes after DistanceCm (a two-point turn's
	 *  switch from forward to backing), or TotalDistanceCm; the truck brakes to a stop there. */
	double NextDirectionChange(double DistanceCm) const;
	FPose At(double DistanceCm) const;

	/** A conservative swept envelope, including the swept corners during a turn.
	 * Ignore only this truck's own parts, never its owning site/ground/structures. */
	static bool SweepClear(UWorld* World, const FBox& From, const FBox& To,
		const TArray<TObjectPtr<UStaticMeshComponent>>& OwnParts, FString& OutBlocker);
	/** Oriented sweep of the truck's own box (its local bounds) from one placed transform to the next:
	 *  the checked volume turns with the chassis, so a truck in a turn is judged by the space it
	 *  actually occupies, not by the corners of an axis-aligned box around it. Ignores only this truck's
	 *  own parts. */
	static bool OrientedSweepClear(UWorld* World, const FBox& LocalBounds, const FTransform& From, const FTransform& To,
		const TArray<TObjectPtr<UStaticMeshComponent>>& OwnParts, FString& OutBlocker);

private:
	struct FSegment
	{
		FVector2D Start;
		FVector2D EndOrCenter;
		double StartYaw = 0.0;
		double Length = 0.0;
		bool bArc = false;
		/** Arc direction: +1 increases the yaw (toward the heading's +Y side), -1 decreases it. */
		double ArcSign = -1.0;
		/** Plan legs: backing, and for arcs the signed heading change over the whole leg. */
		bool bReverse = false;
		double SweepDeg = 0.0;
	};
	TArray<FSegment> Segments;
	bool bPlan = false;
};
