// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FreqHarborScanner.h"
#include "FreqHarborSectionDroneComponent.generated.h"

class USkeletalMeshComponent;

/** One line of a section panel: a machine and its job step in plain words, with its reported state. */
struct FFreqSectionLine
{
	FString Text;
	FString State;
};

/** A place drawn on the section map, in world centimetres: a machine, a pallet, a semi or a stand. */
struct FFreqSectionMark
{
	FVector2D Center = FVector2D::ZeroVector;
	FVector2D Size = FVector2D(100.0, 100.0);
	FLinearColor Color = FLinearColor::White;
};

/** What a section drone reads: its places, a summary and what the scanner shows for this section. Lines keeps each
 *  machine's exact step: it decides whether the section changed and is what the log records, and is not drawn. */
struct FFreqSectionSnapshot
{
	TArray<FFreqSectionLine> Lines;
	TArray<FFreqSectionMark> Marks;
	FString Summary;
	FFreqScannerView Scanner;
};

/**
 * Part two step 4 (project owner, 2026-11-03): a drone overseeing one working section of the harbor, the loading zone (the
 * supply hub) or the 18-wheeler unit storage (the four loading bays). The drone hovers over its section and reads it
 * from the site's actual job states, pallet bodies and machine poses. Its section is a place of the harbor scanner, shown
 * while the view is on it. The snapshot changes only when one of those actually changes; while nothing in the section
 * changes, the scanner says idle instead of showing live data.
 */
UCLASS()
class FREQUENCY_API UFreqHarborSectionDroneComponent : public UActorComponent
{
	GENERATED_BODY()
public:
	UFreqHarborSectionDroneComponent();
	/** Before registering: the section's name in the log, its world rectangle, the hover height above it, the section's
	 *  order among the harbor's places, and the snapshot source the site provides. */
	void Configure(const FString& InTitle, const FBox2D& InSectionWorld, double InHoverZ, int32 InPanelSlot,
		TFunction<FFreqSectionSnapshot()> InSource);
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction) override;

	const FString& GetTitle() const { return Title; }
	const FBox2D& GetSectionWorld() const { return SectionWorld; }
	const FFreqSectionSnapshot& GetSnapshot() const { return Snapshot; }
	/** Wall seconds since the drawn snapshot last changed; negative before the first. */
	double GetChangeAge() const;
	int32 GetChangeCount() const { return ChangeCount; }
	/** The card's link word: connecting before the first snapshot; live while the snapshot changed in the last five wall
	 *  seconds or any of its machines is moving or working; idle when every machine waits, is complete or is blocked. */
	static EFreqScannerLink LinkFor(double ChangeAgeSeconds, const TArray<FFreqSectionLine>& Lines);

private:
	void EnsureDrone();
	FFreqScannerView MakeScannerView() const;
	FString Title;
	FBox2D SectionWorld = FBox2D(ForceInit);
	double HoverZ = 0.0;
	int32 PanelSlot = 0;
	TFunction<FFreqSectionSnapshot()> Source;
	FFreqSectionSnapshot Snapshot;
	FString SnapshotKey;
	FString LinesKey;
	double LastChangeWallSeconds = -1.0;
	int32 ChangeCount = 0;
	double LastSampleWallSeconds = 0.0;
	UPROPERTY(Transient)
	TObjectPtr<USkeletalMeshComponent> Drone;
	bool bOnScanner = false;
};
