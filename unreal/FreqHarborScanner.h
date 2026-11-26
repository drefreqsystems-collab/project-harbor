// Copyright FREQ Systems. All Rights Reserved.
#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "FreqHarborScanner.generated.h"

class IAssetViewport;
class SWidget;

/** Is real activity arriving at this place right now? Idle is shown as idle, never as live data. */
enum class EFreqScannerLink : uint8 { Connecting, Live, Idle, Lost };

/** One number and the plain words for what it means. */
struct FFreqScannerReading
{
	FString Value;
	FString Meaning;
};

/** One line of a place's list: a semi, its load marks and its step in words. */
struct FFreqScannerRow
{
	FString Name;
	int32 Done = 0;
	int32 Total = 0;
	FString Status;
	bool bFinished = false;
	/** What the row is working with (the bay's cargo and its forklift). When set, the row shows its count as "1/3" beside
	 *  the marks and this beside them, and the step goes on its own line below so it is never cut short. */
	FString Detail;
	/** A third line under the step, for the row's own reading in words (a bay's load weights, 2026-11-19). Empty draws
	 *  none and the row keeps its two lines. Used only with Detail. */
	FString Reading;
	/** The reading is final: drawn in the ink of a finished row instead of the live accent. */
	bool bReadingFinal = false;
};

/**
 * What the scanner shows for one place: what the place is, what is happening now in one plain sentence, at most two
 * numbers with their meaning, and for the crane the LiDAR's own trace. Everything comes from live state.
 */
struct FFreqScannerView
{
	FString Eyebrow;
	FString Title;
	FString Aside;
	FString Sentence;
	/** Replaces the sentence when something needs attention. */
	FString Attention;
	EFreqScannerLink Link = EFreqScannerLink::Connecting;
	/** A stepped progress line: Steps segments, StepsDone finished, CurrentStep under way. Zero steps draws none. */
	int32 Steps = 0;
	int32 StepsDone = 0;
	int32 CurrentStep = INDEX_NONE;
	/** A continuous progress line from 0 to 1 when there are no steps; negative draws none. */
	double Progress = -1.0;
	TArray<FFreqScannerRow> Rows;
	TArray<FFreqScannerReading> Readings;
	FString TraceTitle;
	FString TraceCaption;
	/** A scanned surface, x along it and y its height, both 0 to 1. */
	TArray<FVector2f> Trace;
	/** Measured points shown as dots when there is no surface to draw. */
	int32 MarksDone = 0;
	int32 MarksTotal = 0;
	FString Note;
};

namespace FreqScanner
{
	/** Where the middle of the view lands on the harbor, in world centimetres. */
	FVector2D ViewFocus(const FVector& CameraLocation, const FRotator& CameraRotation);
	/** The place the view is on. It stays on Current until another place is clearly nearer, so it never flickers at a border. */
	int32 PickPlace(const FVector2D& Focus, const TArray<FBox2D>& Areas, int32 Current);
	/** A smooth surface line from a scan's returned points; empty when the scan has too few. */
	TArray<FVector2f> SurfaceTrace(const TArray<FVector>& PointsCm);
	/** The least clear space, in card units, between a card's title and the aside on the same line ("Step 2 of 6"). */
	constexpr double HeadingGap = 12.0;
	/**
	 * A card's heading: does the aside go on its own line under the title? It does when the two cannot sit on one line of
	 * Room units with HeadingGap between them (2026-11-13: "Ballast Adjustment" ran into "Step 2 of 6"). Everything
	 * below the heading then moves down by that line. A card without an aside never stacks.
	 */
	bool AsideGoesBelow(double TitleWidth, double AsideWidth, double Room);
	/** The same decision for a real heading, measured with the card's own fonts. False while nothing can be measured. */
	bool HeadingStacks(const FString& Title, const FString& Aside);
	/** Is this status sentence shown whole on the card's one line, at full size or a little smaller, without "..."? */
	bool SentenceFits(const FString& Sentence);
	/** A weight in the card's words: whole kilograms ("138 kg"), or one decimal when the reading carries a fraction. */
	FString KgWords(double Kg);
	/**
	 * A loading bay's weight line (project owner, 2026-11-19), from what the loader's weight ledger holds. RecordedKg: the
	 * weights recorded in this run, in load order. ShiftLoads: loads the trailer takes. AboardAtStart: loads that were
	 * aboard before the run and were never weighed. CarriedKg: what the forks bear now. LastRecordedNumber: the shift
	 * number of the load recorded last. While loading it names the load on the forks, or the pallet just weighed, with
	 * the running total. Once every load of the shift is weighed it gives the count, the total and the average, and
	 * bOutFinal is set. After a mid-work start it never reads as a trailer total: it says how many were weighed.
	 */
	FString BayWeightWords(const TArray<double>& RecordedKg, int32 ShiftLoads, int32 AboardAtStart,
		const TOptional<double>& CarriedKg, int32 LastRecordedNumber, bool& bOutFinal);
	/** A row's reading of this many characters or fewer stands whole on its line at full size (the widest measured,
	 *  41 characters, takes 248 of the line's 258 card units). */
	constexpr int32 RowReadingChars = 42;
	/** Is this row reading shown whole on its line, without "..."? False while nothing can be measured. */
	bool RowReadingFits(const FString& Reading);
}

/**
 * The one scanner on screen (project owner, 2026-11-07: each location has its own scanner, never several at once). Each place
 * of the harbor registers its area and its live view; this shows only the place the viewport is looking at, and moves to
 * the next place as the view moves along the harbor. It reads the camera and never moves it.
 */
UCLASS()
class FREQUENCY_API UFreqHarborScannerSubsystem : public UWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
	virtual void Deinitialize() override;

	/** Order only breaks ties: the first place is shown until the view has been read. */
	void AddPlace(FName Id, int32 Order, const FBox2D& Area, TFunction<FFreqScannerView()> Read);
	void SetPlaceArea(FName Id, const FBox2D& Area);
	void RemovePlace(FName Id);
	bool IsOnScreen() const { return bOnScreen; }

	/** One step of the on-screen card, on wall time. */
	void Advance(double DeltaSeconds);
	const FFreqScannerView& GetShown() const { return Shown; }
	const FFreqScannerView& GetLeaving() const { return Leaving; }
	/** 0 when the view has just moved to a new place, 1 once the change has finished. */
	double GetChange() const { return Change; }
	double GetCardHeight() const { return CardHeight; }
	bool HasPlaces() const { return !Places.IsEmpty(); }

private:
	struct FPlace
	{
		FName Id;
		int32 Order = 0;
		FBox2D Area = FBox2D(ForceInit);
		TFunction<FFreqScannerView()> Read;
	};
	void EnsureOverlay();
	void RemoveOverlay();
	bool ReadCamera(FVector& OutLocation, FRotator& OutRotation) const;

	TArray<FPlace> Places;
	int32 Active = INDEX_NONE;
	FFreqScannerView Shown;
	FFreqScannerView Leaving;
	double Change = 1.0;
	double CardHeight = 0.0;
	double ReadElapsed = 0.0;
	TSharedPtr<SWidget> Overlay;
	TWeakPtr<IAssetViewport> EditorViewport;
	bool bOnScreen = false;
};
