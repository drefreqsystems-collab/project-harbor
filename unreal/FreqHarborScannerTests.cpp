// Copyright FREQ Systems. All Rights Reserved.
#include "FreqHarborScanner.h"
#include "FreqHarborSectionDroneComponent.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	// The harbor's three places as the live level reports them, crane and barges first.
	const FBox2D CraneAndBarges(FVector2D(-9300.0, -4300.0), FVector2D(-300.0, 3650.0));
	const FBox2D SupplyHub(FVector2D(0.0, 4000.0), FVector2D(5100.0, 8800.0));
	const FBox2D LoadingBays(FVector2D(-7345.0, 7760.0), FVector2D(1945.0, 12266.0));
	const FVector HeldCamera(-4714.5366, -2622.5925, 3012.5599);
	const FRotator HeldRotation(-20.4549, 68.4025, 0.0);
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqScannerFollowsTheViewTest, "FREQUENCY.Harbor.Scanner.FollowsTheView",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqScannerFollowsTheViewTest::RunTest(const FString& Parameters)
{
	const TArray<FBox2D> Places = { CraneAndBarges, SupplyHub, LoadingBays };
	const FVector2D Held = FreqScanner::ViewFocus(HeldCamera, HeldRotation);
	TestTrue(TEXT("The held view centre lands near the crane"), FVector2D::Distance(Held, FVector2D(-1864.0, 4575.0)) < 50.0);
	TestEqual(TEXT("The held view shows the crane and barges"), FreqScanner::PickPlace(Held, Places, INDEX_NONE), 0);
	TestEqual(TEXT("Looking at the hub shows the hub"), FreqScanner::PickPlace(FVector2D(2500.0, 6400.0), Places, 0), 1);
	TestEqual(TEXT("Looking at the bays shows the bays"), FreqScanner::PickPlace(FVector2D(-2700.0, 10000.0), Places, 1), 2);
	TestEqual(TEXT("Looking back at the barges shows the crane again"), FreqScanner::PickPlace(FVector2D(-6300.0, 374.0), Places, 2), 0);
	// Just past a border the scanner holds, so it cannot flicker there; well past it, it moves.
	TestEqual(TEXT("It holds a place a metre past its border"), FreqScanner::PickPlace(FVector2D(100.0, 3900.0), Places, 0), 0);
	TestEqual(TEXT("It moves once the next place is clearly nearer"), FreqScanner::PickPlace(FVector2D(1000.0, 4800.0), Places, 0), 1);
	const FVector2D Sky = FreqScanner::ViewFocus(FVector(0.0, 0.0, 3000.0), FRotator(10.0, 90.0, 0.0));
	TestTrue(TEXT("A view above the horizon still has a focus"), FMath::IsFinite(Sky.Y) && Sky.Y > 0.0 && Sky.Y <= 20000.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqScannerSurfaceTraceTest, "FREQUENCY.Harbor.Scanner.SurfaceTrace",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqScannerSurfaceTraceTest::RunTest(const FString& Parameters)
{
	TestTrue(TEXT("Too few points draw nothing"), FreqScanner::SurfaceTrace({ FVector(0.0), FVector(100.0, 0.0, 0.0) }).IsEmpty());
	// A real pile: flat, with a scoop cut out of the middle, read in two rows.
	TArray<FVector> Pile;
	for (int32 Index = 0; Index <= 400; ++Index)
	{
		const double Along = Index * 10.0;
		const double Cut = FMath::Abs(Along - 2000.0) < 300.0 ? 200.0 : 0.0;
		Pile.Add(FVector(Along, 0.0, 600.0 - Cut));
		Pile.Add(FVector(Along, 50.0, 600.0 - Cut));
	}
	const TArray<FVector2f> Trace = FreqScanner::SurfaceTrace(Pile);
	TestEqual(TEXT("The line has its fixed resolution"), Trace.Num(), 48);
	TestTrue(TEXT("The line runs the full length"), FMath::IsNearlyEqual(Trace[0].X, 0.0f) && FMath::IsNearlyEqual(Trace.Last().X, 1.0f));
	TestTrue(TEXT("The scoop shows as a dip"), Trace[24].Y < Trace[4].Y - 0.3f);
	bool bInRange = true;
	for (const FVector2f& Point : Trace) bInRange &= Point.Y >= 0.0f && Point.Y <= 1.0f;
	TestTrue(TEXT("Every point stays inside the strip"), bInRange);
	// A nearly flat surface stays nearly flat.
	TArray<FVector> Flat;
	for (int32 Index = 0; Index <= 400; ++Index) Flat.Add(FVector(Index * 10.0, 0.0, 600.0 + (Index % 2) * 4.0));
	const TArray<FVector2f> FlatTrace = FreqScanner::SurfaceTrace(Flat);
	float Low = 1.0f, High = 0.0f;
	for (const FVector2f& Point : FlatTrace) { Low = FMath::Min(Low, Point.Y); High = FMath::Max(High, Point.Y); }
	TestTrue(TEXT("A flat surface is not stretched into hills"), High - Low < 0.1f);
	return true;
}

// 2026-11-09: the loading-bay card read "SIMULATION IDLE" at 14:15 UTC while all four loaders drove to their second
// pallets, because one drive keeps the same card line for longer than five seconds of wall time at the simulation's speed.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqScannerSectionLinkTest, "FREQUENCY.Harbor.Scanner.SectionLinkFollowsMachines",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqScannerSectionLinkTest::RunTest(const FString& Parameters)
{
	using L = EFreqScannerLink;
	const auto Lines = [](std::initializer_list<const TCHAR*> States)
	{
		TArray<FFreqSectionLine> Out;
		for (const TCHAR* State : States) Out.Add({ TEXT("machine"), State });
		return Out;
	};
	TestEqual(TEXT("Before the first snapshot the card is connecting"),
		(int32)UFreqHarborSectionDroneComponent::LinkFor(-1.0, Lines({ TEXT("moving") })), (int32)L::Connecting);
	TestEqual(TEXT("A snapshot that just changed reads live"),
		(int32)UFreqHarborSectionDroneComponent::LinkFor(2.0, Lines({ TEXT("waiting") })), (int32)L::Live);
	TestEqual(TEXT("A loader still driving reads live after a long unchanged line"),
		(int32)UFreqHarborSectionDroneComponent::LinkFor(40.0, Lines({ TEXT("waiting"), TEXT("moving") })), (int32)L::Live);
	TestEqual(TEXT("A loader setting a pallet down reads live"),
		(int32)UFreqHarborSectionDroneComponent::LinkFor(40.0, Lines({ TEXT("complete"), TEXT("working") })), (int32)L::Live);
	TestEqual(TEXT("Waiting, complete and blocked machines with nothing changing read idle"),
		(int32)UFreqHarborSectionDroneComponent::LinkFor(40.0, Lines({ TEXT("waiting"), TEXT("complete"), TEXT("blocked") })), (int32)L::Idle);
	TestEqual(TEXT("An empty section with nothing changing reads idle"),
		(int32)UFreqHarborSectionDroneComponent::LinkFor(40.0, {}), (int32)L::Idle);
	return true;
}

// 2026-11-13: on the survey card "Ballast Adjustment" ran into "Step 2 of 6". A title that cannot share its line with the
// aside takes the line to itself; every other heading stays as it was. One status line was also cut with "...".
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqScannerHeadingTest, "FREQUENCY.Harbor.Scanner.LongTitleTakesItsOwnLine",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqScannerHeadingTest::RunTest(const FString& Parameters)
{
	// The rule itself, on the widths measured from the recorded card (card units; the card's inner width is 268).
	TestTrue(TEXT("Ballast Adjustment (210) and Step 2 of 6 (62) do not fit one line"), FreqScanner::AsideGoesBelow(210.0, 61.5, 268.0));
	TestFalse(TEXT("Trim Correction (174) and Step 5 of 6 share the line"), FreqScanner::AsideGoesBelow(174.0, 61.5, 268.0));
	TestFalse(TEXT("Supply hub (124) and its forklift count (125) share the line"), FreqScanner::AsideGoesBelow(124.0, 125.0, 268.0));
	TestFalse(TEXT("A title without an aside never stacks"), FreqScanner::AsideGoesBelow(260.0, 0.0, 268.0));
	TestTrue(TEXT("The gap between title and aside is part of the room they need"),
		FreqScanner::AsideGoesBelow(200.0, 60.0, 268.0) && !FreqScanner::AsideGoesBelow(196.0, 60.0, 268.0));
	// The real headings and status lines, measured with the card's own fonts when a renderer is there to measure them.
	if (!FreqScanner::SentenceFits(TEXT("x")))
	{
		AddInfo(TEXT("No renderer in this session: the real headings were not measured"));
		return true;
	}
	TestTrue(TEXT("Ballast Adjustment takes its own line; Step 2 of 6 goes under it"), FreqScanner::HeadingStacks(TEXT("Ballast Adjustment"), TEXT("Step 2 of 6")));
	const TCHAR* Titles[] = { TEXT("Pre-Survey"), TEXT("Crane Position"), TEXT("Cargo Load"), TEXT("Trim Correction"), TEXT("Final Survey") };
	for (int32 Index = 0; Index < UE_ARRAY_COUNT(Titles); ++Index)
		TestFalse(FString::Printf(TEXT("%s keeps its step beside it"), Titles[Index]), FreqScanner::HeadingStacks(Titles[Index], TEXT("Step 6 of 6")));
	TestFalse(TEXT("Final Survey keeps All 6 steps done beside it"), FreqScanner::HeadingStacks(TEXT("Final Survey"), TEXT("All 6 steps done")));
	TestFalse(TEXT("Supply hub keeps its forklift count beside it"), FreqScanner::HeadingStacks(TEXT("Supply hub"), TEXT("8 of 8 forklifts working")));
	TestFalse(TEXT("Loading bays keeps its ready count beside it"), FreqScanner::HeadingStacks(TEXT("Loading bays"), TEXT("4 of 4 ready")));
	const TCHAR* Sentences[] = {
		TEXT("LiDAR drone waiting to start hull point 1 of 6"), TEXT("LiDAR drone measuring hull point 6 of 6"), TEXT("LiDAR drone holding at hull point 6 of 6"),
		TEXT("LiDAR scanning the pile for load 12 of 12"), TEXT("Grab taking a fresh bite for load 12 of 12"), TEXT("Crane swinging load 12 of 12 to the barge"),
		TEXT("Crane lowering load 12 of 12 into the barge"), TEXT("Grab releasing load 12 of 12 into the barge"), TEXT("Survey complete; 12 loads delivered"),
		TEXT("Measuring the barge before loading"), TEXT("8 forklifts moving pallets, 8 driving back") };
	for (int32 Index = 0; Index < UE_ARRAY_COUNT(Sentences); ++Index)
		TestTrue(FString::Printf(TEXT("Shown whole: %s"), Sentences[Index]), FreqScanner::SentenceFits(Sentences[Index]));
	return true;
}

// 2026-11-19 (project owner): each loading bay's row carries its trailer's weights from the loader's ledger: the load on the
// forks or the pallet just weighed with the running total while loading, then the count, the total and the average once
// the forks have cleared the last pallet. A weight that was not recorded is never shown as a number.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFreqScannerBayWeightWordsTest, "FREQUENCY.Harbor.Scanner.BayWeightWords",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFreqScannerBayWeightWordsTest::RunTest(const FString& Parameters)
{
	TestEqual(TEXT("A whole weight is written in whole kilograms"), FreqScanner::KgWords(138.0), FString(TEXT("138 kg")));
	TestEqual(TEXT("A float's rounding noise does not add a decimal"), FreqScanner::KgWords(217.9999847), FString(TEXT("218 kg")));
	TestEqual(TEXT("A real fraction keeps one decimal"), FreqScanner::KgWords(138.4), FString(TEXT("138.4 kg")));
	const TOptional<double> Nothing;
	TArray<FString> Lines;
	bool bFinal = true;
	Lines.Add(FreqScanner::BayWeightWords({}, 3, 0, Nothing, 0, bFinal));
	TestEqual(TEXT("Before the first pallet there is no weight to show"), Lines.Last(), FString(TEXT("No pallet weighed yet")));
	TestFalse(TEXT("Nothing weighed is not final"), bFinal);
	Lines.Add(FreqScanner::BayWeightWords({}, 3, 0, TOptional<double>(138.0), 0, bFinal));
	TestEqual(TEXT("The first pallet on the forks shows its live weight"), Lines.Last(), FString(TEXT("On forks 138 kg; none weighed yet")));
	Lines.Add(FreqScanner::BayWeightWords({ 138.0 }, 3, 0, Nothing, 1, bFinal));
	TestEqual(TEXT("Pallet 1 is named with its weight and the running total"), Lines.Last(), FString(TEXT("Pallet 1 weighed 138 kg; total 138 kg")));
	TestFalse(TEXT("One of three is not final"), bFinal);
	Lines.Add(FreqScanner::BayWeightWords({ 138.0 }, 3, 0, TOptional<double>(138.0), 1, bFinal));
	TestEqual(TEXT("Pallet 2 on the forks shows beside the running total"), Lines.Last(), FString(TEXT("On forks 138 kg; total so far 138 kg")));
	Lines.Add(FreqScanner::BayWeightWords({ 138.0, 138.0 }, 3, 0, Nothing, 2, bFinal));
	TestEqual(TEXT("Pallet 2 adds to the running total"), Lines.Last(), FString(TEXT("Pallet 2 weighed 138 kg; total 276 kg")));
	Lines.Add(FreqScanner::BayWeightWords({ 138.0, 138.0 }, 3, 0, TOptional<double>(138.0), 2, bFinal));
	TestFalse(TEXT("Pallet 3 on the forks is still not final"), bFinal);
	Lines.Add(FreqScanner::BayWeightWords({ 138.0, 138.0, 138.0 }, 3, 0, Nothing, 3, bFinal));
	TestEqual(TEXT("With the third pallet weighed the line gives count, total and average"), Lines.Last(), FString(TEXT("Locked: 3 pallets, 414 kg, average 138 kg")));
	TestTrue(TEXT("Three of three is final"), bFinal);
	// The locked figures stay while the loader backs out, whatever it reports next.
	Lines.Add(FreqScanner::BayWeightWords({ 218.0, 218.0, 218.0 }, 3, 0, Nothing, 3, bFinal));
	TestEqual(TEXT("The heaviest loads this harbor carries read the same way"), Lines.Last(), FString(TEXT("Locked: 3 pallets, 654 kg, average 218 kg")));
	TestTrue(TEXT("Unequal pallets give their own mean"),
		FreqScanner::BayWeightWords({ 218.0, 138.0, 138.0 }, 3, 0, Nothing, 3, bFinal) == TEXT("Locked: 3 pallets, 494 kg, average 164.7 kg"));
	// A mid-work start: two loads were aboard before the run, so no figure is the trailer's and nothing locks.
	Lines.Add(FreqScanner::BayWeightWords({}, 3, 2, Nothing, 0, bFinal));
	TestEqual(TEXT("Loads aboard before the run are not weighed"), Lines.Last(), FString(TEXT("Aboard before this run; not weighed")));
	Lines.Add(FreqScanner::BayWeightWords({}, 3, 2, TOptional<double>(138.0), 0, bFinal));
	TestEqual(TEXT("The live load of a mid-work start shows how many are weighed"), Lines.Last(), FString(TEXT("On forks 138 kg; 0 of 3 weighed")));
	Lines.Add(FreqScanner::BayWeightWords({ 138.0 }, 3, 2, Nothing, 3, bFinal));
	TestEqual(TEXT("A mid-work start reports what it weighed, never a trailer total"), Lines.Last(), FString(TEXT("Weighed 1 of 3 pallets: 138 kg")));
	TestFalse(TEXT("A mid-work start never locks a trailer weight"), bFinal);
	for (const FString& Line : Lines)
		TestTrue(FString::Printf(TEXT("Short enough for its line (%d characters): %s"), Line.Len(), *Line), Line.Len() <= FreqScanner::RowReadingChars);
	if (!FreqScanner::SentenceFits(TEXT("x")))
	{
		AddInfo(TEXT("No renderer in this session: the weight lines were not measured with the card's fonts"));
		return true;
	}
	for (const FString& Line : Lines)
		TestTrue(FString::Printf(TEXT("Shown whole on its row: %s"), *Line), FreqScanner::RowReadingFits(Line));
	return true;
}

#endif
