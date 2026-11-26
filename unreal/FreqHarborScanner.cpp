// Copyright FREQ Systems. All Rights Reserved.
#include "FreqHarborScanner.h"

#include "Brushes/SlateRoundedBoxBrush.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "Fonts/CompositeFont.h"
#include "Fonts/FontMeasure.h"
#include "Fonts/SlateFontInfo.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "Rendering/DrawElements.h"
#include "Rendering/SlateRenderer.h"
#include "Styling/CoreStyle.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/SLeafWidget.h"
#include "Widgets/SOverlay.h"
#if WITH_EDITOR
#include "EditorViewportClient.h"
#include "IAssetViewport.h"
#include "LevelEditor.h"
#include "Modules/ModuleManager.h"
#endif

namespace
{
	constexpr double CardWidth = 300.0, Pad = 16.0, Inner = CardWidth - 2.0 * Pad;
	constexpr float CardRadius = 10.0f;
	// The apron, and how far ahead a view that never reaches it is taken to be looking.
	constexpr double HarborGroundZCm = 122.0, FarthestLookCm = 20000.0;
	// Another place must be this much nearer before the scanner moves to it.
	constexpr double PlaceMarginCm = 500.0;
	constexpr double ChangeSeconds = 0.4, ReadSeconds = 0.2;

	FLinearColor Srgb(uint8 R, uint8 G, uint8 B, float Alpha = 1.0f)
	{
		FLinearColor Color = FLinearColor::FromSRGBColor(FColor(R, G, B));
		Color.A = Alpha;
		return Color;
	}

	/** The website's v7 identity: graphite, white ink, steel, and one blue accent. Red only for what needs attention. */
	struct FBrand
	{
		FLinearColor Ink = Srgb(0xF3, 0xF5, 0xF7), Body = Srgb(0xC5, 0xCB, 0xD4), Muted = Srgb(0x98, 0xA2, 0xB0),
			Dim = Srgb(0x6F, 0x79, 0x87), Steel = Srgb(0xC9, 0xCF, 0xD8), Blue = Srgb(0x1E, 0x6B, 0xFF),
			Blue2 = Srgb(0x8E, 0xB3, 0xFF), Rule = Srgb(0x32, 0x3B, 0x48), Red = Srgb(0xB3, 0x14, 0x25),
			Surface = Srgb(0x0E, 0x11, 0x16, 0.80f), Edge = Srgb(0xFF, 0xFF, 0xFF, 0.10f);
	};
	const FBrand& Brand() { static const FBrand Value; return Value; }

	/** Archivo for headings, IBM Plex Sans for words, IBM Plex Mono for readings and labels. */
	struct FScannerFonts
	{
		FSlateFontInfo Eyebrow, Title, Aside, Sentence, Value, Meaning, RowName, RowStatus, Note;
	};
	FSlateFontInfo LoadFace(const TCHAR* File, float Size, int32 LetterSpacing = 0)
	{
		const FString Path = FPaths::ConvertRelativePathToFull(FPaths::ProjectContentDir() / TEXT("Slate/Fonts") / File);
		if (!IFileManager::Get().FileExists(*Path)) return FCoreStyle::GetDefaultFontStyle(TEXT("Regular"), Size);
		// Kept for the life of the process: the font cache refers to these by address.
		static TMap<FString, TSharedPtr<const FCompositeFont>>* Loaded = new TMap<FString, TSharedPtr<const FCompositeFont>>();
		TSharedPtr<const FCompositeFont>& Font = Loaded->FindOrAdd(Path);
		if (!Font) Font = MakeShared<FStandaloneCompositeFont>(FName(File), Path, EFontHinting::None, EFontLoadingPolicy::LazyLoad);
		FSlateFontInfo Info(Font, Size, FName(File));
		Info.LetterSpacing = LetterSpacing;
		return Info;
	}
	const FScannerFonts& Fonts()
	{
		static const FScannerFonts* Value = []
		{
			FScannerFonts* Set = new FScannerFonts();
			Set->Eyebrow = LoadFace(TEXT("IBMPlexMono-Medium.ttf"), 7.5f, 100);
			Set->Title = LoadFace(TEXT("Archivo-SemiBold-W106.ttf"), 17.0f, -15);
			Set->Aside = LoadFace(TEXT("IBMPlexSans-Regular.ttf"), 9.5f);
			Set->Sentence = LoadFace(TEXT("IBMPlexSans-Regular.ttf"), 10.5f);
			Set->Value = LoadFace(TEXT("IBMPlexMono-Medium.ttf"), 16.0f);
			Set->Meaning = LoadFace(TEXT("IBMPlexSans-Regular.ttf"), 8.5f);
			Set->RowName = LoadFace(TEXT("IBMPlexSans-Medium.ttf"), 10.0f);
			Set->RowStatus = LoadFace(TEXT("IBMPlexSans-Regular.ttf"), 10.0f);
			Set->Note = LoadFace(TEXT("IBMPlexSans-Regular.ttf"), 8.0f);
			return Set;
		}();
		return *Value;
	}

	double TextWidth(const FString& Value, const FSlateFontInfo& Font)
	{
		return FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(Value, Font).X;
	}
	/** The font, a little smaller when the words would not fit the line at full size (never below Smallest): a status line
	 *  is shown whole instead of being cut with "..." ("LiDAR drone waiting to start hull point 1 of 6", 2026-11-13). */
	FSlateFontInfo FontThatFits(const FString& Value, FSlateFontInfo Font, double Width, float Smallest = 9.0f)
	{
		while (Font.Size > Smallest && TextWidth(Value, Font) > Width) Font.Size -= 0.5f;
		return Font;
	}
	FString FitText(const FString& Value, const FSlateFontInfo& Font, double Width)
	{
		if (TextWidth(Value, Font) <= Width) return Value;
		FString Cut = Value;
		while (Cut.Len() > 1 && TextWidth(Cut + TEXT("..."), Font) > Width) Cut.LeftChopInline(1);
		return Cut.TrimEnd() + TEXT("...");
	}

	struct FCardPainter
	{
		FSlateWindowElementList& Out;
		const FGeometry& G;
		int32 Layer = 0;
		float Alpha = 1.0f;
		double Lift = 0.0;

		FLinearColor Faded(FLinearColor Color) const { Color.A *= Alpha; return Color; }
		void Shape(double X, double Y, double W, double H, const FSlateBrush* Brush, const FLinearColor& Color) const
		{
			FSlateDrawElement::MakeBox(Out, Layer, G.ToPaintGeometry(FVector2D(W, H), FSlateLayoutTransform(FVector2D(X, Y + Lift))),
				Brush, ESlateDrawEffect::None, Faded(Color));
		}
		void Bar(double X, double Y, double W, const FLinearColor& Color) const
		{
			static const FSlateRoundedBoxBrush Brush(FLinearColor::White, 1.25f);
			Shape(X, Y, W, 2.5, &Brush, Color);
		}
		void Dot(double CenterX, double CenterY, const FLinearColor& Color) const
		{
			static const FSlateRoundedBoxBrush Brush(FLinearColor::White, 2.6f);
			Shape(CenterX - 2.6, CenterY - 2.6, 5.2, 5.2, &Brush, Color);
		}
		void Rule(double Y) const { Shape(Pad, Y, Inner, 0.5, FCoreStyle::Get().GetBrush(TEXT("WhiteBrush")), Brand().Rule); }
		void Text(double X, double Y, const FString& Value, const FSlateFontInfo& Font, const FLinearColor& Color, bool bRightAligned = false) const
		{
			const double Width = TextWidth(Value, Font);
			FSlateDrawElement::MakeText(Out, Layer + 1, G.ToPaintGeometry(FVector2D(Width + 4.0, 32.0),
				FSlateLayoutTransform(FVector2D(bRightAligned ? X - Width : X, Y + Lift))), Value, Font, ESlateDrawEffect::None, Faded(Color));
		}
		void Surface(double X, double Top, double W, double H, const TArray<FVector2f>& Trace) const
		{
			if (Trace.Num() < 2) return;
			const FSlateBrush* Fill = FCoreStyle::Get().GetBrush(TEXT("WhiteBrush"));
			const double Step = W / (Trace.Num() - 1);
			TArray<FVector2f> Line;
			Line.Reserve(Trace.Num());
			for (const FVector2f& Point : Trace)
			{
				const double PX = X + Point.X * W, PY = Top + H - Point.Y * H;
				Line.Add(FVector2f(static_cast<float>(PX), static_cast<float>(PY + Lift)));
				FLinearColor Under = Brand().Blue;
				Under.A = 0.16f;
				Shape(PX - Step * 0.5, PY, Step, Top + H - PY, Fill, Under);
			}
			FSlateDrawElement::MakeLines(Out, Layer + 1, G.ToPaintGeometry(), MoveTemp(Line), ESlateDrawEffect::None, Faded(Brand().Blue2), true, 1.3f);
		}
	};

	/** Lays out one place's card; with a painter it also draws it. Returns the card's height. */
	double FlowCard(const FFreqScannerView& V, const FCardPainter* P)
	{
		const FBrand& B = Brand();
		const FScannerFonts& F = Fonts();
		// A long title takes the heading line to itself: its aside goes under it and the rest of the card moves down.
		constexpr double AsideLine = 16.0;
		const bool bAsideBelow = FreqScanner::HeadingStacks(V.Title, V.Aside);
		if (P)
		{
			P->Text(Pad, 13.0, V.Eyebrow, F.Eyebrow, B.Blue2);
			// Every number here comes from the simulation; the card says so beside its state.
			const FString Link = V.Link == EFreqScannerLink::Live ? TEXT("SIMULATION LIVE") : V.Link == EFreqScannerLink::Idle ? TEXT("SIMULATION IDLE")
				: V.Link == EFreqScannerLink::Lost ? TEXT("LINK LOST") : TEXT("CONNECTING");
			P->Text(CardWidth - Pad, 13.0, Link, F.Eyebrow, B.Muted, true);
			P->Dot(CardWidth - Pad - TextWidth(Link, F.Eyebrow) - 8.0, 19.0,
				V.Link == EFreqScannerLink::Live ? B.Blue : V.Link == EFreqScannerLink::Lost ? B.Red : B.Dim);
			P->Text(Pad, 27.0, V.Title, F.Title, B.Ink);
			if (bAsideBelow) P->Text(Pad, 52.0, V.Aside, F.Aside, B.Muted);
			else if (!V.Aside.IsEmpty()) P->Text(CardWidth - Pad, 36.0, V.Aside, F.Aside, B.Muted, true);
		}
		double Y = 60.0 + (bAsideBelow ? AsideLine : 0.0);
		if (V.Steps > 0)
		{
			if (P)
			{
				constexpr double Gap = 4.0;
				const double Width = (Inner - Gap * (V.Steps - 1)) / V.Steps;
				for (int32 Step = 0; Step < V.Steps; ++Step)
					P->Bar(Pad + Step * (Width + Gap), Y, Width, Step == V.CurrentStep ? B.Blue : Step < V.StepsDone ? B.Steel : B.Rule);
			}
			Y += 10.0;
		}
		else if (V.Progress >= 0.0)
		{
			if (P)
			{
				P->Bar(Pad, Y, Inner, B.Rule);
				if (V.Progress > 0.0) P->Bar(Pad, Y, FMath::Max(2.5, Inner * FMath::Min(V.Progress, 1.0)), B.Blue);
			}
			Y += 10.0;
		}
		else Y += 2.0;
		if (!V.Attention.IsEmpty())
		{
			if (P)
			{
				P->Dot(Pad + 2.6, Y + 9.0, B.Red);
				const FSlateFontInfo Font = FontThatFits(V.Attention, F.Sentence, Inner - 12.0);
				P->Text(Pad + 12.0, Y, FitText(V.Attention, Font, Inner - 12.0), Font, B.Ink);
			}
			Y += 24.0;
		}
		else if (!V.Sentence.IsEmpty())
		{
			if (P)
			{
				const FSlateFontInfo Font = FontThatFits(V.Sentence, F.Sentence, Inner);
				P->Text(Pad, Y, FitText(V.Sentence, Font, Inner), Font, B.Body);
			}
			Y += 24.0;
		}
		for (const FFreqScannerRow& Row : V.Rows)
		{
			if (!Row.Detail.IsEmpty())
			{
				// Two lines (loading bays, 2026-11-08): name, "done/total" with its marks and what the row works with; then
				// the step in full on its own line, so "Pallet 2 placed; forklift clearing" is never cut short.
				if (P)
				{
					P->Text(Pad, Y, Row.Name, F.RowName, B.Ink);
					constexpr double CountX = 64.0, MarksX = 92.0, MarksWidth = 36.0, Gap = 3.0, DetailX = 138.0;
					P->Text(CountX, Y, FString::Printf(TEXT("%d/%d"), Row.Done, Row.Total), F.RowName, Row.bFinished ? B.Ink : B.Blue2);
					const double Width = Row.Total > 0 ? (MarksWidth - Gap * (Row.Total - 1)) / Row.Total : 0.0;
					for (int32 Mark = 0; Mark < Row.Total; ++Mark)
						P->Bar(MarksX + Mark * (Width + Gap), Y + 7.0, Width, Mark >= Row.Done ? B.Rule : Row.bFinished ? B.Steel : B.Blue);
					P->Text(DetailX, Y, FitText(Row.Detail, F.RowStatus, CardWidth - Pad - DetailX), F.RowStatus, B.Muted);
					P->Text(Pad + 10.0, Y + 17.0, FitText(Row.Status, F.RowStatus, Inner - 10.0), F.RowStatus, Row.bFinished ? B.Ink : B.Body);
					if (!Row.Reading.IsEmpty())
					{
						// The row's own reading on a third line (the bay's load weights): whole at full size for every
						// weight this harbor carries, a little smaller before it would ever be cut.
						const FSlateFontInfo Font = FontThatFits(Row.Reading, F.RowStatus, Inner - 10.0);
						P->Text(Pad + 10.0, Y + 33.0, FitText(Row.Reading, Font, Inner - 10.0), Font, Row.bReadingFinal ? B.Ink : B.Blue2);
					}
				}
				Y += Row.Reading.IsEmpty() ? 38.0 : 54.0;
				continue;
			}
			if (P)
			{
				P->Text(Pad, Y, Row.Name, F.RowName, B.Ink);
				constexpr double MarksX = 66.0, MarksWidth = 48.0, Gap = 3.0;
				const double Width = Row.Total > 0 ? (MarksWidth - Gap * (Row.Total - 1)) / Row.Total : 0.0;
				for (int32 Mark = 0; Mark < Row.Total; ++Mark)
					P->Bar(MarksX + Mark * (Width + Gap), Y + 7.0, Width, Mark >= Row.Done ? B.Rule : Row.bFinished ? B.Steel : B.Blue);
				constexpr double StatusX = 128.0;
				P->Text(StatusX, Y, FitText(Row.Status, F.RowStatus, CardWidth - Pad - StatusX), F.RowStatus, Row.bFinished ? B.Ink : B.Body);
			}
			Y += 22.0;
		}
		if (!V.Readings.IsEmpty())
		{
			if (P)
			{
				P->Rule(Y);
				for (int32 Index = 0; Index < V.Readings.Num() && Index < 2; ++Index)
				{
					const double X = Pad + Index * 140.0;
					P->Text(X, Y + 5.0, V.Readings[Index].Value, F.Value, B.Ink);
					P->Text(X, Y + 29.0, FitText(V.Readings[Index].Meaning, F.Meaning, 132.0), F.Meaning, B.Muted);
				}
			}
			Y += 48.0;
		}
		if (!V.TraceTitle.IsEmpty())
		{
			if (P)
			{
				constexpr double TraceX = 130.0;
				P->Rule(Y);
				P->Text(Pad, Y + 8.0, V.TraceTitle, F.Eyebrow, B.Blue2);
				P->Text(Pad, Y + 21.0, FitText(V.TraceCaption, F.Meaning, TraceX - Pad - 6.0), F.Meaning, B.Muted);
				if (V.MarksTotal > 0)
				{
					constexpr double FirstMarkX = TraceX + 22.0;
					const double Span = CardWidth - Pad - FirstMarkX - 3.0;
					for (int32 Mark = 0; Mark < V.MarksTotal; ++Mark)
						P->Dot(FirstMarkX + Span * Mark / FMath::Max(V.MarksTotal - 1, 1), Y + 25.0, Mark < V.MarksDone ? B.Blue2 : B.Dim);
				}
				else P->Surface(TraceX, Y + 10.0, CardWidth - Pad - TraceX, 30.0, V.Trace);
			}
			Y += 48.0;
		}
		if (!V.Note.IsEmpty())
		{
			if (P)
			{
				P->Rule(Y + 2.0);
				P->Text(Pad, Y + 7.0, FitText(V.Note, F.Note, Inner), F.Note, B.Dim);
			}
			Y += 22.0;
		}
		return Y + 4.0;
	}

	class SFreqScannerCard : public SLeafWidget
	{
	public:
		SLATE_BEGIN_ARGS(SFreqScannerCard) {} SLATE_ARGUMENT(TWeakObjectPtr<UFreqHarborScannerSubsystem>, Scanner) SLATE_END_ARGS()
		void Construct(const FArguments& Args) { Scanner = Args._Scanner; SetCanTick(true); }
		virtual FVector2D ComputeDesiredSize(float) const override
		{
			const UFreqHarborScannerSubsystem* S = Scanner.Get();
			return FVector2D(CardWidth, S ? S->GetCardHeight() : 0.0);
		}
		virtual void Tick(const FGeometry&, double, float DeltaTime) override
		{
			if (UFreqHarborScannerSubsystem* S = Scanner.Get()) S->Advance(DeltaTime);
			Invalidate(EInvalidateWidgetReason::Layout);
		}
		virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& Out,
			int32 Layer, const FWidgetStyle&, bool) const override
		{
			const UFreqHarborScannerSubsystem* S = Scanner.Get();
			if (!S || !S->HasPlaces()) return Layer;
			// MakeBox draws in the tint it is given, not the brush's own colour.
			static const FSlateRoundedBoxBrush Card(FLinearColor::White, CardRadius, Brand().Edge, 1.0f);
			FSlateDrawElement::MakeBox(Out, Layer, G.ToPaintGeometry(), &Card, ESlateDrawEffect::None, Brand().Surface);
			// Clip to the card while its height is changing, then fade one place out and the next one in.
			Out.PushClip(FSlateClippingZone(G));
			const double Change = S->GetChange();
			if (Change < 0.5)
			{
				const FCardPainter Painter{ Out, G, Layer + 1, static_cast<float>(1.0 - Change * 2.0), 0.0 };
				FlowCard(S->GetLeaving(), &Painter);
			}
			else
			{
				const double In = (Change - 0.5) * 2.0;
				const FCardPainter Painter{ Out, G, Layer + 1, static_cast<float>(In), (1.0 - In) * 5.0 };
				FlowCard(S->GetShown(), &Painter);
			}
			Out.PopClip();
			return Layer + 3;
		}
	private:
		TWeakObjectPtr<UFreqHarborScannerSubsystem> Scanner;
	};

	double AreaDistance(const FBox2D& Area, const FVector2D& Point)
	{
		if (!Area.bIsValid) return TNumericLimits<double>::Max();
		const double X = FMath::Max3(Area.Min.X - Point.X, 0.0, Point.X - Area.Max.X);
		const double Y = FMath::Max3(Area.Min.Y - Point.Y, 0.0, Point.Y - Area.Max.Y);
		return FMath::Sqrt(X * X + Y * Y);
	}
}

bool FreqScanner::AsideGoesBelow(double TitleWidth, double AsideWidth, double Room)
{
	return AsideWidth > 0.0 && TitleWidth + HeadingGap + AsideWidth > Room;
}

bool FreqScanner::HeadingStacks(const FString& Title, const FString& Aside)
{
	if (Aside.IsEmpty() || !FSlateApplication::IsInitialized() || !FSlateApplication::Get().GetRenderer()) return false;
	return AsideGoesBelow(TextWidth(Title, Fonts().Title), TextWidth(Aside, Fonts().Aside), Inner);
}

bool FreqScanner::SentenceFits(const FString& Sentence)
{
	if (!FSlateApplication::IsInitialized() || !FSlateApplication::Get().GetRenderer()) return false;
	return TextWidth(Sentence, FontThatFits(Sentence, Fonts().Sentence, Inner)) <= Inner;
}

bool FreqScanner::RowReadingFits(const FString& Reading)
{
	if (!FSlateApplication::IsInitialized() || !FSlateApplication::Get().GetRenderer()) return false;
	return TextWidth(Reading, FontThatFits(Reading, Fonts().RowStatus, Inner - 10.0)) <= Inner - 10.0;
}

FString FreqScanner::KgWords(double Kg)
{
	const double Whole = FMath::RoundToDouble(Kg);
	return FMath::Abs(Kg - Whole) < 0.05 ? FString::Printf(TEXT("%d kg"), static_cast<int32>(Whole)) : FString::Printf(TEXT("%.1f kg"), Kg);
}

FString FreqScanner::BayWeightWords(const TArray<double>& RecordedKg, int32 ShiftLoads, int32 AboardAtStart,
	const TOptional<double>& CarriedKg, int32 LastRecordedNumber, bool& bOutFinal)
{
	bOutFinal = false;
	double TotalKg = 0.0;
	for (const double Kg : RecordedKg) TotalKg += Kg;
	const int32 Weighed = RecordedKg.Num();
	if (AboardAtStart > 0)
	{
		// A mid-work start: the loads aboard before the run were never on these forks, so no figure here is the trailer's.
		if (CarriedKg.IsSet()) return FString::Printf(TEXT("On forks %s; %d of %d weighed"), *KgWords(CarriedKg.GetValue()), Weighed, ShiftLoads);
		if (Weighed > 0) return FString::Printf(TEXT("Weighed %d of %d pallets: %s"), Weighed, ShiftLoads, *KgWords(TotalKg));
		return TEXT("Aboard before this run; not weighed");
	}
	if (Weighed > 0 && Weighed >= ShiftLoads)
	{
		bOutFinal = true;
		return FString::Printf(TEXT("Locked: %d pallets, %s, average %s"), Weighed, *KgWords(TotalKg), *KgWords(TotalKg / Weighed));
	}
	if (CarriedKg.IsSet())
		return Weighed > 0 ? FString::Printf(TEXT("On forks %s; total so far %s"), *KgWords(CarriedKg.GetValue()), *KgWords(TotalKg))
			: FString::Printf(TEXT("On forks %s; none weighed yet"), *KgWords(CarriedKg.GetValue()));
	if (Weighed > 0)
		return FString::Printf(TEXT("Pallet %d weighed %s; total %s"), FMath::Max(LastRecordedNumber, 1),
			*KgWords(RecordedKg.IsValidIndex(LastRecordedNumber - 1) ? RecordedKg[LastRecordedNumber - 1] : RecordedKg.Last()), *KgWords(TotalKg));
	return TEXT("No pallet weighed yet");
}

FVector2D FreqScanner::ViewFocus(const FVector& CameraLocation, const FRotator& CameraRotation)
{
	const FVector Forward = CameraRotation.Vector();
	double Distance = FarthestLookCm;
	if (Forward.Z < -0.01) Distance = FMath::Min(Distance, FMath::Max(CameraLocation.Z - HarborGroundZCm, 0.0) / -Forward.Z);
	return FVector2D(CameraLocation + Forward * Distance);
}

int32 FreqScanner::PickPlace(const FVector2D& Focus, const TArray<FBox2D>& Areas, int32 Current)
{
	int32 Nearest = INDEX_NONE;
	double NearestDistance = TNumericLimits<double>::Max();
	for (int32 Index = 0; Index < Areas.Num(); ++Index)
	{
		const double Distance = AreaDistance(Areas[Index], Focus);
		if (Distance < NearestDistance) { NearestDistance = Distance; Nearest = Index; }
	}
	if (!Areas.IsValidIndex(Current)) return Nearest;
	return AreaDistance(Areas[Current], Focus) - NearestDistance > PlaceMarginCm ? Nearest : Current;
}

TArray<FVector2f> FreqScanner::SurfaceTrace(const TArray<FVector>& PointsCm)
{
	TArray<FVector2f> Trace;
	constexpr int32 Bins = 48, FewestPoints = 8;
	// A flat surface stays flat on the card: the drawn height never stretches less than this much relief to full height.
	constexpr double LeastReliefCm = 120.0;
	if (PointsCm.Num() < FewestPoints) return Trace;
	FBox Bounds(ForceInit);
	for (const FVector& Point : PointsCm) Bounds += Point;
	const FVector Span = Bounds.GetSize();
	const bool bAlongX = Span.X >= Span.Y;
	const double Length = FMath::Max(bAlongX ? Span.X : Span.Y, 1.0);
	TArray<double> Top;
	TArray<bool> bRead;
	Top.Init(0.0, Bins);
	bRead.Init(false, Bins);
	for (const FVector& Point : PointsCm)
	{
		const double Along = (bAlongX ? Point.X - Bounds.Min.X : Point.Y - Bounds.Min.Y) / Length;
		const int32 Bin = FMath::Clamp(FMath::FloorToInt32(Along * Bins), 0, Bins - 1);
		Top[Bin] = bRead[Bin] ? FMath::Max(Top[Bin], Point.Z) : Point.Z;
		bRead[Bin] = true;
	}
	// A bin the scan missed takes the readings on either side of it.
	for (int32 Bin = 0; Bin < Bins; ++Bin)
	{
		if (bRead[Bin]) continue;
		int32 Before = Bin - 1, After = Bin + 1;
		while (Before >= 0 && !bRead[Before]) --Before;
		while (After < Bins && !bRead[After]) ++After;
		if (Before >= 0 && After < Bins)
			Top[Bin] = FMath::Lerp(Top[Before], Top[After], static_cast<double>(Bin - Before) / (After - Before));
		else Top[Bin] = Before >= 0 ? Top[Before] : Top[After];
	}
	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		const TArray<double> Raw = Top;
		for (int32 Bin = 0; Bin < Bins; ++Bin)
			Top[Bin] = (Raw[FMath::Max(Bin - 1, 0)] + 2.0 * Raw[Bin] + Raw[FMath::Min(Bin + 1, Bins - 1)]) * 0.25;
	}
	double Low = Top[0], High = Top[0];
	for (const double Height : Top) { Low = FMath::Min(Low, Height); High = FMath::Max(High, Height); }
	const double Relief = FMath::Max(High - Low, LeastReliefCm);
	for (int32 Bin = 0; Bin < Bins; ++Bin)
		Trace.Add(FVector2f(static_cast<float>(Bin) / (Bins - 1), static_cast<float>(0.25 + 0.75 * (Top[Bin] - Low) / Relief)));
	return Trace;
}

bool UFreqHarborScannerSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UFreqHarborScannerSubsystem::Deinitialize()
{
	RemoveOverlay();
	Places.Reset();
	Super::Deinitialize();
}

void UFreqHarborScannerSubsystem::AddPlace(FName Id, int32 Order, const FBox2D& Area, TFunction<FFreqScannerView()> Read)
{
	Places.RemoveAll([&](const FPlace& Place) { return Place.Id == Id; });
	Places.Add({ Id, Order, Area, MoveTemp(Read) });
	Places.StableSort([](const FPlace& A, const FPlace& B) { return A.Order < B.Order; });
	Active = INDEX_NONE;
	EnsureOverlay();
}

void UFreqHarborScannerSubsystem::SetPlaceArea(FName Id, const FBox2D& Area)
{
	for (FPlace& Place : Places) if (Place.Id == Id) Place.Area = Area;
}

void UFreqHarborScannerSubsystem::RemovePlace(FName Id)
{
	Places.RemoveAll([&](const FPlace& Place) { return Place.Id == Id; });
	Active = INDEX_NONE;
	if (Places.IsEmpty()) RemoveOverlay();
}

void UFreqHarborScannerSubsystem::EnsureOverlay()
{
	UWorld* World = GetWorld();
	if (Overlay.IsValid() || !World || IsRunningCommandlet() || !FSlateApplication::IsInitialized()) return;
	// The top right of the viewport, over open water in the held view, clear of the crane, the barges and the fuel stations.
	Overlay = SNew(SOverlay).Visibility(EVisibility::HitTestInvisible)
		+ SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Top).Padding(FMargin(0.0f, 16.0f, 16.0f, 0.0f))
		[SNew(SBackgroundBlur).BlurStrength(10.0f).Padding(0.0f).Visibility(EVisibility::HitTestInvisible)
			.CornerRadius(FVector4(CardRadius, CardRadius, CardRadius, CardRadius))
			[SNew(SFreqScannerCard).Scanner(this).Visibility(EVisibility::HitTestInvisible)]];
#if WITH_EDITOR
	if (World->WorldType == EWorldType::PIE)
	{
		auto& Module = FModuleManager::LoadModuleChecked<FLevelEditorModule>(TEXT("LevelEditor"));
		EditorViewport = Module.GetFirstActiveViewport();
		if (auto Viewport = EditorViewport.Pin()) { Viewport->AddOverlayWidget(Overlay.ToSharedRef()); bOnScreen = true; }
	}
#endif
	if (!bOnScreen && World->GetGameViewport())
	{
		World->GetGameViewport()->AddViewportWidgetContent(Overlay.ToSharedRef(), 20);
		bOnScreen = true;
	}
}

void UFreqHarborScannerSubsystem::RemoveOverlay()
{
	if (Overlay.IsValid())
	{
#if WITH_EDITOR
		if (auto Viewport = EditorViewport.Pin()) Viewport->RemoveOverlayWidget(Overlay.ToSharedRef());
		else
#endif
		if (GetWorld() && GetWorld()->GetGameViewport()) GetWorld()->GetGameViewport()->RemoveViewportWidgetContent(Overlay.ToSharedRef());
	}
	Overlay.Reset();
	bOnScreen = false;
}

bool UFreqHarborScannerSubsystem::ReadCamera(FVector& OutLocation, FRotator& OutRotation) const
{
#if WITH_EDITOR
	if (auto Viewport = EditorViewport.Pin())
	{
		const FEditorViewportClient& Client = Viewport->GetAssetViewportClient();
		OutLocation = Client.GetViewLocation();
		OutRotation = Client.GetViewRotation();
		return true;
	}
#endif
	if (const APlayerController* Player = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr)
	{
		Player->GetPlayerViewPoint(OutLocation, OutRotation);
		return true;
	}
	return false;
}

void UFreqHarborScannerSubsystem::Advance(double DeltaSeconds)
{
	if (Places.IsEmpty()) return;
	FVector Camera = FVector::ZeroVector;
	FRotator Rotation = FRotator::ZeroRotator;
	int32 Next = Places.IsValidIndex(Active) ? Active : 0;
	FVector2D Focus = FVector2D::ZeroVector;
	if (ReadCamera(Camera, Rotation))
	{
		Focus = FreqScanner::ViewFocus(Camera, Rotation);
		TArray<FBox2D> Areas;
		for (const FPlace& Place : Places) Areas.Add(Place.Area);
		Next = FreqScanner::PickPlace(Focus, Areas, Active);
	}
	const bool bFirst = !Places.IsValidIndex(Active);
	if (Next != Active && Places.IsValidIndex(Next))
	{
		Leaving = Shown;
		Change = bFirst ? 1.0 : 0.0;
		Active = Next;
		ReadElapsed = ReadSeconds;
		UE_LOG(LogTemp, Display, TEXT("FREQ scanner: showing %s; the view centre is on (%.0f, %.0f)"), *Places[Active].Id.ToString(), Focus.X, Focus.Y);
	}
	if (!Places.IsValidIndex(Active)) return;
	ReadElapsed += DeltaSeconds;
	if (ReadElapsed >= ReadSeconds)
	{
		ReadElapsed = 0.0;
		Shown = Places[Active].Read();
	}
	Change = FMath::Min(1.0, Change + DeltaSeconds / ChangeSeconds);
	const double Target = FlowCard(Shown, nullptr);
	CardHeight = CardHeight <= 0.0 ? Target : FMath::Lerp(CardHeight, Target, FMath::Min(1.0, DeltaSeconds * 12.0));
}
