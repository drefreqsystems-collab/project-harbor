// Copyright FREQ Systems. All Rights Reserved.
#include "FreqHarborSectionDroneComponent.h"

#include "Animation/AnimationAsset.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/PlatformTime.h"

UFreqHarborSectionDroneComponent::UFreqHarborSectionDroneComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
}

void UFreqHarborSectionDroneComponent::Configure(const FString& InTitle, const FBox2D& InSectionWorld, double InHoverZ, int32 InPanelSlot,
	TFunction<FFreqSectionSnapshot()> InSource)
{
	Title = InTitle;
	SectionWorld = InSectionWorld;
	HoverZ = InHoverZ;
	PanelSlot = InPanelSlot;
	Source = MoveTemp(InSource);
}

double UFreqHarborSectionDroneComponent::GetChangeAge() const
{
	return LastChangeWallSeconds < 0.0 ? -1.0 : FPlatformTime::Seconds() - LastChangeWallSeconds;
}

void UFreqHarborSectionDroneComponent::BeginPlay()
{
	Super::BeginPlay();
	if (!GetWorld() || !GetWorld()->IsGameWorld() || !SectionWorld.bIsValid) { SetComponentTickEnabled(false); return; }
	EnsureDrone();
	if (UFreqHarborScannerSubsystem* Scanner = GetWorld()->GetSubsystem<UFreqHarborScannerSubsystem>())
	{
		const TWeakObjectPtr<UFreqHarborSectionDroneComponent> Self(this);
		Scanner->AddPlace(GetFName(), PanelSlot + 1, SectionWorld,
			[Self]() { return Self.IsValid() ? Self->MakeScannerView() : FFreqScannerView(); });
		bOnScanner = true;
	}
	UE_LOG(LogTemp, Display, TEXT("FREQ section drone %s: hovering at (%.0f, %.0f, %.0f) over x %.0f..%.0f y %.0f..%.0f; on the scanner %s"),
		*Title, SectionWorld.GetCenter().X, SectionWorld.GetCenter().Y, HoverZ, SectionWorld.Min.X, SectionWorld.Max.X,
		SectionWorld.Min.Y, SectionWorld.Max.Y, bOnScanner ? TEXT("yes") : TEXT("no"));
}

FFreqScannerView UFreqHarborSectionDroneComponent::MakeScannerView() const
{
	// Live while the section's state is changing or any of its machines is moving or working; idle only when every machine
	// is waiting, complete or blocked and nothing has changed for five seconds. The simulation runs near a fifth of real
	// time, so one drive keeps the same card line for longer than five seconds of wall time: on 2026-11-09 at 14:15 UTC
	// the loading-bay card read "SIMULATION IDLE" while all four loaders drove to their second pallets.
	FFreqScannerView View = Snapshot.Scanner;
	View.Link = LinkFor(GetChangeAge(), Snapshot.Lines);
	return View;
}

EFreqScannerLink UFreqHarborSectionDroneComponent::LinkFor(double ChangeAgeSeconds, const TArray<FFreqSectionLine>& Lines)
{
	if (ChangeAgeSeconds < 0.0) return EFreqScannerLink::Connecting;
	if (ChangeAgeSeconds <= 5.0) return EFreqScannerLink::Live;
	for (const FFreqSectionLine& Line : Lines)
	{
		if (Line.State == TEXT("moving") || Line.State == TEXT("working")) return EFreqScannerLink::Live;
	}
	return EFreqScannerLink::Idle;
}

void UFreqHarborSectionDroneComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	if (bOnScanner && GetWorld())
		if (UFreqHarborScannerSubsystem* Scanner = GetWorld()->GetSubsystem<UFreqHarborScannerSubsystem>()) Scanner->RemovePlace(GetFName());
	bOnScanner = false;
	if (Drone) { Drone->DestroyComponent(); Drone = nullptr; }
	Super::EndPlay(Reason);
}

void UFreqHarborSectionDroneComponent::EnsureDrone()
{
	if (Drone || !GetOwner()) return;
	// The survey's own drone kit (as the LiDAR scanner uses it), normalized to a 1.8 m span without editing its package.
	USkeletalMesh* Mesh = LoadObject<USkeletalMesh>(nullptr, TEXT("/Game/Drone_Scavenger/SK/SK_Drone_Scavenger.SK_Drone_Scavenger"));
	if (!Mesh) { UE_LOG(LogTemp, Warning, TEXT("FREQ section drone %s: drone mesh unavailable"), *Title); return; }
	Drone = NewObject<USkeletalMeshComponent>(GetOwner(), FName(*FString::Printf(TEXT("SectionDrone_%d"), PanelSlot)), RF_Transient);
	Drone->SetSkeletalMeshAsset(Mesh);
	Drone->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Drone->SetGenerateOverlapEvents(false);
	Drone->SetCastShadow(true);
	const double Span = Mesh->GetBounds().BoxExtent.GetMax() * 2.0;
	Drone->SetWorldScale3D(FVector(180.0 / FMath::Max(Span, 1.0)));
	Drone->SetWorldLocationAndRotation(FVector(SectionWorld.GetCenter(), HoverZ), FRotator(0.0, 90.0, 0.0));
	Drone->RegisterComponent();
	if (UAnimationAsset* Hover = LoadObject<UAnimationAsset>(nullptr, TEXT("/Game/Drone_Scavenger/Animations/Anim_Flight_Rest.Anim_Flight_Rest")))
		Drone->PlayAnimation(Hover, true);
}

void UFreqHarborSectionDroneComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction)
{
	Super::TickComponent(DeltaTime, TickType, TickFunction);
	if (!Source) return;
	// Read the section twice a second of wall time; the drawn snapshot changes only when what it reads has changed.
	const double Now = FPlatformTime::Seconds();
	if (Now - LastSampleWallSeconds < 0.5) return;
	LastSampleWallSeconds = Now;
	FFreqSectionSnapshot Next = Source();
	FString Key = Next.Summary, Lines;
	for (const FFreqSectionLine& Line : Next.Lines) Lines += Line.State + TEXT(":") + Line.Text + TEXT("|");
	Key += Lines;
	for (const FFreqSectionMark& Mark : Next.Marks)
		Key += FString::Printf(TEXT("%.0f,%.0f,%.0f,%.0f,%s;"), Mark.Center.X, Mark.Center.Y, Mark.Size.X, Mark.Size.Y, *Mark.Color.ToString());
	// What the scanner card itself shows: a step or a count that changes on the card alone is a change too.
	const FFreqScannerView& Card = Next.Scanner;
	Key += Card.Sentence + TEXT("|") + Card.Attention + TEXT("|") + Card.Aside + TEXT("|") + Card.Note + TEXT("|");
	for (const FFreqScannerRow& Row : Card.Rows)
		Key += FString::Printf(TEXT("%s:%d/%d:%s:%s:%d;"), *Row.Name, Row.Done, Row.Total, *Row.Status, *Row.Detail, Row.bFinished ? 1 : 0);
	for (const FFreqScannerReading& Reading : Card.Readings) Key += Reading.Value + TEXT(":") + Reading.Meaning + TEXT(";");
	if (Key == SnapshotKey) return;
	// A job step that changed is logged once, as the evidence of what the section did and when.
	if (Lines != LinesKey)
	{
		for (int32 Index = 0; Index < Next.Lines.Num(); ++Index)
			if (!Snapshot.Lines.IsValidIndex(Index) || Snapshot.Lines[Index].Text != Next.Lines[Index].Text || Snapshot.Lines[Index].State != Next.Lines[Index].State)
				UE_LOG(LogTemp, Display, TEXT("FREQ section drone %s: %s [%s]"), *Title, *Next.Lines[Index].Text, *Next.Lines[Index].State);
		LinesKey = Lines;
	}
	Snapshot = MoveTemp(Next);
	SnapshotKey = MoveTemp(Key);
	LastChangeWallSeconds = Now;
	++ChangeCount;
}
