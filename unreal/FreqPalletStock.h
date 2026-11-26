// Copyright FREQ Systems. All Rights Reserved.
#pragma once
#include "CoreMinimal.h"

class AActor;
class USceneComponent;
class UStaticMeshComponent;

/** Reusable physical stock for every loading station. No cargo motion owner. */
struct FREQUENCY_API FFreqPalletStock
{
    /** Totes: one caged IBC tote per pallet (SM_FreqSupplyTote, supplies kit v3), not a 2x2 pattern. */
    enum class ECargoKind : uint8 { MaintenanceDrums, SurveyEquipment, BerthSupplies, Totes };
    static constexpr double DeckUndersideCm = 26.0;
    static constexpr double DeckTopCm = 30.0;
    /** bSingleLayer: one layer of supplies even for kinds stacked two high (a carried load; static
     *  yard stacks keep their full height). */
    bool Create(AActor* Owner, USceneComponent* Parent, const FTransform& WorldTransform,
        const FString& Prefix, ECargoKind Kind = ECargoKind::MaintenanceDrums, bool bDynamic = true,
        bool bSingleLayer = false);
    void Destroy();
    UStaticMeshComponent* GetPalletBody() const { return Pallet.Get(); }
    const TArray<TWeakObjectPtr<UStaticMeshComponent>>& GetCargoBodies() const { return Cargo; }
    bool IsCargoSupported() const;
    /** Every supply body is still over its pallet: inside the deck footprint, within a body's height of the
     *  deck top and not toppled. Unlike IsCargoSupported this needs no deck probe to hit, so a case that is
     *  briefly in the air as the blades let go still reads as on its pallet, while a drum that has fallen
     *  off, slid away or tipped over does not. */
    bool IsCargoOnPallet() const;
    FString GetFailureReason() const { return FailureReason; }
private:
    TWeakObjectPtr<UStaticMeshComponent> Pallet;
    TArray<TWeakObjectPtr<UStaticMeshComponent>> Cargo;
    FString FailureReason;
};
