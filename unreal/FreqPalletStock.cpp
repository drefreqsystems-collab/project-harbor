// Copyright FREQ Systems. All Rights Reserved.
#include "FreqPalletStock.h"
#include "FreqKitFinish.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

namespace
{
    constexpr const TCHAR* Kit = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-loading-pallet-supplies-v2-20260913144440/");
    /** Supplies kit v3 (September 21, 2026): the IBC tote load authored for the same pallet. A
     *  single-mesh FBX stages under its file name, so the tote mesh carries the kit's name. */
    constexpr const TCHAR* ToteKit = TEXT("/Game/FREQUENCY/Foundry/Staging/blender-freq-loading-pallet-supplies-v3-tote-20260921110834/");
    constexpr const TCHAR* ToteMeshName = TEXT("freq-loading-pallet-supplies-v3-tote");
    UStaticMesh* StockMesh(const TCHAR* Name)
    {
        return LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("%s%s.%s"), Kit, Name, Name));
    }
    UStaticMesh* ToteMesh()
    {
        return LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("%s%s.%s"), ToteKit, ToteMeshName, ToteMeshName));
    }
    UStaticMeshComponent* Body(AActor* Owner, USceneComponent* Parent, UStaticMesh* Mesh,
        const FTransform& Pose, const FString& Name, double Mass, bool bDynamic,
        UPhysicalMaterial* Grip, uint8 PositionIterations = 0)
    {
        UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(Owner, FName(*Name), RF_Transient);
        C->SetMobility(EComponentMobility::Movable);
        C->SetupAttachment(Parent);
        C->SetStaticMesh(Mesh);
        // Task 07: the supplies' flat Foundry import colours become the project's PBR finish (shared per
        // owner); the mesh, its UCX members, the mass and the identity are unchanged.
        FreqKitFinish::Apply(C);
        C->SetWorldTransform(Pose);
        C->BodyInstance.bAutoWeld = false;
        C->BodyInstance.bUseCCD = true;
        if (PositionIterations > 0)
        {
            // Resolve the heavy load/pallet/stand contact stack locally. Set the override before
            // body creation; changing the stored count alone does not affect a Chaos body.
            C->BodyInstance.SetPositionSolverIterationCount(PositionIterations);
            C->BodyInstance.SetOverrideIterationCounts(true);
        }
        C->SetCollisionProfileName(TEXT("PhysicsActor"));
        C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
        C->SetCollisionResponseToAllChannels(ECR_Block);
        C->SetPhysMaterialOverride(Grip);
        C->SetGenerateOverlapEvents(false);
        Owner->AddInstanceComponent(C);
        C->RegisterComponent();
        C->SetMassOverrideInKg(NAME_None, Mass, true);
        C->SetLinearDamping(.15f);
        C->SetAngularDamping(.5f);
        C->SetEnableGravity(true);
        C->SetSimulatePhysics(bDynamic && Owner->GetWorld()->IsGameWorld());
        return C;
    }
}

bool FFreqPalletStock::Create(AActor* Owner, USceneComponent* Parent, const FTransform& Pose,
    const FString& Prefix, ECargoKind Kind, bool bDynamic, bool bSingleLayer)
{
    if (Pallet.IsValid()) { FailureReason = TEXT("Stock already exists; refusing duplicate inventory"); return false; }
    if (!IsValid(Owner) || !IsValid(Parent) || !Owner->GetWorld() || Pose.ContainsNaN()
        || !Pose.GetScale3D().Equals(FVector::OneVector))
    { FailureReason = TEXT("Stock requires a valid owner and an unscaled physical pose"); return false; }
    UStaticMesh* PM = StockMesh(TEXT("SM_FreqLoadPallet"));
    const TCHAR* CargoName = Kind == ECargoKind::MaintenanceDrums ? TEXT("SM_FreqSupplyDrum")
        : Kind == ECargoKind::SurveyEquipment ? TEXT("SM_FreqEquipmentCase") : TEXT("SM_FreqSupplySack");
    UStaticMesh* CM = Kind == ECargoKind::Totes ? ToteMesh() : StockMesh(CargoName);
    // Reject a missing or single-envelope pallet. The imported 17 UCX members
    // follow its bottom runners, stringers and deck boards, leaving real pockets.
    if (!PM || !PM->GetBodySetup() || PM->GetBodySetup()->AggGeom.GetElementCount() < 17
        || !CM || !CM->GetBodySetup() || CM->GetBodySetup()->AggGeom.GetElementCount() < 1)
    { FailureReason = TEXT("Foundry stock meshes or compound solid-member collision are unavailable"); return false; }
    const FVector Size = PM->GetBoundingBox().GetSize();
    if (!Size.Equals(FVector(120,170,30.07), .3))
    { FailureReason = FString::Printf(TEXT("Pallet native axes/dimensions disagree with fork interface: %s"), *Size.ToString()); return false; }
    UPhysicalMaterial* Grip = NewObject<UPhysicalMaterial>(Owner, NAME_None, RF_Transient);
    Grip->Friction = .8f; Grip->StaticFriction = .9f; Grip->Restitution = 0;
    Pallet = Body(Owner, Parent, PM, Pose, Prefix + TEXT("_Pallet"), 38, bDynamic, Grip,
        (Kind == ECargoKind::Totes || Kind == ECargoKind::MaintenanceDrums) ? 16 : 0);
    if (Kind == ECargoKind::Totes)
    {
        // One 100 x 120 x 100 cm caged tote centred on the deck: its 120 cm side runs along the
        // pallet's 170 cm axis, leaving the deck boards under its whole base. Measured mesh: two
        // convex members (cage envelope, cap). 180 kg: the demonstration carries a part-filled tote
        // (an empty cage weighs ~55 kg; a full 1000 L tote is beyond the demonstration load).
        const FVector ToteSize = CM->GetBoundingBox().GetSize();
        if (ToteSize.X > 120.0 + 1.0 || ToteSize.Y > 170.0 + 1.0)
        { FailureReason = FString::Printf(TEXT("Tote footprint exceeds the pallet deck: %s"), *ToteSize.ToString()); return false; }
        FTransform CargoPose(Pose.GetRotation(), Pose.TransformPosition(FVector(0.0, 0.0, DeckTopCm + .8)));
        Cargo.Add(Body(Owner, Parent, CM, CargoPose, FString::Printf(TEXT("%s_Supply_%02d"), *Prefix, 0), 180, bDynamic, Grip));
        FailureReason.Reset();
        return true;
    }
    const int32 Layers = Kind == ECargoKind::BerthSupplies && !bSingleLayer ? 2 : 1;
    const double Mass = Kind == ECargoKind::MaintenanceDrums ? 45 : 25;
    const double SpacingY = Kind == ECargoKind::SurveyEquipment ? 39 : 36;
    for (int32 Layer = 0; Layer < Layers; ++Layer)
        for (int32 X = 0; X < 2; ++X)
            for (int32 Y = 0; Y < 2; ++Y)
            {
                const FVector Local((X ? 1 : -1) * 29.0, (Y ? 1 : -1) * SpacingY,
                    DeckTopCm + .8 + Layer * 24.8);
                FTransform CargoPose(Pose.GetRotation(), Pose.TransformPosition(Local));
                Cargo.Add(Body(Owner, Parent, CM, CargoPose,
                    FString::Printf(TEXT("%s_Supply_%02d"), *Prefix, Cargo.Num()), Mass, bDynamic, Grip));
            }
    FailureReason.Reset();
    return true;
}

bool FFreqPalletStock::IsCargoSupported() const
{
    if (!Pallet.IsValid() || Cargo.IsEmpty()) return false;
    const FVector Up = FVector::UpVector;
    if (FVector::DotProduct(Pallet->GetUpVector(), Up) < .97) return false;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(FreqStockSupport), false);
    for (const auto& Weak : Cargo)
    {
        UStaticMeshComponent* Item = Weak.Get();
        if (!Item || FVector::DotProduct(Item->GetUpVector(), Up) < .95) return false;
        const FBox B = Item->Bounds.GetBox();
        const FVector Bottom(B.GetCenter().X, B.GetCenter().Y, B.Min.Z);
        const FVector InPallet = Pallet->GetComponentTransform().InverseTransformPosition(Bottom);
        if (FMath::Abs(InPallet.X) > 59 || FMath::Abs(InPallet.Y) > 84) return false;
        FHitResult Hit;
        // The deck is slatted (17 solid members with real gaps): a drum straddling a gap is
        // borne by the boards on either side, so the bearing probe samples the footprint,
        // not only the base centre. Any upward-facing member within 2 cm above / 4 cm
        // below the base counts.
        const FVector Ext = B.GetExtent();
        const FVector Offsets[9] = {
            FVector::ZeroVector,
            FVector(Ext.X * .55, 0, 0), FVector(-Ext.X * .55, 0, 0),
            FVector(0, Ext.Y * .55, 0), FVector(0, -Ext.Y * .55, 0),
            // The base centre and half-extent ring can miss a board edge that bears the
            // rim of a level body; the footprint rim is part of the physical bearing.
            FVector(Ext.X, 0, 0), FVector(-Ext.X, 0, 0),
            FVector(0, Ext.Y, 0), FVector(0, -Ext.Y, 0) };
        auto Bears = [&](UStaticMeshComponent* Support)
        {
            if (!Support || Support == Item) return false;
            for (const FVector& Offset : Offsets)
            {
                const FVector Probe = Bottom + Offset;
                if (Support->LineTraceComponent(Hit, Probe + Up * 2, Probe - Up * 4, Params)
                    && FVector::DotProduct(Hit.ImpactNormal, Up) > .7) return true;
            }
            return false;
        };
        bool bSupported = Bears(Pallet.Get());
        for (const auto& Other : Cargo)
            if (!bSupported && Other.IsValid() && Other->Bounds.GetBox().Min.Z < B.Min.Z - 5)
                bSupported = Bears(Other.Get());
        if (!bSupported) return false;
        if (Item->IsSimulatingPhysics() && Pallet->IsSimulatingPhysics()
            && (Item->GetPhysicsLinearVelocity() - Pallet->GetPhysicsLinearVelocity()).Size() > 20)
            return false;
    }
    return true;
}

bool FFreqPalletStock::IsCargoOnPallet() const
{
    if (!Pallet.IsValid() || Cargo.IsEmpty()) return false;
    const FTransform PalletXf = Pallet->GetComponentTransform();
    for (const auto& Weak : Cargo)
    {
        const UStaticMeshComponent* Item = Weak.Get();
        if (!Item || FVector::DotProduct(Item->GetUpVector(), FVector::UpVector) < .5) return false;
        const FBox B = Item->Bounds.GetBox();
        const FVector InPallet = PalletXf.InverseTransformPosition(FVector(B.GetCenter().X, B.GetCenter().Y, B.Min.Z));
        // The same footprint IsCargoSupported uses; vertically from just inside the deck (a body pressed
        // into the boards for a frame) to a tall body's height above it (a two-layer stack, or a hop).
        if (FMath::Abs(InPallet.X) > 59 || FMath::Abs(InPallet.Y) > 84
            || InPallet.Z < DeckTopCm - 6.0 || InPallet.Z > DeckTopCm + 40.0) return false;
    }
    return true;
}

void FFreqPalletStock::Destroy()
{
    for (const auto& Item : Cargo) if (Item.IsValid()) Item->DestroyComponent();
    Cargo.Reset();
    if (Pallet.IsValid()) Pallet->DestroyComponent();
    Pallet.Reset();
}
