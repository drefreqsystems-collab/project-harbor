#include "FreqVesselSurveyComponent.h"
#include "FreqVesselWaterQuery.h"

#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "FreqDraftSurveyClient.h"
#include "FreqDraftSurveyOutbox.h"
#include "FrequencyHarborLoadedCargoBargeActor.h"
#include "FrequencyHarborEmptyBargeActor.h"
#include "FrequencyHarborSiteActor.h"
#include "FrequencyHarborProductionActor.h"
#include "FreqSurveyCraneLink.h"
#include "Misc/DateTime.h"
#include "Misc/Guid.h"
#include "FreqVesselSimulationSetup.h"
#include "PhysicsEngine/BodySetup.h"
#include "WaterBodyActor.h"
#include "WaterBodyComponent.h"
#include "WaterBodyTypes.h"

namespace
{
	const TCHAR* SurveyPhaseIds[] = {TEXT("pre_survey"), TEXT("ballast_adjustment"), TEXT("crane_position"),
		TEXT("cargo_load"), TEXT("trim_correction"), TEXT("final_survey")};
	const TCHAR* SurveyPhaseNames[] = {TEXT("Pre-Survey"), TEXT("Ballast Adjustment"), TEXT("Crane Position"),
		TEXT("Cargo Load"), TEXT("Trim Correction"), TEXT("Final Survey")};
	const TCHAR* StationIds[] = {TEXT("fore_port"), TEXT("fore_starboard"), TEXT("mid_port"),
		TEXT("mid_starboard"), TEXT("aft_port"), TEXT("aft_starboard")};
	// Continuous Cargo Load (project owner, 2026-11-03: "it's idling ... between transfers"; no idle crane between transfers). The
	// one-transfer sitting (earlier that day) parked the crane after T01 for good. Transfers now follow each other until
	// the twelve-transfer plan is done or freq.Harbor.Survey.FinishCargoLoad ends loading; Trim and Final Survey follow.
	TAutoConsoleVariable<int32> CVarDemoSittingTransfers(
		TEXT("freq.Harbor.Survey.DemoSittingTransfers"),
		12,
		TEXT("Demonstration sitting wrap after this many completed Cargo Load transfers (12 = continuous loading through the plan; 1 = a single-transfer sitting). 0 runs the complete process until the source is empty or loading is stopped."),
		ECVF_Default);
	void FinishCargoLoadFromConsole()
	{
		if (!GEngine) return;
		int32 Found = 0;
		for (const FWorldContext& Context : GEngine->GetWorldContexts())
		{
			UWorld* World = Context.World();
			if (!World || !World->IsGameWorld()) continue;
			for (TActorIterator<AActor> It(World); It; ++It)
			{
				if (!It->Implements<UFreqSurveyCraneLink>()) continue;
				if (UFreqVesselSurveyComponent* Survey = It->FindComponentByClass<UFreqVesselSurveyComponent>())
				{
					Survey->RequestFinishCargoLoad();
					++Found;
				}
			}
		}
		UE_LOG(LogTemp, Display, TEXT("FREQ cargo load finish requested on %d survey owner(s); the current transfer completes, then retraction, Trim Correction and Final Survey"), Found);
	}
	FAutoConsoleCommand FinishCargoLoadCommand(
		TEXT("freq.Harbor.Survey.FinishCargoLoad"),
		TEXT("Stop opening new Cargo Load cycles after the current transfer. Then retract to start with the hoist at the top, Trim Correction and Final Survey. Pair with DemoSittingTransfers=0 for the complete process."),
		FConsoleCommandDelegate::CreateStatic(&FinishCargoLoadFromConsole));
	void Missing(TSharedRef<FJsonObject> Object, const TCHAR* Field) { Object->SetField(Field, MakeShared<FJsonValueNull>()); }
	void Point(TSharedRef<FJsonObject> Object, const TCHAR* Field, const FVector& P)
	{
		Object->SetArrayField(Field,{MakeShared<FJsonValueNumber>(P.X),MakeShared<FJsonValueNumber>(P.Y),MakeShared<FJsonValueNumber>(P.Z)});
	}
	bool SameWeight(const FFreqVesselWeightInput& A, const FFreqVesselWeightInput& B)
	{
		return A.MassTonnes==B.MassTonnes && A.CenterOfMassLocalCm==B.CenterOfMassLocalCm && A.Source==B.Source;
	}
	bool SameTank(const FFreqVesselBallastTank& A, const FFreqVesselBallastTank& B)
	{
		return A.InteriorBoundsLocalCm==B.InteriorBoundsLocalCm
			&& (!A.InteriorBoundsLocalCm.IsSet() || A.InteriorBoundsLocalCm.GetValue().IsValid==B.InteriorBoundsLocalCm.GetValue().IsValid)
			&& A.GeometryCenterLocalCm==B.GeometryCenterLocalCm
			&& A.CapacityM3==B.CapacityM3 && A.ContentM3==B.ContentM3
			&& A.MaximumFlowM3PerSec==B.MaximumFlowM3PerSec && A.Source==B.Source;
	}
	bool SearchFrame(const FFreqVesselBallastInput& Input, double& YawRadians)
	{
		if (!Input.InitialMeshToWorld.IsSet()) return false;
		const FTransform& Pose=Input.InitialMeshToWorld.GetValue();
		if (Pose.ContainsNaN() || !Pose.GetRotation().IsNormalized()
			|| !Pose.GetScale3D().Equals(FVector::OneVector,1.e-8)) return false;
		const FVector Forward=Pose.GetRotation().RotateVector(FVector::ForwardVector);
		const FVector Right=Pose.GetRotation().RotateVector(FVector::RightVector);
		const FVector Up=Pose.GetRotation().RotateVector(FVector::UpVector);
		YawRadians=FMath::Atan2(Forward.Y,Forward.X);
		const double Roll=FMath::Atan2(Right.Z,Up.Z);
		const double Pitch=FMath::Atan2(-Forward.Z,FMath::Sqrt(Forward.X*Forward.X+Forward.Y*Forward.Y));
		const double Limit=FMath::DegreesToRadians(FFreqVesselEquilibriumOptions().MaximumAttitudeDegrees);
		return FMath::Abs(Roll)<=Limit && FMath::Abs(Pitch)<=Limit;
	}
	bool SamePhysicalInputs(const FFreqVesselBallastInput& A, const FFreqVesselBallastInput& B)
	{
		double YawA=0.0,YawB=0.0;
		if (!SearchFrame(A,YawA) || !SearchFrame(B,YawB)) return false;
		const FTransform& PoseA=A.InitialMeshToWorld.GetValue();
		const FTransform& PoseB=B.InitialMeshToWorld.GetValue();
		// Heave and attitude are numerical starting guesses, not new loading.
		// Every physical value and protected placement is compared exactly.
		return PoseA.GetLocation().X==PoseB.GetLocation().X && PoseA.GetLocation().Y==PoseB.GetLocation().Y
			&& YawA==YawB && PoseA.GetScale3D()==PoseB.GetScale3D()
			&& SameWeight(A.Lightship,B.Lightship) && SameWeight(A.OtherWeight,B.OtherWeight)
			&& SameWeight(A.Cargo,B.Cargo) && SameTank(A.Fore,B.Fore) && SameTank(A.Aft,B.Aft)
			&& A.WaterDensityKgM3==B.WaterDensityKgM3 && A.WaterSurfaceZCm==B.WaterSurfaceZCm;
	}
	FFreqVesselBallastInput WarmSearchInput(const FFreqVesselBallastInput& Input,
		const FFreqVesselEquilibriumResult& Previous)
	{
		FFreqVesselBallastInput Search=Input;
		double Yaw=0.0;
		// Invalid current input must still reach the solver's original rejection.
		if (Previous.bValid && SearchFrame(Input,Yaw))
		{
			FTransform Pose=Input.InitialMeshToWorld.GetValue();
			Pose.SetRotation(FQuat(FVector::UpVector,Yaw)
				* FQuat(FVector::RightVector,FMath::DegreesToRadians(Previous.PitchDegrees))
				* FQuat(FVector::ForwardVector,FMath::DegreesToRadians(Previous.RollDegrees)));
			Search.InitialMeshToWorld=Pose;
		}
		return Search;
	}
	// Activity-only registration (project owner, 2026-11-03): an observation is stored only when something the survey measures
	// actually changed: phase or status, the drone's job or position, a station reading, cargo custody, drafts, hull pose,
	// ballast or the final result, or a supporting machine's job (FleetActivityDiffers). Changes below the reported
	// precision are not activity, and time stamps never cause one on their own.
	bool IgnoredForActivity(FStringView Key)
	{
		return Key == TEXT("eventId") || Key == TEXT("sequence") || Key == TEXT("observedAt");
	}
	bool FleetActivityDiffers(const TSharedPtr<FJsonValue>& A, const TSharedPtr<FJsonValue>& B);
	double ActivityTolerance(FStringView Key)
	{
		const auto Ends = [&Key](const TCHAR* Suffix) { return Key.EndsWith(Suffix, ESearchCase::CaseSensitive); };
		if (Ends(TEXT("M3PerSec"))) return 0.00005;
		if (Ends(TEXT("M3")) || Ends(TEXT("Tonnes"))) return 0.0005;
		if (Ends(TEXT("Cm"))) return 0.5;
		if (Ends(TEXT("Deg")) || Ends(TEXT("Percent"))) return 0.005;
		if (Ends(TEXT("M"))) return 0.0005; // drafts and trim, metres
		return 0.0;
	}
	bool ActivityDiffers(const TSharedPtr<FJsonValue>& A, const TSharedPtr<FJsonValue>& B, FStringView Key)
	{
		if (!A.IsValid() || !B.IsValid()) return A.IsValid() != B.IsValid();
		if (A->Type != B->Type) return true;
		switch (A->Type)
		{
		case EJson::Number: return FMath::Abs(A->AsNumber() - B->AsNumber()) > ActivityTolerance(Key);
		case EJson::String: return A->AsString() != B->AsString();
		case EJson::Boolean: return A->AsBool() != B->AsBool();
		case EJson::Array:
		{
			const TArray<TSharedPtr<FJsonValue>>& X = A->AsArray();
			const TArray<TSharedPtr<FJsonValue>>& Y = B->AsArray();
			if (X.Num() != Y.Num()) return true;
			for (int32 I = 0; I < X.Num(); ++I) if (ActivityDiffers(X[I], Y[I], Key)) return true;
			return false;
		}
		case EJson::Object:
		{
			const TSharedPtr<FJsonObject> X = A->AsObject(), Y = B->AsObject();
			if (!X.IsValid() || !Y.IsValid()) return X.IsValid() != Y.IsValid();
			for (const auto& Pair : X->Values)
			{
				if (IgnoredForActivity(Pair.Key.ToView())) continue;
				const TSharedPtr<FJsonValue>* Other = Y->Values.Find(Pair.Key);
				if (!Other) return true;
				if (Pair.Key.ToView() == TEXT("supportingActors") ? FleetActivityDiffers(Pair.Value, *Other)
					: ActivityDiffers(Pair.Value, *Other, Pair.Key.ToView())) return true;
			}
			for (const auto& Pair : Y->Values) if (!IgnoredForActivity(Pair.Key.ToView()) && !X->Values.Contains(Pair.Key)) return true;
			return false;
		}
		default: return false;
		}
	}
	// The supporting fleet (service trucks, semis, forklifts and the tug) is activity when a machine's job actually
	// changes: its state, job, step (in the description), reason or loads (part two step 4, 2026-11-03). Position,
	// heading, speed and target change with every move inside one step: they are reported, not compared.
	bool FleetActivityDiffers(const TSharedPtr<FJsonValue>& A, const TSharedPtr<FJsonValue>& B)
	{
		static const TCHAR* const JobFields[] = { TEXT("actorId"), TEXT("role"), TEXT("jobId"), TEXT("state"),
			TEXT("description"), TEXT("reason"), TEXT("loadIds"), TEXT("completedLoadIds") };
		const TArray<TSharedPtr<FJsonValue>>* X = nullptr;
		const TArray<TSharedPtr<FJsonValue>>* Y = nullptr;
		if (!A.IsValid() || !B.IsValid() || !A->TryGetArray(X) || !B->TryGetArray(Y)) return ActivityDiffers(A, B, FStringView());
		if (X->Num() != Y->Num()) return true;
		for (int32 I = 0; I < X->Num(); ++I)
		{
			const TSharedPtr<FJsonObject>* P = nullptr;
			const TSharedPtr<FJsonObject>* Q = nullptr;
			if (!(*X)[I].IsValid() || !(*Y)[I].IsValid() || !(*X)[I]->TryGetObject(P) || !(*Y)[I]->TryGetObject(Q))
			{
				if (ActivityDiffers((*X)[I], (*Y)[I], FStringView())) return true;
				continue;
			}
			for (const TCHAR* Field : JobFields)
				if (ActivityDiffers((*P)->TryGetField(Field), (*Q)->TryGetField(Field), FStringView(Field))) return true;
		}
		return false;
	}
	FFreqVesselEquilibriumResult SolveFromPrevious(const FFreqVesselHydrostaticsGeometry& Geometry,
		const FFreqVesselBallastInput& Input, const FFreqVesselEquilibriumResult& Previous)
	{
		auto Result=FreqVesselBallastModel::Solve(Geometry,WarmSearchInput(Input,Previous));
		// A failed numerical seed must not turn a previously solvable loading into
		// a fault. Retry the unchanged original search before reporting failure.
		if (!Result.bValid && Previous.bValid) Result=FreqVesselBallastModel::Solve(Geometry,Input);
		return Result;
	}
}

UFreqVesselSurveyComponent::UFreqVesselSurveyComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
}

FString UFreqVesselSurveyComponent::GetPhaseName() const
{
	return SurveyPhaseNames[FMath::Clamp(PhaseIndex,0,5)];
}

IFreqSurveyCraneLink* UFreqVesselSurveyComponent::GetCraneLink() const
{
	return Cast<IFreqSurveyCraneLink>(GetOwner());
}

bool UFreqVesselSurveyComponent::IsSourceMoored() const
{
	// Project owner, 2026-11-03 ("Yes, moor the source"): on the grain crane the source barge stays moored where it lies.
	const IFreqSurveyCraneLink* Crane = GetCraneLink();
	return Crane && !Crane->AllowsSourceSurveyMotion();
}

bool UFreqVesselSurveyComponent::ApproachHullEquilibrium(double DeltaSeconds, FString& Failure)
{
	// The receiving hull answers its cargo. Cargo the crane holds at rest in that hold moves with its steel.
	IFreqSurveyCraneLink* Crane = GetCraneLink();
	const FTransform Before = Receiver->GetHullTransform();
	if (!Receiver->ApproachSurveyEquilibrium(ReceiverEquilibrium.MeshToWorld,DeltaSeconds,bHullSettled,Failure)) return false;
	if (Crane) Crane->OnReceiverHullMoved(Before, Receiver->GetHullTransform());
	if (IsSourceMoored()) { bSourceSettled = true; return true; }
	return Source->ApproachSurveyEquilibrium(SourceEquilibrium.MeshToWorld,DeltaSeconds,bSourceSettled,Failure);
}

int32 UFreqVesselSurveyComponent::GetDemoSittingTransfers() const
{
	return FMath::Max(0, CVarDemoSittingTransfers.GetValueOnAnyThread());
}

bool UFreqVesselSurveyComponent::ShouldWrapCargoLoad(int32 CompletedDeliveries) const
{
	if (PhaseIndex != 3 || PhaseStatus != TEXT("running")) return false;
	if (CompletedDeliveries <= 0) return false;
	if (bFinishCargoLoadRequested) return true;
	const int32 Sitting = GetDemoSittingTransfers();
	return Sitting > 0 && CompletedDeliveries >= Sitting;
}

FString UFreqVesselSurveyComponent::GetCargoLoadWrapReason(int32 CompletedDeliveries) const
{
	if (bFinishCargoLoadRequested)
		return TEXT("loading stopped after the current transfer");
	const int32 Sitting = GetDemoSittingTransfers();
	if (Sitting > 0 && CompletedDeliveries >= Sitting)
		return FString::Printf(TEXT("demonstration sitting reached %d transfer%s"), Sitting, Sitting == 1 ? TEXT("") : TEXT("s"));
	return TEXT("cargo load wrap");
}

void UFreqVesselSurveyComponent::RequestFinishCargoLoad()
{
	if (PhaseIndex != 3 || PhaseStatus != TEXT("running"))
	{
		UE_LOG(LogTemp, Display, TEXT("FREQ cargo load finish ignored because the survey is in %s / %s"),
			*GetPhaseName(), *PhaseStatus);
		return;
	}
	bFinishCargoLoadRequested = true;
	UE_LOG(LogTemp, Display, TEXT("FREQ cargo load finish requested; current transfer completes, then retraction, Trim Correction and Final Survey"));
}

void UFreqVesselSurveyComponent::BeginPlay()
{
	Super::BeginPlay();
	if (!GetWorld() || !GetWorld()->IsGameWorld()
		|| !GetWorld()->GetMapName().Contains(TEXT("L_FrequencyHarbor_WaterReset")))
	{
		SetComponentTickEnabled(false);
		return;
	}
	RunId = TEXT("survey-") + FDateTime::UtcNow().ToString(TEXT("%Y%m%dT%H%M%S"))
		+ TEXT("-") + FGuid::NewGuid().ToString(EGuidFormats::Digits).Left(8);
	Client = MakeShared<FFreqDraftSurveyClient>();
	Outbox = MakeShared<FFreqDraftSurveyOutbox>(Client.ToSharedRef());
	// Reopen one durable delivery owner, including observations retained by a previous stopped run.
	if (!Outbox->Open(TEXT("vessel-survey-observations"), DeliveryError)) Outbox.Reset();
	UE_LOG(LogTemp, Display, TEXT("FREQ vessel survey run: %s (observations registered only on measured activity)"), *RunId);
}

bool UFreqVesselSurveyComponent::ResolveParticipants()
{
	if (!Source.IsValid())
	{
		for (TActorIterator<AFrequencyHarborLoadedCargoBargeActor> It(GetWorld()); It; ++It)
		{
			if (Source.IsValid()) { Source.Reset(); Blocker = TEXT("More than one source barge requires explicit vessel selection."); return false; }
			Source = *It;
		}
	}
	if (!Receiver.IsValid())
	{
		for (TActorIterator<AFrequencyHarborEmptyBargeActor> It(GetWorld()); It; ++It)
		{
			if (Receiver.IsValid()) { Receiver.Reset(); Blocker = TEXT("More than one receiver requires explicit vessel selection."); return false; }
			Receiver = *It;
		}
	}
	if (!Source.IsValid() || !Receiver.IsValid()) { Blocker = TEXT("The physical source and receiving barges are required."); return false; }
	VesselId = Receiver->GetName();
	if (!bGeometryLoaded && Receiver->GetBargeMeshSlot() && Receiver->GetBargeMeshSlot()->GetStaticMesh())
	{
		HullGeometry = FreqVesselHydrostatics::BuildImportedHopper(Receiver->GetBargeMeshSlot()->GetStaticMesh());
		bGeometryLoaded = true;
	}
	return true;
}

void UFreqVesselSurveyComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* TickFunction)
{
	Super::TickComponent(DeltaTime, TickType, TickFunction);
	FlowObservationSeconds+=DeltaTime;
	MeasureElapsed += DeltaTime;
	PumpElapsed += DeltaTime;
	if (MeasureElapsed >= 1.0)
	{
		MeasureElapsed = 0.0;
		if (ResolveParticipants()) RefreshMeasurements();
	}
	if (Source.IsValid() && Receiver.IsValid() && !HasFault())
	{
		CheckCargoSafety();
		if (!HasFault()) TickSurvey(DeltaTime);
	}
	if (PumpElapsed >= 0.25)
	{
		PumpElapsed=0.0;
		UpdateSupportingActors();
		if (!VesselId.IsEmpty()) CaptureObservation();
		PumpObservations();
	}
}

void UFreqVesselSurveyComponent::Fault(const FString& Reason)
{
	if (HasFault()) return;
	PhaseStatus=TEXT("fault"); Blocker=Reason; ForeFlow=AftFlow=0.0;
	UE_LOG(LogTemp,Error,TEXT("FREQ vessel survey held in %s: %s"),*GetPhaseName(),*Reason);
}

void UFreqVesselSurveyComponent::CheckCargoSafety()
{
	if (!bHaveInitialCargo) return;
	// Grain (2026-11-03): this per-body sweep was sized for ~1,300 parcels. The grain crane checks every grain it moves,
	// and its measurement checks each delivered grain stays in the receiving hold.
	if (const IFreqSurveyCraneLink* Crane = GetCraneLink(); Crane && Crane->VerifiesCargoCustody()) return;
	const auto* Floor=Source->GetHoldFloorCollision();
	if (!Floor || !Floor->GetStaticMesh()) { Fault(TEXT("Source cargo support is unavailable.")); return; }
	const FBox LocalFloor=Floor->GetStaticMesh()->GetBounds().GetBox();
	const FTransform FloorInverse=Floor->GetComponentTransform().Inverse();
	for (UPrimitiveComponent* Body : Source->GetCargoUnits())
	{
		if (!IsValid(Body) || (!Body->IsSimulatingPhysics() && !Source->IsCargoHeldAtRest(Body)))
		{ Fault(TEXT("An initialized cargo body is missing or no longer physical.")); return; }
		if (!Source->HasCargoDeparted(Body))
		{
			const FBox LocalBody=Body->Bounds.GetBox().TransformBy(FloorInverse);
			if (LocalFloor.IsInsideXY(LocalBody.GetCenter()) && LocalBody.Max.Z<LocalFloor.Min.Z)
			{ Fault(TEXT("A source cargo body escaped below its moving support floor.")); return; }
		}
		else if (!Receiver->IsInsideReceiverHold(Body->GetCenterOfMass()))
		{
			// Retain the escaping identity, hull-local pose and motion so this
			// intermittent custody fault is diagnosable from the same run; the
			// readable fault text and fail-closed behavior are unchanged.
			const FVector Local = Receiver->GetHullTransform().InverseTransformPosition(Body->GetCenterOfMass());
			UE_LOG(LogTemp, Error, TEXT("FREQ receiver custody escape: id=%s hull_local_com_cm=%s world_loc_cm=%s linear_cm_s=%.3f angular_deg_s=%.3f hold_bounds_local_cm=(|X|<=%.1f |Y|<=%.1f Z=%.1f..%.1f)"),
				*Body->GetName(), *Local.ToString(), *Body->GetComponentLocation().ToString(),
				Body->GetPhysicsLinearVelocity().Size(), Body->GetPhysicsAngularVelocityInDegrees().Size(),
				AFrequencyHarborEmptyBargeActor::HoldHalfLengthCm(), AFrequencyHarborEmptyBargeActor::HoldHalfWidthCm(),
				AFrequencyHarborEmptyBargeActor::HoldFloorSurfaceLocalZCm() - 20.0,
				AFrequencyHarborEmptyBargeActor::HoldTopLocalZCm() + 400.0);
			Fault(TEXT("A previously settled cargo body left the receiving hold.")); return;
		}
	}
}

void UFreqVesselSurveyComponent::RefreshMeasurements()
{
	if (const IFreqSurveyCraneLink* Crane=GetCraneLink()) Cargo=Crane->MeasureSurveyCargo(Source.Get(),Receiver.Get());
	else { Cargo=FFreqCargoMassMeasurement(); Cargo.Failure=TEXT("Physical cargo, source, receiver or crane is unavailable."); }
	if (!Cargo.bValid) { if (bHaveInitialCargo) Fault(Cargo.Failure); else if (!HasFault()) Blocker=Cargo.Failure; return; }
	if (!bHaveInitialCargo)
	{
		InitialReceiverTonnes=Cargo.ReceiverTonnes; InitialTotalTonnes=Cargo.TotalTonnes;
		bHaveInitialCargo=true;
		if (InitialReceiverTonnes>0.0) { Fault(TEXT("Pre-Survey requires the receiving hold's actual empty baseline.")); return; }
	}
	if (!FMath::IsNearlyEqual(Cargo.TotalTonnes,InitialTotalTonnes,0.000001))
	{ Fault(TEXT("Total physical cargo mass changed after the initial measurement.")); return; }
	if (!bGeometryLoaded)
	{
		if (!HasFault()) Blocker = TEXT("The receiving hull mesh is not on the barge.");
		return;
	}
	if (!HullGeometry.bAnalyticalEnvelopeValid)
	{
		Fault(HullGeometry.HullFailure.IsEmpty()
			? TEXT("The receiving hull has no measurable enclosure.")
			: HullGeometry.HullFailure);
		return;
	}
	if (!bModelsReady && !InitializeVesselModels()) return;
	if (bModelsReady)
	{
		const FTransform ReceiverPose=Receiver->GetHullTransform(),SourcePose=Source->GetHullTransform();
		double WaterZ=0.0,SourceWaterZ=0.0;
		if (!QueryWater(ReceiverPose.GetLocation(),WaterZ) || !QueryWater(SourcePose.GetLocation(),SourceWaterZ))
		{ Fault(TEXT("The running water surface is unavailable for vessel response.")); return; }
		ReceiverModel.WaterSurfaceZCm=WaterZ; SourceModel.WaterSurfaceZCm=SourceWaterZ;
		ReceiverModel.Cargo.MassTonnes=Cargo.ReceiverTonnes;
		ReceiverModel.Cargo.CenterOfMassLocalCm=Cargo.ReceiverTonnes>0.0 ? ReceiverPose.InverseTransformPosition(Cargo.ReceiverCenterOfMassCm) : FVector::ZeroVector;
		SourceModel.Cargo.MassTonnes=Cargo.SourceTonnes;
		SourceModel.Cargo.CenterOfMassLocalCm=Cargo.SourceTonnes>0.0 ? SourcePose.InverseTransformPosition(Cargo.SourceCenterOfMassCm) : FVector::ZeroVector;
		ReceiverModel.InitialMeshToWorld=ReceiverPose; SourceModel.InitialMeshToWorld=SourcePose;
		if (!RefreshLiveDrafts(bInitialHullSettlementComplete)) { Fault(TEXT("Live hull draft references are invalid.")); return; }
		// Check each vessel's exact measured inputs before recalculating. A live
		// pose/draft observation does not itself change the physical equilibrium.
		bEquilibriumDirty=true;
	}
	bHoldFillValid=HullGeometry.bHoldVolumeValid && HullGeometry.UsableHoldVolumeM3>0.0;
	double CargoVolumeCm3=0.0;
	if (Cargo.ReceiverSolidVolumeCm3.IsSet()) CargoVolumeCm3=Cargo.ReceiverSolidVolumeCm3.GetValue();
	else for (UPrimitiveComponent* Body : Source->GetCargoUnits())
	{
		if (!Receiver->HasCargoSettled(Body)) continue;
		const UBodySetup* Setup=Body->GetBodySetup();
		if (!Setup || Setup->AggGeom.ConvexElems.IsEmpty()) { bHoldFillValid=false; break; }
		const double Volume=Setup->AggGeom.GetScaledVolume(Body->GetComponentScale());
		if (!FMath::IsFinite(Volume) || Volume<=0.0) { bHoldFillValid=false; break; }
		CargoVolumeCm3+=Volume;
	}
	if (bHoldFillValid)
	{
		// Solid collision volume / measured usable hold volume. Packing voids are excluded.
		HoldFillPercent=100.0*CargoVolumeCm3/1e6/HullGeometry.UsableHoldVolumeM3;
		if (!FMath::IsFinite(HoldFillPercent) || HoldFillPercent<0.0 || HoldFillPercent>100.0)
		{ bHoldFillValid=false; Fault(TEXT("Measured cargo solid volume exceeds the defined hold capacity.")); }
	}
}

bool UFreqVesselSurveyComponent::InitializeVesselModels()
{
	// Capture actual runtime support geometry in the hull's frame, including the
	// replacement source floor and the receiver's measured divider volumes.
	const auto SourcePose=Source->GetHullTransform(), ReceiverPose=Receiver->GetHullTransform();
	double SourceWater=0.0,ReceiverWater=0.0;
	if (!QueryWater(SourcePose.GetLocation(),SourceWater) || !QueryWater(ReceiverPose.GetLocation(),ReceiverWater))
	{ Fault(TEXT("Water reading: ")+WaterQueryFailure); return false; }
	// A moored source (grain crane) is not modelled: its hull holds still and only the receiving hull answers its cargo.
	const bool bSourceMoored=IsSourceMoored();
	if (!bSourceMoored)
	{
		TOptional<FBox> SourceFloor;
		if (auto* Floor=Source->GetHoldFloorCollision())
		{
			if (Floor->GetStaticMesh()) SourceFloor=Floor->GetStaticMesh()->GetBounds().GetBox().TransformBy(Floor->GetComponentTransform().GetRelativeTransform(SourcePose));
		}
		SourceGeometry=FreqVesselHydrostatics::BuildImportedHopper(Source->GetBargeMeshSlot()->GetStaticMesh(),SourceFloor);
		if (!SourceGeometry.bAnalyticalEnvelopeValid) { Fault(SourceGeometry.HullFailure); return false; }
	}
	TArray<FFreqHydroConvexCell> Dividers;
	TArray<UStaticMeshComponent*> Components; Receiver->GetComponents(Components);
	for (auto* Component : Components)
	{
		if (!Component->GetName().StartsWith(TEXT("WorkingHoldDivider")) || !Component->GetStaticMesh()) continue;
		const FBox B=Component->GetStaticMesh()->GetBounds().GetBox();
		const FMatrix ToHull=Component->GetComponentTransform().GetRelativeTransform(ReceiverPose).ToMatrixWithScale();
		TArray<FPlane> Planes={FPlane(1,0,0,B.Max.X),FPlane(-1,0,0,-B.Min.X),
			FPlane(0,1,0,B.Max.Y),FPlane(0,-1,0,-B.Min.Y),FPlane(0,0,1,B.Max.Z),FPlane(0,0,-1,-B.Min.Z)};
		for (FPlane& Plane : Planes) Plane=Plane.TransformBy(ToHull);
		FFreqHydroConvexCell Cell;
		if (!FreqVesselHydrostatics::BuildConvexCell(Planes,Cell)) { Fault(TEXT("A receiver divider's measured volume is invalid.")); return false; }
		Dividers.Add(MoveTemp(Cell));
	}
	if (!FreqVesselHydrostatics::ExcludeHoldObstructions(HullGeometry,Dividers))
	{ Fault(HullGeometry.HoldFailure); return false; }
	if (!bSourceMoored)
	{
		const auto SourceSetup=FreqVesselSimulationSetup::BuildFromStructure(SourceGeometry,SourcePose,SourceWater,
			Cargo.SourceTonnes*1000.0,Cargo.SourceCenterOfMassCm);
		if (!SourceSetup.bValid) { Fault(TEXT("Source model: ")+SourceSetup.Failure); return false; }
		SourceModel=SourceSetup.Input;
	}
	const auto ReceiverSetup=FreqVesselSimulationSetup::BuildFromStructure(HullGeometry,ReceiverPose,ReceiverWater,
		Cargo.ReceiverTonnes*1000.0,Cargo.ReceiverCenterOfMassCm);
	if (!ReceiverSetup.bValid) { Fault(TEXT("Receiver model: ")+ReceiverSetup.Failure); return false; }
	ReceiverModel=ReceiverSetup.Input;
	ModelProvenance=ReceiverSetup.Provenance;
	bModelsReady=true; bEquilibriumDirty=true;
	UpdateEquilibrium();
	UE_LOG(LogTemp,Display,TEXT("FREQ vessel simulation inputs: %s; source %s, receiver %.3f t; hold %.3f m3"),
		*ModelProvenance,bSourceMoored?TEXT("moored, not modelled"):*FString::Printf(TEXT("%.3f t modeled structure mass"),SourceModel.Lightship.MassTonnes.GetValue()),
		ReceiverModel.Lightship.MassTonnes.GetValue(),HullGeometry.UsableHoldVolumeM3);
	return !HasFault();
}

bool UFreqVesselSurveyComponent::RefreshEquilibrium(const FFreqVesselHydrostaticsGeometry& Geometry,
	const FFreqVesselBallastInput& Input, TOptional<FFreqVesselBallastInput>& SolvedInput,
	FFreqVesselEquilibriumResult& Equilibrium)
{
	// Both measured geometry owners are immutable after InitializeVesselModels.
	if (Equilibrium.bValid && SolvedInput.IsSet() && SamePhysicalInputs(Input,SolvedInput.GetValue())) return false;
	Equilibrium=SolveFromPrevious(Geometry,Input,Equilibrium);
	if (Equilibrium.bValid) SolvedInput=Input;
	else SolvedInput.Reset();
	return true;
}

void UFreqVesselSurveyComponent::UpdateEquilibrium()
{
	if (!bModelsReady || !bEquilibriumDirty) return;
	const bool bSourceMoored=IsSourceMoored();
	RefreshEquilibrium(HullGeometry,ReceiverModel,ReceiverEquilibriumInput,ReceiverEquilibrium);
	if (!bSourceMoored) RefreshEquilibrium(SourceGeometry,SourceModel,SourceEquilibriumInput,SourceEquilibrium);
	bEquilibriumDirty=false;
	if (!ReceiverEquilibrium.bValid) Fault(TEXT("Receiving hull: ")+ReceiverEquilibrium.Failure);
	else if (!bSourceMoored && !SourceEquilibrium.bValid) Fault(TEXT("Source hull: ")+SourceEquilibrium.Failure);
}

bool UFreqVesselSurveyComponent::RefreshLiveDrafts(bool bRequireImmersion)
{
	if (!Receiver.IsValid() || !bModelsReady || !ReceiverModel.WaterSurfaceZCm.IsSet()) return false;
	const FTransform Pose=Receiver->GetHullTransform();
	LiveDrafts=FreqVesselHydrostatics::ReadDraftStations(HullGeometry,Pose,ReceiverModel.WaterSurfaceZCm.GetValue());
	bool bAllReferencesAvailable=LiveDrafts.Num()==6;
	for (auto& Reading : LiveDrafts)
	{
		double WaterZ=0.0;
		if (!Reading.bValid || !QueryWater(Reading.WaterlineAtMarkWorldCm,WaterZ))
		{ Reading.bValid=false; bAllReferencesAvailable=false; continue; }
		Reading.WaterlineAtMarkWorldCm.Z=WaterZ;
		Reading.DraftCm=WaterZ-Reading.KeelReferenceWorldCm.Z;
		bAllReferencesAvailable&=FMath::IsFinite(Reading.DraftCm);
		Reading.bValid=FMath::IsFinite(Reading.DraftCm) && Reading.DraftCm>=0.0;
	}
	// A dry placed starting pose may descend to equilibrium. Missing water or
	// invalid station geometry never grants that exception, and an above-water
	// keel is still unavailable as a draft measurement in both displays.
	return bAllReferencesAvailable && (!bRequireImmersion || HasLiveDraftReadings());
}

void UFreqVesselSurveyComponent::CorrectTrim(double DeltaSeconds)
{
	ForeFlow=AftFlow=0.0;
	if (!ReceiverEquilibrium.bValid) return;
	if (!RefreshLiveDrafts()) { Fault(TEXT("Current draft station water queries are unavailable.")); return; }
	// Fore/aft tanks correct longitudinal trim. A separate roll actuator is not claimed.
	if (FMath::Abs(GetListDeg())>0.5) { Fault(TEXT("Measured list exceeds the fore/aft ballast system's operating limit.")); return; }
	if (FMath::Abs(GetTrimM())<=0.02) return;
	if (!bHullSettled) return;
	TrimControlElapsed+=DeltaSeconds;
	if (TrimControlElapsed<0.25) return;
	const double Dt=TrimControlElapsed; TrimControlElapsed=0.0;
	// Probe both physically possible pump directions with the same equilibrium solver.
	// Choose a move only when its calculated settled trim reduces the measured error.
	double BestError=FMath::Abs(GetTrimM());
	FFreqBallastPumpResult BestPump;
	FFreqVesselEquilibriumResult BestPose;
	for (double Sign : {-1.0,1.0})
	{
		const double Rate=FMath::Min(ReceiverModel.Fore.MaximumFlowM3PerSec.GetValue(),ReceiverModel.Aft.MaximumFlowM3PerSec.GetValue());
		auto Pump=FreqVesselBallastModel::TransferBetweenTanks(ReceiverModel.Fore,ReceiverModel.Aft,Sign*Rate,Dt);
		if (!Pump.bValid || FMath::Abs(Pump.TransferredM3)<1e-9) continue;
		auto Candidate=ReceiverModel; Candidate.Fore=Pump.Fore; Candidate.Aft=Pump.Aft;
		auto Pose=SolveFromPrevious(HullGeometry,Candidate,ReceiverEquilibrium);
		if (!Pose.bValid) continue;
		const auto Drafts=FreqVesselHydrostatics::ReadDraftStations(HullGeometry,Pose.MeshToWorld,ReceiverModel.WaterSurfaceZCm.GetValue());
		if (Drafts.Num()!=6) continue;
		const double Error=FMath::Abs((Drafts[4].DraftCm+Drafts[5].DraftCm-Drafts[0].DraftCm-Drafts[1].DraftCm)/200.0);
		if (Error<BestError-0.000001) { BestError=Error; BestPump=Pump; BestPose=Pose; }
	}
	if (!BestPump.bValid) { Fault(TEXT("Available ballast transfer cannot reduce the measured trim within tank limits.")); return; }
	ReceiverModel.Fore=BestPump.Fore; ReceiverModel.Aft=BestPump.Aft;
	ForeVolumeSinceObservation+=BestPump.ForeFlowM3PerSec*BestPump.ElapsedSeconds;
	AftVolumeSinceObservation+=BestPump.AftFlowM3PerSec*BestPump.ElapsedSeconds;
	ReceiverEquilibrium=BestPose;
	ReceiverEquilibriumInput=ReceiverModel;
	bHullSettled=false;
}

void UFreqVesselSurveyComponent::TickSurvey(double DeltaSeconds)
{
	IFreqSurveyCraneLink* Crane=GetCraneLink();
	auto* Scanner=GetOwner()->FindComponentByClass<UFreqHarborLidarScanComponent>();
	if (!Crane || !Scanner) { Fault(TEXT("The survey's crane or LiDAR owner is unavailable.")); return; }
	if (Crane->HasCargoOperationFault()) { Fault(TEXT("The physical cargo controller entered a safety hold.")); return; }
	if (!Cargo.bValid || !bModelsReady || !bHoldFillValid) return;
	if (PhaseStatus==TEXT("complete")) return; // Receipt owns the next transition.
	if (PhaseStatus==TEXT("waiting")) { PhaseStatus=TEXT("running"); Blocker.Reset(); }
	if (!bRunningStored) return;
	if (PhaseIndex==0 && !bInitialHullSettlementComplete)
	{
		// A placed demonstration pose is not a measured lightship weight. Let
		// the existing hull frames settle under the configured structure, ballast
		// and actual cargo before retaining the first stable draft survey.
		UpdateEquilibrium(); if (HasFault()) return;
		FString Failure;
		// Investor rehearsal 2026-11-04: at the survey's own 5 cm/s the placed pose took 2:31 to settle, with nothing else
		// happening on screen. This is a placed pose finding its waterline, not a measured response, so it takes ten of those
		// steps per frame. Every measured phase keeps one step per frame, and the 2 s stable check below is unchanged.
		for (int32 Step=0; Step<10 && (Step==0 || !bHullSettled || !bSourceSettled); ++Step)
			if (!ApproachHullEquilibrium(DeltaSeconds,Failure)) { Fault(Failure); return; }
		StableHullSeconds=(bHullSettled && bSourceSettled) ? StableHullSeconds+DeltaSeconds : 0.0;
		if (StableHullSeconds<2.0) return;
		if (!RefreshLiveDrafts()) { Fault(TEXT("Settled hull draft references are invalid.")); return; }
		bInitialHullSettlementComplete=true;
		StableHullSeconds=0.0;
	}
	if (PhaseIndex==0 || PhaseIndex==5)
	{
		TickHullSurvey(DeltaSeconds);
		if (HasCompleteDraftScan() && !HasFault())
		{
			if (PhaseIndex==0)
			{
				double SurveyWater=0.0; for (const auto& R : DraftReadings) SurveyWater+=R.WaterZCm/6.0;
				const auto Baseline=FreqVesselHydrostatics::Evaluate(HullGeometry,SurveyHullPose,SurveyWater);
				if (!Baseline.bValid) { Fault(Baseline.Failure); return; }
				BaselineDisplacementTonnes=Baseline.DisplacedVolumeM3*ReceiverModel.WaterDensityKgM3.GetValue()/1000.0;
				BaselineBallastTonnes=(ReceiverModel.Fore.ContentM3.GetValue()+ReceiverModel.Aft.ContentM3.GetValue())*ReceiverModel.WaterDensityKgM3.GetValue()/1000.0;
			}
			else
			{
				double SurveyWater=0.0; for (const auto& R : DraftReadings) SurveyWater+=R.WaterZCm/6.0;
				const auto Final=FreqVesselHydrostatics::Evaluate(HullGeometry,SurveyHullPose,SurveyWater);
				if (!Final.bValid) { Fault(Final.Failure); return; }
				FinalDisplacementTonnes=Final.DisplacedVolumeM3*ReceiverModel.WaterDensityKgM3.GetValue()/1000.0;
				const double Ballast=(ReceiverModel.Fore.ContentM3.GetValue()+ReceiverModel.Aft.ContentM3.GetValue())*ReceiverModel.WaterDensityKgM3.GetValue()/1000.0;
				FinalCalculatedCargoTonnes=FinalDisplacementTonnes-BaselineDisplacementTonnes-(Ballast-BaselineBallastTonnes);
				bFinalResultValid=true;
			}
			CompletePhase();
		}
		return;
	}
	UpdateEquilibrium(); if (HasFault()) return;
	FString Failure;
	if (!ApproachHullEquilibrium(DeltaSeconds,Failure)) { Fault(Failure); return; }
	if (PhaseIndex==1 || PhaseIndex==4)
	{
		CorrectTrim(DeltaSeconds); if (HasFault()) return;
		const bool Level=HasLiveDraftReadings() && FMath::Abs(GetTrimM())<=0.02 && FMath::Abs(GetListDeg())<=0.5;
		StableHullSeconds=(Level && bHullSettled && bSourceSettled) ? StableHullSeconds+DeltaSeconds : 0.0;
		if (StableHullSeconds>=2.0)
		{
			if (PhaseIndex==1)
			{
				if (!bReturningDrone)
				{
					if (!Scanner->BeginReturnToCargoOrigin()) { Fault(TEXT("The drone could not return to its cargo scan position.")); return; }
					bReturningDrone=true;
				}
				Scanner->TickSensorFlight(DeltaSeconds);
				if (!Scanner->GetSensorFlightFailure().IsEmpty()) { Fault(Scanner->GetSensorFlightFailure()); return; }
				if (!Scanner->IsReadyForCargoSweep()) return;
			}
			CompletePhase();
		}
	}
	else if (PhaseIndex==2 && Crane->IsCargoPositioned()) CompletePhase();
	else if (PhaseIndex==3 && Crane->IsCargoOperationComplete() && Crane->AreCargoRecordsStored()
		&& Cargo.InTransitTonnes<=0.000001 && bHullSettled && bSourceSettled) CompletePhase();
}

void UFreqVesselSurveyComponent::CompletePhase()
{
	if (!bRunningStored || PhaseStatus==TEXT("complete")) return;
	PhaseStatus=TEXT("complete"); Blocker.Reset(); ForeFlow=AftFlow=0.0;
	UE_LOG(LogTemp,Display,TEXT("FREQ vessel survey %s measured complete; awaiting durable receipt"),*GetPhaseName());
}

void UFreqVesselSurveyComponent::AdvancePhase()
{
	if (PhaseIndex>=5) return;
	++PhaseIndex; PhaseStatus=TEXT("running"); bRunningStored=false;
	Blocker.Reset(); StableHullSeconds=0.0; TrimControlElapsed=0.0;
	if (PhaseIndex==5)
	{
		bDraftScanStarted=false; bStationDispatched=false; NextDraftStation=0;
		DraftReadings.Reset(); ScanStartedAt=FDateTime(); ScanCompletedAt=FDateTime();
	}
	UE_LOG(LogTemp,Display,TEXT("FREQ vessel survey entered %s after preceding phase receipt"),*GetPhaseName());
}

double UFreqVesselSurveyComponent::GetLastObservationAge() const
{
	return LastStoredObservedAt.GetTicks()<=0 ? -1.0 : (FDateTime::UtcNow()-LastStoredObservedAt).GetTotalSeconds();
}

TSharedRef<FJsonObject> UFreqVesselSurveyComponent::MakeSensorState() const
{
	TSharedRef<FJsonObject> Sensor = MakeShared<FJsonObject>();
	const AActor* Owner = GetOwner();
	const auto* Scanner = Owner ? Owner->FindComponentByClass<UFreqHarborLidarScanComponent>() : nullptr;
	const bool bHullPhase = (PhaseIndex == 0 || PhaseIndex == 5) && NextDraftStation < 6;
	const bool bCargoPhase = PhaseIndex == 3;
	FString Role = bHullPhase ? TEXT("hull_station") : bCargoPhase ? TEXT("cargo_scan") : TEXT("standby");
	FString State;
	FString Description;
	const FString StationLabel = bHullPhase
		? FString::Printf(TEXT("station %d of 6 (%s)"), NextDraftStation + 1, StationIds[NextDraftStation])
		: FString();
	if (!Scanner || !Scanner->HasScannerDrone())
	{
		State = TEXT("unavailable");
		Description = TEXT("Scanner drone getting ready");
	}
	else if (HasFault())
	{
		State = TEXT("fault");
		Description = FString::Printf(TEXT("Drone job stopped by a survey fault: %s"), *Blocker.Left(160));
	}
	else if (Scanner->IsOnStationFlight())
	{
		State = Scanner->IsSensorInTransit() ? TEXT("in_transit") : TEXT("measuring_station");
		Description = Scanner->IsSensorInTransit()
			? FString::Printf(TEXT("Drone flying to %s"), *StationLabel)
			: FString::Printf(TEXT("Drone measuring %s"), *StationLabel);
	}
	else if (Scanner->IsSensorInTransit())
	{
		State = TEXT("returning_to_origin");
		Description = TEXT("Drone returning to the cargo scan position");
	}
	else if (Scanner->IsSweeping())
	{
		State = TEXT("sweeping");
		Description = TEXT("Drone scanning the cargo");
	}
	else
	{
		// After its six hull stations the drone stays over the last one: until Ballast Adjustment flies it back
		// (pre-survey) or for good (final survey). Say where it actually waits (project owner, 2026-11-13: "Fix it first").
		const bool bOverLastHullStation = NextDraftStation >= 6
			&& FVector::Dist(Scanner->GetSensorPositionCm(), Scanner->GetCargoSensorOrigin()) > 100.0;
		State = bOverLastHullStation ? TEXT("holding_position") : TEXT("holding_at_origin");
		Description = bOverLastHullStation
			? FString::Printf(TEXT("Drone holding at station 6 of 6 (%s) after measuring all six stations"), StationIds[5])
			: bCargoPhase
				? TEXT("Drone holding at the cargo scan position between transfers")
				: bHullPhase
					? FString::Printf(TEXT("Drone waiting to start %s"), *StationLabel)
					: TEXT("Drone standing by at the cargo scan position");
	}
	Sensor->SetStringField(TEXT("role"), Role);
	Sensor->SetStringField(TEXT("state"), State);
	if (bHullPhase)
	{
		Sensor->SetStringField(TEXT("stationId"), StationIds[NextDraftStation]);
		Sensor->SetNumberField(TEXT("stationIndex"), NextDraftStation + 1);
	}
	else
	{
		Missing(Sensor, TEXT("stationId"));
		Missing(Sensor, TEXT("stationIndex"));
	}
	Sensor->SetNumberField(TEXT("stationCount"), 6);
	if (Scanner && Scanner->HasScannerDrone()) Point(Sensor, TEXT("positionCm"), Scanner->GetSensorPositionCm());
	else Missing(Sensor, TEXT("positionCm"));
	if (Scanner && Scanner->IsSensorInTransit()) Point(Sensor, TEXT("targetCm"), Scanner->GetFlightWaypointCm());
	else Missing(Sensor, TEXT("targetCm"));
	if (Scanner) Sensor->SetNumberField(TEXT("speedCmPerSec"), Scanner->FlightSpeedCmPerSecond);
	else Missing(Sensor, TEXT("speedCmPerSec"));
	Sensor->SetStringField(TEXT("description"), Description.Left(240));
	return Sensor;
}

void UFreqVesselSurveyComponent::UpdateSupportingActors()
{
	if (!SupportingSite.IsValid() && GetWorld())
	{
		// Bind only a single site in this game world; never read a parallel editor world.
		for (TActorIterator<AFrequencyHarborSiteActor> It(GetWorld()); It; ++It)
		{
			if (SupportingSite.IsValid()) { SupportingSite.Reset(); return; }
			SupportingSite = *It;
		}
	}
	if (SupportingSite.IsValid())
		SupportingSite->SetSupportingSurveyContext(RunId, PhaseIndex, PhaseStatus);
}

TArray<TSharedPtr<FJsonValue>> UFreqVesselSurveyComponent::MakeSupportingActorStates() const
{
	TArray<TSharedPtr<FJsonValue>> States;
	if (SupportingSite.IsValid())
	{
		// Three service trucks, four semis, twelve forklifts (eight yard shuttles, two
		// warehouse loaders, two tote loaders) and the tug. The observation cap is 24.
		for (const TSharedRef<FJsonObject>& State : SupportingSite->GetSupportingActorStates())
			States.Add(MakeShared<FJsonValueObject>(State));
	}
	// Tug state comes from its moving game-world frame, not its protected
	// placed actor root or a route timer in the survey coordinator.
	if (GetWorld() && GetWorld()->IsGameWorld())
	{
		AFrequencyProductionSupportTugActor* Tug = nullptr;
		for (TActorIterator<AFrequencyProductionSupportTugActor> It(GetWorld()); It; ++It)
		{
			if (Tug) { Tug = nullptr; break; }
			Tug = *It;
		}
		if (Tug) States.Add(MakeShared<FJsonValueObject>(Tug->GetSupportingActorState()));
	}
	return States;
}

TArray<FString> UFreqVesselSurveyComponent::GetSupportingActorStateLines() const
{
	TArray<FString> Lines;
	for (const TSharedPtr<FJsonValue>& Value : MakeSupportingActorStates())
	{
		FString Description;
		if (Value.IsValid() && Value->AsObject().IsValid()
			&& Value->AsObject()->TryGetStringField(TEXT("description"), Description))
			Lines.Add(Description);
	}
	return Lines;
}

FString UFreqVesselSurveyComponent::GetSupportingActorStateText() const
{
	return SupportingSite.IsValid() ? SupportingSite->GetSupportingActorStateText()
		: TEXT("Harbor fleet starting");
}

FBox2D UFreqVesselSurveyComponent::GetVesselAreaXY() const
{
	FBox2D Area(ForceInit);
	const AActor* Vessels[] = { Source.Get(), Receiver.Get() };
	for (const AActor* Vessel : Vessels)
	{
		if (!Vessel) return FBox2D(ForceInit);
		const FBox Bounds = Vessel->GetComponentsBoundingBox();
		if (!Bounds.IsValid) return FBox2D(ForceInit);
		Area += FVector2D(Bounds.Min);
		Area += FVector2D(Bounds.Max);
	}
	return Area;
}

FString UFreqVesselSurveyComponent::GetSensorStateText() const
{
	FString Description;
	MakeSensorState()->TryGetStringField(TEXT("description"), Description);
	return Description;
}

TSharedRef<FJsonObject> UFreqVesselSurveyComponent::MakeObservation() const
{
	TSharedRef<FJsonObject> Event = MakeShared<FJsonObject>();
	Event->SetStringField(TEXT("eventId"), FString::Printf(TEXT("%s-%010d"), *RunId, Sequence));
	Event->SetStringField(TEXT("runId"), RunId);
	Event->SetStringField(TEXT("vesselId"), VesselId);
	Event->SetNumberField(TEXT("schemaVersion"), 1);
	Event->SetStringField(TEXT("source"), TEXT("unreal_simulation"));
	const IFreqSurveyCraneLink* Crane=GetCraneLink();
	const FString CargoPrefix=Crane?Crane->GetCargoSessionPrefix():FString();
	if (CargoPrefix.IsEmpty()) Missing(Event,TEXT("cargoSessionPrefix"));
	else Event->SetStringField(TEXT("cargoSessionPrefix"),CargoPrefix);
	Event->SetNumberField(TEXT("sequence"), Sequence);
	Event->SetStringField(TEXT("observedAt"), FDateTime::UtcNow().ToIso8601());
	Event->SetStringField(TEXT("phase"), SurveyPhaseIds[PhaseIndex]);
	Event->SetStringField(TEXT("phaseStatus"), PhaseStatus);
	if (bDraftScanStarted) Event->SetStringField(TEXT("scanStartedAt"),ScanStartedAt.ToIso8601()); else Missing(Event,TEXT("scanStartedAt"));
	if (NextDraftStation==6) Event->SetStringField(TEXT("scanCompletedAt"),ScanCompletedAt.ToIso8601()); else Missing(Event,TEXT("scanCompletedAt"));
	TArray<TSharedPtr<FJsonValue>> Blockers;
	if (!Blocker.IsEmpty()) Blockers.Add(MakeShared<FJsonValueString>(Blocker.Left(240)));
	else if (PhaseStatus == TEXT("fault"))
		Blockers.Add(MakeShared<FJsonValueString>(TEXT("Survey fault had no named blocker.")));
	Event->SetArrayField(TEXT("blockers"), Blockers);
	Event->SetObjectField(TEXT("sensor"), MakeSensorState());
	Event->SetArrayField(TEXT("supportingActors"), MakeSupportingActorStates());
	TArray<TSharedPtr<FJsonValue>> Stations;
	for (int32 Index=0; Index<6; ++Index)
	{
		TSharedRef<FJsonObject> Station = MakeShared<FJsonObject>();
		Station->SetStringField(TEXT("stationId"), StationIds[Index]);
		for (const TCHAR* Field : {TEXT("draftM"),TEXT("waterZCm"),TEXT("waterSurfaceZCm"),TEXT("waveHeightCm"),TEXT("keelWorldCm"),TEXT("sensorOriginCm"),TEXT("hullReturnCm"),TEXT("sampledAt")}) Missing(Station,Field);
		Station->SetBoolField(TEXT("valid"),false);
		Station->SetStringField(TEXT("reason"),TEXT("A matching hull LiDAR reading has not been captured."));
		if (DraftReadings.IsValidIndex(Index))
		{
			const auto& Reading = DraftReadings[Index];
			Station->SetBoolField(TEXT("valid"),Reading.bValid);
			if (Reading.Scan.TimestampUtc.GetTicks()>0)
			{
				Station->SetStringField(TEXT("sampledAt"),Reading.Scan.TimestampUtc.ToIso8601());
				Point(Station,TEXT("sensorOriginCm"),Reading.Scan.SensorOriginCm);
				if (Reading.Scan.bHasBlockingHit) Point(Station,TEXT("hullReturnCm"),Reading.Scan.HitPointCm);
			}
			if (Reading.bValid)
			{
				Station->SetNumberField(TEXT("draftM"),Reading.DraftM);
				Station->SetNumberField(TEXT("waterZCm"),Reading.WaterZCm);
				if (Reading.WaterSurfaceZCm.IsSet() && Reading.WaveHeightCm.IsSet())
				{
					Station->SetNumberField(TEXT("waterSurfaceZCm"),Reading.WaterSurfaceZCm.GetValue());
					Station->SetNumberField(TEXT("waveHeightCm"),Reading.WaveHeightCm.GetValue());
				}
				Point(Station,TEXT("keelWorldCm"),Reading.KeelWorldCm);
				Missing(Station,TEXT("reason"));
			}
			else Station->SetStringField(TEXT("reason"),Reading.Reason.Left(240));
		}
		Stations.Add(MakeShared<FJsonValueObject>(Station));
	}
	Event->SetArrayField(TEXT("draftStations"),Stations);
	TSharedRef<FJsonObject> Values = MakeShared<FJsonObject>();
	for (const TCHAR* Field : {TEXT("meanDraftM"),TEXT("listDeg"),TEXT("trimM"),TEXT("holdFillPercent")}) Missing(Values,Field);
	if (HasLiveDraftReadings() || ((PhaseIndex==0 || PhaseIndex==5) && HasCompleteDraftScan()))
	{
		Values->SetNumberField(TEXT("meanDraftM"),GetMeanDraftM());
		Values->SetNumberField(TEXT("listDeg"),GetListDeg());
		Values->SetNumberField(TEXT("trimM"),GetTrimM());
	}
	if (bHoldFillValid) Values->SetNumberField(TEXT("holdFillPercent"),HoldFillPercent);
	if (Cargo.bValid)
	{
		Values->SetNumberField(TEXT("sourceCargoTonnes"),Cargo.SourceTonnes);
		Values->SetNumberField(TEXT("inTransitCargoTonnes"),Cargo.InTransitTonnes);
		Values->SetNumberField(TEXT("receiverCargoTonnes"),Cargo.ReceiverTonnes);
		Values->SetNumberField(TEXT("cargoChangeTonnes"),GetCargoChangeTonnes());
	}
	else for (const TCHAR* Field : {TEXT("sourceCargoTonnes"),TEXT("inTransitCargoTonnes"),TEXT("receiverCargoTonnes"),TEXT("cargoChangeTonnes")}) Missing(Values,Field);
	Event->SetObjectField(TEXT("measurements"),Values);
	TSharedRef<FJsonObject> Model = MakeShared<FJsonObject>();
	for (const TCHAR* Field : {TEXT("waterDensityKgM3"),TEXT("lightshipTonnes"),TEXT("otherWeightTonnes")}) Missing(Model,Field);
	if (!HullGeometry.Method.IsEmpty()) Model->SetStringField(TEXT("hydrostaticsMethod"),HullGeometry.Method.Left(240));
	else Missing(Model,TEXT("hydrostaticsMethod"));
	Model->SetBoolField(TEXT("valid"),bModelsReady);
	if (bModelsReady)
	{
		Model->SetNumberField(TEXT("waterDensityKgM3"),ReceiverModel.WaterDensityKgM3.GetValue());
		Model->SetNumberField(TEXT("lightshipTonnes"),ReceiverModel.Lightship.MassTonnes.GetValue());
		Model->SetNumberField(TEXT("otherWeightTonnes"),ReceiverModel.OtherWeight.MassTonnes.GetValue());
		Missing(Model,TEXT("reason"));
	}
	else Model->SetStringField(TEXT("reason"),TEXT("Vessel mass and ballast inputs have not been configured."));
	Event->SetObjectField(TEXT("model"),Model);
	TSharedRef<FJsonObject> Tanks = MakeShared<FJsonObject>();
	for (const TCHAR* Name : {TEXT("fore"),TEXT("aft")})
	{
		TSharedRef<FJsonObject> Tank = MakeShared<FJsonObject>();
		for (const TCHAR* Field : {TEXT("capacityM3"),TEXT("contentM3"),TEXT("flowM3PerSec"),TEXT("centerOfMassCm")}) Missing(Tank,Field);
		if (bModelsReady)
		{
			const bool Fore=FCString::Strcmp(Name,TEXT("fore"))==0;
			const auto& Input=Fore?ReceiverModel.Fore:ReceiverModel.Aft;
			Tank->SetNumberField(TEXT("capacityM3"),Input.CapacityM3.GetValue());
			Tank->SetNumberField(TEXT("contentM3"),Input.ContentM3.GetValue());
			Tank->SetNumberField(TEXT("flowM3PerSec"),Fore?ForeFlow:AftFlow);
			// Empty tanks have no water moment; the cavity centroid is only its reference.
			const FVector Local=ReceiverEquilibrium.bValid ? (Fore?ReceiverEquilibrium.ForeWaterCenterOfMassLocalCm:ReceiverEquilibrium.AftWaterCenterOfMassLocalCm) : Input.GeometryCenterLocalCm.GetValue();
			Point(Tank,TEXT("centerOfMassCm"),Receiver->GetHullTransform().TransformPosition(Local));
		}
		Tanks->SetObjectField(Name,Tank);
	}
	Event->SetObjectField(TEXT("ballast"),Tanks);
	FString Basis=TEXT("Draft, list, trim and quasi-static hull response use current hull geometry and the configured ocean's native mean water-reference plane. Instantaneous wave surface and signed wave height are retained separately at each scanned station; they do not change vessel dry mass. Initial/final hull records retain first-solid LiDAR hits and sample times. Cargo is physical-body mass and confirmed custody; hold fill is solid volume excluding packing voids. Simulation measurements, not field calibration.");
	if (IsSourceMoored()) Basis+=TEXT(" The source barge is held moored and is not modelled; only the receiving hull answers its cargo. Receiver custody counts each transfer once its delivery is confirmed.");
	Event->SetStringField(TEXT("measurementBasis"),Basis);
	Missing(Event,TEXT("modelDefinition")); Missing(Event,TEXT("hullPose")); Missing(Event,TEXT("surveyResult"));
	if (bModelsReady)
	{
		TSharedRef<FJsonObject> Definition=MakeShared<FJsonObject>();
		Definition->SetStringField(TEXT("description"),ModelProvenance);
		Definition->SetStringField(TEXT("densitySource"),TEXT("Configured freshwater simulation assumption; not an in-water density sensor."));
		Point(Definition,TEXT("lightshipCenterLocalCm"),ReceiverModel.Lightship.CenterOfMassLocalCm.GetValue());
		Point(Definition,TEXT("otherWeightCenterLocalCm"),ReceiverModel.OtherWeight.CenterOfMassLocalCm.GetValue());
		Definition->SetNumberField(TEXT("holdCapacityM3"),HullGeometry.UsableHoldVolumeM3);
		Definition->SetStringField(TEXT("holdFillMethod"),TEXT("Settled cargo convex solid volume divided by measured hold capacity after subtracting actual steel dividers; packing voids excluded."));
		for (const TCHAR* Name : {TEXT("fore"),TEXT("aft")})
		{
			const auto& Tank=FCString::Strcmp(Name,TEXT("fore"))==0?ReceiverModel.Fore:ReceiverModel.Aft;
			TSharedRef<FJsonObject> Spec=MakeShared<FJsonObject>();
			Point(Spec,TEXT("interiorMinLocalCm"),Tank.InteriorBoundsLocalCm.GetValue().Min);
			Point(Spec,TEXT("interiorMaxLocalCm"),Tank.InteriorBoundsLocalCm.GetValue().Max);
			Spec->SetNumberField(TEXT("maximumFlowM3PerSec"),Tank.MaximumFlowM3PerSec.GetValue());
			Definition->SetObjectField(Name,Spec);
		}
		Event->SetObjectField(TEXT("modelDefinition"),Definition);
		TSharedRef<FJsonObject> Pose=MakeShared<FJsonObject>();
		const FTransform HullPose=Receiver->GetHullTransform(); const FRotator Rotation=HullPose.Rotator();
		Point(Pose,TEXT("positionCm"),HullPose.GetLocation());
		Point(Pose,TEXT("rotationDeg"),FVector(Rotation.Pitch,Rotation.Yaw,Rotation.Roll));
		Event->SetObjectField(TEXT("hullPose"),Pose);
	}
	if (bFinalResultValid && PhaseIndex==5 && PhaseStatus==TEXT("complete"))
	{
		TSharedRef<FJsonObject> Result=MakeShared<FJsonObject>();
		Result->SetNumberField(TEXT("baselineDisplacedTonnes"),BaselineDisplacementTonnes);
		Result->SetNumberField(TEXT("finalDisplacedTonnes"),FinalDisplacementTonnes);
		const double Ballast=(ReceiverModel.Fore.ContentM3.GetValue()+ReceiverModel.Aft.ContentM3.GetValue())*ReceiverModel.WaterDensityKgM3.GetValue()/1000.0;
		Result->SetNumberField(TEXT("ballastChangeTonnes"),Ballast-BaselineBallastTonnes);
		Result->SetNumberField(TEXT("otherWeightChangeTonnes"),0.0); // Explicit fixed configured other weight.
		Result->SetNumberField(TEXT("calculatedCargoChangeTonnes"),FinalCalculatedCargoTonnes);
		Result->SetNumberField(TEXT("physicalCargoChangeTonnes"),GetCargoChangeTonnes());
		Result->SetNumberField(TEXT("differenceTonnes"),FinalCalculatedCargoTonnes-GetCargoChangeTonnes());
		Event->SetObjectField(TEXT("surveyResult"),Result);
	}
	return Event;
}

bool UFreqVesselSurveyComponent::QueryWater(const FVector& Location, double& WaterZCm, double* SurfaceZCm, double* WaveHeightCm) const
{
	const auto Reading=FreqVesselWaterQuery::Sample(GetWorld(),Location);
	WaterQueryFailure=Reading.Failure;
	if (!Reading.bValid) return false;
	WaterZCm=Reading.ReferencePlaneZCm;
	if (SurfaceZCm) *SurfaceZCm=Reading.InstantaneousSurfaceZCm;
	if (WaveHeightCm) *WaveHeightCm=Reading.WaveHeightCm;
	return true;
}

void UFreqVesselSurveyComponent::TickHullSurvey(double DeltaSeconds)
{
	if (PhaseIndex!=0 && PhaseIndex!=5) return;
	auto* Scanner = GetOwner()->FindComponentByClass<UFreqHarborLidarScanComponent>();
	auto* Hull = Receiver->GetBargeMeshSlot();
	if (!Scanner || !Hull || !HullGeometry.bDraftStationsValid) return;
	if (!bDraftScanStarted)
	{
		FBox CargoBounds(ForceInit);
		for (UPrimitiveComponent* Body : Source->GetCargoUnits())
			if (Body && !Source->HasCargoDeparted(Body)) CargoBounds += Body->Bounds.GetBox();
		if (PhaseIndex==0 && !Scanner->PrepareCargoSensor(CargoBounds)) return;
		SurveyHullPose = Hull->GetComponentTransform();
		ScanStartedAt = FDateTime::UtcNow();
		DraftReadings.SetNum(6);
		bDraftScanStarted = true;
		PhaseStatus = TEXT("running");
	}
	// Sequential station readings belong to one stable hull pose. Do not blend
	// earlier marks with a changed vessel and call the result one draft survey.
	if (!Hull->GetComponentTransform().Equals(SurveyHullPose,0.01))
	{
		PhaseStatus = TEXT("fault"); Blocker = TEXT("Hull moved during the draft survey; readings cannot be combined."); return;
	}
	if (NextDraftStation>=6) return;
	if (!bStationDispatched)
	{
		const auto& Station = HullGeometry.DraftStations[NextDraftStation];
		FVector Mark = Station.MarkTopLocalCm;
		Mark.Z -= 5.0; // Aim within the actual authored board, not its endpoint.
		FVector Waypoint = Mark;
		Waypoint.Y += FMath::Sign(Mark.Y) * 500.0;
		Waypoint.Z = FMath::Max(Station.MarkTopLocalCm.Z, HullGeometry.DeckLocalZCm) + 500.0;
		if (!Scanner->BeginHullStationScan(Hull,Mark,SurveyHullPose.TransformPosition(Waypoint)))
		{
			PhaseStatus=TEXT("fault"); Blocker=TEXT("The drone could not start its hull station approach."); return;
		}
		bStationDispatched=true;
	}
	Scanner->TickSensorFlight(DeltaSeconds);
	if (!Scanner->IsHullStationScanComplete()) return;
	auto& Reading = DraftReadings[NextDraftStation];
	Reading.Scan = Scanner->TakeHullStationResult();
	Reading.Reason = Reading.Scan.Reason;
	Reading.KeelWorldCm = SurveyHullPose.TransformPosition(HullGeometry.DraftStations[NextDraftStation].KeelReferenceLocalCm);
	double SurfaceZCm=0.0,WaveHeightCm=0.0;
	if (Reading.Scan.bValid && QueryWater(Reading.Scan.HitPointCm,Reading.WaterZCm,&SurfaceZCm,&WaveHeightCm))
	{
		Reading.WaterSurfaceZCm=SurfaceZCm;
		Reading.WaveHeightCm=WaveHeightCm;
		Reading.DraftM = (Reading.WaterZCm-Reading.KeelWorldCm.Z)/100.0;
		Reading.bValid = FMath::IsFinite(Reading.DraftM) && Reading.DraftM>=0.0;
		Reading.Reason = Reading.bValid ? FString() : TEXT("Water lies below the authored keel reference.");
	}
	else if (Reading.Scan.bValid) Reading.Reason=TEXT("The actual water surface query is unavailable at the scanned station.");
	if (!Reading.bValid)
	{
		PhaseStatus=TEXT("fault"); Blocker=Reading.Reason; return;
	}
	bStationDispatched=false;
	++NextDraftStation;
	if (NextDraftStation==6) ScanCompletedAt=FDateTime::UtcNow();
}

double UFreqVesselSurveyComponent::GetMeanDraftM() const
{
	const bool Scanned=(PhaseIndex==0 || PhaseIndex==5) && HasCompleteDraftScan();
	double Mean=0.0;
	if (Scanned) for (const auto& R : DraftReadings) Mean+=R.DraftM/6.0;
	else for (const auto& R : LiveDrafts) Mean+=R.DraftCm/600.0;
	return Mean;
}

double UFreqVesselSurveyComponent::GetTrimM() const
{
	const bool Scanned=(PhaseIndex==0 || PhaseIndex==5) && HasCompleteDraftScan();
	if (Scanned) return (DraftReadings[4].DraftM+DraftReadings[5].DraftM-DraftReadings[0].DraftM-DraftReadings[1].DraftM)*0.5;
	if (!HasLiveDraftReadings()) return 0.0;
	return (LiveDrafts[4].DraftCm+LiveDrafts[5].DraftCm-LiveDrafts[0].DraftCm-LiveDrafts[1].DraftCm)/200.0;
}

double UFreqVesselSurveyComponent::GetListDeg() const
{
	const bool Scanned=(PhaseIndex==0 || PhaseIndex==5) && HasCompleteDraftScan();
	if (!Scanned && !HasLiveDraftReadings()) return 0.0;
	double Port=0.0,Starboard=0.0,BeamM=0.0;
	for (int32 I=0; I<6; I+=2)
	{
		Port+=Scanned?DraftReadings[I].DraftM/3.0:LiveDrafts[I].DraftCm/300.0;
		Starboard+=Scanned?DraftReadings[I+1].DraftM/3.0:LiveDrafts[I+1].DraftCm/300.0;
		const FVector Separation=Scanned?DraftReadings[I+1].KeelWorldCm-DraftReadings[I].KeelWorldCm:
			LiveDrafts[I+1].KeelReferenceWorldCm-LiveDrafts[I].KeelReferenceWorldCm;
		BeamM+=Separation.Size2D()/300.0;
	}
	return FMath::RadiansToDegrees(FMath::Atan2(Starboard-Port,BeamM));
}

void UFreqVesselSurveyComponent::CaptureObservation()
{
	if (!Outbox || !PendingEventId.IsEmpty()) return;
	// Never enqueue a later sequence ahead of a retained, unresolved observation.
	// A record still on its way is the normal order of things and only holds this one back; a record held for review or
	// out of retries does need someone, and says so on the panel.
	for (const auto& State : Outbox->GetStatus())
		if (State.State != TEXT("delivered"))
		{
			if (State.State != TEXT("pending")) DeliveryError = TEXT("Retained survey observations are waiting for delivery or review.");
			return;
		}
	ForeFlow=FlowObservationSeconds>0.0?ForeVolumeSinceObservation/FlowObservationSeconds:0.0;
	AftFlow=FlowObservationSeconds>0.0?AftVolumeSinceObservation/FlowObservationSeconds:0.0;
	TSharedRef<FJsonObject> Event = MakeObservation();
	// Nothing new happened: nothing is registered (the flow totals keep accumulating until something does).
	if (LastRegisteredObservation.IsValid() && !ActivityDiffers(MakeShared<FJsonValueObject>(Event),
		MakeShared<FJsonValueObject>(LastRegisteredObservation.ToSharedRef()), FStringView())) { ++SkippedIdleObservations; return; }
	if (!Outbox->EnqueueVesselSurveyObservation(Event,DeliveryError)) return;
	LastRegisteredObservation = Event;
	ForeVolumeSinceObservation=AftVolumeSinceObservation=FlowObservationSeconds=0.0;
	PendingEventId = Event->GetStringField(TEXT("eventId"));
	PendingPhaseIndex=PhaseIndex; PendingPhaseStatus=PhaseStatus;
	FDateTime::ParseIso8601(*Event->GetStringField(TEXT("observedAt")),PendingObservedAt);
}

void UFreqVesselSurveyComponent::PumpObservations()
{
	if (!Outbox) return;
	const TWeakObjectPtr<UFreqVesselSurveyComponent> Weak(this);
	FString Error;
	Outbox->Pump([Weak](const FFreqDraftSurveyReply& Reply)
	{
		if (auto* Self = Weak.Get())
		{
			if (Reply.bSucceeded)
			{
				if (Self->PendingEventId == Reply.EventId)
				{
					Self->PendingEventId.Reset(); ++Self->Sequence; ++Self->StoredObservationCount;
					Self->LastObservationWorldSeconds=Self->GetWorld()?Self->GetWorld()->GetTimeSeconds():-1.0;
					Self->LastStoredObservedAt=Self->PendingObservedAt;
					if (Self->PendingPhaseIndex==Self->PhaseIndex)
					{
						if (Self->PendingPhaseStatus==TEXT("running")) Self->bRunningStored=true;
						if (Self->PendingPhaseStatus==TEXT("complete") && !Self->HasFault())
						{
							if (Self->PhaseIndex==5) Self->bFinalStored=true;
							else Self->AdvancePhase();
						}
					}
				}
				Self->DeliveryError.Reset();
				FString ArchiveError;
				if (!Self->Outbox->ArchiveDelivered(ArchiveError)) Self->DeliveryError = ArchiveError;
			}
			else if (Reply.HttpStatus != 404) Self->DeliveryError = Reply.ErrorMessage;
		}
	},Error);
	if (!Error.IsEmpty() && Error != TEXT("The shared HTTP client is busy.")) DeliveryError = Error;
}

void UFreqVesselSurveyComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	FString Error;
	if (Outbox) Outbox->Cancel(Error);
	Outbox.Reset(); Client.Reset();
	Super::EndPlay(Reason);
}
