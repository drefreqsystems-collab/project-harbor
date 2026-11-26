// Copyright FREQ Systems. All Rights Reserved.
#include "FreqVesselHydrostatics.h"

#include "Engine/StaticMesh.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshResources.h"

namespace
{
	constexpr double GeometryToleranceCm = 0.02;
	constexpr double PlaneToleranceCm = 0.001;
	constexpr double MinimumVolumeCm3 = 0.001;

	FVector Normal(const FPlane& P) { return FVector(P.X, P.Y, P.Z); }
	FPlane Reverse(const FPlane& P) { return FPlane(-P.X, -P.Y, -P.Z, -P.W); }

	void AddPlane(TArray<FPlane>& Planes, const FPlane& Input)
	{
		const double Length = Normal(Input).Size();
		if (!FMath::IsFinite(Length) || Length < 1.e-10) return;
		const FPlane P(Input.X / Length, Input.Y / Length, Input.Z / Length, Input.W / Length);
		for (FPlane& Existing : Planes)
		{
			if (Normal(P).Equals(Normal(Existing), 1.e-7))
			{
				if (P.W < Existing.W) Existing = P;
				return;
			}
		}
		Planes.Add(P);
	}

	TArray<FVector> FaceVertices(const FFreqHydroConvexCell& Cell, const FPlane& Plane)
	{
		TArray<FVector> Face;
		FVector Center = FVector::ZeroVector;
		for (const FVector& Vertex : Cell.Vertices)
		{
			if (FMath::Abs(Plane.PlaneDot(Vertex)) <= PlaneToleranceCm * 4.0)
			{
				Face.Add(Vertex);
				Center += Vertex;
			}
		}
		if (Face.Num() < 3) return {};
		Center /= Face.Num();
		const FVector N = Normal(Plane);
		const FVector U = FVector::CrossProduct(N, FMath::Abs(N.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector).GetSafeNormal();
		const FVector V = FVector::CrossProduct(N, U);
		Face.Sort([Center, U, V](const FVector& A, const FVector& B)
		{
			return FMath::Atan2(FVector::DotProduct(A - Center, V), FVector::DotProduct(A - Center, U))
				< FMath::Atan2(FVector::DotProduct(B - Center, V), FVector::DotProduct(B - Center, U));
		});
		return Face;
	}

	FFreqHydroConvexCell BoxCell(const FBox& Box)
	{
		FFreqHydroConvexCell Cell;
		FreqVesselHydrostatics::BuildConvexCell({
			FPlane(1, 0, 0, Box.Max.X), FPlane(-1, 0, 0, -Box.Min.X),
			FPlane(0, 1, 0, Box.Max.Y), FPlane(0, -1, 0, -Box.Min.Y),
			FPlane(0, 0, 1, Box.Max.Z), FPlane(0, 0, -1, -Box.Min.Z)}, Cell);
		return Cell;
	}

	bool ClipCell(const FFreqHydroConvexCell& Cell, const FPlane& Plane, FFreqHydroConvexCell& Out)
	{
		TArray<FPlane> Planes = Cell.Planes;
		AddPlane(Planes, Plane);
		return FreqVesselHydrostatics::BuildConvexCell(Planes, Out);
	}

	// A convex difference is partitioned by the cutter's planes. Each emitted
	// outside piece is disjoint from later pieces; no volume is counted twice.
	TArray<FFreqHydroConvexCell> SubtractCell(const FFreqHydroConvexCell& Cell, const FFreqHydroConvexCell& Cutter)
	{
		TArray<FFreqHydroConvexCell> Pieces;
		FFreqHydroConvexCell Remainder = Cell;
		for (const FPlane& Plane : Cutter.Planes)
		{
			FFreqHydroConvexCell Outside;
			if (ClipCell(Remainder, Reverse(Plane), Outside)) Pieces.Add(MoveTemp(Outside));
			FFreqHydroConvexCell Inside;
			if (!ClipCell(Remainder, Plane, Inside)) return Pieces;
			Remainder = MoveTemp(Inside);
		}
		return Pieces;
	}

	bool AddDisjointUnion(TArray<FFreqHydroConvexCell>& Union, const FFreqHydroConvexCell& Addition, int32 MaximumCells = 128)
	{
		TArray<FFreqHydroConvexCell> Remaining{Addition};
		for (const FFreqHydroConvexCell& Existing : Union)
		{
			TArray<FFreqHydroConvexCell> Next;
			for (const FFreqHydroConvexCell& Piece : Remaining) Next.Append(SubtractCell(Piece, Existing));
			Remaining = MoveTemp(Next);
			if (Remaining.IsEmpty()) return true;
			if (Remaining.Num() + Union.Num() > MaximumCells) return false;
		}
		Union.Append(MoveTemp(Remaining));
		return true;
	}

	struct FTriangle
	{
		FVector P[3];
		FName Material;
	};

	struct FMeshPart
	{
		FName Material;
		FBox Bounds = FBox(ForceInit);
		TArray<FTriangle> Triangles;
		FFreqHydroConvexCell Cell;
		bool bClosedConvex = false;
	};

	bool ExtractTriangles(UStaticMesh* Mesh, TArray<FTriangle>& Out, FString& Failure)
	{
		if (!Mesh) { Failure = TEXT("Hull mesh is missing."); return false; }
		if (const FMeshDescription* Description = Mesh->GetMeshDescription(0))
		{
			const auto Positions = Description->GetVertexPositions();
			const auto Slots = FStaticMeshConstAttributes(*Description).GetPolygonGroupMaterialSlotNames();
			for (const FTriangleID TriangleID : Description->Triangles().GetElementIDs())
			{
				const auto Vertices = Description->GetTriangleVertices(TriangleID);
				FTriangle Triangle;
				Triangle.Material = Slots[Description->GetTrianglePolygonGroup(TriangleID)];
				for (int32 I = 0; I < 3; ++I) Triangle.P[I] = FVector(Positions[Vertices[I]]);
				Out.Add(Triangle);
			}
		}
		else
		{
			const FStaticMeshRenderData* Data = Mesh->GetRenderData();
			if (!Data || Data->LODResources.IsEmpty())
			{
				Failure = TEXT("Hull source triangles and runtime mesh data are unavailable."); return false;
			}
			const FStaticMeshLODResources& LOD = Data->LODResources[0];
			const FPositionVertexBuffer& Positions = LOD.VertexBuffers.PositionVertexBuffer;
			if (!Positions.GetAllowCPUAccess() || !LOD.IndexBuffer.GetAllowCPUAccess()
				|| Positions.GetNumVertices() == 0 || LOD.IndexBuffer.GetNumIndices() == 0 || LOD.IndexBuffer.GetIndexDataSize() == 0)
			{
				Failure = TEXT("Hull runtime triangles are not available for CPU measurement."); return false;
			}
			for (const FStaticMeshSection& Section : LOD.Sections)
			{
				if (uint64(Section.FirstIndex) + uint64(Section.NumTriangles) * 3 > uint64(LOD.IndexBuffer.GetNumIndices()))
				{
					Failure = TEXT("Hull triangle section exceeds the available index data."); return false;
				}
				if (!Mesh->GetStaticMaterials().IsValidIndex(Section.MaterialIndex))
				{
					Failure = TEXT("Hull triangle material provenance is missing."); return false;
				}
				for (uint32 Index = Section.FirstIndex; Index < Section.FirstIndex + Section.NumTriangles * 3; Index += 3)
				{
					FTriangle Triangle;
					Triangle.Material = Mesh->GetStaticMaterials()[Section.MaterialIndex].MaterialSlotName;
					for (int32 I = 0; I < 3; ++I)
					{
						const uint32 Vertex = LOD.IndexBuffer.GetIndex(Index + I);
						if (Vertex >= Positions.GetNumVertices()) { Failure = TEXT("Hull triangle index is invalid."); return false; }
						Triangle.P[I] = FVector(Positions.VertexPosition(Vertex));
					}
					Out.Add(Triangle);
				}
			}
		}
		if (Out.IsEmpty()) { Failure = TEXT("Hull has no measurable triangles."); return false; }
		for (const FTriangle& Triangle : Out)
		for (const FVector& P : Triangle.P)
		{
			if (P.ContainsNaN() || P.GetAbsMax() > 100000.0)
			{
				Failure = TEXT("Hull contains non-finite or unsupported native geometry coordinates."); return false;
			}
		}
		return true;
	}

	FIntVector PointKey(const FVector& P)
	{
		return FIntVector(FMath::RoundToInt(P.X * 1000.0), FMath::RoundToInt(P.Y * 1000.0), FMath::RoundToInt(P.Z * 1000.0));
	}

	bool MakePartCell(FMeshPart& Part)
	{
		TMap<FIntVector, int32> PointIndices;
		TArray<FVector> Points;
		TMap<uint64, int32> EdgeCounts;
		for (const FTriangle& Triangle : Part.Triangles)
		{
			int32 Indices[3];
			for (int32 I = 0; I < 3; ++I)
			{
				const FIntVector Key = PointKey(Triangle.P[I]);
				if (const int32* Existing = PointIndices.Find(Key)) Indices[I] = *Existing;
				else { Indices[I] = Points.Add(Triangle.P[I]); PointIndices.Add(Key, Indices[I]); }
			}
			for (int32 I = 0; I < 3; ++I)
			{
				const uint32 A = FMath::Min(Indices[I], Indices[(I + 1) % 3]);
				const uint32 B = FMath::Max(Indices[I], Indices[(I + 1) % 3]);
				++EdgeCounts.FindOrAdd((uint64(A) << 32) | B);
			}
		}
		for (const auto& Edge : EdgeCounts) if (Edge.Value != 2) return false;
		FVector Center = FVector::ZeroVector;
		for (const FVector& P : Points) Center += P;
		if (Points.Num() < 4) return false;
		Center /= Points.Num();
		TArray<FPlane> Planes;
		for (const FTriangle& Triangle : Part.Triangles)
		{
			FVector N = FVector::CrossProduct(Triangle.P[1] - Triangle.P[0], Triangle.P[2] - Triangle.P[0]).GetSafeNormal();
			if (N.IsNearlyZero()) return false;
			if (FVector::DotProduct(N, Center - Triangle.P[0]) > 0) N *= -1.0;
			const FPlane P(N, FVector::DotProduct(N, Triangle.P[0]));
			for (const FVector& Vertex : Points) if (P.PlaneDot(Vertex) > GeometryToleranceCm) return false;
			AddPlane(Planes, P);
		}
		return FreqVesselHydrostatics::BuildConvexCell(Planes, Part.Cell);
	}

	TArray<FMeshPart> SplitParts(const TArray<FTriangle>& Triangles, const FName Material)
	{
		TArray<int32> Selected;
		TMap<FIntVector, TArray<int32>> AtPoint;
		for (int32 Index = 0; Index < Triangles.Num(); ++Index)
		{
			if (Triangles[Index].Material != Material) continue;
			Selected.Add(Index);
			for (const FVector& P : Triangles[Index].P) AtPoint.FindOrAdd(PointKey(P)).Add(Index);
		}
		TSet<int32> Visited;
		TArray<FMeshPart> Parts;
		for (const int32 Start : Selected)
		{
			if (Visited.Contains(Start)) continue;
			FMeshPart Part;
			Part.Material = Material;
			TArray<int32> Queue{Start};
			Visited.Add(Start);
			for (int32 Cursor = 0; Cursor < Queue.Num(); ++Cursor)
			{
				const FTriangle& Triangle = Triangles[Queue[Cursor]];
				Part.Triangles.Add(Triangle);
				for (const FVector& P : Triangle.P)
				{
					Part.Bounds += P;
					for (const int32 Neighbour : AtPoint.FindChecked(PointKey(P)))
					{
						if (!Visited.Contains(Neighbour)) { Visited.Add(Neighbour); Queue.Add(Neighbour); }
					}
				}
			}
			Part.bClosedConvex = MakePartCell(Part);
			Parts.Add(MoveTemp(Part));
		}
		return Parts;
	}

	bool SplitHopperInterior(const TArray<FTriangle>& Triangles, TArray<FMeshPart>& OutParts, FString& Failure)
	{
		// The separate authored floor and slope slabs share corner positions.
		// Position connectivity therefore joins them into a nonconvex assembly,
		// even when their actual individual triangle surfaces are closed. Match
		// each triangle to the v3 source solid's vertex signature instead. These
		// signatures select existing triangles; they never construct missing faces.
		struct FSignature
		{
			FString Name;
			TArray<FVector> Vertices;
		};
		TArray<FSignature> Signatures;
		const auto AddBoxSignature = [&Signatures](const FString& Name, const FVector& Min, const FVector& Max)
		{
			FSignature Signature;
			Signature.Name = Name;
			for (const double X : {Min.X, Max.X})
			for (const double Y : {Min.Y, Max.Y})
			for (const double Z : {Min.Z, Max.Z}) Signature.Vertices.Add(FVector(X, Y, Z));
			Signatures.Add(MoveTemp(Signature));
		};
		AddBoxSignature(TEXT("floor"), FVector(-2260, -580, 90), FVector(2260, 580, 102));
		for (const double Sign : {1.0, -1.0})
		{
			FSignature Side;
			Side.Name = Sign > 0 ? TEXT("port slope") : TEXT("starboard slope");
			for (const double X : {-2350.0, 2350.0})
			for (const double Y : {652.0, 670.0}) Side.Vertices.Add(FVector(X, Sign * Y, 580));
			for (const double X : {-2260.0, 2260.0})
			for (const double Y : {562.0, 580.0}) Side.Vertices.Add(FVector(X, Sign * Y, 102));
			Signatures.Add(MoveTemp(Side));
			FSignature End;
			End.Name = Sign > 0 ? TEXT("forward slope") : TEXT("aft slope");
			for (const double X : {2332.0, 2350.0})
			for (const double Y : {-670.0, 670.0}) End.Vertices.Add(FVector(Sign * X, Y, 580));
			for (const double X : {2242.0, 2260.0})
			for (const double Y : {-580.0, 580.0}) End.Vertices.Add(FVector(Sign * X, Y, 102));
			Signatures.Add(MoveTemp(End));
		}
		for (const double X : {-1400.0, -700.0, 0.0, 700.0, 1400.0})
			AddBoxSignature(FString::Printf(TEXT("rib at %.0f cm"), X), FVector(X - 6, -650, 110), FVector(X + 6, 650, 570));
		TArray<FMeshPart> Selected;
		Selected.SetNum(Signatures.Num());
		const FName Material(TEXT("M_FREQ_HopperHold_Interior"));
		for (const FTriangle& Triangle : Triangles)
		{
			if (Triangle.Material != Material) continue;
			int32 Match = INDEX_NONE;
			for (int32 I = 0; I < Signatures.Num(); ++I)
			{
				bool bMatches = true;
				for (const FVector& P : Triangle.P)
					bMatches &= Signatures[I].Vertices.ContainsByPredicate([&P](const FVector& Expected) { return P.Equals(Expected, GeometryToleranceCm); });
				if (!bMatches) continue;
				if (Match != INDEX_NONE)
				{
					Failure = TEXT("An interior triangle has ambiguous authored panel membership; usable hold volume is unavailable.");
					return false;
				}
				Match = I;
			}
			if (Match == INDEX_NONE)
			{
				Failure = TEXT("An interior triangle does not match the actual v3 floor, slopes or ribs; usable hold volume is unavailable.");
				return false;
			}
			FMeshPart& Part = Selected[Match];
			Part.Material = Material;
			Part.Triangles.Add(Triangle);
			for (const FVector& P : Triangle.P) Part.Bounds += P;
		}
		for (int32 I = 0; I < Selected.Num(); ++I)
		{
			FMeshPart& Part = Selected[I];
			if (Part.Triangles.IsEmpty()) continue; // Runtime owners may remove the floor or complete ribs.
			bool bAllCornersPresent = true;
			for (const FVector& Expected : Signatures[I].Vertices)
			{
				bool bFound = false;
				for (const FTriangle& Triangle : Part.Triangles)
				for (const FVector& P : Triangle.P) bFound |= P.Equals(Expected, GeometryToleranceCm);
				bAllCornersPresent &= bFound;
			}
			Part.bClosedConvex = bAllCornersPresent && MakePartCell(Part);
			if (!Part.bClosedConvex)
			{
				Failure = FString::Printf(TEXT("Actual hopper %s triangles do not form a closed convex panel; missing geometry is not reconstructed."), *Signatures[I].Name);
				return false;
			}
			OutParts.Add(MoveTemp(Part));
		}
		return true;
	}

	const FMeshPart* FindPart(const TArray<FMeshPart>& Parts, const FVector& Min, const FVector& Max)
	{
		const FMeshPart* Match = nullptr;
		for (const FMeshPart& Part : Parts)
		{
			if (Part.Bounds.Min.Equals(Min, GeometryToleranceCm) && Part.Bounds.Max.Equals(Max, GeometryToleranceCm))
			{
				if (Match || !Part.bClosedConvex) return nullptr;
				Match = &Part;
			}
		}
		return Match;
	}

	bool SameBox(const FBox& A, const FBox& B)
	{
		return A.Min.Equals(B.Min, GeometryToleranceCm) && A.Max.Equals(B.Max, GeometryToleranceCm);
	}

	bool InwardCavityPlane(const FMeshPart& Slope, const FVector& TowardCenter, FPlane& Out)
	{
		int32 Count = 0;
		for (const FPlane& Plane : Slope.Cell.Planes)
		{
			if (FVector::DotProduct(Normal(Plane), TowardCenter) > 0.9)
			{
				Out = Reverse(Plane);
				++Count;
			}
		}
		return Count == 1;
	}

	bool ReadDeckPanels(const TArray<FTriangle>& Triangles, TArray<FMeshPart>& Out, FString& Failure)
	{
		// Actual authored deck, walkway, coaming and open cap boxes. Selection
		// signatures only: all eight corners and closed measured faces are required.
		const TArray<FBox> Signatures = {
			FBox(FVector(-2350,670,566),FVector(2350,810,580)),
			FBox(FVector(-2350,-810,566),FVector(2350,-670,580)),
			FBox(FVector(2350,-810,566),FVector(2928,810,580)),
			FBox(FVector(-2928,-810,566),FVector(-2350,810,580)),
			FBox(FVector(-2366,670,580),FVector(2366,686,690)),
			FBox(FVector(-2366,-686,580),FVector(2366,-670,690)),
			FBox(FVector(2350,-670,580),FVector(2366,670,690)),
			FBox(FVector(-2366,-670,580),FVector(-2350,670,690)),
			FBox(FVector(-2370,666,684),FVector(2370,690,694)),
			FBox(FVector(-2370,-690,684),FVector(2370,-666,694)),
			FBox(FVector(2346,-666,684),FVector(2370,666,694)),
			FBox(FVector(-2370,-666,684),FVector(-2346,666,694))};
		Out.SetNum(Signatures.Num());
		const FName Material(TEXT("M_FREQ_HopperDeck_Weathered"));
		for (const FTriangle& Triangle : Triangles)
		{
			if (Triangle.Material != Material) continue;
			int32 Match = INDEX_NONE;
			for (int32 I=0; I<Signatures.Num(); ++I)
			{
				const FBox& B = Signatures[I];
				bool bMatches = true;
				for (const FVector& P : Triangle.P)
				for (int32 Axis=0; Axis<3; ++Axis)
					bMatches &= FMath::IsNearlyEqual(P[Axis],B.Min[Axis],GeometryToleranceCm)
						|| FMath::IsNearlyEqual(P[Axis],B.Max[Axis],GeometryToleranceCm);
				if (!bMatches) continue;
				if (Match != INDEX_NONE) { Failure=TEXT("Deck panel triangle ownership is ambiguous."); return false; }
				Match=I;
			}
			if (Match==INDEX_NONE) { Failure=TEXT("Actual deck material contains an unsupported panel; structure volume is unavailable."); return false; }
			FMeshPart& Part=Out[Match];
			Part.Material=Material; Part.Triangles.Add(Triangle);
			for (const FVector& P : Triangle.P) Part.Bounds+=P;
		}
		for (int32 I=0; I<Out.Num(); ++I)
		{
			FMeshPart& Part=Out[I];
			Part.bClosedConvex=MakePartCell(Part);
			if (!Part.bClosedConvex || !SameBox(Part.Bounds,Signatures[I]) || Part.Cell.Vertices.Num()!=8)
			{
				Failure=FString::Printf(TEXT("Actual deck panel %d lacks its complete measured closed box surface."),I);
				return false;
			}
		}
		return true;
	}

	bool ThinMeasuredPlate(const FFreqHydroConvexCell& Literal, double GaugeCm, FFreqHydroConvexCell& Out)
	{
		FBox B(ForceInit);
		for (const FVector& P : Literal.Vertices) B+=P;
		const FVector Size=B.GetSize();
		const int32 Axis=Size.X<Size.Y && Size.X<Size.Z ? 0 : Size.Y<Size.Z ? 1 : 2;
		FVector Direction=FVector::ZeroVector; Direction[Axis]=1.0;
		const FPlane* Face=nullptr; const FPlane* Opposite=nullptr;
		for (const FPlane& Plane : Literal.Planes)
			if (FVector::DotProduct(Normal(Plane),Direction)>0.9)
			{ if (Face) return false; Face=&Plane; }
		if (!Face) return false;
		for (const FPlane& Plane : Literal.Planes)
			if (Normal(Plane).Equals(-Normal(*Face),1.e-7)) { if (Opposite) return false; Opposite=&Plane; }
		if (!Opposite || GaugeCm>Face->W+Opposite->W+GeometryToleranceCm) return false;
		const double Mid=(Face->W-Opposite->W)*0.5;
		TArray<FPlane> Planes=Literal.Planes;
		const FVector N=Normal(*Face);
		AddPlane(Planes,FPlane(N,Mid+GaugeCm*0.5));
		AddPlane(Planes,FPlane(-N,-Mid+GaugeCm*0.5));
		return FreqVesselHydrostatics::BuildConvexCell(Planes,Out);
	}

	void BuildStructureGeometry(const TArray<FMeshPart>& Steel, const TArray<FMeshPart>& Interior,
		const TArray<FMeshPart>& Deck, const FBox& FloorBounds, bool bHasMeshFloor,
		double GaugeCm, FFreqVesselHydrostaticsGeometry& Result)
	{
		Result.StructurePlateGaugeCm=GaugeCm;
		if (!FMath::IsFinite(GaugeCm) || GaugeCm<=0.0)
		{ Result.StructureFailure=TEXT("A finite positive configured structural plate gauge is required."); return; }
		TArray<FFreqHydroConvexCell> RawUnion, MaterialUnion;
		const auto AddPart=[&](const FFreqHydroConvexCell& Literal, bool bRake)
		{
			if (!AddDisjointUnion(RawUnion,Literal,2048)) return false;
			if (bRake)
			{
				// Closed outer rake surfaces delimit a modeled hollow shell, not a
				// solid block of steel. Inward plane offsets use explicit gauge.
				TArray<FPlane> InnerPlanes=Literal.Planes;
				for (FPlane& Plane : InnerPlanes) Plane.W-=GaugeCm;
				FFreqHydroConvexCell Air;
				if (!FreqVesselHydrostatics::BuildConvexCell(InnerPlanes,Air)) return false;
				for (const FFreqHydroConvexCell& Shell : SubtractCell(Literal,Air))
					if (!AddDisjointUnion(MaterialUnion,Shell,2048)) return false;
			}
			else
			{
				FFreqHydroConvexCell Plate;
				if (!ThinMeasuredPlate(Literal,GaugeCm,Plate) || !AddDisjointUnion(MaterialUnion,Plate,2048)) return false;
			}
			return true;
		};
		int32 CoreCount=0,RakeCount=0;
		for (const FMeshPart& Part : Steel)
		{
			if (Part.Bounds.Min.Z>=580.0-GeometryToleranceCm) continue; // Mooring fittings and decorative deck seams.
			++CoreCount;
			const bool bRake=Part.Bounds.Min.X>=2520.0-GeometryToleranceCm || Part.Bounds.Max.X<=-2520.0+GeometryToleranceCm;
			RakeCount+=bRake ? 1 : 0;
			if (!Part.bClosedConvex || !AddPart(Part.Cell,bRake))
			{ Result.StructureFailure=TEXT("Measured hull plate/rake cannot support the configured shell gauge or disjoint material union."); return; }
		}
		if (CoreCount!=9 || RakeCount!=2)
		{ Result.StructureFailure=TEXT("Nine measured hull plates, bulkheads and rakes are required for the structural interpretation."); return; }
		for (const TArray<FMeshPart>* Parts : {&Interior,&Deck})
		for (const FMeshPart& Part : *Parts)
		{
			if (!Part.bClosedConvex || !AddPart(Part.Cell,false))
			{ Result.StructureFailure=TEXT("Measured floor, slope, rib or deck panel cannot support the configured thin-plate material union."); return; }
		}
		if (!bHasMeshFloor && !AddPart(BoxCell(FloorBounds),false))
		{ Result.StructureFailure=TEXT("Measured replacement floor cannot support the configured structural gauge."); return; }
		FVector Moment=FVector::ZeroVector;
		for (const FFreqHydroConvexCell& Cell : RawUnion) Result.RawStructureSolidVolumeM3+=FreqVesselHydrostatics::VolumeCm3(Cell)/1.e6;
		for (const FFreqHydroConvexCell& Cell : MaterialUnion)
		{
			FVector Center;
			const double Volume=FreqVesselHydrostatics::VolumeCm3(Cell,&Center)/1.e6;
			Result.StructureVolumeM3+=Volume; Moment+=Volume*Center;
		}
		if (!FMath::IsFinite(Result.StructureVolumeM3) || Result.StructureVolumeM3<=0.0
			|| Result.StructureVolumeM3>=Result.RawStructureSolidVolumeM3 || Moment.ContainsNaN())
		{ Result.StructureFailure=TEXT("Derived material volume/centroid is not a finite positive subset of the measured rendered structure."); return; }
		Result.StructureCenterOfMassLocalCm=Moment/Result.StructureVolumeM3;
		Result.StructureMethod=FString::Printf(TEXT("Actual measured v3 structural panels with %.6f cm configured uniform plate gauge about measured opposing-face mid-surfaces; measured rakes interpreted as hollow inward-offset shells. Exact disjoint convex union removes material overlap. Literal oversized render-solid union %.9f m3 is diagnostic only, never displacement or steel mass. Includes the actual present floor, slopes, ribs, bottom, sides, bulkheads, weather decks, walkways, coamings and caps. Excludes rubber, paint/draft markers, decorative seams, mooring fittings, unmodeled tank walls/equipment and separately supplied runtime obstructions; these require explicit other weight if represented. Simplified simulation structure, not an authored plate schedule or certified vessel."),GaugeCm,Result.RawStructureSolidVolumeM3);
		Result.StructureFailure.Reset();
		Result.bStructureMassGeometryValid=true;
	}

	bool ValidTransform(const FTransform& Transform)
	{
		return !Transform.ContainsNaN() && Transform.GetScale3D().Equals(FVector::OneVector, 1.e-6)
			&& Transform.GetRotation().IsNormalized();
	}
}

bool FreqVesselHydrostatics::BuildConvexCell(const TArray<FPlane>& OutwardPlanes, FFreqHydroConvexCell& OutCell)
{
	OutCell = {};
	for (const FPlane& Plane : OutwardPlanes)
	{
		if (!FMath::IsFinite(Plane.W) || Normal(Plane).ContainsNaN() || Normal(Plane).Size() < 1.e-10) return false;
		AddPlane(OutCell.Planes, Plane);
	}
	if (OutCell.Planes.Num() < 4 || OutCell.Planes.Num() > 64) return false;
	for (int32 I = 0; I < OutCell.Planes.Num(); ++I)
	for (int32 J = I + 1; J < OutCell.Planes.Num(); ++J)
	for (int32 K = J + 1; K < OutCell.Planes.Num(); ++K)
	{
		const FPlane& A = OutCell.Planes[I]; const FPlane& B = OutCell.Planes[J]; const FPlane& C = OutCell.Planes[K];
		const FVector NA = Normal(A), NB = Normal(B), NC = Normal(C);
		const double Denominator = FVector::DotProduct(NA, FVector::CrossProduct(NB, NC));
		if (FMath::Abs(Denominator) < 1.e-10) continue;
		const FVector P = (A.W * FVector::CrossProduct(NB, NC) + B.W * FVector::CrossProduct(NC, NA) + C.W * FVector::CrossProduct(NA, NB)) / Denominator;
		if (P.ContainsNaN()) continue;
		bool bInside = true;
		for (const FPlane& Plane : OutCell.Planes) if (Plane.PlaneDot(P) > PlaneToleranceCm) { bInside = false; break; }
		if (!bInside) continue;
		bool bDuplicate = false;
		for (const FVector& Existing : OutCell.Vertices) if (P.Equals(Existing, PlaneToleranceCm)) { bDuplicate = true; break; }
		if (!bDuplicate) OutCell.Vertices.Add(P);
	}
	if (OutCell.Vertices.Num() < 4 || VolumeCm3(OutCell) <= MinimumVolumeCm3) { OutCell = {}; return false; }
	// An unbounded plane intersection must not become an invented finite hull
	// merely because some plane triples produced vertices. Every face edge of
	// a bounded convex solid is shared by exactly two supporting faces.
	TMap<uint64, int32> EdgeCounts;
	for (const FPlane& Plane : OutCell.Planes)
	{
		const TArray<FVector> Face = FaceVertices(OutCell, Plane);
		for (int32 I = 0; I < Face.Num(); ++I)
		{
			const int32 A = OutCell.Vertices.IndexOfByPredicate([&](const FVector& P) { return P.Equals(Face[I], PlaneToleranceCm); });
			const int32 B = OutCell.Vertices.IndexOfByPredicate([&](const FVector& P) { return P.Equals(Face[(I + 1) % Face.Num()], PlaneToleranceCm); });
			if (A == INDEX_NONE || B == INDEX_NONE || A == B) { OutCell = {}; return false; }
			++EdgeCounts.FindOrAdd((uint64(FMath::Min(A, B)) << 32) | uint32(FMath::Max(A, B)));
		}
	}
	for (const auto& Edge : EdgeCounts) if (Edge.Value != 2) { OutCell = {}; return false; }
	return true;
}

double FreqVesselHydrostatics::VolumeCm3(const FFreqHydroConvexCell& Cell, FVector* OutCentroidCm)
{
	if (OutCentroidCm) *OutCentroidCm = FVector::ZeroVector;
	if (Cell.Vertices.Num() < 4) return 0.0;
	FVector Interior = FVector::ZeroVector;
	for (const FVector& P : Cell.Vertices) Interior += P;
	Interior /= Cell.Vertices.Num();
	double Volume = 0.0;
	FVector FirstMoment = FVector::ZeroVector;
	for (const FPlane& Plane : Cell.Planes)
	{
		const TArray<FVector> Face = FaceVertices(Cell, Plane);
		for (int32 I = 1; I + 1 < Face.Num(); ++I)
		{
			const double V = FMath::Abs(FVector::DotProduct(Face[0] - Interior,
				FVector::CrossProduct(Face[I] - Interior, Face[I + 1] - Interior))) / 6.0;
			Volume += V;
			FirstMoment += V * (Interior + Face[0] + Face[I] + Face[I + 1]) / 4.0;
		}
	}
	if (OutCentroidCm && Volume > MinimumVolumeCm3) *OutCentroidCm = FirstMoment / Volume;
	return Volume;
}

FFreqVesselHydrostaticsGeometry FreqVesselHydrostatics::BuildImportedHopper(
	UStaticMesh* Mesh, const TOptional<FBox>& ReplacementFloorBoundsLocalCm, double ModeledStructurePlateGaugeCm)
{
	FFreqVesselHydrostaticsGeometry Result;
	Result.Source = Mesh ? Mesh->GetPathName() : TEXT("missing hull mesh");
	Result.StructureFailure = TEXT("Complete measured hull, floor, slopes and deck surfaces have not been validated for a structural interpretation.");
	Result.RawHullFailure = TEXT("No verified closed raw displacement surface; assembled steel solid volume is not a hull displacement measurement.");
	Result.Method = TEXT("Measured v3 plate/rake convex cells; central enclosed volume sealed only across measured bottom-to-side seams; exact disjoint convex clipping. Raw steel assembly is not a watertight displacement surface. Flat-water simulation model; no field calibration, density, lightship, CG or ballast properties supplied.");
	TArray<FTriangle> Triangles;
	FString Failure;
	if (!ExtractTriangles(Mesh, Triangles, Failure))
	{
		Result.HullFailure = Result.StationFailure = Result.HoldFailure = Failure;
		return Result;
	}

	// These bounds are validation signatures from the actual authored v3 source,
	// whose FBX SHA256 is 8f9e35bd83935f14236977a003c406fe1d72728da95a949af9d5f9ab2bdf715c.
	// Calculations below use measured vertices/planes, never these signatures as a fallback.
	const TArray<FMeshPart> Steel = SplitParts(Triangles, TEXT("M_FREQ_HopperHull_Steel"));
	const FMeshPart* Bottom = FindPart(Steel, FVector(-2832, -790, 0), FVector(2832, 790, 20));
	const FMeshPart* LowerP = FindPart(Steel, FVector(-2736, 792, 0), FVector(2736, 810, 220.4));
	const FMeshPart* LowerS = FindPart(Steel, FVector(-2736, -810, 0), FVector(2736, -792, 220.4));
	const FMeshPart* UpperP = FindPart(Steel, FVector(-2736, 792, 212.4), FVector(2736, 810, 580));
	const FMeshPart* UpperS = FindPart(Steel, FVector(-2736, -810, 212.4), FVector(2736, -792, 580));
	const FMeshPart* Bow = FindPart(Steel, FVector(2520, -810, 0), FVector(3000, 810, 580));
	const FMeshPart* Stern = FindPart(Steel, FVector(-3000, -810, 0), FVector(-2520, 810, 580));
	const FMeshPart* BulkheadF = FindPart(Steel, FVector(2350, -670, 90), FVector(2368, 670, 580));
	const FMeshPart* BulkheadA = FindPart(Steel, FVector(-2368, -670, 90), FVector(-2350, 670, 580));
	bool bUnknownSubDeckSteel = false;
	for (const FMeshPart& Part : Steel)
	{
		if (Part.Bounds.Min.Z >= 580.0 - GeometryToleranceCm) continue;
		bUnknownSubDeckSteel |= &Part != Bottom && &Part != LowerP && &Part != LowerS && &Part != UpperP
			&& &Part != UpperS && &Part != Bow && &Part != Stern && &Part != BulkheadF && &Part != BulkheadA;
	}
	if (!Bottom || !LowerP || !LowerS || !UpperP || !UpperS || !Bow || !Stern || bUnknownSubDeckSteel)
	{
		Result.HullFailure = TEXT("Actual bottom, side plating or rake triangles do not match the validated v3 exterior layout; no enclosed hull volume inferred.");
	}
	else
	{
		const double PortSeam = LowerP->Bounds.Min.Y - Bottom->Bounds.Max.Y;
		const double StarboardSeam = Bottom->Bounds.Min.Y - LowerS->Bounds.Max.Y;
		Result.MaximumBridgedSeamCm = FMath::Max(PortSeam, StarboardSeam);
		Result.RawHullFailure = FString::Printf(TEXT("Raw plating has measured bottom-to-side gaps of %.3f cm port and %.3f cm starboard. The analytical envelope seals those central construction seams only."), PortSeam, StarboardSeam);
		Result.DeckLocalZCm = FMath::Min(UpperP->Bounds.Max.Z, UpperS->Bounds.Max.Z);
		// Each measured full-beam rake inboard face closes the central air volume.
		// Beyond those faces, use the real rake/plate solids only: do not seal the
		// much larger flooded pockets between their taper and the projecting sides.
		const FBox CenterBounds(FVector(Stern->Bounds.Max.X, LowerS->Bounds.Min.Y, Bottom->Bounds.Min.Z),
			FVector(Bow->Bounds.Min.X, LowerP->Bounds.Max.Y, Result.DeckLocalZCm));
		bool bSeamsSupported = PortSeam >= -GeometryToleranceCm && StarboardSeam >= -GeometryToleranceCm
			&& Result.MaximumBridgedSeamCm <= 2.0 + GeometryToleranceCm;
		for (const FMeshPart* Rake : {Bow, Stern})
		{
			const double X = Rake == Bow ? Rake->Bounds.Min.X : Rake->Bounds.Max.X;
			for (const double Y : {CenterBounds.Min.Y, CenterBounds.Max.Y})
			for (const double Z : {CenterBounds.Min.Z, CenterBounds.Max.Z})
			{
				bool bFound = false;
				for (const FVector& V : Rake->Cell.Vertices) if (V.Equals(FVector(X, Y, Z), GeometryToleranceCm)) { bFound = true; break; }
				bSeamsSupported &= bFound;
			}
		}
		if (!bSeamsSupported)
		{
			Result.HullFailure = TEXT("Measured plate seams or full-beam rake closure exceed the supported analytical closure; no displacement inferred.");
		}
		else
		{
			Result.DisplacementCells.Add(BoxCell(CenterBounds));
			bool bPartitioned = true;
			for (const FMeshPart* Part : {Bottom, LowerP, LowerS, UpperP, UpperS, Bow, Stern})
				bPartitioned &= AddDisjointUnion(Result.DisplacementCells, Part->Cell);
			Result.bAnalyticalEnvelopeValid = bPartitioned && !Result.DisplacementCells.IsEmpty();
			if (!Result.bAnalyticalEnvelopeValid) { Result.DisplacementCells.Reset(); Result.HullFailure = TEXT("Actual exterior union could not be partitioned without ambiguity."); }
		}
	}

	// White boards are isolated from safety ticks, rubber fenders and deck fittings.
	const TArray<FMeshPart> Boards = SplitParts(Triangles, TEXT("M_FREQ_HopperMarking_White"));
	const TCHAR* Names[6] = {TEXT("Forward port"), TEXT("Forward starboard"), TEXT("Middle port"), TEXT("Middle starboard"), TEXT("Aft port"), TEXT("Aft starboard")};
	int32 StationIndex = 0;
	for (const double X : {1997.5, 0.0, -1997.5})
	for (const double Y : {812.0, -812.0})
	{
		const FMeshPart* Board = FindPart(Boards, FVector(X - 35, Y - 3, 40), FVector(X + 35, Y + 3, 560));
		if (Board && Bottom)
		{
			FFreqVesselDraftStation Station;
			Station.Name = FName(Names[StationIndex]);
			const FVector Center = Board->Bounds.GetCenter();
			Station.KeelReferenceLocalCm = FVector(Center.X, Center.Y, Bottom->Bounds.Min.Z);
			Station.MarkBottomLocalCm = FVector(Center.X, Center.Y, Board->Bounds.Min.Z);
			Station.MarkTopLocalCm = FVector(Center.X, Center.Y, Board->Bounds.Max.Z);
			Result.DraftStations.Add(Station);
		}
		++StationIndex;
	}
	Result.bDraftStationsValid = Boards.Num() == 6 && Result.DraftStations.Num() == 6;
	if (!Result.bDraftStationsValid) { Result.DraftStations.Reset(); Result.StationFailure = TEXT("Six actual white draft boards and the keel reference could not all be verified."); }

	TArray<FMeshPart> Interior;
	if (!SplitHopperInterior(Triangles, Interior, Result.HoldFailure)) return Result;
	const FMeshPart* Floor = FindPart(Interior, FVector(-2260, -580, 90), FVector(2260, 580, 102));
	const FMeshPart* SlopeP = FindPart(Interior, FVector(-2350, 562, 102), FVector(2350, 670, 580));
	const FMeshPart* SlopeS = FindPart(Interior, FVector(-2350, -670, 102), FVector(2350, -562, 580));
	const FMeshPart* SlopeF = FindPart(Interior, FVector(2242, -670, 102), FVector(2350, 670, 580));
	const FMeshPart* SlopeA = FindPart(Interior, FVector(-2350, -670, 102), FVector(-2242, 670, 580));
	FBox FloorBounds(ForceInit);
	if (Floor) FloorBounds = Floor->Bounds;
	else if (ReplacementFloorBoundsLocalCm.IsSet()
		&& SameBox(ReplacementFloorBoundsLocalCm.GetValue(), FBox(FVector(-2260, -580, 90), FVector(2260, 580, 102))))
		FloorBounds = ReplacementFloorBoundsLocalCm.GetValue();
	if (!FloorBounds.IsValid || !SlopeP || !SlopeS || !SlopeF || !SlopeA)
	{
		Result.HoldFailure = TEXT("Actual hopper slopes or full measured floor support are unavailable; rectangular hold capacity is not substituted.");
		return Result;
	}
	TArray<FPlane> CavityPlanes;
	bool bSlopePlanesValid = true;
	const FMeshPart* Slopes[4] = {SlopeP, SlopeS, SlopeF, SlopeA};
	const FVector Directions[4] = {FVector(0, -1, 0), FVector(0, 1, 0), FVector(-1, 0, 0), FVector(1, 0, 0)};
	for (int32 I = 0; I < 4; ++I)
	{
		FPlane Plane(ForceInit);
		bSlopePlanesValid &= InwardCavityPlane(*Slopes[I], Directions[I], Plane);
		CavityPlanes.Add(Plane);
	}
	const double HoldTop = FMath::Min(FMath::Min(SlopeP->Bounds.Max.Z, SlopeS->Bounds.Max.Z), FMath::Min(SlopeF->Bounds.Max.Z, SlopeA->Bounds.Max.Z));
	Result.HoldCapacityTopLocalZCm = HoldTop;
	CavityPlanes.Add(FPlane(0, 0, 1, HoldTop));
	CavityPlanes.Add(FPlane(0, 0, -1, -FloorBounds.Max.Z));
	FFreqHydroConvexCell Cavity;
	if (!bSlopePlanesValid || !BuildConvexCell(CavityPlanes, Cavity))
	{
		Result.HoldFailure = TEXT("Actual inward hopper surfaces do not define a bounded usable hold."); return Result;
	}
	Result.UsableHoldCells.Add(Cavity);
	int32 RibCount = 0;
	for (const double X : {-1400.0, -700.0, 0.0, 700.0, 1400.0})
	{
		if (const FMeshPart* Rib = FindPart(Interior, FVector(X - 6, -650, 110), FVector(X + 6, 650, 570)))
		{
			++RibCount;
			TArray<FFreqHydroConvexCell> Remaining;
			for (const FFreqHydroConvexCell& Cell : Result.UsableHoldCells) Remaining.Append(SubtractCell(Cell, Rib->Cell));
			Result.UsableHoldCells = MoveTemp(Remaining);
		}
	}
	const int32 ExpectedParts = 4 + (Floor ? 1 : 0) + RibCount;
	if (Interior.Num() != ExpectedParts || (RibCount != 0 && RibCount != 5))
	{
		Result.UsableHoldCells.Reset();
		Result.HoldFailure = TEXT("Unrecognized or partially removed interior geometry prevents a verified usable hold volume.");
		return Result;
	}
	for (const FFreqHydroConvexCell& Cell : Result.UsableHoldCells) Result.UsableHoldVolumeM3 += VolumeCm3(Cell) / 1.e6;
	Result.bHoldVolumeValid = Result.UsableHoldVolumeM3 > 0.0;
	TArray<FMeshPart> Deck;
	if (Result.bHoldVolumeValid && Result.bAnalyticalEnvelopeValid && ReadDeckPanels(Triangles,Deck,Result.StructureFailure))
		BuildStructureGeometry(Steel,Interior,Deck,FloorBounds,Floor!=nullptr,ModeledStructurePlateGaugeCm,Result);
	return Result;
}

FFreqVesselHydrostaticResult FreqVesselHydrostatics::Evaluate(
	const FFreqVesselHydrostaticsGeometry& Geometry, const FTransform& MeshToWorld, double WaterSurfaceZCm)
{
	FFreqVesselHydrostaticResult Result;
	if (!Geometry.bAnalyticalEnvelopeValid || Geometry.DisplacementCells.IsEmpty())
	{
		Result.Failure = Geometry.HullFailure.IsEmpty() ? TEXT("No validated enclosed hull geometry.") : Geometry.HullFailure; return Result;
	}
	if (!ValidTransform(MeshToWorld) || !FMath::IsFinite(WaterSurfaceZCm))
	{
		Result.Failure = TEXT("Hull pose, native scale or water height is invalid."); return Result;
	}
	const FVector Longitudinal = MeshToWorld.TransformVectorNoScale(FVector::ForwardVector).GetSafeNormal2D();
	if (Longitudinal.IsNearlyZero()) { Result.Failure = TEXT("Hull attitude is outside the supported waterplane frame."); return Result; }
	const FVector Transverse = FVector::CrossProduct(FVector::UpVector, Longitudinal);
	const FVector Origin(MeshToWorld.GetTranslation().X, MeshToWorld.GetTranslation().Y, WaterSurfaceZCm);
	const FPlane WaterPlane(0, 0, 1, WaterSurfaceZCm);
	double VolumeCm = 0, AreaCm = 0, FirstX = 0, FirstY = 0, SecondX = 0, SecondY = 0, Product = 0;
	FVector VolumeMoment = FVector::ZeroVector;
	for (const FFreqHydroConvexCell& Local : Geometry.DisplacementCells)
	{
		// Conservative range: water must remain below every authored weather-deck
		// vertex; above-deck flooding/open hold behavior is deliberately unsupported.
		for (const FVector& P : Local.Vertices)
		{
			if (FMath::IsNearlyEqual(P.Z, Geometry.DeckLocalZCm, GeometryToleranceCm)
				&& MeshToWorld.TransformPosition(P).Z <= WaterSurfaceZCm + PlaneToleranceCm)
			{
				Result.Failure = TEXT("Water reaches the modeled weather deck; flooded/open-hold hydrostatics are unavailable."); return Result;
			}
		}
		TArray<FPlane> WorldPlanes;
		for (const FPlane& Plane : Local.Planes)
		{
			const FVector N = MeshToWorld.TransformVectorNoScale(Normal(Plane));
			const FVector P = MeshToWorld.TransformPosition(Normal(Plane) * Plane.W);
			WorldPlanes.Add(FPlane(N, FVector::DotProduct(N, P)));
		}
		WorldPlanes.Add(WaterPlane);
		FFreqHydroConvexCell Submerged;
		if (!BuildConvexCell(WorldPlanes, Submerged)) continue;
		FVector Center;
		const double V = VolumeCm3(Submerged, &Center);
		VolumeCm += V;
		VolumeMoment += V * Center;
		const TArray<FVector> Face = FaceVertices(Submerged, WaterPlane);
		for (int32 I = 0; I < Face.Num(); ++I)
		{
			const FVector A = Face[I] - Origin;
			const FVector B = Face[(I + 1) % Face.Num()] - Origin;
			const double AX = FVector::DotProduct(A, Longitudinal), AY = FVector::DotProduct(A, Transverse);
			const double BX = FVector::DotProduct(B, Longitudinal), BY = FVector::DotProduct(B, Transverse);
			const double Cross = AX * BY - BX * AY;
			AreaCm += Cross / 2.0;
			FirstX += (AX + BX) * Cross / 6.0;
			FirstY += (AY + BY) * Cross / 6.0;
			SecondX += (AX * AX + AX * BX + BX * BX) * Cross / 12.0;
			SecondY += (AY * AY + AY * BY + BY * BY) * Cross / 12.0;
			Product += (2 * AX * AY + AX * BY + BX * AY + 2 * BX * BY) * Cross / 24.0;
		}
	}
	if (!FMath::IsFinite(VolumeCm) || VolumeCm <= MinimumVolumeCm3 || AreaCm <= PlaneToleranceCm)
	{
		Result.Failure = TEXT("Hull has no supported submerged volume and waterplane at this water height."); return Result;
	}
	const double CX = FirstX / AreaCm, CY = FirstY / AreaCm;
	Result.DisplacedVolumeM3 = VolumeCm / 1.e6;
	Result.CenterOfBuoyancyWorldCm = VolumeMoment / VolumeCm;
	Result.WaterplaneAreaM2 = AreaCm / 1.e4;
	Result.CenterOfFlotationWorldCm = Origin + CX * Longitudinal + CY * Transverse;
	Result.WaterplaneLongitudinalSecondMomentM4 = FMath::Max(0.0, SecondX - AreaCm * CX * CX) / 1.e8;
	Result.WaterplaneTransverseSecondMomentM4 = FMath::Max(0.0, SecondY - AreaCm * CY * CY) / 1.e8;
	Result.WaterplaneProductMomentM4 = (Product - AreaCm * CX * CY) / 1.e8;
	Result.bValid = true;
	return Result;
}

TArray<FFreqVesselDraftReading> FreqVesselHydrostatics::ReadDraftStations(
	const FFreqVesselHydrostaticsGeometry& Geometry, const FTransform& MeshToWorld, double WaterSurfaceZCm)
{
	TArray<FFreqVesselDraftReading> Readings;
	if (!Geometry.bDraftStationsValid) return Readings;
	for (const FFreqVesselDraftStation& Station : Geometry.DraftStations)
	{
		FFreqVesselDraftReading Reading;
		Reading.Name = Station.Name;
		if (!ValidTransform(MeshToWorld) || !FMath::IsFinite(WaterSurfaceZCm))
		{
			Reading.Failure = TEXT("Hull pose or water height is invalid."); Readings.Add(Reading); continue;
		}
		Reading.KeelReferenceWorldCm = MeshToWorld.TransformPosition(Station.KeelReferenceLocalCm);
		const FVector Bottom = MeshToWorld.TransformPosition(Station.MarkBottomLocalCm);
		const FVector Top = MeshToWorld.TransformPosition(Station.MarkTopLocalCm);
		const FVector Axis = Top - Bottom;
		if (Axis.Z <= PlaneToleranceCm)
		{
			Reading.Failure = TEXT("Draft board is not upright relative to the water surface."); Readings.Add(Reading); continue;
		}
		const double Fraction = (WaterSurfaceZCm - Bottom.Z) / Axis.Z;
		Reading.WaterlineAtMarkWorldCm = Bottom + Fraction * Axis;
		Reading.DraftCm = WaterSurfaceZCm - Reading.KeelReferenceWorldCm.Z;
		Reading.bWithinAuthoredMarks = Fraction >= 0.0 && Fraction <= 1.0;
		Reading.bValid = true;
		Readings.Add(Reading);
	}
	return Readings;
}

bool FreqVesselHydrostatics::ExcludeHoldObstructions(
	FFreqVesselHydrostaticsGeometry& Geometry, const TArray<FFreqHydroConvexCell>& MeasuredObstructions)
{
	if (!Geometry.bHoldVolumeValid) return false;
	TArray<FFreqHydroConvexCell> Remaining = Geometry.UsableHoldCells;
	for (const FFreqHydroConvexCell& Obstruction : MeasuredObstructions)
	{
		FFreqHydroConvexCell Validated;
		if (!BuildConvexCell(Obstruction.Planes, Validated))
		{
			Geometry.bHoldVolumeValid = false;
			Geometry.UsableHoldVolumeM3 = 0.0;
			Geometry.HoldFailure = TEXT("A runtime hold obstruction lacks valid measured convex geometry.");
			return false;
		}
		TArray<FFreqHydroConvexCell> Next;
		for (const FFreqHydroConvexCell& Cell : Remaining) Next.Append(SubtractCell(Cell, Validated));
		Remaining = MoveTemp(Next);
	}
	double Volume = 0.0;
	for (const FFreqHydroConvexCell& Cell : Remaining) Volume += VolumeCm3(Cell) / 1.e6;
	Geometry.UsableHoldCells = MoveTemp(Remaining);
	Geometry.UsableHoldVolumeM3 = Volume;
	Geometry.bHoldVolumeValid = Volume > 0.0;
	if (!Geometry.bHoldVolumeValid) Geometry.HoldFailure = TEXT("Measured runtime obstructions leave no usable hold volume.");
	return Geometry.bHoldVolumeValid;
}
