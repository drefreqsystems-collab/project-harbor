// Copyright FREQ Systems. All Rights Reserved.
#include "FreqSC1LoadLogic.h"
#include "Async/ParallelFor.h"

namespace FreqSC1Load
{
	namespace
	{
		constexpr double LoadBig = 1.0e12;

		double Cross(const FVector2D& A, const FVector2D& B, const FVector2D& C)
		{
			return (B.X - A.X) * (C.Y - A.Y) - (B.Y - A.Y) * (C.X - A.X);
		}

		/** Point within Dilate of a counter-clockwise convex polygon (mitred dilation: conservative at the corners). */
		bool CoveredBy(const TArray<FVector2D>& Poly, const FVector2D& P, double Dilate)
		{
			const int32 N = Poly.Num();
			for (int32 K = 0; K < N; ++K)
			{
				const FVector2D& A = Poly[K];
				const FVector2D& B = Poly[(K + 1) % N];
				const double Len = FVector2D::Distance(A, B);
				if (Len < KINDA_SMALL_NUMBER) continue;
				if (Cross(A, B, P) < -Dilate * Len) return false;
			}
			return true;
		}

		struct FMask
		{
			TArray<FIntPoint> Cells;       // cells whose centre lies inside the outline (support under the parcel)
			int32 AMin = 0, AMax = 0, BMin = 0, BMax = 0;
			double YawDeg = 0.0;
			TArray<FVector2D> Rotated;     // outline about the component origin
		};

		void BuildMask(const FParcelShape& S, double YawDeg, double Cell, FMask& Out)
		{
			Out = FMask();
			Out.YawDeg = YawDeg;
			const double C = FMath::Cos(FMath::DegreesToRadians(YawDeg)), Sn = FMath::Sin(FMath::DegreesToRadians(YawDeg));
			FBox2D Box(ForceInit);
			for (const FVector2D& P : S.Footprint)
			{
				const FVector2D R(P.X * C - P.Y * Sn, P.X * Sn + P.Y * C);
				Out.Rotated.Add(R);
				Box += R;
			}
			const int32 A0 = FMath::FloorToInt(Box.Min.X / Cell) - 1, A1 = FMath::CeilToInt(Box.Max.X / Cell) + 1;
			const int32 B0 = FMath::FloorToInt(Box.Min.Y / Cell) - 1, B1 = FMath::CeilToInt(Box.Max.Y / Cell) + 1;
			bool bAny = false;
			for (int32 A = A0; A <= A1; ++A)
				for (int32 B = B0; B <= B1; ++B)
					if (CoveredBy(Out.Rotated, FVector2D(A * Cell, B * Cell), 0.0))
					{
						Out.Cells.Add(FIntPoint(A, B));
						if (!bAny) { Out.AMin = Out.AMax = A; Out.BMin = Out.BMax = B; bAny = true; }
						Out.AMin = FMath::Min(Out.AMin, A); Out.AMax = FMath::Max(Out.AMax, A);
						Out.BMin = FMath::Min(Out.BMin, B); Out.BMax = FMath::Max(Out.BMax, B);
					}
		}

		/** Separating-axis test for two convex outlines (touching counts as apart). */
		bool OutlinesOverlap(const TArray<FVector2D>& A, const TArray<FVector2D>& B)
		{
			for (const TArray<FVector2D>* Poly : { &A, &B })
				for (int32 K = 0; K < Poly->Num(); ++K)
				{
					const FVector2D E = (*Poly)[(K + 1) % Poly->Num()] - (*Poly)[K];
					const FVector2D Ax(-E.Y, E.X);
					double A0 = LoadBig, A1 = -LoadBig, B0 = LoadBig, B1 = -LoadBig;
					for (const FVector2D& P : A) { const double D = FVector2D::DotProduct(P, Ax); A0 = FMath::Min(A0, D); A1 = FMath::Max(A1, D); }
					for (const FVector2D& P : B) { const double D = FVector2D::DotProduct(P, Ax); B0 = FMath::Min(B0, D); B1 = FMath::Max(B1, D); }
					if (A1 <= B0 || B1 <= A0) return false;
				}
			return true;
		}
	}

	double FParcelShape::FootprintArea() const
	{
		double A = 0.0;
		for (int32 K = 0; K < Footprint.Num(); ++K)
		{
			const FVector2D& P = Footprint[K];
			const FVector2D& Q = Footprint[(K + 1) % Footprint.Num()];
			A += P.X * Q.Y - Q.X * P.Y;
		}
		return FMath::Abs(A) * 0.5;
	}

	bool FParcelShape::FromHullPoints(const TArray<FVector>& LocalPoints, double InSolidCm3, FParcelShape& Out)
	{
		Out = FParcelShape();
		Out.HullPoints = LocalPoints;
		if (LocalPoints.Num() < 3) return false;
		TArray<FVector2D> Pts;
		Out.MinZ = LocalPoints[0].Z; Out.MaxZ = LocalPoints[0].Z;
		for (const FVector& P : LocalPoints)
		{
			Pts.Add(FVector2D(P.X, P.Y));
			Out.MinZ = FMath::Min(Out.MinZ, P.Z);
			Out.MaxZ = FMath::Max(Out.MaxZ, P.Z);
		}
		// Andrew's monotone chain, counter-clockwise.
		Pts.Sort([](const FVector2D& A, const FVector2D& B) { return A.X < B.X || (A.X == B.X && A.Y < B.Y); });
		TArray<FVector2D> Hull;
		for (int32 Pass = 0; Pass < 2; ++Pass)
		{
			const int32 Start = Hull.Num();
			for (int32 K = 0; K < Pts.Num(); ++K)
			{
				const FVector2D& P = Pass == 0 ? Pts[K] : Pts[Pts.Num() - 1 - K];
				while (Hull.Num() >= Start + 2 && Cross(Hull[Hull.Num() - 2], Hull.Last(), P) <= 0.0) Hull.Pop();
				Hull.Add(P);
			}
			Hull.Pop();
		}
		if (Hull.Num() < 3) return false;
		Out.Footprint = MoveTemp(Hull);
		Out.SolidCm3 = InSolidCm3;
		return Out.Height() > 1.0 && Out.FootprintArea() > 1.0;
	}

	double FBowl::FloorZ(double U) const
	{
        if (CuttingFaceHalfU>0. && FMath::Abs(U)<=CuttingFaceHalfU)
        {
            const double Back=-FMath::Sqrt(Radius*Radius-CuttingFaceHalfU*CuttingFaceHalfU);
            return -CuttingTipDrop+(CuttingTipDrop+Back)*FMath::Abs(U)/CuttingFaceHalfU;
        }
		return -FMath::Sqrt(FMath::Max(0.0, Radius * Radius - U * U));
	}

	double FBowl::CavityCm3() const
	{
		const int32 NU = FMath::FloorToInt(2.0 * Radius / Cell), NV = FMath::FloorToInt(2.0 * HalfV / Cell);
		double Sum = 0.0;
		for (int32 I = 0; I < NU; ++I)
		{
			const double U = -Radius + Cell * (I + 0.5);
			Sum += (WorkingRimTop - FloorZ(U)) * NV;
		}
		return Sum * Cell * Cell;
	}

	FString FFill::ToString() const
	{
		return FString::Printf(TEXT("seated=%d/%d solid_m3=%.2f bulk_fill=%.2f rim_cover=%.2f mean_below_rim_cm=%.0f cavity_m3=%.1f"),
			Seated, Requested, SolidM3, BulkFill, RimCover, MeanBelowRimCm, CavityM3);
	}

	FString FFullScoopReference::ToString() const
	{
		return FString::Printf(TEXT("reference[%s] thresholds[bulk_fill>=%.2f solid_m3>=%.2f rim_cover>=%.2f] fractions[%.2f %.2f %.2f]"),
			*Reference.ToString(), MinBulkFill(), MinSolidM3(), MinRimCover(), BulkFraction, SolidFraction, RimFraction);
	}

	void PackingOrder(const TArray<FParcelShape>& Shapes, TArray<int32>& OutOrder)
	{
		OutOrder.Reset();
		for (int32 I = 0; I < Shapes.Num(); ++I) OutOrder.Add(I);
		OutOrder.Sort([&Shapes](int32 A, int32 B)
		{
			const double HA = Shapes[A].Height(), HB = Shapes[B].Height();
			if (FMath::Abs(HA - HB) > 0.5) return HA > HB;
			const double AA = Shapes[A].FootprintArea(), AB = Shapes[B].FootprintArea();
			if (FMath::Abs(AA - AB) > 1.0) return AA > AB;
			return A < B;
		});
	}

	bool PackBowl(const FBowl& B, const TArray<FParcelShape>& Shapes, const TArray<int32>& Order, bool bAllRequired,
		TArray<FSeat>& OutSeats, FFill& OutFill)
	{
		OutSeats.Reset();
		OutFill = FFill();
		OutFill.Requested = Order.Num();
		const int32 NU = FMath::FloorToInt(2.0 * B.Radius / B.Cell), NV = FMath::FloorToInt(2.0 * B.HalfV / B.Cell);
		if (NU < 4 || NV < 4 || B.Yaws < 1) return false;
		auto CellU = [&B](int32 I) { return -B.Radius + B.Cell * (I + 0.5); };
		auto CellV = [&B](int32 J) { return -B.HalfV + B.Cell * (J + 0.5); };
		TArray<double> CentreFloor;
		CentreFloor.SetNum(NU);
		for (int32 I = 0; I < NU; ++I) CentreFloor[I] = B.FloorZ(CellU(I));
		// Height map of seated parcel tops (support only): the bowl surface itself is applied exactly from each outline.
		TArray<double> HM;
		HM.Init(-LoadBig, NU * NV);
		// Columns visited from the centre (the bowl's lowest region) outward, so a low seat is found early.
		TArray<int32> Columns;
		for (int32 I = 0; I < NU; ++I) Columns.Add(I);
		Columns.Sort([&CellU](int32 A, int32 C) { return FMath::Abs(CellU(A)) < FMath::Abs(CellU(C)); });
		const double Top = B.WorkingRimTop, R2 = B.Radius * B.Radius;
		constexpr double StackGap = 1.0;
		struct FPlaced { TArray<FVector2D> P; FBox2D Box; double Base = 0.0, Top = 0.0; };
		TArray<FPlaced> Placed;
		TArray<FMask> Masks;
		bool bAll = true;
		TArray<FVector2D> Poly;
		for (const int32 Index : Order)
		{
			if (!Shapes.IsValidIndex(Index) || Shapes[Index].Footprint.Num() < 3) { bAll = false; if (bAllRequired) break; continue; }
			const FParcelShape& S = Shapes[Index];
			const double H = S.Height();
			Masks.SetNum(B.Yaws);
			for (int32 K = 0; K < B.Yaws; ++K) BuildMask(S, 360.0 * K / B.Yaws, B.Cell, Masks[K]);
			double BestBase = LoadBig, BestWaste = LoadBig;
			int32 BestK = INDEX_NONE, BestIU = 0, BestIV = 0;
			for (int32 K = 0; K < B.Yaws; ++K)
			{
				const FMask& M = Masks[K];
				if (M.Cells.IsEmpty()) continue;
				for (const int32 IU : Columns)
				{
					if (IU + M.AMin < 0 || IU + M.AMax > NU - 1) continue;
					for (int32 IV = -M.BMin; IV <= NV - 1 - M.BMax; ++IV)
					{
						const double U = CellU(IU), V = CellV(IV);
						double MaxU = 0.0, MaxV = 0.0, Ux0 = LoadBig, Ux1 = -LoadBig, Vy0 = LoadBig, Vy1 = -LoadBig;
						for (const FVector2D& R : M.Rotated)
						{
							const double X = R.X + U, Y = R.Y + V;
							MaxU = FMath::Max(MaxU, FMath::Abs(X)); MaxV = FMath::Max(MaxV, FMath::Abs(Y));
							Ux0 = FMath::Min(Ux0, X); Ux1 = FMath::Max(Ux1, X); Vy0 = FMath::Min(Vy0, Y); Vy1 = FMath::Max(Vy1, Y);
						}
						if (MaxU >= B.Radius || MaxV > B.HalfV) continue;
						double Support = -LoadBig;
						for (const FIntPoint& C : M.Cells) Support = FMath::Max(Support, HM[(IU + C.X) * NV + (IV + C.Y)]);
						const double Base = FMath::Max(B.FloorZ(MaxU), Support + StackGap);
						if (Base > BestBase + 0.5) continue;
						const double PTop = Base + H;
						if (PTop > Top) continue;
						if (PTop > 0.0 && MaxU * MaxU + PTop * PTop > R2) continue;
						const double MinU = (Ux0 < 0.0 && Ux1 > 0.0) ? 0.0 : FMath::Min(FMath::Abs(Ux0), FMath::Abs(Ux1));
						const double MinV = (Vy0 < 0.0 && Vy1 > 0.0) ? 0.0 : FMath::Min(FMath::Abs(Vy0), FMath::Abs(Vy1));
						if (B.PinHalfU > 0.0 && MinU <= B.PinHalfU && PTop > -B.PinHalfZ && Base < B.PinHalfZ) continue;
						if (MinU <= B.LugHalfU && MaxV >= B.LugV0 && PTop > -B.LugDepth) continue;
						if (MinU <= B.HeadHalfU && MinV <= B.HeadHalfV && PTop > B.HeadUnderside) continue;
						double Waste = 0.0;
						for (const FIntPoint& C : M.Cells)
							Waste += Base - FMath::Max(HM[(IU + C.X) * NV + (IV + C.Y)], CentreFloor[IU + C.X]);
						if (!(Base < BestBase - 0.5 || (Base <= BestBase + 0.5 && Waste < BestWaste))) continue;
						// Exact: no seated parcel may share any volume with this one.
						const FBox2D Box(FVector2D(Ux0, Vy0), FVector2D(Ux1, Vy1));
						bool bClear = true;
						for (const FPlaced& P : Placed)
						{
							if (FMath::Min(PTop, P.Top) - FMath::Max(Base, P.Base) <= 0.0 || !Box.Intersect(P.Box)) continue;
							Poly.Reset();
							for (const FVector2D& R : M.Rotated) Poly.Add(R + FVector2D(U, V));
							if (OutlinesOverlap(Poly, P.P)) { bClear = false; break; }
						}
						if (!bClear) continue;
						BestBase = Base; BestWaste = Waste; BestK = K; BestIU = IU; BestIV = IV;
					}
				}
			}
			if (BestK == INDEX_NONE)
			{
				bAll = false;
				if (bAllRequired) break;
				continue;
			}
			const FMask& M = Masks[BestK];
			FSeat Seat;
			Seat.Index = Index;
			Seat.U = CellU(BestIU);
			Seat.V = CellV(BestIV);
			Seat.Base = BestBase;
			Seat.Top = BestBase + H;
			Seat.YawDeg = M.YawDeg;
			FPlaced Pl;
			Pl.Box = FBox2D(ForceInit);
			for (const FVector2D& R : M.Rotated)
			{
				const FVector2D P = R + FVector2D(Seat.U, Seat.V);
				Seat.Outline.Add(P);
				Pl.P.Add(P);
				Pl.Box += P;
			}
			Pl.Base = Seat.Base; Pl.Top = Seat.Top;
			Placed.Add(MoveTemp(Pl));
			for (const FIntPoint& C : M.Cells)
			{
				double& Cell = HM[(BestIU + C.X) * NV + (BestIV + C.Y)];
				Cell = FMath::Max(Cell, Seat.Top);
			}
			OutSeats.Add(MoveTemp(Seat));
			OutFill.SolidM3 += S.SolidCm3 * 1.0e-6;
		}
		OutFill.Seated = OutSeats.Num();
		double Cavity = 0.0, Under = 0.0, Below = 0.0;
		int32 Rim = 0;
		for (int32 I = 0; I < NU; ++I)
			for (int32 J = 0; J < NV; ++J)
			{
				const double Surface = FMath::Min(FMath::Max(HM[I * NV + J], CentreFloor[I]), Top);
				Cavity += Top - CentreFloor[I];
				Under += FMath::Max(0.0, Surface - CentreFloor[I]);
				Below += Top - Surface;
				if (HM[I * NV + J] >= Top - B.RimDepth) ++Rim;
			}
		OutFill.CavityM3 = Cavity * B.Cell * B.Cell * 1.0e-6;
		OutFill.BulkFill = Cavity > 0.0 ? Under / Cavity : 0.0;
		OutFill.RimCover = double(Rim) / double(NU * NV);
		OutFill.MeanBelowRimCm = Below / double(NU * NV);
		return bAll && (!bAllRequired || OutFill.Seated == Order.Num());
	}

	bool Qualifies(const FFullScoopReference& Ref, const FFill& Fill, FString* OutWhy)
	{
		FString Why;
		if (!Ref.IsValid()) Why = TEXT("no full-scoop reference");
		else if (Fill.Seated <= 0 || Fill.Seated != Fill.Requested) Why = FString::Printf(TEXT("only %d of %d parcels fit in the bowl"), Fill.Seated, Fill.Requested);
		else if (Fill.BulkFill < Ref.MinBulkFill()) Why = FString::Printf(TEXT("bulk fill %.2f below %.2f"), Fill.BulkFill, Ref.MinBulkFill());
		else if (Fill.SolidM3 < Ref.MinSolidM3()) Why = FString::Printf(TEXT("solid %.2f m3 below %.2f"), Fill.SolidM3, Ref.MinSolidM3());
		else if (Fill.RimCover < Ref.MinRimCover()) Why = FString::Printf(TEXT("rim cover %.2f below %.2f"), Fill.RimCover, Ref.MinRimCover());
		if (OutWhy) *OutWhy = Why;
		return Why.IsEmpty();
	}

	bool HullInsideBowl(const FBowl& B, const FObservedHull& H)
	{
        if (H.Points.Num() < 4 || H.SolidCm3 <= 0.0) return false;
        const double RimSlope=FMath::Tan(FMath::DegreesToRadians(6.));
        const auto ClearsEndPlate=[&](const FVector& P)
        {
            if (FMath::Abs(P.Y)<=B.HalfV) return true;
            if (FMath::Abs(P.Y)>B.EndPlateOuterHalfV || P.X*P.X+P.Z*P.Z<=27.*27.) return false;
            if (B.EndPlateBevelU>0. && FMath::Abs(P.X)<=B.EndPlateBevelU &&
                FMath::Abs(P.Y)<=B.EndPlateOuterHalfV-(B.EndPlateOuterHalfV-B.HalfV)*FMath::Abs(P.X)/B.EndPlateBevelU) return true;
            return B.HeapClearanceTop>B.WorkingRimTop && P.Z>FMath::Abs(P.X)*RimSlope;
        };
        bool bTouchesPlateBand=false;
		for (const FVector& P : H.Points)
		{
			if (P.ContainsNaN() || FMath::Abs(P.X)>B.Radius || P.Z>FMath::Max(B.WorkingRimTop,B.HeapClearanceTop)) return false;
            if (!ClearsEndPlate(P)) return false;
            bTouchesPlateBand|=FMath::Abs(P.Y)>B.HalfV;
            if (B.CuttingFaceHalfU>0. && FMath::Abs(P.X)<=B.CuttingFaceHalfU)
            {
                if (P.Z<B.FloorZ(P.X)) return false;
                continue;
            }
			if (P.Z >= 0.0) continue;
			double Limit=B.Radius;
			if (B.CollisionPanelDegrees>0.0)
			{
				// The shell's blocking inner faces are tangent planes at -88,-84,...,+4 degrees.
				// Their intersection with this radial ray is R/cos(delta); use the constructed surface, no added tolerance.
				const double A=FMath::RadiansToDegrees(FMath::Atan2(P.Z,FMath::Abs(P.X)));
				const double First=-90.0+B.CollisionPanelDegrees*.5;
				const double Normal=First+B.CollisionPanelDegrees*FMath::RoundToDouble((A-First)/B.CollisionPanelDegrees);
				Limit/=FMath::Cos(FMath::DegreesToRadians(A-Normal));
			}
			if (P.X*P.X+P.Z*P.Z>Limit*Limit) return false;
		}
        if (bTouchesPlateBand)
        {
            // A convex original can bridge the bevel/freeboard while crossing solid plate.
            // Split every hull chord at all material-boundary planes and the hinge-eye cylinder.
            for (int I=0;I<H.Points.Num();++I) for (int J=I+1;J<H.Points.Num();++J)
            {
                const FVector A=H.Points[I],D=H.Points[J]-A;
                TArray<double,TInlineAllocator<24>> T{0.,1.};
                const auto Split=[&](const FVector& N,double C)
                {
                    const double Den=FVector::DotProduct(N,D);
                    if (FMath::Abs(Den)<1.e-9) return;
                    const double Q=(C-FVector::DotProduct(N,A))/Den;
                    if (Q>0. && Q<1.) T.Add(Q);
                };
                for (double S:{-1.,1.})
                {
                    Split(FVector(0,S,0),B.HalfV); Split(FVector(0,S,0),B.EndPlateOuterHalfV);
                    Split(FVector(S*RimSlope,0,-1),0.);
                    if (B.EndPlateBevelU>0.)
                    {
                        Split(FVector(S,0,0),B.EndPlateBevelU);
                        for (double Y:{-1.,1.}) Split(FVector(S*(B.EndPlateOuterHalfV-B.HalfV)/B.EndPlateBevelU,Y,0),B.EndPlateOuterHalfV);
                    }
                }
                Split(FVector(1,0,0),0.);
                const double QA=D.X*D.X+D.Z*D.Z,QB=2.*(A.X*D.X+A.Z*D.Z),QC=A.X*A.X+A.Z*A.Z-27.*27.;
                const double Disc=QB*QB-4.*QA*QC;
                if (QA>1.e-9 && Disc>=0.) for (double S:{-1.,1.})
                {
                    const double Q=(-QB+S*FMath::Sqrt(Disc))/(2.*QA); if (Q>0. && Q<1.) T.Add(Q);
                }
                T.Sort();
                for (int K=1;K<T.Num();++K) if (!ClearsEndPlate(A+D*((T[K-1]+T[K])*.5))) return false;
            }
        }

		return true;
	}

	void HullPlanes(const TArray<FVector>& Points, TArray<FPlane>& OutPlanes)
	{
		// All supporting planes of a convex hull. Plane distance is outward: n.p <= d.
		OutPlanes.Reset();
		for (int32 I = 0; I < Points.Num(); ++I)
			for (int32 J = I + 1; J < Points.Num(); ++J)
				for (int32 K = J + 1; K < Points.Num(); ++K)
				{
					FVector N = FVector::CrossProduct(Points[J] - Points[I], Points[K] - Points[I]).GetSafeNormal();
					if (N.IsNearlyZero()) continue;
					double D = FVector::DotProduct(N, Points[I]);
					bool Pos = false, Neg = false;
					for (const FVector& P : Points)
					{
						const double V = FVector::DotProduct(N, P) - D;
						Pos |= V > 0.01; Neg |= V < -0.01;
						if (Pos && Neg) break;
					}
					if (Pos && Neg) continue;
					if (Pos) { N = -N; D = -D; }
					bool Duplicate = false;
					for (const FPlane& Q : OutPlanes)
						if (FVector::DotProduct(N, FVector(Q.X,Q.Y,Q.Z)) > 0.999999 && FMath::Abs(D-Q.W) < 0.01) { Duplicate = true; break; }
					if (!Duplicate) OutPlanes.Add(FPlane(N.X,N.Y,N.Z,D));
				}
	}

	FFill MeasureObservedLoad(const FBowl& B, const TArray<FObservedHull>& Hulls)
	{
		// Each hull's planes depend on that hull alone, so they are built side by side; the solids keep the hulls' order
		// and the measurement below is unchanged. One after another this took 8 s of a single frame at 10,000 grains,
		// which stopped the picture at the top of the first lift (rehearsal 3e, 2026-11-04).
		TArray<FObservedSolid> Built;
		Built.SetNum(Hulls.Num());
		ParallelFor(Hulls.Num(), [&Hulls, &Built](int32 Index)
		{
			const FObservedHull& H = Hulls[Index];
			FObservedSolid& C = Built[Index];
			for (const FVector& P : H.Points) C.Box += P;
			HullPlanes(H.Points, C.Planes);
			C.SolidCm3 = H.SolidCm3;
		});
		TArray<FObservedSolid> Solids;
		Solids.Reserve(Built.Num());
		for (FObservedSolid& C : Built) if (C.Planes.Num() >= 4) Solids.Add(MoveTemp(C));
		return MeasureObservedSolids(B, Solids, Hulls.Num());
	}

	FFill MeasureObservedSolids(const FBowl& B, const TArray<FObservedSolid>& Solids, int32 Requested)
	{
		FFill F; F.Requested = Requested; F.Seated = Solids.Num();
		for (const FObservedSolid& C : Solids) F.SolidM3 += C.SolidCm3 * 1.e-6;
		const int32 NU = FMath::FloorToInt(2 * B.Radius / B.Cell), NV = FMath::FloorToInt(2 * B.HalfV / B.Cell);
		double Cavity = 0, Under = 0, Below = 0, Occupied[3] = {}, BandVolume[3] = {};
		int32 Rim = 0;
		for (int32 I = 0; I < NU; ++I) for (int32 J = 0; J < NV; ++J)
		{
			const double X = -B.Radius + B.Cell*(I+.5), Y = -B.HalfV + B.Cell*(J+.5);
			const double Floor = B.FloorZ(X), Top = B.WorkingRimTop, Height = Top - Floor;
			TArray<FVector2D> Intervals;
			for (const FObservedSolid& C : Solids)
			{
				if (X < C.Box.Min.X || X > C.Box.Max.X || Y < C.Box.Min.Y || Y > C.Box.Max.Y) continue;
				double Lo = Floor, Hi = Top;
				for (const FPlane& P : C.Planes)
				{
					const double RHS = P.W - P.X*X - P.Y*Y;
					if (FMath::Abs(P.Z) < 1.e-8) { if (RHS < 0) { Hi = Lo-1; break; } }
					else if (P.Z > 0) Hi = FMath::Min(Hi, RHS/P.Z);
					else Lo = FMath::Max(Lo, RHS/P.Z);
				}
				if (Hi > Lo) Intervals.Add(FVector2D(Lo,Hi));
			}
			Intervals.Sort([](const FVector2D& A, const FVector2D& C) { return A.X < C.X; });
			TArray<FVector2D> Union;
			for (const FVector2D& V : Intervals)
				if (Union.IsEmpty() || V.X > Union.Last().Y) Union.Add(V);
				else Union.Last().Y = FMath::Max(Union.Last().Y,V.Y);
			const double Surface = Union.IsEmpty() ? Floor : Union.Last().Y;
			Cavity += Height; Under += Surface-Floor; Below += Top-Surface;
			if (Surface >= Top-B.RimDepth) ++Rim;
			for (int32 Band = 0; Band < 3; ++Band)
			{
				const double A = Floor + Height*Band/3.0, Z = Floor + Height*(Band+1)/3.0;
				BandVolume[Band] += Z-A;
				for (const FVector2D& V : Union) Occupied[Band] += FMath::Max(0.0, FMath::Min(Z,V.Y)-FMath::Max(A,V.X));
			}
		}
		F.CavityM3 = Cavity*B.Cell*B.Cell*1.e-6;
		F.BulkFill = Cavity > 0 ? Under/Cavity : 0;
		F.RimCover = double(Rim)/FMath::Max(1,NU*NV); F.MeanBelowRimCm = Below/FMath::Max(1,NU*NV);
		F.LowerOccupancy = BandVolume[0] > 0 ? Occupied[0]/BandVolume[0] : 0;
		F.MiddleOccupancy = BandVolume[1] > 0 ? Occupied[1]/BandVolume[1] : 0;
		F.UpperOccupancy = BandVolume[2] > 0 ? Occupied[2]/BandVolume[2] : 0;
		return F;
	}

	bool QualifiesObserved(const FFullScoopReference& Ref, const FFill& Fill, FString* OutWhy)
	{
		if (!Qualifies(Ref, Fill, OutWhy)) return false;
		FString Why;
		if (Ref.Reference.LowerOccupancy <= 0 || Ref.Reference.MiddleOccupancy <= 0)
			Why = TEXT("reference has no three-dimensional occupancy measurement");
		else if (Fill.LowerOccupancy < Ref.Reference.LowerOccupancy * Ref.SolidFraction)
			Why = TEXT("lower bowl contains a substantial void");
		else if (Fill.MiddleOccupancy < Ref.Reference.MiddleOccupancy * Ref.SolidFraction)
			Why = TEXT("middle bowl contains a substantial void");
		if (OutWhy) *OutWhy = Why;
		return Why.IsEmpty();
	}

    bool PreferEstimatedSourceSupply(const FFullScoopReference& Ref, const FFill& Candidate, double CandidateTieScore,
        const FFill& Current, double CurrentTieScore)
    {
        // Actual qualification is conjunctive: excess bulk cannot replace a
        // missing rim, lower band or middle band. Prefer the weakest normalized
        // requirement until the packed reference; then prefer the clearer corridor.
        if (!Ref.IsValid() || Ref.MinBulkFill()<=0. || Ref.MinRimCover()<=0.
            || Ref.Reference.LowerOccupancy<=0. || Ref.Reference.MiddleOccupancy<=0. || Ref.SolidFraction<=0.) return false;
        const auto Quality=[&](const FFill& F)
        {
            if (!FMath::IsFinite(F.BulkFill) || !FMath::IsFinite(F.RimCover)
                || !FMath::IsFinite(F.LowerOccupancy) || !FMath::IsFinite(F.MiddleOccupancy)) return -DBL_MAX;
            return FMath::Min(FMath::Min(F.BulkFill/Ref.MinBulkFill(),F.RimCover/Ref.MinRimCover()),
                FMath::Min(F.LowerOccupancy/(Ref.Reference.LowerOccupancy*Ref.SolidFraction),
                    F.MiddleOccupancy/(Ref.Reference.MiddleOccupancy*Ref.SolidFraction)));
        };
        const bool CandidateFull=QualifiesObserved(Ref,Candidate), CurrentFull=QualifiesObserved(Ref,Current);
        if (CandidateFull!=CurrentFull) return CandidateFull;
        // Once supply reaches the independent packed reference, more predicted
        // overfill must not beat a clearer cutting corridor. This is target
        // ranking only; actual full containment/support/volume gates do not change.
        const double ReferenceQuality=Quality(Ref.Reference);
        const double A=CandidateFull?FMath::Min(Quality(Candidate),ReferenceQuality):Quality(Candidate);
        const double B=CurrentFull?FMath::Min(Quality(Current),ReferenceQuality):Quality(Current);
        return A!=B ? A>B : CandidateTieScore>CurrentTieScore;
    }

	const TCHAR* DeliveryName(EDelivery D)
	{
		switch (D)
		{
		case EDelivery::Complete: return TEXT("complete");
		case EDelivery::Empty: return TEXT("empty");
		case EDelivery::MemberLost: return TEXT("member_lost");
		case EDelivery::StillCarried: return TEXT("still_carried");
		case EDelivery::OutsideHold: return TEXT("outside_receiving_hold");
		case EDelivery::NotResting: return TEXT("not_resting");
		case EDelivery::MassMismatch: return TEXT("mass_mismatch");
		}
		return TEXT("?");
	}

	EDelivery ReconcileDelivery(const TArray<FName>& Captured, const TArray<FMemberState>& Observed, FString* OutWhy)
	{
		auto Fail = [OutWhy](EDelivery D, const FString& Why) { if (OutWhy) *OutWhy = Why; return D; };
		if (Captured.IsEmpty()) return Fail(EDelivery::Empty, TEXT("no captured members"));
		TSet<FName> Unique;
		for (const FName& Id : Captured) Unique.Add(Id);
		if (Unique.Num()!=Captured.Num() || Observed.Num()!=Captured.Num()) return Fail(EDelivery::MemberLost,TEXT("identity set is not one-to-one"));
		TSet<FName> Seen; for (const FMemberState& M : Observed) Seen.Add(M.Id);
		if (Seen.Num()!=Observed.Num()) return Fail(EDelivery::MemberLost,TEXT("duplicate observed identity"));
		for (const FName& Id : Captured)
		{
			const FMemberState* S = Observed.FindByPredicate([&Id](const FMemberState& M) { return M.Id == Id; });
			if (!S || !S->bFound) return Fail(EDelivery::MemberLost, Id.ToString() + TEXT(" missing"));
			if (S->bStillCarried) return Fail(EDelivery::StillCarried, Id.ToString() + TEXT(" still on the claw"));
			if (!S->bInsideHold) return Fail(EDelivery::OutsideHold, Id.ToString() + TEXT(" outside the receiving hold"));
			if (!S->bResting) return Fail(EDelivery::NotResting, Id.ToString() + TEXT(" not at rest"));
			if (FMath::Abs(S->MassKg - S->CapturedMassKg) > 1.0e-3 * FMath::Max(1.0, S->CapturedMassKg))
				return Fail(EDelivery::MassMismatch, FString::Printf(TEXT("%s mass %.3f kg, captured %.3f kg"), *Id.ToString(), S->MassKg, S->CapturedMassKg));
		}
		if (OutWhy) OutWhy->Reset();
		return EDelivery::Complete;
	}

	bool FCommitLedger::Commit(FName TransferId, bool bQualifiedFull, EDelivery Delivery)
	{
		if (TransferId.IsNone() || !bQualifiedFull || Delivery != EDelivery::Complete || Done.Contains(TransferId)) return false;
		Done.Add(TransferId);
		return true;
	}
}
