// Copyright AetherVoxel. All rights reserved.
//
// AVRiverMesh.h — the surface of rivers, from rows across their water (FAVRiverBlock).
//
// Two meshes. The water: a band from bank to bank that carries its speed and its foam, so the material can let a
// pattern drift with it; white where it runs steep, and for a while below each fall. The falls: free sheets that
// leave the lip with the river's speed and land in front of the rock (Pure/AVFallingWater.h).
//
// Metres, seconds. Pure C++17, no Unreal types.

#pragma once

#include "Pure/AVFallingWater.h"
#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Render::River
{
	struct Row
	{
		DVec3 P, Across;               // middle of the water; unit, level
		double Left = 0.0, Right = 0.0; // m to the banks, against and along Across
		double HalfWidth = 0.0, Depth = 0.0, Speed = 0.0, Slope = 0.0;
		bool bFalling = false;         // falls from the row before to this one
		bool bHidden = false;
		double SkewLeft = 0.0, SkewRight = 0.0; // m the water at the banks is ahead of the middle
	};

	struct Surface
	{
		std::vector<DVec3> Positions, Normals, Flow; // Flow: unit, the way the water runs
		std::vector<float> Speed, Foam, Edge, Depth; // Edge: 0 in the middle, 1 at the bank
		// Clockwise from above, which is Unreal's front. The other way round no stream showed at all: its material has one
		// side (Kanpeki, 2026-12-29).
		std::vector<int32_t> Triangles;
	};

	struct Water
	{
		Surface Flat;
		Falls::Mesh Falling;
		std::vector<Falls::Foot> Feet;
	};

	inline double Smooth(double A, double B, double X)
	{
		X = (X - A) / (B - A);
		X = X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X);
		return X * X * (3.0 - 2.0 * X);
	}

	/** White water of a rapid. */
	inline double RapidFoam(double Slope) { return 0.85 * Smooth(0.012, 0.09, Slope); }

	inline void AddFall(const Row& Lip, const Row& Foot, const DVec3& Up, int Layers, Water& Out)
	{
		const DVec3 Way = Foot.P - Lip.P;
		const double Drop = -Dot(Way, Up);
		const DVec3 Level = Way + Up * Drop;
		const double Run = Level.Length();
		if (Drop < 0.5 || Run < 1.0e-3)
		{
			return;
		}
		Falls::Lip L;
		// Off-centre banks move the middle of the sheet.
		L.P = Lip.P + Lip.Across * (0.5 * (Lip.Right - Lip.Left));
		L.Forward = Level / Run;
		L.Up = Up;
		L.HalfWidth = 0.5 * (Lip.Left + Lip.Right);
		L.Drop = Drop;
		L.Speed = Lip.Speed > Falls::LipSpeed ? Lip.Speed : Falls::LipSpeed;
		for (int S = 1; S <= 8; ++S)
		{
			L.Rock.push_back(L.P + Way * (S / 8.0));
		}
		Out.Feet.push_back(Falls::AddFall(L, Layers, Out.Falling));
	}

	/** A point of a valley's stream (FAVValley::FStreamPoint). */
	struct StreamPoint
	{
		DVec3 P, Across;
		double Left = 0.0, Right = 0.0, Depth = 0.0;
		bool bFalling = false;
		double Behind = 0.0; // m from where a fall lands back to the rock that closes the pool
		double SkewLeft = 0.0, SkewRight = 0.0;
	};

	inline void Build(const std::vector<Row>& Rows, const DVec3& Up, int Layers, Water& Out);

	/** A mountain stream about a metre from point to point, with its pools and falls, down to its lake. HalfWidth: at a lip. */
	inline void BuildStream(const std::vector<StreamPoint>& In, const DVec3& Up, double HalfWidth, int Layers, Water& Out)
	{
		const size_t First = Out.Flat.Positions.size();
		std::vector<Falls::Foot> Landed;
		for (size_t K = 1; K < In.size(); ++K)
		{
			if (!In[K].bFalling)
			{
				continue;
			}
			Falls::Lip L;
			const size_t Top = K - 1;
			while (K + 1 < In.size() && In[K + 1].bFalling) ++K;
			const DVec3 Way = In[K].P - In[Top].P;
			L.Drop = -Dot(Way, Up);
			const DVec3 Level = Way + Up * L.Drop;
			if (L.Drop < 1.5 || Level.LengthSquared() < 1.0e-6)
			{
				continue;
			}
			L.P = In[Top].P;
			L.Forward = Level.Normalized();
			L.Up = Up;
			L.HalfWidth = std::fmin(HalfWidth, std::fmax(0.5 * (In[Top].Left + In[Top].Right), 1.0));
			for (size_t I = Top + 1; I <= K; ++I) L.Rock.push_back(In[I].P);
			Landed.push_back(Falls::AddFall(L, Layers, Out.Falling));
		}
		// How far the water reaches, a little into the ground on both sides: the ground itself cuts the waterline. Where it
		// stands level, small steps from row to row are evened out, never to less than the row's own reach. A narrower pool
		// above each sill left its bed dry behind a straight edge (Kanpeki, 2026-12-29).
		auto Bank = [&](size_t K, bool bLeft)
		{
			const double Own = bLeft ? In[K].Left : In[K].Right;
			double Sum = 0.0, Weight = 0.0;
			for (int I = -2; I <= 2; ++I)
			{
				const ptrdiff_t J = static_cast<ptrdiff_t>(K) + I;
				if (J >= 0 && J < static_cast<ptrdiff_t>(In.size()) && !In[size_t(J)].bFalling && std::fabs(Dot(In[size_t(J)].P - In[K].P, Up)) < 0.08)
				{
					const double W = 3.0 - (I < 0 ? -I : I);
					Sum += W * (bLeft ? In[size_t(J)].Left : In[size_t(J)].Right);
					Weight += W;
				}
			}
			const double Mean = Weight > 0.0 ? Sum / Weight : Own;
			// A pool stands against rock: well into it, so the rock draws the edge at every level of detail.
			return std::fmax(Mean, Own) + 0.3 + 0.5 * Smooth(0.6, 1.4, In[K].Depth);
		};
		// Fall of the water per metre, over two metres and a half: a sill is steep as a whole, not from one half metre to the next.
		auto Slope = [&](size_t K)
		{
			size_t A = K, B = K;
			while (A > 0 && !In[A].bFalling && !In[A - 1].bFalling && (In[A - 1].P - In[K].P).Length() < 1.3) --A;
			while (B + 1 < In.size() && !In[B + 1].bFalling && (In[B + 1].P - In[K].P).Length() < 1.3) ++B;
			const DVec3 Way = In[B].P - In[A].P;
			const double Drop = -Dot(Way, Up), Run = (Way + Up * Drop).Length();
			return Run > 0.1 && Drop > 0.0 ? Drop / Run : 0.0;
		};
		std::vector<Row> Rows;
		auto Flush = [&]()
		{
			if (Rows.size() > 1)
			{
				Build(Rows, Up, Layers, Out);
			}
			Rows.clear();
		};
		for (size_t K = 0; K < In.size(); ++K)
		{
			const StreamPoint& P = In[K];
			if (P.bFalling)
			{
				Flush();
				// The pool begins at the rock, behind the falling water.
				if (K + 1 < In.size() && !In[K + 1].bFalling)
				{
					Row Behind;
					const double Back = In[K + 1].Behind > 0.0 ? In[K + 1].Behind : (In[K].P - In[K + 1].P + Up * Dot(In[K + 1].P - In[K].P, Up)).Length();
					Behind.P = In[K + 1].P + Cross(Up, In[K + 1].Across) * (Back + 0.8);
					Behind.Across = In[K + 1].Across;
					Behind.Left = Bank(K + 1, true);
					Behind.Right = Bank(K + 1, false);
					Behind.Depth = In[K + 1].Depth;
					Behind.Speed = 0.3;
					Rows.push_back(Behind);
				}
				continue;
			}
			Row R;
			R.P = P.P;
			R.Across = P.Across;
			R.Left = Bank(K, true);
			R.Right = Bank(K, false);
			R.Depth = P.Depth;
			R.SkewLeft = P.SkewLeft;
			R.SkewRight = P.SkewRight;
			R.Slope = Slope(K);
			// Shallow and steep runs fast, deep pools hardly move.
			R.Speed = std::fmin(0.35 + 2.2 * std::sqrt(R.Slope / 0.06) / (1.0 + 1.2 * P.Depth), 2.4);
			Rows.push_back(R);
		}
		Flush();
		// Pools boil where the falls come in; the froth drifts off and thins out.
		for (size_t V = First; V < Out.Flat.Positions.size(); ++V)
		{
			for (const Falls::Foot& F : Landed)
			{
				const double Away = (Out.Flat.Positions[V] - F.P).Length(), Boil = 0.9 * F.HalfWidth + 1.2;
				const double White = Away < Boil ? 1.0 : std::exp(-(Away - Boil) / (3.5 + 0.05 * F.Drop));
				Out.Flat.Foam[V] = std::fmax(Out.Flat.Foam[V], static_cast<float>(White));
			}
		}
		Out.Feet.insert(Out.Feet.end(), Landed.begin(), Landed.end());
	}

	/** The most the speed may change from metre to metre: the pattern is carried by it, and where it changes faster it is drawn out into lines. */
	inline constexpr double MostShear = 0.30;

	/** One river's rows, downstream. Up: the vertical there. */
	inline void Build(const std::vector<Row>& Rows, const DVec3& Up, int Layers, Water& Out)
	{
		double Length = 0.0;
		for (size_t K = 1; K < Rows.size(); ++K) Length += (Rows[K].P - Rows[K - 1].P).Length();
		double Along = 0.0, Churn = 0.0, Fade = 12.0, Froth = 0.0;
		int32_t Before = -1; // first vertex of the row before; -1: none to go on from
		int32_t ColumnsBefore = 0;
		// White water comes and goes with the slope at once, the speed of the pattern does not: it speeds up well before a sill. Stripes
		// a metre long lay on every step of the first streams (Kanpeki, 2026-12-29).
		std::vector<double> Pace(Rows.size());
		for (size_t K = 0; K < Rows.size(); ++K) Pace[K] = Rows[K].Speed;
		for (int Way = 0; Way < 2; ++Way)
		{
			for (size_t I = 1; I < Rows.size(); ++I)
			{
				const size_t K = Way == 0 ? I : Rows.size() - 1 - I, From = Way == 0 ? K - 1 : K + 1;
				const double Gap = (Rows[K].P - Rows[From].P).Length();
				if (Gap < 60.0 && !Rows[K].bFalling && !Rows[From].bFalling) Pace[K] = std::fmax(Pace[K], Pace[From] - MostShear * Gap);
			}
		}
		// How high the middle of the water stands Ahead metres farther down, against here; as far as the rows hang together.
		auto Lower = [&](size_t K, double Ahead)
		{
			const bool bDown = Ahead > 0.0;
			double Left = bDown ? Ahead : -Ahead;
			size_t At = K;
			while (Left > 1.0e-6)
			{
				if (bDown ? At + 1 >= Rows.size() || Rows[At + 1].bFalling || Rows[At + 1].bHidden : At == 0 || Rows[At].bFalling || Rows[At - 1].bHidden) break;
				const size_t To = bDown ? At + 1 : At - 1;
				const DVec3 Way = Rows[To].P - Rows[At].P;
				const double Run = Way.Length();
				if (Run > Left) return Dot(Rows[At].P + Way * (Left / Run) - Rows[K].P, Up);
				Left -= Run;
				At = To;
			}
			return Dot(Rows[At].P - Rows[K].P, Up);
		};
		for (size_t K = 0; K < Rows.size(); ++K)
		{
			const Row& R = Rows[K];
			const double Step = K > 0 ? (R.P - Rows[K - 1].P).Length() : 0.0;
			Along += Step;
			Churn *= std::exp(-Step / Fade);
			Froth *= std::exp(-Step / 2.2); // what a sill throws up drifts into the pool below it
			if (R.bHidden)
			{
				Before = -1;
				continue;
			}
			if (R.bFalling && K > 0)
			{
				if (!Rows[K - 1].bHidden)
				{
					AddFall(Rows[K - 1], R, Up, Layers, Out);
				}
				const double Drop = Dot(Rows[K - 1].P - R.P, Up);
				Churn = 1.0;
				Fade = 7.0 + 0.45 * (Drop < 60.0 ? Drop : 60.0);
				Before = -1;
			}
			const DVec3 Next = K + 1 < Rows.size() && !Rows[K + 1].bFalling ? Rows[K + 1].P : R.P, Prev = K > 0 && !R.bFalling ? Rows[K - 1].P : R.P;
			DVec3 Flow = Cross(R.Across, Up); // Across = Up x Way
			const double Rise = (Next - Prev).Length();
			const DVec3 Down = Rise > 0.05 ? (Next - Prev) / Rise : Flow;
			const DVec3 Normal = Cross(Down, R.Across).Normalized();
			// Level, also over a sill: a way that tips over within a metre draws the pattern out as well.
			const double Drag = std::fmin(0.75, MostShear * std::fmin(R.Left, R.Right) / std::fmax(Pace[K], 0.1));
			// The next texel's piece starts without knowing of a fall in this one.
			Froth = std::fmax(Froth, RapidFoam(R.Slope));
			const double Foam = std::fmax(Froth, Churn * Smooth(0.0, 30.0, Length - Along));
			const double Wide = R.Left + R.Right;
			// The outermost column on either side hangs down into the ground: where that dips under the water between two rows, the
			// water is seen to run over it, not to end.
			const int32_t Columns = 2 + (Wide < 24.0 ? 7 : (Wide < 60.0 ? 9 : 13));
			const int32_t First = static_cast<int32_t>(Out.Flat.Positions.size());
			for (int32_t C = 0; C < Columns; ++C)
			{
				const bool bSkirt = C == 0 || C == Columns - 1;
				const double A = bSkirt ? (C == 0 ? -1.0 : 1.0) : 2.0 * (C - 1) / (Columns - 3) - 1.0, AbsA = A < 0.0 ? -A : A;
				Out.Flat.Positions.push_back(R.P + R.Across * (A < 0.0 ? A * R.Left : A * R.Right) + (bSkirt ? R.Across * (0.25 * A) - Up * 0.4 : DVec3{}) + Up * Lower(K, A < 0.0 ? -A * R.SkewLeft : A * R.SkewRight));
				Out.Flat.Normals.push_back(Dot(Normal, Up) < 0.0 ? Normal * -1.0 : Normal);
				Out.Flat.Flow.push_back(Flow);
				Out.Flat.Speed.push_back(static_cast<float>(Pace[K] * (1.0 - Drag * AbsA * AbsA)));
				Out.Flat.Foam.push_back(static_cast<float>(Foam));
				Out.Flat.Edge.push_back(static_cast<float>(AbsA));
				Out.Flat.Depth.push_back(static_cast<float>(R.Depth * (1.0 - A * A)));
			}
			if (Before >= 0)
			{
				// Rows may differ in their number of columns: walk both sides together.
				int32_t I = 0, J = 0;
				while (I + 1 < ColumnsBefore || J + 1 < Columns)
				{
					const bool bUpper = J + 1 >= Columns || (I + 1 < ColumnsBefore && (I + 1) * (Columns - 1) <= (J + 1) * (ColumnsBefore - 1));
					if (bUpper)
					{
						for (const int32_t V : {Before + I, Before + I + 1, First + J}) Out.Flat.Triangles.push_back(V);
						++I;
					}
					else
					{
						for (const int32_t V : {Before + I, First + J + 1, First + J}) Out.Flat.Triangles.push_back(V);
						++J;
					}
				}
			}
			Before = First;
			ColumnsBefore = Columns;
		}
	}
} // namespace AV::Render::River
