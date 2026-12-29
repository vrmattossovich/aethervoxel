// Copyright AetherVoxel. All rights reserved.
//
// AVFallingWater.h — free falling water, and the mist of a mountain valley.
//
// At the lip water leaves the rock: it keeps its speed and falls freely, so a high fall stands off the cliff the way
// real ones do, unless a ledge pushes it out further. One sheet looks like a curtain, so a fall is several, each a
// little faster than the one behind it, that pass over each other. Where it lands a ring of splashes flies up.
//
// Texture coordinates carry the seconds the water has been falling, so a pattern that runs with the clock moves at the
// water's own speed: slow at the lip, stretched and fast below. They start at 0 at each lip: half floats, which vertices
// are packed into, cannot tell apart times far from 0, and the falls came out in blurred bands (Kanpeki, 2026-12-29).
//
// Metres, seconds. Pure C++17, no Unreal types.

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Render::Falls
{
	constexpr double Gravity = 9.81;
	constexpr double LipSpeed = 2.4;    // m/s over the edge
	constexpr double Clearance = 0.3;   // m between a fall and the rock behind it
	constexpr int MaxLayers = 3;
	constexpr int Columns = 9, RingColumns = 48, RingRows = 7;

	/** Where a fall lands. */
	struct Foot
	{
		DVec3 P;
		double Drop = 0.0; // m
		double HalfWidth = 0.0;
		DVec3 Forward;       // unit, level, away from the rock
		DVec3 Base;          // straight under the lip, at the height of P
		double LipHalfWidth = 0.0;
		// m the water stands out from Base after 1/16, 1/4, 9/16 and all of the drop: even steps in the time it has been falling.
		double Reach[4] = {};
	};

	/** The lip of a fall and the rock below it. */
	struct Lip
	{
		DVec3 P, Forward, Up;     // middle of the water at the edge; unit, level, the way it goes; vertical
		double HalfWidth = 0.0;
		double Drop = 0.0;        // m down to the water it lands in
		double Speed = LipSpeed;  // m/s
		std::vector<DVec3> Rock;  // the bed under the fall, top to bottom, on the same origin as P
	};

	struct Mesh
	{
		std::vector<DVec3> Positions, Normals;
		std::vector<float> Across, Time;    // -1..1 over the sheet; s since the lip (or since the splash)
		std::vector<float> Fallen, Drop;    // m so far (or -1 - share of a splash's way), m in all
		std::vector<float> Phase, HalfWidth; // no two sheets alike; m at the lip
		std::vector<int32_t> Triangles;
	};

	inline double SheetWidth(double HalfWidth, double Fallen)
	{
		return HalfWidth * (1.0 + 0.006 * (Fallen < 60.0 ? Fallen : 60.0)) + 0.028 * (Fallen < 90.0 ? Fallen : 90.0);
	}

	/**
	 * Seconds water has been falling after Y metres. Torn water is held back by the air and ends at about 22 m/s (measured
	 * falls run at 20 to 25); without that the pattern of a high fall raced past as a blur.
	 */
	inline double FallTime(double Y)
	{
		constexpr double Terminal = 22.0;
		const double K = Gravity * (Y > 0.0 ? Y : 0.0) / (Terminal * Terminal);
		return Terminal / Gravity * (K + std::log(1.0 + std::sqrt(1.0 - std::exp(-2.0 * K))));
	}

	/** Adds the sheets of one fall and its splash. */
	inline Foot AddFall(const Lip& L, int Layers, Mesh& Out)
	{
		const DVec3 Across = Cross(L.Up, L.Forward);
		const double Seed = std::floor(std::fabs(std::fmod(L.P.X * 0.37 + L.P.Y * 0.73 + L.P.Z * 0.51, 61.0))); // small whole numbers stay exact
		Layers = Layers < 1 ? 1 : (Layers > MaxLayers ? MaxLayers : Layers);
		std::vector<double> Ys{0.0};
		while (Ys.back() < L.Drop)
		{
			const double Step = 0.4 + 0.045 * Ys.back();
			Ys.push_back(Ys.back() + (Step < 3.0 ? Step : 3.0));
		}
		Ys.back() = L.Drop + 0.15; // into the pool
		double Landing = 0.0;
		std::vector<double> Out01(Ys.size(), 0.0); // how far out the water is, the mean of all sheets
		for (int Layer = 0; Layer < Layers; ++Layer)
		{
			const double Speed = L.Speed * (1.0 + 0.22 * Layer), Narrow = 1.0 - 0.08 * Layer;
			size_t Rock = 0;
			double Reach = 0.0;
			const int32_t First = static_cast<int32_t>(Out.Positions.size());
			for (size_t R = 0; R < Ys.size(); ++R)
			{
				const double Y = Ys[R], T = std::sqrt(2.0 * Y / Gravity);
				double X = Speed * T;
				// Never through rock that sticks out further than the water leaps.
				while (Rock < L.Rock.size() && Dot(L.P - L.Rock[Rock], L.Up) < Y)
				{
					const double Stands = Dot(L.Rock[Rock] - L.P, L.Forward) + Clearance + 0.2 * Layer;
					Reach = Stands > Reach && Y > 0.5 ? Stands : Reach;
					++Rock;
				}
				Reach = X > Reach ? X : Reach;
				X = Reach;
				Out01[R] += Reach / Layers;
				const double V = std::sqrt(Speed * Speed + 2.0 * Gravity * Y);
				const DVec3 Face = (L.Forward * V + L.Up * Speed).Normalized();
				const double Half = SheetWidth(L.HalfWidth, Y) * Narrow, Round = 0.3 * Half * (Y < 6.0 ? Y / 6.0 : 1.0);
				for (int C = 0; C < Columns; ++C)
				{
					const double A = 2.0 * C / (Columns - 1) - 1.0;
					Out.Positions.push_back(L.P + L.Forward * (X + Round * (1.0 - A * A)) + Across * (A * Half) - L.Up * Y);
					Out.Normals.push_back((Face + Across * (0.7 * A)).Normalized());
					Out.Across.push_back(static_cast<float>(A));
					Out.Time.push_back(static_cast<float>(FallTime(Y)));
					Out.Fallen.push_back(static_cast<float>(Y));
					Out.Drop.push_back(static_cast<float>(L.Drop));
					Out.Phase.push_back(static_cast<float>(Seed + 61.0 * Layer));
					Out.HalfWidth.push_back(static_cast<float>(L.HalfWidth));
				}
				if (R > 0)
				{
					for (int32_t C = 0; C + 1 < Columns; ++C)
					{
						const int32_t B = First + static_cast<int32_t>(R) * Columns + C, A = B - Columns;
						for (const int32_t I : {A, B, A + 1, A + 1, B, B + 1}) Out.Triangles.push_back(I);
					}
				}
			}
			Landing += Reach / Layers;
		}
		Foot F{L.P + L.Forward * Landing - L.Up * L.Drop, L.Drop, SheetWidth(L.HalfWidth, L.Drop), L.Forward, L.P - L.Up * L.Drop, L.HalfWidth};
		for (int I = 0; I < 4; ++I)
		{
			const double Y = L.Drop * (I + 1) * (I + 1) / 16.0;
			size_t R = 1;
			while (R + 1 < Ys.size() && Ys[R] < Y) ++R;
			const double S = (Y - Ys[R - 1]) / (Ys[R] - Ys[R - 1]);
			F.Reach[I] = Out01[R - 1] + (Out01[R] - Out01[R - 1]) * (S < 1.0 ? S : 1.0);
		}
		if (L.Drop < 2.0)
		{
			return F;
		}
		// The splash: water thrown up and outwards all around, over the rim of a low ring.
		const double Drop = L.Drop < 100.0 ? L.Drop : 100.0;
		const double Inner = 0.45 * F.HalfWidth, Outer = F.HalfWidth + 1.2 + 0.035 * Drop, High = 0.4 + 0.012 * Drop;
		const double Flight = 2.0 * std::sqrt(2.0 * High / Gravity);
		const int32_t First = static_cast<int32_t>(Out.Positions.size());
		for (int R = 0; R < RingRows; ++R)
		{
			const double S = static_cast<double>(R) / (RingRows - 1), Radius = Inner + (Outer - Inner) * S;
			for (int C = 0; C <= RingColumns; ++C)
			{
				const double Turn = 2.0 * 3.14159265358979323846 * (C % RingColumns) / RingColumns;
				const DVec3 To = L.Forward * std::cos(Turn) * 0.8 + Across * std::sin(Turn);
				// It flies higher and further on some sides than on others: an even ring looks like a fountain.
				const double Fly = 0.75 + 0.25 * std::sin(3.0 * Turn + Seed) + 0.18 * std::sin(7.0 * Turn + 2.0 * Seed);
				const double Far = 0.9 + 0.15 * std::sin(4.0 * Turn + 3.0 * Seed) + 0.1 * std::sin(9.0 * Turn + Seed);
				Out.Positions.push_back(F.P + To * (Inner + (Radius - Inner) * Far) + L.Up * (4.0 * High * Fly * S * (1.0 - S) - 0.05));
				Out.Normals.push_back((L.Up + To * 0.6).Normalized());
				Out.Across.push_back(static_cast<float>(2.0 * C / RingColumns - 1.0));
				Out.Time.push_back(static_cast<float>(S * Flight));
				Out.Fallen.push_back(static_cast<float>(-1.0 - S));
				Out.Drop.push_back(static_cast<float>(L.Drop));
				Out.Phase.push_back(static_cast<float>(Seed));
				Out.HalfWidth.push_back(static_cast<float>(3.14 * 0.5 * (Inner + Outer)));
				if (R > 0 && C < RingColumns)
				{
					const int32_t B = First + R * (RingColumns + 1) + C, A = B - RingColumns - 1;
					for (const int32_t I : {A, B, A + 1, A + 1, B, B + 1}) Out.Triangles.push_back(I);
				}
			}
		}
		return F;
	}

	/** Mist in a valley, 0..1: thickest around dawn, after rain and in damp air, gone by midday and in wind. */
	inline double ValleyMist(double SunElevationDeg, bool bMorning, double Humidity, double WindMs)
	{
		auto Smooth = [](double A, double B, double X) { X = (X - A) / (B - A); X = X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); return X * X * (3.0 - 2.0 * X); };
		const double Night = 1.0 - Smooth(-4.0, bMorning ? 24.0 : 6.0, SunElevationDeg);
		const double Damp = Smooth(0.2, 0.8, Humidity);
		const double Calm = 1.0 - Smooth(3.0, 10.0, WindMs);
		return Night * (0.35 + 0.65 * Damp) * Calm;
	}
} // namespace AV::Render::Falls
