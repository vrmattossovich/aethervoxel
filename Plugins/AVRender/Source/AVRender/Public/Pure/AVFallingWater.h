// Copyright AetherVoxel. All rights reserved.
//
// AVFallingWater.h — the surface of a mountain stream and its falls, from points on its bed.
//
// Between falls the water follows the points. At a lip it leaves the rock: it keeps its speed and falls freely, so a
// high fall stands off the cliff the way real ones do, and spreads a little on the way down. Texture coordinates
// carry the time the water has been under way, so a pattern that scrolls with the clock moves at the water's own
// speed: slow in the pools, stretched and fast in the falls.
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
	constexpr double StreamSpeed = 1.6; // m/s between falls
	constexpr double LipSpeed = 2.4;    // m/s over the edge
	constexpr double Clearance = 0.35;  // m between a fall and the rock behind it
	constexpr int Columns = 7;

	struct Point
	{
		DVec3 P;               // on the water
		bool bFalling = false; // falls from the point before to this one
	};

	/** Where a fall lands. */
	struct Foot
	{
		DVec3 P;
		double Drop = 0.0; // m
	};

	struct Row
	{
		DVec3 P, Across, Out; // middle, unit across the stream, unit away from the rock or the bed
		double HalfWidth = 0.0;
		double Time = 0.0;    // s since the source
		double Fall = 0.0;    // 0 stream, 1 falling
		double Foam = 0.0;
	};

	struct Mesh
	{
		std::vector<DVec3> Positions, Normals;
		std::vector<float> Across, Time, Fall, Foam; // per vertex; Across -1..1
		std::vector<int32_t> Triangles;
	};

	/** Points must run downstream. Up: the vertical there (one valley is small enough for one). */
	inline std::vector<Row> Trace(const std::vector<Point>& In, const DVec3& Up, double HalfWidth, std::vector<Foot>& OutFeet)
	{
		std::vector<Row> Rows;
		auto Level = [&Up](const DVec3& V) { return V - Up * Dot(V, Up); };
		double Time = 0.0, Foam = 0.0;
		DVec3 Forward{};
		for (size_t K = 0; K < In.size();)
		{
			// The way ahead, looking a few points on so that a bend does not twist the ribbon.
			const size_t Ahead = K + 3 < In.size() ? K + 3 : In.size() - 1, Behind = K >= 3 ? K - 3 : 0;
			const DVec3 Way = Level(In[Ahead].P - In[Behind].P);
			if (Way.LengthSquared() > 1.0e-6)
			{
				Forward = Way.Normalized();
			}
			if (Forward.LengthSquared() < 0.5)
			{
				++K;
				continue;
			}
			if (K + 1 >= In.size() || !In[K + 1].bFalling)
			{
				if (!Rows.empty())
				{
					const double Step = (In[K].P - Rows.back().P).Length();
					Time += Step / StreamSpeed;
					Foam = Foam > 0.02 ? Foam * std::exp(-Step / 7.0) : 0.0;
				}
				Rows.push_back({In[K].P, Cross(Up, Forward), Up, HalfWidth, Time, 0.0, Foam});
				++K;
				continue;
			}

			// A fall: from the lip In[K] to the last falling point.
			size_t End = K + 1;
			while (End + 1 < In.size() && In[End + 1].bFalling)
			{
				++End;
			}
			const DVec3 Lip = In[K].P;
			const double Drop = Dot(Lip - In[End].P, Up);
			const int Steps = Drop > 1.0 ? static_cast<int>(std::ceil(Drop)) : 1;
			size_t Rock = K;
			double Reach = 0.0;
			for (int S = 0; S <= Steps; ++S)
			{
				const double Y = Drop * S / Steps;
				double X = LipSpeed * std::sqrt(2.0 * Y / Gravity);
				// Never through a ledge that sticks out further than the water leaps.
				while (Rock < End && Dot(Lip - In[Rock].P, Up) < Y)
				{
					++Rock;
				}
				const double Ledge = Dot(In[Rock].P - Lip, Forward) + Clearance;
				X = S > 0 && Ledge > X ? Ledge : X;
				Reach = X > Reach ? X : Reach;
				const double T = std::sqrt(2.0 * Y / Gravity);
				const double Speed = std::sqrt(LipSpeed * LipSpeed + 2.0 * Gravity * Y);
				const double In01 = Y < 2.0 ? 0.5 * Y : 1.0;
				Rows.push_back({Lip + Forward * Reach - Up * Y, Cross(Up, Forward), (Forward * Speed + Up * LipSpeed).Normalized(),
					HalfWidth * (1.0 + 0.03 * (Y < 40.0 ? Y : 40.0)), Time + T, In01, In01});
			}
			Time += std::sqrt(2.0 * Drop / Gravity);
			Foam = 1.0;
			OutFeet.push_back({Rows.back().P, Drop});
			// Go on behind the place where the water lands.
			K = End + 1;
			while (K < In.size() && !In[K].bFalling && Dot(In[K].P - Rows.back().P, Forward) < 0.0)
			{
				++K;
			}
			if (K < In.size() && In[K].bFalling)
			{
				--K; // the next lip came before the landing: fall on from there
				if (Dot(In[K].P - Rows.back().P, Up) > 0.0 || K <= End)
				{
					++K;
				}
			}
		}
		return Rows;
	}

	inline Mesh Build(const std::vector<Row>& Rows)
	{
		Mesh M;
		for (const Row& R : Rows)
		{
			for (int C = 0; C < Columns; ++C)
			{
				const double A = 2.0 * C / (Columns - 1) - 1.0;
				// Falls bulge in the middle; a stream lies flat.
				const double Bulge = R.Fall * 0.35 * R.HalfWidth * (1.0 - A * A);
				M.Positions.push_back(R.P + R.Across * (A * R.HalfWidth) + R.Out * Bulge);
				M.Normals.push_back((R.Out + R.Across * (0.7 * A * R.Fall)).Normalized());
				M.Across.push_back(static_cast<float>(A));
				M.Time.push_back(static_cast<float>(R.Time));
				M.Fall.push_back(static_cast<float>(R.Fall));
				M.Foam.push_back(static_cast<float>(R.Foam));
			}
		}
		for (int32_t R = 0; R + 1 < static_cast<int32_t>(Rows.size()); ++R)
		{
			for (int32_t C = 0; C + 1 < Columns; ++C)
			{
				const int32_t A = R * Columns + C, B = A + 1, D = A + Columns, E = D + 1;
				for (const int32_t V : {A, D, B, B, D, E})
				{
					M.Triangles.push_back(V);
				}
			}
		}
		return M;
	}

	/** Mist in a valley, 0..1: thickest around dawn, after rain and in damp air, gone by midday and in wind. */
	inline double ValleyMist(double SunElevationDeg, bool bMorning, double Humidity, double WindMs)
	{
		auto Smooth = [](double A, double B, double X) { X = (X - A) / (B - A); X = X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); return X * X * (3.0 - 2.0 * X); };
		const double Night = 1.0 - Smooth(-4.0, bMorning ? 28.0 : 6.0, SunElevationDeg);
		const double Damp = Smooth(0.2, 0.8, Humidity);
		const double Calm = 1.0 - Smooth(3.0, 10.0, WindMs);
		return (0.12 + 0.88 * Night) * (0.35 + 0.65 * Damp) * Calm;
	}
} // namespace AV::Render::Falls
