// Copyright AetherVoxel. All rights reserved.
//
// AVLooseStones.h — loose pebbles and stones that lie on the ground and roll away when kicked.
//
// Where they lie is a function of the place: the planet's surface is divided into cells of about a
// metre on the faces of a cube, and a hash of the cell decides its stones, so the same pebbles are
// there when the player comes back. A kicked stone is simulated as a point with a radius: gravity,
// bounce, rolling friction on the local ground plane. That is enough for stones a boot can move and
// cannot destabilise anything. Metres, seconds, kg. Pure C++17, no Unreal types.

#pragma once

#include <cmath>
#include <cstdint>

#include "Pure/AVMath.h"
#include "Pure/AVTerrainMaterials.h"

namespace AV::Render::Stones
{
	constexpr int MaxPerCell = 4;

	struct Cell
	{
		int32_t Face = 0; // 0..5: +X -X +Y -Y +Z -Z
		int32_t U = 0, V = 0;

		bool operator==(const Cell& O) const { return Face == O.Face && U == O.U && V == O.V; }
	};

	/** Cells per face half-width: about a metre at the middle of a face. */
	inline double CellsPerFace(double RadiusM) { return std::fmax(1.0, std::floor(RadiusM)); }

	inline Cell CellAt(const DVec3& P, double RadiusM)
	{
		const double A[3] = {P.X, P.Y, P.Z};
		int Axis = 0;
		for (int I = 1; I < 3; ++I)
		{
			if (std::fabs(A[I]) > std::fabs(A[Axis])) { Axis = I; }
		}
		const double D = std::fmax(std::fabs(A[Axis]), 1.0e-9), N = CellsPerFace(RadiusM);
		Cell C;
		C.Face = 2 * Axis + (A[Axis] < 0.0 ? 1 : 0);
		C.U = int32_t(std::floor(A[(Axis + 1) % 3] / D * N));
		C.V = int32_t(std::floor(A[(Axis + 2) % 3] / D * N));
		return C;
	}

	/** Unit direction of a point inside a cell (Fu, Fv in 0..1). */
	inline DVec3 Direction(const Cell& C, double Fu, double Fv, double RadiusM)
	{
		const double N = CellsPerFace(RadiusM);
		const int Axis = C.Face / 2;
		double A[3];
		A[Axis] = C.Face % 2 ? -1.0 : 1.0;
		A[(Axis + 1) % 3] = (C.U + Fu) / N;
		A[(Axis + 2) % 3] = (C.V + Fv) / N;
		return DVec3{A[0], A[1], A[2]}.Normalized();
	}

	/** Stones per cell on a ground, 0..MaxPerCell. */
	inline double Density(uint8_t Material)
	{
		switch (Material)
		{
		case Mat::Gravel: return 3.2;
		case Mat::Regolith: return 1.6;
		case Mat::DarkRegolith: return 1.6;
		case Mat::Permafrost: return 1.5;
		case Mat::Basalt: return 1.4;
		case Mat::Rock: return 1.2;
		case Mat::Granite: return 1.2;
		case Mat::Limestone: return 1.2;
		case Mat::Sandstone: return 1.0;
		case Mat::Dirt: return 0.5;
		case Mat::Clay: return 0.3;
		case Mat::RedSand: return 0.25;
		case Mat::ForestFloor: return 0.2;
		case Mat::Mud: return 0.12;
		case Mat::Sand: return 0.1;
		case Mat::DryGrass: return 0.15;
		case Mat::Grass: return 0.06;
		default: return 0.0; // snow, ice, ash, crystal, worked stone, water
		}
	}

	/** A number 0..1 that belongs to this cell, stone and purpose. */
	inline double Chance(const Cell& C, uint32_t Seed, int Stone, int Salt)
	{
		uint64_t H = uint64_t(Seed) * 0x9E3779B97F4A7C15ull;
		for (const uint64_t K : {uint64_t(uint32_t(C.U)), uint64_t(uint32_t(C.V)), uint64_t(C.Face * 4096 + Stone * 64 + Salt)})
		{
			H = (H ^ K) * 0xBF58476D1CE4E5B9ull;
			H ^= H >> 29;
		}
		H *= 0x94D049BB133111EBull;
		H ^= H >> 32;
		return double(H >> 11) / 9007199254740992.0;
	}

	inline int Count(const Cell& C, uint32_t Seed, uint8_t Material)
	{
		const double D = Density(Material);
		const int Whole = int(D);
		const int N = Whole + (Chance(C, Seed, 0, 1) < D - Whole ? 1 : 0);
		return N < MaxPerCell ? N : MaxPerCell;
	}

	/** Longest side, metres: many pebbles, few stones that fill a hand. */
	inline double Size(const Cell& C, uint32_t Seed, int Stone)
	{
		const double T = Chance(C, Seed, Stone, 2);
		return 0.025 + 0.115 * T * T * T;
	}

	struct Body
	{
		DVec3 P;       // centre
		DVec3 V;       // m/s
		DVec3 Spin;    // rad/s, axis times rate
		double Radius = 0.03;
		bool bMoving = false;
	};

	/**
	 * A boot at Feet moving at Velocity meets the stone. A light stone leaves faster than the boot, a
	 * heavy one barely moves. Returns true when it was kicked.
	 */
	inline bool Kick(Body& B, const DVec3& Feet, const DVec3& Velocity, const DVec3& Up)
	{
		const DVec3 Along = Velocity - Up * Dot(Velocity, Up);
		const double Speed = Along.Length();
		DVec3 D = B.P - Feet;
		const double Height = Dot(D, Up);
		D = D - Up * Height;
		if (Speed < 0.8 || D.Length() > 0.17 + B.Radius || std::fabs(Height) > 0.35 || Dot(D, Along) < 0.0)
		{
			return false; // standing, out of reach, or already behind the boot
		}
		if (B.bMoving && Dot(B.V, Along) > Speed * Speed * 0.8)
		{
			return false; // it already runs ahead
		}
		const double Mass = 2600.0 * 4.0 * B.Radius * B.Radius * B.Radius * 0.6; // a flattened stone
		const double Gain = 1.5 / (1.0 + Mass / 1.2);
		const DVec3 Side = D.Length() > 1.0e-4 ? D.Normalized() : Along * (1.0 / Speed);
		const DVec3 Dir = (Along * (1.0 / Speed) + Side * 0.45).Normalized();
		const double Out = std::fmin(Speed * Gain, 9.0);
		B.V = Dir * Out + Up * (0.22 * Out);
		B.Spin = Cross(Up, Dir) * (Out / B.Radius * 0.6);
		B.bMoving = true;
		return true;
	}

	/** One step (clamped to 1/20 s) above the plane through Ground with unit Normal. */
	inline void Step(Body& B, const DVec3& Ground, const DVec3& Normal, const DVec3& Gravity, double Dt)
	{
		if (!B.bMoving)
		{
			return;
		}
		Dt = Dt < 0.0 ? 0.0 : (Dt > 0.05 ? 0.05 : Dt);
		B.V += Gravity * Dt;
		B.P += B.V * Dt;
		const double Rest = B.Radius * 0.6; // stones lie on their flat side, a little in the ground
		const double Gap = Dot(B.P - Ground, Normal) - Rest;
		if (Gap > 0.002)
		{
			return;
		}
		B.P -= Normal * (Gap < 0.0 ? Gap : 0.0);
		const double In = Dot(B.V, Normal);
		DVec3 Slide = B.V - Normal * In;
		const double G = Gravity.Length();
		const double Bounce = In < -0.4 ? -0.32 * In : 0.0;
		// Rolling and scraping: 0.45 g while in contact, a share more at each impact.
		const double Speed = Slide.Length();
		const double Loss = 0.45 * G * Dt + (In < -0.4 ? 0.25 * -In : 0.0);
		Slide = Speed > Loss ? Slide * ((Speed - Loss) / Speed) : DVec3{};
		B.V = Slide + Normal * Bounce;
		B.Spin = Cross(Normal, Slide) * (1.0 / B.Radius);
		if (Bounce == 0.0 && Slide.Length() < 0.05)
		{
			B.V = DVec3{};
			B.Spin = DVec3{};
			B.bMoving = false;
		}
	}
} // namespace AV::Render::Stones
