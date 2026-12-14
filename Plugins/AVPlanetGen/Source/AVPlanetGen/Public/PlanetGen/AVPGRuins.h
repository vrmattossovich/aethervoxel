// Copyright AetherVoxel. All rights reserved.
//
// AVPGRuins.h — hand-authored SDF blueprints for ruins and constructed landmarks.
//
// A blueprint is a small CSG tree of exact (or conservative) signed-distance primitives in its own
// metre space: X across, Y up, Z depth, origin on the ground at the footprint centre. Primitives:
//
//   Box       rounded box, optional taper towards the top (obelisks, monoliths, blocks)
//   Cylinder  capped column
//   Tube      hollow capped cylinder (towers, wells)
//   Arch      semicircular ring on two pillars, extruded in Z (gates, aqueducts)
//
// Each part has its own orthonormal frame (Up / Fwd vectors, baked once with sqrt only), a union or
// subtract op, and flags that the per-site weathering reads:
//
//   Grounded   extended down by the site's foundation depth so it never floats on a slope
//   Breakable  may be snapped off by a tilted, noise-jagged cut plane (a collapsed top)
//   Crumbling  always snapped (tower crowns)
//   Optional   may be missing altogether (decay)
//   ParentA/B  only present while these parts are present and unbroken (lintels, architraves)
//
// The generator (AVPGGenerator.h) owns placement: one site per lattice cell per ruin layer,
// validated on the ground, oriented by a hashed yaw, scaled, sunk, eroded by noise and smooth-
// unioned into the terrain. This header is the pure geometry: no planet, no libm transcendentals
// (only + - * / sqrt), so the bits are identical on every compiler (golden hashes depend on it).

#pragma once

#include "AVPGNoise.h"

#include <cstdint>
#include <string>
#include <vector>

namespace AV::PlanetGen
{
	enum class RuinShape : uint8_t
	{
		Box,
		Cylinder,
		Tube,
		Arch,
	};

	namespace RuinFlag
	{
		constexpr uint8_t Grounded = 1;
		constexpr uint8_t Breakable = 2;
		constexpr uint8_t Optional = 4;
		constexpr uint8_t Subtract = 8;
		constexpr uint8_t Crumbling = 16; // always snapped (tower tops), however low the decay
	} // namespace RuinFlag

	/**
	 * One primitive. Sizes are half-extents in metres at blueprint scale 1:
	 *   Box:      Size = (half x, half y, half z), Taper = top/bottom width ratio, Round = edge radius
	 *   Cylinder: Size = (radius, half height, -)
	 *   Tube:     Size = (outer radius, half height, wall thickness)
	 *   Arch:     Size = (inner radius, pillar height below the springline, half depth), Ring = ring thickness;
	 *             Centre is the springline centre (the arch's crown is at Centre.Y + Size.X + Ring)
	 */
	struct RuinPart
	{
		RuinShape Shape = RuinShape::Box;
		uint8_t Flags = 0;
		int16_t ParentA = -1;
		int16_t ParentB = -1;
		DVec3 Centre;
		DVec3 Size{1.0, 1.0, 1.0};
		double Ring = 1.0;
		double Taper = 1.0;
		double Round = 0.0;
		DVec3 Up{0.0, 1.0, 0.0};
		DVec3 Fwd{1.0, 0.0, 0.0};

		// Baked by RuinBlueprint::Bake().
		DVec3 AX{1.0, 0.0, 0.0}, AY{0.0, 1.0, 0.0}, AZ{0.0, 0.0, 1.0};
		double BoundR = 0.0;     // bounding sphere radius around Centre (without foundation)
		double Thickness = 0.0;  // smallest feature, m (LOD culling)
		double TaperCorr = 1.0;  // Lipschitz correction of a tapered box
		double HalfHeight = 0.0; // along AY, for cuts and foundations

		bool Is(uint8_t F) const { return (Flags & F) != 0; }
	};

	/** What a site shows on a map and in the HUD. */
	enum class RuinCategory : uint8_t
	{
		Ruin,
		Monolith,
		StoneCircle,
		Tower,
		Temple,
		Arch,
	};

	inline const char* RuinCategoryName(RuinCategory C)
	{
		switch (C)
		{
		case RuinCategory::Ruin: return "Ruin";
		case RuinCategory::Monolith: return "Monolith";
		case RuinCategory::StoneCircle: return "Stone circle";
		case RuinCategory::Tower: return "Tower";
		case RuinCategory::Temple: return "Temple";
		case RuinCategory::Arch: return "Arch";
		}
		return "Ruin";
	}

	struct RuinBlueprint
	{
		std::string Name;
		RuinCategory Category = RuinCategory::Ruin;
		/** Display name template; '%' is replaced by a generated proper name ("Arch of %"). */
		std::string NamePattern = "Ruins of %";
		std::vector<RuinPart> Parts;

		// Baked.
		double FootprintRadius = 0.0; // horizontal reach from the origin, m
		double Height = 0.0;          // top above the origin, m
		double MinThickness = 1e9;    // thinnest part, m

		void Bake()
		{
			FootprintRadius = 0.0;
			Height = 0.0;
			MinThickness = 1e9;
			for (size_t I = 0; I < Parts.size(); ++I)
			{
				RuinPart& P = Parts[I];
				P.AY = P.Up.Normalized();
				DVec3 F = P.Fwd - P.AY * Dot(P.Fwd, P.AY);
				P.AX = F.Normalized();
				P.AZ = Cross(P.AX, P.AY);
				const DVec3& S = P.Size;
				double Reach = 0.0;
				switch (P.Shape)
				{
				case RuinShape::Box:
				{
					Reach = std::sqrt(S.X * S.X + S.Y * S.Y + S.Z * S.Z);
					P.Thickness = 2.0 * (S.X < S.Z ? S.X : S.Z) * (P.Taper < 1.0 ? P.Taper : 1.0);
					P.HalfHeight = S.Y;
					const double Wide = S.X > S.Z ? S.X : S.Z;
					const double Slope = (1.0 - P.Taper) * Wide / (2.0 * S.Y);
					P.TaperCorr = 1.0 / std::sqrt(1.0 + Slope * Slope);
					break;
				}
				case RuinShape::Cylinder:
					Reach = std::sqrt(S.X * S.X + S.Y * S.Y);
					P.Thickness = 2.0 * S.X;
					P.HalfHeight = S.Y;
					break;
				case RuinShape::Tube:
					Reach = std::sqrt(S.X * S.X + S.Y * S.Y);
					P.Thickness = S.Z;
					P.HalfHeight = S.Y;
					break;
				case RuinShape::Arch:
				{
					const double Outer = S.X + P.Ring;
					const double Up = Outer > S.Y ? Outer : S.Y;
					Reach = std::sqrt(Outer * Outer + Up * Up + S.Z * S.Z);
					P.Thickness = P.Ring < 2.0 * S.Z ? P.Ring : 2.0 * S.Z;
					P.HalfHeight = 0.5 * (Outer + S.Y);
					break;
				}
				}
				P.BoundR = Reach + P.Round + 0.01;
				if (P.Is(RuinFlag::Subtract))
				{
					continue;
				}
				MinThickness = P.Thickness < MinThickness ? P.Thickness : MinThickness;
				const double Horiz = std::sqrt(P.Centre.X * P.Centre.X + P.Centre.Z * P.Centre.Z) + P.BoundR;
				FootprintRadius = Horiz > FootprintRadius ? Horiz : FootprintRadius;
				const double Top = P.Centre.Y + P.BoundR;
				Height = Top > Height ? Top : Height;
			}
		}
	};

	namespace RuinSdf
	{
		inline double Abs(double V) { return V < 0.0 ? -V : V; }
		inline double Max0(double V) { return V > 0.0 ? V : 0.0; }

		/** 2D box distance from the two per-axis excesses. */
		inline double Box2(double WX, double WY)
		{
			const double OX = Max0(WX), OY = Max0(WY);
			const double In = WX > WY ? WX : WY;
			return std::sqrt(OX * OX + OY * OY) + (In < 0.0 ? In : 0.0);
		}

		inline double Box3(double WX, double WY, double WZ)
		{
			const double OX = Max0(WX), OY = Max0(WY), OZ = Max0(WZ);
			double In = WX > WY ? WX : WY;
			In = In > WZ ? In : WZ;
			return std::sqrt(OX * OX + OY * OY + OZ * OZ) + (In < 0.0 ? In : 0.0);
		}

		/**
		 * Distance to a part at part-local point Q (Q.Y measured from the part centre along AY).
		 * Found extends grounded parts downwards by that many metres.
		 */
		inline double Part(const RuinPart& P, const DVec3& Q, double Found)
		{
			const DVec3& S = P.Size;
			double QY = Q.Y;
			double HY = S.Y;
			if (Found > 0.0 && P.Shape != RuinShape::Arch)
			{
				QY += 0.5 * Found;
				HY += 0.5 * Found;
			}
			switch (P.Shape)
			{
			case RuinShape::Box:
			{
				double SX = S.X, SZ = S.Z;
				if (P.Taper != 1.0)
				{
					// Width shrinks linearly from the original bottom (-S.Y) to the top.
					double T = (Q.Y + S.Y) / (2.0 * S.Y);
					T = T < 0.0 ? 0.0 : (T > 1.0 ? 1.0 : T);
					const double W = 1.0 + (P.Taper - 1.0) * T;
					SX *= W;
					SZ *= W;
				}
				const double Rd = P.Round;
				const double D = Box3(Abs(Q.X) - (SX - Rd), Abs(QY) - (HY - Rd), Abs(Q.Z) - (SZ - Rd)) - Rd;
				return P.Taper != 1.0 ? D * P.TaperCorr : D;
			}
			case RuinShape::Cylinder:
			{
				const double Rr = std::sqrt(Q.X * Q.X + Q.Z * Q.Z);
				return Box2(Rr - S.X, Abs(QY) - HY);
			}
			case RuinShape::Tube:
			{
				const double Rr = std::sqrt(Q.X * Q.X + Q.Z * Q.Z);
				const double Mid = S.X - 0.5 * S.Z;
				return Box2(Abs(Rr - Mid) - 0.5 * S.Z, Abs(QY) - HY);
			}
			case RuinShape::Arch:
			{
				const double Rm = S.X + 0.5 * P.Ring;
				double D2;
				if (Q.Y >= 0.0)
				{
					D2 = Abs(std::sqrt(Q.X * Q.X + Q.Y * Q.Y) - Rm) - 0.5 * P.Ring;
				}
				else
				{
					D2 = Box2(Abs(Abs(Q.X) - Rm) - 0.5 * P.Ring, -Q.Y - (S.Y + Found));
				}
				return Box2(D2, Abs(Q.Z) - S.Z);
			}
			}
			return 1e9;
		}

		/** Blueprint-space point to part-local. */
		inline DVec3 ToPart(const RuinPart& P, const DVec3& B)
		{
			const DVec3 R = B - P.Centre;
			return {Dot(R, P.AX), Dot(R, P.AY), Dot(R, P.AZ)};
		}
	} // namespace RuinSdf

	/**
	 * The built-in blueprint library. Positions are authored by hand in metres; ring layouts use
	 * literal cos/sin tables so no transcendental runs at load time either.
	 */
	namespace RuinLib
	{
		inline RuinPart Box(DVec3 C, DVec3 Half, uint8_t Flags = 0, double Round = 0.06)
		{
			RuinPart P;
			P.Shape = RuinShape::Box;
			P.Centre = C;
			P.Size = Half;
			P.Flags = Flags;
			P.Round = Round;
			return P;
		}

		inline RuinPart Column(DVec3 C, double R, double HalfH, uint8_t Flags = 0)
		{
			RuinPart P;
			P.Shape = RuinShape::Cylinder;
			P.Centre = C;
			P.Size = {R, HalfH, 0.0};
			P.Flags = Flags;
			return P;
		}

		inline RuinPart Tube(DVec3 C, double R, double HalfH, double Wall, uint8_t Flags = 0)
		{
			RuinPart P;
			P.Shape = RuinShape::Tube;
			P.Centre = C;
			P.Size = {R, HalfH, Wall};
			P.Flags = Flags;
			return P;
		}

		inline RuinPart Arch(DVec3 Springline, double InnerR, double PillarH, double HalfDepth, double Ring, uint8_t Flags = 0)
		{
			RuinPart P;
			P.Shape = RuinShape::Arch;
			P.Centre = Springline;
			P.Size = {InnerR, PillarH, HalfDepth};
			P.Ring = Ring;
			P.Flags = Flags;
			return P;
		}

		inline RuinPart Oriented(RuinPart P, DVec3 Up, DVec3 Fwd)
		{
			P.Up = Up;
			P.Fwd = Fwd;
			return P;
		}

		inline RuinPart Parents(RuinPart P, int A, int B = -1)
		{
			P.ParentA = static_cast<int16_t>(A);
			P.ParentB = static_cast<int16_t>(B);
			return P;
		}

		constexpr uint8_t G = RuinFlag::Grounded;
		constexpr uint8_t Br = RuinFlag::Breakable;
		constexpr uint8_t Op = RuinFlag::Optional;
		constexpr uint8_t Sub = RuinFlag::Subtract;

		// cos/sin of k * 30 degrees.
		constexpr double Cos12[12] = {1.0, 0.866025404, 0.5, 0.0, -0.5, -0.866025404, -1.0, -0.866025404, -0.5, 0.0, 0.5, 0.866025404};
		constexpr double Sin12[12] = {0.0, 0.5, 0.866025404, 1.0, 0.866025404, 0.5, 0.0, -0.5, -0.866025404, -1.0, -0.866025404, -0.5};

		/** A lone weathered gate: one arch on plinths, a toppled block and rubble. ~9.5 m tall. */
		inline RuinBlueprint ArchGate()
		{
			RuinBlueprint B;
			B.Name = "ArchGate";
			B.Category = RuinCategory::Arch;
			B.NamePattern = "Arch of %";
			B.Parts = {
				Box({-3.8, 0.5, 0.0}, {1.05, 0.5, 1.2}, G),
				Box({3.8, 0.5, 0.0}, {1.05, 0.5, 1.2}, G),
				Arch({0.0, 5.0, 0.0}, 3.2, 4.0, 0.85, 1.15),
				Box({0.0, 9.55, 0.0}, {1.1, 0.35, 0.95}, Op),
				Oriented(Box({5.6, 0.45, 2.6}, {0.95, 0.45, 0.6}, G | Op), {0.12, 1.0, 0.0}, {0.8, 0.0, 0.6}),
				Oriented(Box({-5.0, 0.3, -2.1}, {0.6, 0.3, 0.5}, G | Op), {0.0, 1.0, 0.2}, {0.6, 0.0, -0.8}),
				Oriented(Box({1.4, 0.25, -2.8}, {0.45, 0.25, 0.4}, G | Op), {0.1, 1.0, 0.1}, {1.0, 0.0, 0.3}),
			};
			B.Parts[3] = Parents(B.Parts[3], 2);
			return B;
		}

		/** A temple colonnade: stepped stylobate, two rows of six columns, capitals and architraves. */
		inline RuinBlueprint Colonnade()
		{
			RuinBlueprint B;
			B.Name = "Colonnade";
			B.Category = RuinCategory::Temple;
			B.NamePattern = "Temple of %";
			B.Parts.push_back(Box({0.0, 0.2, 0.0}, {10.4, 0.2, 5.2}, G, 0.08));   // 0 lower step
			B.Parts.push_back(Box({0.0, 0.6, 0.0}, {9.6, 0.2, 4.4}, G, 0.08));    // 1 upper step
			const double Xs[6] = {-7.5, -4.5, -1.5, 1.5, 4.5, 7.5};
			const double Zs[2] = {-3.0, 3.0};
			int Col[2][6];
			for (int Row = 0; Row < 2; ++Row)
			{
				for (int K = 0; K < 6; ++K)
				{
					Col[Row][K] = static_cast<int>(B.Parts.size());
					B.Parts.push_back(Column({Xs[K], 0.8 + 3.4, Zs[Row]}, 0.55, 3.4, Br | ((K + Row) % 4 == 1 ? Op : 0)));
				}
			}
			for (int Row = 0; Row < 2; ++Row)
			{
				for (int K = 0; K < 6; ++K)
				{
					B.Parts.push_back(Parents(Box({Xs[K], 7.8 + 0.2, Zs[Row]}, {0.8, 0.2, 0.8}, 0, 0.05), Col[Row][K]));
				}
			}
			for (int Row = 0; Row < 2; ++Row)
			{
				for (int K = 0; K < 5; ++K)
				{
					B.Parts.push_back(Parents(Box({0.5 * (Xs[K] + Xs[K + 1]), 8.2 + 0.35, Zs[Row]}, {1.9, 0.35, 0.55}, Op, 0.05), Col[Row][K], Col[Row][K + 1]));
				}
			}
			// Toppled drums and a fallen architrave block in front.
			B.Parts.push_back(Oriented(Column({-6.0, 0.55, 7.2}, 0.55, 1.2, G | Op), {1.0, 0.0, 0.25}, {0.0, 1.0, 0.0}));
			B.Parts.push_back(Oriented(Column({-3.3, 0.55, 7.6}, 0.55, 0.9, G | Op), {1.0, 0.0, -0.35}, {0.0, 1.0, 0.0}));
			B.Parts.push_back(Oriented(Box({4.8, 0.4, 7.0}, {1.8, 0.4, 0.55}, G | Op), {0.0, 1.0, 0.08}, {0.95, 0.0, 0.3}));
			return B;
		}

		/** A ring of twelve standing stones with three trilithon lintels and a central altar. */
		inline RuinBlueprint StoneCircle()
		{
			RuinBlueprint B;
			B.Name = "StoneCircle";
			B.Category = RuinCategory::StoneCircle;
			B.NamePattern = "Stones of %";
			constexpr double Ring = 9.0;
			int Stone[12];
			for (int K = 0; K < 12; ++K)
			{
				const double C = Cos12[K], S = Sin12[K];
				Stone[K] = static_cast<int>(B.Parts.size());
				// Stones face the centre; a slight inward or outward lean varies per stone.
				const double Lean = ((K * 7) % 5 - 2) * 0.04;
				B.Parts.push_back(Oriented(Box({Ring * C, 2.6, Ring * S}, {0.85, 2.6, 0.5}, G | Br | (K % 3 == 2 ? Op : 0), 0.18),
					{C * Lean, 1.0, S * Lean}, {-S, 0.0, C}));
			}
			// Lintels across stones 0-1, 4-5 and 8-9 (trilithons).
			for (int K = 0; K < 12; K += 4)
			{
				const double C = 0.5 * (Cos12[K] + Cos12[K + 1]), S = 0.5 * (Sin12[K] + Sin12[K + 1]);
				const double TX = Cos12[K + 1] - Cos12[K], TZ = Sin12[K + 1] - Sin12[K];
				B.Parts.push_back(Parents(Oriented(Box({Ring * 0.985 * C, 5.55, Ring * 0.985 * S}, {2.9, 0.38, 0.55}, Op, 0.12),
					{0.0, 1.0, 0.0}, {TX, 0.0, TZ}), Stone[K], Stone[K + 1]));
			}
			B.Parts.push_back(Box({0.0, 0.45, 0.0}, {1.5, 0.45, 0.9}, G, 0.12)); // altar
			B.Parts.push_back(Oriented(Box({3.6, 0.35, -5.5}, {0.85, 0.5, 2.4}, G | Op, 0.18), {0.0, 0.2, 1.0}, {0.9, 0.0, 0.2})); // fallen stone
			return B;
		}

		/** A broken round watchtower: thick hollow wall, a doorway, windows, rubble at the foot. */
		inline RuinBlueprint Watchtower()
		{
			RuinBlueprint B;
			B.Name = "Watchtower";
			B.Category = RuinCategory::Tower;
			B.NamePattern = "% Watch";
			B.Parts = {
				Tube({0.0, 7.5, 0.0}, 4.4, 7.5, 1.1, G | Br | RuinFlag::Crumbling),
				Tube({0.0, 0.6, 0.0}, 5.0, 0.6, 1.6, G),
				Box({0.0, 1.7, 4.2}, {0.85, 1.7, 1.6}, Sub, 0.0),
				Box({4.2, 8.6, 0.0}, {1.6, 0.9, 0.45}, Sub, 0.0),
				Box({-4.2, 8.6, 0.0}, {1.6, 0.9, 0.45}, Sub, 0.0),
				Box({0.0, 11.8, -4.2}, {0.45, 0.9, 1.6}, Sub, 0.0),
				Oriented(Box({6.6, 0.45, 2.2}, {0.9, 0.45, 0.6}, G | Op), {0.2, 1.0, 0.0}, {0.7, 0.0, 0.7}),
				Oriented(Box({5.9, 0.35, -3.4}, {0.7, 0.35, 0.5}, G | Op), {0.0, 1.0, 0.15}, {0.3, 0.0, 1.0}),
				Oriented(Box({-6.4, 0.4, 1.0}, {0.8, 0.4, 0.55}, G | Op), {-0.1, 1.0, 0.1}, {1.0, 0.0, -0.2}),
			};
			for (int I = 3; I <= 5; ++I)
			{
				B.Parts[static_cast<size_t>(I)] = Parents(B.Parts[static_cast<size_t>(I)], 0);
			}
			return B;
		}

		/** The shell of a stone hall: four collapsing walls with a doorway and windows. */
		inline RuinBlueprint Hall()
		{
			RuinBlueprint B;
			B.Name = "Hall";
			B.Category = RuinCategory::Ruin;
			B.NamePattern = "Ruins of %";
			B.Parts = {
				Box({0.0, 0.25, 0.0}, {8.2, 0.25, 6.2}, G, 0.05),          // 0 floor slab
				Box({0.0, 3.0, -5.6}, {7.6, 3.0, 0.5}, G | Br),            // 1 back wall
				Box({0.0, 3.0, 5.6}, {7.6, 3.0, 0.5}, G | Br),             // 2 front wall
				Box({-7.1, 3.0, 0.0}, {0.5, 3.0, 5.1}, G | Br),            // 3 left wall
				Box({7.1, 3.0, 0.0}, {0.5, 3.0, 5.1}, G | Br | Op),        // 4 right wall
				Box({0.0, 1.8, 5.6}, {1.1, 1.8, 0.9}, Sub, 0.0),           // 5 doorway
				Box({-4.2, 3.9, -5.6}, {0.7, 1.0, 0.9}, Sub, 0.0),         // 6 windows
				Box({4.2, 3.9, -5.6}, {0.7, 1.0, 0.9}, Sub, 0.0),
				Box({-7.1, 3.9, 2.2}, {0.9, 1.0, 0.7}, Sub, 0.0),
				Oriented(Box({9.6, 0.4, 2.0}, {1.2, 0.4, 0.5}, G | Op), {0.1, 1.0, 0.0}, {0.3, 0.0, 1.0}),
				Oriented(Box({9.3, 0.3, -2.4}, {0.6, 0.3, 0.5}, G | Op), {0.0, 1.0, 0.2}, {1.0, 0.0, 0.4}),
				Oriented(Box({-2.5, 0.3, 7.7}, {0.7, 0.3, 0.45}, G | Op), {0.1, 1.0, 0.1}, {0.9, 0.0, -0.4}),
			};
			for (int I = 6; I <= 8; ++I)
			{
				B.Parts[static_cast<size_t>(I)] = Parents(B.Parts[static_cast<size_t>(I)], I <= 7 ? 1 : 3);
			}
			return B;
		}

		/** A three-span aqueduct fragment with its water channel on top. */
		inline RuinBlueprint Aqueduct()
		{
			RuinBlueprint B;
			B.Name = "Aqueduct";
			B.Category = RuinCategory::Arch;
			B.NamePattern = "% Aqueduct";
			B.Parts = {
				Arch({-8.4, 6.0, 0.0}, 2.6, 6.0, 1.0, 1.6, G | Br),
				Arch({0.0, 6.0, 0.0}, 2.6, 6.0, 1.0, 1.6, G | Br),
				Arch({8.4, 6.0, 0.0}, 2.6, 6.0, 1.0, 1.6, G | Br | Op),
				Box({-8.4, 10.7, 0.0}, {4.2, 0.5, 1.0}, Op, 0.04),
				Box({0.0, 10.7, 0.0}, {4.2, 0.5, 1.0}, Op, 0.04),
				Box({8.4, 10.7, 0.0}, {4.2, 0.5, 1.0}, Op, 0.04),
				Box({0.0, 11.3, 0.0}, {12.6, 0.3, 0.4}, Sub, 0.0), // channel
			};
			B.Parts[3] = Parents(B.Parts[3], 0);
			B.Parts[4] = Parents(B.Parts[4], 1);
			B.Parts[5] = Parents(B.Parts[5], 2);
			return B;
		}

		/** A colossal tapered monolith on a plinth (visible from kilometres away). ~36 m at scale 1. */
		inline RuinBlueprint Monolith()
		{
			RuinBlueprint B;
			B.Name = "Monolith";
			B.Category = RuinCategory::Monolith;
			B.NamePattern = "% Monolith";
			RuinPart Shaft = Box({0.0, 1.2 + 17.0, 0.0}, {2.4, 17.0, 1.2}, 0, 0.1);
			Shaft.Taper = 0.62;
			B.Parts = {
				Box({0.0, 0.6, 0.0}, {4.4, 0.6, 3.2}, G, 0.1),
				Oriented(Shaft, {0.03, 1.0, 0.0}, {1.0, 0.0, 0.0}),
				Oriented(Box({6.2, 0.6, 1.5}, {1.4, 0.6, 0.9}, G | Op, 0.1), {0.0, 1.0, 0.2}, {0.9, 0.0, 0.4}),
			};
			return B;
		}

		/** A stepped temple pyramid with a shrine on top (desert worlds bury most of it). */
		inline RuinBlueprint StepTemple()
		{
			RuinBlueprint B;
			B.Name = "StepTemple";
			B.Category = RuinCategory::Temple;
			B.NamePattern = "Temple of %";
			B.Parts = {
				Box({0.0, 1.5, 0.0}, {13.0, 1.5, 13.0}, G | Br, 0.1),
				Box({0.0, 4.5, 0.0}, {10.2, 1.5, 10.2}, Br, 0.1),
				Box({0.0, 7.5, 0.0}, {7.4, 1.5, 7.4}, Br, 0.1),
				Box({0.0, 10.5, 0.0}, {4.8, 1.5, 4.8}, Br, 0.1),
				Box({0.0, 14.0, 0.0}, {2.8, 2.0, 2.8}, Br | Op, 0.08),
				Box({0.0, 13.6, 2.6}, {0.8, 1.6, 0.9}, Sub, 0.0),
				Box({0.0, 6.2, 11.4}, {1.8, 6.2, 1.2}, 0, 0.05), // stair ramp, cut below by the cut planes
			};
			B.Parts[1] = Parents(B.Parts[1], 0);
			B.Parts[2] = Parents(B.Parts[2], 1);
			B.Parts[3] = Parents(B.Parts[3], 2);
			B.Parts[4] = Parents(B.Parts[4], 3);
			B.Parts[5] = Parents(B.Parts[5], 4);
			// The stair is a slab leaning back onto the faces.
			B.Parts[6] = Oriented(B.Parts[6], {0.0, 1.0, -0.82}, {1.0, 0.0, 0.0});
			B.Parts[6].Flags = G | Br;
			return B;
		}

		/** Lifeless worlds: a ring of seven black shards leaning outward around a central pillar. */
		inline RuinBlueprint ShardRing()
		{
			RuinBlueprint B;
			B.Name = "ShardRing";
			B.Category = RuinCategory::Monolith;
			B.NamePattern = "% Shards";
			constexpr double Ring = 11.0;
			// Seven of the twelve 30-degree directions, irregularly spaced.
			const int Dirs[7] = {0, 2, 3, 5, 7, 8, 10};
			for (int I = 0; I < 7; ++I)
			{
				const double C = Cos12[Dirs[I]], S = Sin12[Dirs[I]];
				const double H = 5.5 + 1.5 * ((I * 5) % 4);
				RuinPart Shard = Box({Ring * C, H, Ring * S}, {0.9, H, 0.35}, G | Br, 0.02);
				Shard.Taper = 0.25;
				B.Parts.push_back(Oriented(Shard, {C * 0.22, 1.0, S * 0.22}, {-S, 0.0, C}));
			}
			RuinPart Core = Box({0.0, 9.0, 0.0}, {1.3, 9.0, 1.3}, G, 0.02);
			Core.Taper = 0.55;
			B.Parts.push_back(Core);
			return B;
		}

		inline std::vector<RuinBlueprint> MakeAll()
		{
			std::vector<RuinBlueprint> All = {ArchGate(), Colonnade(), StoneCircle(), Watchtower(), Hall(), Aqueduct(), Monolith(), StepTemple(), ShardRing()};
			for (RuinBlueprint& B : All)
			{
				B.Bake();
			}
			return All;
		}
	} // namespace RuinLib

	/** The process-wide library (built once, immutable afterwards, thread-safe). */
	inline const std::vector<RuinBlueprint>& RuinLibrary()
	{
		static const std::vector<RuinBlueprint> Library = RuinLib::MakeAll();
		return Library;
	}

	/** Library index of a blueprint by name, or -1. */
	inline int32_t FindRuinBlueprint(const std::string& Name)
	{
		const std::vector<RuinBlueprint>& L = RuinLibrary();
		for (size_t I = 0; I < L.size(); ++I)
		{
			if (L[I].Name == Name)
			{
				return static_cast<int32_t>(I);
			}
		}
		return -1;
	}

	/** A pronounceable proper name from a hash ("Velmaris", "Oskaten"). Deterministic everywhere. */
	inline std::string RuinProperName(uint64_t Hash)
	{
		static const char* const Onsets[] = {"V", "K", "S", "T", "M", "R", "D", "L", "N", "Th", "Br", "Gr", "Al", "Or", "El", "Z"};
		static const char* const Vowels[] = {"a", "e", "i", "o", "u", "ae", "ai", "y"};
		static const char* const Codas[] = {"l", "r", "n", "s", "th", "m", "k", "ss", "nd", "rn"};
		static const char* const Ends[] = {"is", "on", "ar", "eth", "um", "a", "en", "ia", "or", "os"};
		uint64_t H = Mix64(Hash ^ 0x4E414D45ull);
		std::string Out = Onsets[H % 16];
		H = Mix64(H);
		Out += Vowels[H % 8];
		H = Mix64(H);
		Out += Codas[H % 10];
		H = Mix64(H);
		if ((H & 3u) != 0u)
		{
			H = Mix64(H);
			Out += Vowels[H % 8];
			H = Mix64(H);
			Out += Codas[H % 10];
		}
		H = Mix64(H);
		Out += Ends[H % 10];
		return Out;
	}

	inline std::string FormatRuinName(const std::string& Pattern, uint64_t Hash)
	{
		const std::string Proper = RuinProperName(Hash);
		std::string Out;
		for (char C : Pattern)
		{
			if (C == '%')
			{
				Out += Proper;
			}
			else
			{
				Out += C;
			}
		}
		return Out;
	}
} // namespace AV::PlanetGen
