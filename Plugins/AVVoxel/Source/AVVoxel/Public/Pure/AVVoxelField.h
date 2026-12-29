// Copyright AetherVoxel. All rights reserved.
//
// AVVoxelField.h — how AVVoxel turns a density source into lattice values.
//
//   Raw(P, L)    = Dequantize(Quantize(Density(World(P), L)))     base terrain, quantized
//   Field(P, L)  = ApplyEdits(Raw(P, L), World(P), L)              plus the player's edits
//
// Quantization is part of the definition, not a storage detail: every chunk that needs the
// value of a lattice point gets exactly the same float, whether it sampled the generator or
// decoded a cached grid. That is what lets independently meshed chunks share bit-identical
// seam vertices.
//
// Distances are stored as int16 in 1/128 voxel steps, clamped to +-8 voxels of the lattice
// LOD. The mesher only interpolates zero crossings between adjacent lattice points, so values
// further than a few voxels from the surface carry no information.

#pragma once

#include "Pure/AVMath.h"
#include "Pure/AVDensity.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace AV::Voxel
{
	/**
	 * Engine-independent density callback. Must be pure and thread-safe.
	 *
	 * AVVoxel reads density only through SampleColumns (mirrors IAVDensitySource::SampleColumns):
	 * Out[r * NumDirs + d] = density at UnitDirections[d] * Radii[r]. The column path must be a
	 * pure function of (direction, radius, lod): a one-element call returns the same bits as the
	 * same (direction, radius) inside any larger call. It need not match Sample(P) bit for bit.
	 *
	 * Lod FarFinest is LOD 0 without features that only the levels up to NearLods show (animal trails):
	 * cheap at any single place of the planet. A density without such features returns LOD 0.
	 */
	struct DensityFunction
	{
		static constexpr int32_t NearLods = 2;
		static constexpr int32_t FarFinest = -1;
		virtual ~DensityFunction() = default;
		virtual VoxelSample Sample(const DVec3& FrameLocal, int32_t Lod) const = 0;

		virtual void SampleColumns(const DVec3* UnitDirections, int32_t NumDirs, const double* Radii, int32_t NumRadii, int32_t Lod, VoxelSample* Out) const
		{
			for (int32_t R = 0; R < NumRadii; ++R)
			{
				for (int32_t D = 0; D < NumDirs; ++D)
				{
					const DVec3& U = UnitDirections[D];
					Out[R * NumDirs + D] = Sample({U.X * Radii[R], U.Y * Radii[R], U.Z * Radii[R]}, Lod);
				}
			}
		}

		/**
		 * Radii between which the surface of a set of columns lies. SampleColumns is solid (by at least 1/128 voxel) at
		 * or below SolidBelow and air at or above AirAbove, in every one of the directions; at or below TunnelBelow it is
		 * solid where NoTunnel says so. The defaults decide nothing.
		 */
		struct ColumnRange
		{
			double SolidBelow = -1.0e300;
			double TunnelBelow = -1.0e300;
			double AirAbove = 1.0e300;
		};
		virtual ColumnRange ColumnBounds(const DVec3* /*UnitDirections*/, int32_t /*NumDirs*/, int32_t /*Lod*/) const { return {}; }
		/** True when no tunnel comes near these columns between the radii R0 and R1. */
		virtual bool NoTunnel(const DVec3* /*UnitDirections*/, int32_t /*NumDirs*/, double /*R0*/, double /*R1*/, int32_t /*Lod*/) const { return false; }
	};

	/** Adapts the WS0 analytic sphere to DensityFunction (tests, tools). */
	struct SphereDensityFunction final : DensityFunction
	{
		SphereDensityModel Model;
		uint64_t Seed = 0;
		VoxelSample Sample(const DVec3& P, int32_t Lod) const override { return Model.Sample(Seed, P, Lod); }
	};

	constexpr int32_t QuantStepsPerVoxel = 128;
	constexpr int32_t QuantClampVoxels = 8;
	constexpr int32_t QuantMax = QuantStepsPerVoxel * QuantClampVoxels;

	/** One quantized lattice value. Five bytes of payload. */
	struct QSample
	{
		int16_t Q = int16_t(QuantMax);
		uint8_t Material = 0;
		uint8_t Secondary = 0;
		uint8_t Blend = 0;

		bool operator==(const QSample& O) const
		{
			return Q == O.Q && Material == O.Material && Secondary == O.Secondary && Blend == O.Blend;
		}
	};

	inline QSample Quantize(const VoxelSample& S, double VoxelSize)
	{
		QSample Out;
		const double Steps = std::nearbyint(double(S.Distance) / VoxelSize * QuantStepsPerVoxel);
		Out.Q = int16_t(std::clamp(Steps, -double(QuantMax), double(QuantMax)));
		Out.Material = S.Material;
		Out.Secondary = S.SecondaryMaterial;
		Out.Blend = S.Blend;
		return Out;
	}

	/** Field value used by the mesher: distance in metres plus material. */
	struct FieldValue
	{
		float Distance = 1.0f;
		uint8_t Material = 0;
		uint8_t Secondary = 0;
		uint8_t Blend = 0;
	};

	inline FieldValue Dequantize(const QSample& Q, double VoxelSize)
	{
		FieldValue V;
		V.Distance = float(double(Q.Q) * (VoxelSize / QuantStepsPerVoxel));
		V.Material = Q.Material;
		V.Secondary = Q.Secondary;
		V.Blend = Q.Blend;
		return V;
	}

	// --- Compressed grid storage ----------------------------------------------------------------

	/**
	 * Run-length codec for dense QSample grids. A chunk's in-face sample grid is mostly
	 * clamped air above the surface and clamped rock below it, so runs are long; fully
	 * uniform grids collapse to a single run (9 bytes).
	 * Format: repeated [varint run length][int16 Q LE][Material][Secondary][Blend].
	 */
	struct GridCodec
	{
		static void PutVarint(std::vector<uint8_t>& Out, uint32_t V)
		{
			while (V >= 0x80)
			{
				Out.push_back(uint8_t(V | 0x80));
				V >>= 7;
			}
			Out.push_back(uint8_t(V));
		}

		static bool GetVarint(const uint8_t*& P, const uint8_t* End, uint32_t& V)
		{
			V = 0;
			for (int32_t Shift = 0; Shift < 35; Shift += 7)
			{
				if (P >= End)
				{
					return false;
				}
				const uint8_t B = *P++;
				V |= uint32_t(B & 0x7F) << Shift;
				if (!(B & 0x80))
				{
					return true;
				}
			}
			return false;
		}

		static void Encode(const std::vector<QSample>& Grid, std::vector<uint8_t>& Out)
		{
			Out.clear();
			size_t I = 0;
			while (I < Grid.size())
			{
				size_t J = I + 1;
				while (J < Grid.size() && Grid[J] == Grid[I])
				{
					++J;
				}
				PutVarint(Out, uint32_t(J - I));
				const uint16_t Q = uint16_t(Grid[I].Q);
				Out.push_back(uint8_t(Q & 0xFF));
				Out.push_back(uint8_t(Q >> 8));
				Out.push_back(Grid[I].Material);
				Out.push_back(Grid[I].Secondary);
				Out.push_back(Grid[I].Blend);
				I = J;
			}
		}

		static bool Decode(const std::vector<uint8_t>& In, size_t Count, std::vector<QSample>& Grid)
		{
			Grid.resize(Count);
			const uint8_t* P = In.data();
			const uint8_t* End = P + In.size();
			size_t I = 0;
			while (P < End)
			{
				uint32_t Run = 0;
				if (!GetVarint(P, End, Run) || End - P < 5 || I + Run > Count)
				{
					return false;
				}
				QSample S;
				S.Q = int16_t(uint16_t(P[0]) | uint16_t(P[1]) << 8);
				S.Material = P[2];
				S.Secondary = P[3];
				S.Blend = P[4];
				P += 5;
				std::fill(Grid.begin() + std::ptrdiff_t(I), Grid.begin() + std::ptrdiff_t(I + Run), S);
				I += Run;
			}
			return I == Count;
		}
	};

	/**
	 * Run-length codec for baked grids (FieldValue: float distance after edits + materials).
	 * Format: repeated [varint run length][float bits LE][Material][Secondary][Blend]. Exact:
	 * the float's bits round-trip, which edit baking relies on.
	 */
	struct BakedCodec
	{
		static bool Same(const FieldValue& A, const FieldValue& B)
		{
			return std::memcmp(&A.Distance, &B.Distance, sizeof(float)) == 0 && A.Material == B.Material && A.Secondary == B.Secondary && A.Blend == B.Blend;
		}

		static void Encode(const std::vector<FieldValue>& Grid, std::vector<uint8_t>& Out)
		{
			Out.clear();
			size_t I = 0;
			while (I < Grid.size())
			{
				size_t J = I + 1;
				while (J < Grid.size() && Same(Grid[J], Grid[I]))
				{
					++J;
				}
				GridCodec::PutVarint(Out, uint32_t(J - I));
				uint32_t Bits;
				std::memcpy(&Bits, &Grid[I].Distance, sizeof(Bits));
				for (int32_t B = 0; B < 4; ++B)
				{
					Out.push_back(uint8_t(Bits >> (8 * B)));
				}
				Out.push_back(Grid[I].Material);
				Out.push_back(Grid[I].Secondary);
				Out.push_back(Grid[I].Blend);
				I = J;
			}
		}

		static bool Decode(const std::vector<uint8_t>& In, size_t Count, std::vector<FieldValue>& Grid)
		{
			Grid.resize(Count);
			const uint8_t* P = In.data();
			const uint8_t* End = P + In.size();
			size_t I = 0;
			while (P < End)
			{
				uint32_t Run = 0;
				if (!GridCodec::GetVarint(P, End, Run) || End - P < 7 || I + Run > Count)
				{
					return false;
				}
				const uint32_t Bits = uint32_t(P[0]) | uint32_t(P[1]) << 8 | uint32_t(P[2]) << 16 | uint32_t(P[3]) << 24;
				FieldValue V;
				std::memcpy(&V.Distance, &Bits, sizeof(Bits));
				V.Material = P[4];
				V.Secondary = P[5];
				V.Blend = P[6];
				P += 7;
				std::fill(Grid.begin() + std::ptrdiff_t(I), Grid.begin() + std::ptrdiff_t(I + Run), V);
				I += Run;
			}
			return I == Count;
		}
	};
} // namespace AV::Voxel
