// Copyright AetherVoxel. All rights reserved.
//
// AVGroundTessellation.h — fine ground geometry around the player.
//
// Why
//   Terrain triangles are about half a metre wide, so a footprint can only be painted on them. Near
//   the player the same triangles are refined to a few centimetres, and the material then moves the
//   new vertices: prints sink, berms rise, stones stand out. Silhouettes, contact and shadows are real.
//
// How
//   Every triangle with a vertex within CutRadius of the centre leaves the coarse mesh (Kept is what
//   remains) and is refined here. An edge is halved while it is longer than the target length at its
//   midpoint, pass after pass. The decision depends on the edge alone, so both triangles that share an
//   edge always agree and no crack can open. The target is infinite beyond DisplaceRadius + a margin:
//   the outermost edges stay whole and match the coarse mesh exactly.
//
//   Halving is nested: an edge's midpoint is the same point whatever the centre was, so geometry does
//   not swim when the patch follows the player; levels only appear and disappear with distance.
//
//   New points also move toward the tangent planes at both ends (Phong tessellation, Boubekeur and
//   Alexa 2008), which rounds the facets off. Smoothing fades out before the rim.
//
// Units are centimetres, relative to the batch origin. Pure C++17, no Unreal types.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace AV::Voxel::Tess
{
	struct Vertex
	{
		float P[3] = {};
		float N[3] = {0.0f, 0.0f, 1.0f};
		float W[8] = {}; // palette weights
	};

	struct Params
	{
		float Centre[3] = {};
		float DisplaceRadius = 800.0f; // the material moves vertices inside this
		float CutRadius = 1000.0f;     // must exceed DisplaceRadius + Margin + half a coarse edge
		float Margin = 30.0f;
		float MinEdge = 3.5f;       // target edge length at the centre
		float EdgePerDistance = 0.02f; // target grows with distance: about constant on screen
		float Smooth = 0.5f;        // Phong tessellation strength
		int32_t MaxPasses = 8;
		size_t MaxTriangles = 300000;
	};

	struct Result
	{
		std::vector<Vertex> Vertices;
		std::vector<uint32_t> Indices; // refined triangles
		std::vector<uint32_t> Kept;    // the coarse index buffer without the refined triangles
		bool Truncated = false;        // MaxTriangles stopped the refinement (still without cracks)

		bool Empty() const { return Indices.empty(); }
	};

	inline float DistanceTo(const Params& Pr, const float* P)
	{
		const float X = P[0] - Pr.Centre[0], Y = P[1] - Pr.Centre[1], Z = P[2] - Pr.Centre[2];
		return std::sqrt(X * X + Y * Y + Z * Z);
	}

	/** True when the edge a-b must be halved. Symmetric in a and b. */
	inline bool WantsSplit(const Params& Pr, const float* A, const float* B)
	{
		const float M[3] = {(A[0] + B[0]) * 0.5f, (A[1] + B[1]) * 0.5f, (A[2] + B[2]) * 0.5f};
		const float D = DistanceTo(Pr, M);
		if (D > Pr.DisplaceRadius + Pr.Margin)
		{
			return false;
		}
		const float X = A[0] - B[0], Y = A[1] - B[1], Z = A[2] - B[2];
		const float Target = std::max(Pr.MinEdge, Pr.EdgePerDistance * D);
		return X * X + Y * Y + Z * Z > Target * Target;
	}

	inline Vertex Midpoint(const Params& Pr, const Vertex& A, const Vertex& B)
	{
		Vertex M;
		float Len = 0.0f;
		for (int32_t K = 0; K < 3; ++K)
		{
			M.P[K] = (A.P[K] + B.P[K]) * 0.5f;
			M.N[K] = A.N[K] + B.N[K];
			Len += M.N[K] * M.N[K];
		}
		Len = std::sqrt(Len);
		for (int32_t K = 0; K < 3; ++K)
		{
			M.N[K] = Len > 1e-6f ? M.N[K] / Len : A.N[K];
		}
		for (int32_t K = 0; K < 8; ++K)
		{
			M.W[K] = (A.W[K] + B.W[K]) * 0.5f;
		}
		const float Fade = std::min(std::max((Pr.DisplaceRadius - DistanceTo(Pr, M.P)) / (0.25f * Pr.DisplaceRadius), 0.0f), 1.0f);
		const float S = Pr.Smooth * Fade * 0.5f;
		if (S > 0.0f)
		{
			float Da = 0.0f, Db = 0.0f;
			for (int32_t K = 0; K < 3; ++K)
			{
				Da += (M.P[K] - A.P[K]) * A.N[K];
				Db += (M.P[K] - B.P[K]) * B.N[K];
			}
			for (int32_t K = 0; K < 3; ++K)
			{
				M.P[K] -= S * (Da * A.N[K] + Db * B.N[K]);
			}
		}
		return M;
	}

	/** Edge (low index, high index) -> midpoint vertex. Open addressing; grows by rehashing. */
	class EdgeMap
	{
	public:
		explicit EdgeMap(size_t Expected)
		{
			size_t Size = 1024;
			while (Size < Expected * 2)
			{
				Size *= 2;
			}
			Slots.assign(Size, Slot{});
		}

		/** The value slot of an edge: 0xffffffff when it is new. Valid until the next call. */
		uint32_t& At(uint32_t A, uint32_t B)
		{
			if ((Count + 1) * 2 > Slots.size())
			{
				std::vector<Slot> Old(Slots.size() * 2);
				Old.swap(Slots);
				for (const Slot& S : Old)
				{
					if (S.Key != EmptyKey)
					{
						Slots[Probe(S.Key)] = S;
					}
				}
			}
			const uint64_t Key = (uint64_t(std::min(A, B)) << 32) | uint64_t(std::max(A, B));
			Slot& S = Slots[Probe(Key)];
			if (S.Key == EmptyKey)
			{
				S.Key = Key;
				++Count;
			}
			return S.Value;
		}

	private:
		static constexpr uint64_t EmptyKey = ~uint64_t(0);
		struct Slot
		{
			uint64_t Key = EmptyKey;
			uint32_t Value = 0xffffffffu;
		};

		size_t Probe(uint64_t Key) const
		{
			uint64_t H = Key * 0x9e3779b97f4a7c15ull;
			H ^= H >> 32;
			size_t I = size_t(H) & (Slots.size() - 1);
			while (Slots[I].Key != EmptyKey && Slots[I].Key != Key)
			{
				I = (I + 1) & (Slots.size() - 1);
			}
			return I;
		}

		std::vector<Slot> Slots;
		size_t Count = 0;
	};

	/**
	 * Refine the part of a mesh near Pr.Centre. Get(i) returns coarse vertex i. The result is empty
	 * (and Kept with it) when no triangle is near enough.
	 */
	template <typename GetVertex>
	Result Refine(const Params& Pr, size_t NumVertices, const uint32_t* Indices, size_t NumIndices, GetVertex Get)
	{
		Result Out;
		constexpr uint32_t None = 0xffffffffu;
		std::vector<uint8_t> Near(NumVertices, 0);
		bool Any = false;
		for (size_t I = 0; I < NumVertices; ++I)
		{
			const Vertex V = Get(uint32_t(I));
			Near[I] = DistanceTo(Pr, V.P) < Pr.CutRadius ? 1 : 0;
			Any = Any || Near[I] != 0;
		}
		if (!Any)
		{
			return Out;
		}
		std::vector<uint32_t> Remap(NumVertices, None);
		std::vector<uint32_t> Work;
		Out.Kept.reserve(NumIndices);
		for (size_t T = 0; T + 2 < NumIndices; T += 3)
		{
			const uint32_t* Tri = Indices + T;
			if (Near[Tri[0]] == 0 && Near[Tri[1]] == 0 && Near[Tri[2]] == 0)
			{
				Out.Kept.insert(Out.Kept.end(), Tri, Tri + 3);
				continue;
			}
			for (int32_t K = 0; K < 3; ++K)
			{
				uint32_t& R = Remap[Tri[K]];
				if (R == None)
				{
					R = uint32_t(Out.Vertices.size());
					Out.Vertices.push_back(Get(Tri[K]));
				}
				Work.push_back(R);
			}
		}
		if (Work.empty())
		{
			Out.Kept.clear();
			return Out;
		}

		EdgeMap Mids(Work.size() * 4);
		std::vector<uint32_t> Next;
		for (int32_t Pass = 0; Pass < Pr.MaxPasses && !Work.empty(); ++Pass)
		{
			if ((Out.Indices.size() + Work.size() * 4) / 3 > Pr.MaxTriangles)
			{
				// Might be too many: count what this pass would make (one more triangle per split edge).
				size_t After = (Out.Indices.size() + Work.size()) / 3;
				for (size_t T = 0; T < Work.size(); T += 3)
				{
					for (size_t K = 0; K < 3; ++K)
					{
						After += WantsSplit(Pr, Out.Vertices[Work[T + K]].P, Out.Vertices[Work[T + (K + 1) % 3]].P) ? 1 : 0;
					}
				}
				if (After > Pr.MaxTriangles)
				{
					Out.Truncated = true;
					break;
				}
			}
			Next.clear();
			for (size_t T = 0; T < Work.size(); T += 3)
			{
				uint32_t V[3] = {Work[T], Work[T + 1], Work[T + 2]};
				uint32_t M[3] = {None, None, None}; // M[k] on the edge V[k] - V[k+1]
				int32_t Splits = 0;
				for (int32_t K = 0; K < 3; ++K)
				{
					const uint32_t A = V[K], B = V[(K + 1) % 3];
					if (!WantsSplit(Pr, Out.Vertices[A].P, Out.Vertices[B].P))
					{
						continue;
					}
					uint32_t& Mid = Mids.At(A, B);
					if (Mid == None)
					{
						Mid = uint32_t(Out.Vertices.size());
						const Vertex New = Midpoint(Pr, Out.Vertices[std::min(A, B)], Out.Vertices[std::max(A, B)]);
						Out.Vertices.push_back(New);
					}
					M[K] = Mid;
					++Splits;
				}
				auto Add = [&Next](uint32_t A, uint32_t B, uint32_t C)
				{
					Next.push_back(A);
					Next.push_back(B);
					Next.push_back(C);
				};
				if (Splits == 0)
				{
					Out.Indices.insert(Out.Indices.end(), V, V + 3); // no edge will ever split: done
				}
				else if (Splits == 3)
				{
					Add(V[0], M[0], M[2]);
					Add(M[0], V[1], M[1]);
					Add(M[2], M[1], V[2]);
					Add(M[0], M[1], M[2]);
				}
				else
				{
					// Turn the triangle so that edge 0 is split, and with two splits edges 0 and 1.
					int32_t R = 0;
					while (M[R] == None || (Splits == 2 && M[(R + 1) % 3] == None))
					{
						++R;
					}
					const uint32_t A = V[R], B = V[(R + 1) % 3], C = V[(R + 2) % 3], P = M[R];
					if (Splits == 1)
					{
						Add(A, P, C);
						Add(P, B, C);
					}
					else
					{
						const uint32_t Q = M[(R + 1) % 3];
						Add(P, B, Q);
						auto Len2 = [&Out](uint32_t I, uint32_t J)
						{
							float S = 0.0f;
							for (int32_t K = 0; K < 3; ++K)
							{
								const float D = Out.Vertices[I].P[K] - Out.Vertices[J].P[K];
								S += D * D;
							}
							return S;
						};
						if (Len2(A, Q) <= Len2(P, C))
						{
							Add(A, P, Q);
							Add(A, Q, C);
						}
						else
						{
							Add(A, P, C);
							Add(P, Q, C);
						}
					}
				}
			}
			Work.swap(Next);
		}
		Out.Indices.insert(Out.Indices.end(), Work.begin(), Work.end());
		return Out;
	}
} // namespace AV::Voxel::Tess
