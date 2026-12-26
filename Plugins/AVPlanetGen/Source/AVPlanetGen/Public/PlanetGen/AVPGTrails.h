// Copyright AetherVoxel. All rights reserved.
//
// AVPGTrails.h — animal trails, worn by simulated animals.
//
// The planet is tiled by cube-sphere cells of about half a kilometre. Each cell has at most one hub, the best
// place for animals to gather (a shore, a glade, gentle ground). A cell owns the trails from its hub to the
// hubs of its two next cells and to feeding and bedding places of its own, so the whole network is a pure
// function of (seed, archetype, cell) and any cell can be made alone, on any thread, in any order.
//
// How a cell is worn (BuildTrailCell):
//   1. a cost field on a 12 m grid: closed undergrowth, wet ground; water cannot be crossed
//   2. animals walk their routes one after another over the cheapest way (A*). Climbing costs by its
//      grade, so routes follow contours and find saddles by themselves
//   3. every walk wears the ground, and worn ground is cheaper, so later walks join earlier ones. The
//      routes are walked again on the worn ground, which merges the ones that run side by side
//   4. the walked cells become smooth lines with a little meander; open dry country braids them
//
// Pure C++17; + - * / and sqrt only (determinism contract of AVPGNoise.h); ties break by index.

#pragma once

#include "AVPGNoise.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <queue>
#include <unordered_map>
#include <vector>

namespace AV::PlanetGen::Trails
{
	/** What animals see at a grid point. */
	struct Ground
	{
		double Height = 0.0;
		double Slope = 0.0;
		double Soil = 0.5;
		double Light = 1.0;
		double Open = 1.0;
		double Turf = 0.0;
		double LakeT = 4.0;
		double Braid = 0.0;   // m between strands
		double Traffic = 0.0; // 0..1
		bool bWater = false;
	};

	struct Point
	{
		DVec3 P;           // relative to the cell's anchor, on the reference sphere, m
		float Wear = 0.0f; // 0..1
	};

	/** The trails one cell owns, with an index for nearest-line queries. */
	struct Cell
	{
		DVec3 Anchor;
		std::vector<std::vector<Point>> Lines;
		struct Segment { uint32_t Line = 0, First = 0; };
		static constexpr int32_t Buckets = 32; // per side, over two cells
		std::vector<uint32_t> Starts;          // Buckets^2 + 1
		std::vector<Segment> Segments;
		bool bHub = false;
		DVec3 Hub; // unit direction
		std::vector<DVec3> Feeding, Bedding; // unit directions
	};

	/** The nearest trail at a point. */
	struct Hit
	{
		double Distance = 1.0e9; // m from the centre line
		double Wear = 0.0;
		DVec3 Away;              // unit, from the line to the point
	};

	/** No trail is felt farther than this from its centre line, m. */
	constexpr double Reach = 5.0;

	inline double Dist(const DVec3& A, const DVec3& B) { return (A - B).Length(); }

	/** Cost of one metre over a grid point, before grade and wear. Below 0: impassable. */
	inline double GroundCost(const Ground& G)
	{
		if (G.bWater || G.Slope > 1.1)
		{
			return -1.0;
		}
		const double Side = G.Slope > 0.3 ? (G.Slope - 0.3) * 4.0 : 0.0;
		return 1.0 + 0.8 * (1.0 - G.Light) + 3.0 * SmoothStep(0.8, 1.0, G.Soil) + Side;
	}

	/** Extra cost of climbing or descending: free up to 8 degrees, steep past 20. */
	inline double GradeCost(double Grade)
	{
		const double X = Grade > 0.14 ? (Grade - 0.14) * 6.0 : 0.0;
		return X * X * 2.5 + X;
	}

	/** Square grid of ground points with the wear animals leave on it. */
	struct Field
	{
		int32_t N = 0; // points per side
		std::vector<Ground> G;
		std::vector<DVec3> P; // relative to the anchor
		std::vector<double> Cost, Wear;

		int32_t At(int32_t X, int32_t Y) const { return X + N * Y; }

		/** Cheapest way from A to B over the ground as worn now; empty when there is none worth walking. */
		std::vector<int32_t> Walk(int32_t A, int32_t B) const
		{
			static constexpr int32_t DX[16] = {1, -1, 0, 0, 1, 1, -1, -1, 2, 2, -2, -2, 1, 1, -1, -1};
			static constexpr int32_t DY[16] = {0, 0, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 2, -2, 2, -2};
			constexpr double Cheapest = 1.0 / 3.0; // a fully worn metre (see Pay)
			const size_t Total = G.size();
			std::vector<double> Best(Total, 1.0e300);
			std::vector<int32_t> From(Total, -1);
			std::vector<uint8_t> bDone(Total, 0);
			using Item = std::pair<double, int32_t>;
			std::priority_queue<Item, std::vector<Item>, std::greater<Item>> Open;
			const double Limit = 6.0 * Dist(P[static_cast<size_t>(A)], P[static_cast<size_t>(B)]) + 200.0;
			Best[static_cast<size_t>(A)] = 0.0;
			Open.push({0.0, A});
			while (!Open.empty())
			{
				const int32_t K = Open.top().second;
				Open.pop();
				const size_t Ks = static_cast<size_t>(K);
				if (bDone[Ks])
				{
					continue;
				}
				bDone[Ks] = 1;
				if (K == B)
				{
					break;
				}
				if (Best[Ks] > Limit)
				{
					return {};
				}
				const int32_t X = K % N, Y = K / N;
				for (int32_t D = 0; D < 16; ++D)
				{
					const int32_t X2 = X + DX[D], Y2 = Y + DY[D];
					if (X2 < 0 || Y2 < 0 || X2 >= N || Y2 >= N)
					{
						continue;
					}
					const size_t J = static_cast<size_t>(At(X2, Y2));
					if (bDone[J] || Cost[J] < 0.0)
					{
						continue;
					}
					const double L = Dist(P[Ks], P[J]);
					const double Up = G[J].Height - G[Ks].Height;
					const double Metre = 0.5 * (Pay(Ks) + Pay(J)) + GradeCost((Up < 0.0 ? -Up : Up) / L);
					const double C = Best[Ks] + L * Metre;
					if (C < Best[J])
					{
						Best[J] = C;
						From[J] = K;
						Open.push({C + Cheapest * Dist(P[J], P[static_cast<size_t>(B)]), static_cast<int32_t>(J)});
					}
				}
			}
			std::vector<int32_t> Path;
			if (!bDone[static_cast<size_t>(B)])
			{
				return Path;
			}
			for (int32_t K = B; K >= 0; K = From[static_cast<size_t>(K)])
			{
				Path.push_back(K);
			}
			return Path;
		}

		void Tread(const std::vector<int32_t>& Path, double Amount)
		{
			for (int32_t K : Path)
			{
				double& W = Wear[static_cast<size_t>(K)];
				W = W + Amount > 1.0 ? 1.0 : W + Amount;
			}
		}

	private:
		double Pay(size_t K) const { return Cost[K] / (1.0 + 2.0 * Wear[K]); }
	};

	/** Grid steps to an even, smooth line with points about Step metres apart. Ends stay where they are. */
	inline std::vector<Point> Smooth(const Field& F, const std::vector<int32_t>& Path, double Wear, double Step)
	{
		std::vector<DVec3> Raw;
		for (int32_t K : Path)
		{
			Raw.push_back(F.P[static_cast<size_t>(K)]);
		}
		for (int32_t Round = 0; Round < 6; ++Round)
		{
			std::vector<DVec3> Next = Raw;
			for (size_t K = 1; K + 1 < Raw.size(); ++K)
			{
				Next[K] = Raw[K] * 0.5 + (Raw[K - 1] + Raw[K + 1]) * 0.25;
			}
			Raw = Next;
		}
		std::vector<Point> Out;
		double Carry = 0.0;
		for (size_t K = 0; K + 1 < Raw.size(); ++K)
		{
			const double L = Dist(Raw[K], Raw[K + 1]);
			double T = Carry;
			for (; T < L; T += Step)
			{
				Out.push_back({Raw[K] + (Raw[K + 1] - Raw[K]) * (T / L), static_cast<float>(Wear)});
			}
			Carry = T - L;
		}
		if (!Raw.empty())
		{
			Out.push_back({Raw.back(), static_cast<float>(Wear)});
		}
		return Out;
	}

	/**
	 * Moves a line sideways by noise, Amplitude metres at most, nothing at its ends. Up: the cell's vertical.
	 * AmplitudeAt gives the share of it that applies at a point (braids only open country).
	 */
	template <typename F>
	inline void Meander(std::vector<Point>& Line, const DVec3& Up, const DVec3& Anchor, uint64_t Seed, uint64_t Salt, double Wavelength, F&& AmplitudeAt)
	{
		const NoiseLayer Layer{NoiseKind::Fbm, Wavelength, 2, 2.0, 0.5, 0.0, Salt};
		std::vector<DVec3> Offset(Line.size());
		for (size_t K = 1; K + 1 < Line.size(); ++K)
		{
			const DVec3 Side = Cross(Up, Line[K + 1].P - Line[K - 1].P).Normalized();
			const size_t End = K < Line.size() - 1 - K ? K : Line.size() - 1 - K;
			const double Free = End < 8 ? static_cast<double>(End) / 8.0 : 1.0;
			Offset[K] = Side * (2.0 * AmplitudeAt(Line[K].P) * Free * EvalLayer(Layer, Seed, Anchor + Line[K].P, 0.0).Value);
		}
		for (size_t K = 0; K < Line.size(); ++K)
		{
			Line[K].P = Line[K].P + Offset[K];
		}
	}

	/** The nearest line of one cell, if any is within Reach. UBucket and VBucket are in [0, Buckets). */
	inline void Nearest(const Cell& C, const DVec3& Q, int32_t UBucket, int32_t VBucket, Hit& Out)
	{
		if (C.Segments.empty())
		{
			return;
		}
		const DVec3 P = Q - C.Anchor;
		const size_t B = static_cast<size_t>(UBucket + Cell::Buckets * VBucket);
		for (uint32_t K = C.Starts[B]; K < C.Starts[B + 1]; ++K)
		{
			const std::vector<Point>& Line = C.Lines[C.Segments[K].Line];
			const Point& A = Line[C.Segments[K].First];
			const Point& E = Line[C.Segments[K].First + 1];
			const DVec3 D = E.P - A.P;
			const double L2 = D.LengthSquared();
			double T = L2 > 1e-9 ? Dot(P - A.P, D) / L2 : 0.0;
			T = T < 0.0 ? 0.0 : (T > 1.0 ? 1.0 : T);
			const DVec3 Off = P - (A.P + D * T);
			const double Dd = Off.Length();
			if (Dd < Out.Distance)
			{
				Out.Distance = Dd;
				Out.Wear = A.Wear + (E.Wear - A.Wear) * T;
				Out.Away = Dd > 1e-9 ? Off * (1.0 / Dd) : DVec3{};
			}
		}
	}

	/** Cells made so far, shared by every thread that samples one planet. */
	class Cache
	{
	public:
		template <typename F>
		std::shared_ptr<const Cell> Get(uint64_t Key, F&& Build)
		{
			std::shared_ptr<Entry> E;
			{
				const std::lock_guard<std::mutex> Lock(Mutex);
				if (Map.size() >= MaxCells)
				{
					DropOld();
				}
				std::shared_ptr<Entry>& Slot = Map[Key];
				if (!Slot)
				{
					Slot = std::make_shared<Entry>();
				}
				Slot->Used = ++Clock;
				E = Slot;
			}
			// Built once, outside the map's lock: others that need this cell wait, the rest go on.
			std::call_once(E->Once, [&] {
				Build(E->Value);
				Made.fetch_add(1, std::memory_order_relaxed);
				E->bReady.store(true, std::memory_order_release);
			});
			return std::shared_ptr<const Cell>(E, &E->Value);
		}

		/** A cell that is ready; null otherwise. Never waits for one being made. */
		std::shared_ptr<const Cell> Find(uint64_t Key)
		{
			const std::lock_guard<std::mutex> Lock(Mutex);
			const auto It = Map.find(Key);
			if (It == Map.end() || !It->second->bReady.load(std::memory_order_acquire))
			{
				return nullptr;
			}
			return std::shared_ptr<const Cell>(It->second, &It->second->Value);
		}

		uint64_t NumMade() const { return Made.load(std::memory_order_relaxed); }

	private:
		struct Entry
		{
			std::once_flag Once;
			std::atomic<bool> bReady{false};
			Cell Value;
			uint64_t Used = 0;
		};
		static constexpr size_t MaxCells = 1024;

		void DropOld()
		{
			const uint64_t Keep = Clock - MaxCells / 2;
			for (auto It = Map.begin(); It != Map.end();)
			{
				It = It->second->Used < Keep ? Map.erase(It) : ++It;
			}
			if (Map.size() >= MaxCells)
			{
				Map.clear();
			}
		}

		std::mutex Mutex;
		std::unordered_map<uint64_t, std::shared_ptr<Entry>> Map;
		uint64_t Clock = MaxCells;
		std::atomic<uint64_t> Made{0};
	};
} // namespace AV::PlanetGen::Trails
