// Copyright AetherVoxel. All rights reserved.
//
// AVSeaLifeSim.h — the living part of the sea: schools, reef fish, sharks and giants around a diver.
//
// Space
//   One flat local frame around the camera: X and Y in the tangent plane, Z metres above the sea
//   (or lake) datum, so the surface is near Z = 0 and depth is -Z. It is re-anchored every couple of
//   hundred metres (Sim::Shift); over that span a 500 km planet curves by centimetres.
//
// Who lives where
//   The planet is tiled with fixed cells. Each cell hashes its own groups from the world's fauna
//   list and the sea there (temperature, depth, reef and kelp cover), so a reef keeps its residents:
//   leave and come back and the same school is home. Only groups near the camera exist.
//
// How they move
//   Fish: boids (separation, alignment, cohesion) with a wandering goal, terrain and surface
//   avoidance and threat response. Neighbour sums are refreshed for a quarter of a group per step.
//   Sharks: patrol the reef, come to look at a diver, circle, pass close, lose interest; now and then
//   they rush a school. They never touch the diver.
//   Everything turns at a limited rate, so no animal snaps to a new heading.

#pragma once

#include "Pure/AVSeaSpecies.h"

#include <algorithm>
#include <functional>

namespace AV::Life
{
	/** Seabed around the camera on a square grid. Heights are metres in the sim frame. */
	struct BedField
	{
		struct Node
		{
			float Bed = -50.0f;     // ground
			float Water = 0.0f;     // water surface
			float TempC = 15.0f;
			float Reef = 0.0f, Kelp = 0.0f; // 0..1 cover
			bool bWet = false;
			bool bLake = false;
		};
		int32_t N = 0;
		float Cell = 4.0f;
		float X0 = 0.0f, Y0 = 0.0f; // sim position of node (0, 0)
		std::vector<Node> Nodes;

		bool Valid() const { return N > 1 && Nodes.size() == static_cast<size_t>(N) * static_cast<size_t>(N); }
		bool Covers(float X, float Y) const
		{
			const float U = (X - X0) / Cell, V = (Y - Y0) / Cell;
			return Valid() && U >= 0.0f && V >= 0.0f && U < static_cast<float>(N - 1) && V < static_cast<float>(N - 1);
		}
		/** Bilinear bed and water (clamped at the border); the other values come from the nearest node. */
		Node Sample(float X, float Y) const
		{
			const float M = static_cast<float>(N - 1) - 0.001f;
			const float U = Clamp((X - X0) / Cell, 0.0f, M), V = Clamp((Y - Y0) / Cell, 0.0f, M);
			const int32_t I = static_cast<int32_t>(U), J = static_cast<int32_t>(V);
			const float Fu = U - static_cast<float>(I), Fv = V - static_cast<float>(J);
			auto At = [&](int32_t A, int32_t B) -> const Node& { return Nodes[static_cast<size_t>(B * N + A)]; };
			Node R = At(I + (Fu > 0.5f ? 1 : 0), J + (Fv > 0.5f ? 1 : 0));
			R.Bed = Lerp(Lerp(At(I, J).Bed, At(I + 1, J).Bed, Fu), Lerp(At(I, J + 1).Bed, At(I + 1, J + 1).Bed, Fu), Fv);
			return R;
		}
	};

	/** One kind of animal on a world (from the planet's data). */
	struct FaunaEntry
	{
		int32_t Species = -1;
		float GroupsPerHectare = 1.0f;
		int32_t GroupMin = 1, GroupMax = 1;
		float MinTempC = -5.0f, MaxTempC = 40.0f;
		float MinDepth = 2.0f, MaxDepth = 400.0f; // of the water column
		float Reef = 0.0f, Kelp = 0.0f;           // 0 = anywhere, 1 = only where that cover is
		bool bLake = false;
	};

	struct Animal
	{
		Vec3 P, V;
		Vec3 Steer;          // cached neighbour steering
		float Size = 1.0f;   // m
		float Phase = 0.0f;  // swim cycle, turns
		float Amp = 1.0f;    // beat strength 0..1.5
		float Bend = 0.0f;   // body curve from turning, -1..1
		float Roll = 0.0f;   // rad
		float Tint = 0.5f;   // 0..1, per-animal colour variation
		float Panic = 0.0f;  // 0..1
		float Speed = 0.0f;  // m/s
	};

	enum class SharkMode : uint8_t { Patrol, Approach, Circle, Pass, Leave, Hunt };

	struct Group
	{
		uint64_t Id = 0;
		int32_t Species = 0;
		Vec3 Home, Goal, Centre;
		float GoalTime = 0.0f;
		float Fade = 0.0f;     // 0..1 grow-in, and back to 0 before removal
		bool bLeaving = false;
		bool bPinned = false;  // placed by a command: stays until cleared
		std::vector<Animal> Members;
		Rng Random{1};
		uint32_t Slice = 0;
		// Shark state
		SharkMode Mode = SharkMode::Patrol;
		float ModeTime = 0.0f, Interest = 0.0f, Hunger = 0.0f;
		float Side = 1.0f;
		uint64_t Prey = 0;
	};

	struct Diver
	{
		bool bPresent = false; // someone is in the water
		Vec3 P, V;
	};

	/** Fixed planet tiling: cube-face cells about Size metres wide. */
	struct CellGrid
	{
		double Radius = 1.0;
		int64_t N = 1; // per face edge

		CellGrid() = default;
		CellGrid(double InRadius, double Size) : Radius(InRadius), N(static_cast<int64_t>(2.0 * InRadius / Size) + 1) {}

		struct Key
		{
			int32_t Face = 0;
			int64_t I = 0, J = 0;
			bool operator==(const Key& O) const { return Face == O.Face && I == O.I && J == O.J; }
		};
		static DVec3 Dir(int32_t Face, double U, double V)
		{
			const double S = (Face & 1) ? -1.0 : 1.0;
			const DVec3 D = (Face >> 1) == 0 ? DVec3{S, U, V} : ((Face >> 1) == 1 ? DVec3{U, S, V} : DVec3{U, V, S});
			return D.Normalized();
		}
		Key Locate(const DVec3& D) const
		{
			const double Ax = std::fabs(D.X), Ay = std::fabs(D.Y), Az = std::fabs(D.Z);
			Key K;
			double U = 0.0, V = 0.0;
			if (Ax >= Ay && Ax >= Az) { K.Face = D.X > 0.0 ? 0 : 1; U = D.Y / Ax; V = D.Z / Ax; }
			else if (Ay >= Az) { K.Face = D.Y > 0.0 ? 2 : 3; U = D.X / Ay; V = D.Z / Ay; }
			else { K.Face = D.Z > 0.0 ? 4 : 5; U = D.X / Az; V = D.Y / Az; }
			auto Index = [this](double T) { const int64_t X = static_cast<int64_t>((T + 1.0) * 0.5 * static_cast<double>(N)); return X < 0 ? 0 : (X >= N ? N - 1 : X); };
			K.I = Index(U);
			K.J = Index(V);
			return K;
		}
		/** A direction inside the cell; A and B in [0, 1]. */
		DVec3 Point(const Key& K, double A, double B) const
		{
			return Dir(K.Face, -1.0 + 2.0 * (static_cast<double>(K.I) + A) / static_cast<double>(N), -1.0 + 2.0 * (static_cast<double>(K.J) + B) / static_cast<double>(N));
		}
		uint64_t Hash(const Key& K, uint64_t Seed) const { return HashLattice(Seed ^ (static_cast<uint64_t>(K.Face) << 56), K.I, K.J, 0x5EA); }
		/** Mean cell area, m^2. */
		double Area() const { return 4.0 * Pi * Radius * Radius / (6.0 * static_cast<double>(N) * static_cast<double>(N)); }
	};

	/** Local frame of the sim on the planet. */
	struct Anchor
	{
		DVec3 Up{0.0, 0.0, 1.0}, East{1.0, 0.0, 0.0}, North{0.0, 1.0, 0.0};
		double Radius = 1.0; // of the datum (sea level, or the lake's level)

		static Anchor At(const DVec3& Dir, double Radius)
		{
			Anchor A;
			A.Up = Dir.Normalized();
			const DVec3 Axis = std::fabs(A.Up.Z) < 0.9 ? DVec3{0.0, 0.0, 1.0} : DVec3{1.0, 0.0, 0.0};
			A.East = Cross(Axis, A.Up).Normalized();
			A.North = Cross(A.Up, A.East);
			A.Radius = Radius;
			return A;
		}
		/** Z is height above the datum sphere, not above the tangent plane. */
		Vec3 ToLocal(const DVec3& P) const
		{
			const double L = P.Length();
			const double C = Dot(P, Up);
			const double K = C > 1.0 ? Radius / C : 1.0;
			return {static_cast<float>(Dot(P, East) * K), static_cast<float>(Dot(P, North) * K), static_cast<float>(L - Radius)};
		}
		DVec3 ToPlanet(const Vec3& L) const
		{
			const DVec3 D = (Up * Radius + East * static_cast<double>(L.X) + North * static_cast<double>(L.Y)).Normalized();
			return D * (Radius + static_cast<double>(L.Z));
		}
	};

	struct SimConfig
	{
		int32_t MaxAnimals = 1400;
		float InRadius = 85.0f;   // groups whose home comes this close appear
		float OutRadius = 115.0f; // and vanish past this
		// Small fish are invisible past a few dozen metres of water, so the crowd is kept to where it shows.
		float SmallRadius = 40.0f; // InRadius of animals shorter than SmallLength
		float SmallLength = 0.45f;
		float HideRadius = 34.0f; // new groups never appear closer than this, except at arrival
		float SmallHide = 24.0f;  // the same for small fish, which fade into the haze sooner
		float Density = 1.0f;
	};

	class Sim
	{
	public:
		SimConfig Config;
		std::vector<Group> Groups;
		std::vector<FaunaEntry> Fauna;
		BedField Bed;

		int32_t NumAnimals() const
		{
			size_t N = 0;
			for (const Group& G : Groups)
			{
				N += G.Members.size();
			}
			return static_cast<int32_t>(N);
		}

		void Clear()
		{
			Groups.clear();
			bArrived = false;
		}

		/** Re-express every position in a new anchor frame. */
		void Shift(const Anchor& From, const Anchor& To)
		{
			auto Pos = [&](Vec3& P) { P = To.ToLocal(From.ToPlanet(P)); };
			auto Rot = [&](Vec3& V)
			{
				const DVec3 D = From.East * static_cast<double>(V.X) + From.North * static_cast<double>(V.Y);
				V = {static_cast<float>(Dot(D, To.East)), static_cast<float>(Dot(D, To.North)), V.Z};
			};
			for (Group& G : Groups)
			{
				Pos(G.Home);
				Pos(G.Goal);
				Pos(G.Centre);
				for (Animal& A : G.Members)
				{
					Pos(A.P);
					Rot(A.V);
					Rot(A.Steer);
				}
			}
			Bed = BedField{}; // sampled in the old frame
		}

		/** How well a place suits an entry, 0..1. */
		static float Suitability(const FaunaEntry& F, const BedField::Node& W)
		{
			if (!W.bWet || W.bLake != F.bLake)
			{
				return 0.0f;
			}
			const float Depth = W.Water - W.Bed;
			if (Depth < F.MinDepth || Depth > F.MaxDepth)
			{
				return 0.0f;
			}
			const float Temp = Smooth(F.MinTempC - 1.5f, F.MinTempC + 1.5f, W.TempC) * (1.0f - Smooth(F.MaxTempC - 1.5f, F.MaxTempC + 1.5f, W.TempC));
			return Temp * Lerp(1.0f, W.Reef, F.Reef) * Lerp(1.0f, W.Kelp, F.Kelp);
		}

		/** Small fish that stay on their reef. Travelling schools (sardines) read from afar and do not count. */
		bool IsSmall(int32_t SpeciesIndex) const
		{
			const std::vector<Species>& Lib = SpeciesLibrary();
			if (SpeciesIndex < 0 || SpeciesIndex >= static_cast<int32_t>(Lib.size()))
			{
				return false;
			}
			const Species& S = Lib[static_cast<size_t>(SpeciesIndex)];
			return S.Length < Config.SmallLength && (S.HabitKind == Habit::Shoal || S.HabitKind == Habit::Loner);
		}

		/** A distance limit, shortened for small fish. */
		float RadiusOf(int32_t SpeciesIndex, float Full) const
		{
			return IsSmall(SpeciesIndex) ? Full * (Config.SmallRadius / Config.InRadius) : Full;
		}

		/** Bring in the groups that live near Focus and let distant ones go. Call a few times a second. */
		void Populate(const Vec3& Focus, const Anchor& Frame, const CellGrid& Grid, uint64_t Seed)
		{
			if (!Bed.Valid())
			{
				return;
			}
			for (Group& G : Groups)
			{
				const float D = std::hypot(G.Home.X - Focus.X, G.Home.Y - Focus.Y), Dc = std::hypot(G.Centre.X - Focus.X, G.Centre.Y - Focus.Y);
				G.bLeaving = !G.bPinned && std::fmin(D, Dc) > RadiusOf(G.Species, Config.OutRadius);
			}
			Groups.erase(std::remove_if(Groups.begin(), Groups.end(), [](const Group& G) { return G.bLeaving && G.Fade <= 0.0f; }), Groups.end());

			const double Size = std::sqrt(Grid.Area());
			const int32_t Reach = static_cast<int32_t>(static_cast<double>(Config.InRadius) / (Size * 0.5)) + 1;
			std::vector<CellGrid::Key> Cells;
			for (int32_t J = -Reach; J <= Reach; ++J)
			{
				for (int32_t I = -Reach; I <= Reach; ++I)
				{
					const Vec3 P{Focus.X + static_cast<float>(I * Size * 0.5), Focus.Y + static_cast<float>(J * Size * 0.5), 0.0f};
					const CellGrid::Key K = Grid.Locate(Frame.ToPlanet(P));
					if (std::find(Cells.begin(), Cells.end(), K) == Cells.end())
					{
						Cells.push_back(K);
					}
				}
			}
			struct Candidate { float D; uint64_t Id; size_t Entry; Vec3 At; };
			std::vector<Candidate> New;
			const double Hectares = Grid.Area() / 10000.0;
			for (const CellGrid::Key& K : Cells)
			{
				const uint64_t H = Grid.Hash(K, Seed);
				for (size_t E = 0; E < Fauna.size(); ++E)
				{
					const FaunaEntry& F = Fauna[E];
					Rng R(HashLattice(H, static_cast<int64_t>(E), 1, 7));
					const float Expected = static_cast<float>(static_cast<double>(F.GroupsPerHectare) * Hectares) * Config.Density;
					const int32_t Count = static_cast<int32_t>(Expected + R.Unit());
					for (int32_t C = 0; C < Count; ++C)
					{
						const double A = static_cast<double>(R.Unit()), B = static_cast<double>(R.Unit());
						const float Keep = R.Unit();
						const uint64_t Id = R.Next() | 1ull;
						Vec3 P = Frame.ToLocal(Grid.Point(K, A, B) * Frame.Radius);
						const float D = std::hypot(P.X - Focus.X, P.Y - Focus.Y);
						if (D > RadiusOf(F.Species, Config.InRadius) || !Bed.Covers(P.X, P.Y) || (bArrived && D < (IsSmall(F.Species) ? Config.SmallHide : Config.HideRadius)) || Has(Id))
						{
							continue;
						}
						if (Keep < Suitability(F, Bed.Sample(P.X, P.Y)))
						{
							New.push_back({D, Id, E, P});
						}
					}
				}
			}
			// Nearest first; rare big animals before the crowd, so a full sea never loses its sharks.
			std::sort(New.begin(), New.end(), [this](const Candidate& A, const Candidate& B)
			{
				const bool Ba = Fauna[A.Entry].GroupMax <= 3, Bb = Fauna[B.Entry].GroupMax <= 3;
				return Ba != Bb ? Ba : (A.D != B.D ? A.D < B.D : A.Id < B.Id);
			});
			int32_t Total = NumAnimals();
			for (const Candidate& C : New)
			{
				const FaunaEntry& F = Fauna[C.Entry];
				Rng R(C.Id);
				const int32_t N = R.Int(F.GroupMin, std::max(F.GroupMin, F.GroupMax));
				if (Total + N > Config.MaxAnimals)
				{
					continue;
				}
				Spawn(F.Species, N, C.At, C.Id, bArrived ? 0.0f : 1.0f);
				Total += N;
			}
			bArrived = true;
		}

		/** Create a group of N around At (Z is chosen from the species' depth habits unless bKeepZ). */
		Group* Spawn(int32_t SpeciesIndex, int32_t N, const Vec3& At, uint64_t Id, float Fade, bool bPinned = false, bool bKeepZ = false)
		{
			const std::vector<Species>& Lib = SpeciesLibrary();
			if (SpeciesIndex < 0 || SpeciesIndex >= static_cast<int32_t>(Lib.size()) || N < 1)
			{
				return nullptr;
			}
			const Species& S = Lib[static_cast<size_t>(SpeciesIndex)];
			Groups.emplace_back();
			Group& G = Groups.back();
			G.Id = Id;
			G.Species = SpeciesIndex;
			G.Random = Rng(Mix64(Id));
			G.Fade = Fade;
			G.bPinned = bPinned;
			G.Side = G.Random.Unit() < 0.5f ? -1.0f : 1.0f;
			G.Interest = G.Random.Range(4.0f, 25.0f);
			G.Hunger = G.Random.Range(20.0f, 90.0f);
			G.Home = At;
			if (!bKeepZ)
			{
				G.Home.Z = PickHeight(S, G.Random, At.X, At.Y);
			}
			G.Goal = G.Centre = G.Home;
			const float Ball = S.Length * S.Spacing * 0.62f * std::cbrt(static_cast<float>(N));
			const float Az = G.Random.Range(0.0f, 2.0f * PiF);
			for (int32_t I = 0; I < N; ++I)
			{
				Animal A;
				const Vec3 D = Vec3{G.Random.Signed(), G.Random.Signed(), G.Random.Signed() * 0.6f} * Ball;
				A.P = G.Home + (N == 1 ? Vec3{} : D);
				A.Size = S.Length * (1.0f + S.LengthVar * G.Random.Signed());
				A.Speed = S.Cruise;
				A.V = Vec3{std::cos(Az) + 0.2f * G.Random.Signed(), std::sin(Az) + 0.2f * G.Random.Signed(), 0.0f}.Normalized() * S.Cruise;
				A.Phase = G.Random.Unit();
				A.Tint = G.Random.Unit();
				KeepInWater(S, A);
				G.Members.push_back(A);
			}
			return &G;
		}

		void Step(float Dt, const Diver& Who)
		{
			if (!Bed.Valid() || Dt <= 0.0f)
			{
				return;
			}
			Dt = std::fmin(Dt, 0.1f);
			const std::vector<Species>& Lib = SpeciesLibrary();
			Visitor = Who;
			// What frightens fish: moving predators, and the diver (more when they thrash about).
			Threats.clear();
			for (const Group& G : Groups)
			{
				const Species& S = Lib[static_cast<size_t>(G.Species)];
				if (S.bPredator)
				{
					for (const Animal& A : G.Members)
					{
						const bool bHunting = G.Mode == SharkMode::Hunt;
						Threats.push_back({A.P, A.V, 1.2f * S.Length + (bHunting ? 5.0f : 0.8f), bHunting ? 1.0f : 0.45f});
					}
				}
			}
			if (Who.bPresent)
			{
				const float Vd = Who.V.Length();
				Threats.push_back({Who.P, Who.V, 1.3f + 0.9f * Vd, 0.35f + 0.2f * Vd});
			}
			for (Group& G : Groups)
			{
				const Species& S = Lib[static_cast<size_t>(G.Species)];
				G.Fade = Clamp(G.Fade + (G.bLeaving ? -Dt : Dt) * 0.8f, 0.0f, 1.0f);
				Vec3 C;
				for (const Animal& A : G.Members)
				{
					C += A.P;
				}
				G.Centre = C * (1.0f / static_cast<float>(G.Members.size()));
				if (S.HabitKind == Habit::Shark)
				{
					StepShark(G, S, Dt, Who);
				}
				else if (S.HabitKind == Habit::Glider || S.HabitKind == Habit::Drifter)
				{
					StepGlider(G, S, Dt, Who);
				}
				else
				{
					StepFish(G, S, Dt);
				}
				for (Animal& A : G.Members)
				{
					KeepInWater(S, A);
					// Beat rate follows speed (constant strides per body length); idle animals still scull.
					const float Strides = A.Speed / std::fmax(A.Size, 0.02f);
					const float Rate = Clamp(S.BeatPerLength * Strides, S.HabitKind == Habit::Drifter ? 0.35f : 0.15f, 9.0f);
					A.Phase += Rate * Dt;
					A.Phase -= std::floor(A.Phase);
					const float Want = Clamp(0.45f + 0.55f * A.Speed / S.Cruise, 0.45f, 1.5f);
					A.Amp += (Want - A.Amp) * std::fmin(1.0f, 4.0f * Dt);
				}
			}
		}

		bool Has(uint64_t Id) const
		{
			return std::any_of(Groups.begin(), Groups.end(), [Id](const Group& G) { return G.Id == Id; });
		}

	private:
		struct Threat { Vec3 P, V; float Radius, Strength; };
		std::vector<Threat> Threats;
		Diver Visitor; // as of the last step
		bool bArrived = false;

		/** A comfortable height over the bed at (X, Y). */
		float PickHeight(const Species& S, Rng& R, float X, float Y) const
		{
			const BedField::Node W = Bed.Sample(X, Y);
			const float Lo = W.Bed + S.MinAbove + 0.2f * S.Length, Hi = std::fmin(W.Bed + S.MaxAbove, W.Water - Ceiling(S));
			return Hi > Lo ? R.Range(Lo, Hi) : 0.5f * (W.Bed + W.Water);
		}

		/** Metres kept below the surface: clear of the waves. */
		static float Ceiling(const Species& S) { return 0.6f + 0.35f * S.Length; }

		void KeepInWater(const Species& S, Animal& A) const
		{
			const BedField::Node W = Bed.Sample(A.P.X, A.P.Y);
			const float Lo = W.Bed + std::fmin(0.12f + 0.22f * A.Size, 0.45f * std::fmax(0.0f, W.Water - W.Bed)), Hi = std::fmax(Lo, W.Water - 0.3f - 0.2f * S.Length);
			if (A.P.Z < Lo)
			{
				A.P.Z = Lo;
				A.V.Z = std::fmax(A.V.Z, 0.0f);
			}
			else if (A.P.Z > Hi)
			{
				A.P.Z = Hi;
				A.V.Z = std::fmin(A.V.Z, 0.0f);
			}
		}

		/** Steering away from the bed ahead, shallows and the surface (m/s^2 per unit weight). */
		Vec3 AvoidGround(const Species& S, const Animal& A) const
		{
			const float Look = std::fmax(1.0f, A.Speed * 1.4f + A.Size);
			const Vec3 D = A.V.Normalized({1.0f, 0.0f, 0.0f});
			const BedField::Node Here = Bed.Sample(A.P.X, A.P.Y), Ahead = Bed.Sample(A.P.X + D.X * Look, A.P.Y + D.Y * Look);
			Vec3 F;
			const float Floor = std::fmax(Here.Bed, Ahead.Bed) + S.MinAbove;
			F.Z += Smooth(0.0f, 1.0f + 0.3f * S.Length, Floor - A.P.Z + 0.3f);
			F.Z -= Smooth(0.0f, 1.0f + 0.3f * S.Length, A.P.Z - (Here.Water - Ceiling(S)) + 0.3f);
			if (Ahead.Water - Ahead.Bed < S.MinAbove + Ceiling(S) + 0.3f)
			{
				// Shoaling: turn down the slope, toward deeper water.
				const float E = Bed.Cell;
				const Vec3 G{Bed.Sample(A.P.X + E, A.P.Y).Bed - Bed.Sample(A.P.X - E, A.P.Y).Bed, Bed.Sample(A.P.X, A.P.Y + E).Bed - Bed.Sample(A.P.X, A.P.Y - E).Bed, 0.0f};
				F += -G.Normalized({D.X, D.Y, 0.0f}) * 1.6f;
			}
			return F;
		}

		/** Turn A toward Want (a direction) at a limited rate and set its speed; integrates position. */
		static void Swim(const Species& S, Animal& A, const Vec3& Want, float Speed, float TurnScale, float Dt)
		{
			const Vec3 D = A.V.Normalized({1.0f, 0.0f, 0.0f});
			Vec3 W = Want.Normalized(D);
			// Fish pitch far less than they yaw.
			const float MaxPitch = 0.62f;
			if (std::fabs(W.Z) > MaxPitch)
			{
				const float H = std::hypot(W.X, W.Y), K = std::sqrt(1.0f - MaxPitch * MaxPitch);
				W = H > 1e-4f ? Vec3{W.X / H * K, W.Y / H * K, W.Z > 0.0f ? MaxPitch : -MaxPitch} : Vec3{D.X, D.Y, W.Z > 0.0f ? MaxPitch : -MaxPitch}.Normalized();
			}
			const float Cos = Clamp(Dot(D, W), -1.0f, 1.0f), Angle = std::acos(Cos), Max = S.Turn * TurnScale * Dt;
			Vec3 N = W;
			if (Angle > Max)
			{
				Vec3 T = W - D * Cos;
				if (T.LengthSquared() < 1e-8f)
				{
					T = Cross({0.0f, 0.0f, 1.0f}, D); // straight behind: pick a side
				}
				N = (D * std::cos(Max) + T.Normalized() * std::sin(Max)).Normalized();
			}
			// Signed yaw rate bends the body into the turn and banks it.
			const float Yaw = (D.X * N.Y - D.Y * N.X) / std::fmax(Dt, 1e-4f);
			const float Bend = Clamp(Yaw / std::fmax(0.1f, S.Turn), -1.0f, 1.0f);
			const float K = std::fmin(1.0f, 5.0f * Dt);
			A.Bend += (Bend - A.Bend) * K;
			const float Bank = S.BodyKind == Body::Manta ? 0.75f : (S.BodyKind == Body::Turtle ? 0.45f : 0.35f);
			A.Roll += (-Bend * Bank - A.Roll) * K * 0.6f;
			A.Speed += Clamp(Speed - A.Speed, -S.Burst * 0.9f * Dt, S.Burst * 3.0f * Dt);
			A.V = N * std::fmax(A.Speed, 0.02f);
			A.P += A.V * Dt;
		}

		void NewGoal(Group& G, const Species& S)
		{
			const float Az = G.Random.Range(0.0f, 2.0f * PiF), Rr = S.Roam * std::sqrt(G.Random.Unit());
			G.Goal = {G.Home.X + Rr * std::cos(Az), G.Home.Y + Rr * std::sin(Az), 0.0f};
			G.Goal.Z = PickHeight(S, G.Random, G.Goal.X, G.Goal.Y);
			const bool bBrowse = S.HabitKind == Habit::Loner || S.HabitKind == Habit::Shoal;
			G.GoalTime = (bBrowse ? G.Random.Range(4.0f, 14.0f) : G.Random.Range(10.0f, 24.0f)) + Rr / std::fmax(0.1f, S.Cruise) * 0.4f;
			// Reef fish are curious: when a diver hangs still near their home, some come to look.
			const Vec3 To = G.Centre - Visitor.P;
			if (IsSmall(G.Species) && Visitor.bPresent && Visitor.V.Length() < 0.9f && To.Length() < 24.0f && G.Random.Unit() < 0.5f)
			{
				const float Side = std::atan2(To.Y, To.X) + 0.9f * G.Random.Signed(), Off = G.Random.Range(2.4f, 5.0f);
				G.Goal = Visitor.P + Vec3{Off * std::cos(Side), Off * std::sin(Side), G.Random.Range(-1.6f, 0.3f)};
				G.GoalTime = G.Random.Range(10.0f, 18.0f) + To.Length() / std::fmax(0.1f, S.Cruise) * 0.6f;
			}
		}

		void StepFish(Group& G, const Species& S, float Dt)
		{
			G.GoalTime -= Dt;
			const float ToGoal = (G.Goal - G.Centre).Length();
			if (G.GoalTime <= 0.0f || (S.HabitKind == Habit::School && ToGoal < 2.0f + S.Length * 3.0f))
			{
				NewGoal(G, S);
			}
			const size_t N = G.Members.size();
			const float Near = S.Length * S.Spacing, See = Near * 3.2f;
			// Neighbour sums: a quarter of the group each step.
			const size_t Slice = G.Slice++ & 3u;
			for (size_t I = Slice; I < N; I += 4)
			{
				Animal& A = G.Members[I];
				Vec3 Sep, Ali, Coh;
				float Count = 0.0f, Fright = 0.0f;
				for (size_t J = 0; J < N; ++J)
				{
					if (J == I)
					{
						continue;
					}
					const Vec3 D = G.Members[J].P - A.P;
					const float D2 = D.LengthSquared();
					if (D2 > See * See)
					{
						continue;
					}
					const float Dist = std::sqrt(D2) + 1e-4f;
					if (Dist < Near)
					{
						Sep += D * (-(Near - Dist) / (Near * Dist));
					}
					Ali += G.Members[J].V;
					Coh += D;
					Fright = std::fmax(Fright, G.Members[J].Panic);
					Count += 1.0f;
				}
				A.Steer = Sep * 2.4f;
				if (Count > 0.0f)
				{
					const float Order = S.HabitKind == Habit::School ? 1.5f : (S.HabitKind == Habit::Mill ? 1.2f : 0.25f);
					A.Steer += (Ali * (1.0f / Count) - A.V) * (Order / std::fmax(0.1f, S.Cruise)) + Coh * (0.55f / (Count * See));
					// Alarm runs through the school faster than the predator does.
					A.Panic = std::fmax(A.Panic, Fright * 0.88f);
				}
			}
			const bool bMill = S.HabitKind == Habit::Mill;
			const float Ring = S.Length * S.Spacing * 0.42f * std::sqrt(static_cast<float>(N)) + 1.2f * S.Length;
			for (size_t I = 0; I < N; ++I)
			{
				Animal& A = G.Members[I];
				Vec3 F = A.Steer;
				const Vec3 Dg = G.Goal - A.P;
				const float Lg = Dg.Length() + 1e-4f;
				if (bMill)
				{
					// A slow wheel around the (drifting) goal.
					const float Rr = std::hypot(A.P.X - G.Goal.X, A.P.Y - G.Goal.Y) + 1e-3f;
					const Vec3 Out{(A.P.X - G.Goal.X) / Rr, (A.P.Y - G.Goal.Y) / Rr, 0.0f};
					F += Vec3{-Out.Y, Out.X, 0.0f} * (1.1f * G.Side) + Out * Clamp((Ring - Rr) / Ring, -1.4f, 0.8f) * 1.2f;
					F.Z += Clamp(Dg.Z / (1.5f + S.Length), -1.0f, 1.0f) * 0.5f;
				}
				else if (S.HabitKind == Habit::School)
				{
					F += Dg * (0.75f / Lg);
				}
				else
				{
					F += Dg * (0.55f * Smooth(0.3f, 2.5f, Lg) / Lg);
				}
				F += AvoidGround(S, A) * 2.2f;
				Vec3 Flee;
				for (const Threat& T : Threats)
				{
					// Judge the threat where it will be in half a second.
					const Vec3 D = A.P - (T.P + T.V * 0.5f);
					const float R2 = T.Radius * T.Radius, D2 = std::fmin(D.LengthSquared(), (A.P - T.P).LengthSquared());
					if (D2 < R2)
					{
						const float K = T.Strength * (1.0f - std::sqrt(D2) / T.Radius);
						Flee += (A.P - T.P).Normalized() * K;
						A.Panic = std::fmax(A.Panic, Clamp(K * 1.6f, 0.0f, 1.0f));
					}
				}
				Flee.Z *= 0.6f;
				F += Flee * 9.0f;
				A.Panic *= std::exp(-Dt * 0.9f);
				const bool bBrowse = S.HabitKind == Habit::Loner || S.HabitKind == Habit::Shoal;
				// Browsers dawdle near their goal; travellers keep going.
				const float Easy = bBrowse ? Lerp(0.3f, 1.0f, Smooth(0.5f, 3.0f, Lg)) : 1.0f;
				const float Speed = Lerp(S.Cruise * Easy, S.Burst, A.Panic * A.Panic * (3.0f - 2.0f * A.Panic));
				const Vec3 Want = A.V * (1.0f / std::fmax(A.Speed, 0.05f)) * 1.3f + F;
				Swim(S, A, Want, Speed, 1.0f + 2.0f * A.Panic, Dt);
			}
		}

		void StepShark(Group& G, const Species& S, float Dt, const Diver& Who)
		{
			G.ModeTime -= Dt;
			G.Interest -= Dt;
			G.Hunger -= Dt;
			Animal& Lead = G.Members.front();
			const float ToDiver = Who.bPresent ? (Who.P - Lead.P).Length() : 1e9f;
			const float Circle = 4.0f + 1.6f * S.Length;
			auto Enter = [&](SharkMode M, float Time) { G.Mode = M; G.ModeTime = Time; };

			switch (G.Mode)
			{
			case SharkMode::Patrol:
				if (Who.bPresent && G.Interest <= 0.0f && ToDiver < 38.0f)
				{
					Enter(SharkMode::Approach, 25.0f);
				}
				else if (G.Hunger <= 0.0f)
				{
					// A school within reach?
					float Best = 26.0f;
					for (const Group& O : Groups)
					{
						const float D = (O.Centre - Lead.P).Length();
						if (O.Members.size() >= 12 && SpeciesLibrary()[static_cast<size_t>(O.Species)].Length < 0.4f * S.Length && D < Best)
						{
							Best = D;
							G.Prey = O.Id;
						}
					}
					if (Best < 26.0f)
					{
						Enter(SharkMode::Hunt, 5.0f);
					}
					else
					{
						G.Hunger = 8.0f;
					}
				}
				break;
			case SharkMode::Approach:
				if (ToDiver < Circle * 1.15f) { Enter(SharkMode::Circle, G.Random.Range(14.0f, 32.0f)); }
				else if (G.ModeTime <= 0.0f || !Who.bPresent) { Enter(SharkMode::Leave, 10.0f); }
				break;
			case SharkMode::Circle:
				if (!Who.bPresent || ToDiver > Circle * 3.5f) { Enter(SharkMode::Leave, 8.0f); }
				else if (G.ModeTime <= 0.0f) { Enter(G.Random.Unit() < 0.6f ? SharkMode::Pass : SharkMode::Leave, 9.0f); }
				break;
			case SharkMode::Pass:
				if (G.ModeTime <= 0.0f || !Who.bPresent) { Enter(SharkMode::Leave, 12.0f); }
				break;
			case SharkMode::Leave:
				if (G.ModeTime <= 0.0f) { G.Interest = G.Random.Range(45.0f, 120.0f); Enter(SharkMode::Patrol, 0.0f); }
				break;
			case SharkMode::Hunt:
				if (G.ModeTime <= 0.0f) { G.Hunger = G.Random.Range(60.0f, 150.0f); Enter(SharkMode::Patrol, 0.0f); }
				break;
			}

			G.GoalTime -= Dt;
			if (G.GoalTime <= 0.0f || std::hypot(G.Goal.X - Lead.P.X, G.Goal.Y - Lead.P.Y) < 3.0f + S.Length)
			{
				NewGoal(G, S);
			}
			const float Clear = 1.1f + 0.38f * S.Length; // never nearer than this to the diver
			for (size_t I = 0; I < G.Members.size(); ++I)
			{
				Animal& A = G.Members[I];
				// Companions hold a loose echelon behind the first.
				const Vec3 Slot = I == 0 ? Vec3{} : Vec3{-Lead.V.Y, Lead.V.X, 0.0f}.Normalized({0.0f, 1.0f, 0.0f}) * (S.Length * S.Spacing * ((I & 1u) ? 1.0f : -1.0f) * static_cast<float>((I + 1) / 2));
				Vec3 Target = G.Goal + Slot;
				float Speed = S.Cruise;
				switch (G.Mode)
				{
				case SharkMode::Patrol: break;
				case SharkMode::Approach:
					Target = Who.P + Slot;
					Speed = S.Cruise * 1.25f;
					break;
				case SharkMode::Circle:
				{
					const float Rr = std::hypot(A.P.X - Who.P.X, A.P.Y - Who.P.Y) + 1e-3f;
					const Vec3 Out{(A.P.X - Who.P.X) / Rr, (A.P.Y - Who.P.Y) / Rr, 0.0f};
					const Vec3 T = Vec3{-Out.Y, Out.X, 0.0f} * G.Side;
					const float Want = Circle + S.Length * 0.8f * static_cast<float>(I);
					Target = A.P + (T + Out * Clamp((Want - Rr) / 3.0f, -1.0f, 1.0f)) * 8.0f;
					Target.Z = Who.P.Z + 0.8f * std::sin(G.ModeTime * 0.35f + static_cast<float>(I));
					Speed = S.Cruise * 1.1f;
					break;
				}
				case SharkMode::Pass:
				{
					// Glide by at arm's length and carry on past.
					const Vec3 D = (Who.P - A.P);
					const Vec3 Flat = Vec3{D.X, D.Y, 0.0f}.Normalized({1.0f, 0.0f, 0.0f});
					const Vec3 Beside = Vec3{-Flat.Y, Flat.X, 0.0f} * (G.Side * (Clear + 0.5f));
					Target = Who.P + Beside + Flat * 3.0f;
					Speed = S.Cruise * 1.35f;
					if (I == 0 && Dot(A.V, D) < 0.0f && D.Length() < Clear * 3.0f)
					{
						G.ModeTime = 0.0f; // passed
					}
					break;
				}
				case SharkMode::Leave:
				{
					const Vec3 Away = Vec3{A.P.X - Who.P.X, A.P.Y - Who.P.Y, 0.0f}.Normalized(A.V);
					Target = Who.bPresent ? A.P + Away * 20.0f : Target;
					Target.Z = G.Goal.Z;
					break;
				}
				case SharkMode::Hunt:
					for (const Group& O : Groups)
					{
						if (O.Id == G.Prey)
						{
							Target = O.Centre;
						}
					}
					Speed = S.Burst * 0.75f;
					break;
				}
				Vec3 Want = (Target - A.P).Normalized(A.V) + AvoidGround(S, A) * 1.6f;
				if (Who.bPresent)
				{
					// Hard rule: bend around the diver, whatever the mood.
					const Vec3 D = A.P - Who.P;
					const float L = D.Length() + 1e-3f, Reach = Clear + 1.6f + 0.8f * A.Speed;
					if (L < Reach)
					{
						const float K = 1.0f - (L - Clear) / (Reach - Clear);
						const Vec3 Out = D * (1.0f / L);
						const float In = Dot(Want, Out);
						if (In < 0.0f)
						{
							Want = Want - Out * (In * Clamp(K, 0.0f, 1.0f));
						}
						Want += Out * (Clamp(K, 0.0f, 1.0f) * 0.9f);
					}
				}
				Swim(S, A, Want, Speed, G.Mode == SharkMode::Hunt ? 2.4f : 1.0f, Dt);
				if (Who.bPresent)
				{
					const Vec3 D = A.P - Who.P;
					const float L = D.Length();
					if (L < Clear)
					{
						A.P = Who.P + D.Normalized({1.0f, 0.0f, 0.0f}) * Clear;
					}
				}
			}
		}

		void StepGlider(Group& G, const Species& S, float Dt, const Diver& Who)
		{
			const bool bDrift = S.HabitKind == Habit::Drifter;
			G.GoalTime -= Dt;
			if (G.GoalTime <= 0.0f || std::hypot(G.Goal.X - G.Centre.X, G.Goal.Y - G.Centre.Y) < 2.0f + S.Length)
			{
				NewGoal(G, S);
				G.GoalTime += 20.0f;
			}
			const float Clear = 1.0f + 0.5f * S.Length;
			for (size_t I = 0; I < G.Members.size(); ++I)
			{
				Animal& A = G.Members[I];
				const float K = static_cast<float>(I);
				Vec3 Slot = I == 0 ? Vec3{} : Vec3{std::cos(K * 2.4f), std::sin(K * 2.4f), 0.25f * std::sin(K * 1.7f)} * (S.Length * S.Spacing * std::sqrt(K));
				if (bDrift)
				{
					// The bell pushes on each pulse and the animal sinks between them.
					const float Push = std::fmax(0.0f, std::sin(A.Phase * 2.0f * PiF));
					const Vec3 To = (G.Goal + Slot - A.P);
					const Vec3 Want = Vec3{To.X, To.Y, To.Z}.Normalized() * (S.Cruise * 0.5f) + Vec3{0.0f, 0.0f, S.Cruise * (1.4f * Push - 0.45f)} + AvoidGround(S, A) * S.Cruise;
					A.V += (Want - A.V) * std::fmin(1.0f, 1.5f * Dt);
					A.P += A.V * Dt;
					A.Speed = S.Cruise;
					A.Roll = 0.15f * std::sin(A.Phase * 2.0f * PiF + K);
					continue;
				}
				Vec3 Want = (G.Goal + Slot - A.P).Normalized(A.V) + AvoidGround(S, A) * 1.4f;
				if (Who.bPresent)
				{
					const Vec3 D = A.P - Who.P;
					const float L = D.Length() + 1e-3f, Reach = Clear + 3.0f;
					if (L < Reach)
					{
						Want += D * ((1.0f - (L - Clear) / (Reach - Clear)) * 1.5f / L);
						A.Panic = std::fmax(A.Panic, 0.25f * Smooth(1.5f, 4.0f, Who.V.Length()));
					}
				}
				A.Panic *= std::exp(-Dt * 0.5f);
				Swim(S, A, Want, Lerp(S.Cruise, S.Burst, A.Panic), 1.0f, Dt);
				if (Who.bPresent)
				{
					const Vec3 D = A.P - Who.P;
					if (D.Length() < Clear)
					{
						A.P = Who.P + D.Normalized({1.0f, 0.0f, 0.0f}) * Clear;
					}
				}
			}
		}
	};
} // namespace AV::Life
