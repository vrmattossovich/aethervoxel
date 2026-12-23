// Copyright AetherVoxel. All rights reserved.
//
// AVLifeTestCases.h — engine-free checks of the sea-life models and behaviour (CI: Plugins/AVLife/Tests).

#pragma once

#include "Pure/AVSeaLifeSim.h"

#include <set>

namespace AV::LifeTests
{
	using namespace AV::Life;

	struct Reporter
	{
		int Passed = 0, Failed = 0;
		std::function<void(const std::string&)> Log;
		void True(const std::string& What, bool bOk)
		{
			(bOk ? Passed : Failed) += 1;
			if (!bOk && Log)
			{
				Log("FAIL " + What);
			}
		}
	};

	/** Signed volume: positive when a closed mesh faces outward. */
	inline double Volume(const Mesh& M)
	{
		double V = 0.0;
		for (size_t I = 0; I + 2 < M.Indices.size(); I += 3)
		{
			V += static_cast<double>(Dot(M.Vertices[M.Indices[I]].P, Cross(M.Vertices[M.Indices[I + 1]].P, M.Vertices[M.Indices[I + 2]].P))) / 6.0;
		}
		return V;
	}

	inline bool Sound(const Mesh& M)
	{
		if (M.Triangles() == 0 || M.Indices.size() % 3 != 0)
		{
			return false;
		}
		for (uint32_t I : M.Indices)
		{
			if (I >= M.Vertices.size())
			{
				return false;
			}
		}
		for (const Vertex& V : M.Vertices)
		{
			const float N = V.N.Length();
			const bool bFinite = std::isfinite(V.P.X) && std::isfinite(V.P.Y) && std::isfinite(V.P.Z) && std::isfinite(V.U) && std::isfinite(V.V);
			const auto In = [](float C) { return C >= 0.0f && C <= 1.0f; };
			if (!bFinite || !(N > 0.99f && N < 1.01f) || !In(V.Colour.X) || !In(V.Colour.Y) || !In(V.Colour.Z) || V.Flex < 0.0f || V.Flex > 1.3f)
			{
				return false;
			}
		}
		return true;
	}

	/** Share of triangles whose winding agrees with their vertex normals. */
	inline double WindingAgreement(const Mesh& M)
	{
		size_t Ok = 0;
		for (size_t I = 0; I + 2 < M.Indices.size(); I += 3)
		{
			const Vertex& A = M.Vertices[M.Indices[I]];
			const Vertex& B = M.Vertices[M.Indices[I + 1]];
			const Vertex& C = M.Vertices[M.Indices[I + 2]];
			Ok += Dot(Cross(B.P - A.P, C.P - A.P), A.N + B.N + C.N) > 0.0f ? 1 : 0;
		}
		return static_cast<double>(Ok) / static_cast<double>(M.Triangles());
	}

	inline void Foils(Reporter& R)
	{
		// Every orientation a fin is built in must come out facing outward.
		for (int K = 0; K < 8; ++K)
		{
			FoilDef F;
			const float Sg = (K & 1) ? 1.0f : -1.0f, Nz = (K & 2) ? 1.0f : -1.0f, Fx = (K & 4) ? 1.0f : -1.0f;
			F.RootLead = {0.1f * Fx, 0.0f, 0.0f};
			F.RootTrail = {-0.1f * Fx, 0.0f, 0.0f};
			F.TipLead = {0.0f, 0.3f * Sg, 0.0f};
			F.TipTrail = {-0.05f * Fx, 0.3f * Sg, 0.0f};
			F.Normal = {0.0f, 0.0f, Nz};
			Mesh M;
			AddFoil(M, F, 6, 4);
			R.True("Foil orientation " + std::to_string(K) + " faces outward", Volume(M) > 0.0);
		}
	}

	inline void Animals(Reporter& R)
	{
		std::set<std::string> Names;
		for (const Species& S : SpeciesLibrary())
		{
			const std::string N = S.Name;
			R.True(N + ": unique name", Names.insert(N).second);
			size_t Last = 1u << 30;
			for (int32_t Lod = 0; Lod < 3; ++Lod)
			{
				const Mesh M = BuildSpecies(S, Lod);
				const std::string At = N + " LOD " + std::to_string(Lod);
				R.True(At + ": sound mesh", Sound(M));
				R.True(At + ": closed body faces outward", Volume(M) > 0.0);
				R.True(At + ": normals agree with winding", WindingAgreement(M) > (Lod == 0 ? 0.985 : 0.945));
				R.True(At + ": fewer triangles than the finer level", M.Triangles() < Last);
				Last = M.Triangles();
				Vec3 Lo, Hi;
				M.Bounds(Lo, Hi);
				const float Long = S.BodyKind == Body::Manta || S.BodyKind == Body::Jelly ? Hi.Y - Lo.Y : Hi.X - Lo.X;
				R.True(At + ": unit length", Long > 0.9f && Long < 1.15f);
				// Left and right match (jellies are round anyway).
				R.True(At + ": symmetric", std::fabs(Lo.Y + Hi.Y) < 0.03f);
			}
			R.True(N + ": close-up budget", BuildSpecies(S, 0).Triangles() < 24000);
			R.True(N + ": distant school budget", BuildSpecies(S, 2).Triangles() < 420);
			R.True(N + ": burst beats cruise", S.Burst > S.Cruise && S.Turn > 0.0f && S.MaxAbove > S.MinAbove);
		}
	}

	inline void Reefs(Reporter& R)
	{
		for (const ReefType& T : ReefLibrary())
		{
			const std::string N = T.Name;
			const Mesh A = T.Build(5, 0, T.Forms[0]), B = T.Build(5, 0, T.Forms[0]), C = T.Build(6, 0, T.Forms[0]);
			bool bSame = A.Vertices.size() == B.Vertices.size();
			for (size_t I = 0; bSame && I < A.Vertices.size(); ++I)
			{
				bSame = (A.Vertices[I].P - B.Vertices[I].P).LengthSquared() == 0.0f;
			}
			R.True(N + ": same seed, same colony", bSame);
			R.True(N + ": another seed, another colony", A.Vertices.size() != C.Vertices.size() || (A.Vertices[A.Vertices.size() / 2].P - C.Vertices[A.Vertices.size() / 2].P).Length() > 1e-4f);
			for (uint64_t Seed = 1; Seed <= 4; ++Seed)
			{
				size_t Last = 1u << 30;
				for (int32_t Lod = 0; Lod < 3; ++Lod)
				{
					const Mesh M = T.Build(Seed, Lod, T.Forms[Seed % T.Forms.size()]);
					const std::string At = N + " seed " + std::to_string(Seed) + " LOD " + std::to_string(Lod);
					R.True(At + ": sound mesh", Sound(M));
					R.True(At + ": normals agree with winding", WindingAgreement(M) > 0.94);
					R.True(At + ": fewer triangles than the finer level", M.Triangles() < Last);
					Last = M.Triangles();
					Vec3 Lo, Hi;
					M.Bounds(Lo, Hi);
					R.True(At + ": rooted in the bed", Lo.Z < 0.03f && Lo.Z > -0.4f);
					if (T.Build == &BuildKelp)
					{
						R.True(At + ": reaches its nominal height", Hi.Z > 0.92f * KelpHeight && Hi.Z < 1.12f * KelpHeight);
					}
				}
				// A pile carries some twenty colonies in one instance.
				const size_t Piled = T.Build == &BuildHead || T.Build == &BuildGarden ? 4 : 1;
				R.True(N + ": budgets", T.Build(Seed, 0, T.Forms[0]).Triangles() < 26000 * Piled && T.Build(Seed, 1, T.Forms[0]).Triangles() < 6500 * Piled && T.Build(Seed, 2, T.Forms[0]).Triangles() < 2600);
			}
		}
	}

	inline BedField FlatSea(float Depth, float Temp, float Reef)
	{
		BedField B;
		B.N = 81;
		B.Cell = 4.0f;
		B.X0 = B.Y0 = -160.0f;
		BedField::Node N;
		N.Bed = -Depth;
		N.TempC = Temp;
		N.Reef = Reef;
		N.bWet = true;
		B.Nodes.assign(81 * 81, N);
		// A slope up to a beach on the +X side.
		for (int32_t J = 0; J < B.N; ++J)
		{
			for (int32_t I = 0; I < B.N; ++I)
			{
				const float X = B.X0 + 4.0f * static_cast<float>(I);
				BedField::Node& Q = B.Nodes[static_cast<size_t>(J * B.N + I)];
				Q.Bed = -Depth + std::fmax(0.0f, X - 60.0f) * 0.4f;
				Q.bWet = Q.Bed < -0.1f;
			}
		}
		return B;
	}

	inline std::vector<FaunaEntry> TestFauna()
	{
		auto E = [](const char* Name, float PerHa, int32_t A, int32_t B, float T0, float T1, float D0, float D1, float Reef)
		{
			FaunaEntry F;
			F.Species = FindSpecies(Name);
			F.GroupsPerHectare = PerHa; F.GroupMin = A; F.GroupMax = B; F.MinTempC = T0; F.MaxTempC = T1; F.MinDepth = D0; F.MaxDepth = D1; F.Reef = Reef;
			return F;
		};
		return {E("Sardine", 0.8f, 60, 140, 12.0f, 40.0f, 8.0f, 300.0f, 0.0f), E("Anthias", 6.0f, 15, 40, 21.0f, 40.0f, 3.0f, 40.0f, 1.0f), E("Reef Shark", 0.7f, 1, 2, 20.0f, 40.0f, 5.0f, 60.0f, 0.4f),
			E("Barracuda", 0.5f, 20, 40, 20.0f, 40.0f, 10.0f, 100.0f, 0.0f), E("Herring", 0.8f, 60, 120, -2.0f, 12.0f, 8.0f, 300.0f, 0.0f)};
	}

	inline void Population(Reporter& R)
	{
		const double Rp = 500000.0;
		const CellGrid Grid(Rp, 60.0);
		const Anchor F = Anchor::At(DVec3{0.3, 0.5, 0.2}.Normalized(), Rp);
		// Frame round trip, and height above a curved sea.
		{
			const Vec3 P{120.0f, -90.0f, -14.0f};
			R.True("Anchor: round trip", (F.ToLocal(F.ToPlanet(P)) - P).Length() < 1e-2f);
			R.True("Anchor: depth is measured from the sea sphere", std::fabs(F.ToPlanet(P).Length() - (Rp - 14.0)) < 1e-6);
		}
		R.True("Cells: a point locates in its own cell", Grid.Locate(Grid.Point({3, 1234, 8000}, 0.3, 0.8)) == (CellGrid::Key{3, 1234, 8000}));

		Sim A;
		A.Fauna = TestFauna();
		A.Bed = FlatSea(18.0f, 27.0f, 1.0f);
		A.Populate({}, F, Grid, 42);
		R.True("Warm reef: life within view", A.NumAnimals() > 100 && A.NumAnimals() <= A.Config.MaxAnimals);
		bool bCold = false, bShark = false, bWet = true;
		for (const Group& G : A.Groups)
		{
			bCold |= G.Species == FindSpecies("Herring");
			bShark |= G.Species == FindSpecies("Reef Shark");
			bWet &= A.Bed.Sample(G.Home.X, G.Home.Y).bWet;
		}
		R.True("Warm reef: no cold-water fish", !bCold);
		R.True("Warm reef: a shark", bShark);
		R.True("Nobody lives on the beach", bWet);
		// The same place has the same residents, however you arrive.
		std::set<uint64_t> Ids;
		for (const Group& G : A.Groups) Ids.insert(G.Id);
		Sim B;
		B.Fauna = TestFauna();
		const Anchor F2 = Anchor::At(F.ToPlanet({35.0f, 20.0f, 0.0f}), Rp);
		B.Bed = FlatSea(18.0f, 27.0f, 1.0f);
		B.Populate(F2.ToLocal(F.ToPlanet({})), F2, Grid, 42);
		size_t Shared = 0;
		for (const Group& G : B.Groups) Shared += Ids.count(G.Id);
		R.True("Residents depend on the place, not on the frame", Shared * 10 >= Ids.size() * 9);

		// Frame shift keeps the scene where it is.
		const DVec3 Before = F.ToPlanet(A.Groups.front().Members.front().P);
		A.Shift(F, F2);
		R.True("Shift: animals stay put on the planet", (F2.ToPlanet(A.Groups.front().Members.front().P) - Before).Length() < 0.02);

		// Swim away: they leave; the reef is empty of the old groups.
		A.Bed = FlatSea(18.0f, 27.0f, 1.0f);
		for (int I = 0; I < 60; ++I)
		{
			A.Populate({5000.0f, 0.0f, 0.0f}, F2, Grid, 42);
			A.Step(0.05f, {});
		}
		R.True("Far away: everyone gone", A.Groups.empty());

		Sim C;
		C.Fauna = TestFauna();
		C.Bed = FlatSea(18.0f, 4.0f, 0.0f);
		C.Populate({}, F, Grid, 42);
		bool bOnlyCold = !C.Groups.empty();
		for (const Group& G : C.Groups) bOnlyCold &= G.Species == FindSpecies("Herring");
		R.True("Cold sea: herring only", bOnlyCold);

		Sim D;
		D.Fauna = TestFauna();
		D.Config.MaxAnimals = 150;
		D.Bed = FlatSea(18.0f, 27.0f, 1.0f);
		D.Populate({}, F, Grid, 42);
		bShark = false;
		for (const Group& G : D.Groups) bShark |= G.Species == FindSpecies("Reef Shark");
		R.True("Animal limit holds, and sharks come first", D.NumAnimals() <= 150 && bShark);
	}

	inline void Behaviour(Reporter& R)
	{
		const std::vector<Species>& Lib = SpeciesLibrary();
		constexpr float Dt = 1.0f / 60.0f;
		// Every species swims for a minute: stays in the water, keeps its speed, turns smoothly.
		for (size_t I = 0; I < Lib.size(); ++I)
		{
			const Species& S = Lib[I];
			Sim M;
			M.Bed = FlatSea(26.0f, 25.0f, 1.0f);
			const int32_t N = S.HabitKind == Habit::School || S.HabitKind == Habit::Mill ? 60 : (S.HabitKind == Habit::Shoal ? 20 : 2);
			M.Spawn(static_cast<int32_t>(I), N, {30.0f, 0.0f, 0.0f}, 99 + I, 1.0f);
			bool bIn = true, bFinite = true, bSpeed = true, bSmooth = true;
			float Moved = 0.0f;
			std::vector<Animal> Last = M.Groups[0].Members;
			for (int K = 0; K < 3600; ++K)
			{
				M.Step(Dt, {});
				for (size_t A = 0; A < Last.size(); ++A)
				{
					const Animal& Q = M.Groups[0].Members[A];
					const BedField::Node W = M.Bed.Sample(Q.P.X, Q.P.Y);
					bIn &= Q.P.Z >= W.Bed && Q.P.Z <= W.Water;
					bFinite &= std::isfinite(Q.P.X + Q.P.Y + Q.P.Z + Q.V.X + Q.Phase + Q.Roll + Q.Bend);
					bSpeed &= Q.V.Length() <= S.Burst * 1.05f;
					Moved += (Q.P - Last[A].P).Length();
					if (S.HabitKind != Habit::Drifter)
					{
						const float C = Clamp(Dot(Q.V.Normalized(), Last[A].V.Normalized()), -1.0f, 1.0f);
						bSmooth &= std::acos(C) < S.Turn * 3.1f * Dt + 0.35f;
					}
				}
				Last = M.Groups[0].Members;
			}
			const std::string Nm = S.Name;
			R.True(Nm + ": stays between bed and surface", bIn);
			R.True(Nm + ": finite", bFinite);
			R.True(Nm + ": within its top speed", bSpeed);
			R.True(Nm + ": turns smoothly", bSmooth);
			R.True(Nm + ": keeps moving", Moved / static_cast<float>(Last.size()) > S.Cruise * 60.0f * 0.2f);
			const float Away = std::hypot(M.Groups[0].Centre.X - 30.0f, M.Groups[0].Centre.Y);
			R.True(Nm + ": stays around home", Away < S.Roam * 1.6f + 6.0f * S.Length);
		}
		// A school holds together, aligned and spaced.
		{
			Sim M;
			M.Bed = FlatSea(26.0f, 25.0f, 0.0f);
			const int32_t Si = FindSpecies("Sardine");
			M.Spawn(Si, 120, {}, 7, 1.0f);
			for (int K = 0; K < 1800; ++K) M.Step(Dt, {});
			const Group& G = M.Groups[0];
			Vec3 Mean;
			float Spread = 0.0f, Nearest = 0.0f;
			for (const Animal& A : G.Members)
			{
				Mean += A.V.Normalized();
				Spread = std::fmax(Spread, (A.P - G.Centre).Length());
				float Best = 1e9f;
				for (const Animal& B : G.Members)
				{
					if (&A != &B) Best = std::fmin(Best, (A.P - B.P).Length());
				}
				Nearest += Best / 120.0f;
			}
			R.True("School: aligned", Mean.Length() / 120.0f > 0.75f);
			R.True("School: compact", Spread < 5.0f);
			R.True("School: spaced about a body length", Nearest > 0.6f * 0.18f && Nearest < 3.0f * 0.18f);
			// Something fast comes through: they burst away, then settle.
			Diver D;
			D.bPresent = true;
			D.P = G.Centre + Vec3{0.8f, 0.0f, 0.0f};
			D.V = {3.0f, 0.0f, 0.0f};
			for (int K = 0; K < 60; ++K) M.Step(Dt, D);
			float Fast = 0.0f, Gap = 1e9f;
			for (const Animal& A : M.Groups[0].Members)
			{
				Fast = std::fmax(Fast, A.Speed);
				Gap = std::fmin(Gap, (A.P - D.P).Length());
			}
			R.True("School: bursts from a rushing diver", Fast > 1.8f);
			R.True("School: opens a gap around the diver", Gap > 0.6f);
			for (int K = 0; K < 900; ++K) M.Step(Dt, {});
			float Calm = 0.0f;
			for (const Animal& A : M.Groups[0].Members) Calm += A.Speed / 120.0f;
			R.True("School: calms down again", Calm < 1.2f);
		}
		// A shark investigates a diver for minutes: circles, passes, leaves, and never touches.
		for (const char* Name : {"Reef Shark", "Hammerhead", "Great White"})
		{
			Sim M;
			M.Bed = FlatSea(26.0f, 25.0f, 0.0f);
			M.Spawn(FindSpecies(Name), 2, {-20.0f, 0.0f, 0.0f}, 5, 1.0f);
			Diver D;
			D.bPresent = true;
			D.P = {0.0f, 0.0f, -14.0f};
			float Closest = 1e9f;
			std::set<int> Modes;
			for (int K = 0; K < 60 * 240; ++K)
			{
				M.Step(Dt, D);
				Modes.insert(static_cast<int>(M.Groups[0].Mode));
				for (const Animal& A : M.Groups[0].Members) Closest = std::fmin(Closest, (A.P - D.P).Length());
			}
			const float Len = Lib[static_cast<size_t>(FindSpecies(Name))].Length;
			R.True(std::string(Name) + ": comes to look and circles", Modes.count(static_cast<int>(SharkMode::Circle)) == 1);
			R.True(std::string(Name) + ": loses interest", Modes.count(static_cast<int>(SharkMode::Leave)) == 1);
			R.True(std::string(Name) + ": comes close", Closest < 6.0f + 1.6f * Len);
			R.True(std::string(Name) + ": never touches the diver", Closest >= 1.05f + 0.38f * Len);
		}
		// A hunting shark scatters a school.
		{
			Sim M;
			M.Bed = FlatSea(26.0f, 25.0f, 0.0f);
			M.Spawn(FindSpecies("Sardine"), 100, {}, 3, 1.0f);
			M.Spawn(FindSpecies("Reef Shark"), 1, {15.0f, 0.0f, 0.0f}, 4, 1.0f);
			M.Groups[1].Hunger = 0.0f;
			bool bHunt = false;
			float Panic = 0.0f;
			for (int K = 0; K < 60 * 12; ++K)
			{
				M.Step(Dt, {});
				bHunt |= M.Groups[1].Mode == SharkMode::Hunt;
				for (const Animal& A : M.Groups[0].Members) Panic = std::fmax(Panic, A.Panic);
			}
			R.True("Hunt: the shark rushes the school", bHunt);
			R.True("Hunt: the school panics", Panic > 0.6f);
		}
		{
			// A diver who hangs still is worth a look; one who is not there is not.
			int Came = 0;
			float Closest = 1e9f;
			for (uint64_t Seed = 1; Seed <= 6; ++Seed)
			{
				Sim M;
				M.Bed = FlatSea(12.0f, 26.0f, 1.0f);
				M.Spawn(FindSpecies("Sergeant Major"), 12, {16.0f, 0.0f, 0.0f}, Seed, 1.0f);
				Diver D;
				D.bPresent = true;
				D.P = {0.0f, 0.0f, -9.0f};
				float Near = 1e9f;
				for (int K = 0; K < 60 * 90; ++K)
				{
					M.Step(1.0f / 60.0f, D);
					Near = std::fmin(Near, (M.Groups[0].Centre - D.P).Length());
					for (const Animal& A : M.Groups[0].Members) Closest = std::fmin(Closest, (A.P - D.P).Length());
				}
				Came += Near < 7.0f ? 1 : 0;
			}
			R.True("Curiosity: most shoals visit a still diver", Came >= 4);
			R.True("Curiosity: and keep out of their face", Closest > 0.4f);
		}
	}

	inline void RunAll(Reporter& R)
	{
		Foils(R);
		Animals(R);
		Reefs(R);
		Population(R);
		Behaviour(R);
	}
} // namespace AV::LifeTests
