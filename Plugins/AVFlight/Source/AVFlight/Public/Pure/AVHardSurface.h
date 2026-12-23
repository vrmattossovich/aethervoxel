// Copyright AetherVoxel. All rights reserved.
//
// AVHardSurface.h — engine-free modelling kit for the vehicles' hard-surface geometry: smooth
// parametric patches, truly rounded boxes, swept tubes, straps, dials and stroke lettering.
//
// Why a kit: the vehicles are generated from their flight models (what you see is what flies), and
// the repository carries no binary meshes. AVSaucerHullMesh.h has surfaces of revolution; an
// airframe also needs lofts, airfoils, brackets, hoses, seats and stencils. Everything here emits
// the same Section/Vertex data, so one uploader and one material family serve every vehicle.
//
// The mathematics: a patch is P(u, v) over sampled u and v. Its normal is dP/du x dP/dv (central
// differences on the function itself, not on the triangles), so shading is smooth at any density
// and exact at patch borders. Hard edges are simply separate patches. Along the tangent frame,
// T = dP/du and the bitangent the renderer rebuilds is N x T.
//
// Vertex contract (Tools/Editor/av_setup_vehicles.py reads it):
//   UV0  surface coordinates in METRES along T and N x T (rivets and panel lines have a true size)
//   UV1  where on the vehicle: set by the vehicle builder (livery, soot)
//   R    edge-wear mask    G  cavity occlusion    B  finish / 32 (Finish below)    A  1

#pragma once

#include "Pure/AVMath.h"
#include "Pure/AVSaucerHullMesh.h"

#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <vector>

namespace AV::HardSurface
{
	namespace HM = AV::Saucer::HullMesh;
	using HM::ProfilePoint;
	using HM::Section;
	using HM::Vertex;

	/** What a surface is made of. One material draws them all; the values are shared with its HLSL. */
	enum class Finish : int
	{
		SkinFuselage = 0,  // painted aluminium, livery from UV1 = (vehicle x, z)
		SkinWing = 1,      // painted aluminium, livery from UV1 = (vehicle x, |y|)
		SkinTail = 2,      // painted aluminium, livery from UV1 = (vehicle x, z)
		BareMetal = 3,     // brushed aluminium
		Chrome = 4,        // oleo pistons, polished tube
		DarkMetal = 5,     // hard-anodised or gunmetal parts
		Rubber = 6,        // tyres, boots, hoses, seals
		CockpitBlack = 7,  // crackle-finish black (panel, glareshield)
		Leather = 8,
		Webbing = 9,       // harness straps
		HotSteel = 10,     // exhausts: straw to blue temper colours
		Stencil = 11,      // dark lettering
		Cavity = 12,       // inlets, wells, gaps: near black
		LensRed = 13,
		LensGreen = 14,
		LensWhite = 15,
		Accent = 16,       // accent paint
		CockpitGrey = 17,  // cockpit liner, floor
		Composite = 18,    // propeller blades, carbon parts
		LandingLens = 19,
		Placard = 20,      // white lettering, dial markings
		Beacon = 21,       // flashing red
		WarnRed = 22,      // pull handles, covers
		Count = 23
	};

	inline DVec3 PosOf(const Vertex& V) { return {V.Px, V.Py, V.Pz}; }
	inline DVec3 NrmOf(const Vertex& V) { return {V.Nx, V.Ny, V.Nz}; }

	inline double Mix(double A, double B, double T) { return A + (B - A) * T; }
	inline double Clamp01(double T) { return T < 0.0 ? 0.0 : (T > 1.0 ? 1.0 : T); }
	inline double Smooth(double T) { T = Clamp01(T); return T * T * (3.0 - 2.0 * T); }

	/** Monotone cubic (Fritsch-Carlson) through (X, Y): smooth lofts that never overshoot a station. */
	class Curve
	{
	public:
		Curve(std::initializer_list<double> InX, std::initializer_list<double> InY) : X(InX), Y(InY)
		{
			const size_t N = X.size();
			M.assign(N, 0.0);
			std::vector<double> D(N > 1 ? N - 1 : 0, 0.0);
			for (size_t I = 0; I + 1 < N; ++I) { D[I] = (Y[I + 1] - Y[I]) / (X[I + 1] - X[I]); }
			for (size_t I = 0; I < N && N > 1; ++I)
			{
				if (I == 0) { M[I] = D[0]; }
				else if (I + 1 == N) { M[I] = D[N - 2]; }
				else if (D[I - 1] * D[I] > 0.0)
				{
					const double H0 = X[I] - X[I - 1], H1 = X[I + 1] - X[I];
					const double W1 = 2.0 * H1 + H0, W2 = H1 + 2.0 * H0;
					M[I] = (W1 + W2) / (W1 / D[I - 1] + W2 / D[I]);
				}
			}
		}

		double operator()(double T) const
		{
			const size_t N = X.size();
			if (T <= X.front()) { return Y.front(); }
			if (T >= X.back()) { return Y.back(); }
			size_t I = 0;
			while (I + 2 < N && T > X[I + 1]) { ++I; }
			const double H = X[I + 1] - X[I], S = (T - X[I]) / H, S2 = S * S, S3 = S2 * S;
			return (2.0 * S3 - 3.0 * S2 + 1.0) * Y[I] + (S3 - 2.0 * S2 + S) * H * M[I]
				+ (-2.0 * S3 + 3.0 * S2) * Y[I + 1] + (S3 - S2) * H * M[I + 1];
		}

	private:
		std::vector<double> X, Y, M;
	};

	inline std::vector<double> Linear(double A, double B, int N)
	{
		std::vector<double> Out;
		for (int I = 0; I <= N; ++I) { Out.push_back(Mix(A, B, static_cast<double>(I) / N)); }
		return Out;
	}

	/** Denser at both ends (fillets, leading edges). */
	inline std::vector<double> Cosine(double A, double B, int N)
	{
		std::vector<double> Out;
		for (int I = 0; I <= N; ++I) { Out.push_back(Mix(A, B, 0.5 - 0.5 * std::cos(Pi * I / N))); }
		return Out;
	}

	/** Collects parts of one rigid body into one section (one draw call). */
	class Builder
	{
	public:
		Section Out;
		bool bRightHanded = true;

		explicit Builder(const char* Name, bool bInRightHanded) : bRightHanded(bInRightHanded) { Out.Name = Name; }

		static float Encode(Finish F) { return static_cast<float>(static_cast<int>(F)) / 32.0f; }

		/** Triangle with its front along (b - a) x (c - a). */
		void Tri(int32_t A, int32_t B, int32_t C)
		{
			if (bRightHanded) { Out.Triangles.insert(Out.Triangles.end(), {A, B, C}); }
			else { Out.Triangles.insert(Out.Triangles.end(), {A, C, B}); }
		}

		int32_t Add(const DVec3& P, const DVec3& N, const DVec3& T, double U, double V, Finish F, double Edge, double Cavity)
		{
			Vertex X;
			X.Px = static_cast<float>(P.X); X.Py = static_cast<float>(P.Y); X.Pz = static_cast<float>(P.Z);
			X.Nx = static_cast<float>(N.X); X.Ny = static_cast<float>(N.Y); X.Nz = static_cast<float>(N.Z);
			X.Tx = static_cast<float>(T.X); X.Ty = static_cast<float>(T.Y); X.Tz = static_cast<float>(T.Z);
			X.U0 = static_cast<float>(U); X.V0 = static_cast<float>(V);
			X.U1 = X.Px; X.V1 = X.Pz;
			X.R = static_cast<float>(Edge); X.G = static_cast<float>(Cavity); X.B = Encode(F); X.A = 1.0f;
			Out.Vertices.push_back(X);
			return static_cast<int32_t>(Out.Vertices.size() - 1);
		}

		/**
		 * Parametric patch: front along dP/du x dP/dv, or against it with bFlip. UV0 is arc length
		 * along each direction, measured on the patch's middle lines (offsets U0, V0 in metres).
		 */
		template <typename Fn>
		void Patch(Fn&& P, const std::vector<double>& U, const std::vector<double>& V, Finish F, bool bFlip = false,
			double Cavity = 1.0, double EdgeU = 0.0, double EdgeV = 0.0, double U0 = 0.0, double V0 = 0.0)
		{
			const size_t Nu = U.size(), Nv = V.size();
			const double Ulo = U.front() < U.back() ? U.front() : U.back(), Uhi = U.front() < U.back() ? U.back() : U.front();
			const double Vlo = V.front() < V.back() ? V.front() : V.back(), Vhi = V.front() < V.back() ? V.back() : V.front();
			const double Hu = (Uhi - Ulo) * 1e-4, Hv = (Vhi - Vlo) * 1e-4;
			const double Su = U.back() >= U.front() ? 1.0 : -1.0, Sv = V.back() >= V.front() ? 1.0 : -1.0;
			auto Lim = [](double X, double A, double B) { return X < A ? A : (X > B ? B : X); };
			std::vector<double> Au(Nu, 0.0), Av(Nv, 0.0);
			const double Um = U[Nu / 2], Vm = V[Nv / 2];
			for (size_t I = 1; I < Nu; ++I) { Au[I] = Au[I - 1] + (P(U[I], Vm) - P(U[I - 1], Vm)).Length(); }
			for (size_t J = 1; J < Nv; ++J) { Av[J] = Av[J - 1] + (P(Um, V[J]) - P(Um, V[J - 1])).Length(); }
			const int32_t Base = static_cast<int32_t>(Out.Vertices.size());
			for (size_t J = 0; J < Nv; ++J)
			{
				for (size_t I = 0; I < Nu; ++I)
				{
					auto Frame = [&](double Uc, double Vc, DVec3& Du, DVec3& Dv)
					{
						Du = (P(Lim(Uc + Hu, Ulo, Uhi), Vc) - P(Lim(Uc - Hu, Ulo, Uhi), Vc)) * Su;
						Dv = (P(Uc, Lim(Vc + Hv, Vlo, Vhi)) - P(Uc, Lim(Vc - Hv, Vlo, Vhi))) * Sv;
					};
					DVec3 Du, Dv;
					Frame(U[I], V[J], Du, Dv);
					DVec3 N = Cross(Du, Dv);
					if (N.Length() < 1e-4 * (Du.Length() + 1e-12) * (Dv.Length() + 1e-12) || Du.Length() * Dv.Length() < 1e-18)
					{
						// A pole (an edge collapsed to a point): take the frame a little way inside.
						Frame(Lim(U[I], Ulo + 20.0 * Hu, Uhi - 20.0 * Hu), Lim(V[J], Vlo + 20.0 * Hv, Vhi - 20.0 * Hv), Du, Dv);
						N = Cross(Du, Dv);
					}
					N = N.Length() > 0.0 ? N.Normalized() : DVec3{0.0, 0.0, 1.0};
					if (bFlip) { N = -N; }
					DVec3 T = Du - N * Dot(Du, N);
					T = T.Length() > 0.0 ? T.Normalized() : Cross(N, DVec3{0.3, 0.5, 0.8}).Normalized();
					const bool bBu = I == 0 || I + 1 == Nu, bBv = J == 0 || J + 1 == Nv;
					const double Edge = (bBu ? EdgeU : 0.0) > (bBv ? EdgeV : 0.0) ? EdgeU : (bBv ? EdgeV : 0.0);
					Add(P(U[I], V[J]), N, T, U0 + Au[I], (V0 + Av[J]) * (bFlip ? -1.0 : 1.0), F, Edge, Cavity);
				}
			}
			const int32_t W = static_cast<int32_t>(Nu);
			for (int32_t J = 0; J + 1 < static_cast<int32_t>(Nv); ++J)
			{
				for (int32_t I = 0; I + 1 < W; ++I)
				{
					const int32_t A = Base + J * W + I, B = A + 1, C = A + W, D = C + 1;
					if (bFlip) { Quad(A, C, B, D); }
					else { Quad(A, B, C, D); }
				}
			}
		}

		/** Two triangles over A-B / C-D (B along the first direction, C along the second), skipping slivers. */
		void Quad(int32_t A, int32_t B, int32_t C, int32_t D)
		{
			auto Area = [this](int32_t I, int32_t J, int32_t K)
			{
				const DVec3 O = PosOf(Out.Vertices[static_cast<size_t>(I)]);
				return Cross(PosOf(Out.Vertices[static_cast<size_t>(J)]) - O, PosOf(Out.Vertices[static_cast<size_t>(K)]) - O).Length();
			};
			if (Area(A, B, C) > 1e-10) { Tri(A, B, C); }
			if (Area(B, D, C) > 1e-10) { Tri(B, D, C); }
		}

		/** Append a section from the revolution kit, placed by Q then T, with one finish. */
		void Place(const Section& S, const DQuat& Q, const DVec3& T, Finish F, double Cavity = 1.0)
		{
			const int32_t Base = static_cast<int32_t>(Out.Vertices.size());
			for (Vertex V : S.Vertices)
			{
				const DVec3 P = Q.Rotate(PosOf(V)) + T, N = Q.Rotate(NrmOf(V)), Tg = Q.Rotate(DVec3{V.Tx, V.Ty, V.Tz});
				V.Px = static_cast<float>(P.X); V.Py = static_cast<float>(P.Y); V.Pz = static_cast<float>(P.Z);
				V.Nx = static_cast<float>(N.X); V.Ny = static_cast<float>(N.Y); V.Nz = static_cast<float>(N.Z);
				V.Tx = static_cast<float>(Tg.X); V.Ty = static_cast<float>(Tg.Y); V.Tz = static_cast<float>(Tg.Z);
				V.U0 *= static_cast<float>(TwoPi) * V.U1; // turns -> metres around
				V.U1 = V.Px; V.V1 = V.Pz;
				V.G *= static_cast<float>(Cavity);
				V.B = Encode(F); V.A = 1.0f;
				Out.Vertices.push_back(V);
			}
			for (const int32_t I : S.Triangles) { Out.Triangles.push_back(I + Base); }
		}

		/** Rotation taking +Z onto D. */
		static DQuat ZTo(const DVec3& D)
		{
			const DVec3 N = D.Normalized();
			const DVec3 Ax = Cross(DVec3{0.0, 0.0, 1.0}, N);
			const double S = Ax.Length();
			if (S < 1e-9) { return N.Z > 0.0 ? DQuat() : DQuat::FromAxisAngle({1.0, 0.0, 0.0}, Pi); }
			return DQuat::FromAxisAngle(Ax, std::atan2(S, N.Z));
		}

		/** Surface of revolution (r, z) about the axis D through O; the outside is on the profile's left. */
		void Lathe(const std::vector<ProfilePoint>& P, const DVec3& O, const DVec3& D, Finish F, int Segments = 32, double Cavity = 1.0)
		{
			Place(HM::Revolve("Lathe", 0, P, Segments, 0.0, TwoPi, bRightHanded), ZTo(D), O, F, Cavity);
		}

		/** Capped cylinder from A to B with rounded rims. */
		void Rod(const DVec3& A, const DVec3& B, double Radius, Finish F, int Segments = 20, double Fillet = -1.0)
		{
			// Top cap out, down the side, bottom cap in: the outside stays on the profile's left.
			const double L = (B - A).Length(), Want = Fillet < 0.0 ? 0.2 * Radius : Fillet;
			const double Fl = std::fmin(Want, std::fmin(0.5 * Radius, 0.45 * L));
			const int Arc = Radius < 0.012 ? 2 : 4; // small parts: fewer rings
			std::vector<ProfilePoint> P{{0.0, 0.0, 0.0f, 1.0f}};
			HM::SampleArc(P, Radius - Fl, -Fl, Fl, 0.5 * Pi, 0.0, Arc, 0.5f);
			HM::SampleArc(P, Radius - Fl, -L + Fl, Fl, 0.0, -0.5 * Pi, Arc, 0.5f);
			P.push_back({0.0, -L, 0.0f, 1.0f});
			Lathe(P, A, A - B, F, Segments);
		}

		/** Hexagonal bolt head on a washer, standing on O along D. */
		void Bolt(const DVec3& O, const DVec3& D, double Radius, Finish F = Finish::BareMetal)
		{
			const DVec3 N = D.Normalized();
			Rod(O + N * (0.25 * Radius), O, 1.45 * Radius, F, 12, 0.05 * Radius);
			Rod(O + N * Radius, O, Radius, F, 6, 0.12 * Radius);
		}

		void Ring(const DVec3& O, const DVec3& D, double Major, double Minor, Finish F, int Segments = 48, int Sides = 12)
		{
			Place(HM::Torus("Ring", 0, Major, Minor, Segments, Sides, bRightHanded), ZTo(D), O, F);
		}

		/**
		 * Box with rounded edges and corners: half extents H, edge radius R, turned by Q about its centre.
		 * Every point is core + R n, so faces stay flat, edges are true quarter rounds, corners eighth spheres.
		 */
		void Box(const DVec3& Centre, const DVec3& H, double R, Finish F, const DQuat& Q = DQuat(), double Cavity = 1.0, int Arc = 3)
		{
			const double Hm = std::fmin(H.X, std::fmin(H.Y, H.Z));
			R = std::fmin(R, 0.999 * Hm);
			// Offsets past the flat core sampled at equal angles of the edge's quarter round.
			auto Samples = [R, Arc](double E)
			{
				std::vector<double> S;
				for (int I = Arc; I >= 0; --I) { S.push_back(-(E - R) - R * std::tan(0.25 * Pi * I / Arc)); }
				for (size_t I = S.size(); I-- > 0;) { S.push_back(-S[I]); }
				return S;
			};
			auto Clip = [R](double X, double E) { const double C = E - R; return X < -C ? -C : (X > C ? C : X); };
			const DVec3 Ax[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
			const double He[3] = {H.X, H.Y, H.Z};
			for (int Face = 0; Face < 6; ++Face)
			{
				const int K = Face / 2, Ku = (K + 1) % 3, Kv = (K + 2) % 3;
				const double Side = Face % 2 == 0 ? 1.0 : -1.0;
				const std::vector<double> Su = Samples(He[Ku]), Sv = Samples(He[Kv]);
				const int32_t Base = static_cast<int32_t>(Out.Vertices.size());
				for (const double B : Sv)
				{
					for (const double A : Su)
					{
						const DVec3 C = Ax[K] * (Side * He[K]) + Ax[Ku] * A + Ax[Kv] * B;
						const DVec3 Core{Clip(C.X, H.X), Clip(C.Y, H.Y), Clip(C.Z, H.Z)};
						const DVec3 N = (C - Core).Normalized();
						const DVec3 T = (Ax[Ku] - N * Dot(Ax[Ku], N)).Normalized();
						const double Flat = std::fabs(N.X) > 0.999 || std::fabs(N.Y) > 0.999 || std::fabs(N.Z) > 0.999 ? 0.0 : 0.45;
						Add(Centre + Q.Rotate(Core + N * R), Q.Rotate(N), Q.Rotate(T), A, B * Side, F, Flat, Cavity);
					}
				}
				const int32_t W = static_cast<int32_t>(Su.size());
				for (int32_t J = 0; J + 1 < static_cast<int32_t>(Sv.size()); ++J)
				{
					for (int32_t I = 0; I + 1 < W; ++I)
					{
						const int32_t A = Base + J * W + I;
						if (Side > 0.0) { Quad(A, A + 1, A + W, A + W + 1); }
						else { Quad(A, A + W, A + 1, A + W + 1); }
					}
				}
			}
		}

		/** Catmull-Rom through the points, T in 0..count-1 (ends extrapolated straight). */
		static DVec3 Spline(const std::vector<DVec3>& Pts, double T)
		{
			const int N = static_cast<int>(Pts.size());
			int I = static_cast<int>(T);
			I = I < 0 ? 0 : (I > N - 2 ? N - 2 : I);
			const double S = T - I;
			auto G = [&Pts, N](int K)
			{
				if (K < 0) { return Pts[0] * 2.0 - Pts[1]; }
				if (K >= N) { return Pts[static_cast<size_t>(N - 1)] * 2.0 - Pts[static_cast<size_t>(N - 2)]; }
				return Pts[static_cast<size_t>(K)];
			};
			const DVec3 A = G(I - 1), B = G(I), C = G(I + 1), D = G(I + 2);
			return (B * 2.0 + (C - A) * S + (A * 2.0 - B * 5.0 + C * 4.0 - D) * (S * S) + (B * 3.0 - A - C * 3.0 + D) * (S * S * S)) * 0.5;
		}

		/** Tube through points (Catmull-Rom), radius constant, open ends capped flat. */
		void Tube(const std::vector<DVec3>& Pts, double Radius, Finish F, int Sides = 12, int PerSpan = 8, double Cavity = 1.0)
		{
			auto At = [&Pts](double T) { return Spline(Pts, T); };
			const int Spans = static_cast<int>(Pts.size()) - 1;
			const int Rings = Spans * (Pts.size() == 2 ? 1 : PerSpan);
			DVec3 Prev;
			double Along = 0.0;
			const int32_t Base = static_cast<int32_t>(Out.Vertices.size());
			DVec3 Side;
			for (int R = 0; R <= Rings; ++R)
			{
				const double T = static_cast<double>(Spans) * R / Rings;
				const DVec3 P = At(T);
				const double H = 1e-3;
				const DVec3 Dir = (At(std::fmin(T + H, Spans)) - At(std::fmax(T - H, 0.0))).Normalized();
				if (R == 0) { Side = Cross(Dir, std::fabs(Dir.Z) < 0.9 ? DVec3{0.0, 0.0, 1.0} : DVec3{1.0, 0.0, 0.0}).Normalized(); }
				else
				{
					Along += (P - Prev).Length();
					Side = (Side - Dir * Dot(Side, Dir)).Normalized(); // parallel transport: no twist
				}
				const DVec3 Up = Cross(Dir, Side);
				for (int K = 0; K <= Sides; ++K)
				{
					const double A = TwoPi * K / Sides;
					const DVec3 N = Side * std::cos(A) + Up * std::sin(A);
					// N x Around = Dir, so UV0 = (around, along) matches the bitangent.
					Add(P + N * Radius, N, Cross(Dir, N), A * Radius, Along, F, 0.0, Cavity);
				}
				Prev = P;
				if (R == 0 || R == Rings) { Disc(P, R == 0 ? -Dir : Dir, Radius, F, Sides, Cavity); }
			}
			// The first ring's cap was added after ring 0: rings are not contiguous, so index by ring.
			const int32_t W = Sides + 1, Cap = Sides + 1;
			auto Idx = [Base, W, Cap](int32_t R, int32_t K) { return Base + R * W + K + (R > 0 ? Cap : 0); };
			for (int32_t R = 0; R < Rings; ++R)
			{
				for (int32_t K = 0; K < Sides; ++K) { Quad(Idx(R, K), Idx(R, K + 1), Idx(R + 1, K), Idx(R + 1, K + 1)); }
			}
		}

		/** Flat disc facing N (Sides + 1 vertices). */
		void Disc(const DVec3& O, const DVec3& N, double Radius, Finish F, int Sides = 24, double Cavity = 1.0)
		{
			const DVec3 Nn = N.Normalized();
			const DVec3 A = Cross(Nn, std::fabs(Nn.Z) < 0.9 ? DVec3{0.0, 0.0, 1.0} : DVec3{1.0, 0.0, 0.0}).Normalized();
			const DVec3 B = Cross(Nn, A);
			const int32_t C = Add(O, Nn, A, 0.0, 0.0, F, 0.0, Cavity);
			for (int K = 0; K < Sides; ++K)
			{
				const double T = TwoPi * K / Sides, X = Radius * std::cos(T), Y = Radius * std::sin(T);
				Add(O + A * X + B * Y, Nn, A, X, Y, F, 0.0, Cavity);
			}
			for (int K = 0; K < Sides; ++K) { Tri(C, C + 1 + K, C + 1 + (K + 1) % Sides); }
		}

		/** Flat strap through points: Width across (along Across), Thick along the strap's normal. */
		void Strap(const std::vector<DVec3>& Pts, const DVec3& Across, double Width, double Thick, Finish F)
		{
			const DVec3 W = Across.Normalized();
			const int Spans = static_cast<int>(Pts.size()) - 1;
			auto At = [&Pts](double T) { return Spline(Pts, T); };
			auto Nrm = [&At, W, Spans](double T)
			{
				const DVec3 D = At(std::fmin(T + 0.05, Spans)) - At(std::fmax(T - 0.05, 0.0));
				return Cross(D, W).Normalized();
			};
			const std::vector<double> Ts = Linear(0.0, Spans, Spans * 6);
			auto Side = [&](double Off, bool bFlip)
			{
				Patch([&](double T, double S) { return At(T) + W * (S * Width) + Nrm(T) * (Off * Thick); }, Ts, {-0.5, 0.5}, F, bFlip);
			};
			Side(0.5, false);
			Side(-0.5, true);
			Patch([&](double T, double S) { return At(T) + W * (0.5 * Width) + Nrm(T) * (S * Thick); }, Ts, {-0.5, 0.5}, F, true);
			Patch([&](double T, double S) { return At(T) - W * (0.5 * Width) + Nrm(T) * (S * Thick); }, Ts, {-0.5, 0.5}, F, false);
		}

		/**
		 * Stroke lettering laid on a surface: Map(x, y) gives the point for text coordinates in
		 * metres (x along the line, y up); the caller lifts it off the skin. Strokes follow the surface.
		 */
		template <typename Fn>
		void Text(const char* Str, double Height, double Stroke, Finish F, Fn&& Map, bool bFlip = false)
		{
			double Pen = 0.0;
			const double Cell = Height / 6.0;
			for (const char* C = Str; *C != 0; ++C)
			{
				for (const char* G = Glyph(*C); G[0] != 0 && G[1] != 0 && G[2] != 0 && G[3] != 0; G += 4)
				{
					// Four digits per stroke: x0 y0 x1 y1 on a 4 x 6 grid.
					const DVec3 A{Pen + (G[0] - '0') * Cell, (G[1] - '0') * Cell, 0.0}, B{Pen + (G[2] - '0') * Cell, (G[3] - '0') * Cell, 0.0};
					const DVec3 D = (B - A).Normalized(), S{-D.Y, D.X, 0.0};
					const DVec3 A2 = A - D * (0.5 * Stroke), B2 = B + D * (0.5 * Stroke);
					Patch([&](double T, double W) { const DVec3 P = A2 * (1.0 - T) + B2 * T + S * (W * Stroke); return Map(P.X, P.Y); },
						Linear(0.0, 1.0, 4), {-0.5, 0.5}, F, bFlip);
				}
				Pen += Cell * (*C == ' ' ? 3.0 : (*C == '1' || *C == 'I' ? 3.4 : 5.6));
			}
		}

		static double TextWidth(const char* Str, double Height)
		{
			double Pen = 0.0;
			for (const char* C = Str; *C != 0; ++C) { Pen += (*C == ' ' ? 3.0 : (*C == '1' || *C == 'I' ? 3.4 : 5.6)); }
			return Pen > 0.0 ? (Pen - 1.6) * Height / 6.0 : 0.0;
		}

		/** Set UV1 on everything added since vertex From. */
		template <typename Fn>
		void SetUv1(size_t From, Fn&& Uv)
		{
			for (size_t I = From; I < Out.Vertices.size(); ++I)
			{
				Vertex& V = Out.Vertices[I];
				double A = 0.0, B = 0.0;
				Uv(PosOf(V), A, B);
				V.U1 = static_cast<float>(A);
				V.V1 = static_cast<float>(B);
			}
		}

	private:
		static const char* Glyph(char C)
		{
			switch (C)
			{
			case 'A': return "002626401232";
			case 'B': return "0006063636454544443303333342424141303000";
			case 'C': return "460606000040";
			case 'D': return "000606262644444242202000";
			case 'E': return "4606060000400333";
			case 'F': return "460606000333";
			case 'G': return "46060600004040434323";
			case 'H': return "000640460343";
			case 'I': return "1016";
			case 'K': return "000603461440";
			case 'L': return "06000040";
			case 'M': return "0006062323464640";
			case 'N': return "000606404046";
			case 'O': return "0006064646404000";
			case 'P': return "0006064646434303";
			case 'R': return "00060646464343032340";
			case 'S': return "46060603034343404000";
			case 'T': return "06462620";
			case 'U': return "060000404046";
			case 'V': return "06202046";
			case 'W': return "0610102424303046";
			case 'X': return "00460640";
			case 'Y': return "062323462320";
			case '0': return "0006064646404000";
			case '1': return "10160516";
			case '2': return "06464643430303000040";
			case '3': return "0646464040001343";
			case '4': return "060303434640";
			case '5': return "46060603034343404000";
			case '6': return "46060600004040434303";
			case '7': return "06464610";
			case '8': return "00060646464040000343";
			case '9': return "4303030606464640";
			case '-': return "1333";
			case '+': return "13332224";
			case '/': return "0046";
			default: return "";
			}
		}
	};

	/**
	 * One section per finish: what the renderer uses when the vehicle material has not been built, so
	 * each finish can still be tinted with a plain material. OutFinish[i] names section i.
	 */
	inline std::vector<Section> SplitByFinish(const Section& S, std::vector<Finish>& OutFinish)
	{
		std::vector<Section> Out;
		std::vector<int32_t> Slot(static_cast<size_t>(Finish::Count), -1), Remap(S.Vertices.size(), -1);
		OutFinish.clear();
		for (size_t T = 0; T + 2 < S.Triangles.size(); T += 3)
		{
			const int F = static_cast<int>(S.Vertices[static_cast<size_t>(S.Triangles[T])].B * 32.0f + 0.5f);
			int32_t& Sl = Slot[static_cast<size_t>(F)];
			if (Sl < 0)
			{
				Sl = static_cast<int32_t>(Out.size());
				Out.emplace_back();
				OutFinish.push_back(static_cast<Finish>(F));
			}
			Section& D = Out[static_cast<size_t>(Sl)];
			for (size_t K = 0; K < 3; ++K)
			{
				const size_t I = static_cast<size_t>(S.Triangles[T + K]);
				if (Remap[I] < 0)
				{
					Remap[I] = static_cast<int32_t>(D.Vertices.size()); // a vertex has one finish, so one slot
					D.Vertices.push_back(S.Vertices[I]);
				}
				D.Triangles.push_back(Remap[I]);
			}
		}
		return Out;
	}
} // namespace AV::HardSurface
