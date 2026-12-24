// Copyright AetherVoxel. All rights reserved.
//
// AVRocketMesh.h — the Kestrel's hard-surface geometry, generated from the flight model's own
// RocketSpec (engine-free, so the pure tests can check it and any renderer can use it).
//
// Like the saucer hull (AVSaucerHullMesh.h, whose Revolve / RoundedBox / Cylinder helpers this
// reuses), the mesh IS the simulation's geometry: radii, stage lengths, nose ogive, bell
// contours, fins, flap hinge lines and leg feet all come from MakeKestrelSpec, so what you see is
// what flies and what touches the ground. Smooth, dense surfaces of revolution (128 segments
// around, curvature-adaptive profiles, filleted edges): never voxels, never faceted.
//
// Frames: every section is in VEHICLE coordinates (metres, x up the stack from the shuttle's base
// plane, y right, z dorsal), except the moving parts, which are built in their own pivot frame and
// placed by the renderer each frame:
//   flaps    hinge at the origin, chord along +X, span along +Y, thickness along Z (FlapPlacement)
//   engines  gimbal point at the origin, nozzle down -X (EngineMounts gives each pivot)
//   plume    exit plane at the origin, length 1 m down -X, unit exit radius (scale it)
// Surfaces of revolution are built about Z by Revolve and turned onto the X axis by
// (x, y, z) -> (z, x, y), a rotation (it keeps the winding and the normals consistent).
//
// Vertex colour (the materials read it; Tools/Editor/av_setup_rocket.py):
//   R  edge-wear mask (lips, fillets, fin and flap edges)
//   G  cavity / occlusion (inside the bells and the interstage)
//   B  section id / 8 (material slot sanity)
//   A  heat-shield mask: 1 = hexagonal tiles (shuttle belly half and nose cap, flap windward
//      faces), 0 = bare stainless. On nozzles A = 1 marks the radiatively cooled extension.
// UV0 = (θ / 2π around the axis, arc length along the profile in m): panel seams and tile rows.
// UV1 = (vehicle x, radius) in metres: soot and heat-bluing gradients along the stack.

#pragma once

#include "Pure/AVRocketModel.h"
#include "Pure/AVSaucerHullMesh.h"

#include <cmath>
#include <vector>

namespace AV::Rocket::Mesh
{
	using AV::Saucer::HullMesh::ProfilePoint;
	using AV::Saucer::HullMesh::Section;
	using AV::Saucer::HullMesh::Vertex;
	namespace HM = AV::Saucer::HullMesh;

	enum PartId : int
	{
		ShipHull = 0,     // stainless body, nose ogive, base plate (tiles by the A mask)
		BoosterHull = 1,  // booster body, interstage, base
		Glass = 2,        // cabin windows
		Flap = 3,         // entry flaps (tiled windward face)
		Nozzle = 4,       // engine bells and powerheads
		Fin = 5,          // booster fins
		Leg = 6,          // landing legs and pads
		Plume = 7,        // exhaust (emissive, translucent)
		Cabin = 8,        // crew cabin lining, seen from inside (inward normals, a hole at each window)
	};

	inline DVec3 PosOf(const Vertex& V) { return {V.Px, V.Py, V.Pz}; }
	inline DVec3 NrmOf(const Vertex& V) { return {V.Nx, V.Ny, V.Nz}; }

	/** (x, y, z) -> (z, x, y): a revolved (about Z) section onto the vehicle X axis. */
	inline void ToAxisX(Section& S)
	{
		for (Vertex& V : S.Vertices)
		{
			const float Px = V.Px, Py = V.Py, Pz = V.Pz;
			V.Px = Pz; V.Py = Px; V.Pz = Py;
			const float Nx = V.Nx, Ny = V.Ny, Nz = V.Nz;
			V.Nx = Nz; V.Ny = Nx; V.Nz = Ny;
			const float Tx = V.Tx, Ty = V.Ty, Tz = V.Tz;
			V.Tx = Tz; V.Ty = Tx; V.Tz = Ty;
		}
	}

	/** Rotate then translate every vertex (a rigid placement keeps the winding valid). */
	inline void Transform(Section& S, const DQuat& Q, const DVec3& T)
	{
		for (Vertex& V : S.Vertices)
		{
			const DVec3 P = Q.Rotate(PosOf(V)) + T;
			const DVec3 N = Q.Rotate(NrmOf(V));
			const DVec3 Tg = Q.Rotate(DVec3{V.Tx, V.Ty, V.Tz});
			V.Px = static_cast<float>(P.X); V.Py = static_cast<float>(P.Y); V.Pz = static_cast<float>(P.Z);
			V.Nx = static_cast<float>(N.X); V.Ny = static_cast<float>(N.Y); V.Nz = static_cast<float>(N.Z);
			V.Tx = static_cast<float>(Tg.X); V.Ty = static_cast<float>(Tg.Y); V.Tz = static_cast<float>(Tg.Z);
		}
	}

	/** Append Src's vertices and triangles to Dst (one draw call per material). */
	inline void Append(Section& Dst, const Section& Src)
	{
		const int32_t Base = static_cast<int32_t>(Dst.Vertices.size());
		Dst.Vertices.insert(Dst.Vertices.end(), Src.Vertices.begin(), Src.Vertices.end());
		Dst.Triangles.reserve(Dst.Triangles.size() + Src.Triangles.size());
		for (const int32_t I : Src.Triangles) { Dst.Triangles.push_back(I + Base); }
	}

	inline void SetChannel(Section& S, float Vertex::*Channel, float Value)
	{
		for (Vertex& V : S.Vertices) { V.*Channel = Value; }
	}

	/** Tangents of a flat plate straight across its span (RoundedBox's circle its middle, which twists the shading there). */
	inline void PlateTangents(Section& S, const DVec3& Span, const DVec3& Chord)
	{
		for (Vertex& V : S.Vertices)
		{
			const DVec3 N = NrmOf(V);
			const DVec3 Along = std::fabs(Dot(N, Span)) < 0.9 ? Span : Chord;
			const DVec3 T = (Along - N * Dot(Along, N)).Normalized();
			V.Tx = static_cast<float>(T.X); V.Ty = static_cast<float>(T.Y); V.Tz = static_cast<float>(T.Z);
		}
	}

	/** UV1 = (vehicle x, radius from the axis): call after the section is in vehicle coordinates. */
	inline void StackUv1(Section& S)
	{
		for (Vertex& V : S.Vertices)
		{
			V.U1 = V.Px;
			V.V1 = std::sqrt(V.Py * V.Py + V.Pz * V.Pz);
		}
	}

	// --- Shuttle hull -------------------------------------------------------------------------------

	/** Hull radius of the shuttle at vehicle x (tangent ogive over the top NoseLength, blunted). */
	inline double ShipRadiusAt(const StageSpec& Sh, double X)
	{
		const double R = Sh.Radius, L = Sh.NoseLength;
		const double NoseBase = Sh.TopX - L;
		if (X <= NoseBase || L <= 0.0)
		{
			return X >= Sh.BaseX && X <= Sh.TopX ? R : 0.0;
		}
		if (X >= Sh.TopX)
		{
			return 0.0;
		}
		// Tangent ogive: ρ = (R² + L²) / 2R, r(s) = √(ρ² − (L − s)²) + R − ρ with s from the tip.
		const double Rho = (R * R + L * L) / (2.0 * R);
		const double S = Sh.TopX - X;
		const double Q = Rho * Rho - (L - S) * (L - S);
		return std::fmax(0.0, std::sqrt(std::fmax(0.0, Q)) + R - Rho);
	}

	/** Outward unit normal of the shuttle hull at vehicle x in the (axial, radial) plane. */
	inline void ShipSlopeAt(const StageSpec& Sh, double X, double& OutNx, double& OutNr)
	{
		const double H = 0.01;
		const double Dr = ShipRadiusAt(Sh, X + H) - ShipRadiusAt(Sh, X - H);
		const double L = std::sqrt(Dr * Dr + 4.0 * H * H);
		OutNx = -Dr / L;
		OutNr = 2.0 * H / L;
	}

	/** Profile (r, z = vehicle x), nose tip -> down the side -> base plate to the axis. */
	inline std::vector<ProfilePoint> ShipHullProfile(const StageSpec& Sh)
	{
		std::vector<ProfilePoint> P;
		const double R = Sh.Radius, L = Sh.NoseLength;
		const double NoseBase = Sh.TopX - L;
		// Blunt cap: a small sphere tangent to the ogive (the nose-cap tiles).
		const int NNose = 72;
		for (int I = 0; I <= NNose; ++I)
		{
			// Denser near the tip, where the ogive curves hardest.
			const double T = static_cast<double>(I) / NNose;
			const double X = Sh.TopX - L * T * T;
			const double Rr = ShipRadiusAt(Sh, X);
			const float Edge = I == 0 ? 0.6f : 0.0f;
			P.push_back({Rr, X, Edge, 1.0f});
		}
		// Barrel, sampled every 0.5 m (straight: the density is for the tile rows and soot gradient).
		const double Fillet = 0.12;
		const int NBarrel = static_cast<int>(std::ceil((NoseBase - (Sh.BaseX + Fillet)) / 0.5));
		for (int I = 1; I <= NBarrel; ++I)
		{
			const double X = NoseBase - (NoseBase - (Sh.BaseX + Fillet)) * static_cast<double>(I) / NBarrel;
			P.push_back({R, X, 0.0f, 1.0f});
		}
		// Base fillet, then the base plate (engines hang from it) inward to the axis.
		HM::SampleArc(P, R - Fillet, Sh.BaseX + Fillet, Fillet, 0.0, -0.5 * Pi, 6, 0.9f);
		HM::SampleCurve(P, R - Fillet, 0.0, 0.25, [&Sh](double) { return Sh.BaseX; }, 0.0f, 0.75f);
		return P;
	}

	/** Booster profile: inside the open interstage, over its lip, down the outside, base plate. */
	inline std::vector<ProfilePoint> BoosterHullProfile(const StageSpec& B)
	{
		std::vector<ProfilePoint> P;
		const double R = B.Radius, Wall = 0.04, Lip = 0.5 * Wall;
		const double DomeX = B.TopX - B.InterstageLength;
		// Tank dome seen from inside the skirt (normal up), out to the inner wall.
		HM::SampleCurve(P, 0.0, R - Wall, 0.2, [DomeX, R](double Rr) { return DomeX + 0.35 * (1.0 - (Rr * Rr) / (R * R)); }, 0.0f, 0.35f);
		// Up the inner wall (normal toward the axis), over the rounded lip, down the outside.
		const double WallFoot = P.back().Z;
		const int NInner = 8;
		for (int I = 1; I <= NInner; ++I)
		{
			const double X = WallFoot + (B.TopX - Lip - WallFoot) * static_cast<double>(I) / NInner;
			P.push_back({R - Wall, X, 0.0f, 0.4f + 0.6f * static_cast<float>(I) / NInner});
		}
		HM::SampleArc(P, R - Lip, B.TopX - Lip, Lip, Pi, 0.0, 6, 1.0f);
		const double Fillet = 0.12;
		const int NBarrel = static_cast<int>(std::ceil((B.TopX - Lip - (B.BaseX + Fillet)) / 0.5));
		for (int I = 1; I <= NBarrel; ++I)
		{
			const double X = (B.TopX - Lip) - (B.TopX - Lip - (B.BaseX + Fillet)) * static_cast<double>(I) / NBarrel;
			P.push_back({R, X, 0.0f, 1.0f});
		}
		HM::SampleArc(P, R - Fillet, B.BaseX + Fillet, Fillet, 0.0, -0.5 * Pi, 6, 0.9f);
		HM::SampleCurve(P, R - Fillet, 0.0, 0.25, [&B](double) { return B.BaseX; }, 0.0f, 0.75f);
		return P;
	}

	/** Tiles: the windward (belly, -Z) half of the shuttle and the nose cap, with a soft edge. */
	inline void ShipTileMask(const StageSpec& Sh, Section& S)
	{
		const double CapStart = Sh.TopX - 0.35 * Sh.NoseLength;
		for (Vertex& V : S.Vertices)
		{
			const double Rr = std::sqrt(V.Py * V.Py + V.Pz * V.Pz);
			const double Belly = Rr > 1e-6 ? -V.Pz / Rr : 0.0;          // 1 on the belly line
			const double Side = Clamp((Belly + 0.12) * 6.0, 0.0, 1.0);  // tiles to just past the sides
			const double Cap = Clamp((V.Px - CapStart) * 2.0, 0.0, 1.0);
			const bool bBase = V.Px < Sh.BaseX + 0.01 && V.Nx < -0.9f;    // base plate: bare steel
			V.A = bBase ? 0.0f : static_cast<float>(std::fmax(Side, Cap));
		}
	}

	// --- Engines ------------------------------------------------------------------------------------

	/**
	 * One engine in its gimbal frame (origin at the gimbal, nozzle down -X): powerhead dome,
	 * combustion chamber, throat, a Rao-style bell (quadratic Bézier, 30° initial and 8° exit
	 * half-angle) to the exit lip, back up the inside to the throat, and the injector face.
	 */
	inline Section EngineBell(const EngineSpec& E, int Segments, bool bRightHanded)
	{
		std::vector<ProfilePoint> P;
		const double Zt = E.ThroatX - E.GimbalX;  // throat, below the gimbal (negative)
		const double Ze = E.ExitX - E.GimbalX;    // exit plane
		const double Rt = E.ThroatRadius, Re = E.ExitRadius, Rc = E.ChamberRadius;
		const double Top = 0.22;                   // powerhead dome top above the gimbal
		const double Zc = Zt + 0.45 * (Top - Zt);  // chamber bottom (start of the convergence)
		// Powerhead dome (gimbal block) from the axis out to the chamber wall.
		HM::SampleArc(P, 0.0, Top - 0.8 * Rc, 0.8 * Rc, 0.5 * Pi, 0.0, 10, 0.3f);
		P.push_back({0.8 * Rc, Top - 0.8 * Rc - 0.04, 0.2f, 1.0f});
		P.push_back({Rc, Top - 0.8 * Rc - 0.06, 0.6f, 1.0f});
		P.push_back({Rc, Zc, 0.0f, 1.0f});
		// Convergent section to the throat (cosine blend).
		for (int I = 1; I <= 10; ++I)
		{
			const double T = static_cast<double>(I) / 10.0;
			const double S = 0.5 - 0.5 * std::cos(Pi * T);
			P.push_back({Rc + (Rt - Rc) * S, Zc + (Zt - Zc) * T, 0.0f, 1.0f});
		}
		// Bell: Bézier P0 = throat, P2 = exit, P1 where the 30° and 8° tangents meet.
		const double A0 = 30.0 * DegToRad, A2 = 8.0 * DegToRad;
		const double Len = Zt - Ze;                // positive: the bell's length
		// Lines r = Rt + tan(A0)·d and r = Re − tan(A2)·(Len − d), d measured down from the throat.
		const double D1 = Clamp((Re - Rt - std::tan(A2) * Len) / (std::tan(A0) - std::tan(A2)), 0.05 * Len, 0.95 * Len);
		const double R1 = Rt + std::tan(A0) * D1;
		const int NBell = 28;
		std::vector<ProfilePoint> Bell;
		for (int I = 0; I <= NBell; ++I)
		{
			const double T = static_cast<double>(I) / NBell;
			const double U = 1.0 - T;
			const double Rr = U * U * Rt + 2.0 * U * T * R1 + T * T * Re;
			const double Dd = 2.0 * U * T * D1 + T * T * Len;
			Bell.push_back({Rr, Zt - Dd, 0.0f, 1.0f});
		}
		for (size_t I = 1; I < Bell.size(); ++I) { P.push_back(Bell[I]); }
		// Exit lip (wall 12 mm), then back up the inside of the bell.
		const double Wall = 0.012;
		HM::SampleArc(P, Re - 0.5 * Wall, Ze, 0.5 * Wall, 0.0, -Pi, 5, 1.0f);
		for (size_t I = Bell.size(); I-- > 0;)
		{
			const double Depth = (Bell[I].Z - Ze) / (Zt - Ze);  // 0 at the exit, 1 at the throat
			P.push_back({std::fmax(0.0, Bell[I].R - Wall), Bell[I].Z, 0.0f, static_cast<float>(0.75 - 0.6 * Depth)});
		}
		// Injector face at the throat, facing down the bell.
		P.push_back({0.0, Zt + 0.01, 0.0f, 0.1f});
		Section S = HM::Revolve("Engine", Nozzle, P, Segments, 0.0, TwoPi, bRightHanded);
		ToAxisX(S);
		// A = 1 on the bell below the throat's first quarter: the radiatively cooled extension.
		for (Vertex& V : S.Vertices)
		{
			V.A = V.Px < static_cast<float>(Zt + 0.25 * (Ze - Zt)) ? 1.0f : 0.0f;
			V.U1 = V.Px;
			V.V1 = std::sqrt(V.Py * V.Py + V.Pz * V.Pz);
		}
		return S;
	}

	/** Pivots of a stage's engines in vehicle coordinates (on the ring, or one on the axis). */
	inline std::vector<DVec3> EngineMounts(const StageSpec& St)
	{
		std::vector<DVec3> Out;
		const EngineSpec& E = St.Engine;
		const int N = E.Count > 0 ? E.Count : 1;
		if (E.RingRadius <= 0.0 || N == 1)
		{
			Out.push_back({E.GimbalX, 0.0, 0.0});
			return Out;
		}
		for (int I = 0; I < N; ++I)
		{
			// First engine on the belly side for an odd count (the shuttle's trio), diagonal for four.
			const double A = (N % 2 == 1 ? -0.5 * Pi : 0.25 * Pi) + TwoPi * static_cast<double>(I) / N;
			Out.push_back({E.GimbalX, E.RingRadius * std::cos(A), E.RingRadius * std::sin(A)});
		}
		return Out;
	}

	/** Exhaust cone, exit plane at the origin, 1 m long down -X, unit radius at the exit. */
	inline Section PlumeCone(int Segments, bool bRightHanded)
	{
		std::vector<ProfilePoint> P;
		const int N = 24;
		for (int I = 0; I <= N; ++I)
		{
			// Walk downstream (z decreasing) with the outside on the left: normals point outward.
			const double T = static_cast<double>(I) / N;
			const double Rr = 1.0 + 1.4 * std::sqrt(T) - 0.9 * T * T * T; // swells, then necks to a tail
			P.push_back({std::fmax(0.02, Rr), -T, static_cast<float>(T), 1.0f});
		}
		Section S = HM::Revolve("Plume", Plume, P, Segments, 0.0, TwoPi, bRightHanded);
		ToAxisX(S);
		for (Vertex& V : S.Vertices) { V.U1 = -V.Px; V.A = 1.0f; } // U1 = distance downstream (0..1)
		return S;
	}

	// --- Flaps --------------------------------------------------------------------------------------

	/** Flap I (0, 1 fore left/right; 2, 3 aft): chord, span (area / chord). */
	inline void FlapSize(const FlapSpec& F, int I, double& OutChord, double& OutSpan)
	{
		OutChord = I < 2 ? F.ForeLength : F.AftLength;
		const double Area = I < 2 ? F.ForeArea : F.AftArea;
		OutSpan = OutChord > 0.0 ? Area / OutChord : 0.0;
	}

	/** A flap in its hinge frame: hinge line along X through the origin, span along +Y. */
	inline Section FlapPlate(const FlapSpec& F, int I, bool bRightHanded)
	{
		double Chord = 0.0, Span = 0.0;
		FlapSize(F, I, Chord, Span);
		Section S = HM::RoundedBox("Flap", Flap, 0.5 * Chord, 0.5 * Span, 0.07, 8.0, 18, bRightHanded);
		Transform(S, DQuat(), {0.0, 0.5 * Span + 0.02, 0.0});
		// Tiles on the windward face (-Z when deployed straight out), bare edge band elsewhere.
		// UV1 = (chord, span) in metres: the hull material draws plates in these.
		for (Vertex& V : S.Vertices)
		{
			V.A = V.Nz < -0.5f ? 1.0f : 0.0f;
			V.V1 = V.Py;
		}
		PlateTangents(S, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0});
		return S;
	}

	/** Fold angle of a flap from its exposure: 1 = straight out, MinExposure = folded 75° up. */
	inline double FlapFoldAngle(const FlapSpec& F, double Exposure)
	{
		const double E = Clamp((Exposure - F.MinExposure) / (1.0 - F.MinExposure), 0.0, 1.0);
		return (1.0 - E) * 75.0 * DegToRad;
	}

	/** Pivot and rotation of flap I (vehicle coordinates) at an exposure. */
	inline void FlapPlacement(const RocketSpec& S, int I, double Exposure, DVec3& OutPivot, DQuat& OutRot)
	{
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		const FlapSpec& F = S.Flaps;
		const double X = I < 2 ? F.ForeX : F.AftX;
		const double Side = (I % 2 == 0) ? -1.0 : 1.0; // even = left (-Y), odd = right (+Y)
		const double Phi = FlapFoldAngle(F, Exposure);
		const DVec3 SpanDir{0.0, Side * std::cos(Phi), std::sin(Phi)};
		const DVec3 Chord{1.0, 0.0, 0.0};
		OutRot = BasisToQuat(Chord, SpanDir, Cross(Chord, SpanDir));
		OutPivot = {X, Side * ShipRadiusAt(Sh, X), 0.0};
	}

	// --- Parts baked into the stages ----------------------------------------------------------------

	/** A leg strut from Attach along Dir for Length, with a foot pad (vehicle coordinates). */
	inline Section LegStrut(const DVec3& Attach, const DVec3& Dir, double Length, double Radius, int Segments, bool bRightHanded)
	{
		Section S = HM::Cylinder("Leg", Leg, Radius, Length, 0.3 * Radius, Segments, bRightHanded);
		ToAxisX(S); // the strut now runs down -X from the origin
		const DVec3 D = Dir.Normalized();
		const DVec3 Down{-1.0, 0.0, 0.0};
		const DVec3 Axis = Cross(Down, D);
		const double SinA = Axis.Length();
		const double Ang = std::atan2(SinA, Dot(Down, D));
		const DQuat Q = SinA > 1e-9 ? DQuat::FromAxisAngle(Axis / SinA, Ang) : (Ang > 1.0 ? DQuat::FromAxisAngle({0.0, 0.0, 1.0}, Pi) : DQuat());
		Transform(S, Q, Attach);
		// The pad lies flat (its axis along the vehicle's), whatever the strut's splay, so its sole is
		// the contact foot.
		Section Pad = HM::Cylinder("Pad", Leg, 3.2 * Radius, 0.08, 0.03, Segments, bRightHanded);
		Transform(Pad, DQuat(), {0.0, 0.0, 0.08}); // sole at z = 0
		ToAxisX(Pad);
		Transform(Pad, DQuat(), Attach + D * Length);
		Append(S, Pad);
		SetChannel(S, &Vertex::A, 0.0f);
		return S;
	}

	/** A booster fin (a thin rounded slab) on the radial direction Dir (unit, in the YZ plane). */
	inline Section FinSlab(const StageSpec& B, const DVec3& Dir, bool bRightHanded)
	{
		Section S = HM::RoundedBox("Fin", Fin, 0.5 * B.FinRootLength, 0.5 * (B.FinSpan + 0.1), 0.06, 6.0, 20, bRightHanded);
		const DVec3 Radial = Dir.Normalized();
		const DVec3 X{1.0, 0.0, 0.0};
		const DQuat Q = BasisToQuat(X, Radial, Cross(X, Radial));
		Transform(S, Q, DVec3{B.FinX, 0.0, 0.0} + Radial * (B.Radius + 0.5 * (B.FinSpan + 0.1) - 0.1));
		PlateTangents(S, Radial, X);
		SetChannel(S, &Vertex::A, 0.0f);
		return S;
	}

	/** The cabin windows' centres (vehicle x, angle around +X measured from +Y toward +Z). */
	constexpr int NumCabinWindows = 5;
	constexpr double CabinWindowHalfAlong = 0.28;  // m along the hull (tall enough to see out at the rest head pitch)
	constexpr double CabinWindowHalfAround = 0.22; // m around it
	inline double CabinWindowAngle(int I) { return 0.5 * Pi + static_cast<double>(I - 2) * 15.0 * DegToRad; }

	/** Cabin windows on the dorsal side at the cabin, set on the hull's slope (5 small ports). */
	inline Section CabinWindows(const RocketSpec& S, bool bRightHanded)
	{
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		Section Out;
		Out.Name = "Glass";
		Out.Id = Glass;
		const double X = S.CabinX;
		const double Rr = ShipRadiusAt(Sh, X);
		double Nx = 0.0, Nr = 1.0;
		ShipSlopeAt(Sh, X, Nx, Nr);
		for (int I = 0; I < NumCabinWindows; ++I)
		{
			const double Theta = CabinWindowAngle(I); // around +X, from +Y toward +Z
			const DVec3 Radial{0.0, std::cos(Theta), std::sin(Theta)};
			const DVec3 N = (DVec3{Nx, 0.0, 0.0} + Radial * Nr).Normalized();
			const DVec3 Around = Cross(DVec3{1.0, 0.0, 0.0}, Radial).Normalized();
			const DVec3 Up = Cross(Around, N).Normalized(); // along the hull (Up x Around = N: right-handed)
			Section W = HM::RoundedBox("Window", Glass, CabinWindowHalfAlong, CabinWindowHalfAround, 0.03, 5.0, 10, bRightHanded);
			// Window local X = along the hull, Y = around, Z = out of the hull.
			Transform(W, BasisToQuat(Up, Around, N), DVec3{X, 0.0, 0.0} + Radial * Rr + N * 0.005);
			Append(Out, W);
		}
		SetChannel(Out, &Vertex::A, 0.0f);
		return Out;
	}

	/** Cabin extent along x (from the floor bulkhead to the ceiling) and the lining's inset. */
	constexpr double CabinBelow = 1.4, CabinAbove = 1.2, CabinInset = 0.06;

	/**
	 * The cabin lining: the inside of the hull between the floor and ceiling bulkheads, facing the
	 * axis, with a hole where each window is (the hull itself is single-sided, so from inside the
	 * holes look out through the glass). Floor and ceiling discs face into the cabin.
	 */
	inline Section CabinShell(const RocketSpec& S, bool bRightHanded)
	{
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		Section Out;
		Out.Name = "Cabin";
		Out.Id = Cabin;
		const double X0 = S.CabinX - CabinBelow, X1 = S.CabinX + CabinAbove;
		const int NA = 96;
		const int NX = static_cast<int>(std::ceil((X1 - X0) / 0.04));
		auto Radius = [&Sh](double X) { return std::fmax(0.05, ShipRadiusAt(Sh, X) - CabinInset); };
		auto InWindow = [&S, &Sh](double X, double Theta)
		{
			if (std::fabs(X - S.CabinX) >= CabinWindowHalfAlong) { return false; }
			const double Rr = ShipRadiusAt(Sh, S.CabinX);
			for (int I = 0; I < NumCabinWindows; ++I)
			{
				double D = Theta - CabinWindowAngle(I);
				while (D > Pi) { D -= TwoPi; }
				while (D < -Pi) { D += TwoPi; }
				if (std::fabs(D) * Rr < CabinWindowHalfAround) { return true; }
			}
			return false;
		};
		auto Push = [&Out](const DVec3& P, const DVec3& N, const DVec3& T, double U, double V, float Cavity)
		{
			Vertex Vx;
			Vx.Px = static_cast<float>(P.X); Vx.Py = static_cast<float>(P.Y); Vx.Pz = static_cast<float>(P.Z);
			Vx.Nx = static_cast<float>(N.X); Vx.Ny = static_cast<float>(N.Y); Vx.Nz = static_cast<float>(N.Z);
			Vx.Tx = static_cast<float>(T.X); Vx.Ty = static_cast<float>(T.Y); Vx.Tz = static_cast<float>(T.Z);
			Vx.U0 = static_cast<float>(U); Vx.V0 = static_cast<float>(V);
			Vx.U1 = static_cast<float>(P.X);
			Vx.V1 = static_cast<float>(std::sqrt(P.Y * P.Y + P.Z * P.Z));
			Vx.R = 0.0f; Vx.G = Cavity; Vx.B = static_cast<float>(Cabin) / 8.0f; Vx.A = 0.0f;
			Out.Vertices.push_back(Vx);
			return static_cast<int32_t>(Out.Vertices.size() - 1);
		};
		// Emit a triangle whose front faces along N (right-handed: (b-a)x(c-a) = +N).
		auto Tri = [&Out, bRightHanded](int32_t A, int32_t B, int32_t C, const DVec3& N)
		{
			const DVec3 Pa = PosOf(Out.Vertices[static_cast<size_t>(A)]);
			const DVec3 Pb = PosOf(Out.Vertices[static_cast<size_t>(B)]);
			const DVec3 Pc = PosOf(Out.Vertices[static_cast<size_t>(C)]);
			const bool bAlong = Dot(Cross(Pb - Pa, Pc - Pa), N) >= 0.0;
			if (bAlong == bRightHanded) { Out.Triangles.insert(Out.Triangles.end(), {A, B, C}); }
			else { Out.Triangles.insert(Out.Triangles.end(), {A, C, B}); }
		};
		// Lining: a grid in (x, angle) with its own vertices per quad (flat, cheap: ~6k triangles).
		for (int I = 0; I < NX; ++I)
		{
			const double Xa = X0 + (X1 - X0) * I / NX, Xb = X0 + (X1 - X0) * (I + 1) / NX;
			for (int J = 0; J < NA; ++J)
			{
				const double Ta = TwoPi * J / NA, Tb = TwoPi * (J + 1) / NA;
				if (InWindow(0.5 * (Xa + Xb), 0.5 * (Ta + Tb))) { continue; }
				const double Xm = 0.5 * (Xa + Xb);
				double Nx = 0.0, Nr = 1.0;
				ShipSlopeAt(Sh, Xm, Nx, Nr);
				const double Tm = 0.5 * (Ta + Tb);
				const DVec3 Inward = -(DVec3{Nx, 0.0, 0.0} + DVec3{0.0, std::cos(Tm), std::sin(Tm)} * Nr).Normalized();
				const DVec3 Tangent{0.0, -std::sin(Tm), std::cos(Tm)};
				auto P = [&Radius](double X, double T) { const double R = Radius(X); return DVec3{X, R * std::cos(T), R * std::sin(T)}; };
				const int32_t A = Push(P(Xa, Ta), Inward, Tangent, Ta / TwoPi, Xa, 0.8f);
				const int32_t B = Push(P(Xb, Ta), Inward, Tangent, Ta / TwoPi, Xb, 0.8f);
				const int32_t C = Push(P(Xa, Tb), Inward, Tangent, Tb / TwoPi, Xa, 0.8f);
				const int32_t D = Push(P(Xb, Tb), Inward, Tangent, Tb / TwoPi, Xb, 0.8f);
				Tri(A, B, C, Inward);
				Tri(B, D, C, Inward);
			}
		}
		// Floor (faces +X, up into the cabin) and ceiling (faces -X).
		for (int K = 0; K < 2; ++K)
		{
			const double X = K == 0 ? X0 : X1;
			const DVec3 N{K == 0 ? 1.0 : -1.0, 0.0, 0.0};
			const double R = Radius(X);
			const int32_t Centre = Push(DVec3{X, 0.0, 0.0}, N, DVec3{0.0, 1.0, 0.0}, 0.5, 0.5, 0.6f);
			for (int J = 0; J < NA; ++J)
			{
				const double Ta = TwoPi * J / NA, Tb = TwoPi * (J + 1) / NA;
				const int32_t A = Push(DVec3{X, R * std::cos(Ta), R * std::sin(Ta)}, N, DVec3{0.0, 1.0, 0.0}, 0.5 + 0.5 * std::cos(Ta), 0.5 + 0.5 * std::sin(Ta), 0.6f);
				const int32_t B = Push(DVec3{X, R * std::cos(Tb), R * std::sin(Tb)}, N, DVec3{0.0, 1.0, 0.0}, 0.5 + 0.5 * std::cos(Tb), 0.5 + 0.5 * std::sin(Tb), 0.6f);
				Tri(Centre, A, B, N);
			}
		}
		return Out;
	}

	/** Everything the renderer needs, in the frames listed in the header comment. */
	struct RocketMeshSet
	{
		// Static, in vehicle coordinates (one section per material slot).
		Section ShipHull, ShipGlass, ShipLegs, ShipCabin;
		Section BoosterHull, BoosterFins, BoosterFeet;
		// Moving parts in their pivot frames.
		Section ShipEngine, BoosterEngine, Plume;
		Section Flaps[NumFlaps];
		std::vector<DVec3> ShipEngineMounts, BoosterEngineMounts;
	};

	inline RocketMeshSet BuildRocketMeshes(const RocketSpec& S, int Segments = 128, bool bRightHanded = true)
	{
		RocketMeshSet M;
		const int ShipI = S.ShipIndex();
		const StageSpec& Sh = S.Stages[ShipI];
		const StageSpec& B = S.Stages[0];

		M.ShipHull = HM::Revolve("ShipHull", ShipHull, ShipHullProfile(Sh), Segments, 0.0, TwoPi, bRightHanded);
		ToAxisX(M.ShipHull);
		StackUv1(M.ShipHull);
		ShipTileMask(Sh, M.ShipHull);
		M.ShipGlass = CabinWindows(S, bRightHanded);
		M.ShipCabin = CabinShell(S, bRightHanded);
		M.ShipLegs.Name = "ShipLegs";
		M.ShipLegs.Id = Leg;
		for (int I = 0; I < Sh.NumContacts; ++I)
		{
			const ContactSpec& C = Sh.Contacts[I];
			if (C.Kind == ContactKind::Gear)
			{
				Append(M.ShipLegs, LegStrut(C.Attach, C.Dir, C.Length, 0.075, 24, bRightHanded));
			}
		}
		StackUv1(M.ShipLegs);

		if (ShipI > 0)
		{
			M.BoosterHull = HM::Revolve("BoosterHull", BoosterHull, BoosterHullProfile(B), Segments, 0.0, TwoPi, bRightHanded);
			ToAxisX(M.BoosterHull);
			StackUv1(M.BoosterHull);
			SetChannel(M.BoosterHull, &Vertex::A, 0.0f);
			M.BoosterFins.Name = "BoosterFins";
			M.BoosterFins.Id = Fin;
			M.BoosterFeet.Name = "BoosterFeet";
			M.BoosterFeet.Id = Leg;
			const DVec3 Dirs[4] = {{0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}};
			for (int I = 0; I < B.NumFins && I < 4; ++I) { Append(M.BoosterFins, FinSlab(B, Dirs[I], bRightHanded)); }
			StackUv1(M.BoosterFins);
			for (int I = 0; I < B.NumContacts; ++I)
			{
				const ContactSpec& C = B.Contacts[I];
				if (C.Kind == ContactKind::Gear)
				{
					Append(M.BoosterFeet, LegStrut(C.Attach, C.Dir, C.Length, 0.09, 24, bRightHanded));
				}
			}
			StackUv1(M.BoosterFeet);
			M.BoosterEngine = EngineBell(B.Engine, Segments / 2, bRightHanded);
			M.BoosterEngineMounts = EngineMounts(B);
		}
		M.ShipEngine = EngineBell(Sh.Engine, Segments / 2, bRightHanded);
		M.ShipEngineMounts = EngineMounts(Sh);
		M.Plume = PlumeCone(Segments / 2, bRightHanded);
		for (int I = 0; I < NumFlaps; ++I) { M.Flaps[I] = FlapPlate(S.Flaps, I, bRightHanded); }
		return M;
	}
} // namespace AV::Rocket::Mesh
