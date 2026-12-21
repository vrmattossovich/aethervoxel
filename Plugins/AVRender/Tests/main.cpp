// Copyright AetherVoxel. All rights reserved.
//
// Tests for AVRender's pure layer (water surfaces, weather model). Built by CI without Unreal.

#include "Pure/AVWaterMesh.h"
#include "Pure/AVWeatherModel.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace
{
	int GFailures = 0;
	int GChecks = 0;

	void Check(bool bOk, const std::string& What)
	{
		++GChecks;
		if (!bOk)
		{
			++GFailures;
			std::printf("  FAIL: %s\n", What.c_str());
		}
	}

	using AV::DVec3;
	using namespace AV::Render;

	DVec3 Vertex(const SphereCapMesh& M, size_t I)
	{
		return DVec3{M.Positions[3 * I], M.Positions[3 * I + 1], M.Positions[3 * I + 2]} + M.Origin;
	}

	void CapIsOnSphereAndWoundOutward(const SphereCapParams& P, const char* Name)
	{
		SphereCapMesh M;
		BuildSphereCap(P, M);
		const size_t NV = static_cast<size_t>(M.NumVertices());
		Check(NV == static_cast<size_t>(1 + P.Rings * P.Segments), std::string(Name) + ": vertex count");
		double WorstRadial = 0.0;
		for (size_t I = 0; I < NV; ++I)
		{
			const double Err = std::fabs(Vertex(M, I).Length() - P.Radius);
			WorstRadial = Err > WorstRadial ? Err : WorstRadial;
			const DVec3 N{M.Normals[3 * I], M.Normals[3 * I + 1], M.Normals[3 * I + 2]};
			if (std::fabs(N.Length() - 1.0) > 1e-5)
			{
				Check(false, std::string(Name) + ": unit normals");
				break;
			}
		}
		// Float positions relative to the cap centre: error scales with the cap size, not the radius.
		const double Tol = 1e-6 * (P.Extent > 1.0 ? P.Extent : 1.0) + 1e-4;
		Check(WorstRadial < Tol, std::string(Name) + ": vertices on the sphere (worst " + std::to_string(WorstRadial) + " m)");

		bool bIndicesOk = M.Indices.size() % 3 == 0;
		int Inward = 0;
		for (size_t T = 0; bIndicesOk && T < M.Indices.size(); T += 3)
		{
			const uint32_t A = M.Indices[T], B = M.Indices[T + 1], C = M.Indices[T + 2];
			if (A >= NV || B >= NV || C >= NV)
			{
				bIndicesOk = false;
				break;
			}
			const DVec3 Pa = Vertex(M, A), Pb = Vertex(M, B), Pc = Vertex(M, C);
			const DVec3 Face = AV::Cross(Pb - Pa, Pc - Pa);
			if (AV::Dot(Face, (Pa + Pb + Pc)) <= 0.0)
			{
				++Inward;
			}
		}
		Check(bIndicesOk, std::string(Name) + ": indices in range");
		Check(Inward == 0, std::string(Name) + ": every triangle counter-clockwise seen from outside (" + std::to_string(Inward) + " inward)");

		// The last ring reaches the requested extent (angle capped below the antipode).
		const double LastArc = RingArc(P, P.Rings);
		Check(std::fabs(LastArc - P.Extent) < 1e-6 * P.Extent, std::string(Name) + ": last ring at Extent");
		bool bMonotonic = true;
		for (int32_t R = 2; R <= P.Rings; ++R)
		{
			bMonotonic = bMonotonic && RingArc(P, R) > RingArc(P, R - 1);
		}
		Check(bMonotonic, std::string(Name) + ": ring arcs grow");
		Check(std::fabs(RingArc(P, 1) - P.InnerSpacing) < 1e-9 * P.InnerSpacing + 1e-12, std::string(Name) + ": first ring at InnerSpacing");
	}

	void OceanCoversHorizon()
	{
		const double R = 500000.0;
		const double Alts[] = {1.8, 50.0, 2000.0, 40000.0, 400000.0};
		for (double Alt : Alts)
		{
			const DVec3 Cam = DVec3{0.3, -0.5, 0.81}.Normalized() * (R + Alt);
			const SphereCapParams P = OceanParams(Cam, R);
			Check(std::fabs(P.Centre.Length() - 1.0) < 1e-12, "ocean: centre is a unit direction");
			Check(AV::Dot(P.Centre, Cam.Normalized()) > 1.0 - 1e-12, "ocean: cap under the camera");
			const double Horizon = HorizonDistance(R, Alt);
			const double Quarter = 1.5707963267948966 * R;
			Check(P.Extent >= (Horizon < Quarter ? Horizon : Quarter) - 1e-6, "ocean: reaches the horizon at alt " + std::to_string(Alt));
			Check(P.InnerSpacing >= 1.0 && P.InnerSpacing <= 20000.0, "ocean: inner spacing clamped");
			// Sag between the two outermost rings stays under 2 m near the ground (no shore gaps).
			if (Alt < 100.0)
			{
				const double Gap = RingArc(P, P.Rings) - RingArc(P, P.Rings - 1);
				Check(Gap * Gap / (8.0 * R) < 2.0, "ocean: chord sag small near the ground");
			}
			CapIsOnSphereAndWoundOutward(P, ("ocean alt " + std::to_string(static_cast<int>(Alt))).c_str());
		}
		// Submerged camera (swimming): still a valid cap.
		const SphereCapParams Under = OceanParams(DVec3{0, 0, R - 3.0}, R);
		Check(Under.InnerSpacing >= 1.0 && Under.Extent > 1000.0, "ocean: valid from under water");
	}

	void LakeCap()
	{
		SphereCapParams P;
		P.Centre = DVec3{-0.2, 0.9, 0.3};
		P.Radius = 500123.5;
		P.Extent = 650.0 * 1.12;
		P.InnerSpacing = 650.0 / 24.0;
		P.Rings = 24;
		P.Segments = 48;
		CapIsOnSphereAndWoundOutward(P, "lake");
	}

	void PolarCentre()
	{
		// Tangent basis must not degenerate at the poles.
		for (double Z : {1.0, -1.0})
		{
			DVec3 T1, T2;
			TangentBasis(DVec3{0, 0, Z}, T1, T2);
			Check(std::fabs(T1.Length() - 1.0) < 1e-12 && std::fabs(T2.Length() - 1.0) < 1e-12, "basis: unit at pole");
			Check(AV::Dot(AV::Cross(T1, T2), DVec3{0, 0, Z}) > 1.0 - 1e-12, "basis: T1 x T2 = N at pole");
		}
		SphereCapParams P;
		P.Centre = DVec3{0, 0, -1};
		P.Radius = 150000.0;
		P.Extent = 5000.0;
		P.Rings = 16;
		P.Segments = 24;
		CapIsOnSphereAndWoundOutward(P, "south pole cap");
	}

	// --- Weather ---------------------------------------------------------------------------------

	namespace W = AV::Render::Weather;

	DVec3 RandomDir(uint64_t& S)
	{
		for (;;)
		{
			S = AV::Mix64(S);
			const double X = AV::HashToUnit(S) * 2.0 - 1.0;
			S = AV::Mix64(S);
			const double Y = AV::HashToUnit(S) * 2.0 - 1.0;
			S = AV::Mix64(S);
			const double Z = AV::HashToUnit(S) * 2.0 - 1.0;
			const DVec3 D{X, Y, Z};
			const double L = D.Length();
			if (L > 0.1 && L < 1.0)
			{
				return D / L;
			}
		}
	}

	void AtlasMapping()
	{
		W::Atlas A;
		A.FaceSize = 32;
		Check(A.Width() == 102 && A.Height() == 68, "atlas: size with gutters");
		// Every interior texel's direction maps back to the centre of the same texel.
		double Worst = 0.0;
		for (int Y = 0; Y < A.Height(); ++Y)
		{
			for (int X = 0; X < A.Width(); ++X)
			{
				const int LX = X % A.Stride(), LY = Y % A.Stride();
				if (LX == 0 || LY == 0 || LX == A.Stride() - 1 || LY == A.Stride() - 1)
				{
					continue;
				}
				double TX = 0.0, TY = 0.0;
				A.DirectionToTexel(A.TexelDirection(X, Y), TX, TY);
				Worst = std::fmax(Worst, std::fmax(std::fabs(TX - (X + 0.5)), std::fabs(TY - (Y + 0.5))));
			}
		}
		Check(Worst < 1e-9, "atlas: texel -> direction -> texel round trip (worst " + std::to_string(Worst) + ")");

		// Gutter texels point just past the face edge: their direction lands on the neighbouring face
		// within one texel of its border, so bilinear filtering across faces is continuous.
		bool bGutterOk = true;
		for (int Y = 0; Y < A.Height() && bGutterOk; ++Y)
		{
			for (int X = 0; X < A.Width(); ++X)
			{
				const int LX = X % A.Stride(), LY = Y % A.Stride();
				const bool bGutter = LX == 0 || LY == 0 || LX == A.Stride() - 1 || LY == A.Stride() - 1;
				const bool bCorner = (LX == 0 || LX == A.Stride() - 1) && (LY == 0 || LY == A.Stride() - 1);
				if (!bGutter || bCorner)
				{
					continue;
				}
				int OwnFace = 0, F = 0;
				const DVec3 D = A.TexelDirection(X, Y, &OwnFace);
				double Wc = 0.0, Vc = 0.0;
				W::DirectionToFace(D, F, Wc, Vc);
				const double Edge = 1.0 - 2.0 / A.FaceSize;
				if (F == OwnFace || (std::fabs(Wc) < Edge && std::fabs(Vc) < Edge))
				{
					bGutterOk = false;
					break;
				}
			}
		}
		Check(bGutterOk, "atlas: gutters continue onto the neighbouring faces");

		// Equal-angle warp keeps texel areas within 1.5x across a face.
		const DVec3 C0 = W::FaceToDirection(0, 0.0, 0.0), C1 = W::FaceToDirection(0, 2.0 / 32, 0.0);
		const DVec3 E0 = W::FaceToDirection(0, 1.0 - 2.0 / 32, 0.0), E1 = W::FaceToDirection(0, 1.0, 0.0);
		const double Ratio = std::acos(AV::Dot(C0, C1)) / std::acos(AV::Dot(E0, E1));
		Check(Ratio > 0.67 && Ratio < 1.5, "atlas: equal-angle texel size ratio " + std::to_string(Ratio));
	}

	W::WorldParams TemperateParams()
	{
		W::WorldParams P;
		P.Seed = 0xAE7E4;
		P.Radius = 500000.0;
		P.Coverage = 0.55;
		P.Precipitation = 1.0;
		P.Storminess = 0.45;
		P.WindSpeed = 14.0;
		return P;
	}

	W::Climate ClimateOf(const DVec3& D)
	{
		W::Climate C;
		const double Lat = W::Latitude(D);
		C.TemperatureC = 30.0 * std::cos(Lat) * std::cos(Lat) - 12.0;
		C.Moisture = 0.35 + 0.3 * std::sin(D.X * 3.0 + D.Y * 2.0);
		C.bWater = std::sin(D.X * 5.0 + D.Z * 4.0) > 0.4;
		return C;
	}

	void WeatherDeterminismAndRange()
	{
		const W::WorldParams P = TemperateParams();
		uint64_t S = 7;
		bool bSame = true, bRange = true;
		double CoverSum = 0.0, RainArea = 0.0, StormArea = 0.0;
		const int N = 4000;
		for (int I = 0; I < N; ++I)
		{
			const DVec3 D = RandomDir(S);
			const W::Climate C = ClimateOf(D);
			const W::Cell A = W::Evaluate(P, D, C, 123456.0);
			const W::Cell B = W::Evaluate(P, D, C, 123456.0);
			bSame = bSame && A.Coverage == B.Coverage && A.Precipitation == B.Precipitation && A.WindEast == B.WindEast;
			for (double V : {A.Coverage, A.Convection, A.Precipitation, A.Dust, A.Storm})
			{
				bRange = bRange && V >= 0.0 && V <= 1.0;
			}
			CoverSum += A.Coverage;
			RainArea += A.Precipitation > 0.1 ? 1.0 : 0.0;
			StormArea += A.Storm > 0.3 ? 1.0 : 0.0;
		}
		Check(bSame, "weather: deterministic");
		Check(bRange, "weather: every channel in [0, 1]");
		const double Mean = CoverSum / N;
		Check(Mean > 0.3 && Mean < 0.65, "weather: mean cover near the archetype's (" + std::to_string(Mean) + ")");
		std::printf("  mean cover %.3f, rain area %.3f, storm area %.3f\n", Mean, RainArea / N, StormArea / N);
		Check(RainArea / N > 0.02 && RainArea / N < 0.2, "weather: it rains somewhere, mostly not (" + std::to_string(RainArea / N) + ")");
		Check(StormArea / N > 0.002 && StormArea / N < 0.2, "weather: storms are rare cells (" + std::to_string(StormArea / N) + ")");

		W::WorldParams Seeded = P;
		Seeded.Seed ^= 1;
		const DVec3 D{0.3, 0.5, 0.81};
		Check(W::Evaluate(Seeded, D.Normalized(), ClimateOf(D.Normalized()), 1000.0).Coverage !=
			W::Evaluate(P, D.Normalized(), ClimateOf(D.Normalized()), 1000.0).Coverage, "weather: seed matters");
	}

	void WeatherIsContinuousInTime()
	{
		const W::WorldParams P = TemperateParams();
		uint64_t S = 99;
		double Worst = 0.0;
		// One-minute steps, straddling an epoch boundary at 6 h.
		for (int I = 0; I < 400; ++I)
		{
			const DVec3 D = RandomDir(S);
			const W::Climate C = ClimateOf(D);
			for (double T : {6.0 * 3600.0 - 60.0, 6.0 * 3600.0, 9.0 * 3600.0, 100.0 * 86400.0})
			{
				const double A = W::Evaluate(P, D, C, T).Coverage;
				const double B = W::Evaluate(P, D, C, T + 60.0).Coverage;
				Worst = std::fmax(Worst, std::fabs(A - B));
			}
		}
		Check(Worst < 0.08, "weather: cover changes slowly minute to minute (worst " + std::to_string(Worst) + ")");

		// The field after a day differs from now (weather moves).
		S = 5;
		double Diff = 0.0;
		for (int I = 0; I < 400; ++I)
		{
			const DVec3 D = RandomDir(S);
			const W::Climate C = ClimateOf(D);
			Diff += std::fabs(W::Evaluate(P, D, C, 0.0).Coverage - W::Evaluate(P, D, C, 86400.0).Coverage);
		}
		Check(Diff / 400.0 > 0.05, "weather: the field evolves over a day");
	}

	void WeatherWorldPersonality()
	{
		W::WorldParams Dry = TemperateParams();
		Dry.Precipitation = 0.0;
		Dry.DustStorms = 0.0;
		W::WorldParams Airless = TemperateParams();
		Airless.bHasAtmosphere = false;
		W::WorldParams Dune = TemperateParams();
		Dune.Coverage = 0.1;
		Dune.Precipitation = 0.05;
		Dune.DustStorms = 0.7;
		Dune.WindSpeed = 22.0;
		uint64_t S = 3;
		bool bNoRain = true, bNoDust = true, bAirless = true;
		double DustArea = 0.0;
		for (int I = 0; I < 3000; ++I)
		{
			const DVec3 D = RandomDir(S);
			W::Climate C = ClimateOf(D);
			const W::Cell A = W::Evaluate(Dry, D, C, 5000.0);
			bNoRain = bNoRain && A.Precipitation == 0.0;
			bNoDust = bNoDust && A.Dust == 0.0;
			const W::Cell M = W::Evaluate(Airless, D, C, 5000.0);
			bAirless = bAirless && M.Coverage == 0.0 && M.WindEast == 0.0;
			C.Moisture = 0.08;
			C.bWater = false;
			C.TemperatureC = 30.0;
			DustArea += W::Evaluate(Dune, D, C, 5000.0).Dust > 0.3 ? 1.0 : 0.0;
		}
		Check(bNoRain, "weather: Precipitation 0 never rains");
		Check(bNoDust, "weather: DustStorms 0 never raises dust");
		Check(bAirless, "weather: airless bodies have no weather");
		Check(DustArea / 3000.0 > 0.02, "weather: a dusty desert world has dust storms (" + std::to_string(DustArea / 3000.0) + ")");

		W::Climate Cold;
		Cold.TemperatureC = -8.0;
		Check(W::Evaluate(TemperateParams(), DVec3{0, 0, 1}, Cold, 0.0).bSnow, "weather: snow below freezing");
	}

	void WindBandsAndIntegrators()
	{
		Check(W::ZonalWind(0.0, 10.0) < 0.0, "wind: easterly trades at the equator");
		Check(W::ZonalWind(45.0 * AV::Pi / 180.0, 10.0) > 0.0, "wind: westerlies at 45 deg");
		Check(std::fabs(W::ZonalWind(AV::Pi / 2.0, 10.0)) < 1e-9, "wind: calm at the pole");
		Check(std::isfinite(W::ZonalDriftRate(AV::Pi / 2.0, 10.0, 5e5)), "wind: drift finite at the pole");

		double Wet = 0.0;
		for (int I = 0; I < 600; ++I)
		{
			Wet = W::StepWetness(Wet, 1.0, 15.0, 1.0);
		}
		Check(Wet > 0.99, "wetness: ten minutes of heavy rain soaks the ground");
		const double Soaked = Wet;
		for (int I = 0; I < 600; ++I)
		{
			Wet = W::StepWetness(Wet, 0.0, 20.0, 1.0);
		}
		Check(Wet < Soaked && Wet > 0.0, "wetness: dries slowly after rain");
		for (int I = 0; I < 3600; ++I)
		{
			Wet = W::StepWetness(Wet, 0.0, 30.0, 1.0);
		}
		Check(Wet == 0.0, "wetness: dry after an hour of heat");

		double Snow = 0.0;
		for (int I = 0; I < 900; ++I)
		{
			Snow = W::StepSnow(Snow, 1.0, -5.0, 1.0);
		}
		Check(Snow > 0.99, "snow: covers in fifteen minutes of heavy snow");
		Check(W::StepSnow(Snow, 0.0, -5.0, 1000.0) == Snow, "snow: does not melt below freezing");
		Check(W::StepSnow(Snow, 0.0, 10.0, 600.0) < Snow, "snow: melts above freezing");

		Check(std::fabs(W::WrapPeriodic(-1.0, 51200.0) - 51199.0) < 1e-9, "wrap: negative offsets wrap up");
		W::Cell Clear;
		W::Cell Storm;
		Storm.Precipitation = 1.0;
		Check(W::Visibility(Clear) > 100000.0 && W::Visibility(Storm) < 10000.0, "visibility: clear vs heavy rain");
		Check(W::LightningRate(0.2) == 0.0 && W::LightningRate(1.0) > 0.3, "lightning: only in real storms");
	}

	DVec3 LatDir(double LatDeg, double LonDeg)
	{
		const double La = LatDeg * 3.14159265358979 / 180.0, Lo = LonDeg * 3.14159265358979 / 180.0;
		return {std::cos(La) * std::cos(Lo), std::cos(La) * std::sin(Lo), std::sin(La)};
	}

	void WindProfileAloft()
	{
		const W::WorldParams P = TemperateParams();
		W::Cell C;
		C.WindEast = 4.0;
		C.WindNorth = -2.0;
		const DVec3 D = LatDir(30.0, 10.0);
		const DVec3 At10 = W::MeanWind(P, D, C, false, 10.0);
		const DVec3 East = AV::Cross(DVec3{0, 0, 1}, D).Normalized();
		const DVec3 North = AV::Cross(D, East);
		const DVec3 Want = East * 4.0 + North * -2.0;
		Check((At10 - Want).LengthSquared() < 1e-18, "wind: 10 m equals the cell's surface wind");
		bool bMono = true, bTangent = true;
		double Prev = 0.0;
		for (double Z = 2.0; Z <= W::BoundaryLayerTop(P); Z *= 1.5)
		{
			const DVec3 V = W::MeanWind(P, D, C, false, Z);
			const double S = std::sqrt(V.LengthSquared());
			bMono = bMono && S >= Prev;
			bTangent = bTangent && std::fabs(AV::Dot(V, D)) < 1e-9;
			Prev = S;
		}
		Check(bMono, "wind: grows with height in the boundary layer");
		Check(bTangent, "wind: mean wind is horizontal");
		const double SeaRatio = std::sqrt(W::MeanWind(P, D, C, true, 2.0).LengthSquared() / W::MeanWind(P, D, C, false, 2.0).LengthSquared());
		Check(SeaRatio > 1.1, "wind: smoother sea surface keeps more wind near the water");
		// 30 degrees is in the westerlies: the jet at the tropopause blows east, well above the surface.
		const DVec3 Jet = W::MeanWind(P, D, C, false, P.CloudTop);
		Check(AV::Dot(Jet, East) > 20.0, "wind: westerly jet near the tropopause");
		const DVec3 High = W::MeanWind(P, D, C, false, P.CloudTop + 5.0 * P.ScaleHeight);
		Check(High.LengthSquared() < 0.05 * Jet.LengthSquared(), "wind: decays above the tropopause");
		// Continuous across the boundary-layer top and the tropopause.
		for (double H : {W::BoundaryLayerTop(P), P.CloudTop})
		{
			const DVec3 A = W::MeanWind(P, D, C, false, H - 0.01), B = W::MeanWind(P, D, C, false, H + 0.01);
			Check((A - B).LengthSquared() < 1e-3, "wind: continuous at layer boundaries");
		}
		// The equator gets easterlies aloft; a pole has a finite, defined wind.
		Check(AV::Dot(W::MeanWind(P, LatDir(0.0, 0.0), W::Cell(), false, P.CloudTop), DVec3{0, 1, 0}) < -5.0, "wind: equatorial easterlies aloft");
		const DVec3 Pole = W::MeanWind(P, DVec3{0, 0, 1}, C, false, 500.0);
		Check(std::isfinite(Pole.X) && std::isfinite(Pole.Y) && std::isfinite(Pole.Z), "wind: defined at the pole");
		W::WorldParams Airless = P;
		Airless.bHasAtmosphere = false;
		Check(W::WindAt(Airless, D * P.Radius, C, false, 100.0, 1.0, 50.0).Total().LengthSquared() == 0.0, "wind: none without an atmosphere");
	}

	void WindGustsAndStorms()
	{
		const W::WorldParams P = TemperateParams();
		W::Cell Calm;
		Calm.WindEast = 6.0;
		W::Cell Storm = Calm;
		Storm.Storm = 0.9;
		const DVec3 D = LatDir(20.0, 40.0);
		const DVec3 Base = D * (P.Radius + 200.0);
		const DVec3 East = AV::Cross(DVec3{0, 0, 1}, D).Normalized();
		auto Stats = [&](const W::Cell& C, double Gust, double& Std, double& MaxJump)
		{
			double Sum = 0.0, Sum2 = 0.0;
			MaxJump = 0.0;
			int N = 0;
			for (int I = 0; I < 2000; ++I)
			{
				const DVec3 Pos = Base + East * (double(I) * 37.0);
				const double T = 1.0e6 + double(I) * 3.1;
				const DVec3 G = W::WindAt(P, Pos, C, false, 200.0, Gust, T).Turbulence;
				const DVec3 G2 = W::WindAt(P, Pos, C, false, 200.0, Gust, T + 1.0 / 120.0).Turbulence;
				MaxJump = std::fmax(MaxJump, std::sqrt((G2 - G).LengthSquared()));
				const double X = AV::Dot(G, East);
				Sum += X;
				Sum2 += X * X;
				++N;
			}
			Std = std::sqrt(Sum2 / N - (Sum / N) * (Sum / N));
		};
		double CalmStd = 0.0, CalmJump = 0.0, StormStd = 0.0, StormJump = 0.0;
		Stats(Calm, 0.15, CalmStd, CalmJump);
		Stats(Storm, 0.8, StormStd, StormJump);
		const double Mean = std::sqrt(W::MeanWind(P, D, Calm, false, 200.0).LengthSquared());
		const double Sigma = (0.10 + 0.25 * 0.15) * Mean;
		std::printf("  gust std calm %.2f (sigma %.2f), storm %.2f m/s; max 1/120 s step %.3f / %.3f\n", CalmStd, Sigma, StormStd, CalmJump, StormJump);
		Check(CalmStd > 0.7 * Sigma && CalmStd < 1.4 * Sigma, "gusts: calm intensity near the design sigma");
		Check(StormStd > 2.0 * CalmStd, "gusts: storms are much gustier");
		Check(CalmJump < 0.1 && StormJump < 0.5, "gusts: continuous at the 120 Hz flight step");
		// Determinism (bitwise).
		const W::WindSample A = W::WindAt(P, Base, Storm, false, 200.0, 0.8, 12345.6);
		const W::WindSample B = W::WindAt(P, Base, Storm, false, 200.0, 0.8, 12345.6);
		Check(A.Total().X == B.Total().X && A.Total().Y == B.Total().Y && A.Total().Z == B.Total().Z, "gusts: deterministic");
		// Storm convection: both updrafts (in cloud) and downdrafts (below the base), bounded; calm air
		// has only weak vertical gusts, and none at the ground.
		double Up = 0.0, Down = 0.0, CalmVert = 0.0, GroundVert = 0.0;
		for (int I = 0; I < 3000; ++I)
		{
			const DVec3 Dir = LatDir(20.0 + double(I % 60) * 0.02, 40.0 + double(I / 60) * 0.02);
			const double InCloud = AV::Dot(W::WindAt(P, Dir * P.Radius, Storm, false, 4000.0, 0.8, 500.0).Turbulence, Dir);
			const double BelowBase = AV::Dot(W::WindAt(P, Dir * P.Radius, Storm, false, 800.0, 0.8, 500.0).Turbulence, Dir);
			Up = std::fmax(Up, InCloud);
			Down = std::fmin(Down, BelowBase);
			CalmVert = std::fmax(CalmVert, std::fabs(AV::Dot(W::WindAt(P, Dir * P.Radius, Calm, false, 800.0, 0.15, 500.0).Turbulence, Dir)));
			GroundVert = std::fmax(GroundVert, std::fabs(AV::Dot(W::WindAt(P, Dir * P.Radius, Storm, false, 0.0, 0.8, 500.0).Turbulence, Dir)));
		}
		std::printf("  storm updraft max %.1f, downdraft min %.1f, calm vertical %.2f, ground %.2f m/s\n", Up, Down, CalmVert, GroundVert);
		Check(Up > 5.0 && Up < 25.0, "storms: updraft cores in the cloud");
		Check(Down < -3.0 && Down > -20.0, "storms: downdrafts below the base");
		Check(CalmVert < 3.5, "gusts: calm air has weak vertical gusts (max of 3000)");
		Check(GroundVert < 1e-9, "gusts: no vertical wind at the ground");
	}

	void ForceZone()
	{
		W::WorldParams P = TemperateParams();
		const DVec3 D = LatDir(-35.0, 120.0);
		W::Climate C;
		const W::Cell Natural = W::Evaluate(P, D, C, 7.0e5);
		P.Force.Dir = D;
		P.Force.RadiusM = 20000.0;
		P.Force.Storm = 1.0;
		const W::Cell Forced = W::Evaluate(P, D, C, 7.0e5);
		Check(Forced.Storm == 1.0 && Forced.Coverage >= 0.99 && Forced.Precipitation >= 0.85, "force: storm brings full cover and rain (Kanpeki: cover stayed 0.20)");
		// Rain-shaft gate in M_AVClouds: smoothstep(0.08, 0.35, rain) * smoothstep(0.55, 0.75, cover).
		Check(Forced.Precipitation > 0.35 && Forced.Coverage > 0.75, "force: storm passes the rain-shaft gate");
		const DVec3 Far = (D + AV::Cross(DVec3{0, 0, 1}, D).Normalized() * (30000.0 / P.Radius)).Normalized();
		const W::Cell Outside = W::Evaluate(P, Far, C, 7.0e5);
		P.Force = W::WorldParams::ForceZone();
		const W::Cell OutsideNatural = W::Evaluate(P, Far, C, 7.0e5);
		Check(Outside.Coverage == OutsideNatural.Coverage && Outside.Storm == OutsideNatural.Storm, "force: no effect beyond the radius");
		Check(W::Evaluate(P, D, C, 7.0e5).Coverage == Natural.Coverage, "force: inactive zone changes nothing");
		P.Force.Dir = D;
		P.Force.Rain = 0.6;
		const W::Cell Rain = W::Evaluate(P, D, C, 7.0e5);
		Check(std::fabs(Rain.Precipitation - 0.6) < 1e-12 && Rain.Coverage >= 0.86, "force: rain sets rain and thick cover");
		double Wet = 1.0, Snow = 1.0;
		W::EstimateGround(W::Cell(), Wet, Snow);
		Check(Wet == 0.0 && Snow == 0.0, "ground: a dry place after a jump is dry (Kanpeki: wet 0.97 27 km from the storm)");
		W::EstimateGround(Rain, Wet, Snow);
		Check(Wet > 0.9 && Snow == 0.0, "ground: raining place is wet");
	}

	void AtlasFillSmoke()
	{
		W::Atlas A;
		A.FaceSize = 16;
		const W::WorldParams P = TemperateParams();
		std::vector<uint8_t> Px(size_t(A.Width()) * size_t(A.Height()) * 4u, 0);
		std::vector<W::Climate> Cl(size_t(A.Width()) * size_t(A.Height()));
		for (int Y = 0; Y < A.Height(); ++Y)
		{
			for (int X = 0; X < A.Width(); ++X)
			{
				Cl[size_t(Y) * size_t(A.Width()) + size_t(X)] = ClimateOf(A.TexelDirection(X, Y));
			}
		}
		W::FillAtlasRows(A, P, 3600.0, [&](int I) { return Cl[size_t(I)]; }, 0, A.Height(), Px.data());
		int Min = 255, Max = 0;
		for (size_t I = 0; I < Px.size(); I += 4)
		{
			Min = Px[I] < Min ? Px[I] : Min;
			Max = Px[I] > Max ? Px[I] : Max;
		}
		Check(Max - Min > 100, "atlas fill: cover varies across the planet");
	}

	/** Climate eras and disasters fold into the weather (AVCore Pure/AVHazards.h). */
	void HazardOverlay()
	{
		W::WorldParams P = TemperateParams();
		const DVec3 Vent = DVec3{1, 0.2, 0.3}.Normalized();
		W::Climate C;
		C.Moisture = 0.3;
		C.TemperatureC = 20.0;
		// No events, no era: exactly the old model.
		const W::Cell Plain = W::Evaluate(P, Vent, C, 5000.0);
		const W::Cell Nat = W::EvaluateNatural(P, Vent, C, 5000.0);
		Check(Plain.Coverage == Nat.Coverage && Plain.Dust == Nat.Dust && Plain.WindEast == Nat.WindEast, "hazards: no events leave the weather unchanged");

		AV::Hazard::Event E;
		E.Type = AV::Hazard::Kind::Eruption;
		E.Center = Vent;
		DVec3 East, North;
		AV::Hazard::LocalAxes(Vent, East, North);
		E.Heading = North;
		E.Start = 1000.0;
		E.Duration = 7200.0;
		E.Radius = 60000.0;
		E.Severity = 0.9;
		P.Hazards.push_back(E);
		const W::Cell Col = W::Evaluate(P, Vent, C, 4000.0);
		Check(Col.Ash > 0.7 && Col.Dust >= Col.Ash && Col.Convection > 0.8 && Col.Coverage > 0.8 && Col.Storm > 0.3,
			"hazards: an eruption column over the vent (ash, towering cloud, lightning)");
		Check(W::Evaluate(P, Vent, C, 500.0).Ash == 0.0, "hazards: nothing before the eruption");
		Check(W::Evaluate(P, DVec3{-1, 0, 0}, C, 4000.0).Ash == 0.0, "hazards: nothing on the far side of the world");
		W::Atlas A;
		A.FaceSize = 128;
		std::vector<uint8_t> Rgba(size_t(A.Width()) * size_t(A.Height()) * 4u);
		W::FillAtlasRows(A, P, 4000.0, [&](int) { return C; }, 0, A.Height(), Rgba.data());
		double X = 0.0, Y = 0.0;
		A.DirectionToTexel(Vent, X, Y);
		const size_t I = (size_t(Y) * size_t(A.Width()) + size_t(X)) * 4u;
		std::printf("  atlas at vent: cover %d conv %d precip %d dust %d\n", Rgba[I], Rgba[I + 1], Rgba[I + 2], Rgba[I + 3]);
		Check(Rgba[I + 3] > 150 && Rgba[I] > 200, "hazards: the clouds see the eruption (atlas dust and cover)");

		// An ice storm snows at any temperature and raises the wind.
		W::WorldParams Q = TemperateParams();
		AV::Hazard::Event S;
		S.Type = AV::Hazard::Kind::IceStorm;
		S.Center = Vent;
		S.Heading = North;
		S.Start = 0.0;
		S.Duration = 3600.0;
		S.Radius = 40000.0;
		S.Severity = 1.0;
		Q.Hazards.push_back(S);
		const W::Cell Calm = W::EvaluateNatural(Q, Vent, C, 1800.0);
		const W::Cell Bliz = W::Evaluate(Q, Vent, C, 1800.0);
		Check(Bliz.bSnow && Bliz.Precipitation > 0.7 && Bliz.Icing > 0.7, "hazards: ice storm snows and glazes");
		Check(std::hypot(Bliz.WindEast, Bliz.WindNorth) > 2.0 * std::hypot(Calm.WindEast, Calm.WindNorth), "hazards: ice storm gales");

		// A cold era turns rain to snow.
		W::WorldParams Cold = TemperateParams();
		W::Climate Mild;
		Mild.TemperatureC = 4.0;
		Mild.Moisture = 0.6;
		Check(!W::Evaluate(Cold, Vent, Mild, 0.0).bSnow, "era: +4 C is above freezing");
		Cold.TemperatureOffsetC = -8.0;
		Check(W::Evaluate(Cold, Vent, Mild, 0.0).bSnow, "era: a cold era brings snow");
	}
} // namespace

int main()
{
	const std::pair<const char*, std::function<void()>> Tests[] = {
		{"OceanCoversHorizon", OceanCoversHorizon},
		{"LakeCap", LakeCap},
		{"PolarCentre", PolarCentre},
		{"AtlasMapping", AtlasMapping},
		{"WeatherDeterminismAndRange", WeatherDeterminismAndRange},
		{"WeatherIsContinuousInTime", WeatherIsContinuousInTime},
		{"WeatherWorldPersonality", WeatherWorldPersonality},
		{"WindBandsAndIntegrators", WindBandsAndIntegrators},
		{"WindProfileAloft", WindProfileAloft},
		{"WindGustsAndStorms", WindGustsAndStorms},
		{"ForceZone", ForceZone},
		{"AtlasFillSmoke", AtlasFillSmoke},
		{"HazardOverlay", HazardOverlay},
	};
	for (const auto& T : Tests)
	{
		const int Before = GFailures;
		T.second();
		std::printf("%s %s\n", GFailures == Before ? "PASS" : "FAIL", T.first);
	}
	std::printf("%d checks, %d failures\n", GChecks, GFailures);
	return GFailures == 0 ? 0 : 1;
}
