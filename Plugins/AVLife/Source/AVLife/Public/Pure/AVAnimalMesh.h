// Copyright AetherVoxel. All rights reserved.
//
// AVAnimalMesh.h — fish, sharks, manta rays, sea turtles and jellyfish, generated from anatomy.
//
// Every animal is one closed body lofted through measured outlines (back, belly and half-width
// along the length) plus solid foil fins. Colour patterns are painted per vertex from the body
// coordinates; the material adds scales, gill slits, wet gloss and the swimming motion.
// Body length is 1 (the bell for jellyfish, the wingspan for rays), centred on the origin.

#pragma once

#include "Pure/AVSeaMesh.h"

#include <functional>

namespace AV::Life
{
	/** Outline of a body at S (0 = snout, 1 = tail root), as fractions of the body length. */
	struct OutlineKey
	{
		float S, Top, Bottom, Half;
	};

	enum class Tail : uint8_t
	{
		Forked,  // two swept lobes (sardine, tuna)
		Fan,     // rounded paddle (reef fish)
		Shark,   // upper lobe longer than the lower
	};

	enum class Pattern : uint8_t
	{
		Plain,       // countershaded: Back over Belly
		Bars,        // vertical dark bars (Accent) over Back/Belly
		Bands,       // white bands edged in black on Back (clownfish)
		Tang,        // solid Back with a dark sweep along the flank and a yellow tail
		Stripe,      // one stripe along the flank
		Mottled,     // blotches of Accent
		Spots,       // rows of pale spots (whale shark)
		Butterfly,   // yellow rear, white front, dark eye band
		Rainbow,     // parrotfish: blue-green shading to pink
	};

	struct FishShape
	{
		std::vector<OutlineKey> Outline;
		float BodyShare = 0.82f;  // body without the tail fin
		float Square = 1.0f;      // section exponent: 1 ellipse, < 1 boxier
		Tail TailKind = Tail::Forked;
		float TailHeight = 0.26f, TailFork = 0.55f, UpperLobe = 1.0f;
		// Ribbon fins along the back and the anus: start, end, height, sweep.
		float DorsalA = 0.32f, DorsalB = 0.72f, DorsalH = 0.09f, DorsalPeak = 0.25f;
		float AnalA = 0.62f, AnalB = 0.85f, AnalH = 0.06f;
		float PectoralS = 0.27f, PectoralLen = 0.14f, PectoralChord = 0.06f, PectoralDrop = 0.35f, PectoralSweep = 0.6f;
		float PelvicLen = 0.07f;
		bool bShark = false;       // triangular foils instead of ribbon fins, second dorsal
		float Hammer = 0.0f;       // half-width of a hammerhead's head
		float Filament = 0.0f;     // moorish idol's trailing dorsal streamer
		float EyeS = 0.085f, EyeH = 0.25f, EyeR = 0.018f;
		Pattern Paint = Pattern::Plain;
		Vec3 Back{0.1f, 0.15f, 0.2f}, Belly{0.7f, 0.72f, 0.72f}, Accent{0.02f, 0.02f, 0.02f}, Fin{0.2f, 0.2f, 0.2f};
		float ShadeAt = 0.0f, ShadeSoft = 0.35f; // height (-1..1) where back turns into belly
	};

	namespace Detail
	{
		/** Catmull-Rom through the outline keys, clamped to stay positive. */
		inline OutlineKey SampleOutline(const std::vector<OutlineKey>& K, float S)
		{
			const size_t N = K.size();
			size_t I = 0;
			while (I + 2 < N && S > K[I + 1].S)
			{
				++I;
			}
			const OutlineKey& B = K[I];
			const OutlineKey& C = K[I + 1];
			const OutlineKey& A = I > 0 ? K[I - 1] : B;
			const OutlineKey& D = I + 2 < N ? K[I + 2] : C;
			const float H = C.S - B.S;
			const float T = Saturate((S - B.S) / H);
			auto Cubic = [&](float Pa, float Pb, float Pc, float Pd)
			{
				const float Mb = I > 0 ? (Pc - Pa) / (C.S - A.S) * H : (Pc - Pb);
				const float Mc = I + 2 < N ? (Pd - Pb) / (D.S - B.S) * H : (Pc - Pb);
				const float T2 = T * T, T3 = T2 * T;
				return (2.0f * T3 - 3.0f * T2 + 1.0f) * Pb + (T3 - 2.0f * T2 + T) * Mb + (-2.0f * T3 + 3.0f * T2) * Pc + (T3 - T2) * Mc;
			};
			return {S, Cubic(A.Top, B.Top, C.Top, D.Top), Cubic(A.Bottom, B.Bottom, C.Bottom, D.Bottom),
				std::fmax(0.0005f, Cubic(A.Half, B.Half, C.Half, D.Half))};
		}

		inline float SignedPow(float V, float E) { return V < 0.0f ? -std::pow(-V, E) : std::pow(V, E); }
	}

	/** Skin colour at body coordinates: S along the length, H in -1 (belly) .. 1 (back). */
	inline Vec3 PaintFish(const FishShape& F, float S, float H, const Vec3& P)
	{
		const float Shade = Smooth(F.ShadeAt - F.ShadeSoft, F.ShadeAt + F.ShadeSoft, H);
		Vec3 C = Lerp(F.Belly, F.Back, Shade);
		switch (F.Paint)
		{
		case Pattern::Plain: break;
		case Pattern::Bars:
		{
			const float W = 0.5f + 0.5f * std::cos((S - 0.2f) * 2.0f * PiF * 6.0f);
			C = Lerp(C, F.Accent, Smooth(0.62f, 0.78f, W) * Smooth(0.12f, 0.2f, S) * Smooth(-0.95f, -0.3f, H));
			break;
		}
		case Pattern::Bands:
		{
			for (const float At : {0.24f, 0.55f, 0.9f})
			{
				const float D = std::fabs(S - At + 0.05f * (1.0f - H * H) * (At > 0.4f && At < 0.7f ? 1.0f : 0.2f));
				C = Lerp(C, F.Accent, 1.0f - Smooth(0.055f, 0.068f, D));
				C = Lerp(C, {0.86f, 0.88f, 0.86f}, 1.0f - Smooth(0.036f, 0.044f, D));
			}
			break;
		}
		case Pattern::Tang:
		{
			const float Ax = (S - 0.58f) / 0.36f, Ay = (H - 0.35f) / 0.62f;
			const float Ring = std::fabs(std::sqrt(Ax * Ax + Ay * Ay) - 0.8f);
			C = Lerp(C, F.Accent, 1.0f - Smooth(0.10f, 0.28f, Ring));
			C = Lerp(C, F.Fin, Smooth(0.9f, 0.97f, S) * (1.0f - Smooth(0.1f, 0.7f, std::fabs(H))));
			break;
		}
		case Pattern::Stripe:
			C = Lerp(C, F.Accent, (1.0f - Smooth(0.08f, 0.2f, std::fabs(H - 0.12f))) * Smooth(0.08f, 0.14f, S));
			break;
		case Pattern::Mottled:
		{
			const float N = ValueNoise(P * 22.0f, 11u) * 0.6f + ValueNoise(P * 51.0f, 12u) * 0.4f;
			C = Lerp(C, F.Accent, Smooth(0.0f, 0.35f, N) * 0.75f * Smooth(-0.5f, 0.2f, H));
			break;
		}
		case Pattern::Spots:
		{
			// Staggered rows of round spots across the back and flanks.
			const float U = S * 26.0f, W = (H + 1.0f) * 4.5f;
			const float Row = std::floor(W);
			const float Fu = U + (static_cast<int>(Row) % 2 ? 0.5f : 0.0f);
			// Each spot sits a little off its row and has its own size.
			const uint64_t Hh = HashLattice(0x5907, static_cast<int64_t>(std::floor(Fu)), static_cast<int64_t>(Row), 0);
			const float J0 = static_cast<float>(Hh & 255u) / 255.0f - 0.5f, J1 = static_cast<float>((Hh >> 8) & 255u) / 255.0f - 0.5f, J2 = static_cast<float>((Hh >> 16) & 255u) / 255.0f;
			const float Du = (Fu - std::floor(Fu)) - 0.5f - 0.3f * J0, Dv = (W - Row) - 0.5f - 0.3f * J1, Rs = 0.12f + 0.14f * J2;
			C = Lerp(C, F.Accent, (1.0f - Smooth(Rs, Rs + 0.13f, std::sqrt(Du * Du + Dv * Dv))) * Shade * 0.8f);
			break;
		}
		case Pattern::Butterfly:
			C = Lerp({0.82f, 0.83f, 0.78f}, F.Back, Smooth(0.35f, 0.75f, S + 0.12f * H));
			C = Lerp(C, F.Accent, 1.0f - Smooth(0.03f, 0.045f, std::fabs(S - 0.11f - 0.03f * H)));
			C = Lerp(C, F.Accent, (1.0f - Smooth(0.02f, 0.035f, std::fabs(S - 0.93f))));
			break;
		case Pattern::Rainbow:
			C = Lerp(F.Back, F.Accent, Smooth(0.2f, 0.7f, 0.5f - 0.5f * H + 0.2f * std::sin(S * 9.0f)));
			C = Lerp(C, F.Belly, Smooth(0.3f, 0.9f, -H));
			break;
		}
		if (!F.bShark)
		{
			// The mouth, and the edge of the gill cover.
			C = C * (1.0f - 0.65f * (1.0f - Smooth(0.035f, 0.05f, S)) * (1.0f - Smooth(0.08f, 0.22f, std::fabs(H + 0.12f))) * Smooth(0.0f, 0.006f, S));
			const float Gill = S - 0.225f - 0.03f * (1.0f - H * H);
			C = C * (1.0f - 0.35f * (1.0f - Smooth(0.004f, 0.014f, std::fabs(Gill))) * (1.0f - Smooth(0.45f, 0.75f, std::fabs(H))));
		}
		else
		{
			// Underslung jaw line.
			C = C * (1.0f - 0.7f * (1.0f - Smooth(0.015f, 0.05f, std::fabs(H + 0.42f + 2.2f * (S - 0.05f)))) * Smooth(0.03f, 0.04f, S) * (1.0f - Smooth(0.085f, 0.1f, S)));
		}
		return C;
	}

	/** Lod 0 = close-up, 1 = a few body lengths away, 2 = part of a distant school. */
	inline Mesh BuildFish(const FishShape& F, int32_t Lod)
	{
		Mesh M;
		const int32_t Rings = Lod == 0 ? (F.Paint == Pattern::Spots ? 130 : 76) : (Lod == 1 ? 22 : 9);
		const int32_t Sides = Lod == 0 ? (F.Paint == Pattern::Spots ? 60 : 40) : (Lod == 1 ? 12 : 6);
		const float Nose = 0.5f, TailRoot = 0.5f - F.BodyShare;
		auto X = [&](float S) { return Lerp(Nose, TailRoot, S); };
		auto At = [&](float S) { return Detail::SampleOutline(F.Outline, S); };

		// --- Body ---
		{
			const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
			for (int32_t R = 0; R <= Rings; ++R)
			{
				// Rings bunch up at the snout, where the outline curves fastest.
				const float T = static_cast<float>(R) / static_cast<float>(Rings);
				const float S = T * (0.45f + 0.55f * T);
				const OutlineKey O = At(S);
				for (int32_t K = 0; K < Sides; ++K)
				{
					const float Th = 2.0f * PiF * static_cast<float>(K) / static_cast<float>(Sides);
					const float Sy = Detail::SignedPow(std::sin(Th), F.Square), Cz = Detail::SignedPow(std::cos(Th), F.Square);
					Vertex V;
					V.P = {X(S), Sy * O.Half, Cz >= 0.0f ? Cz * O.Top : Cz * O.Bottom};
					// Height within the section keeps patterns level when back and belly differ.
					V.Colour = PaintFish(F, S, Cz, V.P);
					V.U = S;
					V.V = Th / (2.0f * PiF);
					M.Add(V);
				}
			}
			const uint32_t Base = static_cast<uint32_t>(FirstV), N = static_cast<uint32_t>(Sides);
			for (uint32_t R = 0; R < static_cast<uint32_t>(Rings); ++R)
			{
				for (uint32_t K = 0; K < N; ++K)
				{
					const uint32_t K1 = (K + 1) % N;
					M.Quad(Base + R * N + K, Base + R * N + K1, Base + (R + 1) * N + K1, Base + (R + 1) * N + K);
				}
			}
			// Close snout and tail root.
			for (const bool bNose : {true, false})
			{
				const uint32_t Ring = Base + (bNose ? 0u : static_cast<uint32_t>(Rings) * N);
				Vertex C = M.Vertices[Ring];
				const OutlineKey O = At(bNose ? 0.0f : 1.0f);
				C.P = {X(bNose ? 0.0f : 1.0f) + (bNose ? 0.3f * O.Half : 0.0f), 0.0f, 0.5f * (O.Top - O.Bottom)};
				const uint32_t Ci = M.Add(C);
				for (uint32_t K = 0; K < N; ++K)
				{
					const uint32_t K1 = (K + 1) % N;
					if (bNose)
					{
						M.Tri(Ci, Ring + K1, Ring + K);
					}
					else
					{
						M.Tri(Ci, Ring + K, Ring + K1);
					}
				}
			}
			M.SmoothNormals(FirstV, FirstI);
		}

		const int32_t Fs = Lod == 0 ? 10 : (Lod == 1 ? 5 : 2), Fc = Lod == 0 ? 6 : (Lod == 1 ? 3 : 2);
		const Vec3 FinTip = F.Fin * 0.8f;
		const Vec3 SideN{0.0f, 1.0f, 0.0f};
		const Vec3 Up{0.0f, 0.0f, 1.0f};
		auto Foil = [&](const Vec3& Rl, const Vec3& Rt, const Vec3& Tl, const Vec3& Tt, const Vec3& N, float Thick, float Bow, float Cut, float FlexRoot, float FlexTip,
			const Vec3& Rc, const Vec3& Tc, float Round, float Alpha)
		{
			FoilDef D;
			D.RootLead = Rl; D.RootTrail = Rt; D.TipLead = Tl; D.TipTrail = Tt;
			D.Normal = N; D.RootThick = Thick; D.LeadBow = Bow; D.TrailCut = Cut;
			D.FlexRoot = FlexRoot; D.FlexTip = FlexTip; D.RootColour = Rc; D.TipColour = Tc;
			D.TipRound = Round; D.Alpha = Alpha;
			AddFoil(M, D, Fs, Fc);
		};

		// --- Tail fin ---
		{
			const OutlineKey O = At(1.0f);
			const float Len = 1.0f - F.BodyShare, X0 = TailRoot + 0.045f, Alpha = F.bShark ? 0.0f : 0.5f;
			const float Thick = std::fmax(0.006f, O.Half * 1.5f);
			const Vec3 Rc = F.TailKind == Tail::Shark ? PaintFish(F, 0.95f, 0.8f, {X0, 0.0f, 0.0f}) : F.Fin;
			if (F.TailKind == Tail::Fan)
			{
				for (const float Sgn : {1.0f, -1.0f})
				{
					Foil({X0, 0.0f, -Sgn * 0.004f}, {TailRoot - Len * 0.95f, 0.0f, -Sgn * 0.006f}, {TailRoot - Len * 0.5f, 0.0f, Sgn * F.TailHeight * 0.5f},
						{TailRoot - Len * 0.98f, 0.0f, Sgn * F.TailHeight * 0.44f}, SideN, Thick, 0.02f, -0.03f, 0.0f, 0.5f, F.Fin, FinTip, 0.2f, Alpha);
				}
			}
			else
			{
				const float Lobe = F.TailHeight * 0.5f;
				const float Notch = TailRoot - Len * (1.0f - F.TailFork);
				Foil({X0, 0.0f, -0.003f}, {Notch, 0.0f, -0.004f}, {TailRoot - Len * 0.93f, 0.0f, Lobe * F.UpperLobe},
					{TailRoot - Len, 0.0f, Lobe * F.UpperLobe * 0.99f}, SideN, Thick, 0.14f, 0.12f, 0.0f, 0.4f, Rc, Lerp(Rc, FinTip, 0.6f), 0.12f, Alpha);
				Foil({X0, 0.0f, 0.003f}, {Notch, 0.0f, 0.004f}, {TailRoot - Len * (F.TailKind == Tail::Shark ? 0.72f : 0.93f), 0.0f, -Lobe},
					{TailRoot - Len * (F.TailKind == Tail::Shark ? 0.78f : 1.0f), 0.0f, -Lobe * 0.99f}, SideN, Thick, 0.14f, 0.12f, 0.0f, 0.4f, Rc, Lerp(Rc, FinTip, 0.6f), 0.12f, Alpha);
			}
		}

		// --- Dorsal and anal fins ---
		if (F.bShark)
		{
			const Vec3 Skin = PaintFish(F, F.DorsalA, 1.0f, {X(F.DorsalA), 0.0f, 0.1f});
			auto SharkFin = [&](float A, float B, float H, float Lean, bool bUnder)
			{
				const float Sg = bUnder ? -1.0f : 1.0f;
				const OutlineKey Oa = At(A), Ob = At(B);
				const float Za = Sg * (bUnder ? Oa.Bottom : Oa.Top) * 0.9f, Zb = Sg * (bUnder ? Ob.Bottom : Ob.Top) * 0.9f;
				const float Xt = Lerp(X(A), X(B), Lean);
				Foil({X(A), 0.0f, Za}, {X(B), 0.0f, Zb}, {Xt, 0.0f, Za + Sg * H}, {Xt - H * 0.16f, 0.0f, Za + Sg * H * 0.97f}, SideN, H * 0.16f, 0.1f, 0.16f, 0.0f, 0.08f,
					bUnder ? F.Belly : Skin, bUnder ? F.Belly : Lerp(Skin, F.Fin, 0.7f), 0.18f, 0.0f);
			};
			SharkFin(F.DorsalA, F.DorsalB, F.DorsalH, 0.92f, false);
			SharkFin(0.77f, 0.82f, F.DorsalH * 0.26f, 1.1f, false);
			SharkFin(0.79f, 0.845f, F.AnalH, 1.1f, true);
		}
		else
		{
			auto Ribbon = [&](float A, float B, float H, float Peak, bool bUnder)
			{
				if (H <= 0.0f)
				{
					return;
				}
				// A thin wedge whose height follows spines: quick rise, long fall.
				const int32_t N = Lod == 0 ? 14 : (Lod == 1 ? 6 : 3);
				const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
				const float Sg = bUnder ? -1.0f : 1.0f;
				for (int32_t I = 0; I <= N; ++I)
				{
					const float T = static_cast<float>(I) / static_cast<float>(N), S = Lerp(A, B, T);
					const OutlineKey O = At(S);
					const float Rise = T < Peak ? std::sin(0.5f * PiF * T / Peak) : 0.35f + 0.65f * std::pow(1.0f - (T - Peak) / (1.0f - Peak), 0.6f);
					const float Hh = H * std::fmax(0.05f, Rise) * (I == N ? 0.25f : 1.0f);
					const float Z = Sg * (bUnder ? O.Bottom : O.Top);
					const Vec3 Root = F.Fin * (0.85f + 0.15f * std::cos(static_cast<float>(I) * PiF)); // rays
					for (int32_t K = 0; K < 3; ++K)
					{
						Vertex V;
						const float Yy = K == 0 ? 0.0045f : (K == 2 ? -0.0045f : 0.0f);
						V.P = K == 1 ? Vec3{X(S) - Hh * 0.55f, 0.0f, Z + Sg * Hh} : Vec3{X(S), Yy, Z * 0.86f};
						V.Colour = K == 1 ? FinTip : Root;
						V.Alpha = 0.5f;
						V.Flex = K == 1 ? 0.45f : 0.0f;
						V.U = S;
						V.V = K == 1 ? 1.0f : 0.0f;
						M.Add(V);
					}
				}
				const uint32_t Base = static_cast<uint32_t>(FirstV);
				for (uint32_t I = 0; I < static_cast<uint32_t>(N); ++I)
				{
					const uint32_t P = Base + I * 3, Q = P + 3;
					if (bUnder)
					{
						M.Quad(P, P + 1, Q + 1, Q);
						M.Quad(P + 1, P + 2, Q + 2, Q + 1);
					}
					else
					{
						M.Quad(P, Q, Q + 1, P + 1);
						M.Quad(P + 1, Q + 1, Q + 2, P + 2);
					}
				}
				M.SmoothNormals(FirstV, FirstI);
			};
			Ribbon(F.DorsalA, F.DorsalB, F.DorsalH, F.DorsalPeak, false);
			Ribbon(F.AnalA, F.AnalB, F.AnalH, 0.2f, true);
			if (F.Filament > 0.0f && Lod < 2)
			{
				const OutlineKey O = At(F.DorsalA + 0.06f);
				std::vector<TubePoint> P;
				for (int32_t I = 0; I <= 10; ++I)
				{
					const float T = static_cast<float>(I) / 10.0f;
					P.push_back({{X(F.DorsalA + 0.06f) - T * F.Filament, 0.0f, O.Top * 0.96f + 0.52f * F.Filament * std::sin(T * 2.3f)}, Lerp(0.012f, 0.002f, T), {0.85f, 0.86f, 0.82f}, 0.3f + 0.7f * T});
				}
				AddTube(M, P, 5, 0.5f);
			}
		}

		// --- Paired fins ---
		for (const float Sg : {1.0f, -1.0f})
		{
			{
				const OutlineKey O = At(F.PectoralS);
				const float Z = -O.Bottom * F.PectoralDrop, Y = Sg * O.Half * std::sqrt(std::fmax(0.05f, 1.0f - F.PectoralDrop * F.PectoralDrop)) * 0.88f;
				const float L = F.PectoralLen;
				const Vec3 Out = F.bShark ? Vec3{0.0f, Sg * 0.94f, -0.34f} : Vec3{0.0f, Sg * 0.62f, -0.42f};
				const Vec3 Rl{X(F.PectoralS), Y, Z}, Rt = Rl + Vec3{-F.PectoralChord, 0.0f, F.bShark ? 0.0f : -0.012f};
				const Vec3 Tip = Rl + Out * L + Vec3{-L * F.PectoralSweep, 0.0f, 0.0f};
				const Vec3 N = Cross(Out.Normalized(), {1.0f, 0.0f, 0.0f}).Normalized();
				const Vec3 Skin = F.bShark ? F.Back : F.Fin;
				Foil(Rl, Rt, Tip, Tip + Vec3{-F.PectoralChord * (F.bShark ? 0.25f : 0.8f), 0.0f, 0.0f}, N, F.bShark ? L * 0.09f : 0.006f, 0.1f, F.bShark ? 0.1f : -0.05f,
					0.05f, F.bShark ? 0.12f : 0.8f, Skin, F.bShark ? Lerp(Skin, F.Fin, 0.6f) : FinTip, F.bShark ? 0.15f : 0.45f, F.bShark ? 0.0f : 0.5f);
			}
			if (F.PelvicLen > 0.0f && Lod < 2)
			{
				const float S = F.bShark ? 0.6f : F.PectoralS + 0.08f;
				const OutlineKey O = At(S);
				const float L = F.PelvicLen;
				const Vec3 Rl{X(S), Sg * O.Half * 0.35f, -O.Bottom * 0.88f}, Rt = Rl + Vec3{-L * 0.55f, 0.0f, 0.0f};
				const Vec3 Out{0.0f, Sg * 0.6f, -0.8f};
				const Vec3 Tip = Rl + Out * (L * 0.85f) + Vec3{-L * 0.7f, 0.0f, 0.0f};
				Foil(Rl, Rt, Tip, Tip + Vec3{-L * 0.18f, 0.0f, 0.0f}, Cross(Out, {1.0f, 0.0f, 0.0f}).Normalized(), F.bShark ? L * 0.12f : 0.005f, 0.05f, 0.05f, 0.0f, 0.3f,
					F.bShark ? Lerp(F.Belly, F.Back, 0.6f) : F.Fin, F.bShark ? F.Back : FinTip, 0.2f, F.bShark ? 0.0f : 0.5f);
			}
			// Hammerhead: a flat wing of a head, eyes at the tips.
			if (F.Hammer > 0.0f)
			{
				const OutlineKey O = At(0.05f);
				const Vec3 Skin = PaintFish(F, 0.05f, 0.7f, {});
				Foil({X(0.0f) + 0.012f, 0.0f, 0.0f}, {X(0.105f), 0.0f, 0.0f}, {X(0.02f), Sg * F.Hammer, -0.002f}, {X(0.085f), Sg * F.Hammer, -0.002f}, Up,
					(O.Top + O.Bottom) * 0.62f, 0.05f, 0.05f, 0.0f, 0.0f, Skin, Skin, 0.06f, 0.0f);
			}
			// Eye: a slightly proud ball, dark pupil on a pale or black iris.
			if (Lod < 2)
			{
				const OutlineKey O = At(F.EyeS);
				Vec3 C{X(F.EyeS), Sg * O.Half * std::pow(std::sqrt(std::fmax(0.0f, 1.0f - F.EyeH * F.EyeH)), F.Square), F.EyeH >= 0.0f ? F.EyeH * O.Top : F.EyeH * O.Bottom};
				if (F.Hammer > 0.0f)
				{
					C = {X(0.05f), Sg * F.Hammer * 0.985f, -0.002f};
				}
				const int32_t Er = Lod == 0 ? 8 : 4, Es = Lod == 0 ? 14 : 6;
				const Vec3 Iris = F.bShark ? Vec3{0.02f, 0.02f, 0.02f} : Lerp(F.Belly, {0.8f, 0.7f, 0.35f}, 0.5f) * 0.6f;
				AddEllipsoid(M, C - Vec3{0.0f, Sg * F.EyeR * 0.45f, 0.0f}, {F.EyeR, F.EyeR * 0.62f, F.EyeR}, Er, Es, Iris, 1.0f);
				AddEllipsoid(M, C - Vec3{0.0f, Sg * F.EyeR * 0.27f, 0.0f}, {F.EyeR * 0.58f, F.EyeR * 0.5f, F.EyeR * 0.58f}, Er, Es, {0.005f, 0.005f, 0.006f}, 1.0f);
			}
		}
		M.Clean();
		return M;
	}

	/** Manta ray, wingspan 1. The wings beat: Flex grows with the distance from the spine. */
	inline Mesh BuildManta(int32_t Lod)
	{
		Mesh M;
		const int32_t Ns = Lod == 0 ? 40 : (Lod == 1 ? 18 : 8), Nc = Lod == 0 ? 24 : (Lod == 1 ? 10 : 5);
		const Vec3 Back{0.035f, 0.04f, 0.05f}, Belly{0.72f, 0.73f, 0.72f}, Mark{0.55f, 0.56f, 0.56f};
		const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
		auto Lead = [](float A) { return 0.165f - 0.055f * std::pow(A, 1.3f) - 0.15f * A * A * A; };
		auto Trail = [](float A) { return -0.2f + 0.22f * std::pow(A, 0.75f) - 0.16f * A * A * A; };
		for (const float Side : {1.0f, -1.0f}) // upper skin, lower skin
		{
			for (int32_t I = 0; I <= Ns; ++I)
			{
				const float Y = -1.0f + 2.0f * static_cast<float>(I) / static_cast<float>(Ns);
				const float A = std::fabs(Y);
				const float L = Lead(A), T = std::fmin(Trail(A), L - 0.004f);
				const float Body = std::exp(-A * A * 22.0f);
				const float Thick = 0.05f * Body + 0.022f * (1.0f - A) + 0.0025f;
				for (int32_t K = 0; K <= Nc; ++K)
				{
					const float C = static_cast<float>(K) / static_cast<float>(Nc);
					const float Sec = 2.2f * std::sqrt(C) * (1.0f - C) + 0.02f * (1.0f - C);
					Vertex V;
					V.P = {Lerp(L, T, C), Y * 0.5f, Side * Thick * Sec * (Side > 0.0f ? 1.0f : 0.7f)};
					Vec3 Col = Back;
					if (Side > 0.0f)
					{
						// Pale shoulder chevrons.
						const float Ch = std::fabs(C - 0.24f - 0.2f * A) + 0.25f * std::fabs(A - 0.3f);
						Col = Lerp(Back, Mark, (1.0f - Smooth(0.05f, 0.13f, Ch)) * 0.8f);
					}
					else
					{
						const float N = ValueNoise(V.P * 26.0f, 5u);
						Col = Lerp(Belly, Back, Smooth(0.75f, 1.0f, A) * 0.7f + Smooth(0.45f, 0.6f, N) * Smooth(0.5f, 0.2f, A) * (C > 0.35f ? 0.9f : 0.0f));
						// Gill slits: five short dark strokes either side.
						if (C > 0.2f && C < 0.45f && A > 0.07f && A < 0.17f)
						{
							Col = Lerp(Col, Back, Smooth(0.5f, 0.9f, std::cos((C - 0.2f) * 2.0f * PiF * 20.0f)));
						}
					}
					V.Colour = Col;
					V.U = C;
					V.V = 0.5f + 0.5f * Y;
					V.Flex = A * A;
					M.Add(V);
				}
			}
		}
		const uint32_t W = static_cast<uint32_t>(Nc + 1), Half = static_cast<uint32_t>(Ns + 1) * W;
		for (uint32_t I = 0; I < static_cast<uint32_t>(Ns); ++I)
		{
			for (uint32_t K = 0; K < static_cast<uint32_t>(Nc); ++K)
			{
				const uint32_t A = I * W + K, B = A + W;
				M.Quad(A, B, B + 1, A + 1);
				M.Quad(Half + A, Half + A + 1, Half + B + 1, Half + B);
			}
		}
		M.SmoothNormals(FirstV, FirstI);
		// Cephalic fins (the "horns" that funnel plankton), tail whip, eyes.
		const int32_t Fs = Lod == 0 ? 8 : 3, Fc = Lod == 0 ? 5 : 2;
		for (const float Sg : {1.0f, -1.0f})
		{
			FoilDef D;
			D.RootLead = {0.165f, Sg * 0.062f, 0.0f};
			D.RootTrail = {0.13f, Sg * 0.095f, 0.0f};
			D.TipLead = {0.235f, Sg * 0.05f, -0.018f};
			D.TipTrail = {0.232f, Sg * 0.064f, -0.03f};
			D.Normal = Cross((D.RootLead - D.RootTrail).Normalized(), (D.TipLead - D.RootLead).Normalized()).Normalized();
			D.RootThick = 0.014f;
			D.RootColour = D.TipColour = Back;
			D.FlexTip = 0.0f;
			D.Alpha = 0.0f;
			AddFoil(M, D, Fs, Fc);
			if (Lod < 2)
			{
				AddEllipsoid(M, {0.128f, Sg * 0.092f, 0.004f}, {0.009f, 0.008f, 0.008f}, 6, 10, {0.01f, 0.01f, 0.01f}, 1.0f, 0.03f);
			}
		}
		std::vector<TubePoint> Whip;
		for (int32_t I = 0; I <= 8; ++I)
		{
			const float T = static_cast<float>(I) / 8.0f;
			Whip.push_back({{-0.17f - 0.36f * T, 0.0f, 0.004f}, Lerp(0.009f, 0.0015f, T), Back, 0.0f});
		}
		AddTube(M, Whip, Lod == 0 ? 8 : 4);
		M.Clean();
		return M;
	}

	/** Green turtle, shell length ~0.8 of the body length 1. Flippers beat through Flex. */
	inline Mesh BuildTurtle(int32_t Lod)
	{
		Mesh M;
		const int32_t Rings = Lod == 0 ? 26 : (Lod == 1 ? 12 : 6), Sides = Lod == 0 ? 48 : (Lod == 1 ? 20 : 10);
		const Vec3 Shell{0.115f, 0.085f, 0.035f}, Seam{0.38f, 0.31f, 0.13f}, Skin{0.16f, 0.15f, 0.08f}, Pale{0.62f, 0.56f, 0.34f};
		const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
		// Shell plan: heart-shaped, wide at the shoulders, pointed behind.
		auto Plan = [](float Th) { const float C = std::cos(Th); return 1.0f - 0.10f * (1.0f - C) * 0.5f - 0.05f * std::cos(2.0f * Th); };
		for (int32_t R = 0; R <= Rings; ++R)
		{
			const float Ph = PiF * static_cast<float>(R) / static_cast<float>(Rings);
			for (int32_t K = 0; K < Sides; ++K)
			{
				const float Th = 2.0f * PiF * static_cast<float>(K) / static_cast<float>(Sides);
				const float Sr = std::pow(std::sin(Ph), 0.75f);
				const float C = std::cos(Ph);
				Vertex V;
				V.P = {0.37f * Sr * std::cos(Th) * Plan(Th) - 0.05f, 0.30f * Sr * std::sin(Th) * Plan(Th), C > 0.0f ? 0.14f * C : 0.055f * C};
				if (C > 0.02f)
				{
					// Scutes: five along the spine, four pairs of costals, a rim of marginals.
					const float Sx = (V.P.X + 0.42f) / 0.74f * 5.0f, Ay = std::fabs(V.P.Y);
					const float Edge = Sr;
					float D = 1.0f;
					if (Edge > 0.93f)
					{
						const float Mg = std::fabs(std::sin(Th * 12.0f));
						D = Mg * 0.5f;
					}
					else
					{
						const float Off = Ay < 0.075f + 0.02f * std::fabs(std::sin(Sx * PiF)) ? 0.0f : 0.5f;
						const float Fr = Sx + Off - std::floor(Sx + Off);
						D = std::fmin(std::fmin(Fr, 1.0f - Fr) * 0.5f, std::fabs(Ay - 0.085f) * 6.0f);
						D = std::fmin(D, (0.93f - Edge) * 5.0f);
					}
					const float Ray = 0.5f + 0.5f * ValueNoise({V.P.X * 34.0f, V.P.Y * 20.0f, 3.0f}, 9u);
					V.Colour = Lerp(Seam, Lerp(Shell, Shell * 2.2f, Ray * 0.7f), Smooth(0.02f, 0.09f, D));
				}
				else
				{
					V.Colour = Pale;
				}
				V.U = static_cast<float>(K) / static_cast<float>(Sides);
				V.V = static_cast<float>(R) / static_cast<float>(Rings);
				M.Add(V);
			}
		}
		const uint32_t N = static_cast<uint32_t>(Sides);
		for (uint32_t R = 0; R < static_cast<uint32_t>(Rings); ++R)
		{
			for (uint32_t K = 0; K < N; ++K)
			{
				const uint32_t K1 = (K + 1) % N;
				M.Quad(R * N + K, (R + 1) * N + K, (R + 1) * N + K1, R * N + K1);
			}
		}
		M.SmoothNormals(FirstV, FirstI);
		// Neck and head.
		const int32_t Hs = Lod == 0 ? 18 : (Lod == 1 ? 10 : 6);
		std::vector<TubePoint> Neck = {{{0.24f, 0.0f, 0.0f}, 0.07f, Skin, 0.0f}, {{0.33f, 0.0f, 0.012f}, 0.056f, Skin, 0.0f}, {{0.38f, 0.0f, 0.02f}, 0.058f, Skin * 1.2f, 0.0f},
			{{0.43f, 0.0f, 0.022f}, 0.054f, Skin * 1.1f, 0.0f}, {{0.47f, 0.0f, 0.016f}, 0.036f, Skin * 1.3f, 0.0f}, {{0.49f, 0.0f, 0.008f}, 0.02f, Pale * 0.7f, 0.0f}};
		AddTube(M, Neck, Hs);
		// Front flippers: long swept wings. Rear: short paddles.
		const int32_t Fs = Lod == 0 ? 14 : (Lod == 1 ? 6 : 3), Fc = Lod == 0 ? 6 : 3;
		for (const float Sg : {1.0f, -1.0f})
		{
			FoilDef D;
			D.RootLead = {0.235f, Sg * 0.14f, -0.012f};
			D.RootTrail = {0.10f, Sg * 0.20f, -0.015f};
			D.TipLead = {-0.02f, Sg * 0.60f, -0.03f};
			D.TipTrail = {-0.075f, Sg * 0.58f, -0.03f};
			D.Normal = {0.0f, 0.0f, 1.0f};
			D.RootThick = 0.05f;
			D.LeadBow = 0.24f;
			D.TrailCut = 0.12f;
			D.RootColour = Skin;
			D.TipColour = Skin * 0.8f;
			D.FlexRoot = 0.0f;
			D.FlexTip = 1.0f;
			D.Alpha = 0.0f;
			AddFoil(M, D, Fs, Fc);
			D.RootLead = {-0.27f, Sg * 0.12f, -0.012f};
			D.RootTrail = {-0.36f, Sg * 0.07f, -0.012f};
			D.TipLead = {-0.43f, Sg * 0.235f, -0.02f};
			D.TipTrail = {-0.49f, Sg * 0.17f, -0.02f};
			D.RootThick = 0.026f;
			D.LeadBow = 0.12f;
			D.TrailCut = -0.1f;
			D.FlexTip = 0.25f;
			AddFoil(M, D, Fs / 2 + 1, Fc);
			if (Lod < 2)
			{
				AddEllipsoid(M, {0.435f, Sg * 0.045f, 0.034f}, {0.012f, 0.009f, 0.011f}, 6, 10, {0.01f, 0.01f, 0.01f}, 1.0f);
			}
		}
		M.Clean();
		return M;
	}

	/** Moon jelly, bell diameter 1, bell opening down. Flex grows toward the rim and the arms' ends. */
	inline Mesh BuildJelly(int32_t Lod)
	{
		Mesh M;
		const int32_t Rings = Lod == 0 ? 18 : (Lod == 1 ? 9 : 5), Sides = Lod == 0 ? 40 : (Lod == 1 ? 18 : 10);
		const Vec3 Bell{0.55f, 0.66f, 0.80f}, Gonad{0.80f, 0.45f, 0.70f}, Rim{0.75f, 0.80f, 0.90f};
		const size_t FirstV = 0, FirstI = 0;
		// Outer dome then back up the inside: a closed thin bell.
		for (int32_t R = 0; R <= 2 * Rings; ++R)
		{
			const bool bIn = R > Rings;
			const float T = static_cast<float>(bIn ? 2 * Rings - R : R) / static_cast<float>(Rings);
			const float Ph = T * 1.72f;
			const float Rad = 0.5f * std::sin(std::fmin(Ph, 1.72f)) * (bIn ? 0.93f : 1.0f);
			const float Z = 0.34f * std::cos(Ph) * (bIn ? 0.62f : 1.0f);
			for (int32_t K = 0; K < Sides; ++K)
			{
				const float Th = 2.0f * PiF * static_cast<float>(K) / static_cast<float>(Sides);
				const float Scallop = 1.0f - 0.03f * T * T * (0.5f + 0.5f * std::cos(Th * 16.0f));
				Vertex V;
				V.P = {Rad * Scallop * std::cos(Th), Rad * Scallop * std::sin(Th), Z};
				// Four horseshoe gonads show through the bell.
				const float Q = std::fmod(Th, 0.5f * PiF) - 0.25f * PiF;
				const float Gx = Rad * std::cos(Q) - 0.15f, Gy = Rad * std::sin(Q);
				const float Ring = std::fabs(std::sqrt(Gx * Gx + Gy * Gy) - 0.065f);
				V.Colour = Lerp(Lerp(Bell, Rim, Smooth(0.75f, 1.0f, T)), Gonad, (1.0f - Smooth(0.012f, 0.03f, Ring)) * (Gx > -0.045f ? 1.0f : 0.0f));
				V.Alpha = 0.5f;
				V.U = Th / (2.0f * PiF);
				V.V = T;
				V.Flex = T * T;
				M.Add(V);
			}
		}
		const uint32_t N = static_cast<uint32_t>(Sides);
		for (uint32_t R = 0; R < static_cast<uint32_t>(2 * Rings); ++R)
		{
			for (uint32_t K = 0; K < N; ++K)
			{
				const uint32_t K1 = (K + 1) % N;
				M.Quad(R * N + K, (R + 1) * N + K, (R + 1) * N + K1, R * N + K1);
			}
		}
		M.SmoothNormals(FirstV, FirstI);
		if (Lod < 2)
		{
			Rng Rn(77);
			// Four frilled oral arms and a fringe of fine tentacles.
			for (int32_t A = 0; A < 4; ++A)
			{
				const float Th = 0.5f * PiF * (static_cast<float>(A) + 0.5f);
				std::vector<TubePoint> P;
				const int32_t Seg = Lod == 0 ? 14 : 6;
				for (int32_t I = 0; I <= Seg; ++I)
				{
					const float T = static_cast<float>(I) / static_cast<float>(Seg);
					P.push_back({{std::cos(Th) * (0.05f + 0.12f * T), std::sin(Th) * (0.05f + 0.12f * T), 0.16f - 0.85f * T}, 0.11f * (1.0f - 0.8f * T), Rim, 0.3f + 0.7f * T});
				}
				AddRibbon(M, P, {-std::sin(Th), std::cos(Th), 0.0f}, 0.45f, static_cast<float>(A));
			}
			const int32_t Nt = Lod == 0 ? 48 : 16;
			for (int32_t A = 0; A < Nt; ++A)
			{
				const float Th = 2.0f * PiF * static_cast<float>(A) / static_cast<float>(Nt);
				const float L = Rn.Range(0.25f, 0.6f);
				std::vector<TubePoint> P;
				for (int32_t I = 0; I <= 5; ++I)
				{
					const float T = static_cast<float>(I) / 5.0f;
					P.push_back({{0.485f * std::cos(Th), 0.485f * std::sin(Th), -0.04f - L * T}, 0.007f * (1.0f - 0.7f * T), Rim, 1.0f});
				}
				AddRibbon(M, P, {-std::sin(Th), std::cos(Th), 0.0f});
			}
		}
		M.Clean();
		return M;
	}
} // namespace AV::Life
