// Copyright AetherVoxel. All rights reserved.
//
// AVFallDrops.h — a fall seen from close by: thousands of clumps of torn water that fall and splash.
//
// Each clump is one card. Everything that happens to it follows from the clock and a few numbers it carries
// (Tools/Editor/av_drops_hlsl.py), so this is made once per fall and never touched again. All corners lie at the
// component's origin, straight under the lip at the height of the pool; two cards that are never drawn span the bounds.
//
// Metres, seconds. Pure C++17, no Unreal types.

#pragma once

#include "Pure/AVFallingWater.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Render::Falls
{
	constexpr int MostDrops = 9000; // cards per fall

	struct DropCards
	{
		std::vector<DVec3> Positions;          // from Foot::Base
		std::vector<float> CornerX, CornerY;   // -1..1
		std::vector<float> Phase, Across;      // 0..1, -1..1
		std::vector<float> Kind, Seed;         // 0 falls, 1 splashes, 2 loose drops
		std::vector<float> Size, Order;        // m, half a card; 0..1: those above AV.Valley.DropCount are left out
		std::vector<int32_t> Triangles;
		int Cards() const { return static_cast<int>(Positions.size() / 4); }
	};

	inline DropCards BuildDrops(const Foot& F, const DVec3& Up)
	{
		DropCards Out;
		uint32_t H = 0x9E3779B9u ^ static_cast<uint32_t>(static_cast<int64_t>(F.Drop * 1000.0));
		auto Rand = [&H]()
		{
			H ^= H << 13;
			H ^= H >> 17;
			H ^= H << 5;
			return static_cast<double>(H & 0xffffffu) / 16777216.0;
		};
		auto Add = [&](const DVec3& At, double Phase, double Across, int Kind, double Size, double Order)
		{
			const int32_t First = static_cast<int32_t>(Out.Positions.size());
			const float Seed = static_cast<float>(First / 4 % 2048); // vertices are packed into half floats: exact up to 2048
			for (int C = 0; C < 4; ++C)
			{
				Out.Positions.push_back(At);
				Out.CornerX.push_back((C & 1) != 0 ? 1.0f : -1.0f);
				Out.CornerY.push_back((C & 2) != 0 ? 1.0f : -1.0f);
				Out.Phase.push_back(static_cast<float>(Phase));
				Out.Across.push_back(static_cast<float>(Across));
				Out.Kind.push_back(static_cast<float>(Kind));
				Out.Seed.push_back(Seed);
				Out.Size.push_back(static_cast<float>(Size));
				Out.Order.push_back(static_cast<float>(Order));
			}
			for (const int32_t I : {0, 2, 1, 1, 2, 3}) Out.Triangles.push_back(First + I);
		};
		if (F.Drop < 0.5)
		{
			return Out;
		}
		// All it ever covers. Size 0: never drawn.
		const double Wide = 1.4 * F.HalfWidth + 6.0;
		const DVec3 Side = Cross(Up, F.Forward);
		Add(F.Forward * -3.0 - Side * Wide - Up * 1.5, 0.0, 0.0, 0, 0.0, 2.0);
		Add(F.Forward * (F.Reach[3] + 8.0) + Side * Wide + Up * (F.Drop + 1.5), 0.0, 0.0, 0, 0.0, 2.0);
		// So many that about four lie over each other wherever one looks at the lower fall.
		const double Falling = 166.0 * F.HalfWidth * FallTime(F.Drop);
		const double Splashing = 70.0 + 46.0 * F.HalfWidth * (1.0 + 0.01 * (F.Drop < 100.0 ? F.Drop : 100.0));
		const int Main = static_cast<int>(Falling < 0.59 * MostDrops ? Falling : 0.59 * MostDrops), Loose = Main * 2 / 5;
		const int Splash = static_cast<int>(Splashing < 0.17 * MostDrops ? Splashing : 0.17 * MostDrops);
		for (int I = 0; I < Main; ++I)
		{
			// Denser in the middle.
			const double A = Rand() + Rand() - 1.0;
			Add({}, (I + Rand()) / Main, 0.55 * A + 0.45 * (2.0 * Rand() - 1.0), 0, 0.55 + 0.36 * Rand(), Rand());
		}
		for (int I = 0; I < Loose; ++I)
		{
			Add({}, (I + Rand()) / Loose, (Rand() < 0.5 ? -1.0 : 1.0) * (0.6 + 0.45 * Rand()), 2, 0.45 + 0.45 * Rand(), Rand());
		}
		for (int I = 0; I < Splash; ++I)
		{
			Add({}, (I + Rand()) / Splash, 2.0 * Rand() - 1.0, 1, 0.45 + 0.55 * Rand(), Rand());
		}
		return Out;
	}
} // namespace AV::Render::Falls
