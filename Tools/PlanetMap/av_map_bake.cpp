// Copyright AetherVoxel. All rights reserved.
//
// av_map_bake <work folder> <out.avmap>: packs what prepare_aster.py wrote into the file AVPlanetGen reads
// (PlanetGen/AVPGTerrainMap.h), then reads it back and compares every height.

#include "PlanetGen/AVPGTerrainMap.h"

#include <cstdio>
#include <string>
#include <vector>

namespace
{
	bool ReadFile(const std::string& Name, std::vector<uint8_t>& Out)
	{
		std::FILE* F = std::fopen(Name.c_str(), "rb");
		if (!F)
		{
			std::printf("cannot read %s\n", Name.c_str());
			return false;
		}
		uint8_t Buffer[65536];
		for (size_t N; (N = std::fread(Buffer, 1, sizeof(Buffer), F)) > 0;)
		{
			Out.insert(Out.end(), Buffer, Buffer + N);
		}
		std::fclose(F);
		return true;
	}
} // namespace

int main(int Argc, char** Argv)
{
	using namespace AV::PlanetGen;
	if (Argc != 3)
	{
		std::printf("av_map_bake <work folder> <out.avmap>\n");
		return 2;
	}
	std::vector<uint8_t> Heights, Side;
	if (!ReadFile(std::string(Argv[1]) + "/heights.i16", Heights) || !ReadFile(std::string(Argv[1]) + "/side.bin", Side))
	{
		return 1;
	}
	uint32_t Dim[6];
	std::memcpy(Dim, Side.data(), sizeof(Dim));
	const size_t Texels = static_cast<size_t>(Dim[0]) * Dim[1];
	if (Heights.size() != Texels * 2)
	{
		std::printf("heights.i16 has the wrong size\n");
		return 1;
	}
	std::vector<int16_t> Codes(Texels);
	std::memcpy(Codes.data(), Heights.data(), Heights.size());

	TerrainMap::Header Hd{};
	std::memcpy(Hd.Magic, "AVTM", 4);
	Hd.Version = 1;
	Hd.Width = Dim[0];
	Hd.Height = Dim[1];
	Hd.Strips = 32;
	Hd.Lakes = Dim[2];
	Hd.Runs = Dim[3];
	Hd.MoistureWidth = Dim[4];
	Hd.MoistureHeight = Dim[5];

	std::vector<uint8_t> Body;
	std::vector<uint32_t> Sizes;
	const size_t Rows = Hd.Height / Hd.Strips;
	for (size_t S = 0; S < Hd.Strips; ++S)
	{
		std::vector<uint8_t> Strip;
		MapCodec::Encode(Codes.data() + S * Rows * Hd.Width, static_cast<int32_t>(Hd.Width), static_cast<int32_t>(Rows), Strip);
		Sizes.push_back(static_cast<uint32_t>(Strip.size()));
		Body.insert(Body.end(), Strip.begin(), Strip.end());
	}
	std::vector<uint8_t> Out;
	auto Add = [&Out](const void* Data, size_t Size)
	{
		const uint8_t* Bytes = static_cast<const uint8_t*>(Data);
		Out.insert(Out.end(), Bytes, Bytes + Size);
	};
	Add(&Hd, sizeof(Hd));
	Add(Sizes.data(), Sizes.size() * 4);
	Add(Side.data() + sizeof(Dim), Side.size() - sizeof(Dim));
	Add(Body.data(), Body.size());

	std::string Error;
	const std::shared_ptr<const TerrainMap> Map = TerrainMap::Load(Out.data(), Out.size(), &Error);
	if (!Map)
	{
		std::printf("reading back failed: %s\n", Error.c_str());
		return 1;
	}
	for (size_t I = 0; I < Texels; ++I)
	{
		if (Map->Code(static_cast<int32_t>(I % Hd.Width), static_cast<int32_t>(I / Hd.Width)) != Codes[I])
		{
			std::printf("texel %zu differs after reading back\n", I);
			return 1;
		}
	}
	std::FILE* F = std::fopen(Argv[2], "wb");
	if (!F || std::fwrite(Out.data(), 1, Out.size(), F) != Out.size() || std::fclose(F) != 0)
	{
		std::printf("cannot write %s\n", Argv[2]);
		return 1;
	}
	std::printf("%s: %.1f MB, heights %.1f to %.1f m, %d lakes, %zu lake blocks\n", Argv[2], static_cast<double>(Out.size()) / 1.0e6, Map->MinHeight(), Map->MaxHeight(),
		Map->NumLakes(), Map->LakeBlocks().size());
	return 0;
}
