// Which instanced plant components are worth a proxy, from their distance and their draw distance. Engine-free.
#pragma once

namespace AV::Vegetation
{
	/**
	 * Instances fade out at the draw distance, but a component whose every instance is past it still
	 * costs the render thread relevance, shadow and ray-tracing setup. Such a component can be hidden
	 * without any visible change, because it is shown again ShowMarginM before its first instance is
	 * due. The wider hide margin keeps a component on the edge from flipping back and forth.
	 */
	constexpr double ShowMarginM = 8.0;
	constexpr double HideMarginM = 16.0;

	/** NearestM: camera to the closest point of the component's bounds. CullM <= 0: no draw distance. */
	constexpr bool WantsDraw(bool bDrawnNow, double NearestM, double CullM)
	{
		return CullM <= 0.0 || NearestM < CullM + (bDrawnNow ? HideMarginM : ShowMarginM);
	}

	/** Trees are never drawn farther than this for height's sake: the generated ones' own distance. */
	constexpr double MaxTreeReachM = 5000.0;

	/**
	 * How much farther trees are drawn from the air than from the ground, where the nearest ones hide
	 * the rest: 1 up to 40 m above the ground, then in proportion to height, twice as far at 250 m, up
	 * to MaxReach. Moves in quarter steps, and a step holds until the height asks for 0.2 more or less
	 * than it, so level flight does not flip it (each change touches every tree component).
	 */
	constexpr double AirReach(double Now, double HeightM, double MaxReach)
	{
		const double Top = MaxReach > 1.0 ? MaxReach : 1.0;
		const double Raw = 1.0 + (HeightM > 40.0 ? (HeightM - 40.0) / 210.0 : 0.0);
		const double Want = Raw < Top ? Raw : Top;
		const double Off = Want > Now ? Want - Now : Now - Want;
		if (Off < 0.2 && Now <= Top && !(Want == 1.0 || Want == Top))
		{
			return Now;
		}
		const double Step = double(int((Want - 1.0) * 4.0 + 0.5)) * 0.25 + 1.0;
		return Step < Top ? Step : Top;
	}

	/** Draw distance of a tree, given its own and the reach. */
	constexpr double TreeCull(double CullM, double Reach)
	{
		const double Far = CullM * Reach < MaxTreeReachM ? CullM * Reach : MaxTreeReachM;
		return CullM <= 0.0 || Far < CullM ? CullM : Far;
	}

	/**
	 * Ground cover is spread over Bands draw distances, evenly from half of the full one up to all of it. Every
	 * tuft belongs to one by its hash, so the cover thins out over the outer half instead of ending at a ring.
	 */
	constexpr double BandReach(int Band, int Bands)
	{
		return Bands <= 1 ? 1.0 : 0.5 + 0.5 * double(Band) / double(Bands - 1);
	}

	/**
	 * How far ahead of its draw distance a cluster's ground cover is made. Chunks of the finest detail reach twice as
	 * far as grass is drawn, and a cluster is rebuilt for each of its chunks as they arrive, so making it with them cost
	 * several times what is ever seen. Two seconds of travel, so that it is there in time.
	 */
	constexpr double CoverMargin(double SpeedMs)
	{
		const double M = 20.0 + 2.0 * SpeedMs;
		return M < 150.0 ? M : 150.0;
	}

	/** Ground cover of a cluster whose nearest edge is this far away: made, or (well past that) given up again. */
	constexpr bool WantsCover(bool bHasIt, double NearestM, double ReachM, double MarginM)
	{
		return NearestM < ReachM + MarginM + (bHasIt ? 40.0 : 0.0);
	}

	/**
	 * The reach a tree is made for, given the reach it is drawn at now: from the air half a step more, because the next
	 * step of a climb asks for a wide ring of trees at once. On the ground nothing is made ahead.
	 */
	constexpr double MadeReach(double Reach, double MaxReach)
	{
		const double Ahead = Reach > 1.0 ? Reach + 0.5 : Reach;
		return Ahead < MaxReach ? Ahead : (Reach > MaxReach ? Reach : MaxReach);
	}

	/**
	 * How far a chunk's plants can stand from its anchor, the middle of its lower face: half a diagonal to the side and
	 * a whole width up.
	 */
	constexpr double PlantSpread(double ChunkM) { return 1.25 * ChunkM; }
} // namespace AV::Vegetation
