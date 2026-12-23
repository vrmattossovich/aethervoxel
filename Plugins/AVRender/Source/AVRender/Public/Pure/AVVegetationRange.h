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
} // namespace AV::Vegetation
