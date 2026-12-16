// Copyright AetherVoxel. All rights reserved.
//
// Reports AVFlight's ground contacts and air wash to IAVSurfaceTrails (AVRender draws them):
//   gear legs with wheels  -> Wheel tracks (one continuous track per leg, keyed by owner + index)
//   gear legs without      -> Pad imprints (saucer landing pads)
//   hull points            -> Skid gouges (belly landings, tail strikes)
// Called after every fixed step. Cheap when nothing touches: one registry lookup.

#pragma once

#include "CoreMinimal.h"
#include "AVCoreConversions.h"
#include "Contracts/AVSurfaceTrails.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVFlightModel.h"
#include "Services/AVServiceRegistry.h"

namespace AV::FlightTrails
{
	inline IAVSurfaceTrails* Get(const UObject* Ctx)
	{
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(Ctx);
		return Registry ? Registry->Get<IAVSurfaceTrails>() : nullptr;
	}

	inline void EmitContacts(IAVSurfaceTrails& Trails, const UAVFrameSubsystem& Frames, const AV::Flight::ContactSpec* Specs,
		const AV::Flight::ContactState* States, int32 Num, const AV::DVec3& Position, const AV::DQuat& Q, const AV::DVec3& Vel, uint64 KeyBase)
	{
		const AV::DVec3 Up = Position.Normalized();
		AV::DVec3 Fwd = Vel - Up * AV::Dot(Vel, Up);
		if (Fwd.LengthSquared() < 0.01)
		{
			Fwd = Q.Rotate(AV::DVec3{1.0, 0.0, 0.0});
		}
		for (int32 I = 0; I < Num; ++I)
		{
			const AV::Flight::ContactSpec& S = Specs[I];
			const AV::Flight::ContactState& St = States[I];
			if (!St.bInContact || St.Force <= 0.0)
			{
				continue;
			}
			// Where the ray met the ground: strut top + direction x (length - compression).
			const AV::DVec3 Point = Position + Q.Rotate(S.Attach) + Q.Rotate(S.Dir) * (S.Length - St.Compression);
			FAVSurfaceContact C;
			C.Position = Frames.FrameLocalToEngine(Point);
			C.Forward = AV::ToFVector(Fwd);
			C.LoadN = float(St.Force);
			C.Key = (KeyBase << 6) | uint64(I);
			if (S.Kind == AV::Flight::ContactKind::Hull)
			{
				C.Kind = EAVSurfaceContactKind::Skid;
				C.WidthM = 0.6f;
				C.LengthM = 0.8f;
			}
			else if (S.WheelRadius > 0.01)
			{
				C.Kind = EAVSurfaceContactKind::Wheel;
				C.WidthM = float(FMath::Clamp(S.WheelRadius * 0.55, 0.1, 0.6));
				// Tyre footprint length grows with deflection; ~0.4 r on a light aircraft tyre.
				C.LengthM = float(FMath::Max(0.08, S.WheelRadius * 0.4));
			}
			else
			{
				C.Kind = EAVSurfaceContactKind::Pad;
				C.WidthM = 0.9f; // keyed: the trail system prints a resting pad once, not every step
			}
			Trails.AddContact(C);
		}
	}
} // namespace AV::FlightTrails
