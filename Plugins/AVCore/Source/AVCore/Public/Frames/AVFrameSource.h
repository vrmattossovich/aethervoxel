// Copyright AetherVoxel. All rights reserved.
//
// IAVFrameSource — native (non-UObject) description of one body's reference frame.
//
// AVOrbital provides the real sources (Keplerian rails); WS0 ships FAVSimpleBodyFrameSource,
// a circular-orbit + spin stand-in, so every other workstream can run a planet + moon today.
// All frames are children of the System frame (star at the origin).

#pragma once

#include "CoreMinimal.h"
#include "Pure/AVFrames.h"
#include "Pure/AVEnvironmentModel.h"

class AVCORE_API IAVFrameSource
{
public:
	virtual ~IAVFrameSource() = default;

	/** Frame state relative to the System frame at universal time T. Must be pure in T. */
	virtual AV::FrameState Evaluate(double UniversalTime) const = 0;

	/** Radius (m) inside which this body dominates gravity. <= 0 for the System frame itself. */
	virtual double GetSphereOfInfluence() const = 0;

	/** Analytic environment for the body, or null for empty space. */
	virtual const AV::BodyEnvironmentModel* GetEnvironmentModel() const { return nullptr; }
};

/** The System frame: the star at the origin, non-rotating. Active in deep space. */
class AVCORE_API FAVSystemFrameSource final : public IAVFrameSource
{
public:
	virtual AV::FrameState Evaluate(double) const override { return {}; }
	virtual double GetSphereOfInfluence() const override { return 0.0; }
};

/** WS0 stand-in: circular orbit around a parent source (or the star) plus spin. */
class AVCORE_API FAVSimpleBodyFrameSource final : public IAVFrameSource
{
public:
	FAVSimpleBodyFrameSource(const AV::CircularOrbit& InOrbit, const AV::BodySpin& InSpin, const AV::BodyEnvironmentModel& InEnv,
		double InSoi, TSharedPtr<const IAVFrameSource> InParent = nullptr)
		: Orbit(InOrbit), Spin(InSpin), Env(InEnv), Soi(InSoi), Parent(MoveTemp(InParent)) {}

	virtual AV::FrameState Evaluate(double T) const override
	{
		AV::KinematicState O = Orbit.At(T);
		if (Parent.IsValid())
		{
			const AV::FrameState P = Parent->Evaluate(T);
			O.Position += P.Origin;
			O.Velocity += P.Velocity;
		}
		return AV::MakeBodyFrame(O, Spin, T);
	}

	virtual double GetSphereOfInfluence() const override { return Soi; }
	virtual const AV::BodyEnvironmentModel* GetEnvironmentModel() const override { return &Env; }

private:
	AV::CircularOrbit Orbit;
	AV::BodySpin Spin;
	AV::BodyEnvironmentModel Env;
	double Soi;
	TSharedPtr<const IAVFrameSource> Parent;
};
