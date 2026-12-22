// Copyright AetherVoxel. All rights reserved.

#include "AVPlayerTuning.h"
#include "Pure/AVPlayerMath.h"

UAVPlayerTuning::UAVPlayerTuning()
{
	// Strong push-off, easing into top speed, slight drag above it (downhill, sprint release).
	FRichCurve* Accel = AccelerationBySpeed.GetRichCurve();
	Accel->AddKey(0.0f, 1.5f);
	Accel->AddKey(0.6f, 1.0f);
	Accel->AddKey(1.0f, 0.55f);
	Accel->AddKey(1.3f, 0.4f);

	FRichCurve* Fov = FieldOfViewBoostBySpeed.GetRichCurve();
	Fov->AddKey(0.0f, 0.0f);
	Fov->AddKey(0.6f, 0.0f);
	Fov->AddKey(1.0f, 4.0f);
}

float UAVPlayerTuning::EvalCurve(const FRuntimeFloatCurve& Curve, float X, float Default)
{
	const FRichCurve* Rich = Curve.GetRichCurveConst();
	return (Rich && Rich->GetNumKeys() > 0) ? Rich->Eval(X, Default) : Default;
}

AV::Player::SuitParams UAVPlayerTuning::MakeSuitParams() const
{
	AV::Player::SuitParams P;
	P.O2CapacitySeconds = O2CapacitySeconds;
	P.MinBreathablePressurePa = MinBreathablePressureKPa * 1000.0;
	P.RefillRate = O2RefillRate;
	P.ComfortMinK = ComfortMinC + 273.15;
	P.ComfortMaxK = ComfortMaxC + 273.15;
	P.MaxDepthM = SuitMaxDepth;
	return P;
}

AV::Water::DiverParams UAVPlayerTuning::MakeDiverParams() const
{
	AV::Water::DiverParams P;
	P.Mass = FMath::Max(DiverMass, 1.0f);
	P.GasVolumeSurface = FMath::Max(DiverGasLitres, 0.0f) * 0.001;
	P.CruiseSpeed = SwimSpeed * 0.01;
	P.SprintSpeed = FMath::Max(SwimSprintSpeed, SwimSpeed) * 0.01;
	return AV::Water::WithNeutralDepth(P, NeutralDepth);
}

AV::Water::SwimModeParams UAVPlayerTuning::MakeSwimModeParams() const
{
	AV::Water::SwimModeParams P;
	P.EnterWadeDepth = SwimEnterWadeDepth * 0.01;
	P.ExitWadeDepth = FMath::Min(SwimExitWadeDepth, SwimEnterWadeDepth) * 0.01;
	return P;
}
