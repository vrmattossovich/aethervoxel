// Copyright AetherVoxel. All rights reserved.

#include "AVAircraftSpec.h"

namespace
{
	AV::DVec3 ToD(const FVector& V) { return {V.X, V.Y, V.Z}; }
	FVector ToF(const AV::DVec3& V) { return FVector(V.X, V.Y, V.Z); }
	constexpr double D2R = AV::Flight::DegToRad;
	constexpr double R2D = AV::Flight::RadToDeg;
}

FAVContactPoint FAVContactPoint::FromPure(const AV::Flight::ContactSpec& C)
{
	FAVContactPoint P;
	P.Kind = C.Kind == AV::Flight::ContactKind::Gear ? EAVContactKind::Gear : EAVContactKind::Hull;
	P.Attach = ToF(C.Attach);
	P.Direction = ToF(C.Dir);
	P.Length = C.Length;
	P.WheelRadius = C.WheelRadius;
	P.Stiffness = C.Stiffness;
	P.Damping = C.Damping;
	P.ReboundDampingScale = C.ReboundDampingScale;
	P.MaxCompression = C.MaxCompression;
	P.RollingFriction = C.RollingFriction;
	P.BrakeFriction = C.BrakeFriction;
	P.LateralFriction = C.LateralFriction;
	P.CrashSpeed = C.CrashSpeed;
	P.bSteerable = C.bSteerable;
	P.bBraked = C.bBraked;
	return P;
}

AV::Flight::ContactSpec FAVContactPoint::ToPure() const
{
	AV::Flight::ContactSpec C;
	C.Kind = Kind == EAVContactKind::Gear ? AV::Flight::ContactKind::Gear : AV::Flight::ContactKind::Hull;
	C.Attach = ToD(Attach);
	C.Dir = ToD(Direction.GetSafeNormal(UE_SMALL_NUMBER, FVector(0, 0, -1)));
	C.Length = Length;
	C.WheelRadius = WheelRadius;
	C.Stiffness = Stiffness;
	C.Damping = Damping;
	C.ReboundDampingScale = ReboundDampingScale;
	C.MaxCompression = MaxCompression;
	C.RollingFriction = RollingFriction;
	C.BrakeFriction = BrakeFriction;
	C.LateralFriction = LateralFriction;
	C.CrashSpeed = CrashSpeed;
	C.bSteerable = bSteerable;
	C.bBraked = bBraked;
	return C;
}

UAVAircraftSpec::UAVAircraftSpec()
{
	const AV::Flight::AircraftSpec D = AV::Flight::MakeLightSportSpec();
	EmptyMass = D.EmptyMass;
	FuelCapacity = D.FuelCapacity;
	Inertia = ToF(D.Inertia);
	WingArea = D.WingArea;
	Span = D.Span;
	Chord = D.Chord;

	CLalpha = D.Aero.CLalpha;
	ZeroLiftAngleDeg = D.Aero.Alpha0 * R2D;
	StallAngleDeg = D.Aero.AlphaStall * R2D;
	CD0 = D.Aero.CD0;
	OswaldEfficiency = D.Aero.OswaldEfficiency;
	GearCD = D.Aero.GearCD;
	Cm0 = D.Aero.Cm0;
	CmAlpha = D.Aero.CmAlpha;
	CmQ = D.Aero.CmQ;
	CmElevator = D.Aero.CmElevator;
	ClBeta = D.Aero.ClBeta;
	ClP = D.Aero.ClP;
	ClAileron = D.Aero.ClAileron;
	CYbeta = D.Aero.CYbeta;
	CnBeta = D.Aero.CnBeta;
	CnR = D.Aero.CnR;
	CnRudder = D.Aero.CnRudder;
	MaxElevatorDeg = D.Aero.MaxElevator * R2D;
	MaxAileronDeg = D.Aero.MaxAileron * R2D;
	MaxRudderDeg = D.Aero.MaxRudder * R2D;

	StaticThrust = D.Engine.StaticThrust;
	ThrustZeroSpeed = D.Engine.ThrustZeroSpeed;
	DensityExponent = D.Engine.DensityExponent;
	SpoolTime = D.Engine.SpoolTime;
	FuelBurnAtFull = D.Engine.FuelBurnAtFull;
	RcsTorque = ToF(D.Rcs.MaxTorque);

	MaxRollRateDeg = D.Fbw.MaxRollRate * R2D;
	MaxPitchRateDeg = D.Fbw.MaxPitchRate * R2D;
	PitchUpLimitDeg = D.Fbw.PitchUpLimit * R2D;
	BankLimitDeg = D.Fbw.BankLimit * R2D;

	MaxSteerAngleDeg = D.MaxSteerAngle * R2D;
	GearTransitTime = D.GearTransitTime;
	for (int32 I = 0; I < D.NumContacts; ++I)
	{
		Contacts.Add(FAVContactPoint::FromPure(D.Contacts[I]));
	}
}

AV::Flight::AircraftSpec UAVAircraftSpec::ToPure() const
{
	AV::Flight::AircraftSpec S = AV::Flight::MakeLightSportSpec();
	S.EmptyMass = EmptyMass;
	S.FuelCapacity = FuelCapacity;
	S.Inertia = ToD(Inertia.ComponentMax(FVector(1.0)));
	S.WingArea = WingArea;
	S.Span = Span;
	S.Chord = Chord;

	S.Aero.CLalpha = CLalpha;
	S.Aero.Alpha0 = ZeroLiftAngleDeg * D2R;
	S.Aero.AlphaStall = StallAngleDeg * D2R;
	S.Aero.CD0 = CD0;
	S.Aero.OswaldEfficiency = FMath::Max(0.1, OswaldEfficiency);
	S.Aero.GearCD = GearCD;
	S.Aero.Cm0 = Cm0;
	S.Aero.CmAlpha = CmAlpha;
	S.Aero.CmQ = CmQ;
	S.Aero.CmElevator = CmElevator;
	S.Aero.ClBeta = ClBeta;
	S.Aero.ClP = ClP;
	S.Aero.ClAileron = ClAileron;
	S.Aero.CYbeta = CYbeta;
	S.Aero.CnBeta = CnBeta;
	S.Aero.CnR = CnR;
	S.Aero.CnRudder = CnRudder;
	S.Aero.MaxElevator = MaxElevatorDeg * D2R;
	S.Aero.MaxAileron = MaxAileronDeg * D2R;
	S.Aero.MaxRudder = MaxRudderDeg * D2R;

	S.Engine.StaticThrust = StaticThrust;
	S.Engine.ThrustZeroSpeed = ThrustZeroSpeed;
	S.Engine.DensityExponent = DensityExponent;
	S.Engine.SpoolTime = SpoolTime;
	S.Engine.FuelBurnAtFull = FuelBurnAtFull;
	S.Rcs.MaxTorque = ToD(RcsTorque);

	S.Fbw.MaxRollRate = MaxRollRateDeg * D2R;
	S.Fbw.MaxPitchRate = MaxPitchRateDeg * D2R;
	S.Fbw.PitchUpLimit = PitchUpLimitDeg * D2R;
	S.Fbw.BankLimit = BankLimitDeg * D2R;

	S.MaxSteerAngle = MaxSteerAngleDeg * D2R;
	S.GearTransitTime = GearTransitTime;
	S.NumContacts = 0;
	for (const FAVContactPoint& C : Contacts)
	{
		S.AddContact(C.ToPure());
	}
	return S;
}
