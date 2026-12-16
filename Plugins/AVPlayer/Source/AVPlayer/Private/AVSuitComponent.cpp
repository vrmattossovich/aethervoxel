// Copyright AetherVoxel. All rights reserved.

#include "AVSuitComponent.h"

UAVSuitComponent::UAVSuitComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UAVSuitComponent::UpdateSuit(const FAVEnvironmentSample& Env, double GravityMs2, float Dt, float Exertion, const AV::Player::SuitParams& Params,
	const AV::Player::SuitWater& Water)
{
	if (!bInitialised)
	{
		State.O2Seconds = Params.O2CapacitySeconds;
	}

	const AV::Player::SuitReadoutValues V = State.Step(Params, GravityMs2, Env.Pressure, Env.Temperature, Dt, Exertion, Water);

	const FAVSuitReadout Previous = Readout;
	Readout.GravityG = static_cast<float>(V.GravityG);
	Readout.PressureKPa = static_cast<float>(V.PressureKPa);
	Readout.TemperatureC = static_cast<float>(V.TemperatureC);
	Readout.O2Fraction = static_cast<float>(V.O2Fraction);
	Readout.O2SecondsRemaining = static_cast<float>(V.O2SecondsRemaining);
	Readout.bBreathable = V.bBreathable;
	Readout.bHelmetSealed = V.bHelmetSealed;
	Readout.bO2Warning = V.bO2Warning;
	Readout.bTemperatureWarning = V.bTemperatureWarning;
	Readout.bSubmerged = V.bSubmerged;
	Readout.DepthM = static_cast<float>(V.DepthM);
	Readout.MaxDepthM = static_cast<float>(V.MaxDepthM);
	Readout.bDepthWarning = V.bDepthWarning;

	if (!bInitialised || Previous.bO2Warning != Readout.bO2Warning || Previous.bTemperatureWarning != Readout.bTemperatureWarning
		|| Previous.bDepthWarning != Readout.bDepthWarning)
	{
		OnWarningsChanged.Broadcast(Readout.bO2Warning, Readout.bTemperatureWarning);
	}
	if (!bInitialised || Previous.bHelmetSealed != Readout.bHelmetSealed)
	{
		OnHelmetSealChanged.Broadcast(Readout.bHelmetSealed);
	}
	bInitialised = true;
}
