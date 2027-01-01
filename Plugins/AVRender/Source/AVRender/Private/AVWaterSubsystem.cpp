// Copyright AetherVoxel. All rights reserved.

#include "AVWaterSubsystem.h"
#include "AVRenderSettings.h"
#include "AVSkySubsystem.h"
#include "Pure/AVUnderwaterLook.h"
#include "Pure/AVWaterMesh.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/Material.h"
#include "RHI.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

DECLARE_CYCLE_STAT(TEXT("Water update"), STAT_AV_WaterUpdate, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<bool> CVarWaterEnable(TEXT("AV.Water.Enable"), true, TEXT("Draw the active body's ocean and lakes."));
static TAutoConsoleVariable<bool> CVarWaterLakes(TEXT("AV.Water.Lakes"), true, TEXT("Draw lakes."));
static TAutoConsoleVariable<bool> CVarLakeWater(TEXT("AV.Water.LakeWater"), true,
	TEXT("Lakes, and ponds at sea level with no way to the sea, hold lake water (dark olive-brown) without the sea's swell in the\n")
	TEXT("distance. 0 = sea water, as before."));
static TAutoConsoleVariable<float> CVarLakeRadius(TEXT("AV.Water.LakeSearchKm"), 12.0f, TEXT("Lake search radius on the ground (km); grows with altitude."));
static TAutoConsoleVariable<float> CVarPoolRadius(TEXT("AV.Water.PoolSearchM"), 900.0f,
	TEXT("Water of marsh pools is drawn within this distance (m); farther off the ground carries its colour. 0 = none."));
static TAutoConsoleVariable<bool> CVarRipples(TEXT("AV.Water.Ripples"), true, TEXT("Interactive ripples, wakes and foam around the camera."));
static TAutoConsoleVariable<float> CVarSprayVisualScale(TEXT("AV.Water.SprayVisualScale"), 10.0f,
	TEXT("Each simulated spray drop is drawn this many times its radius (a clump of spray, visible at a distance); clumps are at least 6 cm."));
static TAutoConsoleVariable<int32> CVarLakesPerFrame(TEXT("AV.Water.LakesPerFrame"), 2, TEXT("New lakes, or sheets of a large one, drawn per frame."));
static TAutoConsoleVariable<int32> CVarLakeTrim(TEXT("AV.Water.LakeTrim"), 48,
	TEXT("Clip lake discs where they would spill over ground lower than the lake outside its basin (a sea beach next to a lake above sea level): ")
	TEXT("surface queries per frame for the check; 0 = off."));
static TAutoConsoleVariable<int32> CVarCpuWaveTime(TEXT("AV.Water.CpuWaveTime"), 1,
	TEXT("Water materials take their wave clock from the world time the physics uses (WaveTime parameter) instead of the engine Time node: the drawn surface, the swum surface and the underwater view's side test then cannot drift apart. 0 = engine Time node (before PR 44)."));
static TAutoConsoleVariable<int32> CVarLateUnderwater(TEXT("AV.Water.LateUnderwater"), 1,
	TEXT("Set up the underwater view after the camera's final position for the frame (world post-actor tick); 0 = from the water subsystem's tick, which can see the previous frame's camera."));
static TAutoConsoleVariable<int32> CVarTexOriginFromBounds(TEXT("AV.Water.TexOriginFromBounds"), 1,
	TEXT("Water texture-space origin (custom primitive data 8-10) = the frame-local position of the mesh's bounds centre, the point the material's ObjectPositionWS node returns; ")
	TEXT("the drawn waves then sit where the swimmer and the camera feel them. 0 = the mesh origin (before PR 44): the drawn waves were shifted against the physics by the ")
	TEXT("origin-to-bounds-centre offset, and a camera floating in a trough could end up under the drawn surface, which is one-sided (the surface vanished)."));
static TAutoConsoleVariable<float> CVarLogFrames(TEXT("AV.Water.LogFrames"), 0.0f,
	TEXT("Log the camera against the water every frame for this many seconds: camera depth (waves and mean), the lens side the underwater view will take, its weight, ocean visibility, world and real time."));
static TAutoConsoleVariable<float> CVarMinReflectDeg(TEXT("AV.Water.MinReflectDeg"), 5.0f,
	TEXT("Water reflections are kept at least this many degrees above the horizon: near-level rays hit the shore, which has no Lumen ")
	TEXT("surface cache and reflects black (calm sea seen from a beach)."));
static TAutoConsoleVariable<bool> CVarSprayDraw(TEXT("AV.Water.SprayDraw"), true,
	TEXT("Draw the spray (0 = simulate only: splashes, ripples and sound stay; for measuring the draw cost)."));
static TAutoConsoleVariable<int32> CVarReflectionHitLighting(TEXT("AV.Water.ReflectionHitLighting"), 0,
	TEXT("Lumen hit lighting for reflections near water. 0 = leave r.Lumen.HardwareRayTracing.LightingMode alone, ")
	TEXT("1 = switch to hit lighting for reflections (mode 1) while the camera is within 1.5 km of the sea or a lake, ")
	TEXT("2 = always. The voxel terrain has no Lumen surface cache cards, so with surface-cache lighting the ")
	TEXT("far-water reflection rays that hit terrain could come back dark. Off by default: Kanpeki round 4 found it ")
	TEXT("did not change the black far field at the beach and cost ~35 fps there (render-thread Draw time)."));
// Dark-beach hunt (Kanpeki, PR 28): split what the water material reads from the ripple texture.
static TAutoConsoleVariable<bool> CVarRippleShading(TEXT("AV.Water.RippleShading"), true,
	TEXT("Let the water material read the ripple texture at all (0: the simulation runs, the surface ignores it)."));
static TAutoConsoleVariable<float> CVarRippleNormals(TEXT("AV.Water.RippleNormals"), 1.0f, TEXT("Scale of the ripple texture's slope on the water's normals (0 = off)."));
static TAutoConsoleVariable<int32> CVarRippleModel(TEXT("AV.Water.RippleModel"), 1,
	TEXT("Ripple propagation: 1 = dispersive gravity ripples (each wavelength at its own speed: a splash spreads a train of rings, a wader a Kelvin wake), 0 = the old single-speed wave equation. Changing it clears the field."));
static TAutoConsoleVariable<float> CVarRippleCaustics(TEXT("AV.Water.RippleCaustics"), 0.0f,
	TEXT("Gain of the ripple caustics on the bed seen through the water (crests gather the sun into bright bands, troughs spread it): how rings show in clear shallows. ")
	TEXT("1 = the thin-lens estimate on the simulated field; 2 stands in for the curvature of ripples shorter than the 25 cm cells, which the field cannot hold. ")
	TEXT("Off (0) by default: the 25 cm field can only give smooth glows a metre wide, and light of their own that shines in the shade of a cloud too."));
static TAutoConsoleVariable<float> CVarRippleStepHz(TEXT("AV.Water.RippleStepHz"), 60.0f,
	TEXT("Ripple field steps per second (30-120). 30 halves the step's cost (the dispersive scheme stays stable to ~100 ms steps); the ripples then move in 33 ms jumps."));
static TAutoConsoleVariable<float> CVarCausticCrisp(TEXT("AV.Water.CausticCrisp"), 1.8f,
	TEXT("Sharpening of the ripple caustics' bright bands (the excess light raised to this power around 0.5): narrows them toward the crest lines the 25 cm field blurs. 1 = the soft, wide bands of PR 40 round 2."));
static TAutoConsoleVariable<float> CVarCausticTint(TEXT("AV.Water.CausticTint"), 1.0f,
	TEXT("Colour of the bed under the caustic bands: 1 = sand, 0 = grey (PR 40 round 2's milky white)."));
static TAutoConsoleVariable<float> CVarCausticFresnel(TEXT("AV.Water.CausticFresnel"), 1.0f,
	TEXT("Caustic bands seen through the surface: dimmed by its transmittance (1 - Fresnel) and the slant path up. 1 = on; 0 = PR 40's bands at full strength at every angle (a bright turquoise sheet a few metres out at a low eye)."));
static TAutoConsoleVariable<float> CVarDebugCaustics(TEXT("AV.Water.DebugCaustics"), 0.0f,
	TEXT("Draw the ripple caustic pattern unlit over the water: red = brighter bed, blue = darker, grey = none (scale)."));
static TAutoConsoleVariable<float> CVarRippleFoam(TEXT("AV.Water.RippleFoam"), 1.0f, TEXT("Scale of the ripple texture's foam on the water (0 = off)."));
static TAutoConsoleVariable<float> CVarFoamOpacity(TEXT("AV.Water.FoamOpacity"), 0.0f,
	TEXT("A/B only: scale of the old foam -> Single Layer Water opacity term (1 = as before PR 28's fix). Opacity shuts the water volume off, so wake foam made the beach sea unlit; foam now whitens through scattering."));
static TAutoConsoleVariable<float> CVarDebugFlat(TEXT("AV.Water.DebugFlat"), 0.0f,
	TEXT("Debug: paint the ocean and lakes flat glowing magenta at this emissive strength (e.g. 20000; 0 = off), to see where the water mesh is drawn."));
// Wake look (Kanpeki, PR 28 follow-up): the wake read as a broad milky wash with no rings.
static TAutoConsoleVariable<float> CVarFoamCrisp(TEXT("AV.Water.FoamCrisp"), 1.0f,
	TEXT("Break foam up into crisp froth (1) instead of a smooth haze (0): thin foam leaves clear water, thick foam is white patches."));
static TAutoConsoleVariable<float> CVarWakeFoamWidth(TEXT("AV.Water.WakeFoamWidth"), float(AV::Water::WakeFoamWidthDefault),
	TEXT("Wake froth radius as a fraction of the push radius (1 = as wide as the rings' source; foam per metre of track is kept)."));
static TAutoConsoleVariable<float> CVarWakePush(TEXT("AV.Water.WakePush"), 1.6f,
	TEXT("Scale of the push a body cutting the surface gives the ripples (ring height). Kanpeki, PR 34 round 2: 1 left rings too faint to see (slope ~0.05), 3 broke the reflections up into dark blotches (slope ~0.15)."));
static TAutoConsoleVariable<int32> CVarFoamMode(TEXT("AV.Water.FoamMode"), 1,
	TEXT("How froth whitens the water: 0 = not drawn, 1 = the froth covers the water (opacity) as base colour lit by the engine (default: ")
	TEXT("no clipping, holes kept; Kanpeki PR 34 round 5), 2 = covered and drawn as emissive lit by an estimate of sun + sky (clipped near the eye: the estimate ran brighter than the engine's lighting)."));
static TAutoConsoleVariable<float> CVarWaterSpecular(TEXT("AV.Water.Specular"), 0.25f,
	TEXT("Water specular (UE Specular; 0.25 = F0 0.02, water's real reflectance at normal incidence). It was 0.5 (F0 0.04), which doubled the sun's glint under the eye."));
static TAutoConsoleVariable<float> CVarFoamAlbedo(TEXT("AV.Water.FoamAlbedo"), 0.6f,
	TEXT("Albedo of the froth in FoamMode 2 (lit by the sun and sky). Kanpeki, PR 34 round 4: 0.75 clipped to white near the eye."));
static TAutoConsoleVariable<float> CVarFoamSkyFill(TEXT("AV.Water.FoamSkyFill"), 1.5f,
	TEXT("Sky light on the froth in FoamMode 1, as a share of the estimate (the engine gives water's base colour none, so froth lit by the sun alone was beige). 0 = none."));
static TAutoConsoleVariable<float> CVarDebugFoam(TEXT("AV.Water.DebugFoam"), 0.0f,
	TEXT("Debug: draw the water as unlit, exposure-independent foam colours - red = the field's foam, green = the froth drawn, dark blue = none (1 = on)."));
static TAutoConsoleVariable<float> CVarMinRoughness(TEXT("AV.Water.MinRoughness"), 0.08f,
	TEXT("Roughness floor on the water: below it the sun's glint off ripples under the eye drew a few pixels at the sun's radiance, which bloom smeared into red-orange half-discs (PR 34)."));
static TAutoConsoleVariable<float> CVarSkyReflectionAbove(TEXT("AV.Water.SkyReflectionAbove"), 0.0f,
	TEXT("Metres above the water or ground from which water reflects the sky light, blurred by its waves, instead of Lumen's sharp mirror (r.Water.SingleLayer.Reflection 2). 0 = never (default): the two look so different that the whole sea changes at the switch."));
static TAutoConsoleVariable<float> CVarCoefficientScale(TEXT("AV.Water.CoefficientScale"), 0.01f,
	TEXT("Turns the water's absorption and scattering, given per metre, into what the engine's Single Layer Water takes (per centimetre). 1 = the old, a hundred times too dense water."));
static TAutoConsoleVariable<float> CVarMaxRoughness(TEXT("AV.Water.MaxRoughness"), 0.45f,
	TEXT("Highest roughness of the water, for waves too small to draw: the sun's glint and the sky light's reflection spread by it. Lumen's reflections stay a mirror (engine)."));
static TAutoConsoleVariable<float> CVarSprayNearFade(TEXT("AV.Water.SprayNearFade"), 0.6f,
	TEXT("Spray clumps closer to the eye than this (m) are not drawn, and nearer ones are kept small on screen: a 10x clump a hand's width from the lens filled the frame's edge."));
static TAutoConsoleVariable<float> CVarWetVisorDraw(TEXT("AV.Water.WetVisorDraw"), 1.0f,
	TEXT("Scale of the drops drawn running off the visor after surfacing (0 = none; elimination switch for the pale ovals)."));
static TAutoConsoleVariable<float> CVarMeniscusAbove(TEXT("AV.Water.MeniscusAbove"), 1.0f,
	TEXT("With the eye above the water, let the underwater view draw where the near view ray dips under a wave (the waterline across the lens; 0 = never)."));
static TAutoConsoleVariable<float> CVarViewEdgeClamp(TEXT("AV.Water.ViewEdgeClamp"), 1.0f,
	TEXT("Keep the underwater view's refracted scene lookups (visor drops, Snell's window) half a pixel inside the view. 0 = the old lookup, which read past the bottom edge (the red-orange glows along it)."));
static TAutoConsoleVariable<bool> CVarSpray(TEXT("AV.Water.Spray"), true, TEXT("Splash droplets."));
static TAutoConsoleVariable<bool> CVarUnderwater(TEXT("AV.Water.Underwater"), true, TEXT("Underwater post-process (absorption, caustics, light shafts, Snell's window)."));
static TAutoConsoleVariable<float> CVarForceChop(TEXT("AV.Water.ForceChop"), -1.0f, TEXT("Override the sea state (wave amplitude scale, 1 = moderate sea); -1 = follow the wind."));
static TAutoConsoleVariable<float> CVarColourBalance(TEXT("AV.Water.ColourBalance"), 1.0f,
	TEXT("How far the suit visor makes up for the colours water swallows, red above all, and thins the veil of scattered light (0 = the bare eye: everything turns blue-green within a few metres, 1 = full). It fades below 12 m, where no red is left to restore. Underwater view only."));
static TAutoConsoleVariable<float> CVarDepthDarkening(TEXT("AV.Water.DepthDarkening"), 0.4f,
	TEXT("Share of the daylight lost below 8 m that stays lost to the eye (0 = automatic exposure makes every depth equally bright, 1 = no adaptation)."));

namespace
{
	constexpr int32 RippleCells = 192;
	constexpr double RippleCellM = 0.25;
	constexpr int32 SprayCapacity = 600;

	/** Pawns farther than this from the camera neither ripple nor splash (nobody would see it). */
	constexpr double PawnScanRadiusM = 400.0;
} // namespace

/** One cap in Unreal layout (cm, relative to its origin). */
struct FAVCapUpload
{
	AV::DVec3 Origin;
	TArray<FVector> Vertices;
	TArray<FVector> Normals;
	TArray<int32> Triangles;
	TArray<FVector2D> UV0;
};

namespace
{
	void ToUpload(const AV::Render::SphereCapMesh& M, FAVCapUpload& Out)
	{
		Out.Origin = M.Origin;
		const int32 N = M.NumVertices();
		Out.Vertices.SetNumUninitialized(N);
		Out.Normals.SetNumUninitialized(N);
		Out.UV0.SetNumUninitialized(N);
		for (int32 I = 0; I < N; ++I)
		{
			const float* P = &M.Positions[size_t(3 * I)];
			const float* Nn = &M.Normals[size_t(3 * I)];
			Out.Vertices[I] = FVector(P[0], P[1], P[2]) * AV::MetresToUU;
			Out.Normals[I] = FVector(Nn[0], Nn[1], Nn[2]);
			Out.UV0[I] = FVector2D(P[0], P[1]); // metres; the water material uses world position anyway
		}
		// The pure layer winds counter-clockwise seen from above (right-handed); Unreal's front
		// faces use the opposite algebraic order (same flip as AVVoxel).
		Out.Triangles.SetNumUninitialized(int32(M.Indices.size()));
		for (int32 I = 0; I + 2 < Out.Triangles.Num(); I += 3)
		{
			Out.Triangles[I] = int32(M.Indices[size_t(I)]);
			Out.Triangles[I + 1] = int32(M.Indices[size_t(I + 2)]);
			Out.Triangles[I + 2] = int32(M.Indices[size_t(I + 1)]);
		}
	}

	/** Period: 1024 m is the terrain material's (AVVoxel). */
	float WrapMetres(double V, double P = 1024.0)
	{
		const double M = FMath::Fmod(V, P);
		return float(M < 0.0 ? M + P : M);
	}

	FLinearColor ToLinear(const AV::DVec3& V) { return FLinearColor(float(V.X), float(V.Y), float(V.Z), 0.0f); }
	FLinearColor ToLinear(const FVector& V) { return FLinearColor(float(V.X), float(V.Y), float(V.Z), 0.0f); }

	/** Cells per side of the inland map. */
	constexpr int32 InlandCells = 192;

	/** The water's optics, from sea (0) to lake (1). */
	AV::Water::Optics OpticsOf(double LakeShare)
	{
		AV::Water::Optics O;
		const AV::Water::Optics Lake = AV::Water::LakeOptics();
		O.Absorption = O.Absorption * (1.0 - LakeShare) + Lake.Absorption * LakeShare;
		O.Scattering = O.Scattering * (1.0 - LakeShare) + Lake.Scattering * LakeShare;
		return O;
	}
} // namespace

UAVWaterSubsystem* UAVWaterSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	return World ? World->GetSubsystem<UAVWaterSubsystem>() : nullptr;
}

bool UAVWaterSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVWaterSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVWaterSubsystem, STATGROUP_Tickables);
}

void UAVWaterSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	// The underwater view is set up after the camera's final position for the frame is known
	// (after every actor tick and the camera managers' update), not from the subsystem's tick,
	// which can read the previous frame's camera.
	PostActorTickHandle = FWorldDelegates::OnWorldPostActorTick.AddUObject(this, &UAVWaterSubsystem::OnPostActorTick);
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Ripples.Init(RippleCells, RippleCellM);
	Spray.Reserve(SprayCapacity);
	Spray.Seed(0xA11CEull);
}

void UAVWaterSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bResetRequested = true; });
		RebaseHandle = Bus->Subscribe<FAVOriginRebasedEvent>([this](const FAVOriginRebasedEvent&) { bOceanBuilt = false; bSprayAnchored = false; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetSurface::StaticClass())
			{
				bResetRequested = true;
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVWaterSubsystem::CollectOverlay);
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVWaterQuery>(this, NAME_None, AV::DefaultServicePriority);
		bServiceRegistered = true;
	}
	FActorSpawnParameters Params;
	Params.Name = TEXT("AV_Water");
	Params.ObjectFlags |= RF_Transient;
	WaterActor = InWorld.SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
	if (WaterActor)
	{
		USceneComponent* Root = NewObject<USceneComponent>(WaterActor, TEXT("Root"));
		WaterActor->SetRootComponent(Root);
		Root->RegisterComponent();
	}

	// Ripple texture: height (m), slope x, slope y, foam. Bilinear, clamped, linear colour.
	RippleTexture = UTexture2D::CreateTransient(RippleCells, RippleCells, PF_FloatRGBA, TEXT("AV_WaterRipples"));
	if (RippleTexture)
	{
		RippleTexture->SRGB = false;
		RippleTexture->Filter = TF_Bilinear;
		RippleTexture->AddressX = TA_Clamp;
		RippleTexture->AddressY = TA_Clamp;
		RippleTexture->CompressionSettings = TC_HDR;
		RippleTexture->NeverStream = true;
		RippleTexture->UpdateResource();
	}
	RippleTexels.SetNumZeroed(RippleCells * RippleCells);

	InlandTexture = UTexture2D::CreateTransient(InlandCells, InlandCells, PF_G8, TEXT("AV_InlandWater"));
	if (InlandTexture)
	{
		InlandTexture->SRGB = false;
		InlandTexture->Filter = TF_Bilinear;
		InlandTexture->AddressX = TA_Clamp;
		InlandTexture->AddressY = TA_Clamp;
		InlandTexture->CompressionSettings = TC_Grayscale;
		InlandTexture->NeverStream = true;
		InlandTexture->UpdateResource();
	}
}

void UAVWaterSubsystem::Deinitialize()
{
	FWorldDelegates::OnWorldPostActorTick.Remove(PostActorTickHandle);
	RestoreReflectionLighting();
	RestoreReflectionMode();
	if (bLakeQueryInFlight)
	{
		LakeQuery.Wait();
		bLakeQueryInFlight = false;
	}
	if (bPoolQueryInFlight)
	{
		PoolQuery.Wait();
		bPoolQueryInFlight = false;
	}
	DropInland();
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(RebaseHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	if (bServiceRegistered)
	{
		if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
		{
			Registry->Unregister<IAVWaterQuery>(this, NAME_None);
		}
		bServiceRegistered = false;
	}
	Super::Deinitialize();
}

bool UAVWaterSubsystem::CameraFrameLocal(AV::DVec3& Out) const
{
	const UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return false;
	}
	Out = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	return true;
}

double UAVWaterSubsystem::WorldTime() const
{
	// The material's Time node is the world's game time: the waves must use the same clock.
	const UWorld* World = GetWorld();
	return World ? double(World->GetTimeSeconds()) : 0.0;
}

UMaterialInterface* UAVWaterSubsystem::LoadMaterial(const TSoftObjectPtr<UMaterialInterface>& Path, const TCHAR* What)
{
	UMaterialInterface* M = Path.LoadSynchronous();
	if (!M)
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: %s material '%s' missing (run Tools/Editor/av_setup_environment.py); using WorldGridMaterial."),
			What, *Path.ToString());
		M = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial"));
	}
	return M;
}

void UAVWaterSubsystem::ResetBody()
{
	bResetRequested = false;
	if (bLakeQueryInFlight)
	{
		LakeQuery.Wait();
		bLakeQueryInFlight = false;
	}
	if (bPoolQueryInFlight)
	{
		PoolQuery.Wait();
		bPoolQueryInFlight = false;
	}
	DropInland();
	for (auto& It : Lakes)
	{
		if (It.Value.Component)
		{
			It.Value.Component->DestroyComponent();
		}
	}
	Lakes.Reset();
	LakesToBuild.Reset();
	LakesToKeep.Reset();
	bLakesToDrop = false;
	if (Ocean)
	{
		Ocean->ClearAllMeshSections();
		Ocean->SetVisibility(false);
	}
	bOceanBuilt = false;
	bLakesQueried = false;
	bPoolsQueried = false;
	FoundLakes.Reset();
	FoundPools.Reset();
	Surface = nullptr;
	SurfaceObject = nullptr;
	bHasOcean = false;
	bRippleAnchored = false;
	Spray.Clear();
	SprayColumns.Reset();
	PawnWater.Reset();
	for (FColumn& C : Columns)
	{
		C.Key = MIN_int64;
	}

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	UObject* Obj = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(Obj);
	if (!S || !S->HasSolidSurface())
	{
		return;
	}
	SurfaceObject = Obj;
	Surface = S;
	bHasOcean = Surface->GetSeaLevelRadius(SeaRadius);
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	if (!WaterMaterial)
	{
		WaterMaterial = LoadMaterial(Settings->WaterMaterial, TEXT("Water"));
	}
	if (!IceMaterial)
	{
		IceMaterial = LoadMaterial(Settings->IceMaterial, TEXT("Ice"));
	}
	if (WaterMaterial && !OceanMID)
	{
		OceanMID = UMaterialInstanceDynamic::Create(WaterMaterial, this, TEXT("AV_OceanMID"));
		LakeMID = UMaterialInstanceDynamic::Create(WaterMaterial, this, TEXT("AV_LakeMID"));
		PoolMID = UMaterialInstanceDynamic::Create(WaterMaterial, this, TEXT("AV_PoolMID"));
		for (UMaterialInstanceDynamic* M : {OceanMID.Get(), LakeMID.Get(), PoolMID.Get()})
		{
			if (M && RippleTexture)
			{
				M->SetTextureParameterValue(TEXT("RippleTex"), RippleTexture);
			}
			if (M && InlandTexture)
			{
				M->SetTextureParameterValue(TEXT("InlandTex"), InlandTexture);
			}
		}
	}
}

UMaterialInterface* UAVWaterSubsystem::GetRiverMaterial()
{
	if (!RiverMID && !bRiverMaterialTried)
	{
		bRiverMaterialTried = true;
		if (UMaterialInterface* M = LoadMaterial(GetDefault<UAVRenderSettings>()->RiverMaterial, TEXT("River")))
		{
			RiverMID = UMaterialInstanceDynamic::Create(M, this, TEXT("AV_RiverMID"));
		}
	}
	return RiverMID;
}

UProceduralMeshComponent* UAVWaterSubsystem::NewWaterComponent(const TCHAR* Name)
{
	if (!WaterActor)
	{
		return nullptr;
	}
	UProceduralMeshComponent* C = NewObject<UProceduralMeshComponent>(WaterActor, MakeUniqueObjectName(WaterActor, UProceduralMeshComponent::StaticClass(), Name));
	C->SetMobility(EComponentMobility::Movable);
	C->SetupAttachment(WaterActor->GetRootComponent());
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision); // swimming reads IAVWaterQuery, not collision
	C->bUseAsyncCooking = true;
	C->SetCastShadow(false);
	// Water rebuilds often and Single Layer Water needs no ray-traced geometry; keeping it out of
	// the ray tracing scene avoids rebuilding BLASes every time the ocean grid follows the camera.
	C->SetVisibleInRayTracing(false);
	// The material displaces the surface by up to ~2 m (waves at storm chop).
	C->SetBoundsScale(1.05f);
	C->RegisterComponent();
	return C;
}

void UAVWaterSubsystem::SetTexOrigin(UPrimitiveComponent* C, const AV::DVec3& FrameLocalM)
{
	C->SetCustomPrimitiveDataFloat(8, WrapMetres(FrameLocalM.X));
	C->SetCustomPrimitiveDataFloat(9, WrapMetres(FrameLocalM.Y));
	C->SetCustomPrimitiveDataFloat(10, WrapMetres(FrameLocalM.Z));
	// The far sea's patterns repeat after 65 km only: from a height one sees dozens of kilometres at once.
	C->SetCustomPrimitiveDataFloat(11, WrapMetres(FrameLocalM.X, 65536.0));
	C->SetCustomPrimitiveDataFloat(12, WrapMetres(FrameLocalM.Y, 65536.0));
	C->SetCustomPrimitiveDataFloat(13, WrapMetres(FrameLocalM.Z, 65536.0));
}

void UAVWaterSubsystem::UploadCap(UProceduralMeshComponent* C, const FAVCapUpload& Mesh, UMaterialInterface* Material, bool bCollision, const AV::DVec3& Place)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	C->SetWorldLocation(Frames ? Frames->FrameLocalToEngine(Place) : AV::ToUU(Place));
	static const TArray<FColor> NoColors;
	static const TArray<FProcMeshTangent> NoTangents;
	C->CreateMeshSection(0, Mesh.Vertices, Mesh.Triangles, Mesh.Normals, Mesh.UV0, NoColors, NoTangents, bCollision);
	// Ice holds you up; open water is felt through IAVWaterQuery.
	C->SetCollisionEnabled(bCollision ? ECollisionEnabled::QueryAndPhysics : ECollisionEnabled::NoCollision);
	if (bCollision)
	{
		C->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
		C->ComponentTags.AddUnique(TEXT("AVLakeIce")); // AVPlayer: the part of it under the banks is no floor
	}
	C->SetMaterial(0, Material);
	// Texture space: the material rebuilds the frame-local position as (WorldPosition -
	// ObjectPositionWS) + CPD 8-10. ObjectPositionWS is the centre of the component's BOUNDS, not
	// its pivot, so 8-10 must hold that centre in frame-local metres (mod 1024). Using the mesh
	// origin (the cap's pole, at the sea surface) shifted every drawn wave against the waves the
	// physics and the camera use by the pole-to-bounds-centre offset (tens of metres for the ocean
	// cap): a camera kept 15-30 cm above the felt surface sat under the drawn one in some troughs.
	AV::DVec3 BoundsCentre = Mesh.Origin;
	if (Frames)
	{
		C->UpdateBounds(); // CreateMeshSection updated the local bounds; make the world bounds current
		BoundsCentre = Frames->EngineToFrameLocal(C->Bounds.Origin);
	}
	const bool bFromBounds = CVarTexOriginFromBounds.GetValueOnGameThread() != 0;
	SetTexOrigin(C, bFromBounds ? BoundsCentre : Mesh.Origin);
	if (C == Ocean)
	{
		// With the old origin the material drew h(X + OldTexShift) at the point X.
		OceanOldTexShift = Mesh.Origin - BoundsCentre;
		OceanBoundsCentre = BoundsCentre;
		OceanPole = Mesh.Origin;
		bOceanTexFromBounds = bFromBounds;
	}
	C->SetVisibility(true);
}

void UAVWaterSubsystem::SetWaterVisible(bool bVisible)
{
	if (bWaterHidden == !bVisible)
	{
		return;
	}
	bWaterHidden = !bVisible;
	if (Ocean)
	{
		Ocean->SetVisibility(bVisible && bOceanBuilt);
	}
	for (auto& It : Lakes)
	{
		if (It.Value.Component)
		{
			It.Value.Component->SetVisibility(bVisible && !bLakesHidden);
		}
	}
	if (SprayMesh && !bVisible)
	{
		SprayMesh->SetVisibility(false);
	}
}

void UAVWaterSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	AV_SCOPE_CYCLE(STAT_AV_WaterUpdate, WaterUpdate);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !CVarWaterEnable.GetValueOnGameThread())
	{
		SetWaterVisible(false);
		if (UnderwaterVolume)
		{
			UnderwaterVolume->BlendWeight = 0.0f;
		}
		return;
	}
	// Switched back on: show what was hidden (round 6: the ocean stayed hidden until it next
	// rebuilt, so every water-test A/B shot after AV.Water.Enable 0 was really "no water").
	SetWaterVisible(true);
	if (bResetRequested || Frames->GetActiveFrameId() != ActiveBody)
	{
		ResetBody();
	}
	AV::DVec3 Cam;
	if (!Surface || !CameraFrameLocal(Cam))
	{
		if (UnderwaterVolume)
		{
			UnderwaterVolume->BlendWeight = 0.0f;
		}
		return;
	}
	SeaDistanceM = bHasOcean ? FMath::Abs(Cam.Length() - SeaRadius) : 1.0e9;
	UpdateSeaState(DeltaTime);
	if (bHasOcean)
	{
		UpdateOcean(Cam);
		UpdateInland(Cam);
	}
	UpdateLakes(Cam);
	UpdateRipples(DeltaTime, Cam);
	UpdatePawns(DeltaTime);
	UpdateSpray(DeltaTime);
	UpdateMaterialParameters();
	if (!CVarLateUnderwater.GetValueOnGameThread())
	{
		UpdateUnderwater(DeltaTime);
	}
	UpdateReflectionLighting();
	UpdateReflectionMode(Cam);
}

void UAVWaterSubsystem::OnPostActorTick(UWorld* InWorld, ELevelTick TickType, float DeltaTime)
{
	if (InWorld != GetWorld() || !CVarLateUnderwater.GetValueOnGameThread() || !CVarWaterEnable.GetValueOnGameThread() || !Surface)
	{
		return;
	}
	UpdateUnderwater(DeltaTime);
}

// --- Query -----------------------------------------------------------------------------------

const FAVSurfacePoint& UAVWaterSubsystem::Column(const AV::DVec3& Dir) const
{
	// ~2 m columns on a 500 km world: quantise the direction to 4e-6 rad cells.
	const double Q = 250000.0;
	const int64 Kx = int64(FMath::FloorToDouble(Dir.X * Q));
	const int64 Ky = int64(FMath::FloorToDouble(Dir.Y * Q));
	const int64 Kz = int64(FMath::FloorToDouble(Dir.Z * Q));
	const int64 Key = (Kx * 73856093LL) ^ (Ky * 19349663LL) ^ (Kz * 83492791LL);
	for (const FColumn& C : Columns)
	{
		if (C.Key == Key)
		{
			return C.Point;
		}
	}
	FColumn& Slot = Columns[NextColumn];
	NextColumn = (NextColumn + 1) % UE_ARRAY_COUNT(Columns);
	Slot.Key = Key;
	Slot.Point = Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0);
	return Slot.Point;
}

FAVWaterSample UAVWaterSubsystem::QueryWater(const FVector& EnginePosition) const
{
	FAVWaterSample S;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Surface || !Frames)
	{
		return S;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	const double R = P.Length();
	if (R < 1.0)
	{
		return S;
	}
	const AV::DVec3 Dir = P / R;
	const FAVSurfacePoint& C = Column(Dir);
	if (!C.bUnderwater)
	{
		return S;
	}
	// A frozen lake is ice (with collision), not water.
	if (C.bFrozenOver)
	{
		return S;
	}
	const double Mean = Surface->GetMeanRadius();
	const double SurfaceR = Mean + C.WaterSurfaceHeight;
	if (R < Mean + C.Height - 3.0)
	{
		return S; // inside the rock below the bed (a cave under the sea is dry)
	}
	const double Chop = ChopFor(C.WaterKind);
	const AV::Water::WaveSample W = AV::Water::SampleWaves(Dir * SurfaceR, WorldTime(), Chop);
	S.bHasWater = true;
	S.MeanDepth = SurfaceR - R;
	S.Depth = S.MeanDepth + W.Height;
	S.ColumnDepth = FMath::Max(0.0, C.WaterSurfaceHeight - C.Height);
	S.Up = AV::ToFVector(Dir);
	S.SurfaceNormal = AV::ToFVector(W.Normal(Dir));
	S.SurfacePosition = Frames->FrameLocalToEngine(Dir * (SurfaceR + W.Height));
	S.SurfaceVerticalSpeed = W.VerticalSpeed;
	S.SurfaceVerticalAccel = W.VerticalAccel;
	S.Density = C.WaterKind == EAVWaterKind::Lake ? AV::Water::FreshDensity : AV::Water::OceanDensity;
	S.Chop = Chop;
	S.Kind = C.WaterKind;
	return S;
}

void UAVWaterSubsystem::RipplePlane(const AV::DVec3& P, double& X, double& Y) const
{
	const AV::DVec3 D = P - RippleAnchor;
	X = AV::Dot(D, RippleAxisX);
	Y = AV::Dot(D, RippleAxisY);
}

void UAVWaterSubsystem::DisturbWater(const FVector& EnginePosition, float RadiusM, float DisplacementM, float FoamAmount,
	const FVector& VelocityCmS, float SplashSpeedMs)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !Surface)
	{
		return;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	if (bRippleAnchored && CVarRipples.GetValueOnGameThread())
	{
		double X = 0.0, Y = 0.0;
		RipplePlane(P, X, Y);
		Ripples.AddDisturbance(X, Y, RadiusM, DisplacementM, FoamAmount);
		bRippleDirty = true;
	}
	if (SplashSpeedMs > 0.4f)
	{
		const FAVWaterSample W = QueryWater(EnginePosition);
		if (W.bHasWater)
		{
			Splash(Frames->EngineToFrameLocal(W.SurfacePosition), AV::ToDVec(W.Up), SplashSpeedMs, RadiusM * 2.0, AV::ToDVec(VelocityCmS) * 0.01, true);
		}
	}
}

void UAVWaterSubsystem::Splash(const AV::DVec3& SurfacePoint, const AV::DVec3& Up, double ImpactSpeed, double SizeM, const AV::DVec3& Carry, bool bEntering)
{
	const AV::Water::SplashPlan Plan = AV::Water::PlanSplash(ImpactSpeed, SizeM, bEntering ? 400 : 120);
	if (Plan.Energy01 <= 0.0)
	{
		return;
	}
	++SplashCount;
	if (bRippleAnchored && CVarRipples.GetValueOnGameThread())
	{
		double X = 0.0, Y = 0.0;
		RipplePlane(SurfacePoint, X, Y);
		Ripples.AddDisturbance(X, Y, Plan.RippleRadius, bEntering ? Plan.RippleDepth : -0.5 * Plan.RippleDepth, 0.4 + 0.6 * Plan.Energy01);
		bRippleDirty = true;
	}
	if (CVarSpray.GetValueOnGameThread())
	{
		AV::Water::SplashPlan Drops = Plan;
		if (!bEntering)
		{
			Drops.Droplets /= 2; // bursting out sheds water, it does not throw a crown
			Drops.JetSpeed *= 0.5;
		}
		Spray.Spawn(SurfacePoint, Up, Drops, Carry);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
		FAVWaterSplashEvent E;
		E.EnginePosition = Frames ? Frames->FrameLocalToEngine(SurfacePoint) : AV::ToUU(SurfacePoint);
		E.Energy01 = float(Plan.Energy01);
		E.ImpactSpeedMs = float(ImpactSpeed);
		E.SizeM = float(SizeM);
		E.bEntering = bEntering;
		Bus->Publish(E);
	}
}

// --- Ocean, lakes, sea state -------------------------------------------------------------------

void UAVWaterSubsystem::UpdateSeaState(float DeltaTime)
{
	// Wind at the camera from the weather (IAVEnvironmentQuery). Seas build over ~20 s.
	const UWorld* World = GetWorld();
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVEnvironmentQuery* Env = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr;
	if (Env && PC && PC->PlayerCameraManager)
	{
		// On the water under the camera: up where aircraft fly it blows harder, and the sea must not grow as one climbs.
		FVector At = PC->PlayerCameraManager->GetCameraLocation();
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
		const AV::DVec3 Cam = Frames ? Frames->EngineToFrameLocal(At) : AV::DVec3{};
		if (bHasOcean && Cam.Length() > SeaRadius + 10.0)
		{
			At = Frames->FrameLocalToEngine(Cam.Normalized() * (SeaRadius + 10.0));
		}
		const FVector Wind = Env->QueryEnvironment(At).Wind;
		WindAtCamera = Wind.Size() * 0.01;
		if (WindAtCamera > 0.5)
		{
			const FVector Way = Wind.GetSafeNormal();
			WindWay = WindWay + (AV::DVec3{Way.X, Way.Y, Way.Z} - WindWay) * (1.0 - FMath::Exp(-double(DeltaTime) / 60.0));
		}
	}
	const float Forced = CVarForceChop.GetValueOnGameThread();
	const double OceanTarget = Forced >= 0.0f ? Forced : AV::Water::ChopFromWind(WindAtCamera);
	const double LakeTarget = Forced >= 0.0f ? Forced * AV::Water::LakeChopScale : AV::Water::ChopFromWind(WindAtCamera, true);
	const double K = Forced >= 0.0f ? 1.0 : 1.0 - FMath::Exp(-double(DeltaTime) / 20.0);
	OceanChop += (OceanTarget - OceanChop) * K;
	LakeChop += (LakeTarget - LakeChop) * K;
}

void UAVWaterSubsystem::UpdateOcean(const AV::DVec3& Cam)
{
	const AV::Render::SphereCapParams P = AV::Render::OceanParams(Cam, SeaRadius);
	if (bOceanBuilt)
	{
		// Rebuild when the camera slid some inner spacings or the altitude changed by 30%. That far out the
		// rings are still about one spacing apart, so the waves around the camera lose nothing.
		const double Moved = (P.Centre * SeaRadius - OceanBuiltAt).Length();
		if (!AV::Render::OceanStale(Moved, OceanBuiltSpacing, P, OceanBuiltRings))
		{
			return;
		}
	}
	const double T0 = FPlatformTime::Seconds();
	AV::Render::SphereCapMesh Mesh;
	AV::Render::BuildSphereCap(P, Mesh);
	FAVCapUpload Up;
	ToUpload(Mesh, Up);
	// The grid follows the camera, the component must not: the renderer takes a component that moved for water that
	// moved, and the whole sea got motion vectors of several metres in every frame with a rebuild (every 4 m of
	// travel, many times a second in low flight). So it stays put and only its vertices change, and once they are so
	// far out that floats get coarse (0.3 mm at 4 km) a new component, with no past, takes over.
	if (Ocean && (Mesh.Origin - OceanOrigin).Length() > FMath::Max(4000.0, 40.0 * P.InnerSpacing))
	{
		Ocean->DestroyComponent();
		Ocean = nullptr;
	}
	if (!Ocean)
	{
		Ocean = NewWaterComponent(TEXT("Ocean"));
		OceanOrigin = Mesh.Origin;
	}
	if (Ocean)
	{
		const FVector Shift = AV::ToUU(Mesh.Origin - OceanOrigin);
		for (FVector& V : Up.Vertices)
		{
			V += Shift;
		}
		UploadCap(Ocean, Up, OceanMID ? static_cast<UMaterialInterface*>(OceanMID) : WaterMaterial.Get(), false, OceanOrigin);
		if (bWaterHidden)
		{
			Ocean->SetVisibility(false);
		}
	}
	OceanBuiltAt = P.Centre * SeaRadius;
	OceanBuiltSpacing = P.InnerSpacing;
	OceanBuiltRings = P.Rings;
	bOceanBuilt = true;
	++OceanBuilds;
	LastOceanBuildMs = (FPlatformTime::Seconds() - T0) * 1000.0;
}

void UAVWaterSubsystem::DropInland()
{
	if (bInlandInFlight)
	{
		if (InlandCancel)
		{
			InlandCancel->store(true); // its remaining queries answer at once
		}
		InlandQuery.Wait();
		bInlandInFlight = false;
	}
	Inland = AV::Water::InlandMap();
}

void UAVWaterSubsystem::UpdateInland(const AV::DVec3& Cam)
{
	if (bInlandInFlight && InlandQuery.IsCompleted())
	{
		bInlandInFlight = false;
		Inland = MoveTemp(InlandQuery.GetResult());
		if (InlandTexture && InlandTexture->GetResource() && Inland.N == InlandCells)
		{
			const SIZE_T Bytes = SIZE_T(Inland.Inland.size());
			uint8* Copy = new uint8[Bytes];
			FMemory::Memcpy(Copy, Inland.Inland.data(), Bytes);
			FUpdateTextureRegion2D* Region = new FUpdateTextureRegion2D(0, 0, 0, 0, InlandCells, InlandCells);
			InlandTexture->UpdateTextureRegions(0, 1, Region, InlandCells, 1, Copy,
				[](uint8* Data, const FUpdateTextureRegion2D* Regions)
				{
					delete[] Data;
					delete Regions;
				});
		}
	}
	if (bInlandInFlight || !Surface || Cam.Length() < 1.0)
	{
		return;
	}
	const AV::DVec3 Dir = Cam.Normalized();
	const double Half = FMath::Min(AV::Water::InlandHalfExtent(SeaRadius, Cam.Length() - SeaRadius), 0.5 * SeaRadius);
	const bool bStale = !Inland.IsValid() || (Dir - Inland.Up).Length() * SeaRadius > 0.3 * Inland.HalfExtent
		|| Half > 1.4 * Inland.HalfExtent || Half < 0.6 * Inland.HalfExtent;
	if (!bStale)
	{
		return;
	}
	AV::Water::InlandParams P;
	P.Centre = Dir;
	P.Radius = SeaRadius;
	P.HalfExtent = Half;
	P.N = InlandCells;
	InlandCancel = MakeShared<std::atomic<bool>>(false);
	// The surface object stays referenced until the task ends (DropInland waits for it).
	InlandQuery = UE::Tasks::Launch(UE_SOURCE_LOCATION, [S = Surface, P, Cancel = InlandCancel]()
	{
		return AV::Water::BuildInlandMap(P, [&](const AV::DVec3& D)
		{
			if (Cancel->load(std::memory_order_relaxed))
			{
				return false;
			}
			const FAVSurfacePoint At = S->QuerySurface(FVector3d(D.X, D.Y, D.Z), 5); // 16 m voxels: the cells are far wider
			return At.bUnderwater && At.WaterKind == EAVWaterKind::Ocean;
		});
	}, UE::Tasks::ETaskPriority::BackgroundNormal);
	bInlandInFlight = true;
}

void UAVWaterSubsystem::UpdateLakeTrims()
{
	int32 Budget = CVarLakeTrim.GetValueOnGameThread();
	if (Budget <= 0 || !Surface)
	{
		LakeTrims.Reset();
		return;
	}
	const double Mean = Surface->GetMeanRadius();
	while (Budget > 0 && LakeTrims.Num() > 0)
	{
		FLakeTrim& T = LakeTrims[0];
		const FLakeEntry* Entry = Lakes.Find(T.Id);
		if (!Entry || !Entry->Component || Entry->Body.bFrozen)
		{
			LakeTrims.RemoveAt(0); // gone, or ice (ice has collision and sits on its own bed)
			continue;
		}
		const double Level = Entry->Body.SurfaceRadius;
		const size_t NV = T.Keep.size();
		for (; T.Next < NV && Budget > 0; ++T.Next, --Budget)
		{
			const size_t V = T.Next;
			const FVector3d Dir(T.Mesh.Normals[3 * V], T.Mesh.Normals[3 * V + 1], T.Mesh.Normals[3 * V + 2]);
			const FAVSurfacePoint C = Surface->QuerySurface(Dir, 0);
			// This lake's own water: keep. Ground above the lake level (the bank hides the disc):
			// keep, so the shoreline stays smooth. Ground below the lake level that is not this
			// lake (dry lowland, the sea, another lake): the disc would float over it, so drop it.
			const bool bOwnWater = C.bUnderwater && C.WaterKind == EAVWaterKind::Lake && FMath::Abs(Mean + C.WaterSurfaceHeight - Level) < 1.0;
			const bool bBank = Mean + C.Height > Level - 0.15;
			if (!bOwnWater && !bBank)
			{
				T.Keep[V] = 0;
				++T.Rejected;
			}
		}
		if (T.Next < NV)
		{
			break; // continue next frame
		}
		if (T.Rejected > 0)
		{
			const size_t Removed = AV::Render::DropTriangles(T.Mesh, T.Keep);
			LakeTrianglesTrimmed += int32(Removed);
			FAVCapUpload Up;
			ToUpload(T.Mesh, Up);
			UMaterialInterface* Open = LakeMID ? static_cast<UMaterialInterface*>(LakeMID) : WaterMaterial.Get();
			UploadCap(Entry->Component, Up, Open, false, Up.Origin);
			Entry->Component->SetVisibility(!bWaterHidden && !bLakesHidden);
			UE_LOG(LogAetherVoxel, Log, TEXT("AVWater: lake %llu clipped: %d of %d vertices spill over lower ground, %d triangles removed."),
				(unsigned long long)T.Id, T.Rejected, int32(NV), int32(Removed));
		}
		LakeTrims.RemoveAt(0);
	}
}

void UAVWaterSubsystem::BuildLake(const FAVWaterBody& W)
{
	const AV::DVec3 Centre = AV::DVec3{W.CentreDirection.X, W.CentreDirection.Y, W.CentreDirection.Z};
	AV::Render::SphereCapMesh Mesh;
	if (W.Sheet.IsValid())
	{
		const int32 Points = (W.Sheet->Steps + 1) * (W.Sheet->Steps + 1);
		if (W.Sheet->Offsets.Num() == Points && W.Sheet->Wet.Num() == Points)
		{
			AV::Render::BuildWaterSheet(Centre.Normalized(), W.SurfaceRadius, W.Sheet->Steps, &W.Sheet->Offsets.GetData()->X, W.Sheet->Wet.GetData(), Mesh);
		}
		if (Mesh.Indices.empty())
		{
			Lakes.Add(W.Id, FLakeEntry{W, nullptr}); // nothing to draw, and known, so not tried again
			return;
		}
	}
	else
	{
		AV::Render::SphereCapParams P;
		P.Centre = Centre;
		P.Radius = W.SurfaceRadius;
		P.Extent = W.ShoreRadius * 1.12; // a little past the shore: the bank hides the rest
		P.InnerSpacing = FMath::Max(1.0, W.ShoreRadius / 24.0);
		P.Rings = 24;
		P.Segments = 48;
		AV::Render::BuildSphereCap(P, Mesh);
	}
	FAVCapUpload Up;
	ToUpload(Mesh, Up);
	UProceduralMeshComponent* C = NewWaterComponent(TEXT("Lake")); // always a new one: see Render/AVRestingPool.h
	if (!C)
	{
		return;
	}
	UMaterialInstanceDynamic* Own = W.bPool ? PoolMID.Get() : LakeMID.Get();
	UMaterialInterface* Open = Own ? static_cast<UMaterialInterface*>(Own) : WaterMaterial.Get();
	UploadCap(C, Up, W.bFrozen ? IceMaterial.Get() : Open, W.bFrozen, Up.Origin);
	C->SetVisibility(!bWaterHidden && !bLakesHidden);
	FLakeEntry& Entry = Lakes.Add(W.Id, FLakeEntry{W, C});
	Entry.Body.Sheet.Reset(); // the points are in the mesh now
	if (!W.Sheet.IsValid() && CVarLakeTrim.GetValueOnGameThread() > 0)
	{
		FLakeTrim& T = LakeTrims.AddDefaulted_GetRef();
		T.Id = W.Id;
		T.Mesh = MoveTemp(Mesh);
		T.Keep.assign(static_cast<size_t>(T.Mesh.NumVertices()), 1);
	}
}

void UAVWaterSubsystem::UpdateLakes(const AV::DVec3& Cam)
{
	const bool bLakesOn = CVarWaterLakes.GetValueOnGameThread();
	if (bLakesOn == bLakesHidden)
	{
		bLakesHidden = !bLakesOn;
		for (auto& It : Lakes)
		{
			if (It.Value.Component)
			{
				It.Value.Component->SetVisibility(bLakesOn && !bWaterHidden);
			}
		}
	}
	if (!bLakesOn)
	{
		return;
	}
	const double Alt = FMath::Max(0.0, Cam.Length() - Surface->GetMeanRadius());
	const double Radius = FMath::Clamp(CVarLakeRadius.GetValueOnGameThread() * 1000.0 + Alt * 8.0, 2000.0, 120000.0);

	// Adopt a finished query: keep lakes we already have, build new ones, drop the rest.
	const bool bNewLakes = bLakeQueryInFlight && LakeQuery.IsCompleted(), bNewPools = bPoolQueryInFlight && PoolQuery.IsCompleted();
	if (bNewLakes)
	{
		bLakeQueryInFlight = false;
		FoundLakes = MoveTemp(LakeQuery.GetResult());
	}
	if (bNewPools)
	{
		bPoolQueryInFlight = false;
		FoundPools = MoveTemp(PoolQuery.GetResult());
	}
	if (bNewLakes || bNewPools)
	{
		LakesToKeep.Reset();
		LakesToBuild.Reset();
		for (const TArray<FAVWaterBody>* Found : {&FoundLakes, &FoundPools})
		{
			for (const FAVWaterBody& W : *Found)
			{
				LakesToKeep.Add(W.Id);
				if (!Lakes.Contains(W.Id))
				{
					LakesToBuild.Add(W);
				}
			}
		}
		const FVector3d Here(Cam.X, Cam.Y, Cam.Z);
		LakesToBuild.Sort([&Here](const FAVWaterBody& A, const FAVWaterBody& B)
		{
			return (A.CentreDirection * A.SurfaceRadius - Here).SizeSquared() > (B.CentreDirection * B.SurfaceRadius - Here).SizeSquared();
		});
		bLakesToDrop = true;
	}
	for (int32 N = FMath::Max(CVarLakesPerFrame.GetValueOnGameThread(), 1); N > 0 && LakesToBuild.Num() > 0; --N)
	{
		BuildLake(LakesToBuild.Pop());
	}
	// Only once the new ones stand: a large sheet and the four by four small ones that replace it swap without a hole.
	if (bLakesToDrop && LakesToBuild.Num() == 0)
	{
		bLakesToDrop = false;
		for (auto It = Lakes.CreateIterator(); It; ++It)
		{
			if (!LakesToKeep.Contains(It.Key()))
			{
				if (It.Value().Component)
				{
					It.Value().Component->DestroyComponent();
				}
				It.RemoveCurrent();
			}
		}
	}

	UpdateLakeTrims();

	// Re-query when the camera moved a quarter of the radius or the radius changed a lot.
	const bool bStale = !bLakesQueried || (Cam - LakesQueriedAt).Length() > 0.25 * LakesQueryRadius
		|| Radius > 1.5 * LakesQueryRadius || Radius < 0.5 * LakesQueryRadius;
	if (bStale && !bLakeQueryInFlight)
	{
		const IAVPlanetSurface* S = Surface;
		const FVector3d At(Cam.X, Cam.Y, Cam.Z);
		LakeQuery = UE::Tasks::Launch(UE_SOURCE_LOCATION, [S, At, Radius]()
		{
			TArray<FAVWaterBody> Out;
			S->GetLakes(At, Radius, Out);
			return Out;
		});
		bLakeQueryInFlight = true;
		bLakesQueried = true;
		LakesQueriedAt = Cam;
		LakesQueryRadius = Radius;
	}

	// Pools reach as far as the ground shows them as hollows; from high up there are none.
	const double PoolRadius = FMath::Sqrt(FMath::Max(0.0, FMath::Square(double(CVarPoolRadius.GetValueOnGameThread())) - Alt * Alt));
	if (!bPoolQueryInFlight && (!bPoolsQueried || (Cam - PoolsQueriedAt).Length() > 150.0 || CVarPoolRadius.GetValueOnGameThread() != PoolsQueriedWith))
	{
		PoolsQueriedWith = CVarPoolRadius.GetValueOnGameThread();
		bPoolsQueried = true;
		PoolsQueriedAt = Cam;
		if (PoolRadius > 0.0)
		{
			const IAVPlanetSurface* S = Surface;
			const FVector3d At(Cam.X, Cam.Y, Cam.Z);
			PoolQuery = UE::Tasks::Launch(UE_SOURCE_LOCATION, [S, At, PoolRadius]()
			{
				TArray<FAVWaterBody> Out;
				S->GetPools(At, PoolRadius, Out);
				return Out;
			}, UE::Tasks::ETaskPriority::BackgroundNormal);
			bPoolQueryInFlight = true;
		}
		else if (FoundPools.Num() > 0)
		{
			FoundPools.Reset();
			for (auto It = Lakes.CreateIterator(); It; ++It)
			{
				if (It.Value().Body.bPool)
				{
					if (It.Value().Component)
					{
						It.Value().Component->DestroyComponent();
					}
					It.RemoveCurrent();
				}
			}
			LakesToBuild.RemoveAll([](const FAVWaterBody& W) { return W.bPool; });
		}
	}

	// Lakes are rebuilt only when found; on a rebase they need their positions re-applied.
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (Frames)
	{
		for (auto& It : Lakes)
		{
			if (It.Value.Component)
			{
				const FVector3d& D = It.Value.Body.CentreDirection;
				const AV::DVec3 Origin = AV::DVec3{D.X, D.Y, D.Z}.Normalized() * It.Value.Body.SurfaceRadius;
				It.Value.Component->SetWorldLocation(Frames->FrameLocalToEngine(Origin));
			}
		}
		if (Ocean && bOceanBuilt)
		{
			Ocean->SetWorldLocation(Frames->FrameLocalToEngine(OceanOrigin));
			// AV.Water.TexOriginFromBounds flipped (WaterTest A/B): re-point the built ocean.
			const bool bFromBounds = CVarTexOriginFromBounds.GetValueOnGameThread() != 0;
			if (bFromBounds != bOceanTexFromBounds)
			{
				SetTexOrigin(Ocean, bFromBounds ? OceanBoundsCentre : OceanPole);
				bOceanTexFromBounds = bFromBounds;
			}
		}
	}
}

// --- Ripples ---------------------------------------------------------------------------------

void UAVWaterSubsystem::UpdateRipples(float DeltaTime, const AV::DVec3& Cam)
{
	if (!CVarRipples.GetValueOnGameThread())
	{
		return;
	}
	const double T0 = FPlatformTime::Seconds();
	const double CamR = Cam.Length();
	if (CamR < 1.0)
	{
		return;
	}
	const AV::DVec3 Up = Cam / CamR;
	// Ripples only matter within a few hundred metres of the water.
	const FAVSurfacePoint& Col = Column(Up);
	const double WaterR = Surface->GetMeanRadius() + (Col.bUnderwater ? Col.WaterSurfaceHeight : (bHasOcean ? SeaRadius - Surface->GetMeanRadius() : Col.Height));
	if (FMath::Abs(CamR - WaterR) > 600.0)
	{
		return;
	}
	// Anchor a tangent plane under the camera; re-anchor (clearing ripples) after 1.5 km.
	const AV::DVec3 Nadir = Up * WaterR;
	RippleBedDepth = Col.bUnderwater ? FMath::Clamp(Col.WaterSurfaceHeight - Col.Height, 0.0, 30.0) : 1.0;
	const int32 Model = FMath::Clamp(CVarRippleModel.GetValueOnGameThread(), 0, 1);
	if (!bRippleAnchored || Ripples.Model != Model || (Nadir - RippleAnchor).Length() > 1500.0 || FMath::Abs(RippleAnchor.Length() - WaterR) > 50.0)
	{
		Ripples.Model = Model;
		RippleAnchor = Nadir;
		AV::Render::TangentBasis(Up, RippleAxisX, RippleAxisY);
		Ripples.Init(RippleCells, RippleCellM);
		bRippleAnchored = true;
		bRippleDirty = true;
	}
	double X = 0.0, Y = 0.0;
	RipplePlane(Cam, X, Y);
	Ripples.Recentre(X, Y);
	Ripples.StepSeconds = 1.0 / FMath::Clamp(double(CVarRippleStepHz.GetValueOnGameThread()), 30.0, 120.0);
	if (Ripples.Step(DeltaTime) > 0)
	{
		bRippleDirty = true;
	}
	if (bRippleDirty && RippleTexture && RippleTexture->GetResource())
	{
		bRippleDirty = false;
		const int32 N = Ripples.N;
		for (int32 J = 0; J < N; ++J)
		{
			for (int32 I = 0; I < N; ++I)
			{
				float Gx = 0.0f, Gy = 0.0f;
				Ripples.GradientAtCell(I, J, Gx, Gy);
				RippleTexels[J * N + I] = FFloat16Color(FLinearColor(Ripples.HeightAtCell(I, J), Gx, Gy, Ripples.FoamAtCell(I, J)));
			}
		}
		// The render thread reads the upload later: hand it its own copy and region, freed by the
		// callback, so next frame's simulation never races the copy (~300 KB per frame).
		const SIZE_T Bytes = SIZE_T(RippleTexels.Num()) * sizeof(FFloat16Color);
		uint8* Copy = new uint8[Bytes];
		FMemory::Memcpy(Copy, RippleTexels.GetData(), Bytes);
		FUpdateTextureRegion2D* Region = new FUpdateTextureRegion2D(0, 0, 0, 0, N, N);
		RippleTexture->UpdateTextureRegions(0, 1, Region, uint32(N * sizeof(FFloat16Color)), uint32(sizeof(FFloat16Color)), Copy,
			[](uint8* Data, const FUpdateTextureRegion2D* Regions)
			{
				delete[] Data;
				delete Regions;
			});
	}
	// Averaged: at 90+ fps a third of the frames run no 60 Hz step and cost ~0 ms, so a single
	// frame's value read "0.00 ms" in a screenshot while the field was running (PR 29 round 5).
	LastRippleMs += ((FPlatformTime::Seconds() - T0) * 1000.0 - LastRippleMs) * 0.1;
}

void UAVWaterSubsystem::UpdatePawns(float DeltaTime)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!World || !Frames || !PC || !PC->PlayerCameraManager || DeltaTime <= 0.0f)
	{
		return;
	}
	const FVector CamE = PC->PlayerCameraManager->GetCameraLocation();
	const double Now = World->GetTimeSeconds();
	for (TActorIterator<APawn> It(World); It; ++It)
	{
		APawn* Pawn = *It;
		if (!Pawn || Pawn->IsHidden() || !Pawn->GetRootComponent())
		{
			continue;
		}
		const FVector Loc = Pawn->GetActorLocation();
		if (FVector::DistSquared(Loc, CamE) > FMath::Square(PawnScanRadiusM * 100.0))
		{
			continue;
		}
		const FAVWaterSample W = QueryWater(Loc);
		if (!W.bHasWater || W.Depth < -60.0)
		{
			PawnWater.Remove(Pawn);
			continue;
		}
		FVector Origin, Extent;
		Pawn->GetActorBounds(true, Origin, Extent);
		const FVector UpE = W.Up;
		// Half-height along the water's up, and width across the surface, of the bounding box.
		const double Half = (FMath::Abs(UpE.X) * Extent.X + FMath::Abs(UpE.Y) * Extent.Y + FMath::Abs(UpE.Z) * Extent.Z) * 0.01;
		// Width across the surface: the bounds' extent with the part along up taken out (the old
		// 2 x largest extent read a standing player as ~1.8 m, a wake twice too wide).
		const double ExtSq = Extent.SizeSquared() - FMath::Square(Half * 100.0);
		const double Width = FMath::Clamp(2.0 * FMath::Sqrt(FMath::Max(ExtSq, 0.0) * 0.5) * 0.01, 0.3, 40.0);
		const double CentreDepth = W.Depth + ((Loc - Origin) | UpE) * 0.01; // depth of the bounds centre
		const double Bottom = CentreDepth + Half;
		const double Top = CentreDepth - Half;
		const FVector VelE = Pawn->GetVelocity();
		const double VUp = (VelE | UpE) * 0.01;
		const double VHor = (VelE - UpE * (VelE | UpE)).Size() * 0.01;

		FPawnWater& State = PawnWater.FindOrAdd(Pawn);
		const bool bKnown = Now - State.LastSeen < 0.5;
		const AV::DVec3 SurfaceP = Frames->EngineToFrameLocal(W.SurfacePosition);
		// Entering: the lowest point just went under, moving down.
		if (bKnown && State.BottomDepth <= 0.0 && Bottom > 0.0 && -VUp > 0.6)
		{
			Splash(SurfaceP, AV::ToDVec(UpE), -VUp, Width, AV::ToDVec(VelE) * 0.01, true);
		}
		// Breaching: the top just came out, moving up fast (a hop out, a vehicle surfacing).
		if (bKnown && State.TopDepth > 0.0 && Top <= 0.0 && VUp > 2.0)
		{
			Splash(SurfaceP, AV::ToDVec(UpE), VUp, Width * 0.6, AV::ToDVec(VelE) * 0.01, false);
		}
		// Cutting the surface: wake and bow wave proportional to speed, foam when fast.
		if (bRippleAnchored && Bottom > 0.0 && Top < 0.25 && (VHor > 0.1 || FMath::Abs(VUp) > 0.25))
		{
			double X = 0.0, Y = 0.0;
			RipplePlane(Frames->EngineToFrameLocal(Loc), X, Y);
			const double Radius = FMath::Clamp(0.35 * Width, 0.3, 4.0);
			const double PushScale = FMath::Clamp(CVarWakePush.GetValueOnGameThread(), 0.0f, 10.0f);
			const double Push = FMath::Min(0.0012 * (VHor + FMath::Abs(VUp)) * DeltaTime * 60.0 * FMath::Sqrt(Width) * PushScale, 0.05 * FMath::Max(PushScale, 1.0));
			// The froth sits in a narrower strip than the push; the same foam per metre of track,
			// so a narrower strip is as white, not fainter.
			const double FoamR = Radius * FMath::Clamp(CVarWakeFoamWidth.GetValueOnGameThread(), 0.1f, 1.0f);
			const double Foam = AV::Water::WakeFoamPerSecond(VHor) * DeltaTime * (Radius / FoamR);
			Ripples.AddDisturbance(X, Y, Radius, Push, FMath::Min(Foam, 0.5), FoamR);
			bRippleDirty = true;
		}
		State.BottomDepth = Bottom;
		State.TopDepth = Top;
		State.LastSeen = Now;
	}
	// Forget pawns that are gone.
	for (auto It = PawnWater.CreateIterator(); It; ++It)
	{
		if (!It.Key().IsValid() || Now - It.Value().LastSeen > 5.0)
		{
			It.RemoveCurrent();
		}
	}
}

// --- Spray -----------------------------------------------------------------------------------

void UAVWaterSubsystem::EnsureSprayMesh()
{
	if (SprayMesh || !WaterActor)
	{
		return;
	}
	SprayMesh = NewObject<UProceduralMeshComponent>(WaterActor, TEXT("Spray"));
	SprayMesh->SetMobility(EComponentMobility::Movable);
	SprayMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	SprayMesh->SetCastShadow(false);
	SprayMesh->SetVisibleInRayTracing(false);
	// Short-lived, small, bright: keep it out of Lumen's scene and the distance fields, so a
	// splash adds one dynamic draw and nothing else to the frame.
	SprayMesh->SetAffectDynamicIndirectLighting(false);
	SprayMesh->bAffectDistanceFieldLighting = false;
	SprayMesh->SetupAttachment(WaterActor->GetRootComponent());
	SprayMesh->SetAbsolute(true, true, true);
	SprayMesh->RegisterComponent();
	SprayMaterialRef = LoadMaterial(GetDefault<UAVRenderSettings>()->SprayMaterial, TEXT("Spray"));
}

bool UAVWaterSubsystem::IsSprayMaterialReady() const
{
#if WITH_EDITOR
	// In the editor and PIE, a new or rebuilt material compiles in the background and draws as
	// the grey default material meanwhile (Kanpeki rounds 7-9: grey squares on the first splash).
	// Hide the spray until it is ready; cooked games ship compiled shaders.
	if (SprayMaterialRef)
	{
		if (UMaterial* M = SprayMaterialRef->GetMaterial())
		{
			return !M->IsCompilingOrHadCompileError(GMaxRHIShaderPlatform);
		}
	}
#endif
	return true;
}

void UAVWaterSubsystem::WarmSpray()
{
	// Draw one tiny spray quad for a couple of seconds near water, before any splash, so its
	// material shaders and pipeline state exist by the first splash (Kanpeki round 8: the first
	// splash hitched ~6 ms and drew grey default-material squares while M_AVSpray compiled).
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (SprayWarmFrames >= 120 || !PC || !PC->PlayerCameraManager || bWaterHidden || !CVarSprayDraw.GetValueOnGameThread())
	{
		return;
	}
	if (!(CameraDepth > -2000.0) && !(bHasOcean && SeaDistanceM < 2000.0))
	{
		return; // only near water
	}
	EnsureSprayMesh();
	if (!SprayMesh)
	{
		return;
	}
	if (SprayWarmFrames == 0)
	{
		SprayQuadCapacity = 128;
		const int32 NumVerts = SprayQuadCapacity * 4;
		TArray<FVector> V;
		TArray<int32> Tris;
		TArray<FVector2D> UV;
		TArray<FVector> Normals;
		TArray<FColor> Col;
		V.Init(FVector::ZeroVector, NumVerts);
		Col.Init(FColor(255, 255, 255, 0), NumVerts);
		Normals.Init(FVector::UpVector, NumVerts);
		Tris.SetNumUninitialized(SprayQuadCapacity * 6);
		UV.SetNumUninitialized(NumVerts);
		for (int32 I = 0; I < SprayQuadCapacity; ++I)
		{
			const int32 B = I * 4;
			Tris[I * 6 + 0] = B; Tris[I * 6 + 1] = B + 1; Tris[I * 6 + 2] = B + 2;
			Tris[I * 6 + 3] = B; Tris[I * 6 + 4] = B + 2; Tris[I * 6 + 5] = B + 3;
			UV[B + 0] = FVector2D(0, 0); UV[B + 1] = FVector2D(1, 0); UV[B + 2] = FVector2D(1, 1); UV[B + 3] = FVector2D(0, 1);
		}
		// One 1 cm quad 3 m ahead of the eye: about a pixel, so it really rasterises.
		const FVector Fwd = PC->PlayerCameraManager->GetCameraRotation().Vector();
		const FVector Right = PC->PlayerCameraManager->GetCameraRotation().Quaternion().GetRightVector();
		const FVector UpV = FVector::CrossProduct(Fwd, Right);
		V[0] = -Right * 0.5 - UpV * 0.5; V[1] = Right * 0.5 - UpV * 0.5; V[2] = Right * 0.5 + UpV * 0.5; V[3] = -Right * 0.5 + UpV * 0.5;
		for (int32 K = 0; K < 4; ++K)
		{
			Col[K] = FColor(255, 255, 255, 255);
		}
		static const TArray<FProcMeshTangent> NoTangents;
		SprayMesh->CreateMeshSection(0, V, Tris, Normals, UV, Col, NoTangents, false);
		if (SprayMaterialRef)
		{
			SprayMesh->SetMaterial(0, SprayMaterialRef);
		}
	}
	SprayMesh->SetWorldLocation(PC->PlayerCameraManager->GetCameraLocation() + PC->PlayerCameraManager->GetCameraRotation().Vector() * 300.0);
	SprayMesh->SetVisibility(true);
	++SprayWarmFrames;
	if (SprayWarmFrames >= 120 && !IsSprayMaterialReady() && ++SprayWarmExtra < 6000)
	{
		SprayWarmFrames = 119; // keep it on screen until the shaders have compiled
	}
	if (SprayWarmFrames >= 120)
	{
		SprayMesh->SetVisibility(false);
		bSprayAnchored = false;
	}
}

void UAVWaterSubsystem::UpdateSpray(float DeltaTime)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return;
	}
	if (Spray.Num() == 0 && SprayWarmFrames < 120)
	{
		WarmSpray();
		return;
	}
	if (Spray.Num() == 0)
	{
		if (SprayMesh && SprayMesh->IsVisible())
		{
			SprayMesh->SetVisibility(false); // keep the section: the next splash only streams positions
		}
		bSprayAnchored = false;
		SprayColumns.Reset();
		return;
	}
	// Gravity at the spray: the planet's, toward its centre (droplets live for seconds near one spot).
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVEnvironmentQuery* Env = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr;
	const AV::DVec3 First = Spray.Droplets()[0].Position;
	AV::DVec3 G = First.Normalized() * -9.81;
	if (Env)
	{
		G = AV::ToDVec(Env->QueryEnvironment(Frames->FrameLocalToEngine(First)).Gravity) * 0.01;
	}
	SprayImpacts.clear();
	const double Mean = Surface ? Surface->GetMeanRadius() : 0.0;
	const double Time = WorldTime();
	// Spray columns: a splash covers a few dozen 2 m cells. New cells are queried at most
	// SprayColumnBudget a frame; a droplet over a cell not yet known uses the nearest known one
	// (its neighbour a frame ago), so a burst never stalls the game thread.
	constexpr int32 SprayColumnBudget = 6;
	int32 NewColumns = 0;
	const FAVSurfacePoint* LastColumn = nullptr;
	if (SprayColumns.Num() == 0)
	{
		SprayColumns.Reserve(512);
	}
	auto SprayColumn = [&](const AV::DVec3& Dir) -> const FAVSurfacePoint&
	{
		const double Q = 250000.0;
		const int64 Kx = int64(FMath::FloorToDouble(Dir.X * Q));
		const int64 Ky = int64(FMath::FloorToDouble(Dir.Y * Q));
		const int64 Kz = int64(FMath::FloorToDouble(Dir.Z * Q));
		const int64 Key = (Kx * 73856093LL) ^ (Ky * 19349663LL) ^ (Kz * 83492791LL);
		if (const FAVSurfacePoint* Found = SprayColumns.Find(Key))
		{
			LastColumn = Found;
			return *Found;
		}
		if ((NewColumns < SprayColumnBudget || !LastColumn) && SprayColumns.Num() < 512)
		{
			++NewColumns;
			++SprayColumnQueries;
			// Reserved above, so adding never moves the stored points under LastColumn.
			FAVSurfacePoint& Added = SprayColumns.Add(Key, Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0));
			LastColumn = &Added;
			return Added;
		}
		return *LastColumn;
	};
	Spray.Step(DeltaTime, G, [&](const AV::DVec3& P)
	{
		const double R = P.Length();
		const AV::DVec3 Dir = P / FMath::Max(R, 1.0);
		const FAVSurfacePoint& C = SprayColumn(Dir);
		const double SurfaceR = Mean + (C.bUnderwater ? C.WaterSurfaceHeight : C.Height);
		const double Wave = C.bUnderwater ? AV::Water::SampleWaves(Dir * SurfaceR, Time, ChopFor(C.WaterKind)).Height : 0.0;
		return R - (SurfaceR + Wave);
	}, SprayImpacts);
	if (bRippleAnchored)
	{
		for (const AV::Water::DropletImpact& I : SprayImpacts)
		{
			double X = 0.0, Y = 0.0;
			RipplePlane(I.Position, X, Y);
			Ripples.AddDisturbance(X, Y, FMath::Max(I.Radius * 20.0, 0.12), FMath::Min(0.002 * I.Speed, 0.02), 0.05);
			bRippleDirty = true;
		}
	}

	EnsureSprayMesh();
	if (!SprayMesh)
	{
		return;
	}
	if (!CVarSprayDraw.GetValueOnGameThread() || bWaterHidden || !IsSprayMaterialReady())
	{
		SprayMesh->SetVisibility(false);
		return;
	}
	// Each droplet is drawn as one quad facing the camera, stretched along its velocity by the
	// distance it moves in ~1/60 s (a motion streak). All quads live in one procedural section
	// that is created at a power-of-two capacity and then only has its positions and colours
	// streamed each frame: rebuilding an instanced mesh every frame cost ~8 ms of render-thread
	// time per splash on Kanpeki (rounds 3-5). Spare quads collapse to a point.
	FVector CamE = FVector::ZeroVector;
	if (const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr)
	{
		if (PC->PlayerCameraManager)
		{
			CamE = PC->PlayerCameraManager->GetCameraLocation();
		}
	}
	const int32 Live = int32(Spray.Num());
	const double VisualScale = FMath::Max(1.0f, CVarSprayVisualScale.GetValueOnGameThread());
	const double NearCm = FMath::Max(0.0f, CVarSprayNearFade.GetValueOnGameThread()) * 100.0;
	// One anchor per burst (re-taken after an origin rebase moves it far): moving the component
	// every frame made the renderer update its transform and bounds every frame.
	const FVector FirstE = Frames->FrameLocalToEngine(Spray.Droplets()[0].Position);
	if (!bSprayAnchored || FVector::DistSquared(FirstE, SprayAnchor) > FMath::Square(200.0 * 100.0))
	{
		SprayAnchor = FirstE;
		bSprayAnchored = true;
		SprayMesh->SetWorldLocation(SprayAnchor);
	}
	const FVector Anchor = SprayAnchor;
	const bool bGrow = Live > SprayQuadCapacity;
	if (bGrow)
	{
		SprayQuadCapacity = FMath::Max(128, int32(FMath::RoundUpToPowerOfTwo(uint32(Live))));
	}
	const int32 NumVerts = SprayQuadCapacity * 4;
	SprayVerts.SetNumUninitialized(NumVerts);
	SprayColors.SetNumUninitialized(NumVerts);
	int32 NumQuads = 0;
	for (const AV::Water::Droplet& D : Spray.Droplets())
	{
		const FVector Pos = Frames->FrameLocalToEngine(D.Position);
		const FVector Vel = AV::ToFVector(D.Velocity);
		if (!Pos.ContainsNaN() && !Vel.ContainsNaN() && NumQuads < SprayQuadCapacity)
		{
			const double Speed = Vel.Size();
			// Each simulated drop stands for a clump of spray: millimetre drops are invisible past a
			// metre or two (Kanpeki: a 2 m splash showed nothing). AV.Water.SprayVisualScale.
			// Near the eye a clump stands for drops on and just off the visor: not drawn inside
			// NearCm, and no wider than ~7 degrees of view beyond it (Kanpeki, PR 28: glowing
			// blobs along the frame's bottom edge after climbing out).
			const double DistCam = FVector::Dist(Pos, CamE);
			if (NearCm > 0.0 && DistCam < NearCm)
			{
				continue;
			}
			const double MaxOnScreen = NearCm > 0.0 ? FMath::Max(DistCam * 0.12, 1.0) : 1e9;
			const double Diameter = FMath::Min(FMath::Max(D.Radius * 200.0 * VisualScale, 6.0), MaxOnScreen); // cm; tiny quads vanish under TSR
			const double Fade = FMath::Clamp(1.0 - (D.Age - (D.Life - 0.4)) / 0.4, 0.0, 1.0);
			const double Streak = FMath::Min(FMath::Max(Diameter, Speed * 100.0 / 60.0 * 0.6), FMath::Max(MaxOnScreen * 3.0, Diameter));
			const FVector ToCam = (CamE - Pos).GetSafeNormal(UE_SMALL_NUMBER, FVector::UpVector);
			FVector Along = Speed > 1e-3 ? Vel / Speed : FVector::UpVector;
			FVector Side = FVector::CrossProduct(Along, ToCam);
			if (Side.SizeSquared() < 1e-6) // moving straight at the eye: a round blob
			{
				Side = FVector::CrossProduct(FVector::UpVector, ToCam);
				Along = FVector::CrossProduct(ToCam, Side.GetSafeNormal());
			}
			Side = Side.GetSafeNormal() * (0.5 * Diameter);
			Along = Along.GetSafeNormal() * (0.5 * Streak);
			const FVector C = Pos - Anchor;
			SprayVerts[NumQuads * 4 + 0] = C - Along - Side;
			SprayVerts[NumQuads * 4 + 1] = C - Along + Side;
			SprayVerts[NumQuads * 4 + 2] = C + Along + Side;
			SprayVerts[NumQuads * 4 + 3] = C + Along - Side;
			const FColor Col(255, 255, 255, uint8(FMath::Clamp(Fade, 0.0, 1.0) * 255.0));
			for (int32 K = 0; K < 4; ++K)
			{
				SprayColors[NumQuads * 4 + K] = Col;
			}
			++NumQuads;
		}
	}
	for (int32 V = NumQuads * 4; V < NumVerts; ++V)
	{
		SprayVerts[V] = FVector::ZeroVector;
		SprayColors[V] = FColor(255, 255, 255, 0);
	}
	if (bGrow || SprayMesh->GetNumSections() == 0)
	{
		TArray<int32> Tris;
		TArray<FVector2D> UV;
		TArray<FVector> Normals;
		Tris.SetNumUninitialized(SprayQuadCapacity * 6);
		UV.SetNumUninitialized(NumVerts);
		Normals.Init(FVector::UpVector, NumVerts); // the material sets the shading normal
		for (int32 I = 0; I < SprayQuadCapacity; ++I)
		{
			const int32 B = I * 4;
			Tris[I * 6 + 0] = B; Tris[I * 6 + 1] = B + 1; Tris[I * 6 + 2] = B + 2;
			Tris[I * 6 + 3] = B; Tris[I * 6 + 4] = B + 2; Tris[I * 6 + 5] = B + 3;
			UV[B + 0] = FVector2D(0, 0); UV[B + 1] = FVector2D(1, 0); UV[B + 2] = FVector2D(1, 1); UV[B + 3] = FVector2D(0, 1);
		}
		static const TArray<FProcMeshTangent> NoTangents;
		SprayMesh->CreateMeshSection(0, SprayVerts, Tris, Normals, UV, SprayColors, NoTangents, false);
		if (SprayMaterialRef)
		{
			SprayMesh->SetMaterial(0, SprayMaterialRef);
		}
	}
	else
	{
		static const TArray<FVector> NoNormals;
		static const TArray<FVector2D> NoUV;
		static const TArray<FProcMeshTangent> NoTangents;
		SprayMesh->UpdateMeshSection(0, SprayVerts, NoNormals, NoUV, SprayColors, NoTangents);
	}
	SprayMesh->SetVisibility(true);
}

// --- Reflections -------------------------------------------------------------------------------

void UAVWaterSubsystem::UpdateReflectionLighting()
{
	IConsoleVariable* Mode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.HardwareRayTracing.LightingMode"));
	const int32 Want = CVarReflectionHitLighting.GetValueOnGameThread();
	if (!Mode || Want <= 0)
	{
		RestoreReflectionLighting();
		return;
	}
	bool bNear = Want >= 2;
	if (!bNear && Surface)
	{
		const UWorld* World = GetWorld();
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
		const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (Frames && PC && PC->PlayerCameraManager)
		{
			const double R = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation()).Length();
			bNear = (bHasOcean && FMath::Abs(R - SeaRadius) < 1500.0) || CameraDepth > -1500.0; // sea, or a lake under the camera
		}
	}
	if (bNear)
	{
		if (SavedLumenLightingMode < 0)
		{
			SavedLumenLightingMode = Mode->GetInt();
		}
		if (Mode->GetInt() < 1)
		{
			Mode->Set(1, ECVF_SetByCode);
		}
	}
	else
	{
		RestoreReflectionLighting();
	}
}

void UAVWaterSubsystem::UpdateReflectionMode(const AV::DVec3& Cam)
{
	const double Above = CVarSkyReflectionAbove.GetValueOnGameThread();
	const double CamR = Cam.Length();
	if (Above <= 0.0 || CamR < 1.0)
	{
		RestoreReflectionMode();
		return;
	}
	const FAVSurfacePoint& Col = Column(Cam / CamR);
	const double Height = CamR - Surface->GetMeanRadius() - (Col.bUnderwater ? Col.WaterSurfaceHeight : Col.Height);
	// A quarter lower on the way down, so that flying level near the limit doesn't switch back and forth.
	const bool bOn = SavedWaterReflection >= 0;
	if (Height < (bOn ? 0.75 : 1.0) * Above)
	{
		RestoreReflectionMode();
		return;
	}
	if (!bOn)
	{
		IConsoleVariable* Mode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Water.SingleLayer.Reflection"));
		if (Mode && Mode->GetInt() == 1) // 0 or 2 is somebody's choice: leave it
		{
			SavedWaterReflection = 1;
			Mode->Set(2, ECVF_SetByCode);
		}
	}
}

void UAVWaterSubsystem::RestoreReflectionMode()
{
	if (SavedWaterReflection < 0)
	{
		return;
	}
	if (IConsoleVariable* Mode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Water.SingleLayer.Reflection")))
	{
		Mode->Set(SavedWaterReflection, ECVF_SetByCode);
	}
	SavedWaterReflection = -1;
}

void UAVWaterSubsystem::RestoreReflectionLighting()
{
	if (SavedLumenLightingMode < 0)
	{
		return;
	}
	if (IConsoleVariable* Mode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.HardwareRayTracing.LightingMode")))
	{
		Mode->Set(SavedLumenLightingMode, ECVF_SetByCode);
	}
	SavedLumenLightingMode = -1;
}

// --- Materials and the underwater view ---------------------------------------------------------

void UAVWaterSubsystem::UpdateMaterialParameters()
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return;
	}
	// Light on froth (FoamMode 2): a white diffuse skin facing up, lit by the sun and the sky,
	// as emissive radiance = irradiance / pi. Not shadowed: froth in a cliff's shadow glows a little.
	FLinearColor FoamLight = FLinearColor::Black, FoamSky = FLinearColor::Black;
	float CausticSun = 0.0f; // the direct sun's share of the light on the water (caustics need it)
	if (const UWorld* World = GetWorld())
	{
		const APlayerController* PC = World->GetFirstPlayerController();
		const UAVSkySubsystem* Sky = World->GetSubsystem<UAVSkySubsystem>();
		const UDirectionalLightComponent* Sun = Sky ? Sky->GetSunLight() : nullptr;
		if (Sun && PC && PC->PlayerCameraManager)
		{
			const FVector Up = AV::ToFVector(Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation()).Normalized());
			const FLinearColor SunE = Sun->GetLightColor() * Sun->Intensity * (Sun->IsVisible() ? 1.0f : 0.0f);
			const float SunUp = FMath::Max(0.0f, float(FVector::DotProduct(-Sun->GetDirection(), Up)));
			const FLinearColor SkyE = FLinearColor(0.55f, 0.75f, 1.0f) * (0.18f * FMath::Max(SunE.GetLuminance(), 1.0f) + 0.6f) * FMath::Max(Sky->GetDaylight(), 0.002f);
			FoamLight = (SunE * SunUp + SkyE) * (1.0f / PI);
			const float Direct = (SunE * SunUp).GetLuminance();
			CausticSun = Direct / FMath::Max(Direct + SkyE.GetLuminance(), 1e-3f);
			LastCausticSun = CausticSun;
			FoamLight.A = 0.0f;
			FoamSky = SkyE * (FMath::Max(0.0f, CVarFoamSkyFill.GetValueOnGameThread()) / PI);
			FoamSky.A = 0.0f;
		}
	}
	const bool bRipples = bRippleAnchored && CVarRipples.GetValueOnGameThread();
	FVector CentreE = FVector::ZeroVector;
	if (bRipples)
	{
		CentreE = Frames->FrameLocalToEngine(RippleAnchor + RippleAxisX * Ripples.CentreX() + RippleAxisY * Ripples.CentreY());
	}
	const float InvSize = float(1.0 / (Ripples.N * Ripples.Cell * 100.0));
	auto Apply = [&](UMaterialInstanceDynamic* M, double Chop)
	{
		if (!M)
		{
			return;
		}
		M->SetScalarParameterValue(TEXT("Choppiness"), float(Chop));
		M->SetScalarParameterValue(TEXT("WaveTime"), float(WorldTime()));
		M->SetScalarParameterValue(TEXT("UseWaveTime"), CVarCpuWaveTime.GetValueOnGameThread() ? 1.0f : 0.0f);
		M->SetScalarParameterValue(TEXT("RippleStrength"), (bRipples && CVarRippleShading.GetValueOnGameThread()) ? 1.0f : 0.0f);
		M->SetScalarParameterValue(TEXT("RippleNormalScale"), CVarRippleNormals.GetValueOnGameThread());
		M->SetScalarParameterValue(TEXT("RippleFoamScale"), CVarRippleFoam.GetValueOnGameThread());
		M->SetScalarParameterValue(TEXT("FoamOpacityScale"), CVarFoamOpacity.GetValueOnGameThread());
		M->SetScalarParameterValue(TEXT("FoamCrisp"), FMath::Clamp(CVarFoamCrisp.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("FoamMode"), float(FMath::Clamp(CVarFoamMode.GetValueOnGameThread(), 0, 2)));
		M->SetScalarParameterValue(TEXT("DebugFoam"), FMath::Max(0.0f, CVarDebugFoam.GetValueOnGameThread()));
		M->SetScalarParameterValue(TEXT("MinRoughness"), FMath::Clamp(CVarMinRoughness.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("CoefficientScale"), FMath::Max(CVarCoefficientScale.GetValueOnGameThread(), 0.0f));
		M->SetScalarParameterValue(TEXT("MaxRoughness"), FMath::Clamp(CVarMaxRoughness.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("WindMs"), float(AV::Water::WindFromChop(OceanChop))); // the sea's wind, which follows the weather's slowly
		M->SetVectorParameterValue(TEXT("WindWay"), ToLinear(WindWay));
		M->SetVectorParameterValue(TEXT("FoamLight"), FoamLight);
		M->SetVectorParameterValue(TEXT("FoamSky"), FoamSky);
		M->SetScalarParameterValue(TEXT("FoamAlbedo"), FMath::Clamp(CVarFoamAlbedo.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("WaterSpecular"), FMath::Clamp(CVarWaterSpecular.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("DebugFlat"), FMath::Max(0.0f, CVarDebugFlat.GetValueOnGameThread()));
		M->SetVectorParameterValue(TEXT("RippleCentre"), ToLinear(CentreE));
		M->SetVectorParameterValue(TEXT("RippleAxisX"), ToLinear(RippleAxisX));
		M->SetVectorParameterValue(TEXT("RippleAxisY"), ToLinear(RippleAxisY));
		M->SetScalarParameterValue(TEXT("RippleInvSize"), InvSize);
		M->SetScalarParameterValue(TEXT("RippleTexel"), 1.0f / float(FMath::Max(Ripples.N, 1)));
		M->SetScalarParameterValue(TEXT("RippleCaustics"), bRipples ? FMath::Clamp(CVarRippleCaustics.GetValueOnGameThread(), 0.0f, 10.0f) * float(AV::Water::RippleCausticShare(RippleBedDepth)) : 0.0f);
		// Depth of the bed: the column under the eye stands in for the shallows around it (the rings
		// fade by 30 m); clamped so a deep column does not turn the estimate into a focus.
		M->SetScalarParameterValue(TEXT("BedDepth"), float(FMath::Clamp(RippleBedDepth, 0.05, 3.0)));
		M->SetScalarParameterValue(TEXT("CausticSun"), CausticSun);
		M->SetScalarParameterValue(TEXT("CausticCrisp"), FMath::Clamp(CVarCausticCrisp.GetValueOnGameThread(), 1.0f, 4.0f));
		M->SetScalarParameterValue(TEXT("CausticTint"), FMath::Clamp(CVarCausticTint.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("CausticFresnel"), FMath::Clamp(CVarCausticFresnel.GetValueOnGameThread(), 0.0f, 1.0f));
		M->SetScalarParameterValue(TEXT("DebugCaustics"), FMath::Max(0.0f, CVarDebugCaustics.GetValueOnGameThread()));
		M->SetScalarParameterValue(TEXT("MinReflectUp"), FMath::Sin(FMath::DegreesToRadians(FMath::Clamp(CVarMinReflectDeg.GetValueOnGameThread(), 0.0f, 30.0f))));
	};
	Apply(OceanMID, OceanChop);
	Apply(LakeMID, LakeChop);
	Apply(PoolMID, LakeChop);
	Apply(RiverMID, 0.0);
	const bool bLakeWater = CVarLakeWater.GetValueOnGameThread();
	for (UMaterialInstanceDynamic* M : {LakeMID.Get(), PoolMID.Get()})
	{
		if (M)
		{
			M->SetScalarParameterValue(TEXT("Lake"), bLakeWater ? 1.0f : 0.0f);
			M->SetScalarParameterValue(TEXT("InlandOn"), 0.0f);
		}
	}
	if (OceanMID)
	{
		const bool bMap = bLakeWater && Inland.IsValid();
		OceanMID->SetScalarParameterValue(TEXT("InlandOn"), bMap ? 1.0f : 0.0f);
		if (bMap)
		{
			OceanMID->SetVectorParameterValue(TEXT("InlandCentre"), ToLinear(Frames->FrameLocalToEngine(Inland.Up * Inland.Radius)));
			OceanMID->SetVectorParameterValue(TEXT("InlandAxisX"), ToLinear(Inland.AxisX));
			OceanMID->SetVectorParameterValue(TEXT("InlandAxisY"), ToLinear(Inland.AxisY));
			OceanMID->SetScalarParameterValue(TEXT("InlandInvSize"), float(1.0 / (2.0 * Inland.HalfExtent * AV::MetresToUU)));
		}
	}
	const AV::Water::Optics Lake = AV::Water::LakeSurfaceOptics();
	for (UMaterialInstanceDynamic* M : {OceanMID.Get(), LakeMID.Get(), RiverMID.Get()})
	{
		if (M)
		{
			M->SetVectorParameterValue(TEXT("LakeAbsorption"), ToLinear(Lake.Absorption));
			M->SetVectorParameterValue(TEXT("LakeScattering"), ToLinear(Lake.Scattering));
		}
	}
	if (PoolMID)
	{
		const AV::Water::Optics Marsh = AV::Water::MarshSurfaceOptics();
		PoolMID->SetVectorParameterValue(TEXT("LakeAbsorption"), ToLinear(Marsh.Absorption));
		PoolMID->SetVectorParameterValue(TEXT("LakeScattering"), ToLinear(Marsh.Scattering));
	}
}

double UAVWaterSubsystem::LakeShare(const AV::DVec3& P, EAVWaterKind Kind) const
{
	if (!CVarLakeWater.GetValueOnGameThread())
	{
		return 0.0;
	}
	return Kind == EAVWaterKind::Lake ? 1.0 : Inland.Sample(P);
}

void UAVWaterSubsystem::UpdateUnderwater(float DeltaTime)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!World || !Frames || !PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const FVector CamE = PC->PlayerCameraManager->GetCameraLocation();
	const FAVWaterSample W = QueryWater(CamE);
	CameraDepth = W.bHasWater ? W.Depth : -1.0e9;
	const bool bUnder = W.bHasWater && W.Depth > 0.0;
	// Per-frame log (AV.Water.LogFrames seconds): which of the camera's depth, the underwater
	// view's switch, the ocean's visibility or the clocks is wrong on a frame where the surface
	// is missing (Kanpeki PR 44: dry seabed under open sky while floating in a moderate sea).
	if (LogFramesLeft <= 0.0f && CVarLogFrames.GetValueOnGameThread() > 0.0f)
	{
		LogFramesLeft = CVarLogFrames.GetValueOnGameThread();
		IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.LogFrames"))->Set(TEXT("0"), ECVF_SetByConsole);
	}
	if (LogFramesLeft > 0.0f)
	{
		LogFramesLeft -= DeltaTime;
		// The wave the old texture origin drew under the camera: the camera was under the drawn
		// (one-sided) surface wherever "cam above old drawn" goes negative.
		double OldDrawn = 0.0;
		if (W.bHasWater)
		{
			const AV::DVec3 P = Frames->EngineToFrameLocal(CamE);
			const double R = P.Length();
			if (R > 1.0)
			{
				const AV::DVec3 SurfaceP = P * ((R + W.MeanDepth) / R);
				OldDrawn = AV::Water::SampleWaves(SurfaceP + OceanOldTexShift, WorldTime(), W.Chop).Height;
			}
		}
		UE_LOG(LogAetherVoxel, Log, TEXT("AVWater frame t %.3f (real %.3f) dt %.4f | cam depth %+.3f mean %+.3f wave %+.3f chop %.2f has %d | underwater active %d weight %.2f wet %.2f | ocean visible %d hidden %d builds %d | tex origin %s (old shift %.2f m): old drawn wave %+.3f, cam above old drawn %+.3f"),
			World->GetTimeSeconds(), World->GetRealTimeSeconds(), DeltaTime, W.bHasWater ? W.Depth : -999.0, W.bHasWater ? W.MeanDepth : -999.0,
			W.bHasWater ? W.Depth - W.MeanDepth : 0.0, W.bHasWater ? W.Chop : 0.0, W.bHasWater ? 1 : 0,
			(CVarUnderwater.GetValueOnGameThread() && ((W.bHasWater && W.Depth > -2.5) || WetVisor > 0.0f)) ? 1 : 0,
			UnderwaterVolume ? UnderwaterVolume->BlendWeight : 0.0f, WetVisor,
			(Ocean && Ocean->IsVisible()) ? 1 : 0, bWaterHidden ? 1 : 0, OceanBuilds,
			bOceanTexFromBounds ? TEXT("bounds centre") : TEXT("mesh origin (old)"), OceanOldTexShift.Length(), OldDrawn,
			W.bHasWater ? -W.MeanDepth - OldDrawn : -999.0);
	}
	if (bCameraWasUnder && !bUnder)
	{
		WetVisor = 1.0f; // surfaced: water runs off the visor
	}
	bCameraWasUnder = bUnder;
	WetVisor = FMath::Max(0.0f, WetVisor - DeltaTime / 5.0f);

	// Active while the camera is within reach of the surface (half-in views, waves washing over
	// the visor) or the visor is still wet.
	const bool bActive = CVarUnderwater.GetValueOnGameThread() && ((W.bHasWater && W.Depth > -2.5) || WetVisor > 0.0f);
	if (!bActive)
	{
		if (UnderwaterVolume)
		{
			UnderwaterVolume->BlendWeight = 0.0f;
		}
		return;
	}
	if (!UnderwaterVolume)
	{
		UMaterialInterface* Base = GetDefault<UAVRenderSettings>()->UnderwaterMaterial.LoadSynchronous();
		if (!Base)
		{
			return;
		}
		UnderwaterMID = UMaterialInstanceDynamic::Create(Base, this, TEXT("AV_UnderwaterMID"));
		FActorSpawnParameters SP;
		SP.Name = TEXT("AV_UnderwaterPostProcess");
		SP.ObjectFlags |= RF_Transient;
		UnderwaterVolume = World->SpawnActor<APostProcessVolume>(APostProcessVolume::StaticClass(), FTransform::Identity, SP);
		if (!UnderwaterVolume || !UnderwaterMID)
		{
			return;
		}
		UnderwaterVolume->bUnbound = true;
		UnderwaterVolume->Priority = 5.0f;
		UnderwaterVolume->Settings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, UnderwaterMID));
		if (RippleTexture)
		{
			UnderwaterMID->SetTextureParameterValue(TEXT("RippleTex"), RippleTexture);
		}
	}
	UnderwaterVolume->BlendWeight = 1.0f;

	// Frame-local mean-surface depth of the camera, its texture-space position, the light.
	const AV::DVec3 CamL = Frames->EngineToFrameLocal(CamE);
	const AV::DVec3 Up = CamL.Normalized();
	const double MeanDepth = W.bHasWater ? W.MeanDepth : -10.0;
	LastMeanDepth = MeanDepth;
	const double Chop = W.bHasWater ? W.Chop : OceanChop;

	FVector SunDir = FVector(0.3, 0.2, 0.93).GetSafeNormal();
	FLinearColor SunE = FLinearColor::Black;
	float Daylight = 1.0f;
	if (const UAVSkySubsystem* Sky = World->GetSubsystem<UAVSkySubsystem>())
	{
		Daylight = Sky->GetDaylight();
		if (const UDirectionalLightComponent* Sun = Sky->GetSunLight())
		{
			SunDir = -Sun->GetDirection();
			SunE = Sun->GetLightColor() * Sun->Intensity * (Sun->IsVisible() ? 1.0f : 0.0f);
		}
	}
	// Sky light on the water: a fraction of the clear-day sun, fading at night.
	const FLinearColor SkyE = FLinearColor(0.55f, 0.75f, 1.0f) * (0.18f * FMath::Max(SunE.GetLuminance(), 1.0f) + 0.6f) * FMath::Max(Daylight, 0.002f);
	LastSunLum = SunE.GetLuminance();
	LastSkyLum = SkyE.GetLuminance();
	LastDaylight = Daylight;
	// Sunlight refracts into the water: steeper below the surface (Snell).
	AV::DVec3 SunW = -Up;
	AV::Water::Refract(-AV::ToDVec(SunDir), Up, 1.0, AV::Water::RefractiveIndex, SunW);

	const double InLake = W.bHasWater ? LakeShare(CamL, W.Kind) : 0.0;
	const AV::Water::Optics O = OpticsOf(InLake);
	const FVector CamRight = PC->PlayerCameraManager->GetCameraRotation().Quaternion().GetRightVector();
	const FVector CamUp = PC->PlayerCameraManager->GetCameraRotation().Quaternion().GetUpVector();
	FVector RipCentreRel = FVector::ZeroVector;
	if (bRippleAnchored)
	{
		RipCentreRel = Frames->FrameLocalToEngine(RippleAnchor + RippleAxisX * Ripples.CentreX() + RippleAxisY * Ripples.CentreY()) - CamE;
	}
	UMaterialInstanceDynamic* M = UnderwaterMID;
	M->SetScalarParameterValue(TEXT("CamDepth"), float(MeanDepth));
	M->SetVectorParameterValue(TEXT("WaterUp"), ToLinear(Up));
	M->SetVectorParameterValue(TEXT("TexOrigin"), FLinearColor(WrapMetres(CamL.X), WrapMetres(CamL.Y), WrapMetres(CamL.Z), 0.0f));
	M->SetScalarParameterValue(TEXT("Chop"), float(Chop));
	M->SetScalarParameterValue(TEXT("WaveTime"), float(WorldTime()));
	M->SetScalarParameterValue(TEXT("UseWaveTime"), CVarCpuWaveTime.GetValueOnGameThread() ? 1.0f : 0.0f);
	M->SetVectorParameterValue(TEXT("SunDir"), ToLinear(SunDir));
	M->SetVectorParameterValue(TEXT("SunDirWater"), ToLinear(SunW));
	M->SetVectorParameterValue(TEXT("SunE"), SunE);
	M->SetVectorParameterValue(TEXT("SkyE"), SkyE);
	// Like a diver's red filter, but in the visor: less of each colour is lost on the way to the eye.
	const double Balance = FMath::Clamp(double(CVarColourBalance.GetValueOnGameThread()), 0.0, 1.0) * AV::Render::Underwater::BalanceAtDepth(MeanDepth)
		* AV::Render::Underwater::LakeBalance(InLake);
	const AV::Render::Underwater::Medium Seen = AV::Render::Underwater::SeenThroughVisor(O, Balance);
	M->SetVectorParameterValue(TEXT("Absorption"), ToLinear(Seen.Absorption));
	M->SetVectorParameterValue(TEXT("Scattering"), ToLinear(Seen.Scattering));
	// This volume outranks the sky's, so it repeats the sky's own bias. Zero change at the surface.
	const UAVSkySubsystem* SkyForExposure = World->GetSubsystem<UAVSkySubsystem>();
	UnderwaterVolume->Settings.bOverride_AutoExposureBias = SkyForExposure && SkyForExposure->ControlsExposure();
	UnderwaterVolume->Settings.AutoExposureBias = (SkyForExposure ? SkyForExposure->GetExposureBias() : 0.0f)
		+ float(AV::Render::Underwater::DarkenEv(O, MeanDepth, CVarDepthDarkening.GetValueOnGameThread()))
		+ float(AV::Render::Underwater::LakeDarkenEv(InLake) * FMath::Clamp(MeanDepth / 0.5, 0.0, 1.0)); // from the surface down, not at once
	M->SetScalarParameterValue(TEXT("WetVisor"), WetVisor * FMath::Clamp(CVarWetVisorDraw.GetValueOnGameThread(), 0.0f, 1.0f));
	M->SetScalarParameterValue(TEXT("MeniscusAbove"), FMath::Clamp(CVarMeniscusAbove.GetValueOnGameThread(), 0.0f, 1.0f));
	M->SetScalarParameterValue(TEXT("ViewEdgeClamp"), CVarViewEdgeClamp.GetValueOnGameThread() > 0.5f ? 1.0f : 0.0f);
	M->SetVectorParameterValue(TEXT("CamRight"), ToLinear(CamRight));
	M->SetVectorParameterValue(TEXT("CamUp"), ToLinear(CamUp));
	M->SetVectorParameterValue(TEXT("RippleCentreRel"), ToLinear(RipCentreRel));
	M->SetVectorParameterValue(TEXT("RippleAxisX"), ToLinear(RippleAxisX));
	M->SetVectorParameterValue(TEXT("RippleAxisY"), ToLinear(RippleAxisY));
	M->SetScalarParameterValue(TEXT("RippleInvSize"), float(1.0 / (Ripples.N * Ripples.Cell * 100.0)));
	M->SetScalarParameterValue(TEXT("RippleStrength"), bRippleAnchored ? 1.0f : 0.0f);
}

FAVWaterSurfaceStats UAVWaterSubsystem::SampleSurfaceStats(const FVector& EnginePosition, float RadiusM) const
{
	FAVWaterSurfaceStats Out;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !bRippleAnchored || !Ripples.IsInitialised())
	{
		return Out;
	}
	double X = 0.0, Y = 0.0;
	RipplePlane(Frames->EngineToFrameLocal(EnginePosition), X, Y);
	const double Cell = Ripples.Cell;
	const int32 Ci = int32(FMath::FloorToDouble(X / Cell) - double(Ripples.GetOriginX()));
	const int32 Cj = int32(FMath::FloorToDouble(Y / Cell) - double(Ripples.GetOriginY()));
	const int32 Span = FMath::Clamp(int32(FMath::CeilToDouble(FMath::Max(RadiusM, 0.0f) / Cell)), 0, Ripples.N);
	int32 Count = 0, Foamy = 0;
	Out.MaxFoam = Out.MaxSlope = Out.MaxHeight = 0.0f;
	for (int32 J = FMath::Max(Cj - Span, 0); J <= FMath::Min(Cj + Span, Ripples.N - 1); ++J)
	{
		for (int32 I = FMath::Max(Ci - Span, 0); I <= FMath::Min(Ci + Span, Ripples.N - 1); ++I)
		{
			if (FMath::Square(I - Ci) + FMath::Square(J - Cj) > Span * Span)
			{
				continue;
			}
			float Gx = 0.0f, Gy = 0.0f;
			Ripples.GradientAtCell(I, J, Gx, Gy);
			const float F = Ripples.FoamAtCell(I, J);
			Out.MaxFoam = FMath::Max(Out.MaxFoam, F);
			Out.MaxSlope = FMath::Max(Out.MaxSlope, FMath::Sqrt(Gx * Gx + Gy * Gy));
			Out.MaxHeight = FMath::Max(Out.MaxHeight, FMath::Abs(Ripples.HeightAtCell(I, J)));
			Foamy += F > 0.1f ? 1 : 0;
			++Count;
		}
	}
	Out.FoamCover = Count > 0 ? float(Foamy) / float(Count) : 0.0f;
	return Out;
}

void UAVWaterSubsystem::TraceState(const FString& Label) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const FVector CamE = PC->PlayerCameraManager->GetCameraLocation();
	// Ripple field: strongest height, slope-free foam and how far its centre trails the camera.
	float MaxH = 0.0f, MaxFoam = 0.0f;
	for (int32 J = 0; J < Ripples.N && Ripples.IsInitialised(); ++J)
	{
		for (int32 I = 0; I < Ripples.N; ++I)
		{
			MaxH = FMath::Max(MaxH, FMath::Abs(Ripples.HeightAtCell(I, J)));
			MaxFoam = FMath::Max(MaxFoam, Ripples.FoamAtCell(I, J));
		}
	}
	const double OceanOff = bOceanBuilt ? (Frames->EngineToFrameLocal(CamE).Normalized() * SeaRadius - OceanBuiltAt).Length() : -1.0;
	int32 LakesVisible = 0;
	for (const auto& It : Lakes)
	{
		LakesVisible += (It.Value.Component && It.Value.Component->IsVisible()) ? 1 : 0;
	}
	// Spray near the eye (the glow hunt) and the ripple field's steepest slope and froth (the wake look).
	int32 SprayNear = 0;
	double SprayNearest = -1.0;
	for (const AV::Water::Droplet& D : Spray.Droplets())
	{
		const double Dm = FVector::Dist(Frames->FrameLocalToEngine(D.Position), CamE) * 0.01;
		SprayNear += Dm < 1.0 ? 1 : 0;
		SprayNearest = SprayNearest < 0.0 ? Dm : FMath::Min(SprayNearest, Dm);
	}
	UE_LOG(LogAetherVoxel, Log,
		TEXT("AVWater trace [%s] spray %d live, %d within 1 m, nearest %.2f m (near fade %.2f m, draw %d) | ripple slope max %.3f, foam > 0.1 on %.2f %%, > 0.4 on %.2f %% | foam crisp %.2f width %.2f push %.2f normals %.2f"),
		*Label, int32(Spray.Num()), SprayNear, SprayNearest, CVarSprayNearFade.GetValueOnGameThread(), CVarSprayDraw.GetValueOnGameThread() ? 1 : 0,
		Ripples.MaxSlope(), Ripples.FoamCoverage(0.1f) * 100.0, Ripples.FoamCoverage(0.4f) * 100.0,
		CVarFoamCrisp.GetValueOnGameThread(), CVarWakeFoamWidth.GetValueOnGameThread(), CVarWakePush.GetValueOnGameThread(), CVarRippleNormals.GetValueOnGameThread());
	{
		// Rings: the field's model and curvature, and the caustic contrast it gives on the bed
		// under the eye (thin lens: 0.25 x depth x curvature x gain; ~0.1 starts to show).
		const double Curv = Ripples.MaxCurvature();
		const double Gain = CVarRippleCaustics.GetValueOnGameThread();
		UE_LOG(LogAetherVoxel, Log,
			TEXT("AVWater trace [%s] rings: model %d, curvature max %.2f /m, bed %.2f m, caustics gain %.2f crisp %.2f sun share %.2f -> contrast %.2f, ripple step %.3f ms (avg), view edge clamp %d"),
			*Label, Ripples.Model, Curv, RippleBedDepth, Gain, CVarCausticCrisp.GetValueOnGameThread(), LastCausticSun,
			0.25 * FMath::Clamp(RippleBedDepth, 0.05, 3.0) * Curv * Gain, LastRippleMs,
			CVarViewEdgeClamp.GetValueOnGameThread() > 0.5f ? 1 : 0);
	}
	const FAVWaterSample W = QueryWater(CamE);
	UE_LOG(LogAetherVoxel, Log,
		TEXT("AVWater trace [%s] cam depth %+.3f mean %+.3f wave %+.3f | underwater pp %s weight %.2f wet visor %.2f | chop ocean %.3f lake %.3f wind %.2f | sun %.1f sky %.2f daylight %.2f | ocean %s visible %d built %d off %.1f m spacing %.1f | lakes %d (%d visible, %d trims) | ripples %s max h %.3f foam %.2f | min reflect %.3f | hidden water %d lakes %d"),
		*Label, CameraDepth, LastMeanDepth, W.bHasWater ? W.Depth - W.MeanDepth : 0.0,
		CVarUnderwater.GetValueOnGameThread() ? TEXT("on") : TEXT("off"), UnderwaterVolume ? UnderwaterVolume->BlendWeight : -1.0f, WetVisor,
		OceanChop, LakeChop, WindAtCamera, LastSunLum, LastSkyLum, LastDaylight,
		bOceanBuilt ? TEXT("built") : TEXT("none"), (Ocean && Ocean->IsVisible()) ? 1 : 0, OceanBuilds, OceanOff, OceanBuiltSpacing,
		Lakes.Num(), LakesVisible, LakeTrims.Num(),
		bRippleAnchored ? TEXT("anchored") : TEXT("off"), MaxH, MaxFoam,
		FMath::Sin(FMath::DegreesToRadians(FMath::Clamp(CVarMinReflectDeg.GetValueOnGameThread(), 0.0f, 30.0f))),
		bWaterHidden ? 1 : 0, bLakesHidden ? 1 : 0);
}

static FAutoConsoleCommandWithWorldAndArgs GAVWaterTraceCmd(
	TEXT("AV.Water.TraceNow"),
	TEXT("AV.Water.TraceNow [label] — log one line with every time-dependent input of the water's look."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (const UAVWaterSubsystem* Water = UAVWaterSubsystem::Get(World))
		{
			Water->TraceState(Args.Num() > 0 ? Args[0] : FString(TEXT("-")));
		}
	}));

void UAVWaterSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!Surface)
	{
		return;
	}
	Lines.Add(FString::Printf(TEXT("water     ocean %s  lakes %d (search %.0f km)  ocean build %.2f ms  chop %.2f (wind %.1f m/s)"),
		bHasOcean ? TEXT("yes") : TEXT("no"), Lakes.Num(), LakesQueryRadius / 1000.0, LastOceanBuildMs, OceanChop, WindAtCamera));
	if (CameraDepth > -50.0)
	{
		Lines.Add(FString::Printf(TEXT("water     camera %+.2f m  ripples %.2f ms  spray %d (cols %d, %d queried)  splashes %d  pawns %d  ripple bad %llu/%llu%s"),
			CameraDepth, LastRippleMs, int32(Spray.Num()), SprayColumns.Num(), SprayColumnQueries, SplashCount, PawnWater.Num(), (unsigned long long)Ripples.NonFiniteCells, (unsigned long long)Ripples.RejectedDisturbances,
			WetVisor > 0.0f ? TEXT("  wet visor") : TEXT("")));
	}
}

static FAutoConsoleCommandWithWorldAndArgs GAVWaterSplashCmd(
	TEXT("AV.Water.Splash"),
	TEXT("AV.Water.Splash [SizeM=1] [SpeedMs=8] — splash on the water 6 m in front of the camera (spray, ripples, sound)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		UAVWaterSubsystem* Water = UAVWaterSubsystem::Get(World);
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (!Water || !PC || !PC->PlayerCameraManager)
		{
			return;
		}
		const float Size = Args.Num() > 0 ? FCString::Atof(*Args[0]) : 1.0f;
		const float Speed = Args.Num() > 1 ? FCString::Atof(*Args[1]) : 8.0f;
		const FVector At = PC->PlayerCameraManager->GetCameraLocation() + PC->PlayerCameraManager->GetCameraRotation().Vector() * 600.0;
		const FAVWaterSample W = Water->QueryWater(At);
		if (!W.bHasWater)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Water.Splash: no water 6 m ahead."));
			return;
		}
		Water->DisturbWater(W.SurfacePosition, Size * 0.5f, 0.0f, 0.0f, FVector::ZeroVector, Speed);
	}));
