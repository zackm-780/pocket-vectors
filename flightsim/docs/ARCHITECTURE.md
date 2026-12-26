# Architecture

## 1. Data flow

```
        ┌───────────┐  ActionState   ┌───────────────┐ ControlInputs (pilot)
SDL ───▶│ input/    │──────────────▶ │ PilotControls │───────────────┐
        └───────────┘                └───────────────┘               ▼
                                                            ┌────────────────┐ ControlInputs (final)
         NavDatabase ◀── data/nav     FlightPlan ──▶ ┌────▶│ autopilot/     │────────────┐
              │                                        │    │ AP / FD / A/T  │            ▼
              ▼                                        │    └────────────────┘   ┌────────────────┐
        ┌───────────┐  NavState                       │      AutopilotState     │ sim/           │
        │ nav/      │─────────────────────────────────┤                          │ FlightModel    │
        │ Navigator │◀──────── AircraftState ─────────┼──────────────────────────│ (JSBSim)       │
        └───────────┘                                  │                          └───────▲────────┘
              │                                        │                                  │ ground
              ▼                                        ▼                                  │ queries
        ┌──────────────────────────────────────────────────────┐   ┌──────────────────────┴───┐
        │ Renderers: Sky → Terrain → Airports → HUD → UI/Map   │◀──│ world/ TerrainService     │◀── data/terrain
        └──────────────────────────────────────────────────────┘   │ (TerrainQuery)            │
                                                                     └───────────────────────────┘
```

All cross-module data passes through the **contract types in `src/core/`** (section 5). Modules
depend on `core/`, never on each other's internals. Example: the HUD reads `AircraftState`,
`NavState` and `AutopilotState` and never includes JSBSim or Navigator headers.

## 2. Source tree and ownership

```
flightsim/
  CMakeLists.txt, cmake/            build, deps (FetchContent), toolchains        WP-00, P1
  src/
    main.cpp                        entry point                                     WP-00
    core/                           SHARED CONTRACTS (additive changes only)        WP-00 (+maintainer)
    app/                            App, game state machine, CLI, scenarios         WP-00, P3
    platform/                       SDL window, GL context, timing, platform detect WP-00, P1
    gfx/                            GL loader, shaders, buffers, textures, camera,   WP-00 base;
                                    RTC helpers, screenshot                          W2/W4/W5/H1 add files
    input/                          InputSystem, bindings, PilotControls            P2
    sim/                            FlightModel (JSBSim), profiles, ground callback F1, F3
    world/terrain/                  tile IO, cache, TerrainService                  W1
    world/                          TerrainRenderer, SkyRenderer, AirportRenderer,  W2, W4, W5, W9a,
                                    ObstacleDb, Landmarks, CityBlocks               W9b, W9c
    nav/                            NavDatabase, FlightPlan, FMS IO, procedures,    N2, N3, N4, N5
                                    Navigator, ApproachBuilder, MagVar
    autopilot/                      Autopilot, FlightDirector, AutoThrottle         N6
    traffic/                        other aircraft: paths, pool, airports, radio    A1, A3-A8
    hud/                            Renderer2D, StrokeFont, Hud, NavHud             H1, H2, H3
    ui/                             menu framework, screens, on-screen keyboard,    H4, H5
                                    MapPage
    audio/                          procedural audio                                S1
  assets/
    aircraft/<id>.ini               aircraft profiles                               F2, F4
    jsbsim-overlay/                 fixes layered over stock JSBSim files           F2, F4
    scenarios/*.ini                 start / test scenarios                          any WP (own files)
  tests/                            doctest unit tests, mirrors src/ layout          each WP its own subdir
  tools/terrain/                    terrain pipeline (Python)                       W3
  tools/nav/                        nav pipeline (Python)                           N1, N4
  tools/probe/                      device probe program                            P1
  port/                             PortMaster launch script and metadata          P1
  docs/                             these documents                                 maintainer; WPs update their sections
```

## 3. Frame loop and threading

```
loop:
  dtS = clock.tick()                                      // wall time, clamped to 0.1 s
  actions = input.poll()                                  // SDL events → ActionState
  stateMachine.update(actions)                            // menus/map consume input when open
  if (state == Flying && !paused):
      pilot = pilotControls.update(actions, profile, aircraftState, dtS)
      accumulatorS += dtS * timeScale (U4: 1, 2, 4 or 8)
      while accumulatorS >= kSimDtS (1/120):
          final = autopilot.update(pilot, aircraftState, navState, kSimDtS)
          flightModel.step(final, kSimDtS)                // JSBSim Run()
          aircraftState = flightModel.state()
          solidLandmarks.update(playerPose)               // every step: hitting one is a crash (W9b)
          traffic.tick(playerView, simTimeS)              // every 12th step: 10 Hz of sim time (A1)
          accumulatorS -= kSimDtS
      navState = navigator.update(aircraftState, dtS)
  terrain.update(cameraGeo)                               // schedule loads, publish finished tiles
  render: sky → terrain → city blocks → airports → landmarks → traffic → clouds → chase model
          → rain and snow → world overlays → HUD → UI/map overlays → swap
```

- **Main thread:** input, sim, nav, autopilot and **all GL calls**.
- **One worker thread** (W1): tile file IO and CPU-side mesh building. It never touches GL or JSBSim.
  Finished tiles are published to the main thread through a queue. GPU uploads are limited per
  frame (budget set by W2).
- The sim runs at 120 Hz no matter what the frame rate is. The `sim_hz` setting is stored but not
  used: the step is always `kSimDtS` (`core/SimTime.h`).
- Pause stops the accumulator. Menus and the map can open while paused.
- **Frame timing (X3):** `app/FrameStats` gets one record per frame: the CPU time of each pass
  (update, terrain, airports, landmarks, city, clouds, model, overlay, HUD, swap; SDL's
  performance counter), the view and the cloud state. It writes the log lines and session tables
  described in DEVICE.md §6.
  `perf_gpu_sync` adds a `glFinish` after each pass. `graphics_quality` (`app/RenderQuality`) sets
  the terrain LOD, the uploads per frame and the terrain detail noise, live from the settings menu.

## 4. Coordinate frames and units

| Frame | Definition | Used for |
|---|---|---|
| **Geodetic** | WGS84 latitude/longitude in degrees (`double`). Altitude in ft or m **MSL** (D16). | Positions everywhere: state, nav DB, plans, terrain queries |
| **NED** | Local north-east-down at the aircraft | JSBSim Euler angles (`rollRad`, `pitchRad`, `headingTrueRad`), velocities |
| **Body** | x forward, y right, z down (JSBSim body axes), origin at CG | Eye offset, rates |
| **ECEF** | WGS84 earth-centered earth-fixed, meters (`double`) | Rendering anchors (RTC) |
| **Camera/eye** | GL convention: x right, y up, −z forward | View matrix |
| **HUD virtual** | 640×480 virtual pixels, origin top-left, y down. Scaled to the drawable; wider aspect ratios extend the width. | All 2D drawing |

**Rendering (D7):** each mesh stores a `double` ECEF anchor and `float` vertex offsets in ECEF axes.
Per draw: `t = float(anchorEcef - cameraEcef)`, and model-view = `cameraRotation * translate(t)`.
The camera rotation maps ECEF axes to eye axes (built from NED attitude plus the lat/lon rotation).
Never put absolute ECEF coordinates in floats.

**Units:** every physical quantity carries a unit suffix (CONVENTIONS.md). Math is done in SI and
radians. Aviation units (ft, kt, NM, fpm, degrees) are fine in state snapshots, data files and display
code. Conversions live in `core/Units.h`. **Headings, courses and bearings are true internally.**
Magnetic is used only for display and user input, converted with `MagVar` (N2, from `data/nav/magvar.bin`).

## 5. Shared contracts (`src/core/`)

WP-00 created these headers. **The headers in `src/core/` are now authoritative**; the sketches
below show names, units and semantics. WP-00 also added `core/SimTime.h` (`kSimHz`, `kSimDtS`,
`kMaxFrameDtS`), `core/Assert.h`, the `LatLon` / `Vec3d` / `Mat3d` types in `Geo.h`
(`crossTrackM` and `alongTrackM` take `LatLon`), `wrap2Pi` / `wrap180`,
`AircraftProfile::eyeOffsetBodyM[3]` + `hasEyeOffset`, and `FlatTerrain` / `SyntheticNavDb`
(with `findRunway()`). Later additive changes: P2 added `Axis::BugRate`, `Action::Quit`,
`ActionState::repeatCount[]` (auto-repeats fired in the current hold, for accelerated bug steps)
and `core/MessageQueue.h` (fixed ring of short HUD feedback messages, ticked once per frame; U1
added `Message::lifeS` / `tag`, `postFor()` and `drop()` for a longer message that can be removed). N2
documented `Ils::locWidthDeg` as the total course width and `freqMhz = 0` as untuned. The
maintainer added `Approach` / `ApproachTransition` to `NavTypes.h` (the one approach type that N4's
real CIFP procedures and N5's synthesized approaches both produce) and
`NavDatabase::navaidsNear()` (default empty). F1 added `FlapDetent::vfeKt` (per-detent flap limit; 0 = use the profile `vfeKt`)
and stores extra profile sections `[crash]`/`[ground]` as `crash.*`/`ground.*` keys in
`AircraftProfile::properties` (documented in `src/sim/README.md`). W8a added
`TaxiwayKind`, `Taxiway` and `Apron` to `NavTypes.h` (OpenStreetMap geometry, DATA.md 5.8-5.9; points
are `LatLon`, so `NavTypes.h` includes `Geo.h`) and `Airport::taxiways` / `Airport::aprons` (empty
without OSM data). A4 added `AirportOps` and `Airport::ops` (how an airport is run, DATA.md 5.11;
empty without `airport_ops.csv`). After WP-00 lands, changes are **additive only** (CLAUDE.md).
Every struct must have safe defaults, so a zero-initialised value means "nothing / invalid".

```cpp
namespace fsim {

constexpr int kMaxEngines = 4;

// ---------- core/Units.h ----------
// kFtPerM, kMPerFt, kMPerNm, kKtPerMps, kMpsPerKt, kFpmPerMps, kDegPerRad, kRadPerDeg,
// kEarthRadiusM (mean, 6371008.8), WGS84 a/f constants. Inline helpers: ftToM(), mToFt(), ...

// ---------- core/Geo.h ----------
struct GeoPos { double latDeg = 0, lonDeg = 0; double altMslM = 0; };
struct Ecef   { double x = 0, y = 0, z = 0; };
Ecef   geodeticToEcef(const GeoPos&);
GeoPos ecefToGeodetic(const Ecef&);
double greatCircleDistM(double lat1Deg, double lon1Deg, double lat2Deg, double lon2Deg);
double initialBearingTrueRad(double lat1Deg, double lon1Deg, double lat2Deg, double lon2Deg);
void   destinationPoint(double latDeg, double lonDeg, double bearingTrueRad, double distM,
                        double& outLatDeg, double& outLonDeg);
double crossTrackM(/* point, leg start, leg end */);   // signed: + = right of track
double alongTrackM(/* point, leg start, leg end */);
// NED<->ECEF rotation helpers, wrapPi(), wrap360()

// ---------- core/AircraftState.h ----------   produced by sim/FlightModel, read by everyone
struct EngineState {
  bool  running = false;
  float throttleCmdNorm = 0;     // 0..1 as commanded
  float n1Pct = 0, n2Pct = 0;    // turbines (0 for pistons)
  float rpm = 0;                 // pistons/props (0 for jets)
  float thrustLbf = 0;
  bool  reverserDeployed = false;
};
struct AircraftState {
  bool   valid = false;
  double simTimeS = 0;
  // position
  double latDeg = 0, lonDeg = 0, altMslFt = 0;
  float  altAglFt = 0;              // above terrain/runway surface under the CG
  // Additive (X1): indicated altitude = altMslFt + altBaroOffsetFt (0 while the altimeter is set
  // to the real QNH, the default); altimeterSettingHpa is what the pilot has set. See core/Baro.h.
  float  altBaroOffsetFt = 0, altimeterSettingHpa = 1013.25f;
  float  terrainElevFt = 0;
  // attitude and rates (NED)
  float  rollRad = 0, pitchRad = 0, headingTrueRad = 0;
  float  pRadps = 0, qRadps = 0, rRadps = 0;
  // air data
  float  iasKt = 0, tasKt = 0, mach = 0, alphaDeg = 0, betaDeg = 0, vsFpm = 0, nzG = 1;
  // ground data
  float  gsKt = 0, trackTrueRad = 0;
  float  velNorthMps = 0, velEastMps = 0, velDownMps = 0;
  // wind at aircraft
  float  windFromTrueDeg = 0, windKt = 0;
  // eye point relative to CG, body axes, meters
  float  eyeBodyM[3] = {0, 0, 0};
  // configuration
  float  flapPosNorm = 0;           // actual surface position 0..1
  int    flapDetent = 0;            // currently selected detent index
  float  gearPosNorm = 1;           // 1 = down and locked
  bool   gearRetractable = false;
  bool   wowAny = false, wowAll = false;   // weight on wheels
  float  speedbrakePosNorm = 0;
  float  elevTrimNorm = 0, aileronTrimNorm = 0, rudderTrimNorm = 0;   // -1..1
  float  brakeLeftNorm = 0, brakeRightNorm = 0;
  bool   parkingBrake = false;
  int    engineCount = 0;
  EngineState engines[kMaxEngines];
  float  fuelTotalLbs = 0;
  float  fuelFlowLbsPerHr = 0, fuelCapacityLbs = 0;   // additive (F6): all engines, all tanks
  float  grossWeightLbs = 0;   // additive (H9): JSBSim inertia/weight-lbs, for the speed bugs
  // warnings
  bool   stallWarning = false, overspeed = false;
  bool   crashed = false;
  char   crashReason[48] = {0};
};

// ---------- core/ControlInputs.h ----------   produced by input/PilotControls, modified by autopilot/, consumed by sim/
struct ControlInputs {
  float elevatorNorm = 0, aileronNorm = 0, rudderNorm = 0;   // -1..1 (elevator +1 = nose up)
  float throttleNorm[kMaxEngines] = {0, 0, 0, 0};            // 0..1
  bool  reverseThrust = false;
  float mixtureNorm = 1;                                     // pistons
  float elevTrimNorm = 0, aileronTrimNorm = 0, rudderTrimNorm = 0; // absolute, -1..1
  int   flapDetent = 0;                                      // index into profile detents
  bool  gearDown = true;
  float speedbrakeNorm = 0;                                  // 0..1
  float brakeLeftNorm = 0, brakeRightNorm = 0;
  bool  parkingBrake = false;
  float steeringNorm = 0;                                    // -1..1, usually follows rudder
  bool  speedbrakeArmed = false;  // additive (F10): auto deploy at touchdown (sim/SpeedbrakeArm)
};

// ---------- core/AircraftProfile.h ----------   parsed from assets/aircraft/<id>.ini by sim/
struct FlapDetent { float cmdNorm = 0; char label[8] = {0}; };   // "UP", "10", "15"...
enum class AircraftCategory { Piston, Turboprop, Jet };
struct AircraftProfile {
  std::string id, displayName, jsbsimModel;
  AircraftCategory category = AircraftCategory::Piston;
  int engineCount = 1;
  std::vector<FlapDetent> flapDetents;
  bool hasRetractableGear = false, hasSpeedbrake = false, hasReversers = false, hasAutothrottle = false;
  // speeds, kt IAS
  float vs0Kt = 0, vs1Kt = 0, vrKt = 0, vrefKt = 0, vappKt = 0, vfeKt = 0, vnoKt = 0, vneKt = 0;
  float vmoKt = 0, mmo = 0, cruiseKt = 0, cruiseAltFt = 0;
  float stallWarnAlphaDeg = 0;
  // start configurations
  int   approachFlapDetent = 0, takeoffFlapDetent = 0;
  // autopilot gains and limits (N6 defines the keys; generic map keeps core stable)
  std::map<std::string, float> autopilot;
  // JSBSim property overrides for non-standard models (F1 defines the keys)
  std::map<std::string, std::string> properties;
  float eyeOffsetBodyM[3] = {0, 0, 0}; bool hasEyeOffset = false;  // additive (WP-00): [view]
  std::string externalModel;   // additive (V1): [view] external_model, "" = from category
  float wingspanM = 0;         // additive (V1): [view] wingspan_m
  float gearHeightM = 0;       // additive (V1): [view] gear_height_m, reference point above ground
  float cruiseFuelFlowLbsHr = 0;  // additive (F6): [cruise] fuel_flow_lbs_hr, all engines, measured
  std::vector<float> stallWarnAlphaByFlapDeg;  // additive (F5): [warnings] stall_warn_alpha_by_flap_deg, one per detent
  std::vector<float> vsByFlapKt;               // additive (F5): [speeds_kt] vs_by_flap, measured 1 g stall per detent
  float refWeightLbs = 0;  // additive (H9): [speeds_kt] ref_weight_lbs, the profile speeds' weight (0 = no scaling)
  float trimStepNorm = 0;      // additive (F9): [controls] trim_step_norm, one elevator trim press (0 = PilotTuning)
  float trimRateNormPerS = 0;  // additive (F9): [controls] trim_rate_norm_per_s, held past 0.3 s (0 = PilotTuning)
  float pitchExpo = -1;        // additive (F9): [controls] pitch_expo, left stick Y expo (< 0 = [axes] left_pitch_expo)
};
// additive (F5): the warning alpha for the actual flap position (interpolated between detents;
// stallWarnAlphaDeg without per-detent values). FlightModel and the HUD both call it.
float stallWarnAlphaForFlapDeg(const AircraftProfile& p, float flapPosNorm);

// ---------- core/TerrainQuery.h ----------   implemented by world/terrain (W1); used by sim, renderers, HUD, nav
enum class LandClass : uint8_t { Unknown = 0, Water, Tree, Shrub, Grass, Crop, Urban, Bare,
                                 SnowIce, Wetland, Mangrove, Moss };
struct FlattenArea {               // e.g. a runway rectangle plus margin, forced to one elevation
  double latDeg[4], lonDeg[4];     // convex quad, CCW
  float  elevM;
  float  blendM = 60;              // blend distance back to natural terrain
  bool   graded = false;           // additive (W1b): straight grade along a centerline...
  double gradeLatDeg[2], gradeLonDeg[2];  // ...from end 0 to end 1 (clamped beyond the ends)
  float  gradeElevM[2];            // elevation at each end; elevM stays their mean
  int    priority = 0;             // additive (W1b): higher wins where areas overlap, the lower
};                                 //   blends into it (no step); ties: the longer grade
class TerrainQuery {
 public:
  virtual ~TerrainQuery() = default;
  // Surface elevation (after flattening), meters MSL. NEVER blocks: uses the best loaded LOD,
  // and returns 0 (sea level) if nothing is loaded.
  virtual float elevationM(double latDeg, double lonDeg) const = 0;
  virtual LandClass landClass(double latDeg, double lonDeg) const = 0;
  virtual void  addFlattenArea(const FlattenArea& area) = 0;
  virtual void  clearFlattenAreas() = 0;
  // Ask for full detail around a point (ground contact, start positions).
  virtual void  prefetch(double latDeg, double lonDeg, float radiusM) = 0;
  // True when the finest available LOD around the point is resident (gate for spawning).
  virtual bool  isDetailReady(double latDeg, double lonDeg) const = 0;
};
// WP-00 ships FlatTerrain (constant elevation, honours FlattenArea) for tests and fallback.

// ---------- core/NavTypes.h ----------
enum class AirportType { Large, Medium, Small, Seaplane, Unknown };
struct Ils {
  char   ident[6] = {0}; float freqMhz = 0;
  double locLatDeg = 0, locLonDeg = 0; float locCourseTrueDeg = 0; float locWidthDeg = 5;
  double gsLatDeg = 0, gsLonDeg = 0;  float gsElevFt = 0; float gsAngleDeg = 3; float tchFt = 50;
  bool   hasGs = true; bool synthesized = false;
};
struct Runway {                       // ONE LANDING DIRECTION (e.g. "28R")
  std::string airportIdent, ident, oppositeIdent;
  double thrLatDeg = 0, thrLonDeg = 0; float thrElevFt = 0;     // landing threshold (displacement applied)
  double startLatDeg = 0, startLonDeg = 0;                      // physical start of pavement
  double endLatDeg = 0, endLonDeg = 0; float endElevFt = 0;     // far end
  float  headingTrueDeg = 0, lengthFt = 0, widthFt = 0, displacedFt = 0;
  bool   hard = true, lighted = false, approxGeometry = false;
  std::optional<Ils> ils;
};
enum class TaxiwayKind { Taxiway, Taxilane };                                    // additive (W8a)
struct Taxiway { long long osmWayId = 0; TaxiwayKind kind = TaxiwayKind::Taxiway;  // additive (W8a):
                 std::string ref; float widthM = 0; bool hard = true;               // one segment, split
                 std::vector<LatLon> points; };                                    // at shared nodes
struct Apron { long long osmWayId = 0; bool hard = true; std::vector<LatLon> points; };  // W8a, open ring
struct AirportOps {                  // additive (A4), DATA.md 5.11; empty / 0 = not known
  std::string towerCall, towerHours, approachCall;  // empty towerCall = no tower; local hours
  float towerMhz = 0, groundMhz = 0, ctafMhz = 0, atisMhz = 0;
  float patternAltMslFt = 0;         // for light aircraft
  std::vector<std::string> rightTraffic;  // landing directions with right traffic: "28R"
};
struct Airport {
  std::string ident, name, iso;  double latDeg = 0, lonDeg = 0; float elevFt = 0;
  AirportType type = AirportType::Unknown;
  std::vector<Runway> runways;  // both directions of every runway
  std::vector<Taxiway> taxiways; std::vector<Apron> aprons;  // additive (W8a), OSM, may be empty
  AirportOps ops;                    // additive (A4)
};
enum class NavaidType { Vor, VorDme, Vortac, Tacan, Ndb, NdbDme, Dme };
struct Navaid { std::string ident, name; NavaidType type; float freqKhz = 0;
                double latDeg = 0, lonDeg = 0; float elevFt = 0; float magVarDeg = 0; float rangeNm = 0; };
enum class WaypointKind { Airport, Runway, Vor, Ndb, Fix, LatLon, Synthetic };
enum class AltConstraintKind { None, At, AtOrAbove, AtOrBelow, Between };
struct AltConstraint { AltConstraintKind kind = AltConstraintKind::None; float altFt = 0, alt2Ft = 0; };
struct Waypoint { std::string ident; WaypointKind kind = WaypointKind::Fix; double latDeg = 0, lonDeg = 0; };
enum class LegType { IF, TF, CF, DF, CA, VA, FA, HM, HA, HF, RF };   // ARINC 424 subset (NAVIGATION.md)
enum class LegSource { Plan, Sid, Star };                              // additive (N8)
struct Leg {
  LegType type = LegType::TF;  Waypoint to;
  float courseTrueDeg = 0;                 // CF/CA/VA/FA
  AltConstraint alt;  float speedLimitKt = 0;  bool flyOver = false;
  bool  missedApproach = false;
  double arcCenterLatDeg = 0, arcCenterLonDeg = 0; float arcRadiusNm = 0; bool arcRight = true; // RF
  LegSource source = LegSource::Plan;      // additive (N8): SID / STAR legs can be replaced as a whole
};
enum class ApproachKind { None, Ils, Loc, Rnav, Vor, Ndb, Visual };
struct FlightPlan {
  std::string originIdent, destIdent, depRunway, arrRunway, approachId;
  ApproachKind approachKind = ApproachKind::None;
  float cruiseAltFt = 0;
  std::vector<Leg> legs;
  int activeLeg = -1;                      // index into legs, -1 = none
  int approachStartLeg = -1;               // first approach leg (legs[approachStartLeg..] = approach+missed), -1 = none (N3)
  std::string sidId, sidTransition, starId, starTransition, approachTransition;  // additive (N8)
};

// ---------- core/NavDatabase.h ----------   implemented by nav/ (N2); WP-00 ships SyntheticNavDb (XTST)
class NavDatabase {
 public:
  virtual ~NavDatabase() = default;
  virtual const Airport* findAirport(std::string_view ident) const = 0;
  virtual std::vector<const Airport*> nearestAirports(double latDeg, double lonDeg, int maxCount,
                                                      float maxDistNm) const = 0;
  virtual std::vector<const Airport*> searchAirports(std::string_view text, int maxCount) const = 0;
  virtual std::vector<const Navaid*> findNavaids(std::string_view ident) const = 0;  // may be ambiguous
  virtual std::vector<Waypoint> findFixes(std::string_view ident) const = 0;          // may be ambiguous
  virtual std::vector<const Airport*> airportsInBox(double south, double west,
                                                    double north, double east) const = 0;
  virtual float magVarDeg(double latDeg, double lonDeg) const = 0;   // + = east
};

// ---------- core/NavState.h ----------   produced by nav/Navigator (N5), read by HUD, map, autopilot
enum class NavSource { None, Gps, Vor, Loc };
enum class NavPhase { None, Departure, Enroute, Terminal, Approach, Missed };
struct NavState {
  NavSource source = NavSource::None;  NavPhase phase = NavPhase::None;
  char  activeWptIdent[8] = {0};  double wptLatDeg = 0, wptLonDeg = 0;
  char  nextWptIdent[8] = {0};
  float distToWptNm = 0, eteToWptS = 0, distToDestNm = 0, eteToDestS = 0;
  float bearingToWptTrueDeg = 0, desiredTrackTrueDeg = 0, crossTrackNm = 0;   // xtk + = right of course
  float cdiDeflection = 0;      // ±1 = full scale (2 dots), clamped to ±1.25; + = course is RIGHT
  float cdiFullScaleNm = 0;     // GPS scaling in use (0 when angular)
  bool  toFlag = true;
  // vertical
  bool  gsValid = false;  float gsDeflection = 0;   // ±1 full scale, clamped to ±1.25; + = glidepath ABOVE aircraft
  float targetAltFt = 0;  float requiredVsFpm = 0;  // advisory VNAV
  // approach
  bool  locValid = false; char approachName[16] = {0};
  float minimumsFt = 0;   bool minimumsIsDa = true;   // DA (MSL) or MDA (MSL)
  float distToThresholdNm = 0;
  float magVarDeg = 0;    // at aircraft position, + = east
  // Additive (N5): advisory VNAV and bookkeeping, zero / false when not applicable.
  bool vnavValid = false;   // advisory 3 degree path to targetAltFt exists (aircraft above it)
  float vnavDevFt = 0;      // path altitude - aircraft altitude: + = path ABOVE the aircraft
  float todDistNm = 0;      // distance to the top of descent along the route; 0 = at/past it
  int activeLegIndex = -1;  // FlightPlan::legs index of the active leg, -1 = none
  bool onFinal = false;     // active leg lies on the final approach course (non-missed)
  bool turnActive = false;      // additive (N10): in a fly-by turn, guidance relative to the arc
  float turnBankDeg = 0;        // additive (N10): feed-forward bank for the arc, + = right
  float turnRadiusNm = 0;       // additive (N10): fly-by radius at the present GS (drawing)
  float legTrackTrueDeg = 0;    // additive (N10): the active leg's own course
};

// ---------- core/AutopilotState.h ----------   produced by autopilot/ (N6), read by HUD
enum class LatMode  { Off, Roll, Hdg, Nav, Loc };
enum class VertMode { Off, Pitch, Alt, AltCapture, Vs, Gs, Flc, Ga };  // Ga additive (N7)
enum class SpdMode  { Off, Speed, Retard, Thrust };                    // Thrust additive (N7)
struct AutopilotState {
  bool apEngaged = false, fdOn = false, atEngaged = false;
  LatMode latActive = LatMode::Off, latArmed = LatMode::Off;
  VertMode vertActive = VertMode::Off, vertArmed = VertMode::Off;
  SpdMode spdActive = SpdMode::Off;
  float hdgBugMagDeg = 0, altBugFt = 0, vsBugFpm = 0, spdBugKt = 0;
  float fdPitchCmdDeg = 0, fdRollCmdDeg = 0; bool fdValid = false;
  bool  disconnectWarning = false;          // flashing AP OFF
  float thrustTargetNorm = 0;               // additive (N7): SpdMode::Thrust throttle, 1 = TOGA
};

// ---------- core/Actions.h ----------   semantic input actions (P2 binds physical inputs to these)
enum class Axis { Pitch, Roll, Rudder, ThrottleRate, LookYaw, LookPitch, BugRate, Count };  // BugRate (P2)
enum class Action { TrimNoseUp, TrimNoseDown, FlapsUp, FlapsDown, GearToggle, Brakes, ParkingBrake,
                    SpeedbrakeCycle, ReverseToggle, HudDeclutter, MapToggle, Pause, LookHold,
                    LookLeft, LookRight, LookBack, LookDown,
                    ApToggle, AtToggle, FdToggle, HdgMode, NavMode, AprMode, AltMode, VsMode,
                    HdgBugDec, HdgBugInc, AltBugDec, AltBugInc, SyncBugs, NavSourceCycle, DirectTo,
                    RudderTrimLeft, RudderTrimRight, MenuUp, MenuDown, MenuLeft, MenuRight,
                    MenuAccept, MenuBack, Screenshot,
                    Quit,                              // additive (P2)
                    BaroInc, BaroDec, BaroStd,         // additive (I1)
                    OverlayPreset,                     // additive (W6)
                    GoAround, FlcMode,                 // additive (N7): L1 + L3, L1 + Start
                    ViewToggle,                        // additive (V1): L2 + L3, C
                    PlanUndo,                          // additive (N11b): R1 + Start, Ctrl+Z
                    TimeScaleCycle,                    // additive (U4): L2 + X, T
                    RadioCall,                         // additive (A9): L2 + A, Y
                    RadioPickUp,                       // additive (A9): in its list, L2 + D-pad up, 1
                    RadioPickRight,                    // additive (A9): L2 + D-pad right, 2
                    RadioPickDown,                     // additive (A9): L2 + D-pad down, 3
                    RadioPickLeft,                     // additive (A9): L2 + D-pad left, 4
                    Count };
struct ActionState {
  float axis[(int)Axis::Count] = {};          // -1..1 after deadzone/curve
  bool  down[(int)Action::Count] = {};        // held
  bool  pressed[(int)Action::Count] = {};     // edge this frame (with auto-repeat where bound)
  int   repeatCount[(int)Action::Count] = {}; // additive (P2): auto-repeats in the current hold
};

// ---------- core/Log.h, core/Ini.h, core/Csv.h, core/Paths.h ----------
// LOG_INFO/WARN/ERROR(fmt, ...) → stderr + conf/log file; Ini (sections, typed getters with defaults);
// Csv (header-indexed rows, streaming); Paths (asset root, data root, conf root resolution).
}
```

## 6. Rendering

- **API:** GLES 2.0 / GLSL ES 1.00 is the baseline. Desktop uses a GL 2.1 context and the same code:
  every GL function is loaded with `SDL_GL_GetProcAddress` (gfx loader), and shaders get a preamble
  (`#version 100` + `precision mediump float;` on ES, `#version 120` + empty precision macros on
  desktop). Optional extensions (MSAA, 32-bit indices, anisotropy) are queried at runtime and
  must have fallbacks. Use 16-bit indices for meshes ≤ 65,535 vertices.
- **Pass order:** sky (full-screen gradient using the inverse view-projection) → terrain → city
  blocks (W9c, below) → airports (runway surface, then markings with polygon offset, then lights as
  point sprites) → landmarks (W9b, below) → traffic (A2) → cloud layers (W7, blended, no depth
  writes, at most three draws including the in-cloud fade) → external aircraft model in the chase
  view (V1, one draw, depth tested, back faces culled) → rain and snow (W10) → world overlays (W6,
  so they show through clouds) → HUD (2D, depth off) → UI and map overlays.
- **Landmarks (W9b):** towers, buildings and wind turbines from `obstacles.csv` (DATA §5.12).
  `world/LandmarkMesh` (pure) turns an obstacle into a few prisms and bars; the meshes and the
  collision test both use them, so what is drawn is what is solid. `world/Landmarks` keeps one static
  mesh per 0.25° cell (split at 6,000 triangles): built within 25 km, one cell a frame at most, freed
  beyond 35 km, built again when finer terrain moves the ground under it. It draws at most 6 cells and
  12,000 triangles, nearest first; a landmark less than 3 px high sinks into the ground in the vertex
  shader, so nothing pops. All lights are one point draw that blinks in the shader. LOW: buildings and
  masts within 10 km, and only those are solid.
- **City blocks (W9c):** low boxes of 2 to 4 storeys on the ground that the land cover calls Urban,
  made up from a hash of the position. `world/CityMesh` (pure) places them, clear of runways,
  taxiways, aprons and approaches; `world/CityBlocks` keeps one static mesh per level-13 terrain
  tile (built within 4 km, one a frame at most, below 3,500 ft AGL) and draws at most 8,000
  triangles and 24 tiles, nearest first, each a prefix of its boxes, so there are fewer far away. A
  box sinks into the ground in the vertex shader at the end of its distance, and all of them from
  2,500 to 3,000 ft AGL. Drawn before the airports, whose lights write no depth, so that a box
  behind a light cannot paint over it. The boxes are not solid. LOW: none.
- **Textures:** two: the W7 cloud coverage map (128 x 128 luminance, mip chain built on the CPU)
  and the terrain detail noise table that MED samples (256 x 256 RGBA, `world/TerrainRenderer`).
  Everything else is untextured.
- **Projection:** vertical FOV setting (default 55°), near 0.5 m, far = max(40 km, horizon distance
  + 20 km), capped at 400 km. 24-bit depth. If far-range precision is insufficient, W2 may split the
  frustum into near and far passes.
- **Fog/visibility:** exponential fog toward the horizon haze color, shared by sky, terrain and
  airports through a common uniform block (W4 owns the parameters).
- **HUD conformality:** horizon, pitch ladder and flight path vector must use the **same** view and
  projection as the 3D scene. `gfx/Camera` exposes `projectToHud(dirEye) → HUD virtual px`.

## 7. Flight model integration (JSBSim)

- `FGFDMExec` with root = the runtime `jsbsim/` directory, which holds `aircraft/`, `engine/` and
  `systems/` (stock files for our fleet plus `assets/jsbsim-overlay/`).
- Debug output off. The model loads by profile `jsbsim_model`.
- **Inputs** go to standard properties: `fcs/aileron-cmd-norm`, `fcs/elevator-cmd-norm`,
  `fcs/rudder-cmd-norm`, `fcs/throttle-cmd-norm[n]`, `fcs/mixture-cmd-norm[n]`, `fcs/flap-cmd-norm`,
  `gear/gear-cmd-norm`, `fcs/speedbrake-cmd-norm`, `fcs/pitch-trim-cmd-norm`,
  `fcs/roll-trim-cmd-norm`, `fcs/yaw-trim-cmd-norm`, `fcs/left-brake-cmd-norm`,
  `fcs/right-brake-cmd-norm`, `fcs/center-brake-cmd-norm`, `fcs/steer-cmd-norm`.
  Reversers and anything non-standard are mapped per aircraft through profile `[properties]`.
- **Outputs** come from `position/*`, `attitude/*`, `velocities/*`, `aero/*`, `accelerations/*`,
  `fcs/*-pos-norm`, `gear/*`, `propulsion/engine[n]/*`.
  **These names are starting points.** F1 must verify every one against JSBSim v1.3.3 and each
  model, and record the final mapping in `sim/README.md`.
- **Sign conventions (verified by WP-00):** JSBSim `fcs/elevator-cmd-norm` + = **nose down** and
  `fcs/rudder-cmd-norm` + = **yaw left**, the opposite of ours. Aileron + = roll right in both, and
  `fcs/steer-cmd-norm` + = right. `FlightModel` converts at the boundary (elevator, rudder and their
  trims are negated). No other module may talk to JSBSim properties directly.
- **Latitude:** set the IC with `SetGeodLatitudeRadIC`. `SetLatitudeDegIC` is geocentric and puts a
  40° start about 0.19° off.
- **Trim recipe (verified for c172p and 737):** settle flaps and gear with `SetHoldDown(true)`
  before trimming (737 flaps take about 25 s). `DoTrim(tFull)` already writes the elevator trim into
  `fcs/pitch-trim-cmd-norm`, so only the trimmed aileron and rudder are moved into the roll and yaw
  trims. Wind (F1, supersedes the earlier "apply wind after speed and re-trim" recipe, which fails
  for quartering crosswinds): trim in **calm air** at the requested IAS, then switch the wind on with
  `FGWinds::SetWindNED` and shift the body velocity by the same vector (IAS stays exact). Final
  starts crab the IC heading so the ground track stays on the extended centerline.
- **Weight on wheels:** `wowAny` and `wowAll` count wheel (bogey) contact points only. Contact by any
  non-wheel point is a structure strike, which sets `crashed`.
- **Stock-model quirks** (fixed by F2 in `assets/jsbsim-overlay/`): the 737 binds input sockets
  5137 and 5139; the global5000 writes `global5000.csv` to the working directory; the c310's
  constant-speed propeller cannot be trimmed, so it gets a fixed-pitch propeller. (The c310 output
  sockets 1138/1139 are already commented out in v1.3.3.)
- **Ground:** a custom `JSBSim::FGGroundCallback` (F3) answers from `TerrainQuery`, including
  runway flattening, with spawn gating on resident terrain detail.
- **Start conditions** (F1): runway (on the threshold, brakes set), final (N NM out on the 3°
  path, in approach configuration and trimmed), cruise (trimmed at profile cruise). After JSBSim trim,
  move the trimmed elevator command into `elevTrimNorm` so a centered stick holds the trim.
  Engines start with `InitRunning(-1)`. A resumed flight (U5) gives the throttle and the fuel in each
  tank: the trim then solves everything but the speed, so a climb or descent that is not in balance
  goes on as it was.
- **Eye point:** from the model's `EYEPOINT` (structural frame) converted to body axes, falling back
  to the profile `[view] eye_offset_m`.
- **Gear protection:** ignore gear-up while any wheel has weight on it.
- **Crash detection:** vertical speed at touchdown, bank or pitch limits on ground contact, or
  terrain contact with a non-gear point. Traffic (A3) and landmarks (W9b) end the flight through
  `FlightModel::crash(reason)`. Result goes to `crashed` and `crashReason`.

## 8. Data and paths

- Read-only **asset root**: the executable directory (desktop: the build or install dir; device: the
  port folder). Contains `jsbsim/`, `assets/`.
- **Data root** (large, user-built): default `<asset root>/data`, overridable with `--data-dir` or
  `data_dir` in settings. Contains `terrain/`, `nav/`, `plans/` (format in [DATA.md](DATA.md)).
- **Conf root** (writable): desktop `~/.config/flightsim/`; device `<port>/conf/`. Holds
  `settings.ini`, `controls.ini`, the log, the flight log (`flightlog.csv`; `flightlog_open.csv` is
  the flight not finished yet), the last flight (`last_flight.ini`: its start) and where it was left
  (U5: `resume.ini`, and its plan in `resume_plan.fms` or `resume_plan2.fms`).
- **Resume (U5):** `resume.ini` is the scenario of the original flight plus a `[resume]` section
  (`src/app/ResumeState.h`), written every 60 s of flight, on pause and on quit, only from a stable
  point, with `writeFileAtomic`. `Simulation::init` puts it back in its usual order: start
  condition, controls, plan and guidance, autopilot. `sim.scenario()` stays the original start. A
  file it cannot use (another `version`, cut off, an airport or terrain that is not there) falls
  back to `last_flight.ini`. `app/FlightSession` decides when, and keeps one flight log row per
  flight however often it is resumed.
- **Landing score (U1):** `app/LandingScore` (pure; the numbers are in one table) scores each
  landing. `app/FlightSession` feeds it in every run; only interactive runs write files. The flight
  log has six columns after `outcome`: `score,grade,td_dist_ft,td_offset_m,td_ias_kt,td_bank_deg`
  (`-` = none). Rows of 1.3 and 1.4 still load; an old header is rewritten once.
- **Missing data never crashes.** No terrain pack means flat ground at 0 ft (or the scenario
  elevation). No nav DB means only the synthetic airport `XTST`.

## 9. Testability hooks (WP-00 provides these; every WP uses them)

| Flag | Meaning |
|---|---|
| `--headless` | No window or GL. Runs sim + nav + autopilot only, as fast as possible |
| `--scenario <file.ini>` | Aircraft, airport/runway, start type, wind, scripted inputs |
| `--duration <s>` | Sim seconds to run (headless) |
| `--trace <file.csv>` | Writes AircraftState + NavState + AutopilotState each 0.1 s |
| `--frames <n>` / `--screenshot <file.png>` | Render n frames, save a PNG, exit (works under Xvfb + Mesa llvmpipe) |
| `--aircraft <id>`, `--data-dir <path>`, `--window WxH`, `--fullscreen`, `--show-fps` | Self-explanatory |
| `FSIM_FLIGHT_LOG=<file>` (env, U1) | Headless and `--frames` runs, which write nothing else, append their flight log row to this file |
| `FSIM_CHALLENGE_RESULTS=<file>` (env, U6) | Headless and `--frames` runs record a finished challenge in this file (interactive runs use `conf/challenges.csv`) |

**Synthetic world (always available):** airport `XTST` at 40.0000 N, 100.0000 W, elevation
2,000 ft, runway 09/27, 10,000 × 150 ft, true heading 090/270, ILS on both ends (synthesized), flat
terrain. All tests and screenshots that don't explicitly need real data use XTST.

Scenario file:

```ini
[scenario]
aircraft = c172p
airport = XTST
runway = 27
; start: runway | final | cruise
start = final
; distance_nm: final only. altitude_ft: cruise only (0 = profile cruise altitude)
distance_nm = 6
altitude_ft = 0
time_utc = 2026-06-21T18:00:00
; optional (U1, QUICK FLIGHT): route overlay and mini nav on for this flight only
quick_flight = true
; optional (U6): the flight is this challenge (DATA.md section 9)
challenge = coast_breeze
; optional fuel (F6): full | auto (plan trip + 10 % + 45 min) | 40% | 9000 (lb); unset = as loaded
fuel = full
[wind]
from_true_deg = 270
speed_kt = 10
; optional timeline "t_s = command value"
[inputs]
0.0  = throttle 1.0
12.0 = elevator 0.3
; optional
[autopilot]
engage = hdg alt
hdg_bug_mag_deg = 270
alt_bug_ft = 4000
```
INI files have **no inline comments**: a comment is a whole line starting with `;` or `#`
(DATA §4.1). Values are verbatim UTF-8.

## 10. Error handling and logging

- Exceptions are allowed at load time (parsing, JSBSim). Catch them at module boundaries and degrade
  gracefully: fall back, log, and show a message in the UI. Nothing throws per frame.
- Log to stderr and `conf/log.txt`. The PortMaster launch script sends all output, stderr included,
  to `flightsim_launch_log.txt` beside itself.
- Assert invariants with `FSIM_ASSERT`, which is active in debug builds and logs-and-continues in release.
