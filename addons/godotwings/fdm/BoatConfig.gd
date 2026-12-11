## Surface-vessel parameters — the boat analog of GWRoverConfig. Drives
## GWBoatBody.
##
## Everything is a measurable quantity. Positions are given the way a boat is
## drawn: `x` forward of midship, `y` to starboard of the centreline, heights
## above the keel line. The hull is a hard-chine form described by a handful of
## numbers (length, beam, depth, deadrise, how the bow narrows and rises); the
## draft is not an input — it is whatever floats the mass.
@tool
class_name GWBoatConfig
extends Resource

const G := 9.80665
const RHO_AIR := 1.225

@export var mass: float = 850.0             ## kg, all-up

@export_group("Inertia (kg·m²)")
## Leave at 0 to estimate from mass + the hull box. Set explicitly if measured.
@export var Ixx: float = 0.0   ## roll
@export var Iyy: float = 0.0   ## pitch
@export var Izz: float = 0.0   ## yaw

@export_group("Hull")
@export var length: float = 5.4             ## m, on the waterline
@export var beam: float = 2.1               ## m, at the chine
@export var depth: float = 0.9              ## m, keel line to gunwale
## V of the bottom (deg): the keel sits this much lower than the chines. 0 =
## flat bottom; 15–24 a fast planing hull; 5–10 a workboat.
@export_range(0.0, 35.0) var deadrise_deg: float = 18.0
## Share of the length, from the stem, over which the hull narrows to the bow.
@export_range(0.05, 0.8) var bow_fraction: float = 0.4
## How far the keel line has risen at the stem (m).
@export var bow_rise: float = 0.35
## Centre of mass: forward of midship (m, negative = aft) and above the keel
## line (m). Higher rolls more and rights itself less.
@export var cg_x: float = -0.55
@export var cg_height: float = 0.45

@export_group("Water forces")
## Skin + form resistance coefficient on the wetted surface: R = ½·ρ·S·C·u².
@export var friction_coef: float = 0.0035
## Wave-making resistance coefficient, which rises steeply toward hull speed
## (Froude number ~0.4) and is what holds a displacement hull there. A hull
## that lifts onto the plane sheds it with its wetted volume.
@export var wave_drag_coef: float = 0.003
## Cross-flow drag coefficient of the hull moving sideways through the water.
@export var sway_drag_coef: float = 1.1
## Dynamic lift of the bottom per radian of trim, on the wetted bottom area:
## what lifts a planing hull out. 0 = a pure displacement hull.
@export var planing_lift_slope: float = 0.6
## Damping ratio of the hull bobbing in heave (0.3–0.5 for most hulls).
@export_range(0.05, 1.5) var heave_damping_ratio: float = 0.4
## Damping ratio in roll. Hard chines and keels ~0.15; a round bilge ~0.05.
@export_range(0.01, 1.0) var roll_damping_ratio: float = 0.25
## Water carried along with the hull, as a share of its mass per body axis
## (x = surge, y = sway, z = heave) …
@export var added_mass: Vector3 = Vector3(0.05, 0.5, 0.9)
## … and of its inertia (x = roll, y = pitch, z = yaw).
@export var added_inertia: Vector3 = Vector3(0.15, 0.9, 0.5)

@export_group("Propulsion")
## Thrust at full throttle standing still (N).
@export var thrust_max: float = 4500.0
## Speed through the water at which full throttle gives no thrust (m/s): the
## propeller's pitch speed.
@export var thrust_free_speed: float = 34.0
## Astern thrust as a share of ahead.
@export_range(0.0, 1.0) var reverse_ratio: float = 0.5
## Engine / throttle response lag (s).
@export var thrust_time_const: float = 0.6
## Where the propeller is: forward of midship (negative = aft), to starboard,
## above the keel line (negative = below it).
@export var thruster_position: Vector3 = Vector3(-2.8, 0.0, -0.15)
@export var prop_diameter: float = 0.35
## Full-lock swivel of the thrust (deg): an outboard or a jet. 0 = a fixed shaft.
@export_range(0.0, 60.0) var thrust_vector_deg: float = 30.0

@export_group("Rudder")
## Blade area (m²): a rudder, or an outboard's leg and skeg. 0 = none.
@export var rudder_area: float = 0.03
## Full-lock rudder angle (deg).
@export_range(0.0, 60.0) var rudder_max_deg: float = 30.0
## Where it is: forward of midship (negative = aft), above the keel line.
@export var rudder_x: float = -2.85
@export var rudder_height: float = -0.2
## How much of the blade stands in the propeller's wash (0..1). In the wash a
## rudder steers from a standstill as soon as the propeller turns.
@export_range(0.0, 1.0) var rudder_in_wash: float = 0.8
## Steering actuator lag (s).
@export var steer_time_const: float = 0.25
## Fixed fin area aft (m²): a skeg or keel that keeps the hull tracking.
@export var skeg_area: float = 0.0
## Where its middle is, forward of midship (negative = aft). The further aft,
## the more stubbornly the hull holds its course.
@export var skeg_x: float = -1.5

@export_group("Wind")
## Area the wind sees from ahead and from the side (m²), above the water.
@export var windage_front: float = 1.6
@export var windage_side: float = 4.0
## Centre of that area: forward of midship and above the keel line (m).
@export var windage_x: float = 0.0
@export var windage_height: float = 1.0

@export_group("Limits")
## Heeled or pitched beyond this = capsized (a crash).
@export var capsize_deg: float = 110.0
## Running onto land faster than this (m/s) = a crash; slower, it grounds.
@export var max_grounding_speed: float = 5.0
## Friction of the hull on land.
@export var ground_friction: float = 0.6


## Inertia tensor (kg·m²), any axis left at 0 estimated from the hull box.
func inertia() -> Vector3:
	var i := Vector3(Ixx, Iyy, Izz)
	var l2 := length * length
	var w2 := beam * beam
	var h2 := depth * depth
	# A boat's mass sits low and toward the middle: a box three-quarters the
	# hull's size carries it better than the full box does.
	var k := 0.75 * 0.75
	if i.x <= 0.0: i.x = mass / 12.0 * (w2 + h2) * k
	if i.y <= 0.0: i.y = mass / 12.0 * (l2 + h2) * k
	if i.z <= 0.0: i.z = mass / 12.0 * (l2 + w2) * k
	return i


## Half-beam of the hull (m) at `x` forward of midship: full aft of the bow
## section, narrowing as a parabola to the stem.
func half_beam(x: float) -> float:
	var bow_start := length * (0.5 - bow_fraction)
	if x <= bow_start:
		return beam * 0.5
	var s := clampf((x - bow_start) / maxf(length * bow_fraction, 1e-3), 0.0, 1.0)
	return beam * 0.5 * (1.0 - s * s)


## Height of the hull bottom above the keel line (m) at (x, y): the V of the
## deadrise plus the keel line's rise toward the stem.
func bottom_height(x: float, y: float) -> float:
	var bow_start := length * (0.5 - bow_fraction)
	var rise := absf(y) * tan(deg_to_rad(deadrise_deg))
	if x > bow_start:
		var s := clampf((x - bow_start) / maxf(length * bow_fraction, 1e-3), 0.0, 1.0)
		rise += bow_rise * s * s
	return minf(rise, depth)
