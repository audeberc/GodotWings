@tool
class_name GWWater
extends Node3D

## The water a vessel floats in: the counterpart of GWWind. Drop ONE in the
## world and every GWBoatBody auto-finds it. On its own it is still water at
## `level` moving with a steady current; a host that models waves gives it a
## `wave_source` and everything that asks the water where it is — hulls now, a
## submerged body later — rides the same sea that is drawn.
##
## Frames: positions are NED from the world origin, like the vehicles'. The
## surface is reported as an NED down coordinate (smaller = higher).
##
## Convention: `current_toward_deg` is the compass bearing the water moves
## TOWARD (0 = N, 90 = E) — a current "sets" toward, where a wind blows from.

## Height of still water above the world origin plane (m, up). The NED down
## coordinate of the surface at the origin is its negative.
@export var level: float = 0.0
## Steady current speed (m/s).
@export var current_speed: float = 0.0:
	set(v): current_speed = maxf(v, 0.0)
## Direction the current sets TOWARD (deg, compass).
@export_range(0.0, 360.0) var current_toward_deg: float = 0.0
## Water density (kg/m³): 1025 sea, 1000 fresh.
@export var density: float = 1025.0
## Radius (m) of the sphere the still surface follows, so sea level stays true
## kilometres from the origin of a tangent-plane world. 0 = a flat plane.
@export var earth_radius: float = 0.0

## Waves, when a host has them: Callable(north, east, depth, t) -> Vector4 with
##   x   surface elevation above still water (m, up) at (north, east)
##   yzw the water's own motion there (NED, m/s) at `depth` below still water
## Left unset the water is flat. It is called once per hull column per physics
## tick, so it must be cheap and must not allocate.
var wave_source := Callable()
## The seabed, when a host knows it: Callable(north, east) -> NED down
## coordinate of the bottom. Left unset the bottom is unknown and taken as deep.
var bottom_source := Callable()


## The current as a velocity (NED, m/s).
func current_ned() -> Vector3:
	var a := deg_to_rad(current_toward_deg)
	return current_speed * Vector3(cos(a), sin(a), 0.0)


## NED down coordinate of the STILL surface at (north, east).
func still_down(north: float, east: float) -> float:
	var down := -level
	if earth_radius > 0.0:
		down += (north * north + east * east) / (2.0 * earth_radius)
	return down


## The water at a point and sim-time: x = NED down coordinate of the surface
## above/below that point, yzw = the water's velocity at the point (NED, m/s:
## current plus the waves' orbital motion, which dies away with depth).
func sample(pos_ned: Vector3, t: float) -> Vector4:
	var still := still_down(pos_ned.x, pos_ned.y)
	var c := current_ned()
	if not wave_source.is_valid():
		return Vector4(still, c.x, c.y, 0.0)
	var w: Vector4 = wave_source.call(pos_ned.x, pos_ned.y, maxf(pos_ned.z - still, 0.0), t)
	return Vector4(still - w.x, c.x + w.y, c.y + w.z, w.w)


## NED down coordinate of the surface (waves included) at (north, east).
func surface_down(north: float, east: float, t: float) -> float:
	var still := still_down(north, east)
	if not wave_source.is_valid():
		return still
	var w: Vector4 = wave_source.call(north, east, 0.0, t)
	return still - w.x


## How far a point is under the surface (m; negative = above it).
func depth_of(pos_ned: Vector3, t: float) -> float:
	return pos_ned.z - surface_down(pos_ned.x, pos_ned.y, t)


## NED down coordinate of the seabed at (north, east); INF where it is unknown.
func bottom_down(north: float, east: float) -> float:
	if not bottom_source.is_valid():
		return INF
	return float(bottom_source.call(north, east))
