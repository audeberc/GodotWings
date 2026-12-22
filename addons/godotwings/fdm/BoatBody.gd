## Surface-vessel 6-DOF dynamics — ArduRover's boat frame, on the shared
## GWVehicleBody (SITL lockstep, crash/recovery, wind, rendering, state
## reporting), floating in a GWWater.
##
## The hull is a rigid body (inertia tensor, CG at the body origin) cut into a
## grid of vertical columns. Each sub-step, every column:
##   - finds how deep it stands in the water (the GWWater's surface there,
##     sampled once per frame) and is pushed along the surface normal by the
##     weight of water it displaces. Draft, trim from a CG that is off-centre,
##     heel under a side load, roll and pitch stiffness, riding over a swell and
##     surfing down its face all come from that and nothing else;
##   - is damped in its motion through the water, and slams when it re-enters;
##   - carries dynamic lift once the bottom is moving fast at an angle to the
##     flow, which is what puts a planing hull on the plane.
## On top of the columns: resistance ahead (skin friction plus wave-making that
## walls up near hull speed), cross-flow drag along the length (so it resists
## sideslip and yaw, and the bow blows off when it is out of the water), a
## propeller whose thrust falls with speed and with the propeller coming out,
## thrust that swivels (outboard, jet) or a rudder that only bites in moving
## water or the propeller's wash, the wind on what stands above the water, and
## the ground where there is land.
##
## Everything the water does is on velocity through the WATER, so a current
## carries the boat and the waves' own motion pushes it about.
##
## Channels follow ArduRover's servo outputs: 1 = steering (1500 centre, + =
## right), 3 = throttle (1500 = stop, 2000 = full ahead, 1000 = full astern).
class_name GWBoatBody
extends GWVehicleBody

## Default config shipped with the addon; used only if `config` is left unset.
const DEFAULT_CONFIG_PATH := "res://addons/godotwings/aircraft/OutboardRHIB.tres"
## Lift-curve slope of a low-aspect blade (per rad) and where it stalls.
const FOIL_SLOPE := 2.7
const FOIL_CL_MAX := 1.1
## A column counts as fully in the water once it stands this deep (m): forces
## fade in over it rather than switching on.
const WET_RAMP := 0.08
## How far the hull sinks into land under its own weight (m): sets the contact
## stiffness.
const GROUND_SINK := 0.03
## Slope (rad) of the hull's own wave under it, at the hump and beyond.
const SQUAT_SLOPE := 0.08

@export var config: GWBoatConfig

@export_group("Water")
## Water source. Empty = auto-find the first GWWater in the scene. No GWWater =
## still water at the world origin's height.
@export var water_path: NodePath
## Columns along the length and across the beam. More = smoother forces in
## short waves, at a cost per vehicle.
@export_range(3, 21) var columns_long: int = 9
@export_range(1, 9) var columns_across: int = 5

@export_group("Manual control")
## When control_source is MANUAL, drive it like a boat: the pitch stick (↑/↓,
## channel 2) is ahead/astern and the roll stick (←/→, channel 1) steers. Off =
## channels are read exactly as from ArduRover. Ignored under SITL.
@export var manual_drive: bool = true

@export_group("Shore")
## Ground less than this far above still water (m) is not land: streamed
## photogrammetry has the sea's own surface in it, roughly, and no seabed.
## Only ground that stands higher is run aground on — unless the GWWater knows
## the bottom (its bottom_source), which is then used as it is.
@export var shore_band: float = 0.75
## Ground this far above still water or less (m), and level under the whole
## hull, is not land either. A survey's sea does not lie level with itself:
## it stands a metre or two too high in places, and slopes no more than a
## sea does. A beach slopes, and a quay has an edge the hull meets first.
## 0 = off.
@export var level_band: float = 0.0
## Colliders the ground probes skip (a host's flat fallback ground, which is
## not the sea floor).
var ground_exclude: Array[RID] = []

var _water: GWWater
var _inertia := Vector3.ONE
var _steer := 0.0          # lagged steering, -1..1 (+ = right)
var _throttle := 0.0       # lagged throttle, -1..1
var _thrust := 0.0         # N along the thruster's axis, for the model and tests
var _rest_draft := 0.0     # m, keel line below still water when floating level
var _rest_volume := 1.0    # m³ displaced at rest
var _wet := 1.0            # displaced volume as a share of the rest volume
var _aground := false
var _wave_drag := 0.0      # N, the part of its resistance that goes into making waves
var _c_heave := 0.0        # N·s/m per m² of column, heave and pitch
var _c_roll := 0.0         # ... and across the beam

# Columns: keel point (body FRD about the CG), plan area, height to the gunwale.
var _nx := 0
var _ny := 0
var _c_r := PackedVector3Array()
var _c_area := PackedFloat32Array()
var _c_h := PackedFloat32Array()
var _dx := 1.0
# The water at each column, sampled once per frame.
var _c_surf := PackedFloat32Array()      # surface, NED down
var _c_wvel := PackedVector3Array()      # water velocity, NED
var _c_norm := PackedVector3Array()      # surface normal, NED (up = -z)
var _water_v := Vector3.ZERO             # mean over the columns, NED
var _frame_t := 0.0
# Scratch per sub-step.
var _c_sub := PackedFloat32Array()       # submerged length along the column
var _c_w := PackedFloat32Array()         # column's speed down through the water
# Ground under the bow, the middle and the stern: [NED down, normal, is land].
var _ground := [[INF, Vector3(0, 0, -1), false], [INF, Vector3(0, 0, -1), false], [INF, Vector3(0, 0, -1), false]]


func _setup_vehicle() -> bool:
	if config == null and ResourceLoader.exists(DEFAULT_CONFIG_PATH):
		config = load(DEFAULT_CONFIG_PATH)
	if config == null:
		push_error("GWBoatBody: no GWBoatConfig assigned (set the `config` property).")
		return false
	# A wreck handed to the physics engine would fall through the sea to
	# whatever collider lies under it.
	crash_mode = CrashMode.SIMPLE
	_water = _resolve_water()
	_build_columns()
	_inertia = config.inertia()
	if not _solve_rest():
		push_error("GWBoatBody: the hull cannot float %.0f kg (it displaces %.2f m³ to the gunwale)."
				% [config.mass, _hull_volume(config.depth)])
		return false
	spawn_altitude = config.cg_height
	return true


func _reset_dynamics() -> void:
	_steer = 0.0
	_throttle = 0.0
	_thrust = 0.0


func _vehicle_mass() -> float:
	return config.mass


## Render frame: X = width, Y = height, Z = length.
func _default_hull_size() -> Vector3:
	return Vector3(config.beam, config.depth, config.length)


## Speed ahead through the water (m/s, body x).
func water_speed() -> float:
	return (_dcm.transposed() * (_vel_ned - _water_velocity())).x


## Keel line below still water when floating level at rest (m).
func rest_draft() -> float:
	return _rest_draft


## Touching land.
func is_aground() -> bool:
	return _aground


## Displaced volume now as a share of the volume displaced at rest.
func wetness() -> float:
	return _wet


## The part of its resistance that goes into the waves it leaves (N): times
## the distance run, the energy in its wake. For a host that draws one.
func wave_making_resistance() -> float:
	return _wave_drag


## Lagged steering (-1..1, + = right) and throttle (-1..1), for a visual model.
func steering() -> float:
	return _steer


func throttle() -> float:
	return _throttle


# --- Hull ----------------------------------------------------------------------

func _density() -> float:
	return _water.density if _water != null else 1025.0


## Cut the hull into columns. Across the beam they follow the outline, so the
## bow's columns are narrow rather than hanging in the air.
func _build_columns() -> void:
	_nx = columns_long
	_ny = columns_across
	var n := _nx * _ny
	_c_r.resize(n); _c_area.resize(n); _c_h.resize(n)
	_c_surf.resize(n); _c_wvel.resize(n); _c_norm.resize(n)
	_c_sub.resize(n); _c_w.resize(n)
	_dx = config.length / _nx
	for i in _nx:
		var x := -config.length * 0.5 + (i + 0.5) * _dx
		var half := config.half_beam(x)
		var dy := 2.0 * half / _ny
		for j in _ny:
			var y := -half + (j + 0.5) * dy
			var bottom := config.bottom_height(x, y)
			var k := i * _ny + j
			_c_r[k] = Vector3(x - config.cg_x, y, config.cg_height - bottom)
			_c_area[k] = _dx * dy
			_c_h[k] = maxf(config.depth - bottom, 0.0)
			_c_norm[k] = Vector3(0, 0, -1)
			_c_wvel[k] = Vector3.ZERO
			_c_surf[k] = 0.0


## Volume (m³) the hull displaces floating level with the keel line `draft`
## below the water.
func _hull_volume(draft: float) -> float:
	var v := 0.0
	for k in _c_r.size():
		var bottom := config.cg_height - _c_r[k].z
		v += _c_area[k] * clampf(draft - bottom, 0.0, _c_h[k])
	return v


## Find the draft that floats the mass, and size the damping from it.
func _solve_rest() -> bool:
	var need := config.mass / _density()
	if _hull_volume(config.depth) <= need:
		return false
	var lo := 0.0
	var hi := config.depth
	for _i in 40:
		var mid := 0.5 * (lo + hi)
		if _hull_volume(mid) < need:
			lo = mid
		else:
			hi = mid
	_rest_draft = 0.5 * (lo + hi)
	_rest_volume = need
	# Waterplane at rest: its area, and its second moment across the beam.
	var area := 0.0
	var i_t := 0.0
	var kb_moment := 0.0
	for k in _c_r.size():
		var bottom := config.cg_height - _c_r[k].z
		var d := clampf(_rest_draft - bottom, 0.0, _c_h[k])
		if d <= 0.0:
			continue
		area += _c_area[k]
		i_t += _c_area[k] * _c_r[k].y * _c_r[k].y
		kb_moment += _c_area[k] * d * (bottom + 0.5 * d)
	if area <= 0.0:
		return false
	var rho_g := _density() * G
	var m_heave := config.mass * (1.0 + config.added_mass.z)
	_c_heave = config.heave_damping_ratio * 2.0 * sqrt(rho_g * area * m_heave) / area
	# Roll: stiffness m·g·GM with GM = BM + KB − KG.
	var kb := kb_moment / need
	var gm := i_t / need + kb - config.cg_height
	var ixx := _inertia.x * (1.0 + config.added_inertia.x)
	_c_roll = 0.0
	if gm > 0.0 and i_t > 0.0:
		_c_roll = config.roll_damping_ratio * 2.0 * sqrt(config.mass * G * gm * ixx) / i_t
	return true


## Metacentric height at rest (m): how hard the hull rights itself. Negative =
## it will not stay upright.
func metacentric_height() -> float:
	var i_t := 0.0
	var kb_moment := 0.0
	for k in _c_r.size():
		var bottom := config.cg_height - _c_r[k].z
		var d := clampf(_rest_draft - bottom, 0.0, _c_h[k])
		if d > 0.0:
			i_t += _c_area[k] * _c_r[k].y * _c_r[k].y
			kb_moment += _c_area[k] * d * (bottom + 0.5 * d)
	return i_t / _rest_volume + kb_moment / _rest_volume - config.cg_height


## How a hull described by `cfg` would float, without building a vehicle:
## {floats, draft (m), freeboard (m), gm (m, metacentric height)}. For a host
## to check a hull someone typed in before launching it.
static func hydrostatics(cfg: GWBoatConfig, water_density := 1025.0) -> Dictionary:
	var probe := GWBoatBody.new()
	probe.config = cfg
	probe._build_columns()
	probe._inertia = cfg.inertia()
	var out := {"floats": false, "draft": 0.0, "freeboard": 0.0, "gm": 0.0}
	var need := cfg.mass / water_density
	if probe._hull_volume(cfg.depth) > need and probe._solve_rest():
		out = {"floats": true, "draft": probe._rest_draft, "freeboard": cfg.depth - probe._rest_draft,
				"gm": probe.metacentric_height()}
	probe.free()
	return out


# --- Water and ground sampling --------------------------------------------------

func _resolve_water() -> GWWater:
	if not water_path.is_empty():
		return get_node_or_null(water_path) as GWWater
	if not is_inside_tree():
		return null
	return _find_water(_wind_scene_root())


func _find_water(n: Node) -> GWWater:
	if n is GWWater:
		return n
	for c in n.get_children():
		var f := _find_water(c)
		if f != null:
			return f
	return null


func _still_down(north: float, east: float) -> float:
	return _water.still_down(north, east) if _water != null else 0.0


## The water's velocity at the CG (NED), for the forces that act on the hull as
## a whole.
func _water_velocity() -> Vector3:
	return _water_v


## Once per frame: the water at every column, the surface's slope between
## them, and the ground under the bow, the middle and the stern.
func _update_ground_sample() -> void:
	_frame_t = _sim_time
	var n := _c_r.size()
	for k in n:
		var p := _pos_ned + _dcm * _c_r[k]
		if _water == null:
			_c_surf[k] = 0.0
			_c_wvel[k] = Vector3.ZERO
		else:
			var s := _water.sample(p, _sim_time)
			_c_surf[k] = s.x
			_c_wvel[k] = Vector3(s.y, s.z, s.w)
	_water_v = Vector3.ZERO
	for k in n:
		_water_v += _c_wvel[k]
	_water_v /= maxi(n, 1)
	_update_normals()
	var half := config.length * 0.5
	var xs := [-half * 0.8 - config.cg_x, -config.cg_x, half * 0.8 - config.cg_x]
	for g in 3:
		var p := _pos_ned + _dcm * Vector3(xs[g], 0.0, 0.0)
		_ground[g] = _probe_ground(p)
	_discount_level_ground()
	# For the base class: what is under the CG. Deep water reads as far below.
	var mid: Array = _ground[1]
	_ground_normal = mid[1]
	_ground_down = mid[0] if is_finite(mid[0]) else _still_down(_pos_ned.x, _pos_ned.y) + 1000.0


## Surface normal at each column from its neighbours' heights: the slope a
## hull that long actually feels.
func _update_normals() -> void:
	for i in _nx:
		for j in _ny:
			var k := i * _ny + j
			var a := maxi(i - 1, 0) * _ny + j
			var b := mini(i + 1, _nx - 1) * _ny + j
			var c := i * _ny + maxi(j - 1, 0)
			var d := i * _ny + mini(j + 1, _ny - 1)
			var along := Vector3.ZERO
			var across := Vector3.ZERO
			if a != b:
				var pa := _pos_ned + _dcm * _c_r[a]
				var pb := _pos_ned + _dcm * _c_r[b]
				along = Vector3(pb.x - pa.x, pb.y - pa.y, _c_surf[b] - _c_surf[a])
			if c != d:
				var pc := _pos_ned + _dcm * _c_r[c]
				var pd := _pos_ned + _dcm * _c_r[d]
				across = Vector3(pd.x - pc.x, pd.y - pc.y, _c_surf[d] - _c_surf[c])
			var nrm := Vector3(0, 0, -1)
			if along.length_squared() > 1e-8 and across.length_squared() > 1e-8:
				nrm = along.cross(across)
				if nrm.length_squared() > 1e-12:
					nrm = nrm.normalized()
					if nrm.z > 0.0:
						nrm = -nrm
				else:
					nrm = Vector3(0, 0, -1)
			elif along.length_squared() > 1e-8:
				# A single row: tilt along the length only.
				var h := Vector3(along.x, along.y, 0.0)
				if h.length_squared() > 1e-8:
					nrm = Vector3(h.x * along.z, h.y * along.z, -h.length_squared()).normalized()
			_c_norm[k] = nrm


## Ground that is the picture's sea standing too high (see level_band): all
## of it under the hull within the band, level, and no more uneven from bow
## to stern than a sea is. It is taken out of the probes.
func _discount_level_ground() -> void:
	if level_band <= shore_band:
		return
	var any := false
	var top := -INF
	var bottom := INF
	for g in 3:
		var probe: Array = _ground[g]
		var up: float = _still_down(_pos_ned.x, _pos_ned.y) - float(probe[3])
		top = maxf(top, up)
		bottom = minf(bottom, up)
		if probe[2]:
			any = true
			if (probe[1] as Vector3).z > -0.985:
				return
	if not any or top > level_band or top - bottom > 0.06 * config.length:
		return
	for g in 3:
		_ground[g] = [INF, Vector3(0, 0, -1), false, _ground[g][3]]


## Ground under a NED point: [NED down, normal NED, is land, NED down of
## whatever is there]. Deep or unknown water is [INF, up, false, the still
## water's own level].
func _probe_ground(p_ned: Vector3) -> Array:
	var still := _still_down(p_ned.x, p_ned.y)
	var none := [INF, Vector3(0, 0, -1), false, still]
	if _water != null and _water.bottom_source.is_valid():
		var bottom := _water.bottom_down(p_ned.x, p_ned.y)
		if is_finite(bottom):
			return [bottom, Vector3(0, 0, -1), true, bottom]
	if not terrain_following or not is_inside_tree():
		return none
	var space := get_world_3d().direct_space_state
	if space == null:
		return none
	var r := GWCoordConvert.ned_to_world(p_ned) - render_origin
	# From just above the gunwale, so a bridge overhead is not the ground.
	var params := PhysicsRayQueryParameters3D.create(
			r + Vector3(0, config.depth + 2.0, 0), r - Vector3(0, 50.0, 0), ground_collision_mask)
	params.exclude = ground_exclude
	var hit := space.intersect_ray(params)
	if hit.is_empty():
		return none
	var down: float = -(hit.position.y + render_origin.y)
	if down > still - shore_band:
		return [INF, Vector3(0, 0, -1), false, down]   # the tiles' own sea, or what lies under it: not land
	return [down, GWCoordConvert.world_to_ned(hit.normal).normalized(), true, down]


# --- Spawn, recovery ------------------------------------------------------------

## Afloat at rest draft where it stands, level and carried by the current,
## unless there is land there.
func _float_here() -> void:
	var surf := _water.surface_down(_pos_ned.x, _pos_ned.y, _sim_time) if _water != null else 0.0
	var z := surf + _rest_draft - config.cg_height
	_update_ground_sample()
	var mid: Array = _ground[1]
	_aground = false
	if mid[2] and float(mid[0]) - config.cg_height < z:
		z = float(mid[0]) - config.cg_height
		_aground = true
	_pos_ned.z = z
	_on_ground = _aground
	_wet = 1.0
	_update_ground_sample()
	# Adrift, it already moves with the water it sits in.
	if not _aground:
		_vel_ned = Vector3(_water_v.x, _water_v.y, 0.0)
	_sync_node()


func _reset_state() -> void:
	super._reset_state()
	if not hold_until_launch:
		_float_here()


func _recover() -> void:
	super._recover()
	_float_here()


## A boat is not seated on terrain that loads under it: it floats. So when
## what is under a boat lying still may have changed — streamed terrain
## arriving, the water's level being set — it is floated again where it is,
## at its draft on the water as it now stands. A no-op under way. Returns
## true if it moved.
func settle_on_ground() -> bool:
	if _crashed or _ragdolling or _held or absf(_throttle) > 0.05:
		return false
	if (_vel_ned - Vector3(_water_v.x, _water_v.y, 0.0)).length() > 0.5 or _omega.length() > 0.2:
		return false
	var before := _pos_ned.z
	_float_here()
	return absf(_pos_ned.z - before) > 0.05


# --- Dynamics -------------------------------------------------------------------

func _integrate(h: float) -> void:
	var cmd := _helm()
	_steer = lerpf(_steer, cmd[0], 1.0 - exp(-h / maxf(config.steer_time_const, 1e-4)))
	_throttle = lerpf(_throttle, cmd[1], 1.0 - exp(-h / maxf(config.thrust_time_const, 1e-4)))

	var rho := _density()
	var dcm_t := _dcm.transposed()
	var force := Vector3(0.0, 0.0, config.mass * G)      # NED, gravity down
	var moment := Vector3.ZERO                            # body, about the CG
	var down := _dcm.z                                    # body down, NED
	var cos_tilt := maxf(down.z, 0.3)
	var n := _c_r.size()

	# Pass 1: how deep each column stands and how fast it moves down through
	# the water; the mean of that per station.
	var volume := 0.0
	var station_w := PackedFloat32Array()
	var station_a := PackedFloat32Array()
	var station_d := PackedFloat32Array()
	station_w.resize(_nx); station_a.resize(_nx); station_d.resize(_nx)
	station_w.fill(0.0); station_a.fill(0.0); station_d.fill(0.0)
	var v_rel_b := dcm_t * (_vel_ned - _water_v)          # through the water, body
	var u := v_rel_b.x
	var froude := absf(u) / sqrt(G * config.length)
	# Wave-making by speed: climbs steeply to the hump, then falls away.
	var hump := minf(pow(froude / 0.4, 4.0), 4.0 * pow(0.566 / maxf(froude, 0.01), 2.0))
	# The wave the hull makes is a hill under its bow and a hollow behind its
	# stern, and at speed the water leaves the transom dry: the water it
	# floats in slopes up toward the bow, and it squats and climbs. The less
	# of it is left in the water, the less that slope has to hold on to.
	var squat := SQUAT_SLOPE * minf(pow(froude / 0.5, 2.0), 1.0) * clampf(_wet, 0.0, 1.0) * signf(u)
	var dt_frame := _sim_time - _frame_t
	for k in n:
		var p := _pos_ned + _dcm * _c_r[k]
		var surf := _c_surf[k] + _c_wvel[k].z * dt_frame - squat * _c_r[k].x
		var sub := clampf((p.z - surf) / cos_tilt, 0.0, _c_h[k])
		_c_sub[k] = sub
		if sub <= 0.0:
			_c_w[k] = 0.0
			continue
		volume += _c_area[k] * sub
		var r_cb := _c_r[k] - Vector3(0.0, 0.0, 0.5 * sub)
		var v_p := _vel_ned + _dcm * _omega.cross(r_cb)
		_c_w[k] = v_p.z - _c_wvel[k].z
		var i := k / _ny
		station_w[i] += _c_area[k] * _c_w[k]
		station_a[i] += _c_area[k]
		station_d[i] = maxf(station_d[i], sub)
	_wet = volume / _rest_volume
	var wet := clampf(_wet, 0.0, 1.0)
	# The wetted length, stern to bow.
	var wet_first := _nx
	var wet_last := -1
	for i in _nx:
		if station_a[i] > 0.0:
			wet_first = mini(wet_first, i)
			wet_last = i
	var wet_stations := float(wet_last - wet_first + 1)
	var tan_deadrise := tan(deg_to_rad(config.deadrise_deg))

	# Pass 2: buoyancy, damping, slamming and dynamic lift, column by column.
	for k in n:
		var sub := _c_sub[k]
		if sub <= 0.0:
			continue
		var area := _c_area[k]
		var ramp := minf(sub / WET_RAMP, 1.0)
		var r_cb := _c_r[k] - Vector3(0.0, 0.0, 0.5 * sub)
		var i := k / _ny
		var w_station := station_w[i] / station_a[i]
		var w := _c_w[k]
		# Displaced water pushes along the surface's own normal.
		var f := _c_norm[k] * (rho * G * area * sub)
		# Damping: heave and pitch on the station's mean, roll on what is left.
		var f_down := -area * ramp * (_c_heave * w_station + _c_roll * (w - w_station))
		if w > 0.0:
			f_down -= 0.5 * rho * area * ramp * w * w      # slamming back in
		f.z += f_down
		# Dynamic lift of the bottom, normal to it. The pressure under a
		# planing bottom peaks where the water first meets it and falls away
		# aft, so the lift sits forward of the middle of the wetted length:
		# that is what lifts the bow out until the hull balances on its run.
		if config.planing_lift_slope > 0.0 and u > 0.5:
			var v_c := dcm_t * (_vel_ned + _dcm * _omega.cross(_c_r[k]) - _c_wvel[k])
			if v_c.x > 0.5:
				# A V bottom meets a sideslip with the panel on that side: more
				# lift there and a push back toward the keel, which is why a
				# planing hull grips in a turn and banks into it.
				var side := signf(_c_r[k].y)
				var alpha := clampf(atan2(v_c.z + v_c.y * side * tan_deadrise, v_c.x), 0.0, 0.35)
				var forward := 2.0 * (i - wet_first + 0.5) / wet_stations
				var lift := 0.5 * rho * v_c.x * v_c.x * area * ramp * config.planing_lift_slope * alpha * forward
				f -= _dcm * Vector3(0.0, side * tan_deadrise * lift, lift)
		force += f
		moment += r_cb.cross(dcm_t * f)

	# Resistance ahead: friction on the wetted surface plus wave-making, which
	# the hull sheds with its displaced volume as it lifts onto the plane.
	var draft := _rest_draft
	var surface := config.length * (config.beam + 2.0 * draft) * 0.7 * pow(wet, 0.667)
	var q_hull := 0.5 * rho * surface * absf(u) * u
	var r_wave := q_hull * config.wave_drag_coef * hump * wet * wet
	_wave_drag = absf(r_wave)
	var f_hull := Vector3(-q_hull * config.friction_coef - r_wave, 0.0, 0.0)
	# A little linear drag so it comes to rest rather than creeping forever.
	f_hull.x -= config.mass / 25.0 * u * wet
	force += _dcm * f_hull
	moment += Vector3(0.0, 0.0, config.cg_height - 0.5 * draft).cross(f_hull)

	# Cross-flow along the length: each station resists moving sideways by the
	# depth it has in the water, so the hull resists sideslip and turning, and
	# a bow that is out of the water lets go.
	for i in _nx:
		var depth_i := station_d[i]
		if depth_i <= 0.0:
			continue
		var k_mid := i * _ny + _ny / 2
		var x := _c_r[k_mid].x
		var z := _c_r[k_mid].z - 0.5 * depth_i
		var v_s := v_rel_b.y + _omega.z * x - _omega.x * z
		var lateral := depth_i * _dx
		var f_y := -0.5 * rho * config.sway_drag_coef * lateral * absf(v_s) * v_s \
				- rho * 0.05 * lateral * v_s
		var f_b := Vector3(0.0, f_y, 0.0)
		force += _dcm * f_b
		moment += Vector3(x, 0.0, z).cross(f_b)

	# Propeller: thrust falls with speed through the water (pitch speed) and
	# with the propeller coming out of it.
	var t_pos := Vector3(config.thruster_position.x - config.cg_x, config.thruster_position.y,
			config.cg_height - config.thruster_position.z)
	var t_ned := _pos_ned + _dcm * t_pos
	var stern := _nearest_column(t_pos)
	var prop_depth := t_ned.z - (_c_surf[stern] + _c_wvel[stern].z * dt_frame - squat * _c_r[stern].x)
	var immersed := clampf(prop_depth / maxf(config.prop_diameter, 0.05) + 0.5, 0.0, 1.0)
	var c := _throttle
	var s := 1.0 if c >= 0.0 else -1.0
	var k_t := config.thrust_max * (1.0 if c >= 0.0 else config.reverse_ratio)
	_thrust = s * k_t * (c * c - absf(c) * (s * u) / maxf(config.thrust_free_speed, 0.1)) * immersed
	var swivel := _steer * deg_to_rad(config.thrust_vector_deg)
	var f_t := Vector3(_thrust * cos(swivel), -_thrust * sin(swivel), 0.0)
	force += _dcm * f_t
	moment += t_pos.cross(f_t)

	# Rudder (or an outboard's leg) and skeg: blades that lift in moving water.
	var wash := 0.0
	if _thrust > 0.0:
		var disc := PI * 0.25 * config.prop_diameter * config.prop_diameter
		wash = sqrt(u * u + 2.0 * _thrust / (rho * maxf(disc, 1e-4))) - absf(u)
	var r_pos := Vector3(config.rudder_x - config.cg_x, 0.0, config.cg_height - config.rudder_height)
	if config.rudder_area > 0.0:
		var f_r := _foil(config.rudder_area, _steer * deg_to_rad(config.rudder_max_deg),
				r_pos, v_rel_b, wash * config.rudder_in_wash, rho) * immersed
		force += _dcm * f_r
		moment += r_pos.cross(f_r)
	if config.skeg_area > 0.0:
		var s_pos := Vector3(config.skeg_x - config.cg_x, 0.0, config.cg_height)
		var f_s := _foil(config.skeg_area, 0.0, s_pos, v_rel_b, 0.0, rho) * wet
		force += _dcm * f_s
		moment += s_pos.cross(f_s)

	# Wind on what stands above the water.
	var v_air_ned := _vel_ned - _wind_ned()
	_airspeed = v_air_ned.length()
	var v_air := dcm_t * v_air_ned
	var f_w := -0.5 * GWBoatConfig.RHO_AIR * Vector3(
			config.windage_front * absf(v_air.x) * v_air.x,
			config.windage_side * absf(v_air.y) * v_air.y, 0.0)
	var w_pos := Vector3(config.windage_x - config.cg_x, 0.0, config.cg_height - config.windage_height)
	force += _dcm * f_w
	moment += w_pos.cross(f_w)

	# Land.
	var touching := _ground_forces(dcm_t)
	force += touching[0]
	moment += touching[1]

	# Integrate. The water the hull carries with it adds to its mass and
	# inertia by axis, for as much of the hull as is in the water.
	var f_b_total := dcm_t * force
	var acc_b := Vector3(
			f_b_total.x / (config.mass * (1.0 + config.added_mass.x * wet)),
			f_b_total.y / (config.mass * (1.0 + config.added_mass.y * wet)),
			f_b_total.z / (config.mass * (1.0 + config.added_mass.z * wet)))
	var v_before := _vel_ned
	_vel_ned += (_dcm * acc_b) * h
	_pos_ned += _vel_ned * h
	_integrate_omega(moment, h, wet)
	_update_state(touching[2], v_before)


## Steering and throttle from the command source: [steer -1..1, throttle -1..1].
func _helm() -> Array:
	if _controls.is_empty():
		return [0.0, 0.0]
	if control_source == ControlSource.MANUAL and manual_drive:
		return [(control_norm(1) - 0.5) * 2.0, (control_norm(2) - 0.5) * 2.0]
	return [(control_norm(1) - 0.5) * 2.0, (control_norm(3) - 0.5) * 2.0]


func _nearest_column(r: Vector3) -> int:
	var best := 0
	var best_d := INF
	for k in _c_r.size():
		var d := Vector2(_c_r[k].x - r.x, _c_r[k].y - r.y).length_squared()
		if d < best_d:
			best_d = d
			best = k
	return best


## Force (body) of a vertical blade of `area` at `r`, turned `deflection` rad
## (+ = helm to starboard), in the hull's flow plus `wash` m/s from a propeller
## ahead of it. Going astern the helm's effect reverses and weakens, as it does.
func _foil(area: float, deflection: float, r: Vector3, v_rel_b: Vector3, wash: float, rho: float) -> Vector3:
	var u_f := v_rel_b.x + _omega.y * r.z
	var v_f := v_rel_b.y + _omega.z * r.x - _omega.x * r.z
	var ahead := u_f + wash >= 0.0
	var u_eff := u_f + wash
	var speed2 := u_eff * u_eff + v_f * v_f
	if speed2 < 1e-6:
		return Vector3.ZERO
	var alpha := (deflection if ahead else -deflection) + atan2(v_f, absf(u_eff))
	var cl := clampf(FOIL_SLOPE * alpha, -FOIL_CL_MAX, FOIL_CL_MAX)
	if not ahead:
		cl *= 0.6
	var q := 0.5 * rho * area * speed2
	var cd := 0.02 + cl * cl / (PI * 1.5 * 0.9)
	return Vector3(-q * cd * (1.0 if ahead else -1.0), -q * cl, 0.0)


## Where the hull touches land: a stiff, damped contact along the ground's
## normal and friction across it. Returns [force NED, moment body, touching].
func _ground_forces(dcm_t: Basis) -> Array:
	var force := Vector3.ZERO
	var moment := Vector3.ZERO
	var touching := false
	var n := _c_r.size()
	var k_c := config.mass * G / (n * GROUND_SINK)
	var c_c := 2.0 * 0.8 * sqrt(k_c * config.mass / n)
	for k in n:
		var g: Array = _ground[clampi(int(3.0 * (k / _ny) / _nx), 0, 2)]
		if not g[2]:
			continue
		var p := _pos_ned + _dcm * _c_r[k]
		var normal: Vector3 = g[1]
		# Height of the keel point above the ground plane, along the normal.
		var station := _pos_ned + _dcm * Vector3(_c_r[k].x, 0.0, 0.0)
		var gap := (p - Vector3(station.x, station.y, float(g[0]))).dot(normal)
		if gap >= 0.0:
			continue
		touching = true
		var v_p := _vel_ned + _dcm * _omega.cross(_c_r[k])
		var v_n := v_p.dot(normal)
		# Ground found well above the keel (terrain streamed in over a
		# boat, a survey's sea turning out to be a shore) lifts the hull
		# out; it does not fire it into the air. The spring is as stiff
		# as ever over the first centimetres and no stiffer beyond.
		var f_n := maxf(k_c * minf(-gap, 3.0 * GROUND_SINK) - c_c * v_n, 0.0)
		var v_t := v_p - normal * v_n
		var f := normal * f_n
		var slide := v_t.length()
		if slide > 1e-4:
			f -= v_t / slide * (config.ground_friction * f_n * minf(slide / 0.05, 1.0))
		force += f
		moment += _c_r[k].cross(dcm_t * f)
	return [force, moment, touching]


## Rigid-body angular update with the inertia tensor (plus the water turning
## with the hull) and gyroscopic coupling.
func _integrate_omega(moment: Vector3, dt: float, wet: float) -> void:
	var inertia := Vector3(
			_inertia.x * (1.0 + config.added_inertia.x * wet),
			_inertia.y * (1.0 + config.added_inertia.y * wet),
			_inertia.z * (1.0 + config.added_inertia.z * wet))
	var iom := Vector3(inertia.x * _omega.x, inertia.y * _omega.y, inertia.z * _omega.z)
	var gyro := _omega.cross(iom)
	_omega += Vector3(
			(moment.x - gyro.x) / inertia.x,
			(moment.y - gyro.y) / inertia.y,
			(moment.z - gyro.z) / inertia.z) * dt
	var ang := _omega.length() * dt
	if ang > 1e-9:
		_dcm = (_dcm * Basis(_omega.normalized(), ang)).orthonormalized()


## Afloat / aground bookkeeping; a hard grounding or a capsize is a crash.
func _update_state(touching: bool, v_before: Vector3) -> void:
	if touching and not _aground:
		_aground = true
		_on_ground = true
		if Vector2(v_before.x, v_before.y).length() > config.max_grounding_speed:
			_enter_crash()
			return
		landed.emit()
	elif not touching and _aground:
		_aground = false
		_on_ground = false
		took_off.emit()
	if _dcm.z.z < cos(deg_to_rad(config.capsize_deg)):
		_enter_crash()
