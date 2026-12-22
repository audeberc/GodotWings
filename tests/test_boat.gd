extends SceneTree

# Boat FDM (GWBoatBody), driven directly with no tree / bridge: floats at the
# draft that carries its mass, trims to its CG, rights itself, gets on the plane
# and tops out, turns with the right sign and a sane circle, backs, drifts with
# the current, steers only with water moving over the rudder, rides a swell,
# grounds on land and stays rate-independent. Run:
#   Godot --headless --path . --script res://tests/test_boat.gd

const RHIB := "res://addons/godotwings/aircraft/OutboardRHIB.tres"
const WORKBOAT := "res://addons/godotwings/aircraft/Workboat.tres"

var _ok := true


func _check(cond: bool, msg: String) -> void:
	if cond: print("  PASS  ", msg)
	else: push_error("FAIL: " + msg); _ok = false


func _make(path := RHIB, tweak: Callable = Callable(), water: GWWater = null) -> GWBoatBody:
	var b := GWBoatBody.new()
	var cfg: GWBoatConfig = load(path).duplicate()
	if tweak.is_valid():
		tweak.call(cfg)
	b.config = cfg
	b._ready()      # no tree: no water is found, so still water at height 0
	if water != null:
		b._water = water
		b._solve_rest()
		b._reset_state()
	return b


## ArduRover servo layout: ch1 steering (+right), ch3 throttle (+ahead).
func _helm(b: GWBoatBody, steer: float, throttle: float) -> void:
	var pwm := PackedInt32Array()
	pwm.resize(16)
	pwm.fill(1500)
	pwm[0] = 1500 + int(roundf(clampf(steer, -1.0, 1.0) * 500.0))
	pwm[2] = 1500 + int(roundf(clampf(throttle, -1.0, 1.0) * 500.0))
	b._update_controls(pwm)


func _run(b: GWBoatBody, seconds: float, dt := 0.02) -> void:
	for _i in int(seconds / dt):
		b._step(dt)


func _att(b: GWBoatBody) -> Array:
	return GWCoordConvert.dcm_to_ned_attitude(b._dcm)


func _draft(b: GWBoatBody) -> float:
	return b._pos_ned.z + b.config.cg_height     # keel line below the origin plane


func _initialize() -> void:
	_test_rest()
	_test_trim_and_heel()
	_test_righting()
	_test_speed()
	_test_turning()
	_test_astern()
	_test_current()
	_test_rudder_needs_flow()
	_test_wind()
	_test_swell()
	_test_grounding()
	_test_manual()
	_test_rate_independence()
	await _test_in_scene()
	await _test_survey_sea()
	print("test_boat: ", "PASS" if _ok else "FAIL")
	quit(0 if _ok else 1)


## Streamed photogrammetry has the sea in it as ground, a metre or two too
## high in places. Level, it is water to a boat with a level_band; sloping,
## it is a shore. And a boat lying still floats again when the water's level
## is set under it.
func _test_survey_sea() -> void:
	print("[A survey's sea, standing too high]")
	var world := Node3D.new()
	var water := GWWater.new()
	world.add_child(water)
	var ground := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(200.0, 2.0, 200.0)
	shape.shape = box
	ground.add_child(shape)
	ground.position = Vector3(0.0, 0.5, 0.0)       # its top 1.5 m above the water
	world.add_child(ground)
	var boat := GWBoat.new()
	boat.control_source = GWVehicleBody.ControlSource.MANUAL
	boat.terrain_following = true
	boat.level_band = 3.5
	world.add_child(boat)
	root.add_child(world)
	for _i in 40:
		await physics_frame
	var afloat_y := boat.config.cg_height - boat.rest_draft()
	_check(not boat.is_aground() and absf(boat.global_position.y - afloat_y) < 0.1,
			"level ground 1.5 m above the water is the picture's sea: afloat through it (CG at %.2f m)" % boat.global_position.y)
	water.level = 1.0
	var moved := boat.settle_on_ground()
	_check(moved and absf(boat.global_position.y - (1.0 + afloat_y)) < 0.05,
			"the water's level set under a boat lying still: it floats on it again (CG at %.2f m)" % boat.global_position.y)
	water.level = 0.0
	boat.settle_on_ground()
	boat.level_band = 0.0
	var highest := -INF
	for _i in 240:
		await physics_frame
		highest = maxf(highest, boat.global_position.y)
	# On its keel alone (the V of the bottom keeps the chines clear), so the
	# contact gives a little more than under a flat bottom.
	_check(boat.is_aground() and absf(boat.global_position.y - (1.5 + boat.config.cg_height)) < 0.3,
			"without a level band the same ground is land: it comes to rest on it (CG at %.2f m)" % boat.global_position.y)
	_check(highest < 1.5 + boat.config.cg_height + 0.4,
			"lifted out, not thrown: never more than %.2f m above where it rests" % (highest - 1.5 - boat.config.cg_height))
	boat.level_band = 3.5
	water.level = 0.0
	boat.settle_on_ground()
	for _i in 30:
		await physics_frame
	_check(not boat.is_aground(), "with the band back it is afloat again")
	ground.rotation_degrees = Vector3(9.0, 0.0, 0.0)
	for _i in 240:
		await physics_frame
	_check(boat.is_aground(), "the same ground sloping is a shore: aground")
	world.queue_free()
	await process_frame


## The drop-in node in a scene: finds the water, builds its model, floats in
## the current and swings its engine with the helm.
func _test_in_scene() -> void:
	print("[GWBoat in a scene]")
	var world := Node3D.new()
	var water := GWWater.new()
	water.level = -3.0
	water.current_speed = 0.5
	water.current_toward_deg = 180.0
	world.add_child(water)
	var boat := GWBoat.new()
	boat.control_source = GWVehicleBody.ControlSource.MANUAL
	world.add_child(boat)
	root.add_child(world)
	await physics_frame
	await physics_frame
	_check(boat._water == water, "finds the GWWater in its scene")
	var model := boat.get_node_or_null("Model")
	_check(model != null and model.get_child_count() == 1, "builds a placeholder hull")
	_check(boat._helm_nodes.size() == 1, "its engine is found to swing with the helm")
	_check(absf(boat.global_position.y - (-3.0 - boat.rest_draft() + boat.config.cg_height)) < 0.03,
			"spawns afloat on the water's level (CG at %.2f m)" % boat.global_position.y)
	# Its keel line, in the model, sits at the draft below the water.
	var keel_y: float = model.global_position.y
	_check(absf(keel_y - (-3.0 - boat.rest_draft())) < 0.05, "the hull is drawn at its draft")
	for _i in 400:
		await physics_frame
	_check(absf(boat._vel_ned.x + 0.5) < 0.05 and absf(boat._vel_ned.y) < 0.02,
			"hands off, it goes with the current from the start (%.2f m/s south)" % -boat._vel_ned.x)
	boat._steer = 1.0
	boat._animate(0.02)
	var engine: Node3D = boat._helm_nodes[0][0]
	_check(engine.rotation.y > deg_to_rad(20.0), "engine swung to starboard helm (%.0f°)" % rad_to_deg(engine.rotation.y))
	world.queue_free()
	await process_frame


func _test_rest() -> void:
	print("[rest]")
	for path in [RHIB, WORKBOAT]:
		var b := _make(path)
		_helm(b, 0.0, 0.0)
		var volume := b._hull_volume(b.rest_draft())
		_check(absf(volume * 1025.0 - b.config.mass) < 0.5,
				"%s: rest draft %.3f m displaces its mass" % [path.get_file(), b.rest_draft()])
		_check(b.metacentric_height() > 0.3, "stable upright (GM %.2f m)" % b.metacentric_height())
		_run(b, 20.0)
		var att := _att(b)
		_check(absf(b._vel_ned.z) < 0.01 and b._omega.length() < 0.01, "comes to rest")
		_check(absf(att[0]) < 0.002, "sits upright (roll %.3f°)" % rad_to_deg(att[0]))
		_check(absf(rad_to_deg(att[1])) < 4.0, "trim at rest %.2f°" % rad_to_deg(att[1]))
		_check(absf(b.wetness() - 1.0) < 0.01, "displaces its own weight afloat (%.3f)" % b.wetness())
		_check(absf(_draft(b) - b.rest_draft()) < 0.08,
				"draft afloat %.3f m ≈ level draft %.3f m" % [_draft(b), b.rest_draft()])
		_check(absf(b._accel_body.z + GWVehicleBody.G) < 0.05, "IMU reads 1 g at rest")
		_check(not b.is_aground() and not b._crashed, "afloat, not aground")


func _test_trim_and_heel() -> void:
	print("[trim, heel]")
	var aft := _make(RHIB, func(c: GWBoatConfig) -> void: c.cg_x = -1.1)
	var fwd := _make(RHIB, func(c: GWBoatConfig) -> void: c.cg_x = 0.1)
	_helm(aft, 0.0, 0.0); _helm(fwd, 0.0, 0.0)
	_run(aft, 20.0); _run(fwd, 20.0)
	_check(_att(aft)[1] > _att(fwd)[1] + deg_to_rad(1.0),
			"weight aft trims bow-up (%.2f° vs %.2f°)" % [rad_to_deg(_att(aft)[1]), rad_to_deg(_att(fwd)[1])])
	# A beam wind heels it to leeward: blowing from the west pushes the top east.
	var b := _make()
	var wind := GWWind.new()
	wind.wind_speed = 20.0
	wind.wind_from_deg = 270.0
	b._wind = wind
	_helm(b, 0.0, 0.0)
	var heel := 0.0
	for _i in 250:
		b._step(0.02)
		heel = maxf(heel, _att(b)[0])
	_check(heel > deg_to_rad(1.0) and heel < deg_to_rad(25.0), "a gale on the port beam heels it to starboard (%.1f°)" % rad_to_deg(heel))
	_run(b, 40.0)
	_check(b._vel_ned.y > 0.1, "and sets it downwind (%.2f m/s east)" % b._vel_ned.y)
	# Its windage is forward of its weight: left alone it lies stern to the wind.
	var yaw: float = wrapf(_att(b)[2], -PI, PI)
	print("    lies heading %.0f° in a westerly" % rad_to_deg(yaw))
	wind.free()


func _test_righting() -> void:
	print("[righting]")
	for path in [RHIB, WORKBOAT]:
		var b := _make(path)
		_helm(b, 0.0, 0.0)
		_run(b, 5.0)
		b._dcm = GWCoordConvert.attitude_to_dcm(deg_to_rad(20.0), 0.0, 0.0)
		# Count the swings it takes to settle: damped, not dead and not ringing.
		var crossings := 0
		var last := 1.0
		var peak_after := 0.0
		for i in 1500:
			b._step(0.02)
			var roll: float = _att(b)[0]
			if signf(roll) != signf(last) and absf(roll) > deg_to_rad(0.05):
				crossings += 1
				last = roll
			if i > 750:
				peak_after = maxf(peak_after, absf(roll))
		_check(peak_after < deg_to_rad(0.5), "%s: rights itself from 20° (%.2f° left after 15 s)"
				% [path.get_file(), rad_to_deg(peak_after)])
		_check(crossings >= 1 and crossings <= 14, "rolls back through upright %d times: damped, not stuck" % crossings)
		_check(not b._crashed, "no capsize")


func _test_speed() -> void:
	print("[speed]")
	var b := _make()
	_helm(b, 0.0, 1.0)
	var t_plane := -1.0
	var max_trim := 0.0
	for i in 3000:
		b._step(0.02)
		max_trim = maxf(max_trim, _att(b)[1])
		if t_plane < 0.0 and b.wetness() < 0.5:
			t_plane = i * 0.02
	var v := b.water_speed()
	_check(v > 13.5 and v < 17.0, "RHIB tops out at %.1f m/s (%.0f kn)" % [v, v * 1.944])
	_check(b.wetness() < 0.45, "on the plane: carries %.0f%% of its weight on displaced water" % (b.wetness() * 100.0))
	_check(t_plane > 1.0 and t_plane < 15.0, "gets onto the plane in %.1f s" % t_plane)
	_check(max_trim > deg_to_rad(2.0) and max_trim < deg_to_rad(15.0), "bow rises over the hump (%.1f° peak)" % rad_to_deg(max_trim))
	var trim: float = _att(b)[1]
	_check(trim > deg_to_rad(0.5) and trim < deg_to_rad(8.0), "running trim %.1f°" % rad_to_deg(trim))
	_check(absf(_att(b)[0]) < 0.01 and absf(b._vel_ned.y) < 0.05, "runs straight")
	_check(b._omega.length() < 0.05, "steady, not porpoising (rates %.3f rad/s)" % b._omega.length())
	# Half throttle is slower; chopping it settles back into the water.
	var half := _make()
	_helm(half, 0.0, 0.5)
	_run(half, 60.0)
	_check(half.water_speed() < v * 0.75 and half.water_speed() > 2.0, "half throttle %.1f m/s" % half.water_speed())
	_helm(b, 0.0, 0.0)
	_run(b, 40.0)
	_check(b.water_speed() < 1.0 and b.wetness() > 0.95, "throttle closed: comes off the plane and stops (%.2f m/s)" % b.water_speed())

	var w := _make(WORKBOAT)
	_helm(w, 0.0, 1.0)
	_run(w, 90.0)
	var vw := w.water_speed()
	var froude := vw / sqrt(9.81 * w.config.length)
	_check(vw > 3.4 and vw < 5.0, "workboat tops out at %.1f m/s (%.1f kn)" % [vw, vw * 1.944])
	_check(froude < 0.55, "held near hull speed (Froude %.2f)" % froude)
	_check(w.wetness() > 0.9, "stays a displacement hull (%.2f)" % w.wetness())


## Diameter of the steady turning circle from yaw rate and speed.
func _circle(b: GWBoatBody) -> float:
	return 2.0 * b._vel_ned.length() / maxf(absf(b._omega.z), 1e-6)


func _test_turning() -> void:
	print("[turning]")
	var b := _make()
	_helm(b, 0.0, 0.4)
	_run(b, 30.0)
	var v0 := b.water_speed()
	_helm(b, 1.0, 0.4)
	_run(b, 20.0)
	_check(b._omega.z > 0.05, "helm to starboard turns to starboard (%.1f°/s)" % rad_to_deg(b._omega.z))
	var d := _circle(b)
	_check(d > 1.5 * b.config.length and d < 12.0 * b.config.length,
			"RHIB turning circle %.0f m (%.1f lengths) at %.1f m/s" % [d, d / b.config.length, b._vel_ned.length()])
	_check(b.water_speed() < v0, "loses speed in the turn (%.1f → %.1f m/s)" % [v0, b.water_speed()])
	_check(not b._crashed, "does not capsize in a hard turn (roll %.1f°)" % rad_to_deg(_att(b)[0]))
	var port := _make()
	_helm(port, -1.0, 0.4)
	_run(port, 30.0)
	_check(port._omega.z < -0.05, "helm to port turns to port")

	var w := _make(WORKBOAT)
	_helm(w, 0.0, 0.8)
	_run(w, 60.0)
	_helm(w, 1.0, 0.8)
	_run(w, 60.0)
	var dw := _circle(w)
	_check(w._omega.z > 0.02, "workboat answers its rudder (%.1f°/s)" % rad_to_deg(w._omega.z))
	_check(dw > 2.0 * w.config.length and dw < 8.0 * w.config.length,
			"workboat turning circle %.0f m (%.1f lengths)" % [dw, dw / w.config.length])
	# It tracks: helm amidships, the turn dies out.
	_helm(w, 0.0, 0.8)
	_run(w, 40.0)
	_check(absf(w._omega.z) < 0.01, "helm amidships: steadies on a course (%.2f°/s)" % rad_to_deg(w._omega.z))


func _test_astern() -> void:
	print("[astern]")
	var b := _make()
	_helm(b, 0.0, -1.0)
	_run(b, 30.0)
	_check(b.water_speed() < -1.0, "full astern backs (%.1f m/s)" % b.water_speed())
	_check(absf(b.water_speed()) < 8.0, "astern is slow")
	# An outboard backing with the helm to starboard pulls the stern to starboard.
	_helm(b, 1.0, -1.0)
	_run(b, 10.0)
	_check(b._omega.z < -0.02, "backing with starboard helm swings the stern to starboard")


func _test_current() -> void:
	print("[current]")
	var water := GWWater.new()
	water.current_speed = 1.0
	water.current_toward_deg = 90.0     # sets east
	var b := _make(RHIB, Callable(), water)
	_helm(b, 0.0, 0.0)
	_run(b, 60.0)
	_check(absf(b._vel_ned.y - 1.0) < 0.05 and absf(b._vel_ned.x) < 0.05,
			"adrift, it is carried at the current's speed (%.2f m/s east)" % b._vel_ned.y)
	_check(absf(b.water_speed()) < 0.05, "and is at rest in the water")
	# Under way across the current: speed over the ground is the sum.
	_helm(b, 0.0, 0.4)
	_run(b, 40.0)
	var through := b._dcm * Vector3(b.water_speed(), 0.0, 0.0)
	var set_by := b._vel_ned - through
	_check(Vector2(set_by.x, set_by.y).distance_to(Vector2(0.0, 1.0)) < 0.1,
			"under way, its course over the ground is its way through the water plus the current (%.2f, %.2f)" % [set_by.x, set_by.y])
	water.free()


func _test_rudder_needs_flow() -> void:
	print("[rudder]")
	# No way on and the propeller stopped: the rudder does nothing.
	var w := _make(WORKBOAT)
	_helm(w, 1.0, 0.0)
	_run(w, 20.0)
	_check(absf(w._omega.z) < 0.002, "workboat stopped: full rudder does nothing")
	# A kick ahead from rest swings the stern before the boat has gathered way.
	_helm(w, 1.0, 1.0)
	_run(w, 4.0)
	_check(w._omega.z > 0.01 and w.water_speed() < 2.0,
			"a kick ahead turns it in the propeller's wash (%.1f°/s at %.1f m/s)" % [rad_to_deg(w._omega.z), w.water_speed()])
	# Coasting with way on, the rudder still steers.
	var c := _make(WORKBOAT)
	_helm(c, 0.0, 1.0)
	_run(c, 60.0)
	_helm(c, 1.0, 0.0)
	_run(c, 6.0)
	_check(c._omega.z > 0.01, "coasting, the rudder steers on the boat's own way")


func _test_wind() -> void:
	print("[wind]")
	var b := _make()
	var wind := GWWind.new()
	wind.wind_speed = 12.0
	wind.wind_from_deg = 0.0      # from the north: on the bow
	b._wind = wind
	_helm(b, 0.0, 0.0)
	_run(b, 60.0)
	_check(b._vel_ned.x < -0.1, "a head wind sets it astern (%.2f m/s)" % b._vel_ned.x)
	_check(b._vel_ned.length() < 2.0, "leeway is a fraction of the wind (%.2f m/s)" % b._vel_ned.length())
	wind.free()


## A long swell from the north: 1 m amplitude, 60 m long.
func _swell(north: float, _east: float, depth: float, t: float) -> Vector4:
	var k := TAU / 60.0
	var w := sqrt(9.81 * k)
	var phase := k * -north - w * t        # travels south
	var decay := exp(-k * depth)
	var a := 1.0
	return Vector4(a * cos(phase), -a * w * cos(phase) * decay, 0.0, -a * w * sin(phase) * decay)


func _test_swell() -> void:
	print("[swell]")
	var water := GWWater.new()
	water.wave_source = _swell
	var b := _make(RHIB, Callable(), water)
	_helm(b, 0.0, 0.0)
	_run(b, 20.0)
	var z_min := INF; var z_max := -INF; var pitch_max := 0.0; var worst_wet := 1.0
	var err_max := 0.0
	var north_0 := b._pos_ned.x
	for i in 1500:
		b._step(0.02)
		z_min = minf(z_min, b._pos_ned.z); z_max = maxf(z_max, b._pos_ned.z)
		pitch_max = maxf(pitch_max, absf(_att(b)[1]))
		worst_wet = minf(worst_wet, b.wetness())
		# How far the CG is from where it would float on the surface there.
		var surf := water.surface_down(b._pos_ned.x, b._pos_ned.y, b._sim_time)
		err_max = maxf(err_max, absf(b._pos_ned.z - (surf + b.rest_draft() - b.config.cg_height)))
	_check(z_max - z_min > 1.7 and z_max - z_min < 2.3, "rides a 2 m swell up and down (%.2f m)" % (z_max - z_min))
	_check(err_max < 0.15, "stays on the surface (within %.2f m)" % err_max)
	# The slope of that swell is 1·2π/60 = 6°.
	_check(pitch_max > deg_to_rad(3.5) and pitch_max < deg_to_rad(8.0), "pitches with its slope (%.1f°)" % rad_to_deg(pitch_max))
	_check(worst_wet > 0.8 and not b._crashed, "never leaves the water or capsizes")
	var drift := (b._pos_ned.x - north_0) / 30.0
	_check(drift < 0.0 and drift > -0.6, "is rocked, and only set slowly down the swell (%.2f m/s)" % drift)
	water.free()


func _test_grounding() -> void:
	print("[grounding]")
	# A beach rising to the north, known to the water as its bottom: 4 m deep
	# at the start, dry 40 m on.
	var water := GWWater.new()
	water.bottom_source = func(north: float, _east: float) -> float: return 4.0 - north * 0.1
	var b := _make(RHIB, Callable(), water)
	_helm(b, 0.0, 0.12)
	_run(b, 60.0)
	_check(b.is_aground() and not b._crashed, "run gently up a beach, it grounds (at %.1f m north)" % b._pos_ned.x)
	_check(b._vel_ned.length() < 0.2, "and stops")
	_check(_att(b)[1] > deg_to_rad(0.5), "bow lifted by the beach (%.1f°)" % rad_to_deg(_att(b)[1]))
	_helm(b, 0.0, -1.0)
	_run(b, 20.0)
	_check(not b.is_aground(), "full astern pulls it off")
	# Driven at it flat out is a wreck.
	var fast := _make(RHIB, Callable(), water)
	_helm(fast, 0.0, 1.0)
	var wrecked := [false]
	fast.crashed.connect(func() -> void: wrecked[0] = true)
	_run(fast, 30.0)
	_check(wrecked[0], "hitting the beach at speed is a crash")
	water.free()


func _test_manual() -> void:
	print("[manual]")
	var b := _make()
	b.control_source = GWVehicleBody.ControlSource.MANUAL
	var pwm := PackedInt32Array()
	pwm.resize(16)
	pwm.fill(1500)
	pwm[1] = 2000      # pitch stick forward = ahead
	pwm[2] = 1000      # the throttle channel is ignored
	b._update_controls(pwm)
	_run(b, 10.0)
	_check(b.water_speed() > 2.0, "manual: the pitch stick is ahead/astern (%.1f m/s)" % b.water_speed())


func _test_rate_independence() -> void:
	print("[rate independence]")
	var a := _make()
	var b := _make()
	_helm(a, 0.3, 0.6); _helm(b, 0.3, 0.6)
	_run(a, 20.0, 0.02)
	_run(b, 20.0, 0.01)
	_check(a._pos_ned.distance_to(b._pos_ned) < 2.0,
			"50 Hz and 100 Hz hosts agree (%.2f m apart after 20 s)" % a._pos_ned.distance_to(b._pos_ned))
