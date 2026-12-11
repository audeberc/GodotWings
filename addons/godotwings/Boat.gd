@tool
@icon("res://addons/godotwings/sensors/camera_icon.svg")
## Drop-in surface vessel: the boat counterpart of GWRover. One node that
## self-assembles a working SITL boat — hull dynamics (GWBoatConfig) + UDP
## bridge + visual model + optional gimbal camera. It IS a GWBoatBody, so all
## the dynamics exports are here too. Run the SITL side as ArduRover with
## FRAME_CLASS 2. Put a GWWater in the scene for a current or waves; without
## one it floats on still water at the world origin's height.
##
## MODEL — any glTF or scene, drawn as it is. It is placed by its waterline:
## the model's origin is taken to be amidships on the centreline at the height
## it floats at (`model_waterline_height` if the origin is elsewhere), unless
## it has a node named "CG", which is then put on the centre of mass, or
## `model_keel_height` says where its keel is. Nodes
## named "Engine…", "Outboard…" or "Rudder…" swing with the helm, and
## "Prop…" nodes turn with the throttle.
class_name GWBoat
extends GWBoatBody

enum ModelOrientation {
	GLTF_Y_UP,     ## Standard glTF / Godot: bow -Z, up +Y. No rotation.
	ONSHAPE_Z_UP,  ## Onshape/CAD export: Z up, bow +Y. Rotate -90 deg about X.
}

@export_group("Visual model")
## Leave empty for a placeholder hull built from the config.
@export var model_scene: PackedScene:
	set(v):
		model_scene = v
		_refresh_model_preview()
@export var model_orientation: ModelOrientation = ModelOrientation.GLTF_Y_UP:
	set(v):
		model_orientation = v
		_refresh_model_preview()
## Extra yaw (deg) about the up axis — 180 if the model renders stern-first.
@export var model_yaw_offset_deg: float = 0.0:
	set(v):
		model_yaw_offset_deg = v
		_refresh_model_preview()
@export var model_scale: float = 1.0:
	set(v):
		model_scale = v
		_refresh_model_preview()
## Height of the waterline in the model's own frame (m, after scaling): 0 when
## the model was drawn sitting on the water at its origin.
@export var model_waterline_height: float = 0.0
## Height of the keel line in the model's own frame (m, after scaling), for a
## model whose hull the config was measured from: it is then seated keel to
## keel, and floats at the draft the physics gives it. NAN = place it by its
## waterline instead.
@export var model_keel_height: float = NAN

@export_group("SITL")
## Vehicle index for multi-vehicle setups: bridge listens on 9002 + 10*instance.
@export var sitl_instance: int = 0

@export_group("Streaming camera")
@export var enable_camera: bool = false
@export var camera_protocol: GWCamera.Protocol = GWCamera.Protocol.RTP_H264
@export var camera_resolution: Vector2i = Vector2i(1280, 720)
@export var camera_fps: float = 30.0
## Camera mount relative to the body (CG). Default: on a mast, looking ahead.
@export var camera_mount: Transform3D = Transform3D(Basis(), Vector3(0, 1.5, -0.5))
@export var camera_launch_ffmpeg: bool = true
## Make the camera an ArduPilot servo gimbal (reads mount servo PWM). See GWCamera.
@export var camera_gimbal: bool = false:
	set(v):
		camera_gimbal = v
		notify_property_list_changed()
@export_range(0, 16) var gimbal_pitch_channel: int = 0
@export_range(0, 16) var gimbal_yaw_channel: int = 0
@export_range(0, 16) var gimbal_roll_channel: int = 0
@export var gimbal_pitch_range_deg: Vector2 = Vector2(-90.0, 0.0)
@export var gimbal_yaw_range_deg: Vector2 = Vector2(-180.0, 180.0)
@export var gimbal_roll_range_deg: Vector2 = Vector2(-30.0, 30.0)
@export var gimbal_pwm_min: int = 1000
@export var gimbal_pwm_max: int = 2000

# Model nodes that move: [node, rest transform, up axis in its parent].
var _helm_nodes: Array = []
var _prop_nodes: Array = []
var _prop_angle := 0.0


func _ready() -> void:
	if Engine.is_editor_hint():
		set_physics_process(false)
		_instance_model()
		return
	if control_source == ControlSource.MANUAL:
		_ensure_manual_input()
	else:
		_ensure_bridge(sitl_instance)
	_instance_model()
	if enable_camera:
		_ensure_camera(_camera_opts())
	super._ready()
	_place_model()


func _physics_process(delta: float) -> void:
	super._physics_process(delta)
	_animate(delta)


# --- Visual model ----------------------------------------------------------------

func _instance_model() -> void:
	if get_node_or_null("Model") != null:
		return
	if config == null and ResourceLoader.exists(DEFAULT_CONFIG_PATH):
		config = load(DEFAULT_CONFIG_PATH)
	var wrapper := Node3D.new()
	wrapper.name = "Model"
	var basis := Basis()
	if model_scene != null:
		basis = Basis.from_euler(Vector3(-PI / 2.0, 0.0, 0.0)) \
				if model_orientation == ModelOrientation.ONSHAPE_Z_UP else Basis()
	if not is_zero_approx(model_yaw_offset_deg):
		basis = Basis(Vector3.UP, deg_to_rad(model_yaw_offset_deg)) * basis
	if not is_equal_approx(model_scale, 1.0):
		basis = basis.scaled(Vector3.ONE * model_scale)
	wrapper.transform = Transform3D(basis, Vector3.ZERO)
	if model_scene != null:
		wrapper.add_child(model_scene.instantiate())
	elif config != null:
		wrapper.add_child(build_placeholder_model(config))
	if model_scene == null and config != null:
		# The placeholder is drawn from the keel line amidships.
		wrapper.position = _frd_to_render(Vector3(-config.cg_x, 0.0, config.cg_height))
	add_child(wrapper)


func _refresh_model_preview() -> void:
	if not Engine.is_editor_hint() or not is_inside_tree():
		return
	var existing := get_node_or_null("Model")
	if existing != null:
		existing.free()
	_instance_model()


## Seat the model on the body once the hull is solved: its CG node on the
## centre of mass, else its waterline on the hull's.
func _place_model() -> void:
	var wrapper := get_node_or_null("Model") as Node3D
	if wrapper == null or config == null:
		return
	if model_scene != null:
		var cg := _find_named(wrapper, ["cg", "centerofmass", "centre_of_mass", "center_of_mass"])
		if cg != null:
			wrapper.position = -_to_body(cg, wrapper).origin
		elif not is_nan(model_keel_height):
			wrapper.position = _frd_to_render(Vector3(-config.cg_x, 0.0, config.cg_height)) \
					- Vector3(0.0, model_keel_height, 0.0)
		else:
			wrapper.position = _frd_to_render(Vector3(-config.cg_x, 0.0, config.cg_height - rest_draft())) \
					- Vector3(0.0, model_waterline_height, 0.0)
	_helm_nodes.clear()
	_prop_nodes.clear()
	var stack: Array = [wrapper]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is Node3D and n != wrapper:
			var lname := n.name.to_lower()
			var node := n as Node3D
			var to_body := _to_body(node, wrapper)
			var parent_basis := (to_body * node.transform.affine_inverse()).basis
			if lname.begins_with("engine") or lname.begins_with("outboard") or lname.begins_with("rudder"):
				_helm_nodes.append([node, node.transform, (parent_basis.inverse() * Vector3.UP).normalized()])
				continue
			if lname.begins_with("prop"):
				_prop_nodes.append([node, node.transform, (parent_basis.inverse() * Vector3.FORWARD).normalized()])
				continue
		for c in n.get_children():
			stack.append(c)


static func _find_named(root: Node, names: Array) -> Node3D:
	var stack: Array = [root]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is Node3D and n != root and n.name.to_lower() in names:
			return n
		for c in n.get_children():
			stack.append(c)
	return null


## Transform from `n`'s local frame to the body frame (through the Model wrapper).
static func _to_body(n: Node3D, wrapper: Node3D) -> Transform3D:
	var xf := Transform3D.IDENTITY
	var cur: Node = n
	while cur != null and cur != wrapper:
		if cur is Node3D:
			xf = (cur as Node3D).transform * xf
		cur = cur.get_parent()
	return wrapper.transform * xf


static func _frd_to_render(v: Vector3) -> Vector3:
	return Vector3(v.y, -v.z, -v.x)   # right→+X, down→-Y, fwd→-Z


## Swing the engine or rudder with the helm and turn the propeller.
func _animate(delta: float) -> void:
	if config == null:
		return
	var swing := steering() * deg_to_rad(maxf(config.thrust_vector_deg, config.rudder_max_deg))
	for h in _helm_nodes:
		var node: Node3D = h[0]
		if not is_instance_valid(node):
			continue
		var rest: Transform3D = h[1]
		node.transform = Transform3D(Basis(h[2], swing) * rest.basis, rest.origin)
	_prop_angle = fposmod(_prop_angle + throttle() * 60.0 * delta, TAU)
	for p in _prop_nodes:
		var node: Node3D = p[0]
		if not is_instance_valid(node):
			continue
		var rest: Transform3D = p[1]
		node.transform = Transform3D(Basis(p[2], _prop_angle) * rest.basis, rest.origin)


## Placeholder hull drawn from the config's own lines (so what is seen is what
## floats), with a console and an engine that swings. Its origin is on the keel
## line amidships.
static func build_placeholder_model(cfg: GWBoatConfig) -> Node3D:
	var root := Node3D.new()
	root.name = "BoatModel"
	var hull_mat := StandardMaterial3D.new()
	hull_mat.albedo_color = Color(0.2, 0.22, 0.26)
	hull_mat.roughness = 0.6
	hull_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	var deck_mat := StandardMaterial3D.new()
	deck_mat.albedo_color = Color(0.62, 0.63, 0.62)
	deck_mat.roughness = 0.8
	deck_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	var accent := StandardMaterial3D.new()
	accent.albedo_color = Color(0.9, 0.35, 0.08)
	var dark := StandardMaterial3D.new()
	dark.albedo_color = Color(0.07, 0.07, 0.08)

	var stations := 16
	var rings: Array = []   # per station: [gunwale port, chine port, keel, chine stbd, gunwale stbd]
	for i in stations + 1:
		var x := -cfg.length * 0.5 + cfg.length * (float(i) / stations) * 0.995
		var b := cfg.half_beam(x)
		rings.append([
			_hull_point(x, -b, cfg.depth), _hull_point(x, -b, cfg.bottom_height(x, b)),
			_hull_point(x, 0.0, cfg.bottom_height(x, 0.0)),
			_hull_point(x, b, cfg.bottom_height(x, b)), _hull_point(x, b, cfg.depth)])
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in stations:
		var a: Array = rings[i]
		var b: Array = rings[i + 1]
		for j in 4:
			_quad(st, a[j], b[j], b[j + 1], a[j + 1])
	var stern: Array = rings[0]
	_quad(st, stern[0], stern[1], stern[3], stern[4])
	st.add_vertex(stern[1]); st.add_vertex(stern[2]); st.add_vertex(stern[3])
	st.generate_normals()
	var hull := MeshInstance3D.new()
	hull.name = "Hull"
	hull.mesh = st.commit()
	hull.material_override = hull_mat
	root.add_child(hull)

	var dt := SurfaceTool.new()
	dt.begin(Mesh.PRIMITIVE_TRIANGLES)
	var inset := 0.12
	for i in stations:
		var a: Array = rings[i]
		var b: Array = rings[i + 1]
		_quad(dt, a[0] - Vector3(0, inset, 0), b[0] - Vector3(0, inset, 0),
				b[4] - Vector3(0, inset, 0), a[4] - Vector3(0, inset, 0))
	dt.generate_normals()
	var deck := MeshInstance3D.new()
	deck.name = "Deck"
	deck.mesh = dt.commit()
	deck.material_override = deck_mat
	root.add_child(deck)

	var console := MeshInstance3D.new()
	console.name = "Console"
	var cbox := BoxMesh.new()
	cbox.size = Vector3(cfg.beam * 0.3, cfg.depth * 0.9, cfg.length * 0.12)
	console.mesh = cbox
	console.material_override = accent
	console.position = _hull_point(cfg.cg_x, 0.0, cfg.depth + cfg.depth * 0.33)
	root.add_child(console)

	# The engine pivots where it hangs on the transom (or the rudder on its stock).
	var engine := Node3D.new()
	engine.name = "Engine" if cfg.thrust_vector_deg > 0.0 else "Rudder"
	engine.position = _hull_point(-cfg.length * 0.5, 0.0, cfg.depth * 0.6)
	root.add_child(engine)
	var leg := MeshInstance3D.new()
	var lbox := BoxMesh.new()
	var leg_h := cfg.depth * 0.6 - cfg.rudder_height + 0.1
	lbox.size = Vector3(0.12 if cfg.thrust_vector_deg > 0.0 else 0.05, leg_h, 0.3)
	leg.mesh = lbox
	leg.material_override = dark
	leg.position = Vector3(0.0, -leg_h * 0.5 + 0.15, 0.2)
	engine.add_child(leg)
	if cfg.thrust_vector_deg > 0.0:
		var cowl := MeshInstance3D.new()
		var cow := BoxMesh.new()
		cow.size = Vector3(0.35, 0.4, 0.55)
		cowl.mesh = cow
		cowl.material_override = dark
		cowl.position = Vector3(0.0, 0.35, 0.2)
		engine.add_child(cowl)
	return root


## A hull point given as drawn (x forward of midship, y to starboard, height
## above the keel line) in the model's frame, whose origin is the keel amidships.
static func _hull_point(x: float, y: float, height: float) -> Vector3:
	return Vector3(y, height, -x)


static func _quad(st: SurfaceTool, a: Vector3, b: Vector3, c: Vector3, d: Vector3) -> void:
	st.add_vertex(a); st.add_vertex(b); st.add_vertex(c)
	st.add_vertex(a); st.add_vertex(c); st.add_vertex(d)


# --- Camera ----------------------------------------------------------------------

func _camera_opts() -> Dictionary:
	return {
		"protocol": camera_protocol, "resolution": camera_resolution, "fps": camera_fps,
		"mount": camera_mount, "instance": sitl_instance, "gimbal": camera_gimbal,
		"launch_ffmpeg": camera_launch_ffmpeg,
		"gimbal_pitch_channel": gimbal_pitch_channel, "gimbal_yaw_channel": gimbal_yaw_channel,
		"gimbal_roll_channel": gimbal_roll_channel, "gimbal_pitch_range_deg": gimbal_pitch_range_deg,
		"gimbal_yaw_range_deg": gimbal_yaw_range_deg, "gimbal_roll_range_deg": gimbal_roll_range_deg,
		"gimbal_pwm_min": gimbal_pwm_min, "gimbal_pwm_max": gimbal_pwm_max,
	}


const _GIMBAL_PROPS := [
	"gimbal_pitch_channel", "gimbal_yaw_channel", "gimbal_roll_channel",
	"gimbal_pitch_range_deg", "gimbal_yaw_range_deg", "gimbal_roll_range_deg",
	"gimbal_pwm_min", "gimbal_pwm_max",
]


func _validate_property(property: Dictionary) -> void:
	if not camera_gimbal and property.name in _GIMBAL_PROPS:
		property.usage &= ~PROPERTY_USAGE_EDITOR
