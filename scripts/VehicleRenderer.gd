extends Node3D
class_name VehicleRenderer

# Draws every vehicle with one MultiMesh per vehicle kind: a handful of draw calls no matter
# how many cars there are. Paint colour and lamp states travel in the per-instance custom
# data, and poses are interpolated between simulation steps so motion is smooth at any
# frame rate.

const FLOATS_PER_INSTANCE: int = 16 # 3x4 transform + custom data
const GROW_BY: int = 64

enum Part { FIXED, PAINT, GLASS, LAMP, BRAKE, BLINK_L, BLINK_R, SIREN_RED, SIREN_BLUE }
const FLAG_BRAKE := 1
const FLAG_LEFT := 2
const FLAG_RIGHT := 4
const FLAG_SIREN := 8

const SHADER_CODE := """
shader_type spatial;

varying flat vec3 v_albedo;
varying flat vec3 v_emission;
varying flat vec2 v_surface; // roughness, metallic

void vertex() {
	int part = int(UV.x + 0.5);
	int flags = int(INSTANCE_CUSTOM.a + 0.5);
	vec3 base = vec3(UV.y, UV2);
	v_albedo = base;
	v_emission = vec3(0.0);
	v_surface = vec2(0.75, 0.0);
	if (part == 1) {
		v_albedo = INSTANCE_CUSTOM.rgb;
		v_surface = vec2(0.35, 0.22);
	} else if (part == 2) {
		v_surface = vec2(0.20, 0.35);
	} else if (part == 3) {
		v_emission = base * 1.5;
	} else if (part == 4) {
		bool on = (flags & 1) != 0;
		v_albedo = on ? vec3(1.0, 0.10, 0.08) : vec3(0.45, 0.05, 0.05);
		v_emission = on ? vec3(2.0, 0.24, 0.16) : vec3(0.0);
	} else if (part == 5 || part == 6) {
		if ((flags & (part == 5 ? 2 : 4)) == 0) {
			VERTEX = vec3(0.0, 0.6, 0.0); // unlit indicators collapse to nothing
		}
		v_albedo = vec3(1.0, 0.56, 0.02);
		v_emission = vec3(4.0, 1.76, 0.0);
	} else if (part == 7 || part == 8) {
		bool on = ((flags & 8) != 0) == (part == 7);
		v_albedo = base * (on ? 1.0 : 0.12);
		v_emission = base * (on ? 3.0 : 0.0);
	}
}

void fragment() {
	ALBEDO = v_albedo;
	EMISSION = v_emission;
	ROUGHNESS = v_surface.x;
	METALLIC = v_surface.y;
}
"""

static var _meshes: Array[ArrayMesh] = []
static var _material: ShaderMaterial

var _multimesh: Array[MultiMesh] = []
var _buffers: Array[PackedFloat32Array] = []
var _counts: PackedInt32Array = PackedInt32Array()

func _ready() -> void:
	_build_shared()
	var kinds := SimVehicle.LENGTH.size()
	_counts.resize(kinds)
	for k in range(kinds):
		var mm := MultiMesh.new()
		mm.transform_format = MultiMesh.TRANSFORM_3D
		mm.use_custom_data = true
		mm.mesh = _meshes[k]
		mm.instance_count = GROW_BY
		mm.visible_instance_count = 0
		var node := MultiMeshInstance3D.new()
		node.multimesh = mm
		# Fixed bounds: spares the engine from re-scanning every instance each frame
		node.custom_aabb = AABB(Vector3(-125, -8, -125), Vector3(250, 20, 250))
		add_child(node)
		_multimesh.append(mm)
		var buf := PackedFloat32Array()
		buf.resize(GROW_BY * FLOATS_PER_INSTANCE)
		_buffers.append(buf)

# alpha: 0 = previous simulation step, 1 = latest one.
func draw(vehicles: Array[SimVehicle], alpha: float, time: float) -> void:
	_counts.fill(0)
	var siren := FLAG_SIREN if fmod(time, 0.36) < 0.18 else 0
	for kind in range(_multimesh.size()):
		var buf := _buffers[kind]
		var at := 0
		for v in vehicles:
			if v.kind != kind:
				continue
			if at + FLOATS_PER_INSTANCE > buf.size():
				buf.resize(buf.size() + GROW_BY * FLOATS_PER_INSTANCE)
			var r := v.route
			var s := lerpf(v.prev_progress, v.progress, alpha)
			# Put both axles on the path: heading, slope and corner tracking follow from it
			var axle := v.vehicle_length * 0.3
			var rear := r.sample(s - axle)
			var fwd := r.sample(s + axle) - rear
			var origin := rear + fwd * 0.5
			fwd = fwd.normalized()
			fwd.y += clampf(v.accel * 0.0095, -0.048, 0.028) # brake dive / squat
			var right := Vector3(-fwd.z, 0.0, fwd.x).normalized()
			var up := right.cross(fwd).normalized()
			var roll := clampf(r.curvature_at(s) * v.speed * v.speed * 0.010, -0.055, 0.055)
			var x := right + up * roll
			var y := up - right * roll
			origin += right * v.lateral_offset

			var flags := siren
			if v.braking:
				flags |= FLAG_BRAKE
			var side := v.blinker_side()
			if side != 0 and fmod(time + v.blink_offset, 0.72) < 0.36:
				flags |= FLAG_LEFT if side < 0 else FLAG_RIGHT

			buf[at] = x.x
			buf[at + 1] = y.x
			buf[at + 2] = -fwd.x
			buf[at + 3] = origin.x
			buf[at + 4] = x.y
			buf[at + 5] = y.y
			buf[at + 6] = -fwd.y
			buf[at + 7] = origin.y + 0.06
			buf[at + 8] = x.z
			buf[at + 9] = y.z
			buf[at + 10] = -fwd.z
			buf[at + 11] = origin.z
			var c := v.paint
			buf[at + 12] = c.r
			buf[at + 13] = c.g
			buf[at + 14] = c.b
			buf[at + 15] = float(flags)
			at += FLOATS_PER_INSTANCE
		_buffers[kind] = buf
		var mm := _multimesh[kind]
		var capacity := buf.size() / FLOATS_PER_INSTANCE
		if mm.instance_count != capacity:
			mm.instance_count = capacity
		var count := at / FLOATS_PER_INSTANCE
		if count > 0:
			mm.buffer = buf
		if mm.visible_instance_count != count:
			mm.visible_instance_count = count

# ------------------------------------------------------------------------------
# Vehicle bodies, one surface each. UV.x carries the Part id for the shader and UV.y + UV2 the
# base colour: the GL renderer mangles COLOR in multimeshes without instance colours.
# ------------------------------------------------------------------------------
class Body extends RefCounted:
	var verts := PackedVector3Array()
	var normals := PackedVector3Array()
	var uvs := PackedVector2Array()
	var uv2s := PackedVector2Array()
	var indices := PackedInt32Array()

	func _face(corners: Array[Vector3], n: Vector3, part: int, col: Color) -> void:
		var base := verts.size()
		for c in corners:
			verts.append(c)
			normals.append(n)
			uvs.append(Vector2(float(part), col.r))
			uv2s.append(Vector2(col.g, col.b))
		for i in [0, 2, 1, 0, 3, 2]:
			indices.append(base + int(i))

	func box(center: Vector3, size: Vector3, part: int, col: Color = Color.WHITE) -> void:
		var h := size * 0.5
		for axis in range(3):
			for sgn: float in [-1.0, 1.0]:
				var n := Vector3.ZERO
				n[axis] = sgn
				var u := Vector3.ZERO
				u[(axis + 1) % 3] = h[(axis + 1) % 3]
				var w := Vector3.ZERO
				w[(axis + 2) % 3] = h[(axis + 2) % 3] * sgn
				var c := center + n * h[axis]
				_face([c - u - w, c + u - w, c + u + w, c - u + w], n, part, col)

	func wheel(center: Vector3, radius: float, width: float, col: Color) -> void:
		var segs := 12
		for i in range(segs):
			var a0 := TAU * float(i) / float(segs)
			var a1 := TAU * float(i + 1) / float(segs)
			var p0 := Vector3(0, cos(a0), sin(a0)) * radius
			var p1 := Vector3(0, cos(a1), sin(a1)) * radius
			var hw := Vector3(width * 0.5, 0, 0)
			_face([center + p0 + hw, center + p0 - hw, center + p1 - hw, center + p1 + hw], ((p0 + p1) * 0.5).normalized(), Part.FIXED, col)
			for sgn: float in [-1.0, 1.0]:
				var base := verts.size()
				var tri: Array[Vector3] = [center + hw * sgn, center + p0 + hw * sgn, center + p1 + hw * sgn]
				for p in tri:
					verts.append(p)
					normals.append(Vector3(sgn, 0, 0))
					uvs.append(Vector2(float(Part.FIXED), col.r))
					uv2s.append(Vector2(col.g, col.b))
				for k in ([0, 2, 1] if sgn > 0.0 else [0, 1, 2]):
					indices.append(base + int(k))

	func commit(mat: Material) -> ArrayMesh:
		var arrays := []
		arrays.resize(Mesh.ARRAY_MAX)
		arrays[Mesh.ARRAY_VERTEX] = verts
		arrays[Mesh.ARRAY_NORMAL] = normals
		arrays[Mesh.ARRAY_TEX_UV] = uvs
		arrays[Mesh.ARRAY_TEX_UV2] = uv2s
		arrays[Mesh.ARRAY_INDEX] = indices
		var mesh := ArrayMesh.new()
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
		mesh.surface_set_material(0, mat)
		return mesh

static func _build_shared() -> void:
	if not _meshes.is_empty():
		return
	var shader := Shader.new()
	shader.code = SHADER_CODE
	_material = ShaderMaterial.new()
	_material.shader = shader
	for k in range(SimVehicle.LENGTH.size()):
		_meshes.append(_build_body(k))

static func _build_body(kind: int) -> ArrayMesh:
	var glass := Color(0.14, 0.22, 0.30)
	var tyre := Color(0.08, 0.08, 0.09)
	var stripe := Color(0.92, 0.12, 0.12)
	var w: float = SimVehicle.WIDTH[kind]
	var l: float = SimVehicle.LENGTH[kind]
	var nose := -l * 0.5
	var b := Body.new()
	var lamp_y := 0.66
	var mirror_y := 0.94

	match kind:
		SimVehicle.VehicleKind.TRUCK:
			lamp_y = 0.72
			mirror_y = 1.24
			b.box(Vector3(0, 1.25, nose + 0.95), Vector3(w * 0.94, 1.85, 1.8), Part.PAINT)
			b.box(Vector3(0, 1.55, nose + 0.02), Vector3(w * 0.84, 0.72, 0.12), Part.GLASS, glass)
			b.box(Vector3(0, 1.55, 0.98), Vector3(w, 2.35, l - 2.15), Part.FIXED, Color(0.90, 0.91, 0.93))
		SimVehicle.VehicleKind.AMBULANCE:
			lamp_y = 0.72
			mirror_y = 1.18
			b.box(Vector3(0, 1.12, 0), Vector3(w, 1.55, l), Part.PAINT)
			b.box(Vector3(0, 0.95, 0.35), Vector3(w + 0.08, 0.24, l * 0.72), Part.FIXED, stripe)
			b.box(Vector3(0, 1.94, 0.45), Vector3(0.95, 0.06, 0.28), Part.FIXED, stripe)
			b.box(Vector3(0, 1.94, 0.45), Vector3(0.28, 0.06, 0.95), Part.FIXED, stripe)
			b.box(Vector3(0, 1.48, nose - 0.02), Vector3(w * 0.86, 0.58, 0.10), Part.GLASS, glass)
			b.box(Vector3(-0.34, 2.04, -l * 0.24), Vector3(0.55, 0.24, 0.32), Part.SIREN_RED, Color(1.0, 0.12, 0.12))
			b.box(Vector3(0.34, 2.04, -l * 0.24), Vector3(0.55, 0.24, 0.32), Part.SIREN_BLUE, Color(0.12, 0.45, 1.0))
		_:
			var suv := kind == SimVehicle.VehicleKind.SUV
			var h := 0.82 if suv else 0.72
			var cab := l * (0.60 if suv else 0.48)
			var cab_z := 0.10 if suv else 0.22
			var glass_h := 0.48 if suv else 0.42
			var top := 0.34 + h
			b.box(Vector3(0, 0.34 + h * 0.5, 0), Vector3(w, h, l), Part.PAINT)
			b.box(Vector3(0, top + glass_h * 0.5, cab_z), Vector3(w * 0.84, glass_h, cab * 0.94), Part.GLASS, glass)
			b.box(Vector3(0, top + glass_h + 0.08, cab_z), Vector3(w * 0.88, 0.16, cab), Part.PAINT)
			if kind == SimVehicle.VehicleKind.TAXI:
				b.box(Vector3(0, top + glass_h + 0.28, 0.10), Vector3(0.65, 0.22, 0.28), Part.LAMP, Color(1.0, 0.90, 0.18))

	for sx: float in [-1.0, 1.0]:
		for sz: float in [-1.0, 1.0]:
			b.wheel(Vector3(sx * w * 0.48, 0.34, sz * l * 0.31), 0.34, 0.24, tyre)
		b.box(Vector3(sx * w * 0.34, 0.64, nose - 0.05), Vector3(0.32, 0.18, 0.08), Part.LAMP, Color(1.0, 0.97, 0.85))
		# Wrap-around indicators: front corner, rear corner and side repeater
		var part := Part.BLINK_L if sx < 0.0 else Part.BLINK_R
		b.box(Vector3(sx * (w * 0.5 - 0.01), lamp_y, nose + 0.04), Vector3(0.24, 0.24, 0.30), part)
		b.box(Vector3(sx * (w * 0.5 - 0.01), lamp_y, -nose - 0.04), Vector3(0.24, 0.24, 0.30), part)
		b.box(Vector3(sx * (w * 0.5 + 0.06), mirror_y, nose + (1.05 if kind == SimVehicle.VehicleKind.TRUCK else l * 0.30)), Vector3(0.16, 0.16, 0.36), part)
	b.box(Vector3(0, 0.66, -nose + 0.05), Vector3(1.26, 0.18, 0.08), Part.BRAKE)
	return b.commit(_material)
