extends RefCounted
class_name SimRoute

# One immutable path through the junction (approach lane + turn -> exit lane).
# Geometry is resampled to a uniform table so position lookups are O(1), and the
# conflicts with every other route are computed once, on first use.

const STEP: float = 0.5            # table spacing (m)
const LATERAL_ACCEL: float = 3.0   # comfortable cornering (m/s^2)
const MIN_CORNER_SPEED: float = 4.6
const PROFILE_DECEL: float = 2.0   # how early drivers ease off before a corner
const ZONE_WIDTH: float = 2.55     # centrelines closer than this mean the bodies can touch

enum ZoneType { CROSS, SHARE }

# Where this route and another one compete for the same tarmac. Distances are progress
# along the respective route; "ref" are two points that coincide, so (s - ref) is a
# common coordinate for ordering vehicles that share a lane.
class Zone extends RefCounted:
	var type: int = ZoneType.CROSS
	var a0: float = 0.0
	var a1: float = 0.0
	var b0: float = 0.0
	var b1: float = 0.0
	var a_ref: float = 0.0
	var b_ref: float = 0.0

	func mirrored() -> Zone:
		var z := Zone.new()
		z.type = type
		z.a0 = b0
		z.a1 = b1
		z.b0 = a0
		z.b1 = a1
		z.a_ref = b_ref
		z.b_ref = a_ref
		return z

var id: int = 0
var approach: int = 0
var lane: int = 0
var turn: int = 0
var exit_key: int = 0              # equal for all routes that leave through the same lane
var free_flow: bool = false        # grade-separated: no signal and nothing to yield to
var ring_radius: float = 0.0
var stop_progress: float = 0.0
var exit_progress: float = 0.0
var total_length: float = 1.0

var pos: PackedVector3Array = PackedVector3Array()
var speed_limit: PackedFloat32Array = PackedFloat32Array()  # cornering speed, eased in ahead of the curve
var curvature: PackedFloat32Array = PackedFloat32Array()    # signed, 1/m (for body roll)
var time_at: PackedFloat32Array = PackedFloat32Array()      # cumulative free-run time at speed_limit

# other route id -> Array[Zone] / diverge distance
var _zones: Dictionary = {}
var _diverge: Dictionary = {}
var _free_time: Dictionary = {}

func bake(points: PackedVector3Array) -> void:
	var cum := PackedFloat32Array([0.0])
	for i in range(1, points.size()):
		cum.append(cum[i - 1] + points[i - 1].distance_to(points[i]))
	total_length = maxf(cum[cum.size() - 1], 1.0)

	var n := int(ceilf(total_length / STEP)) + 1
	pos.resize(n)
	var seg := 0
	for i in range(n):
		var d := minf(float(i) * STEP, total_length)
		while seg < cum.size() - 2 and cum[seg + 1] < d:
			seg += 1
		var span := cum[seg + 1] - cum[seg]
		pos[i] = points[seg].lerp(points[seg + 1], 0.0 if span < 0.0001 else (d - cum[seg]) / span)

	curvature.resize(n)
	speed_limit.resize(n)
	var w := 4 # +-2 m window smooths the polyline corners
	for i in range(n):
		var a := maxi(0, i - w)
		var c := mini(n - 1, i + w)
		var k := 0.0
		if a < i and c > i:
			var u := pos[i] - pos[a]
			var v := pos[c] - pos[i]
			k = Vector2(u.x, u.z).angle_to(Vector2(v.x, v.z)) / (float(c - a) * 0.5 * STEP)
		curvature[i] = k
		speed_limit[i] = 40.0 if absf(k) < 0.002 else maxf(MIN_CORNER_SPEED, sqrt(LATERAL_ACCEL / absf(k)))
	for i in range(n - 2, -1, -1):
		speed_limit[i] = minf(speed_limit[i], sqrt(speed_limit[i + 1] * speed_limit[i + 1] + 2.0 * PROFILE_DECEL * STEP))

	time_at.resize(n)
	time_at[0] = 0.0
	for i in range(1, n):
		time_at[i] = time_at[i - 1] + STEP / minf(14.0, speed_limit[i])

func sample(s: float) -> Vector3:
	var f := clampf(s, 0.0, total_length) / STEP
	var i := mini(int(f), pos.size() - 2)
	return pos[i].lerp(pos[i + 1], minf(f - float(i), 1.0))

func limit_at(s: float) -> float:
	return speed_limit[clampi(int(s / STEP), 0, speed_limit.size() - 1)]

func curvature_at(s: float) -> float:
	return curvature[clampi(int(s / STEP), 0, curvature.size() - 1)]

func _time(s: float) -> float:
	return time_at[clampi(int(s / STEP), 0, time_at.size() - 1)]

# Seconds for a vehicle at speed v to cover s0 -> s1 if nothing gets in its way.
func eta(s0: float, s1: float, v: float, v_des: float, accel: float) -> float:
	var d := s1 - s0
	if d <= 0.0:
		return 0.0
	var vp := minf(v_des, maxf(1.0, d / maxf(0.02, _time(s1) - _time(s0))))
	if v >= vp:
		return d / vp
	var d_acc := (vp * vp - v * v) / (2.0 * accel)
	if d <= d_acc:
		return (sqrt(v * v + 2.0 * accel * d) - v) / accel
	return (vp - v) / accel + (d - d_acc) / vp

# Travel time with no signals and no other traffic: the reference for control delay.
func free_flow_time(v_des: float) -> float:
	var key := int(roundf(v_des * 4.0))
	if not _free_time.has(key):
		var v := float(key) * 0.25
		var t := 0.0
		for i in range(1, speed_limit.size()):
			t += STEP / minf(v, speed_limit[i])
		_free_time[key] = t
	return _free_time[key]

# Progress at which two routes that start in the same lane have separated.
func diverge_from(other: SimRoute) -> float:
	if other == self:
		return INF
	if _diverge.has(other.id):
		return _diverge[other.id]
	var d := minf(total_length, other.total_length)
	var i := int(stop_progress / STEP)
	var n := mini(pos.size(), other.pos.size())
	while i < n:
		if pos[i].distance_squared_to(other.pos[i]) > ZONE_WIDTH * ZONE_WIDTH:
			d = float(i) * STEP
			break
		i += 1
	_diverge[other.id] = d
	other._diverge[id] = d
	return d

func zones_with(other: SimRoute) -> Array:
	var known: Variant = _zones.get(other.id)
	if known != null:
		return known
	# Always computed from the same side, or results would depend on who asked first
	var first := self if id < other.id else other
	var second := other if first == self else self
	var zones := first._compute_zones(second)
	var mirror: Array = []
	for zone: Zone in zones:
		mirror.append(zone.mirrored())
	first._zones[second.id] = zones
	second._zones[first.id] = mirror
	return _zones[other.id]

func _heading(i: int) -> Vector2:
	var a := pos[maxi(0, i - 1)]
	var b := pos[mini(pos.size() - 1, i + 1)]
	return Vector2(b.x - a.x, b.z - a.z).normalized()

# Index range that can hold a conflict: stop line to just past the junction.
func _box_range() -> Vector2i:
	return Vector2i(maxi(0, int((stop_progress - 0.5) / STEP)), mini(pos.size() - 1, int((exit_progress + 2.0) / STEP)))

# Nearest point of `other` to a point. Distance changes by at most STEP per index, so far
# stretches are skipped instead of scanned.
static func _nearest(p: Vector3, other: SimRoute, rng: Vector2i) -> Vector2:
	var best := INF
	var best_j := rng.x
	var j := rng.x
	while j <= rng.y:
		var d := p.distance_to(other.pos[j])
		if d < best:
			best = d
			best_j = j
		j += maxi(1, int((d - best) / STEP))
	return Vector2(best, float(best_j))

# Contiguous stretches of this route that lie within ZONE_WIDTH of the other.
func _runs_near(other: SimRoute) -> Array:
	var runs: Array = []
	var rng := _box_range()
	var o_rng := other._box_range()
	var cur: Dictionary = {}
	var i := rng.x
	while i <= rng.y:
		var near := _nearest(pos[i], other, o_rng)
		if near.x < ZONE_WIDTH:
			if cur.is_empty():
				cur = {"i0": i, "i1": i, "min": near.x, "i_ref": i, "j_ref": int(near.y)}
			cur["i1"] = i
			if near.x <= float(cur["min"]):
				cur["min"] = near.x
				cur["i_ref"] = i
				cur["j_ref"] = int(near.y)
			i += 1
		else:
			if not cur.is_empty():
				runs.append(cur)
				cur = {}
			i += maxi(1, int((near.x - ZONE_WIDTH) / STEP))
	if not cur.is_empty():
		runs.append(cur)
	return runs

func _compute_zones(other: SimRoute) -> Array:
	var out: Array = []
	if free_flow or other.free_flow or other == self:
		return out
	var mine := _runs_near(other)
	if mine.is_empty():
		return out
	var theirs := other._runs_near(self)
	for run in mine:
		var j_ref: int = run["j_ref"]
		var match_run: Dictionary = {}
		for o in theirs:
			if j_ref >= int(o["i0"]) - 2 and j_ref <= int(o["i1"]) + 2:
				match_run = o
				break
		if match_run.is_empty():
			continue
		var z := Zone.new()
		z.a0 = float(run["i0"]) * STEP
		z.a1 = float(run["i1"]) * STEP
		z.b0 = float(match_run["i0"]) * STEP
		z.b1 = float(match_run["i1"]) * STEP
		z.a_ref = float(run["i_ref"]) * STEP
		z.b_ref = float(j_ref) * STEP
		z.type = ZoneType.SHARE if _heading(run["i_ref"]).dot(other._heading(j_ref)) > 0.72 else ZoneType.CROSS
		if exit_key == other.exit_key and z.a1 >= exit_progress:
			# Both leave through this lane: they stay in line until the end of the road
			z.type = ZoneType.SHARE
			z.a1 = total_length + 50.0
			z.b1 = other.total_length + 50.0
			z.a_ref = total_length
			z.b_ref = other.total_length
		out.append(z)
	return out
