extends RefCounted
class_name RouteNetwork

# All routes for one junction geometry (type + lane counts). Networks are immutable and
# cached, so background experiments reuse the conflict tables of the on-screen junction.

const LANE_WIDTH: float = 3.5
const SPAWN_DIST: float = 110.0
const CACHE_LIMIT: int = 8

# Approach 0..3 = N, S, E, W. Exit arms use the index of the approach with the same heading.
const FORWARD: Array[Vector3] = [Vector3(0, 0, 1), Vector3(0, 0, -1), Vector3(-1, 0, 0), Vector3(1, 0, 0)]
const RIGHT: Array[Vector3] = [Vector3(-1, 0, 0), Vector3(1, 0, 0), Vector3(0, 0, -1), Vector3(0, 0, 1)]
const HEADING_AFTER: Array[Array] = [[0, 3, 2], [1, 2, 3], [2, 0, 1], [3, 1, 0]] # [approach][STRAIGHT, LEFT, RIGHT]
const OPPOSITE: Array[int] = [1, 0, 3, 2]

static var _cache: Dictionary = {}

var type: int = 0
var ns_lanes: int = 2
var ew_lanes: int = 2
var routes: Array[SimRoute] = []
var _by_key: Dictionary = {}

# Grade-separated layout: lanes [0, express) use the bridge/tunnel, the rest stay at grade
var express: Array[int] = [0, 0] # per axis (NS, EW)
var turns_possible: Array[bool] = [true, true]

static func obtain(p_type: int, p_ns: int, p_ew: int) -> RouteNetwork:
	var key := Vector3i(p_type, p_ns, p_ew)
	if _cache.has(key):
		return _cache[key]
	if _cache.size() >= CACHE_LIMIT:
		_cache.erase(_cache.keys()[0])
	var net := RouteNetwork.new()
	net._setup(p_type, p_ns, p_ew)
	_cache[key] = net
	return net

func _setup(p_type: int, p_ns: int, p_ew: int) -> void:
	type = p_type
	ns_lanes = p_ns
	ew_lanes = p_ew
	if type == RoadBuilder.IntersectionType.UNDERPASS or type == RoadBuilder.IntersectionType.OVERPASS:
		var lay := RoadBuilder.get_underpass_layout(ns_lanes, ew_lanes)
		express = [int(lay["u_lanes"]), 0]
		var turns: bool = int(lay["s_lanes"]) > 0
		turns_possible = [turns, turns]
	elif type == RoadBuilder.IntersectionType.TRI_LEVEL:
		var lay := RoadBuilder.get_tri_level_layout(ns_lanes, ew_lanes)
		express = [int(lay["ns_u"]), int(lay["ew_u"])]
		var turns: bool = int(lay["ns_s"]) > 0 and int(lay["ew_s"]) > 0
		turns_possible = [turns, turns]

func lanes_for(approach: int) -> int:
	return ns_lanes if approach < 2 else ew_lanes

func express_lanes(approach: int) -> int:
	return express[0 if approach < 2 else 1]

func can_turn(approach: int) -> bool:
	return turns_possible[0 if approach < 2 else 1]

func route(approach: int, lane: int, turn: int) -> SimRoute:
	var key := approach * 64 + lane * 4 + turn
	if _by_key.has(key):
		return _by_key[key]
	var r: SimRoute
	match type:
		RoadBuilder.IntersectionType.ROUNDABOUT:
			r = _ring_route(approach, lane, turn)
		RoadBuilder.IntersectionType.UNDERPASS, RoadBuilder.IntersectionType.OVERPASS:
			r = _single_grade_route(approach, lane, turn)
		RoadBuilder.IntersectionType.TRI_LEVEL:
			r = _tri_level_route(approach, lane, turn)
		_:
			r = _signalized_route(approach, lane, turn)
	r.id = key
	r.approach = approach
	r.lane = lane
	r.turn = turn
	routes.append(r)
	_by_key[key] = r
	return r

static func _exit_key(heading: int, offset: float) -> int:
	return heading * 1000 + int(roundf(offset * 10.0))

# Turning traffic keeps its position relative to the kerb it turns around, so double turn
# lanes feed separate exit lanes and only merge when the exit road is narrower.
static func _exit_lane(lane: int, lanes_in: int, lanes_out: int, turn: int) -> int:
	if turn == TrafficController.TurnType.RIGHT:
		return maxi(0, lanes_out - 1 - (lanes_in - 1 - lane))
	return clampi(lane, 0, lanes_out - 1)

func _signalized_route(approach: int, lane: int, turn: int) -> SimRoute:
	var is_ns := approach < 2
	var own_half := float(ns_lanes if is_ns else ew_lanes) * LANE_WIDTH
	var cross := ew_lanes if is_ns else ns_lanes
	var d_exit := (float(_exit_lane(lane, lanes_for(approach), cross, turn)) + 0.5) * LANE_WIDTH
	return _surface_route(approach, turn, (float(lane) + 0.5) * LANE_WIDTH, d_exit, float(cross) * LANE_WIDTH + 3.2, own_half + 3.2)

func _single_grade_route(approach: int, lane: int, turn: int) -> SimRoute:
	var is_ns := approach < 2
	var lay := RoadBuilder.get_underpass_layout(ns_lanes, ew_lanes)
	var u: int = lay["u_lanes"]
	var s: int = lay["s_lanes"]
	if is_ns and lane < u:
		var elev: float = 6.0 if type == RoadBuilder.IntersectionType.OVERPASS else float(lay["depth"])
		return _express_route(approach, RoadBuilder.get_underpass_lane_offset(lane, lay), lay["z_bot"], lay["z_top"], elev, lay["portal_z"])
	var ns_half: float = lay["total_ns_half"]
	var ew_half: float = lay["ew_half"]
	var d_in := RoadBuilder.get_underpass_lane_offset(lane, lay) if is_ns else (float(lane) + 0.5) * LANE_WIDTH
	var d_out := 0.0
	if is_ns:
		d_out = (float(_exit_lane(lane - u, s, ew_lanes, turn)) + 0.5) * LANE_WIDTH
	else:
		d_out = RoadBuilder.get_underpass_lane_offset(u + _exit_lane(lane, ew_lanes, maxi(1, s), turn), lay)
	var r := _surface_route(approach, turn, d_in, d_out, (ew_half if is_ns else ns_half) + 3.2, (ns_half if is_ns else ew_half) + 3.2)
	r.free_flow = (s == 0)
	return r

func _tri_level_route(approach: int, lane: int, turn: int) -> SimRoute:
	var is_ns := approach < 2
	var lay := RoadBuilder.get_tri_level_layout(ns_lanes, ew_lanes)
	var u: int = lay["ns_u"] if is_ns else lay["ew_u"]
	var d_in := RoadBuilder.get_tri_level_lane_offset(lane, is_ns, lay)
	if lane < u:
		if is_ns:
			return _express_route(approach, d_in, lay["ns_z_bot"], lay["ns_z_top"], lay["height"], lay["total_ew_half"])
		return _express_route(approach, d_in, lay["ew_x_bot"], lay["ew_x_top"], lay["depth"], lay["ew_portal_x"])
	var s_in: int = lay["ns_s"] if is_ns else lay["ew_s"]
	var u_out: int = lay["ew_u"] if is_ns else lay["ns_u"]
	var s_out: int = lay["ew_s"] if is_ns else lay["ns_s"]
	var d_out := RoadBuilder.get_tri_level_lane_offset(u_out + _exit_lane(lane - u, s_in, maxi(1, s_out), turn), not is_ns, lay)
	var ns_half: float = lay["total_ns_half"]
	var ew_half: float = lay["total_ew_half"]
	var r := _surface_route(approach, turn, d_in, d_out, (ew_half if is_ns else ns_half) + 3.2, (ns_half if is_ns else ew_half) + 3.2)
	r.free_flow = not turns_possible[0]
	return r

# At-grade path: straight through, or a quadratic corner between the two stop lines.
func _surface_route(approach: int, turn: int, d_in: float, d_out: float, entry_stop: float, cross_stop: float) -> SimRoute:
	var f := FORWARD[approach]
	var rt := RIGHT[approach]
	var stop_pt := -f * entry_stop + rt * d_in
	var pts := PackedVector3Array([-f * SPAWN_DIST + rt * d_in, stop_pt])
	var inside := 0.0
	var heading: int = HEADING_AFTER[approach][turn]
	if turn == TrafficController.TurnType.STRAIGHT:
		pts.append(f * entry_stop + rt * d_in)
		pts.append(f * SPAWN_DIST + rt * d_in)
		inside = entry_stop * 2.0
		d_out = d_in
	else:
		var along := -f * d_out if turn == TrafficController.TurnType.RIGHT else f * d_out
		var side := rt if turn == TrafficController.TurnType.RIGHT else -rt
		inside = _append_curve(pts, stop_pt, along + rt * d_in, along + side * cross_stop, 24)
		pts.append(along + side * SPAWN_DIST)
	var r := SimRoute.new()
	r.stop_progress = SPAWN_DIST - entry_stop
	r.exit_progress = r.stop_progress + inside
	r.exit_key = _exit_key(heading, d_out)
	r.bake(pts)
	return r

func _express_route(approach: int, d: float, bot: float, top: float, elev: float, span_half: float) -> SimRoute:
	var f := FORWARD[approach]
	var rt := RIGHT[approach]
	var pts := PackedVector3Array([-f * SPAWN_DIST + rt * d])
	var steps := 18
	for side in [-1.0, 1.0]:
		for i in range(steps + 1):
			var t := float(i) / float(steps)
			var dist := lerpf(top, bot, t) if side < 0.0 else lerpf(bot, top, t)
			var p: Vector3 = f * (float(side) * dist) + rt * d
			p.y = RoadBuilder.get_underpass_y(dist, bot, top, elev)
			pts.append(p)
	pts.append(f * SPAWN_DIST + rt * d)
	var r := SimRoute.new()
	r.free_flow = true
	r.stop_progress = SPAWN_DIST - span_half
	r.exit_progress = SPAWN_DIST + span_half
	r.exit_key = _exit_key(approach, d)
	r.bake(pts)
	return r

func _ring_route(approach: int, lane: int, turn: int) -> SimRoute:
	var f := FORWARD[approach]
	var rt := RIGHT[approach]
	var info := RoadBuilder.get_roundabout_radii(ns_lanes, ew_lanes)
	var ring_lanes: int = info["ring_lanes"]
	var outer_r: float = info["outer_r"]
	var yield_r := outer_r + 0.95

	var heading: int = HEADING_AFTER[approach][turn]
	var ef := FORWARD[heading]
	var er := RIGHT[heading]
	var lanes_out := lanes_for(heading)
	var exit_lane := _exit_lane(lane, lanes_for(approach), lanes_out, turn)
	var ring_lane := clampi(lane, 0, ring_lanes - 1)
	if turn == TrafficController.TurnType.RIGHT:
		ring_lane = maxi(0, ring_lanes - 1 - (lanes_for(approach) - 1 - lane))
	elif turn == TrafficController.TurnType.LEFT:
		ring_lane = clampi(lane, 0, mini(1, ring_lanes - 1))
		exit_lane = clampi(lane, 0, mini(1, lanes_out - 1))

	var d_in := (float(lane) + 0.5) * LANE_WIDTH
	var d_out := (float(exit_lane) + 0.5) * LANE_WIDTH
	var r_circ := float(info["island_r"]) + (float(ring_lane) + 0.5) * LANE_WIDTH
	var yield_pt := -f * _chord(yield_r, d_in) + rt * d_in
	var entry_rim := -f * _chord(outer_r, d_in) + rt * d_in
	var exit_rim := ef * _chord(outer_r, d_out) + er * d_out
	var exit_yield := ef * _chord(yield_r, d_out) + er * d_out

	var pts := PackedVector3Array([-f * SPAWN_DIST + rt * d_in, yield_pt])
	var stop_prog := pts[0].distance_to(yield_pt)
	var a_in := atan2(entry_rim.z, entry_rim.x)
	var ccw := wrapf(atan2(exit_rim.z, exit_rim.x) - a_in, -TAU, 0.0)
	if ccw > -0.02:
		ccw -= TAU

	var inside := 0.0
	if turn == TrafficController.TurnType.RIGHT and absf(ccw) < 0.30:
		var mid := a_in + ccw * 0.5
		inside = _append_curve(pts, yield_pt, Vector3(cos(mid) * outer_r, 0.0, sin(mid) * outer_r), exit_yield, 14)
	else:
		var shift := minf(0.14, absf(ccw) * 0.22)
		var a0 := a_in - shift
		var a1 := a_in + ccw + shift
		inside += _append_curve(pts, yield_pt, entry_rim, Vector3(cos(a0) * r_circ, 0.0, sin(a0) * r_circ), 6)
		var arc_steps := clampi(int(absf(a1 - a0) * 18.0), 8, 48)
		for s in range(1, arc_steps + 1):
			var ang := lerpf(a0, a1, float(s) / float(arc_steps))
			var p := Vector3(cos(ang) * r_circ, 0.0, sin(ang) * r_circ)
			inside += pts[pts.size() - 1].distance_to(p)
			pts.append(p)
		inside += _append_curve(pts, pts[pts.size() - 1], exit_rim, exit_yield, 6)
	pts.append(ef * SPAWN_DIST + er * d_out)

	var r := SimRoute.new()
	r.ring_radius = r_circ
	r.stop_progress = stop_prog
	r.exit_progress = stop_prog + inside
	r.exit_key = _exit_key(heading, d_out)
	r.bake(pts)
	return r

static func _chord(radius: float, offset: float) -> float:
	return sqrt(maxf(1.0, radius * radius - offset * offset))

static func _append_curve(pts: PackedVector3Array, p0: Vector3, ctrl: Vector3, p1: Vector3, steps: int) -> float:
	var arc := 0.0
	var prev := p0
	for s in range(1, steps + 1):
		var t := float(s) / float(steps)
		var p := p0.lerp(ctrl, t).lerp(ctrl.lerp(p1, t), t)
		arc += prev.distance_to(p)
		pts.append(p)
		prev = p
	return arc
