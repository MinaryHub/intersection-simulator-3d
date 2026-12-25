extends Node3D
class_name VehicleSpawner

# Traffic core: demand generation, car following and right of way. Holds no visual nodes,
# so a second instance can run off-tree for background experiments. Always advance it with
# a fixed time step (STEP) - results then depend only on the settings and the seed.

const LANE_WIDTH: float = 3.5
const SPAWN_DIST: float = 110.0
const MAX_VEHICLES: int = 600
const STEP: float = 0.1

# Car following (Intelligent Driver Model) and junction behaviour
const JAM_GAP: float = 2.0           # bumper distance in a standing queue (m)
const STOP_LINE_GAP: float = 0.5     # where the first vehicle stops, before the line
const MAX_BRAKE: float = 8.5
const COMMIT_DECEL: float = 3.0      # beyond this braking a driver goes instead of stopping
const JERK_UP: float = 6.0
const MARGIN_BEHIND: float = 0.5     # s after a conflicting vehicle has left the shared area
const MARGIN_AHEAD: float = 1.3      # s before a conflicting vehicle gets there
const MERGE_BEHIND: float = 0.9      # s behind / ahead of a vehicle when merging into its lane
const MERGE_AHEAD: float = 1.9

# Junction and demand settings
var intersection_type: int = RoadBuilder.IntersectionType.SIGNALIZED
var ns_lanes: int = 2
var ew_lanes: int = 2
var lane_enabled: Array[bool] = [true, true, true, true, true, true, true, true, true, true]
var approach_enabled: Array[bool] = [true, true, true, true] # N, S, E, W
var global_traffic_rate: float = 1.0
var volumes: Array[float] = [700.0, 700.0, 700.0, 700.0]     # demand per approach (veh/h)
var left_turn_ratio: float = 0.20
var right_turn_ratio: float = 0.20
var random_seed: int = 1

var active_vehicles: Array[SimVehicle] = []
var sim_time: float = 0.0

# Live counters, refreshed every step
var waiting_by_dir: Array[int] = [0, 0, 0, 0]
var entry_queue_by_dir: Array[int] = [0, 0, 0, 0] # wanted to enter but the road was full
var delay_rate: float = 0.0        # vehicle-seconds lost per second, everyone included
var arrived_total: int = 0
var stalled_time: float = 0.0      # longest time a vehicle has stood still inside the junction

var _net: RouteNetwork
var _rng: Array[RandomNumberGenerator] = []
var _ambulance_rng: RandomNumberGenerator = RandomNumberGenerator.new() # own stream: dispatching must not shift the demand
var _next_arrival: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _entry_queue: Array[Array] = [[], [], [], []]
var _lanes_in: Array[Array] = []    # [approach * 10 + lane] -> vehicles, first in line first
var _lanes_out: Dictionary = {}     # exit_key -> vehicles, furthest first
var _box: Array[SimVehicle] = []    # vehicles with right of way that have not left the junction
var _box_by_route: Dictionary = {}  # SimRoute -> the vehicles of _box on it
var _conflicts: Dictionary = {}     # SimRoute -> [[zones, vehicles], ...] against routes in use
var _ambulances: Array[SimVehicle] = []
var _next_seq: int = 1
var _signal: PackedInt32Array = PackedInt32Array()
var _det_queue: PackedInt32Array = PackedInt32Array([0, 0, 0, 0])
var _det_lanes: PackedInt32Array = PackedInt32Array([0, 0, 0, 0])
var _det_passed: PackedInt32Array = PackedInt32Array([0, 0, 0, 0])
var _left_yields: PackedByteArray = PackedByteArray([0, 0, 0, 0])
var _signals_off: bool = false      # roundabout or free flow
var _lane_plan: Array = []          # [approach * 3 + turn] -> allowed lanes, best first
var _left_lane: PackedByteArray = PackedByteArray([0, 0, 0, 0]) # inner lane reserved for lefts
var _plan_protected: bool = false
var _wait_points: Dictionary = {}
var _warmup: Array[SimRoute] = []   # routes whose conflict tables are still to be built
var _warm_i: int = 0
var _warm_j: int = 0
var _rtor: bool = true

signal vehicle_passed(info: Dictionary)

const PALETTE: Array[Color] = [
	Color(0.18, 0.48, 0.85),
	Color(0.82, 0.20, 0.22),
	Color(0.92, 0.93, 0.95),
	Color(0.22, 0.25, 0.30),
	Color(0.16, 0.62, 0.45),
	Color(0.88, 0.52, 0.14),
	Color(0.48, 0.34, 0.72),
	Color(0.55, 0.60, 0.66)
]

func _init() -> void:
	_lanes_in.resize(40)
	for i in range(40):
		_lanes_in[i] = []
	_signal.resize(12)
	restart()

# Same settings + same seed + restart() = same run.
func restart() -> void:
	clear_all_vehicles()
	sim_time = 0.0
	arrived_total = 0
	_next_seq = 1
	_ambulance_rng.seed = hash(Vector2i(random_seed, 4))
	_rng.clear()
	for a in range(4):
		var r := RandomNumberGenerator.new()
		r.seed = hash(Vector2i(random_seed, a))
		_rng.append(r)
		_next_arrival[a] = _exp_sample(r)

func clear_all_vehicles() -> void:
	active_vehicles.clear()
	_box.clear()
	_box_by_route.clear()
	_conflicts.clear()
	_ambulances.clear()
	_lanes_out.clear()
	for l in _lanes_in:
		l.clear()
	for a in range(4):
		_entry_queue[a].clear()
		waiting_by_dir[a] = 0
		entry_queue_by_dir[a] = 0
	delay_rate = 0.0
	stalled_time = 0.0

# Call after changing the junction type or lane counts. Routes are tied to the geometry, so
# vehicles cannot carry over.
func apply_geometry() -> void:
	var net := RouteNetwork.obtain(intersection_type, ns_lanes, ew_lanes)
	if net != _net:
		_net = net
		clear_all_vehicles()
	_lane_plan.clear()

# Call after closing lanes or approaches: whoever is still upstream there disappears.
func apply_closures() -> void:
	_lane_plan.clear()
	for a in range(4):
		for l in range(10):
			if approach_enabled[a] and lane_enabled[l]:
				continue
			var lane: Array = _lanes_in[a * 10 + l]
			for i in range(lane.size() - 1, -1, -1):
				var v: SimVehicle = lane[i]
				if v.clearance == SimVehicle.Clearance.NONE:
					lane.remove_at(i)
					active_vehicles.erase(v)
					_ambulances.erase(v)
		if not approach_enabled[a]:
			_entry_queue[a].clear()

func get_waiting_counts_by_dir() -> Array[int]:
	return waiting_by_dir

func demand_vph(approach: int) -> float:
	return volumes[approach] * global_traffic_rate if approach_enabled[approach] else 0.0

func get_active_emergency_approach() -> int:
	var best := -1
	var best_dist := INF
	for v in _ambulances:
		if v.route == null or v.route.free_flow:
			continue
		var d := v.route.stop_progress - v.progress
		if v.rear() < v.route.exit_progress and d < best_dist:
			best_dist = d
			best = v.approach_idx
	return best

func spawn_ambulance(preferred_approach: int = -1) -> bool:
	var candidates: Array[int] = []
	for a in range(4):
		if approach_enabled[a] and not _open_lanes(a).is_empty() and (preferred_approach < 0 or preferred_approach == a):
			candidates.append(a)
	if candidates.is_empty():
		return false
	var app: int = candidates[_ambulance_rng.randi() % candidates.size()]
	var v := SimVehicle.new()
	v.setup_driver(_ambulance_rng, SimVehicle.VehicleKind.AMBULANCE, Color(0.96, 0.97, 0.99))
	v.approach_idx = app
	v.turn_type = TrafficController.TurnType.STRAIGHT
	v.arrival_time = sim_time
	_entry_queue[app].push_front(v)
	return true

# ------------------------------------------------------------------------------
# Demand
# ------------------------------------------------------------------------------
static func _exp_sample(rng: RandomNumberGenerator) -> float:
	return -log(maxf(1e-6, 1.0 - rng.randf()))

func _generate_arrivals(dt: float) -> void:
	for a in range(4):
		var vph := demand_vph(a)
		if vph <= 0.0:
			continue
		_next_arrival[a] -= dt * vph / 3600.0
		while _next_arrival[a] <= 0.0:
			_next_arrival[a] += _exp_sample(_rng[a])
			_entry_queue[a].append(_make_arrival(a, _rng[a]))
			arrived_total += 1

func _make_arrival(a: int, rng: RandomNumberGenerator) -> SimVehicle:
	var v := SimVehicle.new()
	var r_turn := rng.randf()
	var r_kind := rng.randf()
	var r_paint := rng.randi()
	v.approach_idx = a
	v.lane_idx = -1
	v.turn_type = TrafficController.TurnType.STRAIGHT
	if r_turn < left_turn_ratio:
		v.turn_type = TrafficController.TurnType.LEFT
	elif r_turn > 1.0 - right_turn_ratio:
		v.turn_type = TrafficController.TurnType.RIGHT
	var kind := SimVehicle.VehicleKind.SEDAN
	var paint := PALETTE[r_paint % PALETTE.size()]
	if r_kind < 0.12:
		kind = SimVehicle.VehicleKind.TAXI
		paint = Color(0.96, 0.74, 0.08)
	elif r_kind < 0.20:
		kind = SimVehicle.VehicleKind.TRUCK
	elif r_kind < 0.48:
		kind = SimVehicle.VehicleKind.SUV
	v.setup_driver(rng, kind, paint)
	v.arrival_time = sim_time
	return v

func _open_lanes(a: int) -> Array[int]:
	var out: Array[int] = []
	for l in range(_net.lanes_for(a)):
		if lane_enabled[l]:
			out.append(l)
	return out

func prepare_lane_plan(protected_left: bool) -> void:
	if not _lane_plan.is_empty() and _plan_protected == protected_left:
		return
	_plan_protected = protected_left
	_lane_plan.clear()
	_wait_points.clear()
	for a in range(4):
		var bypass: Array[int] = []
		var surface: Array[int] = []
		for l in _open_lanes(a):
			if l < _net.express_lanes(a):
				bypass.append(l)
			else:
				surface.append(l)
		var n := surface.size()
		# Double turn lanes on wide roads, if the road they lead into has room for both
		var into := _net.lanes_for(2 if a < 2 else 0) - _net.express_lanes(2 if a < 2 else 0)
		var left_cnt := 2 if n >= 5 and into >= 2 else 1
		var right_cnt := 2 if n >= 7 and into >= 2 else 1
		# Inner lane(s) are left-only on wide roads, or on two lanes when lefts have their own phase
		_left_lane[a] = int(n >= 3 or (n == 2 and protected_left))
		var straight := bypass
		if bypass.is_empty():
			straight = surface
			if _left_lane[a] != 0:
				straight = surface.slice(left_cnt, n - 1 if right_cnt == 2 else n)
		_lane_plan.append(straight)
		_lane_plan.append(surface.slice(0, left_cnt))
		_lane_plan.append(surface.slice(maxi(0, n - right_cnt)))
	_warmup.clear()
	_warm_i = 0
	_warm_j = 0
	for a in range(4):
		for turn in range(3):
			if turn != TrafficController.TurnType.STRAIGHT and not _net.can_turn(a):
				continue
			for l in lanes_for_turn(a, turn):
				var r := _net.route(a, l, turn)
				if not r.free_flow:
					_warmup.append(r)

# Conflict tables are built on demand; doing it ahead of the first vehicles, a little per
# step, avoids a visible hitch on wide junctions. Has no influence on results.
func _warm_conflict_tables() -> void:
	var started := Time.get_ticks_usec()
	while _warm_i < _warmup.size() and Time.get_ticks_usec() - started < 1500:
		if _warm_j < _warm_i:
			var a := _warmup[_warm_i]
			var b := _warmup[_warm_j]
			if a.approach != b.approach or a.lane != b.lane:
				a.zones_with(b)
			_warm_j += 1
		else:
			_warm_i += 1
			_warm_j = 0

# Where a left-turner without its own phase waits inside the junction for a gap: just
# short of the first conflict with oncoming traffic. Equals stop_progress when the
# junction is too small to wait in.
func _wait_point(r: SimRoute) -> float:
	if _wait_points.has(r.id):
		return _wait_points[r.id]
	var opp := RouteNetwork.OPPOSITE[r.approach]
	var nearest := INF
	for turn in range(3):
		for l in lanes_for_turn(opp, turn):
			for z in r.zones_with(_net.route(opp, l, turn)):
				nearest = minf(nearest, (z as SimRoute.Zone).a0)
	var wp := r.stop_progress
	if nearest < INF and nearest - 0.6 > r.stop_progress + 3.0:
		wp = nearest - 0.6
	_wait_points[r.id] = wp
	return wp

func lanes_for_turn(a: int, turn: int) -> Array[int]:
	return _lane_plan[a * 3 + turn]

func has_left_lane(a: int) -> bool:
	return _left_lane[a] != 0

func _insert_arrivals() -> void:
	for a in range(4):
		var queue: Array = _entry_queue[a]
		if queue.is_empty():
			continue
		var i := 0
		var tried := 0
		while i < queue.size() and tried < 6 and active_vehicles.size() < MAX_VEHICLES:
			if _try_enter(queue[i]):
				queue.remove_at(i)
			else:
				i += 1
				tried += 1
		entry_queue_by_dir[a] = queue.size()

func _try_enter(v: SimVehicle) -> bool:
	var a := v.approach_idx
	var turn := v.turn_type
	if turn != TrafficController.TurnType.STRAIGHT and not _net.can_turn(a):
		turn = TrafficController.TurnType.STRAIGHT
	var lanes := lanes_for_turn(a, turn)
	if lanes.is_empty(): # e.g. every surface lane closed
		turn = TrafficController.TurnType.STRAIGHT
		lanes = lanes_for_turn(a, turn)
	# Drivers pick the allowed lane with the shortest line
	var best := -1
	var best_cnt := 9999
	for l in lanes:
		var lane: Array = _lanes_in[a * 10 + l]
		var cnt := lane.size()
		if cnt < best_cnt and (cnt == 0 or (lane[cnt - 1] as SimVehicle).rear() > v.half_len + JAM_GAP + 1.0):
			best = l
			best_cnt = cnt
	if best < 0:
		return false
	v.turn_type = turn
	v.lane_idx = best
	v.route = _net.route(a, best, turn)
	v.progress = 0.0
	v.prev_progress = 0.0
	v.speed = v.v_des
	if best_cnt > 0:
		var lead: SimVehicle = _lanes_in[a * 10 + best][best_cnt - 1]
		var gap := lead.rear() - v.half_len - JAM_GAP
		# Enter no faster than allows a comfortable stop behind the vehicle ahead
		v.speed = minf(v.v_des, sqrt(maxf(0.0, lead.speed * lead.speed + 2.0 * v.comfort_decel * maxf(0.0, gap - v.time_headway * lead.speed * 0.5))))
	_lanes_in[a * 10 + best].append(v)
	active_vehicles.append(v)
	if v.is_emergency:
		_ambulances.append(v)
	return true

# ------------------------------------------------------------------------------
# Right of way
# ------------------------------------------------------------------------------

# Would v collide with (or cut up) f, who already has right of way, if v went now?
# With after_only v never goes first, and only trusts f to be out of the way in time if f is
# actually moving.
func _clear_of(v: SimVehicle, f: SimVehicle, z: SimRoute.Zone, start_lag: float, after_only: bool = false) -> bool:
	var fr := f.route
	if f.progress - f.half_len > z.b1 or v.progress - v.half_len > z.a1:
		return true
	if after_only and f.speed < 3.0 and z.type == SimRoute.ZoneType.CROSS:
		return false
	var v_front := v.progress + v.half_len
	var f_front := f.progress + f.half_len
	var v_in := start_lag + v.route.eta(v_front, z.a0, v.speed, v.v_des, v.max_accel)
	if z.type == SimRoute.ZoneType.SHARE:
		if v_front > z.a0 and v.progress - z.a_ref > f.progress - z.b_ref:
			return true # already in the lane ahead of f: following is f's job
		var f_in := fr.eta(f_front, z.b0, f.speed, f.v_des, f.max_accel)
		if v.progress - z.a_ref < f.progress - z.b_ref - f.half_len - v.half_len and v_in > f_in + MERGE_BEHIND:
			return true
		var v_merge := v.route.limit_at(z.a0)
		var closing := maxf(0.0, minf(f.v_des, fr.limit_at(z.b0)) - minf(v_merge, v.v_des)) / 2.5
		return f_in - v_in > MERGE_AHEAD + closing
	var f_out := fr.eta(f.progress - f.half_len, z.b1, f.speed, f.v_des, f.max_accel)
	if f_out + MARGIN_BEHIND < v_in:
		return true
	if after_only or f_front > z.b0:
		return false
	var v_out := start_lag + v.route.eta(v.progress - v.half_len, z.a1, v.speed, v.v_des, v.max_accel)
	return v_out + MARGIN_AHEAD < fr.eta(f_front, z.b0, f.speed, f.v_des, f.max_accel)

func _box_add(v: SimVehicle) -> void:
	_box.append(v)
	if _box_by_route.has(v.route):
		_box_by_route[v.route].append(v)
	else:
		_box_by_route[v.route] = [v]
		_conflicts.clear()

func _box_remove(v: SimVehicle) -> void:
	_box.erase(v)
	var same: Array = _box_by_route[v.route]
	same.erase(v)
	if same.is_empty():
		_box_by_route.erase(v.route)
		_conflicts.clear()

# Everyone in the junction whose path meets route r, grouped by route. Most route pairs never
# meet, so this is far shorter than the list of all vehicles.
func _conflicts_of(r: SimRoute) -> Array:
	var known: Variant = _conflicts.get(r)
	if known != null:
		return known
	var out: Array = []
	for o: SimRoute in _box_by_route:
		if o.approach == r.approach and o.lane == r.lane:
			continue
		var zones := r.zones_with(o)
		if not zones.is_empty():
			out.append([zones, _box_by_route[o]])
	_conflicts[r] = out
	return out

# Vehicles already in the junction. `limit` restricts the check to conflicts that start
# before that progress (used to advance to the waiting point only).
func _box_is_clear(v: SimVehicle, limit: float, after_only: bool = false) -> bool:
	var r := v.route
	var lag := v.reaction_delay if v.speed < 0.5 else 0.0
	for f: SimVehicle in _lanes_in[r.approach * 10 + r.lane]:
		if f == v:
			break
		# Same queue: do not follow someone who is standing just past the line
		if f.clearance != SimVehicle.Clearance.NONE and f.rear() < r.diverge_from(f.route):
			if f.speed < 1.0 and f.rear() - r.stop_progress < v.vehicle_length + JAM_GAP:
				return false
			if f.clearance == SimVehicle.Clearance.WAITING_INSIDE and limit == INF:
				return false
	for group in _conflicts_of(r):
		var zones: Array = group[0]
		for f: SimVehicle in group[1]:
			if f.clearance == SimVehicle.Clearance.WAITING_INSIDE:
				if RouteNetwork.OPPOSITE[f.route.approach] == r.approach or f.route.approach == r.approach:
					continue # it yields to us
				return false
			if f.hold_time > 1.0 and v.clearance == SimVehicle.Clearance.NONE:
				return false # blocked ahead: keep the junction free instead of filling it up
			for z: SimRoute.Zone in zones:
				if z.a0 < limit and not _clear_of(v, f, z, lag, after_only):
					return false
	return true

# Approaching traffic that v must give way to. `rule` selects who has priority.
enum Yield { NOBODY, ONCOMING, GREEN_TRAFFIC, FIRST_COME }

func _approaches_are_clear(v: SimVehicle, rule: int) -> bool:
	var r := v.route
	if rule == Yield.NOBODY and _ambulances.is_empty():
		return true
	var lag := v.reaction_delay if v.speed < 0.5 else 0.0
	for a in range(4):
		if a == r.approach:
			continue
		var oncoming := (a == RouteNetwork.OPPOSITE[r.approach])
		for l in range(_net.express_lanes(a), _net.lanes_for(a)):
			var checked := 0
			for f: SimVehicle in _lanes_in[a * 10 + l]:
				if f.clearance != SimVehicle.Clearance.NONE:
					continue
				checked += 1
				if checked > 4:
					break
				var must_yield := f.is_emergency and not v.is_emergency and _signals_off
				match rule:
					Yield.ONCOMING:
						must_yield = oncoming and f.turn_type != TrafficController.TurnType.LEFT \
							and _signal[a * 3 + f.turn_type] == TrafficController.Aspect.GREEN
					Yield.GREEN_TRAFFIC:
						must_yield = _signal[a * 3 + f.turn_type] == TrafficController.Aspect.GREEN
					Yield.FIRST_COME:
						must_yield = must_yield or (checked == 1 and f.hold_time > v.hold_time)
				if not must_yield:
					continue
				for z in r.zones_with(f.route):
					if rule == Yield.FIRST_COME and not f.is_emergency:
						return false
					if not _clear_of(v, f, z, lag):
						return false
	return true

func _grant(v: SimVehicle) -> void:
	if v.clearance == SimVehicle.Clearance.NONE:
		_box_add(v)
	v.clearance = SimVehicle.Clearance.GRANTED
	v.hold_time = 0.0
	v.seq = _next_seq
	_next_seq += 1

func _revoke(v: SimVehicle) -> void:
	v.clearance = SimVehicle.Clearance.NONE
	_box_remove(v)

# Decide at the line. Returns the progress the front bumper must not pass (INF = go).
func _negotiate(v: SimVehicle, dt: float) -> float:
	var r := v.route
	var v_front := v.progress + v.half_len
	var stop_dist := v.speed * v.speed / (2.0 * COMMIT_DECEL) + v.speed * 0.15 + 1.0

	if v.clearance == SimVehicle.Clearance.WAITING_INSIDE:
		var wp := _wait_point(r)
		var green := _signal[r.approach * 3 + v.turn_type] == TrafficController.Aspect.GREEN
		if not green and r.stop_progress - v_front > stop_dist - 1.0:
			_revoke(v)
			return r.stop_progress
		if wp - v_front <= stop_dist:
			var rule := Yield.ONCOMING if green else Yield.NOBODY
			if _box_is_clear(v, INF) and _approaches_are_clear(v, rule):
				_grant(v)
				return INF
		return wp

	var dist := r.stop_progress - v_front
	var aspect: int = _signal[r.approach * 3 + v.turn_type]
	if dist > stop_dist:
		if _signals_off or aspect == TrafficController.Aspect.GREEN:
			return INF
		return r.stop_progress
	if dist < 3.0:
		v.hold_time += dt
		if v.speed < 0.3:
			v.stopped_at_line = true

	var rule := Yield.NOBODY
	if _signals_off:
		pass
	elif aspect == TrafficController.Aspect.GREEN:
		if v.turn_type == TrafficController.TurnType.LEFT and _left_yields[r.approach] != 0:
			rule = Yield.ONCOMING
	elif aspect == TrafficController.Aspect.FLASHING_YELLOW:
		rule = Yield.FIRST_COME
	elif aspect == TrafficController.Aspect.RED and _rtor and v.stopped_at_line and v.turn_type == TrafficController.TurnType.RIGHT:
		rule = Yield.GREEN_TRAFFIC
	else:
		return r.stop_progress

	# Without signals all four approaches mix: going strictly one after the other rules out
	# three vehicles each waiting for the next
	if _box_is_clear(v, INF, rule == Yield.FIRST_COME) and _approaches_are_clear(v, rule):
		_grant(v)
		return INF
	if rule == Yield.ONCOMING:
		var wp := _wait_point(r)
		if wp > r.stop_progress and _room_inside(v) and _box_is_clear(v, wp):
			v.clearance = SimVehicle.Clearance.WAITING_INSIDE
			_box_add(v)
			return wp
	return r.stop_progress

# A second left-turner may pull up inside only if it fits completely past the line.
func _room_inside(v: SimVehicle) -> bool:
	for f: SimVehicle in _lanes_in[v.route.approach * 10 + v.route.lane]:
		if f == v:
			break
		if f.clearance == SimVehicle.Clearance.WAITING_INSIDE:
			if f.rear() - JAM_GAP - v.vehicle_length < v.route.stop_progress - 1.0:
				return false
	return true

# ------------------------------------------------------------------------------
# Time step
# ------------------------------------------------------------------------------
func step_simulation(dt: float, ctrl: TrafficController) -> void:
	if _net == null:
		apply_geometry()
	sim_time += dt
	_signals_off = ctrl.is_roundabout or ctrl.is_grade_separated_only
	_rtor = ctrl.right_on_red and ctrl.mode != TrafficController.SignalMode.ALL_RED
	for a in range(4):
		_left_yields[a] = int(ctrl.is_unprotected_left(a, TrafficController.TurnType.LEFT))
		for t in range(3):
			_signal[a * 3 + t] = ctrl.get_signal_for(a, t)

	prepare_lane_plan(ctrl.mode == TrafficController.SignalMode.FOUR_PHASE and not _signals_off)
	if _warm_i < _warmup.size():
		_warm_conflict_tables()
	_generate_arrivals(dt)
	_insert_arrivals()

	for a in range(4):
		waiting_by_dir[a] = 0
	_det_queue.fill(0)
	_det_lanes.fill(0)
	_det_passed.fill(0)
	delay_rate = 0.0
	stalled_time = 0.0

	for lane_key in range(40):
		var lane: Array = _lanes_in[lane_key]
		if not lane.is_empty():
			_step_lane(lane, dt)
	for key in _lanes_out:
		var lane: Array = _lanes_out[key]
		var lead: SimVehicle = null
		for v: SimVehicle in lane:
			var interaction := 0.0
			if lead != null:
				interaction = _interaction(v, lead.rear() - lead.route.total_length + v.route.total_length - v.front(), lead.speed)
			_move(v, v.v_des, interaction, dt)
			lead = v

	_retire(dt)
	for a in range(4):
		delay_rate += float(entry_queue_by_dir[a])

	ctrl.detector_queue = _det_queue
	ctrl.detector_lanes = _det_lanes
	ctrl.detector_passed = _det_passed
	ctrl.left_lane_dedicated[0] = _left_lane[0] | _left_lane[1]
	ctrl.left_lane_dedicated[1] = _left_lane[2] | _left_lane[3]

# IDM interaction term (s*/s)^2 for a gap to something moving at lead_speed.
static func _interaction(v: SimVehicle, gap: float, lead_speed: float) -> float:
	var s_star := JAM_GAP + maxf(0.0, v.speed * v.time_headway + v.speed * (v.speed - lead_speed) * v.idm_brake_term)
	var q := s_star / maxf(0.1, gap)
	return q * q

func _step_lane(lane: Array, dt: float) -> void:
	var first: SimVehicle = lane[0]
	var stage := 0 if first.approach_idx < 2 else 2
	var main_q := 0
	var left_q := 0
	for i in range(lane.size()):
		var v: SimVehicle = lane[i]
		var r := v.route
		var v_front := v.progress + v.half_len
		var target := minf(v.v_des, r.limit_at(v.progress))
		var interaction := 0.0

		# Vehicle ahead in the same lane, until the paths split
		var j := i - 1
		while j >= 0:
			var u: SimVehicle = lane[j]
			var u_rear := u.progress - u.half_len
			if u.route == r or u_rear < r.stop_progress or u_rear < r.diverge_from(u.route):
				interaction = _interaction(v, u_rear - v_front, u.speed)
				break
			j -= 1

		if not r.free_flow:
			if v.clearance == SimVehicle.Clearance.GRANTED and v_front < r.stop_progress and not _signals_off \
					and _signal[r.approach * 3 + v.turn_type] == TrafficController.Aspect.YELLOW \
					and r.stop_progress - v_front > v.speed * v.speed / (2.0 * COMMIT_DECEL) + 0.5:
				_revoke(v) # the light changed while it can still stop
			if v.clearance != SimVehicle.Clearance.GRANTED:
				var hold := _negotiate(v, dt)
				if v.clearance == SimVehicle.Clearance.GRANTED:
					# Counts for the main stage, and for the left stage if it could have used that
					_det_passed[stage] += 1
					if v.turn_type == TrafficController.TurnType.LEFT:
						_det_passed[stage + 1] += 1
				if hold < INF:
					interaction = maxf(interaction, _interaction(v, hold - v_front + JAM_GAP - STOP_LINE_GAP, 0.0))
				if v.clearance == SimVehicle.Clearance.NONE:
					var to_line := r.stop_progress - v_front
					if to_line < TrafficController.DETECTOR_RANGE and (v.speed < 5.0 or to_line < v.speed * 3.0):
						# Loop detector: queued or about to arrive
						if v.turn_type == TrafficController.TurnType.LEFT:
							left_q += 1
						else:
							main_q += 1
					if not _signals_off and _signal[r.approach * 3 + v.turn_type] == TrafficController.Aspect.FLASHING_YELLOW and to_line < 14.0:
						target = minf(target, 5.5)
			if v.clearance != SimVehicle.Clearance.NONE:
				interaction = maxf(interaction, _junction_interaction(v))
		elif v_front > r.exit_progress:
			interaction = maxf(interaction, _exit_interaction(v))
		_move(v, target, interaction, dt)

	if left_q > 0 and _left_lane[first.approach_idx] != 0:
		_det_queue[stage + 1] = maxi(_det_queue[stage + 1], left_q)
		_det_lanes[stage + 1] += 1
	else:
		main_q += left_q # shared lane: part of the through queue
	if main_q > 0:
		_det_queue[stage] = maxi(_det_queue[stage], main_q)
		_det_lanes[stage] += 1

# Conflicts for a vehicle that is inside the junction. Right of way was granted so that paths
# do not meet; this corrects for anyone who turned out slower than predicted.
func _junction_interaction(v: SimVehicle) -> float:
	var r := v.route
	var v_front := v.progress + v.half_len
	var v_rear := v.progress - v.half_len
	var worst := _exit_interaction(v) if v.clearance == SimVehicle.Clearance.GRANTED else 0.0
	for group in _conflicts_of(r):
		var zones: Array = group[0]
		for f: SimVehicle in group[1]:
			var fr := f.route
			var f_front := f.progress + f.half_len
			var f_rear := f.progress - f.half_len
			for z: SimRoute.Zone in zones:
				if v_rear > z.a1 or f_rear > z.b1:
					continue
				var inside := f_front > z.b0
				if z.type == SimRoute.ZoneType.SHARE:
					var ahead := (f.progress - z.b_ref) - (v.progress - z.a_ref)
					if (ahead > 0.0 or (ahead == 0.0 and f.seq < v.seq)) and (inside or f.clearance == SimVehicle.Clearance.GRANTED):
						# The gap only has to be there once the lanes meet
						worst = maxf(worst, _interaction(v, maxf(ahead - f.half_len - v.half_len, z.a0 - v_front), f.speed))
				elif v_front < z.a0:
					var yields := inside
					# Earlier right of way counts, unless its holder is stuck further from the spot than we are
					var stuck := f.speed < 0.3 and z.b0 - f_front > z.a0 - v_front + 2.0
					if not inside and not stuck and f.clearance == SimVehicle.Clearance.GRANTED and f.seq < v.seq:
						var v_out := r.eta(v_rear, z.a1, v.speed, v.v_des, v.max_accel)
						yields = v_out + 0.3 > fr.eta(f_front, z.b0, f.speed, f.v_des, f.max_accel)
					if yields:
						worst = maxf(worst, _interaction(v, z.a0 - v_front + JAM_GAP * 0.5, 0.0))
	return worst

func _exit_interaction(v: SimVehicle) -> float:
	var out: Variant = _lanes_out.get(v.route.exit_key)
	if out == null or (out as Array).is_empty():
		return 0.0
	var u: SimVehicle = out[out.size() - 1]
	return _interaction(v, u.rear() - u.route.total_length + v.route.total_length - v.front(), u.speed)

func _move(v: SimVehicle, target: float, interaction: float, dt: float) -> void:
	var ratio := v.speed / maxf(0.1, target)
	var ratio2 := ratio * ratio
	var a := clampf(v.max_accel * (1.0 - ratio2 * ratio2 - interaction), -MAX_BRAKE, v.max_accel)
	if interaction < 1.0:
		a = maxf(a, -v.comfort_decel) # merely above the desired speed: ease off, no hard braking

	if v.speed < 0.1 and a > 0.0 and v.react_timer < v.reaction_delay:
		v.react_timer += dt
		a = 0.0
	elif v.speed >= 0.1:
		v.react_timer = 0.0
	a = minf(a, maxf(0.0, v.accel) + JERK_UP * dt)
	v.accel = a

	v.prev_progress = v.progress
	var next_speed := v.speed + a * dt
	if next_speed <= 0.0:
		if a < 0.0:
			v.progress += v.speed * v.speed / (-2.0 * a)
		v.speed = 0.0
		v.accel = 0.0
	else:
		v.progress += (v.speed + next_speed) * 0.5 * dt
		v.speed = next_speed

	v.braking = a < -0.7 or v.speed < 0.3
	delay_rate += 1.0 - minf(1.0, v.speed / maxf(0.1, target))
	v.is_waiting = v.speed < 0.6 and v.progress < v.route.exit_progress
	if v.is_waiting:
		v.wait_time += dt
		v.had_stop = true
		waiting_by_dir[v.approach_idx] += 1

# Hand vehicles over to the exit lane once they have left the junction; remove finished ones.
func _retire(dt: float) -> void:
	for i in range(_box.size() - 1, -1, -1):
		var v := _box[i]
		if v.speed < 0.1 and v.clearance == SimVehicle.Clearance.GRANTED:
			v.hold_time += dt
			stalled_time = maxf(stalled_time, v.hold_time)
		else:
			v.hold_time = 0.0
		if v.progress - v.half_len > v.route.exit_progress:
			_box_remove(v)
	for lane_key in range(40):
		var lane: Array = _lanes_in[lane_key]
		var i := 0
		while i < lane.size():
			var v: SimVehicle = lane[i]
			if v.progress - v.half_len > v.route.exit_progress:
				lane.remove_at(i)
				_enter_exit_lane(v)
			elif v.clearance == SimVehicle.Clearance.NONE and not v.route.free_flow:
				break # nobody behind the first waiting vehicle can have left
			else:
				i += 1
	for key in _lanes_out:
		var lane: Array = _lanes_out[key]
		while not lane.is_empty() and (lane[0] as SimVehicle).progress >= (lane[0] as SimVehicle).route.total_length:
			_finish(lane.pop_front())

func _enter_exit_lane(v: SimVehicle) -> void:
	var key := v.route.exit_key
	if not _lanes_out.has(key):
		_lanes_out[key] = []
	var lane: Array = _lanes_out[key]
	var remaining := v.route.total_length - v.progress
	var at := lane.size()
	while at > 0 and (lane[at - 1] as SimVehicle).route.total_length - (lane[at - 1] as SimVehicle).progress > remaining:
		at -= 1
	lane.insert(at, v)

func _finish(v: SimVehicle) -> void:
	v.finished = true
	active_vehicles.erase(v)
	_ambulances.erase(v)
	var y := v.route.pos[v.route.pos.size() / 2].y
	var travel := sim_time - v.arrival_time
	vehicle_passed.emit({
		"wait": v.wait_time,
		"delay": maxf(0.0, travel - v.route.free_flow_time(v.v_des)),
		"approach": v.approach_idx,
		"turn": v.turn_type,
		"stopped": v.had_stop,
		"speed_kmh": clampf(v.route.total_length / maxf(0.1, travel) * 3.6, 0.0, 120.0),
		"level": 1 if y > 2.5 else (-1 if y < -2.5 else 0)
	})
