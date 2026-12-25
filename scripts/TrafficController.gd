extends Node3D
class_name TrafficController

# Signal operation modes
enum SignalMode {
	TWO_PHASE,        # N-S Green / E-W Green (standard)
	FOUR_PHASE,       # Protected Left Turn phases
	SMART_ADAPTIVE,   # AI/Queue-aware adaptive green extension & early switching
	FLASHING_YELLOW,  # Uncontrolled flashing yellow caution
	ALL_RED           # Emergency all-red stop (gridlock/queue test)
}

enum TurnType { STRAIGHT, LEFT, RIGHT }
enum Aspect { RED, YELLOW, GREEN, FLASHING_YELLOW }

# A cycle is a list of stages; every stage runs green -> yellow -> all-red, and
# phase_index = stage * 3 + step.
enum Stage { NS_MAIN, NS_LEFT, EW_MAIN, EW_LEFT }
const STEP_GREEN := 0
const STEP_YELLOW := 1
const STEP_CLEAR := 2

# Smart adaptive control. A green lasts long enough to clear the queue it found, but ends early
# once the lanes stop flowing (queue gone, or blocked by a waiting left-turner). The next stage
# is the one that will move the most traffic per second, clearance time included.
const SMART_MIN_GREEN: float = 5.0
const SMART_MIN_LEFT: float = 3.5
const SMART_MAX_GREEN: float = 60.0
const SMART_HEADWAY: float = 1.9       # green time per queued vehicle (s)
const SMART_LANE_FLOW: float = 0.52    # veh/s one queued lane discharges
const SMART_FLOW_TAU: float = 3.0      # smoothing of the measured flow (s)
const SMART_MIN_FLOW: float = 0.4      # below this share of the possible flow the green ends
const SMART_URGENCY: float = 60.0      # red time that doubles the weight of a waiting stage (s)
const SMART_LEFT_CALL: int = 3         # shorter left queues are served by gaps...
const SMART_LEFT_PATIENCE: float = 45.0 # ...unless they have waited this long (s)
const DETECTOR_RANGE: float = 110.0    # m before the stop line

var mode: SignalMode = SignalMode.TWO_PHASE
var ns_green_duration: float = 14.0
var ew_green_duration: float = 14.0
var left_green_duration: float = 7.0
var yellow_duration: float = 3.0
var all_red_duration: float = 1.0
var right_on_red: bool = true      # right turn on red after a full stop

var phase_index: int = 0
var phase_timer: float = 0.0
var phase_elapsed: float = 0.0
var flash_timer: float = 0.0
var flash_on: bool = true

# Detector inputs, refreshed every step by the spawner and indexed by Stage: longest queue in
# one lane, number of lanes with a queue, and vehicles that got away during the last step.
var detector_queue: PackedInt32Array = PackedInt32Array([0, 0, 0, 0])
var detector_lanes: PackedInt32Array = PackedInt32Array([0, 0, 0, 0])
var detector_passed: PackedInt32Array = PackedInt32Array([0, 0, 0, 0])
var left_lane_dedicated: PackedByteArray = PackedByteArray([0, 0]) # per axis (NS, EW)
var _smart_flow: float = 0.0
var _smart_target: float = SMART_MIN_GREEN
var _red_time: PackedFloat32Array = PackedFloat32Array([0.0, 0.0, 0.0, 0.0])

var _smart_ns_wait: int = 0
var _smart_ew_wait: int = 0
var _emergency_approach: int = -1 # -1 = none, 0..3 = approaching ambulance
var is_roundabout: bool = false
var is_grade_separated_only: bool = false
var grade_sep_label_key: String = "ph_underpass_free"

var lights: Array[TrafficLight] = []
var _shown: PackedInt32Array = PackedInt32Array()

func _ready() -> void:
	_create_lights()
	_reset_phase()

func _create_lights() -> void:
	for child in get_children():
		child.queue_free()
	lights.clear()
	_shown.clear()
	var names := ["TL_North", "TL_South", "TL_East", "TL_West"]
	for n in names:
		var tl := TrafficLight.new()
		tl.name = n
		add_child(tl)
		lights.append(tl)
	reposition_lights(7.0, 7.0)

func set_roundabout_mode(enabled: bool) -> void:
	is_roundabout = enabled
	visible = not (is_roundabout or is_grade_separated_only)

func set_grade_separated_only(enabled: bool, label_key: String = "ph_underpass_free") -> void:
	is_grade_separated_only = enabled
	grade_sep_label_key = label_key
	visible = not (is_roundabout or is_grade_separated_only)

func reposition_lights(ns_half: float, ew_half: float, ns_arm_override: float = -1.0, ew_arm_override: float = -1.0) -> void:
	if lights.size() < 4:
		return
	var off_x := ns_half + 1.5
	var off_z := ew_half + 1.5
	var ns_reach := ns_arm_override if ns_arm_override > 0.0 else ns_half
	var ew_reach := ew_arm_override if ew_arm_override > 0.0 else ew_half
	lights[0].position = Vector3(-off_x, 0, off_z)
	lights[0].rotation_degrees = Vector3(0, 0, 0)
	lights[0].set_arm_reach(ns_reach)

	lights[1].position = Vector3(off_x, 0, -off_z)
	lights[1].rotation_degrees = Vector3(0, 180, 0)
	lights[1].set_arm_reach(ns_reach)

	lights[2].position = Vector3(-off_x, 0, -off_z)
	lights[2].rotation_degrees = Vector3(0, -90, 0)
	lights[2].set_arm_reach(ew_reach)

	lights[3].position = Vector3(off_x, 0, off_z)
	lights[3].rotation_degrees = Vector3(0, 90, 0)
	lights[3].set_arm_reach(ew_reach)

func set_mode(new_mode: SignalMode) -> void:
	if mode == new_mode:
		return
	mode = new_mode
	_reset_phase()

func restart() -> void:
	flash_timer = 0.0
	flash_on = true
	_emergency_approach = -1
	_reset_phase()

func _reset_phase() -> void:
	phase_index = 0
	phase_elapsed = 0.0
	_smart_flow = 0.0
	_red_time.fill(0.0)
	phase_timer = _get_phase_duration(phase_index)
	_update_light_visuals()

func _stages() -> Array[int]:
	if mode == SignalMode.FOUR_PHASE or mode == SignalMode.SMART_ADAPTIVE:
		return [Stage.NS_MAIN, Stage.NS_LEFT, Stage.EW_MAIN, Stage.EW_LEFT]
	return [Stage.NS_MAIN, Stage.EW_MAIN]

func current_stage() -> int:
	return _stages()[phase_index / 3]

func _phase_count() -> int:
	return _stages().size() * 3

func force_next_phase() -> void:
	if mode == SignalMode.FLASHING_YELLOW or mode == SignalMode.ALL_RED:
		return
	_advance()

func set_live_inputs(dir_wait_counts: Array[int], emergency_approach: int) -> void:
	if dir_wait_counts.size() >= 4:
		_smart_ns_wait = dir_wait_counts[0] + dir_wait_counts[1]
		_smart_ew_wait = dir_wait_counts[2] + dir_wait_counts[3]
	if _emergency_approach != emergency_approach:
		_emergency_approach = emergency_approach
		_update_light_visuals()

func is_emergency_active() -> bool:
	return _emergency_approach >= 0

func step_simulation(delta: float) -> void:
	if is_roundabout or is_grade_separated_only:
		return
	if _emergency_approach >= 0:
		_step_emergency_preemption(delta)
		return
	if mode == SignalMode.ALL_RED:
		_update_light_visuals()
		return
	if mode == SignalMode.FLASHING_YELLOW:
		flash_timer += delta
		if flash_timer >= 0.6:
			flash_timer = 0.0
			flash_on = not flash_on
			_update_light_visuals()
		return

	phase_elapsed += delta
	phase_timer -= delta
	if mode == SignalMode.SMART_ADAPTIVE:
		_update_smart_measurements(delta)
	if mode == SignalMode.SMART_ADAPTIVE and phase_index % 3 == STEP_GREEN:
		_step_smart_green()
	elif phase_timer <= 0.0:
		_advance()

func _advance() -> void:
	phase_index = (phase_index + 1) % _phase_count()
	if mode == SignalMode.SMART_ADAPTIVE and phase_index % 3 == STEP_GREEN:
		phase_index = _next_smart_stage(phase_index / 3) * 3
		_smart_flow = float(detector_lanes[phase_index / 3]) * SMART_LANE_FLOW
		_smart_target = minf(SMART_MAX_GREEN, 2.0 + float(detector_queue[phase_index / 3]) * SMART_HEADWAY)
	phase_elapsed = 0.0
	phase_timer = _get_phase_duration(phase_index)
	_update_light_visuals()

func _has_smart_demand(stage: int) -> bool:
	if stage == Stage.NS_MAIN or stage == Stage.EW_MAIN:
		return detector_queue[stage] > 0
	if left_lane_dedicated[0 if stage == Stage.NS_LEFT else 1] == 0:
		return false # lefts share a lane with through traffic, which would block an arrow
	return detector_queue[stage] > SMART_LEFT_CALL or _red_time[stage] > SMART_LEFT_PATIENCE

# Flow the stage would deliver, averaged over the time lost to switch to it. Grows with the
# time it has been waiting so that a single car is not left at red forever.
func _smart_gain(stage: int) -> float:
	if not _has_smart_demand(stage):
		return 0.0
	var serve := float(detector_queue[stage]) / SMART_LANE_FLOW
	var lost := yellow_duration + all_red_duration + 1.5
	return float(detector_lanes[stage]) * SMART_LANE_FLOW * serve / (serve + lost) * (1.0 + _red_time[stage] / SMART_URGENCY)

func _next_smart_stage(from: int) -> int:
	var best := -1
	var best_gain := 0.0
	for i in range(4):
		var s := (from + i) % 4
		var gain := _smart_gain(s)
		if gain > best_gain:
			best = s
			best_gain = gain
	if best >= 0:
		return best
	return Stage.NS_MAIN if from == Stage.NS_MAIN or from == Stage.EW_LEFT else Stage.EW_MAIN

func _step_smart_green() -> void:
	var stage := phase_index / 3
	var min_green := SMART_MIN_LEFT if (stage == Stage.NS_LEFT or stage == Stage.EW_LEFT) else SMART_MIN_GREEN
	phase_timer = maxf(0.0, maxf(min_green, _smart_target) - phase_elapsed)
	if phase_elapsed < min_green:
		return
	var possible := float(maxi(1, detector_lanes[stage])) * SMART_LANE_FLOW
	if phase_elapsed < _smart_target and _smart_flow >= SMART_MIN_FLOW * possible:
		return
	for s in range(4):
		if s != stage and _has_smart_demand(s):
			_advance()
			return

func _update_smart_measurements(delta: float) -> void:
	var stage := phase_index / 3
	for s in range(4):
		_red_time[s] = 0.0 if s == stage or detector_queue[s] == 0 else _red_time[s] + delta
	var keep := exp(-delta / SMART_FLOW_TAU)
	_smart_flow = _smart_flow * keep + float(detector_passed[stage]) * (1.0 - keep) / delta

func _step_emergency_preemption(delta: float) -> void:
	if mode == SignalMode.FLASHING_YELLOW or mode == SignalMode.ALL_RED:
		_update_light_visuals()
		return
	var want := Stage.NS_MAIN if _emergency_approach < 2 else Stage.EW_MAIN
	var target_green := _stages().find(want) * 3
	if phase_index == target_green:
		phase_timer = 1.0 # hold green until the ambulance has cleared
		phase_elapsed += delta
		return
	if phase_index % 3 == STEP_GREEN:
		phase_index += 1
		phase_elapsed = 0.0
		phase_timer = yellow_duration
		_update_light_visuals()
		return
	phase_timer -= delta
	if phase_timer <= 0.0:
		if phase_index % 3 == STEP_YELLOW:
			phase_index += 1
			phase_timer = all_red_duration
		else:
			phase_index = target_green
			phase_timer = 1.0
		phase_elapsed = 0.0
		_update_light_visuals()

func _get_phase_duration(idx: int) -> float:
	match idx % 3:
		STEP_YELLOW: return yellow_duration
		STEP_CLEAR: return all_red_duration
	if mode == SignalMode.SMART_ADAPTIVE:
		return SMART_MIN_GREEN
	match _stages()[idx / 3]:
		Stage.NS_MAIN: return ns_green_duration
		Stage.EW_MAIN: return ew_green_duration
	return left_green_duration

func get_signal_for(approach_idx: int, turn_type: int) -> Aspect:
	var is_ns := approach_idx < 2
	if mode == SignalMode.ALL_RED or mode == SignalMode.FLASHING_YELLOW:
		if _emergency_approach >= 0:
			return Aspect.GREEN if is_ns == (_emergency_approach < 2) else Aspect.RED
		return Aspect.RED if mode == SignalMode.ALL_RED else Aspect.FLASHING_YELLOW

	var step := phase_index % 3
	if step == STEP_CLEAR:
		return Aspect.RED
	var stage := current_stage()
	var served := false
	if stage == Stage.NS_LEFT or stage == Stage.EW_LEFT:
		served = turn_type == TurnType.LEFT and is_ns == (stage == Stage.NS_LEFT)
	elif is_ns == (stage == Stage.NS_MAIN):
		served = turn_type != TurnType.LEFT or lefts_yield_on_main()
	if not served:
		return Aspect.RED
	return Aspect.GREEN if step == STEP_GREEN else Aspect.YELLOW

# Lefts run with the through movement and wait for gaps, except in the 4-phase plan. During
# preemption the axis is opened completely so a left-turner cannot trap the ambulance.
func lefts_yield_on_main() -> bool:
	return mode != SignalMode.FOUR_PHASE or _emergency_approach >= 0

func is_unprotected_left(approach_idx: int, turn_type: int) -> bool:
	if turn_type != TurnType.LEFT or get_signal_for(approach_idx, turn_type) != Aspect.GREEN:
		return false
	if mode == SignalMode.ALL_RED or mode == SignalMode.FLASHING_YELLOW:
		return true
	var stage := current_stage()
	return stage == Stage.NS_MAIN or stage == Stage.EW_MAIN

func get_phase_label() -> String:
	if is_roundabout:
		if _emergency_approach >= 0:
			return Lang.t("ph_roundabout_ems")
		return Lang.t("ph_roundabout")
	if is_grade_separated_only:
		return Lang.t(grade_sep_label_key)

	if _emergency_approach >= 0:
		var dir_str := Lang.t("axis_ns") if (_emergency_approach == 0 or _emergency_approach == 1) else Lang.t("axis_ew")
		return Lang.t("ph_emerg") % dir_str

	match mode:
		SignalMode.ALL_RED:
			return Lang.t("ph_all_red")
		SignalMode.FLASHING_YELLOW:
			return Lang.t("ph_flash")
		SignalMode.SMART_ADAPTIVE:
			if phase_index % 3 == STEP_CLEAR:
				return Lang.t("ph_clear")
			match phase_index:
				0: return Lang.t("ph_ai_ns_g") % [_smart_ns_wait, _smart_ew_wait]
				1: return Lang.t("ph_ai_ns_y")
				3: return Lang.t("ph_ai_ns_lt")
				6: return Lang.t("ph_ai_ew_g") % [_smart_ns_wait, _smart_ew_wait]
				7: return Lang.t("ph_ai_ew_y")
				9: return Lang.t("ph_ai_ew_lt")
				4: return Lang.t("ph_ns_lt_y")
				10: return Lang.t("ph_ew_lt_y")
		SignalMode.TWO_PHASE:
			match phase_index:
				0: return Lang.t("ph_ns_g")
				1: return Lang.t("ph_ns_y")
				2: return Lang.t("ph_clear")
				3: return Lang.t("ph_ew_g")
				4: return Lang.t("ph_ew_y")
				5: return Lang.t("ph_clear")
		SignalMode.FOUR_PHASE:
			match phase_index:
				0: return Lang.t("ph_ns_st_g")
				1: return Lang.t("ph_ns_st_y")
				2: return Lang.t("ph_clear")
				3: return Lang.t("ph_ns_lt_g")
				4: return Lang.t("ph_ns_lt_y")
				5: return Lang.t("ph_clear")
				6: return Lang.t("ph_ew_st_g")
				7: return Lang.t("ph_ew_st_y")
				8: return Lang.t("ph_clear")
				9: return Lang.t("ph_ew_lt_g")
				10: return Lang.t("ph_ew_lt_y")
				11: return Lang.t("ph_clear")
	return "-"

func get_time_remaining() -> float:
	if is_roundabout or is_grade_separated_only or _emergency_approach >= 0 or mode == SignalMode.ALL_RED or mode == SignalMode.FLASHING_YELLOW:
		return 0.0
	return max(0.0, phase_timer)

func _update_light_visuals() -> void:
	if lights.size() < 4:
		return
	if _shown.size() != 4:
		_shown = PackedInt32Array([-1, -1, -1, -1])
	for i in range(4):
		var main_asp := get_signal_for(i, TurnType.STRAIGHT)
		var left_asp := get_signal_for(i, TurnType.LEFT)
		var main_col := TrafficLight.SignalColor.RED
		if main_asp == Aspect.FLASHING_YELLOW:
			main_col = TrafficLight.SignalColor.YELLOW if flash_on else TrafficLight.SignalColor.OFF
		elif main_asp == Aspect.GREEN:
			main_col = TrafficLight.SignalColor.GREEN
		elif main_asp == Aspect.YELLOW or left_asp == Aspect.YELLOW:
			main_col = TrafficLight.SignalColor.YELLOW
		var left_on := (_emergency_approach < 0 and left_asp == Aspect.GREEN)
		var state := int(main_col) * 2 + int(left_on)
		if _shown[i] != state:
			_shown[i] = state
			lights[i].set_display(main_col, left_on)

# Webster's minimum-delay cycle for fixed-time control. y_* are flow ratios (critical lane flow
# / saturation flow) per stage; max_cycle keeps the cycle short enough for left-turners that
# only get away at the end of green.
# Returns the greens for N-S, E-W and protected left.
func webster_greens(y_ns: float, y_ew: float, y_left: float, max_cycle: float) -> Array[float]:
	var with_left := (mode == SignalMode.FOUR_PHASE)
	var stage_cnt := 4 if with_left else 2
	var lost := float(stage_cnt) * (yellow_duration + all_red_duration)
	var y_sum := y_ns + y_ew + 2.0 * y_left
	var cycle := (1.5 * lost + 5.0) / maxf(0.08, 1.0 - y_sum)
	var enough := lost / maxf(0.08, 1.0 - y_sum / 0.92) # shortest cycle that still serves the demand
	cycle = clampf(maxf(minf(cycle, max_cycle), enough), lost + float(stage_cnt) * 6.0, 120.0)
	var green := cycle - lost
	var norm := maxf(0.01, y_sum)
	return [
		clampf(snappedf(green * y_ns / norm, 0.5), 6.0, 90.0),
		clampf(snappedf(green * y_ew / norm, 0.5), 6.0, 90.0),
		clampf(snappedf(green * y_left / norm, 0.5), 5.0, 40.0) if with_left else left_green_duration
	]

func set_greens(greens: Array[float]) -> void:
	ns_green_duration = greens[0]
	ew_green_duration = greens[1]
	left_green_duration = greens[2]
	_reset_phase()
