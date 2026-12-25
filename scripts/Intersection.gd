extends Node3D
class_name IntersectionMain

@onready var road_builder: RoadBuilder = $RoadBuilder
@onready var traffic_ctrl: TrafficController = $TrafficController
@onready var spawner: VehicleSpawner = $VehicleSpawner
@onready var orbit_camera: OrbitCamera = $OrbitCamera
@onready var ui_ctrl: Control = $UILayer/UIController

var intersection_type: RoadBuilder.IntersectionType = RoadBuilder.IntersectionType.SIGNALIZED
var paused: bool = false
var sim_speed: float = 1.0
var actual_speed: float = 1.0      # what the device really achieves
var auto_quality: bool = true

const MAX_SNAPSHOTS: int = 8
const FRAME_BUDGET_USEC: int = 14000 # simulation time allowed per frame before slowing down

var stats: SimStats = SimStats.new()
var experiment: ExperimentRunner = null
var snapshots: Array[Dictionary] = []
var csv_log: Array[Dictionary] = []        # 1Hz time-series log (max 3600s)

var _renderer: VehicleRenderer
var _accum: float = 0.0
var _sample_accum: float = 0.0

# Render-scale control
const MIN_RENDER_SCALE: float = 0.55
const RENDER_SCALE_STEP: float = 0.15
var _quality_time: float = 0.0
var _quality_frames: int = 0
var _quality_good: int = 0         # consecutive checks with headroom
var _quality_before: float = 0.0   # frame time before the step under evaluation
var _quality_raised: bool = false
var _quality_floor: float = MIN_RENDER_SCALE
var _quality_ceiling: float = 1.0
var _scale_before_experiment: float = 1.0

signal metrics_sampled(waiting_cnt: float, throughput_pm: float)
signal run_restarted()
signal experiment_progress(fraction: float, label: String)
signal experiment_finished()

func _ready() -> void:
	_renderer = VehicleRenderer.new()
	add_child(_renderer)
	spawner.vehicle_passed.connect(stats.record_pass)
	apply_preset("normal")
	ui_ctrl.bind_simulation(self)

func _process(delta: float) -> void:
	_adapt_render_scale(delta)
	if experiment != null:
		_run_experiment()
	elif not paused:
		_run_live(delta)
	_renderer.draw(spawner.active_vehicles, clampf(_accum / VehicleSpawner.STEP, 0.0, 1.0), spawner.sim_time + _accum)

func _run_live(delta: float) -> void:
	_accum += minf(delta, 0.25) * sim_speed
	var started := Time.get_ticks_usec()
	var done := 0.0
	while _accum >= VehicleSpawner.STEP:
		_accum -= VehicleSpawner.STEP
		done += VehicleSpawner.STEP
		advance(VehicleSpawner.STEP)
		if Time.get_ticks_usec() - started > FRAME_BUDGET_USEC:
			_accum = minf(_accum, VehicleSpawner.STEP * 0.999)
			break
	actual_speed = lerpf(actual_speed, done / maxf(0.001, delta), minf(1.0, delta * 1.5))
	road_builder.update_congestion(congestion_levels())

# 0 = free, 1 = queuing, 2 = congested, from the average queue per lane of each approach
func congestion_levels() -> Array[int]:
	var out: Array[int] = [0, 0, 0, 0]
	for a in range(4):
		var lanes := spawner.ns_lanes if a < 2 else spawner.ew_lanes
		var per_lane := float(spawner.waiting_by_dir[a] + spawner.entry_queue_by_dir[a]) / float(lanes)
		out[a] = 2 if per_lane >= 5.0 else (1 if per_lane >= 2.0 else 0)
	return out

# One fixed simulation step, shared by the live view and the tests.
func advance(dt: float) -> void:
	step_model(dt, spawner, traffic_ctrl, stats)
	_sample_accum += dt
	if _sample_accum >= 1.0:
		_sample_accum -= 1.0
		_log_sample()

static func step_model(dt: float, spawn: VehicleSpawner, ctrl: TrafficController, st: SimStats) -> void:
	ctrl.set_live_inputs(spawn.waiting_by_dir, spawn.get_active_emergency_approach())
	ctrl.step_simulation(dt)
	spawn.step_simulation(dt, ctrl)
	st.step(dt, spawn)

func _log_sample() -> void:
	var m := get_metrics()
	metrics_sampled.emit(float(m["waiting"]), float(m["throughput"]))
	csv_log.append(m)
	if csv_log.size() > 3600:
		csv_log.pop_front()

func set_auto_quality(enabled: bool) -> void:
	auto_quality = enabled
	_reset_quality_limits()
	if not enabled:
		get_tree().root.scaling_3d_scale = 1.0

func _reset_quality_limits() -> void:
	_quality_floor = MIN_RENDER_SCALE
	_quality_ceiling = 1.0
	_quality_before = 0.0
	_quality_time = 0.0
	_quality_frames = 0

# Lower the 3D resolution (never the UI) while the device cannot keep up, and restore it once
# there is headroom again. A step that does not make frames faster is undone: the device is
# then limited by something else, such as a 30 fps power-saving cap.
func _adapt_render_scale(delta: float) -> void:
	if not auto_quality or experiment != null:
		return
	_quality_time += minf(delta, 0.5) # a hidden browser tab delivers one huge delta
	_quality_frames += 1
	if _quality_time < 2.0:
		return
	var frame := _quality_time / float(_quality_frames)
	_quality_time = 0.0
	_quality_frames = 0
	var win := get_tree().root
	var scale_now := win.scaling_3d_scale
	if _quality_before > 0.0:
		if frame > _quality_before * 0.92:
			scale_now += RENDER_SCALE_STEP
			_quality_floor = scale_now
		_quality_before = 0.0
	elif frame > 1.0 / 34.0 and scale_now - RENDER_SCALE_STEP > _quality_floor - 0.01:
		if _quality_raised:
			_quality_ceiling = scale_now - RENDER_SCALE_STEP # the last step up was too much
		_quality_before = frame
		_quality_raised = false
		scale_now -= RENDER_SCALE_STEP
	elif frame < 1.0 / 52.0 and scale_now + RENDER_SCALE_STEP < _quality_ceiling + 0.01:
		_quality_good += 1
		if _quality_good >= 5:
			_quality_good = 0
			_quality_raised = true
			scale_now += RENDER_SCALE_STEP
	else:
		_quality_good = 0
	if scale_now != win.scaling_3d_scale:
		win.scaling_3d_scale = scale_now

# ------------------------------------------------------------------------------
# Configuration
# ------------------------------------------------------------------------------
func capture_config() -> Dictionary:
	return {
		"type": intersection_type,
		"ns_lanes": spawner.ns_lanes,
		"ew_lanes": spawner.ew_lanes,
		"lane_enabled": spawner.lane_enabled.duplicate(),
		"approach_enabled": spawner.approach_enabled.duplicate(),
		"rate": spawner.global_traffic_rate,
		"volumes": spawner.volumes.duplicate(),
		"left": spawner.left_turn_ratio,
		"right": spawner.right_turn_ratio,
		"seed": spawner.random_seed,
		"mode": traffic_ctrl.mode,
		"ns_green": traffic_ctrl.ns_green_duration,
		"ew_green": traffic_ctrl.ew_green_duration,
		"left_green": traffic_ctrl.left_green_duration,
		"yellow": traffic_ctrl.yellow_duration,
		"rtor": traffic_ctrl.right_on_red
	}

static func apply_config(cfg: Dictionary, spawn: VehicleSpawner, ctrl: TrafficController) -> void:
	spawn.intersection_type = cfg["type"]
	spawn.ns_lanes = cfg["ns_lanes"]
	spawn.ew_lanes = cfg["ew_lanes"]
	spawn.lane_enabled.assign(cfg["lane_enabled"])
	spawn.approach_enabled.assign(cfg["approach_enabled"])
	spawn.global_traffic_rate = cfg["rate"]
	spawn.volumes.assign(cfg["volumes"])
	spawn.left_turn_ratio = cfg["left"]
	spawn.right_turn_ratio = cfg["right"]
	spawn.random_seed = cfg["seed"]
	ctrl.ns_green_duration = cfg["ns_green"]
	ctrl.ew_green_duration = cfg["ew_green"]
	ctrl.left_green_duration = cfg["left_green"]
	ctrl.yellow_duration = cfg["yellow"]
	ctrl.right_on_red = cfg["rtor"]
	spawn.apply_geometry()
	ctrl.set_roundabout_mode(int(cfg["type"]) == RoadBuilder.IntersectionType.ROUNDABOUT)
	var net := RouteNetwork.obtain(cfg["type"], cfg["ns_lanes"], cfg["ew_lanes"])
	var label: String = {
		RoadBuilder.IntersectionType.OVERPASS: "ph_overpass_free",
		RoadBuilder.IntersectionType.TRI_LEVEL: "ph_tri_level_free"
	}.get(int(cfg["type"]), "ph_underpass_free")
	ctrl.set_grade_separated_only(not net.can_turn(0), label)
	ctrl.set_mode(cfg["mode"])

func is_signalized() -> bool:
	return not traffic_ctrl.is_roundabout and not traffic_ctrl.is_grade_separated_only \
		and traffic_ctrl.mode != TrafficController.SignalMode.FLASHING_YELLOW

# Restart demand, signals and measurements from the seed.
func restart_run() -> void:
	spawner.restart()
	traffic_ctrl.restart()
	stats.reset(spawner)
	csv_log.clear()
	_accum = 0.0
	_sample_accum = 0.0
	run_restarted.emit()

func _rebuild_world(restart: bool = true) -> void:
	apply_config(capture_config(), spawner, traffic_ctrl)
	_reset_quality_limits() # another scene, another load
	var light_ns_half := spawner.ns_lanes * RoadBuilder.LANE_WIDTH
	var light_ew_half := spawner.ew_lanes * RoadBuilder.LANE_WIDTH
	var ns_arm := -1.0
	var ew_arm := -1.0
	if intersection_type == RoadBuilder.IntersectionType.UNDERPASS or intersection_type == RoadBuilder.IntersectionType.OVERPASS:
		var lay := RoadBuilder.get_underpass_layout(spawner.ns_lanes, spawner.ew_lanes)
		light_ns_half = float(lay["total_ns_half"])
		if intersection_type == RoadBuilder.IntersectionType.OVERPASS and float(lay["surf_w"]) > 0.1:
			ns_arm = float(lay["surf_w"]) * 0.7
	elif intersection_type == RoadBuilder.IntersectionType.TRI_LEVEL:
		var lay := RoadBuilder.get_tri_level_layout(spawner.ns_lanes, spawner.ew_lanes)
		light_ns_half = float(lay["total_ns_half"])
		light_ew_half = float(lay["total_ew_half"])
		if float(lay["ns_surf_w"]) > 0.1:
			ns_arm = float(lay["ns_surf_w"]) * 0.7
		if float(lay["ew_surf_w"]) > 0.1:
			ew_arm = float(lay["ew_surf_w"]) * 0.7
	road_builder.rebuild(
		spawner.ns_lanes,
		spawner.ew_lanes,
		spawner.lane_enabled,
		spawner.approach_enabled,
		intersection_type
	)
	traffic_ctrl.reposition_lights(light_ns_half, light_ew_half, ns_arm, ew_arm)
	if restart:
		restart_run()

func set_intersection_type(new_type: RoadBuilder.IntersectionType) -> void:
	if intersection_type == new_type:
		return
	intersection_type = new_type
	_rebuild_world()

func set_ns_lanes(count: int) -> void:
	var c := clampi(count, 1, 10)
	if spawner.ns_lanes != c:
		spawner.ns_lanes = c
		_rebuild_world()

func set_ew_lanes(count: int) -> void:
	var c := clampi(count, 1, 10)
	if spawner.ew_lanes != c:
		spawner.ew_lanes = c
		_rebuild_world()

func set_lane_enabled(lane_idx: int, enabled: bool) -> void:
	if lane_idx >= 0 and lane_idx < spawner.lane_enabled.size():
		spawner.lane_enabled[lane_idx] = enabled
		spawner.apply_closures()
		_rebuild_world(false)

func set_approach_enabled(approach_idx: int, enabled: bool) -> void:
	if approach_idx >= 0 and approach_idx < spawner.approach_enabled.size():
		spawner.approach_enabled[approach_idx] = enabled
		spawner.apply_closures()
		_rebuild_world(false)

func set_random_seed(value: int) -> void:
	if spawner.random_seed != value:
		spawner.random_seed = value
		restart_run()

func set_time_of_day(mode: RoadBuilder.TimeOfDay) -> void:
	road_builder.set_time_of_day(mode)

func set_congestion_overlay(enabled: bool) -> void:
	road_builder.congestion_overlay_enabled = enabled
	road_builder.update_congestion(congestion_levels())

func dispatch_ambulance() -> void:
	spawner.spawn_ambulance(-1)

func _reset_open_lanes() -> void:
	for i in range(spawner.lane_enabled.size()):
		spawner.lane_enabled[i] = true

# type, lanes (NS, EW), demand per approach N/S/E/W (veh/h), left / right share, signal mode
const PRESETS: Dictionary = {
	"normal":       [RoadBuilder.IntersectionType.SIGNALIZED, 2, 2, [700, 700, 700, 700], 0.20, 0.20, TrafficController.SignalMode.TWO_PHASE],
	"rush_hour":    [RoadBuilder.IntersectionType.SIGNALIZED, 4, 2, [2100, 1900, 500, 500], 0.16, 0.18, TrafficController.SignalMode.SMART_ADAPTIVE],
	"left_jam":     [RoadBuilder.IntersectionType.SIGNALIZED, 3, 3, [1000, 1000, 900, 900], 0.42, 0.14, TrafficController.SignalMode.FOUR_PHASE],
	"construction": [RoadBuilder.IntersectionType.SIGNALIZED, 3, 2, [1000, 950, 600, 600], 0.16, 0.22, TrafficController.SignalMode.SMART_ADAPTIVE],
	"roundabout":   [RoadBuilder.IntersectionType.ROUNDABOUT, 2, 2, [550, 550, 550, 550], 0.26, 0.24, TrafficController.SignalMode.TWO_PHASE],
	"underpass":    [RoadBuilder.IntersectionType.UNDERPASS, 4, 2, [2400, 2400, 600, 600], 0.16, 0.18, TrafficController.SignalMode.SMART_ADAPTIVE],
	"overpass":     [RoadBuilder.IntersectionType.OVERPASS, 4, 2, [2400, 2400, 600, 600], 0.16, 0.18, TrafficController.SignalMode.SMART_ADAPTIVE],
	"tri_level":    [RoadBuilder.IntersectionType.TRI_LEVEL, 4, 4, [2400, 2400, 2400, 2400], 0.16, 0.18, TrafficController.SignalMode.SMART_ADAPTIVE],
	"mega10":       [RoadBuilder.IntersectionType.SIGNALIZED, 10, 6, [4200, 4200, 2200, 2200], 0.20, 0.18, TrafficController.SignalMode.SMART_ADAPTIVE]
}

func apply_preset(preset_id: String) -> void:
	if not PRESETS.has(preset_id):
		return
	var p: Array = PRESETS[preset_id]
	_reset_open_lanes()
	if preset_id == "construction":
		spawner.lane_enabled[0] = false
	intersection_type = p[0]
	spawner.ns_lanes = p[1]
	spawner.ew_lanes = p[2]
	spawner.volumes.assign(p[3])
	spawner.left_turn_ratio = p[4]
	spawner.right_turn_ratio = p[5]
	spawner.global_traffic_rate = 1.0
	spawner.approach_enabled = [true, true, true, true]
	traffic_ctrl.mode = p[6]
	_rebuild_world()
	if is_signalized() and traffic_ctrl.mode != TrafficController.SignalMode.SMART_ADAPTIVE:
		optimize_signal_timing()
	if intersection_type != RoadBuilder.IntersectionType.SIGNALIZED:
		orbit_camera.set_preset_iso()
	elif spawner.ns_lanes >= 8:
		orbit_camera.set_preset_wide()

func reset_simulation() -> void:
	restart_run()

# Set fixed green times for the current demand with Webster's formula.
func optimize_signal_timing() -> void:
	tune_signal(spawner, traffic_ctrl)

static func tune_signal(spawn: VehicleSpawner, ctrl: TrafficController) -> void:
	ctrl.set_greens(best_greens(spawn, ctrl))

static func best_greens(spawn: VehicleSpawner, ctrl: TrafficController) -> Array[float]:
	var protected_left := ctrl.mode == TrafficController.SignalMode.FOUR_PHASE
	var net := RouteNetwork.obtain(spawn.intersection_type, spawn.ns_lanes, spawn.ew_lanes)
	spawn.prepare_lane_plan(protected_left)
	var main: Array[float] = [0.0, 0.0] # critical flow ratio per axis
	var left_ratio := 0.0
	var max_cycle := 120.0
	for a in range(4):
		var vph := spawn.demand_vph(a)
		var left := vph * spawn.left_turn_ratio
		var right := vph * spawn.right_turn_ratio
		var thru := maxf(0.0, vph - left - right)
		var main_lanes := spawn.lanes_for_turn(a, TrafficController.TurnType.STRAIGHT).size()
		if net.express_lanes(a) > 0:
			thru = 0.0 # on the bridge or in the tunnel
			main_lanes = spawn.lanes_for_turn(a, TrafficController.TurnType.RIGHT).size()
		var left_per_lane := left / float(maxi(1, spawn.lanes_for_turn(a, TrafficController.TurnType.LEFT).size()))
		var main_flow := thru + right * 1.2
		if protected_left:
			left_ratio = maxf(left_ratio, left_per_lane * 1.05 / SATURATION_FLOW)
		else:
			if not spawn.has_left_lane(a):
				main_flow += left * PERMISSIVE_LEFT_WEIGHT
			if left_per_lane > 0.0:
				# About two left-turners per cycle clear as the light changes
				max_cycle = minf(max_cycle, 7200.0 / left_per_lane)
		var axis := 0 if a < 2 else 1
		main[axis] = maxf(main[axis], main_flow / float(maxi(1, main_lanes)) / SATURATION_FLOW)
	return ctrl.webster_greens(main[0], main[1], left_ratio, max_cycle)

const SATURATION_FLOW: float = 1850.0      # veh/h per lane, see tests/sim_check.gd
const PERMISSIVE_LEFT_WEIGHT: float = 2.0  # a left-turner waiting for gaps, in through vehicles

# ------------------------------------------------------------------------------
# Experiments: run configurations as fast as the device allows, off screen
# ------------------------------------------------------------------------------
func start_quick_run() -> void:
	_start_experiment([{"label": get_config_short_label(), "config": capture_config()}])

# The current setup against the alternatives, all with the same demand and the same drivers.
func start_strategy_comparison() -> void:
	var base := capture_config()
	var jobs: Array[Dictionary] = [{"label": describe_config(base), "config": base}]
	var at_grade: bool = not base["type"] in [RoadBuilder.IntersectionType.UNDERPASS, RoadBuilder.IntersectionType.OVERPASS, RoadBuilder.IntersectionType.TRI_LEVEL]
	var alt := base.duplicate(true)
	if at_grade or traffic_ctrl.is_grade_separated_only:
		alt["type"] = RoadBuilder.IntersectionType.SIGNALIZED
	for mode: int in [TrafficController.SignalMode.TWO_PHASE, TrafficController.SignalMode.FOUR_PHASE, TrafficController.SignalMode.SMART_ADAPTIVE]:
		var cfg := alt.duplicate(true)
		cfg["mode"] = mode
		cfg["tune"] = mode != TrafficController.SignalMode.SMART_ADAPTIVE
		var same: bool = cfg["type"] == base["type"] and mode == int(base["mode"])
		if same and (not cfg["tune"] or best_greens(spawner, traffic_ctrl) == [base["ns_green"], base["ew_green"], base["left_green"]]):
			jobs[0]["label"] = describe_config(cfg) # already the best this mode can do
		else:
			jobs.append({"label": describe_config(cfg), "config": cfg})
	if at_grade and int(base["type"]) != RoadBuilder.IntersectionType.ROUNDABOUT:
		alt["type"] = RoadBuilder.IntersectionType.ROUNDABOUT
		jobs.append({"label": describe_config(alt), "config": alt})
	_start_experiment(jobs)

func _start_experiment(jobs: Array[Dictionary]) -> void:
	if experiment == null:
		experiment = ExperimentRunner.new(jobs)
		# The scene is frozen behind a dark overlay: spend the time on the experiment instead
		_scale_before_experiment = get_tree().root.scaling_3d_scale
		get_tree().root.scaling_3d_scale = 0.3
		experiment_progress.emit(0.0, str(jobs[0]["label"]))

func cancel_experiment() -> void:
	if experiment != null:
		experiment.dispose()
		experiment = null
		get_tree().root.scaling_3d_scale = _scale_before_experiment
		experiment_finished.emit()

func _run_experiment() -> void:
	experiment.advance(60000)
	for result in experiment.take_results():
		_add_snapshot(result)
	if experiment.is_done():
		cancel_experiment()
	else:
		experiment_progress.emit(experiment.progress(), experiment.current_label())

func _add_snapshot(snap: Dictionary) -> void:
	snapshots.append(snap)
	if snapshots.size() > MAX_SNAPSHOTS:
		snapshots.remove_at(0)

static func get_los_color(grade: String) -> Color:
	match grade:
		"A": return Color(0.16, 0.88, 0.48)
		"B": return Color(0.48, 0.90, 0.30)
		"C": return Color(0.96, 0.84, 0.22)
		"D": return Color(0.98, 0.60, 0.16)
		"E": return Color(0.96, 0.36, 0.20)
		_:   return Color(0.94, 0.18, 0.24)

func get_config_short_label() -> String:
	return describe_config(capture_config())

static func describe_config(cfg: Dictionary) -> String:
	var type: int = cfg["type"]
	var names := {
		RoadBuilder.IntersectionType.SIGNALIZED: "type_signal",
		RoadBuilder.IntersectionType.ROUNDABOUT: "type_roundabout",
		RoadBuilder.IntersectionType.UNDERPASS: "type_underpass",
		RoadBuilder.IntersectionType.OVERPASS: "type_overpass",
		RoadBuilder.IntersectionType.TRI_LEVEL: "preset_tri_level"
	}
	var tag := ""
	if type != RoadBuilder.IntersectionType.ROUNDABOUT and RouteNetwork.obtain(type, cfg["ns_lanes"], cfg["ew_lanes"]).can_turn(0):
		tag = {
			TrafficController.SignalMode.TWO_PHASE: "·2P",
			TrafficController.SignalMode.FOUR_PHASE: "·4P",
			TrafficController.SignalMode.SMART_ADAPTIVE: "·AI",
			TrafficController.SignalMode.FLASHING_YELLOW: "·FL",
			TrafficController.SignalMode.ALL_RED: "·AR"
		}.get(int(cfg["mode"]), "")
		if cfg.get("tune", false):
			tag += " " + Lang.t("tuned_tag")
	return "%s %d×%d%s" % [Lang.t(names[type]), cfg["ns_lanes"], cfg["ew_lanes"], tag]

func save_snapshot() -> void:
	var m := get_metrics()
	m["label"] = get_config_short_label()
	m["source"] = "live"
	_add_snapshot(m)

func clear_snapshots() -> void:
	snapshots.clear()

func export_csv_text() -> String:
	var cfg := capture_config()
	var lines := PackedStringArray()
	lines.append("# 3D Intersection Traffic Simulator Report")
	lines.append("# Config: %s" % get_config_short_label())
	lines.append("# Demand N/S/E/W (veh/h): %s" % " / ".join([0, 1, 2, 3].map(func(a: int) -> String: return "%.0f" % spawner.demand_vph(a))))
	lines.append("# Left %.0f%% Right %.0f%% | Seed %d | Step %.2f s" % [float(cfg["left"]) * 100.0, float(cfg["right"]) * 100.0, int(cfg["seed"]), VehicleSpawner.STEP])
	lines.append("# Greens NS/EW/Left %.1f/%.1f/%.1f s | Yellow %.1f s | Right on red: %s" % [float(cfg["ns_green"]), float(cfg["ew_green"]), float(cfg["left_green"]), float(cfg["yellow"]), "yes" if cfg["rtor"] else "no"])
	if not snapshots.is_empty():
		lines.append("")
		lines.append("# Scenario comparison")
		lines.append("run,config,source,throughput_pm,avg_control_delay_s,delay_sd_s,p95_delay_s,los,nonstop_pct,avg_speed_kmh,max_entry_queue")
		for i in range(snapshots.size()):
			var s: Dictionary = snapshots[i]
			lines.append("%d,\"%s\",%s,%.1f,%.2f,%.2f,%.2f,%s,%.1f,%.1f,%d" % [
				i + 1, str(s["label"]).replace("\"", "'"), s["source"],
				s["throughput"], s["avg_delay"], float(s.get("delay_sd", 0.0)), s["p95_delay"],
				s["los"], s["nonstop_pct"], s["avg_speed_kmh"], s["max_entry_queue"]
			])
	lines.append("")
	lines.append("# Time series (1 Hz, rolling %.0f s window)" % stats.window)
	lines.append("time_s,arrivals_pm,throughput_pm,active,waiting,entry_queue,avg_control_delay_s,p95_delay_s,los,nonstop_pct,avg_speed_kmh,wait_N,wait_S,wait_E,wait_W")
	for m in csv_log:
		var dw: Array = m["dir_waits"]
		lines.append("%.0f,%.1f,%.1f,%d,%d,%d,%.2f,%.2f,%s,%.1f,%.1f,%d,%d,%d,%d" % [
			m["t"], m["arrival_rate"], m["throughput"], m["active"], m["waiting"], m["entry_queue"],
			m["avg_delay"], m["p95_delay"], m["los"], m["nonstop_pct"], m["avg_speed_kmh"],
			dw[0], dw[1], dw[2], dw[3]
		])
	return "\n".join(lines) + "\n"

func download_csv_report() -> void:
	var csv := "\uFEFF" + export_csv_text() # byte order mark: Excel needs it to read UTF-8
	if OS.has_feature("web"):
		var b64 := Marshalls.utf8_to_base64(csv)
		var js := """
		(function(){
			const bin = atob('%s');
			const bytes = new Uint8Array(bin.length);
			for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
			const blob = new Blob([bytes], {type: 'text/csv;charset=utf-8;'});
			const url = URL.createObjectURL(blob);
			const a = document.createElement('a');
			a.href = url;
			a.download = 'traffic_sim_report.csv';
			document.body.appendChild(a);
			a.click();
			document.body.removeChild(a);
			setTimeout(() => URL.revokeObjectURL(url), 1000);
		})();
		""" % b64
		JavaScriptBridge.eval(js)
	else:
		var f := FileAccess.open("user://traffic_sim_report.csv", FileAccess.WRITE)
		if f != null:
			f.store_string(csv)
			f.close()

func get_metrics() -> Dictionary:
	var m := stats.summary(spawner, is_signalized())
	var waits := spawner.waiting_by_dir
	var outside := spawner.entry_queue_by_dir
	m["t"] = stats.time
	m["active"] = spawner.active_vehicles.size()
	m["dir_waits"] = waits.duplicate()
	m["waiting"] = waits[0] + waits[1] + waits[2] + waits[3]
	m["entry_queue"] = outside[0] + outside[1] + outside[2] + outside[3]
	# Estimated idling CO2 (~1.95 kg/h per idling passenger vehicle)
	m["idle_co2_kgh"] = float(int(m["waiting"]) + int(m["entry_queue"])) * 1.95
	m["phase"] = traffic_ctrl.get_phase_label()
	m["phase_time"] = traffic_ctrl.get_time_remaining()
	m["emergency"] = traffic_ctrl.is_emergency_active()
	return m
