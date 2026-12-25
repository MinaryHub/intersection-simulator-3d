extends SceneTree
# Headless validation and benchmark of the traffic core.
#   godot --headless --path . -s tests/sim_check.gd                      every check
#   godot --headless --path . -s tests/sim_check.gd -- presets mega10    one preset
#   godot --headless --path . -s tests/sim_check.gd -- properties        determinism, saturation flow ...
#   godot --headless --path . -s tests/sim_check.gd -- fuzz count=40     random junctions and demand
#   options: seconds=300 seed=1 scale=1.0 (demand multiplier); fuzz also takes mode=0..3 (signal mode)
# Exit code 1 if a check fails.

const GRIDLOCK_AFTER := 60.0 # s standing still inside the junction; overloaded 6-10 lane rings reach 40

var _failed := 0

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	var opt := {"seconds": 300.0, "seed": 1.0, "scale": 1.0}
	var words: Array[String] = []
	for a in args:
		if "=" in a:
			opt[a.get_slice("=", 0)] = float(a.get_slice("=", 1))
		else:
			words.append(a)
	if words.is_empty() or words[0] == "presets":
		var names: Array = words.slice(1) if words.size() > 1 else IntersectionMain.PRESETS.keys()
		for p in names:
			_check_preset(p, opt)
	if words.is_empty() or words[0] == "properties":
		_check_determinism()
		_check_saturation_flow()
		_check_free_flow_delay()
		_check_overload_is_reported()
		_check_webster()
		_check_preemption()
	if not words.is_empty() and words[0] == "fuzz":
		_fuzz(opt)
	print("FAILED: %d" % _failed if _failed > 0 else "ALL CHECKS PASSED")
	quit(1 if _failed > 0 else 0)

func _expect(ok: bool, what: String) -> void:
	if not ok:
		_failed += 1
	print("    %s %s" % ["ok  " if ok else "FAIL", what])

# ------------------------------------------------------------------------------
class Run extends RefCounted:
	var spawner := VehicleSpawner.new()
	var ctrl := TrafficController.new()
	var stats := SimStats.new()

	func _init(preset: String, seed_value: int, overrides: Dictionary = {}) -> void:
		var p: Array = IntersectionMain.PRESETS[preset]
		var lanes: Array[bool] = []
		for i in range(10):
			lanes.append(not (preset == "construction" and i == 0))
		var cfg := {
			"type": p[0], "ns_lanes": p[1], "ew_lanes": p[2], "lane_enabled": lanes,
			"approach_enabled": [true, true, true, true], "rate": 1.0, "volumes": p[3],
			"left": p[4], "right": p[5], "seed": seed_value, "mode": p[6],
			"ns_green": 14.0, "ew_green": 14.0, "left_green": 7.0, "yellow": 3.0, "rtor": true
		}
		cfg.merge(overrides, true)
		stats.window = INF
		spawner.vehicle_passed.connect(stats.record_pass)
		IntersectionMain.apply_config(cfg, spawner, ctrl)
		if cfg.get("tune", true) and int(cfg["mode"]) != TrafficController.SignalMode.SMART_ADAPTIVE:
			IntersectionMain.tune_signal(spawner, ctrl)
		spawner.restart()
		ctrl.restart()
		stats.reset(spawner)

	func step() -> void:
		IntersectionMain.step_model(VehicleSpawner.STEP, spawner, ctrl, stats)

	func run(seconds: float) -> void:
		for i in range(int(seconds / VehicleSpawner.STEP)):
			step()

	func signalized() -> bool:
		return not ctrl.is_roundabout and not ctrl.is_grade_separated_only

	func summary() -> Dictionary:
		return stats.summary(spawner, signalized())

	func free_all() -> void:
		spawner.free()
		ctrl.free()

# Body outline as drawn: both axles on the path.
static func outline(v: SimVehicle, shrink: float) -> PackedVector2Array:
	var axle := v.vehicle_length * 0.3
	var a := v.route.sample(v.progress - axle)
	var b := v.route.sample(v.progress + axle)
	var f := Vector2(b.x - a.x, b.z - a.z).normalized()
	var r := Vector2(-f.y, f.x)
	var c := Vector2(a.x + b.x, a.z + b.z) * 0.5 + r * v.lateral_offset
	var hl := v.half_len - shrink
	var hw: float = SimVehicle.WIDTH[v.kind] * 0.5 - shrink
	return PackedVector2Array([c + f * hl + r * hw, c + f * hl - r * hw, c - f * hl - r * hw, c - f * hl + r * hw])

static func find_overlaps(vehicles: Array[SimVehicle], found: Dictionary, verbose: bool = false) -> void:
	for i in range(vehicles.size()):
		var u := vehicles[i]
		var pu := u.route.sample(u.progress)
		for j in range(i + 1, vehicles.size()):
			var w := vehicles[j]
			var pw := w.route.sample(w.progress)
			if absf(pu.y - pw.y) > 1.8 or pu.distance_squared_to(pw) > 45.0:
				continue
			if not Geometry2D.intersect_polygons(outline(u, 0.15), outline(w, 0.15)).is_empty():
				var key := [u.get_instance_id(), w.get_instance_id()]
				if verbose and not found.has(key):
					for v: SimVehicle in [u, w]:
						print("      overlap: app %d lane %d turn %d kind %d s=%.1f stop=%.1f exit=%.1f v=%.1f clr=%d seq=%d" % [v.approach_idx, v.lane_idx, v.turn_type, v.kind, v.progress, v.route.stop_progress, v.route.exit_progress, v.speed, v.clearance, v.seq])
				found[key] = true

# Who is standing inside the junction, and which conflicts hold them there.
static func explain_stall(sp: VehicleSpawner) -> void:
	print("      t=%.1f, %d in junction" % [sp.sim_time, sp._box.size()])
	for v in sp._box:
		if v.speed > 0.3:
			continue
		var why := ""
		for f in sp._box:
			if f == v or (f.route.approach == v.route.approach and f.route.lane == v.route.lane):
				if f.progress > v.progress and f.rear() - v.front() < 4.0:
					why += " behind %d;" % f.seq
				continue
			for z: SimRoute.Zone in v.route.zones_with(f.route):
				if v.rear() > z.a1 or f.rear() > z.b1 or z.a0 - v.front() > 8.0:
					continue
				why += " %s %d (clr %d, to its zone %.1f, mine %.1f, v %.1f);" % ["merge" if z.type == SimRoute.ZoneType.SHARE else "cross", f.seq, f.clearance, z.b0 - f.front(), z.a0 - v.front(), f.speed]
		print("      seq %d clr %d app %d lane %d turn %d, %.1f past line, exit in %.1f, still %.1f s:%s" % [
			v.seq, v.clearance, v.approach_idx, v.lane_idx, v.turn_type, v.front() - v.route.stop_progress, v.route.exit_progress - v.progress, v.hold_time, why])

func _check_preset(preset: String, opt: Dictionary) -> void:
	var run := Run.new(preset, int(opt["seed"]), {"rate": float(opt["scale"])})
	var steps := int(float(opt["seconds"]) / VehicleSpawner.STEP)
	var cpu := 0
	var worst := 0
	var veh_steps := 0
	var peak := 0
	var overlaps := {}
	var red_runs := 0
	var fronts := {}
	for s in range(steps):
		var t0 := Time.get_ticks_usec()
		run.step()
		var used := Time.get_ticks_usec() - t0
		cpu += used
		worst = maxi(worst, used)
		var vs := run.spawner.active_vehicles
		veh_steps += vs.size()
		peak = maxi(peak, vs.size())
		if run.signalized():
			for v in vs:
				if v.route.free_flow:
					continue
				var id := v.get_instance_id()
				var front := v.front()
				if front >= v.route.stop_progress and float(fronts.get(id, INF)) < v.route.stop_progress:
					if run.ctrl.get_signal_for(v.approach_idx, v.turn_type) == TrafficController.Aspect.RED and not (v.turn_type == TrafficController.TurnType.RIGHT and v.stopped_at_line):
						red_runs += 1
						if opt.has("verbose"):
							print("      red: t=%.1f app %d lane %d turn %d kind %d v=%.1f a=%.1f clr=%d phase %d elapsed %.1f" % [run.spawner.sim_time, v.approach_idx, v.lane_idx, v.turn_type, v.kind, v.speed, v.accel, v.clearance, run.ctrl.phase_index, run.ctrl.phase_elapsed])
				fronts[id] = front
		if s % 2 == 0:
			find_overlaps(vs, overlaps, opt.has("verbose"))
	var m := run.summary()
	var in_system := run.spawner.active_vehicles.size()
	for q in run.spawner.entry_queue_by_dir:
		in_system += q
	print("%-13s served %4d (%3.0f/min of %3.0f)  N avg %5.1f max %3d  %4.0f us/step (%.1f us/veh, worst %d)  delay %5.1f s LOS %s  P95 %5.1f  outside max %d" % [
		preset, m["passed"], m["throughput"], m["arrival_rate"], float(veh_steps) / steps, peak, float(cpu) / steps, float(cpu) / maxf(1.0, veh_steps), worst, m["avg_delay"], m["los"], m["p95_delay"], m["max_entry_queue"]])
	_expect(overlaps.is_empty(), "no overlapping vehicles (%d)" % overlaps.size())
	_expect(red_runs == 0, "no red-light running (%d)" % red_runs)
	_expect(run.stats.max_stall < 20.0, "no gridlock (longest standstill inside the junction %.1f s)" % run.stats.max_stall)
	_expect(run.spawner.arrived_total == int(m["passed"]) + in_system, "every vehicle accounted for")
	run.free_all()

func _fuzz(opt: Dictionary) -> void:
	var rng := RandomNumberGenerator.new()
	rng.seed = int(opt["seed"])
	for i in range(int(opt.get("count", 40.0))):
		var over := {
			"type": rng.randi_range(0, 4), "ns_lanes": rng.randi_range(1, 10), "ew_lanes": rng.randi_range(1, 10),
			"mode": [0, 1, 2, 3][rng.randi_range(0, 3)], "left": rng.randf_range(0.0, 0.5), "right": rng.randf_range(0.0, 0.4),
			"yellow": 3.0, "rtor": rng.randf() < 0.7, "tune": rng.randf() < 0.5
		}
		if opt.has("mode"):
			over["mode"] = int(opt["mode"])
		if rng.randf() < 0.5:
			over["ns_lanes"] = rng.randi_range(1, 4)
			over["ew_lanes"] = rng.randi_range(1, 4)
		var volumes: Array = []
		for a in range(4):
			volumes.append(rng.randf_range(0.0, 1100.0) * float(over["ns_lanes"] if a < 2 else over["ew_lanes"]))
		over["volumes"] = volumes
		if rng.randf() < 0.3:
			over["lane_enabled"] = range(10).map(func(_l: int) -> bool: return rng.randf() < 0.7)
		var only: float = opt.get("only", -1.0)
		if only >= 0.0 and int(only) != i:
			continue
		var run := Run.new("normal", i + 1, over)
		var overlaps := {}
		for s in range(int(float(opt["seconds"]) / VehicleSpawner.STEP)):
			run.step()
			if s == 900:
				run.spawner.spawn_ambulance()
			if opt.has("verbose") and s % 50 == 0 and run.spawner.stalled_time > 12.0 and run.spawner.stalled_time < 18.0:
				explain_stall(run.spawner)
			if s % 3 == 0:
				find_overlaps(run.spawner.active_vehicles, overlaps, opt.has("verbose"))
		# A jam clears by itself, gridlock does not: if someone is stuck at the end, wait and see
		var extra := 0.0
		while run.spawner.stalled_time > 15.0 and extra < GRIDLOCK_AFTER:
			run.step()
			extra += VehicleSpawner.STEP
		var m := run.summary()
		var text := "#%d type %d %dx%d mode %d L%.2f R%.2f rtor %d vol %s: served %d, delay %.0f s, overlaps %d, stall %.1f s" % [
			i, over["type"], over["ns_lanes"], over["ew_lanes"], over["mode"], over["left"], over["right"], int(over["rtor"]),
			volumes.map(func(v: float) -> int: return int(v)), m["passed"], m["avg_delay"], overlaps.size(), run.stats.max_stall]
		if overlaps.is_empty() and run.stats.max_stall < GRIDLOCK_AFTER:
			if opt.has("list"):
				print("    ok   " + text)
		else:
			_expect(false, text)
		run.free_all()

# ------------------------------------------------------------------------------
func _check_determinism() -> void:
	print("determinism")
	var sums: Array[String] = []
	for seed_value in [7, 7, 8]:
		var r := Run.new("rush_hour", seed_value)
		r.run(240.0)
		var trace := 0.0
		for v in r.spawner.active_vehicles:
			trace += v.progress
		sums.append("%d %.6f %.6f" % [r.summary()["passed"], r.summary()["avg_delay"], trace])
		r.free_all()
	_expect(sums[0] == sums[1], "same seed gives an identical run (%s)" % sums[0])
	_expect(sums[0] != sums[2], "another seed gives another run (%s)" % sums[2])

	# Conflict tables are built on demand and in idle time: neither may show in the results
	var orders: Array[String] = []
	for prepared in [false, true]:
		RouteNetwork._cache.clear()
		var r := Run.new("mega10", 5, {"ns_lanes": 5, "ew_lanes": 4, "mode": TrafficController.SignalMode.FLASHING_YELLOW})
		r.step()
		if prepared:
			var routes := r.spawner._net.routes.duplicate()
			routes.reverse()
			for x: SimRoute in routes:
				for y: SimRoute in routes:
					if x.approach != y.approach or x.lane != y.lane:
						x.zones_with(y)
		else:
			r.spawner._warmup.clear()
		r.run(150.0)
		orders.append("%d %.6f" % [r.summary()["passed"], r.summary()["avg_delay"]])
		r.free_all()
	_expect(orders[0] == orders[1], "independent of when conflict tables are built (%s)" % orders[0])

# Queue discharge at a green light, one straight-only lane.
func _check_saturation_flow() -> void:
	print("saturation flow")
	var r := Run.new("normal", 3, {
		"ns_lanes": 1, "ew_lanes": 1, "volumes": [1700, 0, 300, 0], "left": 0.0, "right": 0.0,
		"ns_green": 40.0, "ew_green": 30.0, "tune": false
	})
	var headways: Array[float] = []
	var lost: Array[float] = []
	var fronts := {}
	var green_since := -1.0
	var count := 0
	var last := 0.0
	for s in range(12000):
		r.step()
		var t := r.spawner.sim_time
		var green := r.ctrl.get_signal_for(0, 0) == TrafficController.Aspect.GREEN
		if green and green_since < 0.0:
			green_since = t
			count = 0
		elif not green:
			green_since = -1.0
		for v in r.spawner.active_vehicles:
			if v.approach_idx != 0:
				continue
			var id := v.get_instance_id()
			var f := v.front()
			if green_since >= 0.0 and f >= v.route.stop_progress and float(fronts.get(id, INF)) < v.route.stop_progress:
				count += 1
				if count > 4 and count <= 10 and v.had_stop:
					headways.append(t - last)
				if count == 4:
					lost.append(t - green_since)
				last = t
			fronts[id] = f
	var mean := 0.0
	for h in headways:
		mean += h / headways.size()
	var first4 := 0.0
	for l in lost:
		first4 += l / lost.size()
	var flow := 3600.0 / mean
	_expect(flow > 1700.0 and flow < 2000.0, "%.0f veh/h per lane (HCM base 1900), headway %.2f s, n=%d" % [flow, mean, headways.size()])
	_expect(first4 - 4.0 * mean > 1.0 and first4 - 4.0 * mean < 3.5, "start-up lost time %.1f s (HCM about 2)" % (first4 - 4.0 * mean))
	r.free_all()

func _check_free_flow_delay() -> void:
	print("free flow")
	var r := Run.new("overpass", 2, {"ns_lanes": 1, "ew_lanes": 1, "volumes": [200, 200, 200, 200]})
	r.run(600.0)
	_expect(float(r.summary()["avg_delay"]) < 1.0, "no signal, light traffic: delay %.2f s" % r.summary()["avg_delay"])
	r.free_all()

# A jammed junction must not be graded by the few vehicles that got out.
func _check_overload_is_reported() -> void:
	print("overload")
	var r := Run.new("normal", 4, {"volumes": [2500, 2500, 2500, 2500], "ns_green": 8.0, "ew_green": 8.0, "tune": false})
	r.run(420.0)
	var m := r.summary()
	_expect(m["los"] == "F", "demand far above capacity is LOS %s (delay %.0f s, %d waiting outside)" % [m["los"], m["avg_delay"], m["max_entry_queue"]])
	r.free_all()

func _check_webster() -> void:
	print("signal timing")
	var volumes := [900, 850, 350, 300]
	var delay: Array[float] = []
	for tune in [false, true]:
		var sum := 0.0
		for seed_value in [1, 2, 3]:
			var r := Run.new("normal", seed_value, {"volumes": volumes, "left": 0.1, "tune": tune, "ns_green": 30.0, "ew_green": 30.0})
			r.run(600.0)
			sum += float(r.summary()["avg_delay"]) / 3.0
			r.free_all()
		delay.append(sum)
	_expect(delay[1] < delay[0], "Webster timing beats an even 30/30 s split: %.1f s vs %.1f s" % [delay[1], delay[0]])

func _check_preemption() -> void:
	print("ambulance preemption")
	for preset in ["normal", "left_jam", "rush_hour", "roundabout"]:
		var r := Run.new(preset, 5)
		r.run(120.0)
		var overlaps := {}
		var red := 0
		r.spawner.spawn_ambulance(2)
		var t := 0.0
		while t < 90.0:
			r.step()
			t += VehicleSpawner.STEP
			find_overlaps(r.spawner.active_vehicles, overlaps)
			if t > 1.0 and r.spawner.get_active_emergency_approach() < 0:
				break
		_expect(t < 60.0 and overlaps.is_empty(), "%s: ambulance through after %.0f s, %d overlaps" % [preset, t, overlaps.size() + red])
		r.free_all()
