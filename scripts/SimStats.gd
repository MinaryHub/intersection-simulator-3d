extends RefCounted
class_name SimStats

# Performance measures for one simulation run.
#
# The level of service uses control delay (actual minus free-flow travel time). Averaging it
# over vehicles that already left would look best exactly when the junction is jammed, so the
# average is taken as all delay accrued during the window - by vehicles still queuing, inside
# or outside the network, too - divided by the vehicles handled in that window.

var window: float = 120.0          # rolling window (s); INF = whole run
var time: float = 0.0
var total_passed: int = 0
var records: Array[Dictionary] = []
var max_queue: Array[int] = [0, 0, 0, 0]
var max_entry_queue: int = 0
var max_stall: float = 0.0

var _delay_total: float = 0.0
var _arrived_base: int = 0
var _marks: Array[Vector3] = []    # 1 Hz: time, delay total, arrivals

func reset(spawner: VehicleSpawner) -> void:
	time = 0.0
	total_passed = 0
	records.clear()
	max_queue = [0, 0, 0, 0]
	max_entry_queue = 0
	max_stall = 0.0
	_delay_total = 0.0
	_arrived_base = spawner.arrived_total
	_marks = [Vector3.ZERO]

func record_pass(info: Dictionary) -> void:
	info["t"] = time
	total_passed += 1
	records.append(info)

func step(dt: float, spawner: VehicleSpawner) -> void:
	time += dt
	_delay_total += spawner.delay_rate * dt
	max_stall = maxf(max_stall, spawner.stalled_time)
	var outside := 0
	for d in range(4):
		max_queue[d] = maxi(max_queue[d], spawner.waiting_by_dir[d] + spawner.entry_queue_by_dir[d])
		outside += spawner.entry_queue_by_dir[d]
	max_entry_queue = maxi(max_entry_queue, outside)
	if time - _marks[_marks.size() - 1].x >= 1.0:
		_marks.append(Vector3(time, _delay_total, float(spawner.arrived_total - _arrived_base)))
		var cutoff := time - window
		while _marks.size() > 2 and _marks[1].x <= cutoff:
			_marks.pop_front()
		var old := 0
		while old < records.size() and float(records[old]["t"]) < cutoff:
			old += 1
		if old > 0:
			records = records.slice(old)

# HCM thresholds: drivers tolerate less delay where there is no signal.
static func level_of_service(delay: float, signalized: bool) -> String:
	var limits: Array[float] = [10.0, 20.0, 35.0, 55.0, 80.0]
	if not signalized:
		limits = [10.0, 15.0, 25.0, 35.0, 50.0]
	for i in range(limits.size()):
		if delay <= limits[i]:
			return ["A", "B", "C", "D", "E"][i]
	return "F"

func summary(spawner: VehicleSpawner, signalized: bool) -> Dictionary:
	var span := maxf(5.0, time - _marks[0].x)
	var arrivals := float(spawner.arrived_total - _arrived_base) - _marks[0].z
	var served := records.size()

	var delays := PackedFloat32Array()
	var speed_sum := 0.0
	var nonstop := 0
	var dir_delay: Array[float] = [0.0, 0.0, 0.0, 0.0]
	var dir_cnt: Array[int] = [0, 0, 0, 0]
	var turn_delay: Array[float] = [0.0, 0.0, 0.0]
	var turn_cnt: Array[int] = [0, 0, 0]
	var levels := {"over": 0, "surf": 0, "under": 0}
	for rec in records:
		var d: float = rec["delay"]
		var app: int = rec["approach"]
		var turn: int = rec["turn"]
		delays.append(d)
		speed_sum += float(rec["speed_kmh"])
		nonstop += 0 if rec["stopped"] else 1
		dir_delay[app] += d
		dir_cnt[app] += 1
		turn_delay[turn] += d
		turn_cnt[turn] += 1
		var lv: int = rec["level"]
		levels["over" if lv > 0 else ("under" if lv < 0 else "surf")] += 1
	for i in range(4):
		dir_delay[i] /= maxf(1.0, float(dir_cnt[i]))
	for i in range(3):
		turn_delay[i] /= maxf(1.0, float(turn_cnt[i]))
	delays.sort()

	var avg_delay := (_delay_total - _marks[0].y) / maxf(1.0, maxf(arrivals, float(served)))
	var n := maxf(1.0, float(served))
	return {
		"passed": total_passed,
		"throughput": float(served) / span * 60.0,
		"arrival_rate": arrivals / span * 60.0,
		"avg_delay": avg_delay,
		"p95_delay": 0.0 if served == 0 else delays[int(float(served - 1) * 0.95)],
		"max_delay": 0.0 if served == 0 else delays[served - 1],
		"los": level_of_service(avg_delay, signalized),
		"avg_speed_kmh": speed_sum / n,
		"nonstop_pct": float(nonstop) / n * 100.0,
		"dir_avg_delay": dir_delay,
		"turn_avg_delay": turn_delay,
		"level_counts": levels,
		"dir_max_queue": max_queue.duplicate(),
		"max_entry_queue": max_entry_queue
	}
