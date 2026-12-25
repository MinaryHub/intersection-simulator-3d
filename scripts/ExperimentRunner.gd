extends RefCounted
class_name ExperimentRunner

# Runs scenario configurations without drawing them, in time slices so the page stays
# responsive. Every job is repeated with several seeds after a warm-up; all jobs use the
# same seeds, so differences come from the configuration rather than from luck.

const WARMUP: float = 90.0
const MEASURE: float = 480.0
const REPLICATIONS: int = 3

var _jobs: Array[Dictionary] = []
var _job: int = 0
var _rep: int = 0
var _time: float = 0.0
var _measuring: bool = false
var _rep_results: Array[Dictionary] = []
var _results: Array[Dictionary] = []

var _spawner: VehicleSpawner = VehicleSpawner.new()
var _ctrl: TrafficController = TrafficController.new() # off-tree: never builds its lights
var _stats: SimStats = SimStats.new()

func _init(jobs: Array[Dictionary]) -> void:
	_jobs = jobs
	_stats.window = INF
	_spawner.vehicle_passed.connect(_stats.record_pass)
	_begin_replication()

func is_done() -> bool:
	return _job >= _jobs.size()

func current_label() -> String:
	return "" if is_done() else str(_jobs[_job]["label"])

func progress() -> float:
	var per_rep := WARMUP + MEASURE
	return (float(_job * REPLICATIONS + _rep) + _time / per_rep) / float(_jobs.size() * REPLICATIONS)

func take_results() -> Array[Dictionary]:
	var out := _results
	_results = []
	return out

func dispose() -> void:
	_spawner.free()
	_ctrl.free()
	_jobs.clear()

func _begin_replication() -> void:
	var cfg: Dictionary = _jobs[_job]["config"].duplicate(true)
	cfg["seed"] = int(cfg["seed"]) + _rep
	IntersectionMain.apply_config(cfg, _spawner, _ctrl)
	_spawner.apply_closures()
	if cfg.get("tune", false):
		IntersectionMain.tune_signal(_spawner, _ctrl)
	_spawner.restart()
	_ctrl.restart()
	_stats.reset(_spawner)
	_time = 0.0
	_measuring = false

func advance(budget_usec: int) -> void:
	var started := Time.get_ticks_usec()
	while not is_done() and Time.get_ticks_usec() - started < budget_usec:
		IntersectionMain.step_model(VehicleSpawner.STEP, _spawner, _ctrl, _stats)
		_time += VehicleSpawner.STEP
		if not _measuring and _time >= WARMUP:
			_measuring = true
			_stats.reset(_spawner)
		elif _time >= WARMUP + MEASURE:
			_finish_replication()

func _finish_replication() -> void:
	var signalized := not _ctrl.is_roundabout and not _ctrl.is_grade_separated_only \
		and _ctrl.mode != TrafficController.SignalMode.FLASHING_YELLOW
	_rep_results.append(_stats.summary(_spawner, signalized))
	_rep += 1
	if _rep >= REPLICATIONS:
		_results.append(_average(_rep_results, str(_jobs[_job]["label"]), signalized))
		_rep_results.clear()
		_rep = 0
		_job += 1
	if not is_done():
		_begin_replication()

static func _average(reps: Array[Dictionary], label: String, signalized: bool) -> Dictionary:
	var out := {"label": label, "source": "experiment"}
	var n := float(reps.size())
	for key in ["throughput", "arrival_rate", "avg_delay", "p95_delay", "max_delay", "avg_speed_kmh", "nonstop_pct"]:
		var sum := 0.0
		for r in reps:
			sum += float(r[key])
		out[key] = sum / n
	var variance := 0.0
	var worst_queue := 0
	for r in reps:
		variance += pow(float(r["avg_delay"]) - float(out["avg_delay"]), 2.0) / maxf(1.0, n - 1.0)
		worst_queue = maxi(worst_queue, int(r["max_entry_queue"]))
	out["delay_sd"] = sqrt(variance)
	out["max_entry_queue"] = worst_queue
	out["los"] = SimStats.level_of_service(float(out["avg_delay"]), signalized)
	return out
