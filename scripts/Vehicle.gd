extends RefCounted
class_name SimVehicle

# Pure simulation state for one vehicle. Drawing is done by VehicleRenderer, so the same
# code runs on screen and in background experiments.

enum VehicleKind { SEDAN, SUV, TRUCK, TAXI, AMBULANCE }

# Right of way: still behind the line, waiting inside the junction for a gap, or cleared through
enum Clearance { NONE, WAITING_INSIDE, GRANTED }

const LENGTH: Array[float] = [4.2, 4.6, 6.4, 4.3, 5.2]
const WIDTH: Array[float] = [1.85, 1.96, 2.15, 1.85, 2.08]

var route: SimRoute
var approach_idx: int = 0
var lane_idx: int = 0
var turn_type: int = 0
var kind: int = VehicleKind.SEDAN
var paint: Color = Color.WHITE
var is_emergency: bool = false

# Driver and vehicle characteristics (IDM parameters)
var vehicle_length: float = 4.2
var half_len: float = 2.1
var v_des: float = 13.0
var max_accel: float = 2.4
var comfort_decel: float = 2.6
var time_headway: float = 1.1
var reaction_delay: float = 0.5
var lateral_offset: float = 0.0
var idm_brake_term: float = 0.2 # 1 / (2 * sqrt(a * b)), precomputed

# Kinematic state; progress is the vehicle centre along its route
var progress: float = 0.0
var prev_progress: float = 0.0
var speed: float = 0.0
var accel: float = 0.0

# Junction negotiation
var clearance: int = Clearance.NONE
var seq: int = 0               # order in which right of way was granted
var hold_time: float = 0.0     # time spent as first vehicle at the line without right of way
var stopped_at_line: bool = false
var react_timer: float = 0.0

# Measurements
var arrival_time: float = 0.0  # when it wanted to enter, including any wait outside the network
var is_waiting: bool = false
var wait_time: float = 0.0
var had_stop: bool = false
var finished: bool = false
var braking: bool = false
var blink_offset: float = 0.0

# Always draws the same number of random values, so two scenarios with the same seed see
# exactly the same drivers whatever the geometry or signal plan.
func setup_driver(rng: RandomNumberGenerator, p_kind: int, p_paint: Color) -> void:
	kind = p_kind
	paint = p_paint
	is_emergency = (kind == VehicleKind.AMBULANCE)
	vehicle_length = LENGTH[kind]
	half_len = vehicle_length * 0.5
	var r_speed := rng.randf()
	var r_accel := rng.randf()
	var r_gap := rng.randf()
	var r_react := rng.randf()
	var r_side := rng.randf()
	time_headway = lerpf(0.85, 1.25, r_gap)
	reaction_delay = lerpf(0.3, 0.9, r_react)
	lateral_offset = lerpf(-0.15, 0.15, r_side)
	blink_offset = r_react * 0.72
	match kind:
		VehicleKind.SEDAN:
			v_des = lerpf(12.0, 14.4, r_speed)
			max_accel = lerpf(2.3, 3.0, r_accel)
		VehicleKind.SUV:
			v_des = lerpf(11.6, 14.0, r_speed)
			max_accel = lerpf(2.2, 2.8, r_accel)
		VehicleKind.TRUCK:
			v_des = lerpf(10.2, 12.0, r_speed)
			max_accel = lerpf(1.4, 1.8, r_accel)
			comfort_decel = 2.2
			lateral_offset *= 0.5
		VehicleKind.TAXI:
			v_des = lerpf(12.6, 14.8, r_speed)
			max_accel = lerpf(2.5, 3.2, r_accel)
			reaction_delay *= 0.8
		VehicleKind.AMBULANCE:
			v_des = 16.8
			max_accel = 3.4
			comfort_decel = 3.4
			time_headway = 0.8
			reaction_delay = 0.2
			lateral_offset = 0.0
	idm_brake_term = 0.5 / sqrt(max_accel * comfort_decel)

func front() -> float:
	return progress + half_len

func rear() -> float:
	return progress - half_len

# -1 left, 1 right, 0 none
func blinker_side() -> int:
	if route.free_flow:
		return 0
	var to_stop := route.stop_progress - progress
	var to_exit := route.exit_progress - progress
	if to_exit < -3.0:
		return 0
	if route.ring_radius > 0.0:
		if turn_type != TrafficController.TurnType.RIGHT and to_exit < 17.0:
			return 1 # signalling the exit
	if turn_type == TrafficController.TurnType.LEFT:
		return -1 if to_stop < 36.0 else 0
	if turn_type == TrafficController.TurnType.RIGHT:
		return 1 if to_stop < 30.0 else 0
	return 0
