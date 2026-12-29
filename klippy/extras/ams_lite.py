# Auxiliary feeder: Happy Hare style sync-feedback controller.
# s in [-1,+1]: s>0 buffer filling (compressing), s<0 draining (taut);
# the rail midpoint is the operating point, primed to at print start.
# A Kalman filter learns the feeder/extruder ratio c; FlowGuard trips
# on accumulated relief effort while pinned at a rail (clog/tangle).
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math

import chelper
import stepper
from extras.force_move import calc_move_time
from kinematics import extruder


ADC_REPORT_TIME = 0.015
ADC_DEBOUNCE_TIME = 0.025
ADC_SAMPLE_TIME = 0.001
ADC_SAMPLE_COUNT = 6
FILAMENT_CHECK_INTERVAL = 1.0
FILAMENT_CHECK_ADC_THRESHOLD = 0.02
ADC_DELTA_NOISE_FLOOR = 0.0002
HOMING_START_DELAY = 0.001
ENDSTOP_SAMPLE_TIME = .000015
ENDSTOP_SAMPLE_COUNT = 4
ENDSTOP_MIN_REST_TIME = 0.001
HOST_STOP_POLL_TIME = 0.020
LARGE_TIME_OFFSET = 99999.9
DRIP_TIME = 0.100
STEPCOMPRESS_FLUSH_TIME = 0.050
DRIP_SEGMENT_TIME = 0.050
BUFFER_TIME_HIGH = 1.0
TRAPQ_HISTORY_KEEP_TIME = 60.0

# Controller defaults
CONTROL_TICK_TIME = 0.05        # controller period (seconds)
SCHEDULE_HORIZON = 0.2         # max feeder schedule lead over print_time (s)
BUFFER_RANGE_MM = 16.0         # total filament travel across the full
                               # buffer stroke (s = -1..+1), in mm
BUFFER_MAXRANGE_MM = 100.0     # absolute buffer travel (calibration)
PRIME_SPEED = 80.0             # buffer priming feed speed (mm/s)
PRIME_CREEP_SPEED = 20.0       # minimum prime feed once past the deadband
PRIME_MARGIN = 15.0            # prime feeds this much faster than extrusion
PRIME_FINISH_BAND = 0.35       # stop priming when s reaches target-band
PRIME_MAX_LENGTH = 300.0       # net progress cap for one priming phase (mm)
PRIME_TIMEOUT = 10.0           # wall-clock cap for one priming phase (s)
KP = 0.5                       # position gain (fraction of range per tau)
KD = 0.02                      # derivative gain (damping)
BUFFER_TAU = 0.5               # feedback correction time constant (s)
BUFFER_FB_LIMIT = 8.0         # max feedback correction rate (mm/s)
DEADBAND_X = 0.06              # no feedback correction inside this band
MAX_FEED_SPEED = 150.0         # feeder speed cap while following (mm/s)
MAX_RETRACT_RATE = 20.0        # feeder retract rate cap while following
CONTROL_ACCEL = 2500.0         # accel for planned follow moves (mm/s^2)
MAX_STEP_LENGTH = 30.0         # max planned move length per append (mm)
MIN_STEP_LENGTH = 0.2          # skip planning below this length (mm)
MIN_BURST_SPEED = 5.0          # floor for planned move speed (mm/s)
MIN_VEXT_FOR_RATIO = 2.0       # below this, don't trust a ratio estimate
LOAD_SETTLE_TIME = 2.0         # wait for the toolhead sensor after
                               # buffer compression during auto-load (s)
IDLE_MOTION_MM = 0.01          # per-tick extruder movement that counts
                               # as motion for idle follow (mm)
QUEUE_DRAIN_TIMEOUT = 20.0     # wall-clock cap for draining the toolhead
                               # queue before taking over the path (s)

# Kalman filter defaults. The gain starts wide because the gear calibration is
# unknown; it converges within ~100mm of extrusion.
KF_Q_X = 0.002                 # position process noise (per mm fed)
KF_Q_C = 1.0e-6                # gain process noise (per mm fed)
KF_R = 0.010                   # measurement noise (normalised units)
KF_G0 = 1.0                    # initial gear gain (actual mm per commanded mm)
KF_P_C0 = 0.050                # initial gain variance (std ~0.22)
C_MIN = 0.85                   # ratio clamp -> gain clamp is 1/C_MAX..1/C_MIN
C_MAX = 1.15

# FlowGuard defaults
FLOWGUARD_MAX_RELIEF = 40.0    # mm of failed relief before tripping
FLOWGUARD_ARM_BAND = 0.55      # arm once |s| falls inside this
FLOWGUARD_EXTREME_X = 0.80     # |s| considered "pinned at an extreme"
FLOWGUARD_VSENSOR_HYST = 0.04  # hysteresis on the discrete state (% of 1.0)
FLOWGUARD_MIN_TRIP_MOTION = 3.0  # ignore trips with less extrusion than this

# Spring rest states, mirroring Happy Hare's buffer_spring_state
SPRING_STATES = {
    'none': None,
    'tension': -1,
    'neutral': 0,
    'compression': 1,
}

# Manual move stop reasons
REASON_LENGTH = "length"
REASON_TOOLHEAD_SENSOR = "toolhead sensor"
REASON_BUFFER_COMPRESSED = "buffer compressed"
REASON_TRAILING_ADC = "trailing adc"
REASON_PREP_SENSOR = "prep sensor"
REASON_LOAD_FAILED = "auto load failed"

# FlowGuard trip types
TRIP_NONE = None
TRIP_CLOG = "clog"
TRIP_TANGLE = "tangle"


class AmsLiteADCSensors:
    def __init__(self, printer, feeder_name, pin):
        self.reactor = printer.get_reactor()
        self.sensors = []
        self.last_sensor = None
        self.last_triggered = None
        self.last_debouncetime = 0.
        self.last_value = 0.
        ppins = printer.lookup_object('pins')
        self.mcu_adc = ppins.setup_pin('adc', pin)
        self.mcu_adc.setup_adc_sample(ADC_SAMPLE_TIME, ADC_SAMPLE_COUNT)
        self.mcu_adc.setup_adc_callback(ADC_REPORT_TIME, self.adc_callback)
        query_adc = printer.lookup_object('query_adc')
        query_adc.register_adc(
            'ams_lite:{}:{}'.format(feeder_name, pin.strip()),
            self.mcu_adc)

    def setup_sensor(self, name, min_value, max_value, callback):
        self.sensors.append((name, min_value, max_value, callback))

    def adc_callback(self, read_time, read_value):
        self.last_value = read_value
        sensor = next((
            index for index, (_name, min_value, max_value, _cb)
            in enumerate(self.sensors)
            if min_value <= read_value <= max_value), None)

        if sensor != self.last_sensor:
            self.last_debouncetime = read_time

        if ((read_time - self.last_debouncetime) >= ADC_DEBOUNCE_TIME
            and self.last_sensor == sensor
            and self.last_triggered != sensor):
            if self.last_triggered is not None:
                self.call_sensor(self.last_triggered, False, read_value)
                self.last_triggered = None
            if sensor is not None:
                self.call_sensor(sensor, True, read_value)
                self.last_triggered = sensor

        self.last_sensor = sensor

    def call_sensor(self, sensor, state, read_value):
        name, _min_value, _max_value, callback = self.sensors[sensor]
        self.reactor.register_async_callback(
            lambda eventtime, cb=callback, n=name, s=state, v=read_value:
            cb(eventtime, n, s, v))


class AmsLiteAnyCompletion:
    def __init__(self, reactor, completions):
        self.reactor = reactor
        self.completion = reactor.completion()
        for completion in completions:
            reactor.register_callback(
                lambda eventtime, c=completion: self._wait_completion(c))

    def _wait_completion(self, completion):
        result = completion.wait()
        if not self.completion.test():
            self.completion.complete(result)
        return self.reactor.NEVER

    def test(self):
        return self.completion.test()

    def wait(self, waketime, waketime_result=None):
        return self.completion.wait(waketime, waketime_result)


class BufferKF:
    """Two state Kalman filter over [position, gear gain].

    Dynamics, for one controller tick:

        fed_mm = commanded feeder travel this tick (mm)
        d_ext  = extruder travel this tick (mm)

        s' = s + K * (g * fed_mm - d_ext)
        g' = g

    where s is the normalised buffer position and g is the gear gain: the
    actual filament mm the feeder delivers per commanded mm. A perfect
    machine has g = 1.

    Why gain and not a ratio: the prediction needs to be linear in whatever
    we are estimating, and it is - g multiplies the *known* commanded
    distance, whereas a ratio would multiply the extruder speed and leave
    the commanded feed as an unmodelled input. Getting this wrong makes g
    unobservable: once the feedback term holds s steady, the innovation
    collapses to zero and the estimate never moves. That is not a tuning
    problem, it is a structural one.

    The required feed ratio is simply 1/g - see the ratio property.
    """

    def __init__(self, g0=KF_G0, q_x=KF_Q_X, q_c=KF_Q_C, r=KF_R,
                 p_c0=KF_P_C0):
        self.x = 0.0
        self.g = g0
        # P = [[p00, p01], [p10, p11]]
        self.p00 = 1.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = p_c0
        self.q_x = q_x
        self.q_c = q_c
        self.r = r

    @property
    def ratio(self):
        """Feeder mm per extruder mm - the number a user thinks in."""
        return 1.0 / self.g if self.g > 1e-9 else 1.0

    def reset(self, g0=None, x0=0.0, p_c0=None):
        if g0 is not None:
            self.g = g0
        self.x = x0
        self.p00 = 1.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = self.p11 if p_c0 is None else p_c0

    def predict(self, d_ext_mm, fed_mm, k_per_mm):
        # dx/dg = k_per_mm * fed_mm
        a01 = k_per_mm * fed_mm
        p00 = self.p00 + a01 * self.p10
        p01 = self.p01 + a01 * self.p11
        p10 = self.p10
        p11 = self.p11
        # P = A P A^T
        self.p00 = p00 + p01 * a01
        self.p01 = p01
        self.p10 = p10 + p11 * a01
        self.p11 = p11
        # process noise: grows with how far the feeder actually moved
        ad = abs(fed_mm)
        self.p00 += self.q_x * ad * max(k_per_mm, 1e-6)
        self.p11 += self.q_c * ad
        self.x += k_per_mm * (self.g * fed_mm - d_ext_mm)

    def update(self, z):
        s = self.p00 + self.r
        if s <= 1e-12:
            return 0.0
        k0 = self.p00 / s
        k1 = self.p10 / s
        innov = z - self.x
        self.x += k0 * innov
        self.g += k1 * innov
        p00, p01, p10, p11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = p00 - k0 * p00
        self.p01 = p01 - k0 * p01
        self.p10 = p10 - k1 * p00
        self.p11 = p11 - k1 * p01
        self.g = max(1.0 / C_MAX, min(1.0 / C_MIN, self.g))
        self.x = max(-1.5, min(1.5, self.x))
        return innov

    def std_ratio(self):
        if self.g <= 1e-9 or self.p11 <= 0.:
            return 9.9
        return (self.p11 ** 0.5) / (self.g * self.g)


class FlowGuard:
    """Happy Hare FlowGuard: relief accumulation per side.

    Both sides hold a pair of accumulators:
        *_motion_mm  extrusion that happened while pinned at that extreme
        *_relief_mm  correction the controller applied trying to un-pin it

    relief is the part that matters. The controller is always trying to bring
    the buffer back to neutral; if it keeps applying correction in the
    relieving direction and the buffer does not move, the accumulated relief
    is the mm of filament that went somewhere it should not have. Past
    flowguard_max_relief that is a real fault, not normal dynamics.

    Sides are mutually exclusive and reset each other, so a normal oscillation
    through neutral never accumulates on either side.
    """

    def __init__(self, max_relief=FLOWGUARD_MAX_RELIEF,
                 extreme_x=FLOWGUARD_EXTREME_X):
        self.max_relief = max_relief
        self.extreme_x = extreme_x
        self.reset()

    def reset(self):
        self.fill_motion_mm = 0.0
        self.fill_relief_mm = 0.0
        self.drain_motion_mm = 0.0
        self.drain_relief_mm = 0.0
        self.trigger = TRIP_NONE
        self.reason = ""
        self.level = 0.0          # UI dial: +1 fill headroom used, -1 drain
        self.max_clog = 0.0
        self.max_tangle = 0.0

    def clear_trigger(self):
        self.trigger = TRIP_NONE
        self.reason = ""

    def update(self, s, d_ext_mm, c_ref, c_cmd):
        """One tick. Returns the trigger string or None."""
        if self.trigger is not None:
            return self.trigger

        # Signed relief effort this tick, in extruder-mm.
        #   c_cmd < c_ref  -> feeding less than tuned -> relieving a FILL
        #   c_cmd > c_ref  -> feeding more than tuned -> relieving a DRAIN
        effort = (c_ref - c_cmd) * d_ext_mm

        if s >= self.extreme_x:
            self.fill_motion_mm += d_ext_mm
            if effort > 0.:
                self.fill_relief_mm += effort
            self.drain_motion_mm = 0.0
            self.drain_relief_mm = 0.0
            used = self.fill_relief_mm / self.max_relief
            self.level = min(1.0, used)
            if self.level > self.max_clog:
                self.max_clog = self.level
            if (self.fill_relief_mm >= self.max_relief
                    and self.fill_motion_mm >= FLOWGUARD_MIN_TRIP_MOTION):
                self.trigger = TRIP_CLOG
                self.reason = (
                    "Compression stuck after %.1f mm motion and %.1f mm "
                    "relief (triggering parameter: flowguard_max_relief)"
                    % (self.fill_motion_mm, self.fill_relief_mm))
        elif s <= -self.extreme_x:
            self.drain_motion_mm += d_ext_mm
            if effort < 0.:
                self.drain_relief_mm += (-effort)
            self.fill_motion_mm = 0.0
            self.fill_relief_mm = 0.0
            used = self.drain_relief_mm / self.max_relief
            self.level = -min(1.0, used)
            if self.level < self.max_tangle:
                self.max_tangle = self.level
            if (self.drain_relief_mm >= self.max_relief
                    and self.drain_motion_mm >= FLOWGUARD_MIN_TRIP_MOTION):
                self.trigger = TRIP_TANGLE
                self.reason = (
                    "Tension stuck after %.1f mm motion and %.1f mm "
                    "relief (triggering parameter: flowguard_max_relief)"
                    % (self.drain_motion_mm, self.drain_relief_mm))
        else:
            self.fill_motion_mm = 0.0
            self.fill_relief_mm = 0.0
            self.drain_motion_mm = 0.0
            self.drain_relief_mm = 0.0
            self.level = 0.0
        return self.trigger

    def status(self):
        return {
            'trigger': self.trigger,
            'reason': self.reason,
            'level': self.level,
            'fill_relief': self.fill_relief_mm,
            'drain_relief': self.drain_relief_mm,
            'max_clog': self.max_clog,
            'max_tangle': self.max_tangle,
            'max_relief': self.max_relief,
        }


class AmsLite:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.name = config.get_name().split(None, 1)[-1]
        self.extruder_name = config.get('extruder')
        self._load_config(config)
        self._init_state()
        self._init_control()
        self._setup_stepper(config)
        self._setup_prep_input(config)
        self._setup_adc_sensor(config)
        self._register_commands()

    # ----------------------------------------------------------------
    # Configuration
    # ----------------------------------------------------------------

    def _load_config(self, config):
        self.load_on_startup = config.getboolean('load_on_startup', False)
        self.ready_delay = config.getfloat('ready_delay', 2., minval=0.)

        self.load_speed = config.getfloat('load_speed', 200., above=0.)
        self.unload_speed = config.getfloat(
            'unload_speed', self.load_speed*2, above=0.)
        self.accel = config.getfloat('accel', 400., minval=0.)
        # Auto-load attempt distance is derived from these two:
        # max_load_distance - first_load_distance (3000 - 2200 = 800).
        self.max_load_distance = config.getfloat(
            'max_load_distance', 3000., above=0.)
        self.first_load_distance = config.getfloat(
            'first_load_distance', 0., minval=0.)
        # Load retries: 1 + N cycles of feed-to-compression, push,
        # wait for the toolhead sensor, retract and retry.
        self.load_retry_attempts = config.getint(
            'load_retry_attempts', 3, minval=0)
        self.load_retry_retract_mm = config.getfloat(
            'load_retry_retract_mm', 100., minval=0.)
        self.load_push_mm = config.getfloat(
            'load_push_mm', 10., minval=0.)
        self.unload_length = config.getfloat(
            'unload_length', self.max_load_distance, above=0.)
        # Wall-clock cap for running out the toolhead queue before a
        # manual unload takes over the filament path.
        self.queue_drain_timeout = config.getfloat(
            'queue_drain_timeout', QUEUE_DRAIN_TIMEOUT, above=0.)

        self.adc_max_value = config.getfloat('adc_max_value', 1., above=0.)
        self.filament_check_distance = config.getfloat(
            'filament_check_distance', 55., minval=0.)
        self.unload_adc_retreat_distance = config.getfloat(
            'unload_adc_retreat_distance', 5,
            above=0.)
        self.filament_check_adc_threshold = \
            self._get_adc_delta_threshold(config)
        self.tube_slack = config.getfloat('tube_slack', 50., minval=0.)
        # Extra rail grace (mm of extrusion) on top of the defaults; the
        # defaults are tube_slack on the compression rail and
        # filament_check_distance/2 on the tension rail.
        self.rail_grace_mm = config.getfloat(
            'rail_grace_mm', 0., minval=0.)
        self.filament_check_noise_floor = config.getfloat(
            'filament_check_noise_floor', ADC_DELTA_NOISE_FLOOR, minval=0.)
        self.filament_check_min_samples = config.getint(
            'filament_check_min_samples', 2, minval=0)
        self.pause_on_fault = config.getboolean('pause_on_fault', True)

        # ---- Buffer geometry, Happy Hare analog_* semantics ----
        self.analog_max_compression = config.getfloat(
            'analog_max_compression', 0.05, minval=0., maxval=1.)
        self.analog_max_tension = config.getfloat(
            'analog_max_tension', 0.92, minval=0., maxval=1.)
        if self.analog_max_compression == self.analog_max_tension:
            raise config.error(
                "ams_lite {}: analog_max_compression and "
                "analog_max_tension must differ".format(self.name))
        # 'reversed' means a LOWER adc reading corresponds to a FILLED
        # buffer. Happy Hare derives this the same way.
        self.reversed = (self.analog_max_compression
                         < self.analog_max_tension)
        # Operating point is always the rail midpoint; old
        # buffer_setpoint_adc / analog_neutral_point keys are ignored.
        self.analog_mid = (self.analog_max_compression
                           + self.analog_max_tension) / 2.0
        self.gamma = config.getfloat('analog_gamma', 1.0, above=0.)
        # buffer_range_mm is the TOTAL buffer travel (full stroke),
        # not midpoint-to-rail; do not halve it.
        default_range = config.getfloat(
            'buffer_travel_mm', BUFFER_RANGE_MM, above=0.)
        self.buffer_range_mm = config.getfloat(
            'buffer_range_mm', default_range, above=0.)
        self.buffer_maxrange_mm = config.getfloat(
            'buffer_maxrange_mm', BUFFER_MAXRANGE_MM, above=0.)
        self.k_per_mm = 2.0 / self.buffer_range_mm

        eps = 1e-9
        self.analog_half_span = max(
            abs(self.analog_max_tension
                - self.analog_max_compression) / 2.0, eps)

        spring = config.get('buffer_spring_state', 'tension').strip().lower()
        if spring not in SPRING_STATES:
            raise config.error(
                "ams_lite {}: buffer_spring_state must be one of "
                "%s" .format(self.name, ', '.join(sorted(SPRING_STATES))))
        self.buffer_spring_state = spring
        self.buffer_spring_state_num = SPRING_STATES[spring]

        # ---- Priming: move off the rest rail to the operating point ----
        self.prime_on_print_start = config.getboolean(
            'prime_on_print_start', True)
        self.prime_target_x = config.getfloat(
            'prime_target_x', 0.0, minval=-0.9, maxval=0.9)
        self.prime_speed = config.getfloat(
            'prime_speed', PRIME_SPEED, above=0.)
        self.prime_max_length = config.getfloat(
            'prime_max_length', PRIME_MAX_LENGTH, above=0.)
        # Hard backstop: with a flow multiplier above the feeder's capability
        # the net progress stays at ~0, so neither the net cap nor the ADC
        # check can ever end priming.  Bound it by wall clock and gross feed.
        self.prime_timeout = config.getfloat(
            'prime_timeout', PRIME_TIMEOUT, minval=0.)
        # Once the buffer moves, feed only slightly faster than the
        # extruder consumes, or it slams into the compression rail.
        self.prime_creep_speed = config.getfloat(
            'prime_creep_speed', PRIME_CREEP_SPEED, above=0.)
        self.prime_margin = config.getfloat(
            'prime_margin', PRIME_MARGIN, minval=0.)
        self.prime_finish_band = config.getfloat(
            'prime_finish_band', PRIME_FINISH_BAND, minval=0., maxval=1.)

        # ---- Pause coasting: keep following the queued extrusion after a
        # pause so the buffer is not drained while the toolhead finishes its
        # already-queued moves (this fork schedules ~2s ahead).
        self.coast_after_pause = config.getboolean(
            'coast_after_pause', True)
        self.coast_max_time = config.getfloat(
            'coast_max_time', 0., minval=0.)
        # Keep following the buffer whenever the filament path is loaded,
        # even outside a print (manual extrude, prep/toolhead sensor edges).
        # The motor is always energised, so no extra gate is needed.
        self.idle_follow = config.getboolean('idle_follow', True)
        self.idle_follow_timeout = config.getfloat(
            'idle_follow_timeout', 30., minval=0.)

        # ---- Control loop ----
        self.control_tick = config.getfloat(
            'control_tick', CONTROL_TICK_TIME, minval=0.02, maxval=1.)
        self.schedule_horizon = config.getfloat(
            'schedule_horizon', SCHEDULE_HORIZON, minval=0.1)
        # Short-horizon scheduling: pace aux moves against MCU execution
        # time, not toolhead print_time (2s+ ahead), for loop stability.
        self.exec_margin = config.getfloat(
            'exec_margin', 0.05, minval=0.)
        self.kp = config.getfloat('kp', KP, minval=0.)
        self.kd = config.getfloat('kd', KD, minval=0.)
        self.buffer_tau = config.getfloat(
            'buffer_tau', BUFFER_TAU, minval=0.2)
        self.buffer_fb_limit = config.getfloat(
            'buffer_fb_limit', BUFFER_FB_LIMIT, above=0.)
        # buffer_deadband_adc (old key) is raw adc; convert to normalised.
        default_deadband = config.getfloat(
            'buffer_deadband_adc', -1., minval=0.)
        if default_deadband >= 0.:
            default_deadband = min(
                1., default_deadband / self.analog_half_span)
        else:
            default_deadband = DEADBAND_X
        self.deadband_x = config.getfloat(
            'deadband_x', default_deadband, minval=0., maxval=1.)
        self.max_feed_speed = config.getfloat(
            'max_feed_speed', MAX_FEED_SPEED, above=0.)
        self.max_retract_rate = config.getfloat(
            'max_retract_rate', MAX_RETRACT_RATE, minval=0.)
        self.control_accel = config.getfloat(
            'control_accel', CONTROL_ACCEL, above=0.)
        self.max_step_length = config.getfloat(
            'max_step_length', MAX_STEP_LENGTH, above=0.)
        self.min_step_length = config.getfloat(
            'min_step_length', MIN_STEP_LENGTH, minval=0.01)

        # ---- Kalman / autotune ----
        self.kf_q_x = config.getfloat('kf_q_x', KF_Q_X, above=0.)
        self.kf_q_c = config.getfloat('kf_q_c', KF_Q_C, above=0.)
        self.kf_r = config.getfloat('kf_r', KF_R, above=0.)
        self.kf_g0 = config.getfloat('kf_g0', KF_G0, above=0.)
        self.autotune_enabled = config.getboolean('autotune_enabled', True)

        # ---- FlowGuard ----
        self.flowguard_enabled = config.getboolean('flowguard_enabled', True)
        self.flowguard_max_relief = config.getfloat(
            'flowguard_max_relief', FLOWGUARD_MAX_RELIEF, above=0.)
        self.flowguard_arm_band = config.getfloat(
            'flowguard_arm_band', FLOWGUARD_ARM_BAND, minval=0., maxval=1.)
        self.flowguard_extreme_x = config.getfloat(
            'flowguard_extreme_x', FLOWGUARD_EXTREME_X, minval=0.5,
            maxval=1.)
        # Old keys, still honoured as explicit raw adc zone boundaries.
        self._advance_raw = config.getfloat(
            'advance_adc_range', None, minval=0., maxval=1.)
        self._trailing_raw = config.getfloat(
            'trailing_adc_range', None, minval=0., maxval=1.)
        if (self._advance_raw is not None and self._trailing_raw is not None
                and self._advance_raw >= self._trailing_raw):
            raise config.error(
                "ams_lite {}: advance_adc_range must be less than "
                "trailing_adc_range".format(self.name))
        self._validate_check_distance()

    def _validate_check_distance(self):
        if (self.tube_slack > 0.
                and 0. < self.filament_check_distance <= self.tube_slack):
            logging.warning(
                "ams_lite %s filament_check_distance (%.1fmm) must "
                "exceed tube_slack (%.1fmm); fault detection may never "
                "trigger", self.name, self.filament_check_distance,
                self.tube_slack)
        if self.buffer_range_mm > self.buffer_maxrange_mm:
            logging.warning(
                "ams_lite %s buffer_range_mm (%.1f) exceeds "
                "buffer_maxrange_mm (%.1f)", self.name,
                self.buffer_range_mm, self.buffer_maxrange_mm)

    def _init_state(self):
        self.prep_state = False
        self.adc_states = {'advance': False, 'trailing': False}
        self.loaded = False
        self._load_failed = False
        self.ready = False
        self.min_event_systime = self.reactor.NEVER
        self.action = None
        self.auto_load_pending = False
        self.fault_timer = None
        self.fault_timer_state = "Stopped"
        self.fault_reason = None
        self._pause_inflight = False
        self._coast = False
        self._coasting = False
        self._idle_following = False
        self._idle_arm_until = 0.
        self._idle_last_pos = None
        self._idle_toolhead_state = False
        self._idle_prep_state = False
        self._coast_until = 0.
        self._was_printing = False
        self._control_was_printing = False
        self.filament_check_end_pos = None
        self.filament_check_accum_adc = 0.
        self._last_check_adc = None
        self._window_samples = 0
        self._window_transitions = 0
        # Tube-slack allowance left for the watchdog backstop, in mm.
        # Replenished to tube_slack on every print start and spent only
        # by flat watchdog windows; see _filament_check_event.
        self._slack_remaining = 0.
        self.past_extruder_position = None
        self.next_cmd_time = 0.
        self._manual_axis_pos = 0.
        # Trapq coordinate of the last appended move end; absolute starts
        # avoid coordinate jumps (zero-interval steps / Invalid sequence).
        self._trapq_pos = 0.
        self.toolhead = None
        self.extruder_obj = None
        self.toolhead_sensor = None
        self.insert_gcode = None
        self.toolhead_state = False
        self._adc_waiters = []
        self.adc_sensor = None
        self.adc_thresholds = {'advance': None, 'trailing': None}
        self._adc_trailing_trigger_time = None
        self._unload_move_speed = 0.
        self._zone_grace_until = {'advance': None, 'trailing': None}
        self.control_timer = None
        self.feed_enabled = True
        self._move_debt = 0.
        self._last_rate = 0.
        self._last_move_len = 0.
        self._priming = False
        self._prime_moved = 0.
        # Net filament accumulated while priming (fed minus consumed);
        # progress and give-up limits must use the net value.
        self._prime_net_moved = 0.
        self._prime_start_time = 0.
        self._prime_start_s = 0.
        self._prime_from_rail = False

    def _init_control(self):
        self.kf = BufferKF(g0=self.kf_g0, q_x=self.kf_q_x,
                           q_c=self.kf_q_c, r=self.kf_r)
        self.flowguard = FlowGuard(max_relief=self.flowguard_max_relief,
                                   extreme_x=self.flowguard_extreme_x)
        # Normalised buffer position and its derivative
        self.s = 0.0
        self.s_raw = 0.0
        self._s_prev = None
        self.s_dot = 0.0
        # Discrete state with hysteresis: +1 fill, 0 neutral, -1 drained
        self._vstate = None
        self._vsensor_state = 0
        # Measured extruder rate and last position/time
        self._ext_rate = 0.0
        self._ext_last_pos = None
        self._ext_last_time = None
        # Feeder distance commanded last tick - the KF's known input
        self._fed_mm_last = 0.0
        # Last gain estimate seen in a healthy region - restored after a trip
        self._g_good = self.kf_g0
        # Commanded ratio for this tick / the tuned baseline
        self.c_cmd = self.kf.ratio
        self.c_ref = self.kf.ratio
        self._flowguard_armed = False
        self._trip = None
        self._last_effort_mm = 0.0
        self._ctrl_errors = 0
        self._aux_gen_time = 0.
        # Signed velocity at the end of the last streamed move; the control
        # loop continues from it instead of restarting from zero each tick.
        self._stream_v = 0.

    def _setup_stepper(self, config):
        self.stepper = stepper.PrinterStepper(config)
        ffi_main, ffi_lib = chelper.get_ffi()
        # Permanent manual kinematics ('x' axis) and trapq: the feeder
        # never switches kinematics or trapq again, and step_dist stays
        # constant for the whole runtime.
        self.manual_kinematics = ffi_main.gc(
            ffi_lib.cartesian_stepper_alloc(b'x'), ffi_lib.free)
        self.stepper.set_stepper_kinematics(self.manual_kinematics)
        self.manual_trapq = ffi_main.gc(
            ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        self.trapq_append = ffi_lib.trapq_append
        self.trapq_finalize_moves = ffi_lib.trapq_finalize_moves
        self.stepper.set_trapq(self.manual_trapq)
        self.base_rotation_distance = self.stepper.get_rotation_distance()[0]
        self.motion_queuing = self.printer.load_object(
            config, "motion_queuing", None)

    def _setup_prep_input(self, config):
        prep_pin = config.get('prep_pin')
        buttons = self.printer.load_object(config, 'buttons')
        buttons.register_debounce_button(prep_pin, self._prep_callback,
                                         config)

    def _setup_adc_sensor(self, config):
        hall_pin = config.get('hall_pin', None)
        if hall_pin is None:
            logging.warning(
                "ams_lite %s: no hall_pin configured, sync feedback "
                "disabled; only manual load/unload available", self.name)
            return
        self.printer.load_object(config, 'query_adc')
        self.adc_sensor = AmsLiteADCSensors(
            self.printer, self.name, hall_pin)
        # Derive the two hard zone boundaries from the normalised extremes,
        # so the manual-move machinery keeps working on raw adc windows.
        fill_x = self.flowguard_extreme_x
        drain_x = self.flowguard_extreme_x
        raw_fill = self._raw_for_x(fill_x)
        raw_drain = self._raw_for_x(-drain_x)
        if self._advance_raw is not None:
            raw_fill = self._advance_raw
        if self._trailing_raw is not None:
            raw_drain = self._trailing_raw
        raw_fill = max(0., min(1., raw_fill))
        raw_drain = max(0., min(1., raw_drain))
        if self.reversed:
            self.adc_thresholds['advance'] = raw_fill
            self.adc_thresholds['trailing'] = raw_drain
            self.adc_sensor.setup_sensor(
                'advance', 0., raw_fill, self._buffer_callback)
            self.adc_sensor.setup_sensor(
                'trailing', raw_drain, 1., self._buffer_callback)
        else:
            self.adc_thresholds['advance'] = raw_fill
            self.adc_thresholds['trailing'] = raw_drain
            self.adc_sensor.setup_sensor(
                'advance', raw_fill, 1., self._buffer_callback)
            self.adc_sensor.setup_sensor(
                'trailing', 0., raw_drain, self._buffer_callback)

    def _raw_for_x(self, x):
        """Inverse of _map_reading: normalised -> raw adc."""
        x = max(-1., min(1., x))
        if not self.reversed:
            return self.analog_mid + x * self.analog_half_span
        return self.analog_mid - x * self.analog_half_span

    def _register_commands(self):
        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect)
        self.printer.register_event_handler(
            "klippy:ready", self._handle_ready)

        commands = (
            ("LOAD", self.cmd_AMS_LITE_LOAD,
             self.cmd_AMS_LITE_LOAD_help),
            ("UNLOAD", self.cmd_AMS_LITE_UNLOAD,
             self.cmd_AMS_LITE_UNLOAD_help),
            ("QUERY", self.cmd_AMS_LITE_QUERY,
             self.cmd_AMS_LITE_QUERY_help),
            ("FEED", self.cmd_AMS_LITE_FEED,
             self.cmd_AMS_LITE_FEED_help),
            ("CALIBRATE", self.cmd_AMS_LITE_CALIBRATE,
             self.cmd_AMS_LITE_CALIBRATE_help),
            ("TUNE", self.cmd_AMS_LITE_TUNE,
             self.cmd_AMS_LITE_TUNE_help),
            ("FLOWGUARD", self.cmd_AMS_LITE_FLOWGUARD,
             self.cmd_AMS_LITE_FLOWGUARD_help),
            ("SYNC_FEEDBACK", self.cmd_AMS_LITE_SYNC_FEEDBACK,
             self.cmd_AMS_LITE_SYNC_FEEDBACK_help),
            ("SET_FILAMENT_CHECK",
             self.cmd_AMS_LITE_SET_FILAMENT_CHECK,
             self.cmd_AMS_LITE_SET_FILAMENT_CHECK_help),
        )
        for suffix, callback, desc in commands:
            self.gcode.register_mux_command(
                "AMS_LITE_" + suffix, "FEEDER", self.name, callback,
                desc=desc)

    def _normalize_adc_value(self, value):
        if value > 1.:
            value /= self.adc_max_value
        return max(0., min(1., value))

    def _get_adc_delta_threshold(self, config):
        for option in ('filament_check_adc_threshold',
                       'filament_error_adc_threshold'):
            if config.get(option, None) is not None:
                return self._normalize_adc_value(
                    config.getfloat(option, above=0.))
        return FILAMENT_CHECK_ADC_THRESHOLD

    # ----------------------------------------------------------------
    # Normalisation (Happy Hare _map_reading)
    # ----------------------------------------------------------------

    def _map_reading(self, raw):
        """Raw adc -> [-1, +1] with a symmetric span around the midpoint.

        s > 0 : buffer filling (compressed, filament accumulating)
        s < 0 : buffer draining (extended, filament taut)
        """
        n = self.analog_mid
        v = float(raw)
        if not self.reversed:
            y = (v - n) / self.analog_half_span
        else:
            y = (n - v) / self.analog_half_span
        if self.gamma != 1.0:
            y = (abs(y) ** self.gamma) * (1.0 if y >= 0 else -1.0)
        return max(-1.0, min(1.0, y))

    def _vstate_has_hysteresis(self, s):
        """Discrete {-1, 0, +1} with hysteresis, like the virtual sensors."""
        t = self.flowguard_extreme_x
        h = t * FLOWGUARD_VSENSOR_HYST
        prev = self._vsensor_state
        if prev == 1:
            if s <= -t:
                cur = -1
            elif s <= t - h:
                cur = 0
            else:
                cur = 1
        elif prev == -1:
            if s >= t:
                cur = 1
            elif s >= -t + h:
                cur = 0
            else:
                cur = -1
        else:
            if s <= -t:
                cur = -1
            elif s >= t:
                cur = 1
            else:
                cur = 0
        self._vsensor_state = cur
        return cur

    def _buffer_callback(self, eventtime, sensor_name, state, read_value):
        prev_state = self.adc_states[sensor_name]
        self.adc_states[sensor_name] = bool(state)
        self._window_transitions += 1
        if state and not prev_state:
            extruder_pos = self._get_extruder_pos(eventtime)
            if extruder_pos is not None:
                self._zone_grace_until[sensor_name] = (
                    extruder_pos + self._get_rail_grace_distance())
        elif not state:
            self._zone_grace_until[sensor_name] = None
        self._notify_adc_waiters(sensor_name, bool(state))

    def _get_active_buffer_state(self):
        if self._trip == TRIP_CLOG:
            return "Clog"
        if self._trip == TRIP_TANGLE:
            return "Tangle"
        s = self.s
        if s > self.deadband_x:
            return "Compressed"
        if s < -self.deadband_x:
            return "Trailing"
        return "Neutral"

    def _notify_adc_waiters(self, sensor_name, state):
        remaining = []
        for waiter_sensor, triggered, completion in self._adc_waiters:
            if waiter_sensor == sensor_name and triggered == state:
                completion.complete(True)
            else:
                remaining.append((waiter_sensor, triggered, completion))
        self._adc_waiters = remaining

    def _register_adc_waiter(self, sensor_name, triggered):
        completion = self.reactor.completion()
        if self.adc_states.get(sensor_name) == triggered:
            completion.complete(True)
            return completion
        self._adc_waiters.append((sensor_name, triggered, completion))
        return completion

    def _unregister_adc_waiter(self, completion):
        self._adc_waiters = [
            waiter for waiter in self._adc_waiters
            if waiter[2] is not completion]

    def _register_poll_waiter(self, stop_check):
        completion = self.reactor.completion()
        reason = stop_check()
        if reason:
            completion.complete(reason)
            return completion

        def poll(eventtime):
            while not completion.test():
                reason = stop_check()
                if reason:
                    completion.complete(reason)
                    break
                eventtime = self.reactor.pause(
                    eventtime + HOST_STOP_POLL_TIME)
            return self.reactor.NEVER

        self.reactor.register_callback(poll)
        return completion

    # ----------------------------------------------------------------
    # Lifecycle
    # ----------------------------------------------------------------

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        # Feed steps are not registered with the toolhead (its flush runs
        # 2s+ ahead); _service_aux_steps generates and pushes them instead.
        self.extruder_obj = self.printer.lookup_object(
            self.extruder_name, None)
        if (self.extruder_obj is None
            or not isinstance(self.extruder_obj, extruder.PrinterExtruder)):
            raise self.printer.config_error(
                "'{}' is not a valid extruder for ams_lite {}".format(
                    self.extruder_name, self.name))
        sensor = self.printer.lookup_object(
            'filament_switch_sensor {}'.format(self.extruder_name), None)
        if sensor is not None and hasattr(sensor, 'get_status'):
            self.toolhead_sensor = sensor
            runout_helper = getattr(sensor, 'runout_helper', None)
            self.insert_gcode = getattr(runout_helper, 'insert_gcode', None)

    def _handle_ready(self):
        self.ready = True
        self.min_event_systime = self.reactor.monotonic() + self.ready_delay
        self._set_motor_enable(True)
        self._setup_control_timer()
        self._setup_fault_timer()
        if self.load_on_startup and self.prep_state:
            self._schedule_auto_load()

    def _setup_control_timer(self):
        if self.control_timer is None:
            self.control_timer = self.reactor.register_timer(
                self._control_event)
        self.reactor.update_timer(self.control_timer, self.reactor.NOW)

    def _setup_fault_timer(self):
        if self.fault_timer is None:
            self.fault_timer = self.reactor.register_timer(
                self._filament_check_event)
        self.reactor.update_timer(self.fault_timer, self.reactor.NOW)

    def _prep_callback(self, eventtime, state):
        self.prep_state = bool(state)
        if (not self.ready
            or eventtime < self.min_event_systime
            or not self.prep_state):
            return
        self._schedule_auto_load()

    # ----------------------------------------------------------------
    # Filament presence (rest rail used as a reference, Happy Hare style)
    # ----------------------------------------------------------------

    def check_filament_present(self):
        """True/False/None.

        Happy Hare's trick: the spring rest position is not a control
        target, it is a *reference*. If the buffer is not sitting where the
        spring would put it, something must be pushing it, therefore there
        is filament in the path. This is why the rest rail is still useful
        even though we never control to it.
        """
        if self.adc_sensor is None:
            return None
        if self.buffer_spring_state_num is None:
            return None
        if self.buffer_spring_state == 'neutral':
            # A dual sprung buffer rests in the middle; no presence signal.
            return None
        if self._vstate is None:
            # No ADC sample yet - cannot say anything either way.
            return None
        if self._vstate != self.buffer_spring_state_num:
            return True
        return None

    def adjust_buffer_tension(self, target_x=0.0, max_move=None):
        """Drive the buffer to `target_x` with the gear motor.

        Happy Hare's ADJUST_TENSION. Run after a load so the buffer is not
        parked on a rail, and to clear a residual offset before FlowGuard
        arms.
        """
        if self.adc_sensor is None:
            return 0., None
        max_move = max_move or self.buffer_maxrange_mm
        if self._read_buffer() is None:
            return 0., None
        moved = 0.
        direction = 1. if self.s < target_x else -1.
        # Move in small steps, re-reading the sensor between them, because
        # the buffer saturates quickly and a single long move overshoots.
        step = max(1.0, min(5.0, max_move / 10.))
        while abs(self.s - target_x) > FLOWGUARD_VSENSOR_HYST:
            if abs(moved) >= max_move:
                return moved, False
            self._manual_move(direction * step, self.prime_speed,
                              self.control_accel)
            moved += direction * step
            s_now = self._map_reading(self.adc_sensor.last_value)
            if direction > 0. and s_now <= self.s:
                # No progress toward the target (rail reached or jammed)
                return moved, False
            if direction < 0. and s_now >= self.s:
                return moved, False
            self.s = s_now
        return moved, True

    # ----------------------------------------------------------------
    # Position / rate helpers
    # ----------------------------------------------------------------

    def _get_extruder_pos(self, eventtime=None):
        if self.extruder_obj is None or self.toolhead is None:
            return None
        if eventtime is None:
            eventtime = self.reactor.monotonic()
        try:
            print_time = self.toolhead.mcu.estimated_print_time(eventtime)
            current_pos = self.extruder_obj.find_past_position(print_time)
        except Exception:
            logging.exception(
                "ams_lite %s failed reading extruder position",
                self.name)
            return self.past_extruder_position
        self.past_extruder_position = current_pos
        return current_pos

    def _get_extruder_pos_at(self, print_time):
        # Extruder position at a print time (past or queued lookahead);
        # history lookup clamps, so it can understate, never invent. None on failure.
        if self.extruder_obj is None:
            return None
        try:
            return self.extruder_obj.find_past_position(print_time)
        except Exception:
            logging.exception(
                "ams_lite %s failed reading extruder position",
                self.name)
            return None

    def _get_filament_check_adc(self):
        if self.adc_sensor is not None:
            return self.adc_sensor.last_value
        return None

    def _read_buffer(self):
        """Sample the sensor, update s / s_dot / discrete state."""
        raw = self._get_filament_check_adc()
        if raw is None:
            return None
        self.s_raw = raw
        s = self._map_reading(raw)
        self._s_prev = self.s
        self.s = s
        self._vstate = self._vstate_has_hysteresis(s)
        return s

    # ----------------------------------------------------------------
    # Control loop
    # ----------------------------------------------------------------

    def _gen_steps(self, flush_time):
        # generate_steps time must only move forward, or already-sent
        # steps regenerate and the MCU reports Invalid sequence.
        if flush_time < self._aux_gen_time:
            flush_time = self._aux_gen_time
        # The watermark only advances after a successful generation, so a
        # failure lets the next tick retry the same interval.
        self.stepper.generate_steps(flush_time)
        self._aux_gen_time = flush_time

    def _service_aux_steps(self, eventtime):
        # Generate feed steps here and push to the aux board, stopping at
        # next_cmd_time so the idle watermark never runs ahead of appends.
        gen_target = self.next_cmd_time
        if gen_target <= self._aux_gen_time:
            return
        self._gen_steps(gen_target)
        gen_time = self._aux_gen_time
        free_time = gen_time - self.toolhead.kin_flush_delay
        clear_time = max(0., free_time - TRAPQ_HISTORY_KEEP_TIME)
        self.trapq_finalize_moves(self.manual_trapq, free_time, clear_time)
        self.stepper.get_mcu().flush_moves(gen_time, clear_time)

    def _control_event(self, eventtime):
        tick = self.control_tick
        try:
            result = self._control_tick(eventtime, tick)
            self._ctrl_errors = 0
            self._service_aux_steps(eventtime)
            return result
        except Exception:
            # A homing/probing drip move makes the toolhead flush raise
            # DripModeEndSignal. That is a control-flow signal, not a
            # fault: skip this tick.
            if self._toolhead_dripping():
                self._ctrl_errors = 0
                return eventtime + tick
            self._ctrl_errors += 1
            logging.exception(
                "ams_lite %s control loop failed (%d)", self.name,
                self._ctrl_errors)
            if self._ctrl_errors < 20:
                return eventtime + tick
            self.feed_enabled = False
            self.fault_reason = "control loop error"
            if self.ready:
                self.gcode.respond_raw(
                    "!! ams_lite %s control loop error, feeding "
                    "disabled" % (self.name,))
            # The step queue is corrupt; retrying every tick only spams the
            # log and keeps hitting the MCU flush.  Stop the loop until the
            # next print start (or a Klipper restart) re-arms it.
            if self.control_timer is not None:
                self.reactor.update_timer(self.control_timer,
                                          self.reactor.NEVER)
            return self.reactor.NEVER

    def _toolhead_dripping(self):
        # drip_completion is never reset; only the live queuing state
        # is a usable drip test.
        return (self.toolhead is not None
                and getattr(self.toolhead, 'special_queuing_state', '')
                == "Drip")

    def _guard_extruder_delta(self, d_ext, dt):
        # Travel beyond twice the feeder cap in one tick is a coordinate
        # reset or stale sample, not motion; drop the spike.
        if dt > 0. and abs(d_ext) > self.max_feed_speed * 2. * dt:
            return 0.
        return d_ext

    def _control_tick(self, eventtime, tick):
        if self.action is not None or not self.feed_enabled or not self.ready:
            self._move_debt = 0.
            self._ext_last_pos = None
            return eventtime + tick
        printing = self._is_active_printing()
        if printing and not self._control_was_printing:
            self._on_print_start(eventtime)
        elif not printing and self._control_was_printing:
            self._on_print_end(eventtime)
        coasting = False
        idle_following = False
        if not printing:
            coasting = self._coast_active(eventtime)
            if not coasting:
                idle_following = self._idle_follow_active(eventtime)
            if not coasting and not idle_following:
                self._idle_following = False
                self._coasting = False
                self._move_debt = 0.
                self._ext_rate = 0.
                self._ext_last_pos = None
                self._fed_mm_last = 0.
                self._priming = False
                self._stream_v = 0.
                self._idle_watch(eventtime)
                return eventtime + tick
        if idle_following and not self._idle_following:
            # Manual extrusion while idle must not fight a disabled motor
            self._set_motor_enable(True)
        self._idle_following = idle_following
        # 'coasting' here means "follow-only": FlowGuard is disabled outside
        # a print, whichever idle/pause mode activated the loop.
        self._coasting = bool(coasting or idle_following)

        s = self._read_buffer()
        extruder_pos = self._get_extruder_pos(eventtime)
        if s is None or extruder_pos is None:
            return eventtime + tick

        d_ext = 0.
        if self._ext_last_pos is not None and self._ext_last_time is not None:
            dt = eventtime - self._ext_last_time
            if dt > 0.:
                d_ext = self._guard_extruder_delta(
                    extruder_pos - self._ext_last_pos, dt)
                inst = d_ext / dt
                if inst < 0.:
                    inst = 0.
                elif inst > self.max_feed_speed * 2.:
                    inst = self.max_feed_speed * 2.
                self._ext_rate = inst
        self._ext_last_pos = extruder_pos
        self._ext_last_time = eventtime
        if idle_following and abs(d_ext) > 0.01:
            # Ongoing manual extrusion keeps the idle-follow window open
            self._idle_arm_until = eventtime + self.idle_follow_timeout

        # Pace the schedule: keep the feeder within a bounded lead of the
        # MCU execution time. Residual mismatch is absorbed by the buffer.
        if self._toolhead_dripping():
            # A drip move (homing/probing) makes the toolhead flush raise
            # DripModeEndSignal; skip this tick.
            return eventtime + tick
        # Pace against the MCU's current execution time and schedule only
        # inside the horizon. get_last_move_time() is deliberately not
        # called: it would flush the toolhead lookahead as a side effect.
        base = self.stepper.get_mcu().estimated_print_time(eventtime)
        # Whether the schedule has drained (motor at rest), captured
        # before the clamps lift next_cmd_time up to base.
        schedule_drained = self.next_cmd_time <= base
        base += self.exec_margin
        if self.next_cmd_time < base:
            self.next_cmd_time = base
        if self.next_cmd_time < self._aux_gen_time:
            # A move cannot be scheduled before the generated time, or it
            # produces zero-interval steps.
            self.next_cmd_time = self._aux_gen_time
        # A pause/resume can leave a stale lead of several seconds behind
        # (see _sync_print_time); the feeder would stay gated the whole time
        # while the extruder empties the buffer.  Drop any implausible lead.
        max_lead = max(self.schedule_horizon * 4., 1.0)
        if self.next_cmd_time > base + max_lead:
            logging.info(
                "ams_lite %s dropping stale schedule lead: "
                "next=%.3f base=%.3f gen=%.3f", self.name,
                self.next_cmd_time, base, self._aux_gen_time)
            self.next_cmd_time = max(base, self._aux_gen_time)
        if self.next_cmd_time >= base + self.schedule_horizon:
            now = self.reactor.monotonic()
            if now >= getattr(self, '_gate_log_time', 0.):
                self._gate_log_time = now + 1.
                logging.info(
                    "ams_lite %s gate closed: next=%.3f base=%.3f "
                    "gen=%.3f priming=%s", self.name, self.next_cmd_time,
                    base, self._aux_gen_time, self._priming)
            return eventtime + tick

        # _stream_v is only valid while motion is queued; once drained,
        # reset it so the next chunk ramps from standstill, not full speed.
        if schedule_drained:
            self._stream_v = 0.

        # One chunk per tick; generate the previous chunk before appending
        # so generation never straddles a position discontinuity.
        fill_until = base + self.schedule_horizon
        if self._priming:
            return self._prime_tick(eventtime, tick, s, d_ext, fill_until)
        return self._follow_tick(eventtime, tick, s, d_ext, fill_until)

    def _on_print_start(self, eventtime):
        self._control_was_printing = True
        self._coast = False
        self._coasting = False
        self._idle_following = False
        self._set_motor_enable(True)
        self._move_debt = 0.
        self._prime_moved = 0.
        self._prime_net_moved = 0.
        # Sample the buffer once before printing: it is not read while
        # idle, so at the first print start _vstate is still None and
        # priming would be skipped as "not at the rest end".
        self._read_buffer()
        self._prime_start_s = self.s
        self._fed_mm_last = 0.
        self._ext_last_pos = None
        self._ext_last_time = None
        self.flowguard.reset()
        self._trip = None
        self._flowguard_armed = False
        self.kf.reset(g0=self._g_good, x0=self.s)
        self.c_ref = self.kf.ratio
        # Restart the fault window on every print
        self._reset_filament_check()
        self._zone_grace_until = {'advance': None, 'trailing': None}
        # Watchdog slack budget: first ~tube_slack mm of mismatch may be
        # tube slack take-up; spent only by flat windows, once per print.
        self._slack_remaining = self.tube_slack
        self.fault_reason = None
        # Prime on buffer position, not the discrete pinned state: idle
        # follow can leave it at -0.5..-0.9 with no tension-side reserve.
        at_rail = (self.buffer_spring_state_num is not None
                   and self._vstate == self.buffer_spring_state_num)
        self._prime_from_rail = at_rail
        if (self.prime_on_print_start and self.adc_sensor is not None
                and self.buffer_spring_state_num is not None
                and self.s < self.prime_target_x - self.prime_finish_band):
            self._priming = True
            self._prime_start_time = eventtime
            self.gcode.respond_info(
                "ams_lite %s: buffer low (s=%.2f%s), priming to s=%.2f"
                % (self.name, self.s,
                   " on the %s rail" % (self.buffer_spring_state,)
                   if at_rail else "", self.prime_target_x))

    def _on_print_end(self, eventtime=None):
        self._control_was_printing = False
        self._priming = False
        self.flowguard.reset()
        self._trip = None
        self._flowguard_armed = False
        if eventtime is None:
            eventtime = self.reactor.monotonic()
        # A pause leaves ~2s of queued moves; keep following until resume
        # so the buffer is never drained to the rail.
        try:
            paused = bool(self.printer.is_paused())
        except Exception:
            paused = False
        self._coast = bool(self.coast_after_pause and paused)
        if self.coast_max_time > 0.:
            self._coast_until = eventtime + self.coast_max_time
        else:
            self._coast_until = float('inf')

    def _coast_active(self, eventtime):
        """True while the feeder should keep following after a pause."""
        if not self._coast:
            return False
        if eventtime >= self._coast_until or not self.prep_state:
            # No filament upstream: following would just grind.
            self._coast = False
            return False
        return True

    def _idle_follow_active(self, eventtime):
        """Follow/hold the buffer shortly after any filament activity.

        A manual G1 E.. or a prep/toolhead sensor edge arms a follow window;
        while it is armed, the normal feedback keeps the buffer at neutral
        (this is what stops a manual extrude from pulling against a buffer
        parked on the tension rail). Gated on prep + activity only: the
        feeder follows manual extrusion even before the toolhead sensor
        has triggered, so a half-loaded lane can be hand-fed in. Gated
        on activity so nothing moves on a cold boot.
        """
        if not self.idle_follow:
            return False
        if eventtime >= self._idle_arm_until:
            return False
        if not self.prep_state:
            return False
        return True

    def _idle_watch(self, eventtime):
        """Cheap activity detector while the control loop is idle."""
        pos = self._get_extruder_pos(eventtime)
        if pos is not None:
            if (self._idle_last_pos is not None
                    and abs(pos - self._idle_last_pos) > 0.02):
                self._idle_arm_until = eventtime + self.idle_follow_timeout
            self._idle_last_pos = pos
        else:
            self._idle_last_pos = None
        toolhead = self._get_toolhead_state()
        if toolhead and not self._idle_toolhead_state:
            self._idle_arm_until = eventtime + self.idle_follow_timeout
        self._idle_toolhead_state = toolhead
        if self.prep_state and not self._idle_prep_state:
            self._idle_arm_until = eventtime + self.idle_follow_timeout
        self._idle_prep_state = self.prep_state

    def _prime_tick(self, eventtime, tick, s, d_ext, fill_until=None):
        """Feed until the buffer reaches the operating point.

        This is the step that makes the machine controllable at all: the
        spring parks the buffer on the drained rail, where there is no
        travel left in that direction, so nothing can be learned or detected
        until we put some slack back in.
        """
        if self._toolhead_dripping():
            return eventtime + tick
        # Tick-sized moves only while priming: a horizon of in-flight feed
        # slams the buffer into the opposite rail once the ADC moves.
        timed_out = (self.prime_timeout > 0.
                     and eventtime - self._prime_start_time
                     >= self.prime_timeout)
        gross_capped = self._prime_moved >= self.prime_max_length * 2.
        if (s >= self.prime_target_x - self.prime_finish_band
                or self._prime_net_moved >= self.prime_max_length
                or gross_capped or timed_out):
            moved_s = abs(s - self._prime_start_s)
            # Judge no-movement only after 1.5x the tube-slack dead band,
            # on net accumulation (gross feed mostly tracks the extruder).
            starved = (self._prime_net_moved
                       > max(5.0, self.tube_slack * 1.5)
                       and moved_s < 0.15)
            self._priming = False
            # Keep the gain learned during earlier prints: _on_print_start
            # just restored it, and BufferKF.reset() does not re-inflate p11,
            # so resetting to kf_g0 here would pin ratio at 1.0 forever.
            self.kf.reset(g0=self._g_good, x0=s)
            self.c_ref = self.kf.ratio
            if starved:
                # Fed a lot, buffer never moved: slipping gear or no filament;
                # FlowGuard cannot see it because it never arms.
                self.gcode.respond_info(
                    "ams_lite %s: buffer did not move while priming "
                    "(net %.1fmm, s=%.2f)"
                    % (self.name, self._prime_net_moved, s))
                self._trip = TRIP_TANGLE
                self.flowguard.trigger = TRIP_TANGLE
                self.flowguard.reason = (
                    "No buffer movement after priming %.1f mm net"
                    % (self._prime_net_moved,))
                self._trip_fault(TRIP_TANGLE)
                return eventtime + tick
            # Arm FlowGuard only near the operating point, else relief on a
            # pinned buffer reports a misleading clog/starved.
            self._flowguard_armed = bool(
                abs(s) <= self.flowguard_arm_band)
            if s >= self.prime_target_x - self.prime_finish_band:
                outcome = "done"
            elif timed_out:
                outcome = "gave up (timeout)"
            elif gross_capped:
                outcome = "gave up (gross cap)"
            else:
                outcome = "gave up (net cap)"
            self.gcode.respond_info(
                "ams_lite %s: priming %s at s=%.2f after %.1fmm "
                "(net %.1fmm)"
                % (self.name, outcome, s,
                   self._prime_moved, self._prime_net_moved))
            return eventtime + tick
        # Fast fill through the tube-slack dead zone, then ease in;
        # switch on net progress or real ADC movement, whichever first.
        moved_s = abs(s - self._prime_start_s)
        in_deadband = (self._prime_from_rail
                       and self._prime_net_moved < self.tube_slack
                       and moved_s < max(0.05, self.prime_finish_band * 0.3))
        if in_deadband:
            rate = min(self.prime_speed, self.max_feed_speed)
        else:
            rate = self._ext_rate + self.prime_margin
            if rate < self.prime_creep_speed:
                rate = self.prime_creep_speed
            if rate > self.prime_speed:
                rate = self.prime_speed
        fed = self._append_stream(tick, rate, self.control_accel)
        self._prime_moved += abs(fed)
        # Only consumption counts in d_ext; a retract tick must not look
        # like filament pushed into the buffer.
        self._prime_net_moved += fed - max(0., d_ext)
        self._fed_mm_last = fed
        self._last_move_len = fed
        self._last_rate = rate
        return eventtime + tick

    def _mirror_window_rate(self, dt_fill):
        # Signed average extruder velocity over the segment's execution
        # window from queued lookahead; None if unsampleable.
        if dt_fill <= 0.:
            return None
        t0 = self.next_cmd_time
        p0 = self._get_extruder_pos_at(t0)
        p1 = self._get_extruder_pos_at(t0 + dt_fill)
        if p0 is None or p1 is None:
            return None
        d_win = self._guard_extruder_delta(p1 - p0, dt_fill)
        inst = d_win / dt_fill
        cap = self.max_feed_speed * 2.
        if inst < -cap:
            inst = -cap
        elif inst > cap:
            inst = cap
        return inst

    def _follow_tick(self, eventtime, tick, s, d_ext, fill_until=None):
        # Derivative of the position estimate is always taken from the raw
        # samples, whatever the KF is doing with the absolute value.
        if self._s_prev is not None and tick > 0.:
            inst_dot = (s - self._s_prev) / tick
            # First order smoothing so a single noisy sample cannot dominate
            # the damping term.
            self.s_dot += 0.5 * (inst_dot - self.s_dot)
        else:
            self.s_dot = 0.0

        # Outside a print, extruder retracts are mirrored at the phase-
        # aligned window rate, holding the tension rail instead of centring.
        win_rate = None
        if self._coasting:
            win_rate = self._mirror_window_rate(tick)
        mirroring_retract = (
            (win_rate is not None and win_rate < 0.)
            or (win_rate is None and self._coasting
                and d_ext < -IDLE_MOTION_MM))

        # Idle follow drives only while the extruder moves or is about
        # to; no re-centring for its own sake. Pause coasting is separate.
        if (self._idle_following and abs(d_ext) <= IDLE_MOTION_MM
                and (win_rate is None
                     or abs(win_rate * tick) <= IDLE_MOTION_MM)):
            self._move_debt = 0.
            self._fed_mm_last = 0.
            return eventtime + tick

        # While coasting keep lead to one tick: queued motion cannot be
        # changed on reversal, so stale segments would compress the buffer.
        if (self._coasting and not mirroring_retract
                and fill_until is not None
                and self.next_cmd_time
                > fill_until - self.schedule_horizon + tick):
            self._move_debt = 0.
            self._fed_mm_last = 0.
            return eventtime + tick

        # Segment length: one tick while coasting, so every segment's
        # rate matches its own short window; horizon fill while
        # printing, so the schedule lead stays stable.
        dt_fill = tick
        if fill_until is not None and not self._coasting:
            dt_fill = max(tick, fill_until - self.next_cmd_time)

        # ---- 1. Kalman: learn the gear gain ----
        # Known input is last tick's commanded feeder distance.
        if self.autotune_enabled and (abs(d_ext) > 1e-9
                                      or abs(self._fed_mm_last) > 1e-9):
            self.kf.predict(d_ext, self._fed_mm_last, self.k_per_mm)
            self.kf.update(s)
            # Trust the estimate only inside the travel; near a rail the
            # model cannot explain a fault and the gain runs to its clamp.
            if (self._flowguard_armed
                    and abs(s) <= self.flowguard_arm_band):
                self._g_good = self.kf.g
        self.c_ref = self.kf.ratio

        # ---- 2. Feedback: PD on the normalised position ----
        # Neutral target; one-sided tension-rail hold while mirroring.
        fb = 0.0
        half_range = self.buffer_range_mm / 2.0
        if mirroring_retract:
            rail = -1. + self.deadband_x
            if s > rail:
                p_term = -self.kp * (s - rail)
                p_mm_s = p_term * half_range / self.buffer_tau
                d_mm_s = -self.kd * self.s_dot * half_range
                fb = p_mm_s + d_mm_s
                if fb > 0.:
                    fb = 0.
                elif fb < -self.buffer_fb_limit:
                    fb = -self.buffer_fb_limit
        elif abs(s) > self.deadband_x:
            p_term = -self.kp * (s - (self.deadband_x
                                      if s > 0 else -self.deadband_x))
            p_mm_s = p_term * half_range / self.buffer_tau
            d_mm_s = -self.kd * self.s_dot * half_range
            fb = p_mm_s + d_mm_s
            if fb > self.buffer_fb_limit:
                fb = self.buffer_fb_limit
            elif fb < -self.buffer_fb_limit:
                fb = -self.buffer_fb_limit

        # ---- 3. Feed-forward: feed at the ratio the KF believes in ----
        if mirroring_retract:
            if win_rate is not None:
                ff = win_rate / self.kf.g
            else:
                # Recompute signed rate from displacement (_ext_rate clamps
                # negative motion to zero).
                inst = d_ext / tick if tick > 0. else 0.
                if inst < -self.max_feed_speed * 2.:
                    inst = -self.max_feed_speed * 2.
                ff = inst / self.kf.g
        else:
            ff = self._ext_rate / self.kf.g

        # ---- 4. Command ----
        # Mirrored retract may use the feed cap; other following the retract cap.
        retract_cap = (self.max_feed_speed if mirroring_retract
                       else self.max_retract_rate)
        rate = ff + fb
        if rate > self.max_feed_speed:
            rate = self.max_feed_speed
        elif rate < -retract_cap:
            rate = -retract_cap
        self._last_rate = rate
        if self._ext_rate > MIN_VEXT_FOR_RATIO:
            self.c_cmd = rate / self._ext_rate
        else:
            self.c_cmd = self.kf.ratio

        # ---- 5. FlowGuard ----
        # A pause coast only follows; it never runs fault detection, or a
        # paused machine would be reported as starved.
        if not self._coasting:
            self._update_flowguard(s, d_ext)

        # ---- 6. Schedule the next slice of continuous motion ----
        # dt_fill is fixed above: a single tick while coasting, up to the
        # horizon while printing.
        fed = self._append_stream(dt_fill, rate, self.control_accel)
        self._move_debt = 0.
        self._fed_mm_last = fed
        self._last_move_len = fed
        return eventtime + tick

    # ----------------------------------------------------------------
    # FlowGuard
    # ----------------------------------------------------------------

    def _update_flowguard(self, s, d_ext):
        if not self.flowguard_enabled:
            return
        if self._trip is not None:
            # Already reported; the pause handler de-duplicates anyway, but
            # do not re-run the rollback every tick.
            return
        # Arm only once near the operating point; arming while parked
        # on a rail would trip immediately.
        if not self._flowguard_armed:
            if abs(s) <= self.flowguard_arm_band:
                self._flowguard_armed = True
            else:
                return
        self.flowguard.max_relief = self.flowguard_max_relief
        self.flowguard.extreme_x = self.flowguard_extreme_x
        trip = self.flowguard.update(s, d_ext, self.c_ref, self.c_cmd)
        if trip is not None:
            self._trip = trip
            self._trip_fault(trip)

    def _trip_fault(self, trip):
        reason = self.flowguard.reason
        # A fault corrupts the gain estimate; restore the last healthy
        # value so resume does not over/under-feed.
        self.kf.reset(g0=self._g_good, x0=self.s)
        self.c_ref = self.kf.ratio
        self._flowguard_armed = False
        if trip == TRIP_CLOG:
            msg = ("FlowGuard: %s buffer compressed, feed not consumed. %s"
                   % (self.extruder_name, reason))
            hint = " (possible hotend clog)"
        else:
            msg = ("FlowGuard: %s buffer starved, feed not arriving. %s"
                   % (self.extruder_name, reason))
            hint = self._trailing_fault_hint()
        self._pause_on_fault(msg + hint)

    def _trailing_fault_hint(self):
        if self.prep_state:
            return " (filament tangled upstream)"
        return " (filament runout)"

    def _is_active_printing(self):
        print_stats = self.printer.lookup_object('print_stats', None)
        return print_stats is not None and print_stats.state == "printing"

    def _schedule_auto_load(self):
        if self.auto_load_pending or self.action is not None:
            return
        if self._is_active_printing():
            self.gcode.respond_info(
                "ams lite {} ignored insert during print".format(self.name))
            return
        self.auto_load_pending = True
        self.reactor.register_async_callback(self._auto_load_event)

    def _auto_load_event(self, eventtime):
        self.auto_load_pending = False
        if (not self.prep_state or self.action is not None
                or self._is_active_printing()):
            return
        try:
            moved, reason = self._load_filament(
                self.max_load_distance, self.load_speed, self.accel,
                self.first_load_distance,
                retries=self.load_retry_attempts)
            if reason == REASON_LOAD_FAILED:
                self.gcode.respond_info(
                    ("ams lite {} auto-load failed: buffer compressed "
                     "and the toolhead sensor stayed clear after {} "
                     "push retries").format(
                        self.name, 1 + self.load_retry_attempts))
            if reason == REASON_LENGTH:
                reason = "reach target length"
            self.gcode.respond_info(
                ("ams lite {} {}, load stopped after {:.2f}mm").format(
                    self.name, reason, moved))
            if self.insert_gcode is not None and self._get_toolhead_state():
                self._run_insert_gcode()
        except Exception:
            logging.exception("ams_lite %s auto load failed", self.name)

    def _run_insert_gcode(self):
        try:
            self.gcode.run_script(self.insert_gcode.render() + "\nM400")
        except Exception:
            logging.exception(
                "ams_lite %s insert gcode failed", self.name)

    # ----------------------------------------------------------------
    # Window watchdog (backstop for what FlowGuard cannot see)
    # ----------------------------------------------------------------

    def _fault_detection_enabled(self):
        return (self.filament_check_distance > 0.
                and self.filament_check_adc_threshold > 0.
                and self.adc_sensor is not None)

    def _reset_filament_check(self):
        self.filament_check_end_pos = None
        self.filament_check_start_feed = None
        self.filament_check_accum_adc = 0.
        self._last_check_adc = None
        self._window_samples = 0
        self._window_transitions = 0

    def _get_rail_grace_distance(self):
        """Extrusion allowed past a rail before it is declared a fault.

        Both rails get the tube slack: the extruder can consume a long way
        before the buffer visibly moves, so a shorter grace would false-trip
        as a fault.  rail_grace_mm can raise the floor.
        """
        return max(self.rail_grace_mm, self.tube_slack)

    def _update_filament_check_window(self, current_pos=None, current_adc=None,
                                      eventtime=None):
        if current_pos is None:
            current_pos = self._get_extruder_pos(eventtime)
        if current_pos is not None:
            self.filament_check_end_pos = (
                current_pos + self.filament_check_distance)
            self.filament_check_start_feed = self._manual_axis_pos
            self._last_check_adc = current_adc

    def _restart_filament_check_window(self, current_pos, current_adc):
        self._update_filament_check_window(current_pos, current_adc)
        self.filament_check_accum_adc = 0.
        self._window_samples = 0
        self._window_transitions = 0

    def _filament_check_event(self, eventtime):
        if (not self._fault_detection_enabled()
                or self.action is not None
                or not self.feed_enabled):
            self.fault_timer_state = "Stopped"
            return eventtime + FILAMENT_CHECK_INTERVAL
        self.fault_timer_state = "Running"
        if not self._is_active_printing():
            self._was_printing = False
            self._reset_filament_check()
            self._zone_grace_until = {'advance': None, 'trailing': None}
            return eventtime + FILAMENT_CHECK_INTERVAL
        self._was_printing = True
        extruder_pos = self._get_extruder_pos(eventtime)
        current_adc = self._get_filament_check_adc()
        if extruder_pos is None or current_adc is None:
            return eventtime + FILAMENT_CHECK_INTERVAL
        if not self.prep_state:
            self._pause_on_fault(
                "%s filament runout: prep sensor reports no filament "
                "(s=%.2f, buffer adc %.3f)"
                % (self.extruder_name, self.s, current_adc))
            self._reset_filament_check()
            return eventtime + FILAMENT_CHECK_INTERVAL
        for zone in ('advance', 'trailing'):
            if (self.adc_states[zone]
                    and self._zone_grace_until[zone] is None):
                self._zone_grace_until[zone] = (
                    extruder_pos + self._get_rail_grace_distance())
        # Fast path: pinned at a zone beyond its grace distance. This is the
        # accelerated form of FlowGuard for a hard rail; the relief
        # accumulator above is the general case.
        for zone in ('trailing', 'advance'):
            if (self.adc_states[zone]
                    and self._zone_grace_until[zone] is not None
                    and extruder_pos > self._zone_grace_until[zone]):
                overshoot = extruder_pos - self._zone_grace_until[zone]
                if zone == 'advance':
                    msg = ("%s buffer compressed at rail for %.0f mm of "
                           "extrusion (s=%.2f, adc=%.3f)"
                           % (self.extruder_name, overshoot, self.s,
                              current_adc))
                    msg += " (possible hotend clog)"
                else:
                    msg = ("%s buffer starved at rail for %.0f mm of "
                           "extrusion (s=%.2f, adc=%.3f)"
                           % (self.extruder_name, overshoot, self.s,
                              current_adc))
                    msg += self._trailing_fault_hint()
                self._pause_on_fault(msg)
                self._reset_filament_check()
                return eventtime + FILAMENT_CHECK_INTERVAL
        # Backstop: the adc must show *some* movement over the window. If the
        # buffer sits dead in the middle while the extruder consumes, the
        # path is dead in a way no position sensor can see.
        if (self.filament_check_end_pos is None
                or self._last_check_adc is None
                or self.filament_check_start_feed is None):
            self._restart_filament_check_window(extruder_pos, current_adc)
            return eventtime + FILAMENT_CHECK_INTERVAL
        self._window_samples += 1
        adc_delta = abs(current_adc - self._last_check_adc)
        if adc_delta >= self.filament_check_noise_floor:
            self.filament_check_accum_adc += adc_delta
        self._last_check_adc = current_adc
        if (self.filament_check_accum_adc >= self.filament_check_adc_threshold
                or self._window_transitions > 0):
            self._restart_filament_check_window(extruder_pos, current_adc)
            return eventtime + FILAMENT_CHECK_INTERVAL
        if extruder_pos > self.filament_check_end_pos:
            if self._window_samples < self.filament_check_min_samples:
                self._restart_filament_check_window(extruder_pos, current_adc)
                return eventtime + FILAMENT_CHECK_INTERVAL
            # Only net feeder/extruder mismatch should move the buffer;
            # in steady printing a still ADC is legitimate, not a fault.
            fed_delta = (self._manual_axis_pos
                         - self.filament_check_start_feed)
            ext_delta = (extruder_pos - (self.filament_check_end_pos
                                         - self.filament_check_distance))
            expected_mm = fed_delta - ext_delta
            half_range = max(self.buffer_range_mm * .5, 1e-9)
            expected_x = expected_mm / half_range
            # At a rail a flat window is the rail fast path's job; restart
            # the window so the backstop does not pre-empt it.
            if self.adc_states['advance'] or self.adc_states['trailing']:
                self._restart_filament_check_window(extruder_pos, current_adc)
                return eventtime + FILAMENT_CHECK_INTERVAL
            # Slack budget is spent once per print on flat windows; adding
            # full tube_slack per window would disable the backstop.
            slack_used = min(self._slack_remaining, abs(expected_mm))
            if abs(expected_mm) - slack_used < 0.5 * half_range:
                self._slack_remaining -= slack_used
                self._restart_filament_check_window(extruder_pos, current_adc)
                return eventtime + FILAMENT_CHECK_INTERVAL
            self._slack_remaining = 0.
            if abs(expected_x) < 0.5:
                self._restart_filament_check_window(extruder_pos, current_adc)
                return eventtime + FILAMENT_CHECK_INTERVAL
            msg = ("{} no buffer response after feeding {:.0f} mm "
                   "({:+.0f} mm net vs extruder, measured adc {:.3f} "
                   "vs threshold {:.3f})".format(
                       self.extruder_name, self.filament_check_distance,
                       expected_mm, self.filament_check_accum_adc,
                       self.filament_check_adc_threshold))
            self._pause_on_fault(msg)
            self._restart_filament_check_window(extruder_pos, current_adc)
        return eventtime + FILAMENT_CHECK_INTERVAL

    def _pause_on_fault(self, msg):
        eventtime = self.reactor.monotonic()
        if eventtime < self.min_event_systime:
            return
        if self._pause_inflight or self.fault_reason is not None:
            # One pause per fault episode: re-entering PAUSE from its own
            # park macro trips recursive-PAUSE shutdown.
            return
        if self.printer.is_paused() or self.printer.is_shutdown():
            return
        self.fault_reason = msg
        logging.warning(msg)
        self.gcode.respond_raw("!! %s" % (msg,))
        if not self.pause_on_fault:
            return
        self._pause_inflight = True
        try:
            self.gcode.run_script_from_command("PAUSE")
        except Exception:
            logging.exception(
                "ams_lite %s failed to pause on fault", self.name)
        finally:
            self._pause_inflight = False

    def _get_toolhead_state(self):
        if self.toolhead_sensor is None:
            return self.toolhead_state
        try:
            status = self.toolhead_sensor.get_status(self.reactor.monotonic())
        except Exception:
            logging.exception(
                "ams_lite %s failed reading toolhead sensor", self.name)
            return self.toolhead_state
        self.toolhead_state = bool(status.get('filament_detected', False))
        return self.toolhead_state

    # ----------------------------------------------------------------
    # Stepper plumbing (unchanged from ams_lite_ng)
    # ----------------------------------------------------------------

    def _sync_print_time(self):
        # toolhead.print_time can be seconds ahead after pause/resume;
        # pace against the feeder MCU clock instead.
        est = self.stepper.get_mcu().estimated_print_time(
            self.reactor.monotonic())
        base = est + self.exec_margin
        if self.next_cmd_time < base:
            self.next_cmd_time = base
        if self.next_cmd_time < self._aux_gen_time:
            # Never schedule before steps already handed to the MCU
            self.next_cmd_time = self._aux_gen_time

    def flush_step_generation(self):
        self._sync_print_time()

    def get_position(self):
        return [self._manual_axis_pos, 0., 0., 0.]

    def set_position(self, newpos, homing_axes=""):
        self._manual_axis_pos = float(newpos[0])
        self._trapq_pos = self._manual_axis_pos

    def get_last_move_time(self):
        self._sync_print_time()
        return self.next_cmd_time

    def dwell(self, delay):
        self.next_cmd_time += max(0., delay)

    def get_kinematics(self):
        return self

    def get_steppers(self):
        return [self.stepper]

    def calc_position(self, stepper_positions):
        return [stepper_positions[self.stepper.get_name()], 0., 0.]

    def _set_motor_enable(self, enable):
        self._sync_print_time()
        stepper_enable = self.printer.lookup_object('stepper_enable')
        if hasattr(stepper_enable, 'set_motors_enable'):
            stepper_enable.set_motors_enable(
                [self.stepper.get_name()], enable)
        else:
            motor_enable = stepper_enable.lookup_enable(
                self.stepper.get_name())
            if enable:
                motor_enable.motor_enable(self.next_cmd_time)
            else:
                motor_enable.motor_disable(self.next_cmd_time)
        self._sync_print_time()

    def _append_stream(self, dt, rate, accel):
        """Schedule dt seconds of continuous motion at `rate`, starting
        from the velocity of the last streamed move.

        Zero-start trapezoids (calc_move_time) made the feeder deliver far
        less than the commanded rate: every chunk paid v/accel of accel and
        decel while the schedule only advanced by the chunk's duration, so
        the buffer walked to the rail even while overfeeding.

        Moves carry absolute trapq coordinates (_trapq_pos), so generation
        may span consecutive appends without a position jump.
        """
        dt = float(dt)
        if dt <= 1e-9:
            return 0.
        # Never append behind the generation watermark: itersolve drops
        # it or the step clock goes non-monotonic.
        if self.next_cmd_time > self._aux_gen_time:
            self._gen_steps(self.next_cmd_time)
        if self.next_cmd_time < self._aux_gen_time:
            self.next_cmd_time = self._aux_gen_time
        accel = accel if accel else self.control_accel
        v0 = self._stream_v
        v1 = float(rate)
        if v0 * v1 < 0.:
            # A move cannot cross zero velocity: brake this chunk and let
            # the next one accelerate the other way.
            v1 = 0.
        t_ramp = abs(v1 - v0) / accel
        if t_ramp > dt:
            t_ramp = dt
        v_end = v0 + math.copysign(accel * t_ramp, v1 - v0) if t_ramp else v0
        cruise_t = dt - t_ramp
        moved = (v0 + v_end) * .5 * t_ramp + v_end * cruise_t
        sdir = 1. if v0 + v_end >= 0. else -1.
        if t_ramp > 1e-6:
            m0, m1 = abs(v0), abs(v_end)
            self.trapq_append(
                self.manual_trapq, self.next_cmd_time,
                t_ramp, cruise_t if m1 > 1e-9 else 0., 0.,
                self._trapq_pos, 0., 0., sdir, 0., 0.,
                m0, m1, (m1 - m0) / t_ramp, 0.)
        elif abs(v_end) > 1e-9:
            m1 = abs(v_end)
            self.trapq_append(
                self.manual_trapq, self.next_cmd_time,
                0., cruise_t, 0., self._trapq_pos, 0., 0., sdir, 0., 0.,
                m1, m1, 0., 0.)
        self.next_cmd_time += dt
        self._manual_axis_pos += moved
        self._trapq_pos += moved
        self._stream_v = v_end
        return moved

    def _append_move(self, distance, speed, accel):
        # A standalone move (load/unload) starts from rest; drop any
        # streamed velocity so the next control tick ramps up cleanly.
        self._stream_v = 0.
        if not distance:
            return 0.
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
            distance, speed, accel)
        self.trapq_append(self.manual_trapq, self.next_cmd_time,
                          accel_t, cruise_t, accel_t,
                          self._trapq_pos, 0., 0., axis_r, 0., 0.,
                          0., cruise_v, accel, 0.)
        end_time = self.next_cmd_time + accel_t * 2. + cruise_t
        self.next_cmd_time = end_time
        self._manual_axis_pos += distance
        self._trapq_pos += distance
        # _service_aux_steps pushes these steps itself, so a manual move
        # never reaches the toolhead's flush timer and cannot disturb the
        # head through it.
        return end_time

    # ----------------------------------------------------------------
    # Manual moves (load / unload)
    # ----------------------------------------------------------------

    def _manual_move(self, distance, speed, accel):
        if not distance:
            return
        toolhead = self.toolhead
        self._sync_print_time()
        toolhead.flush_step_generation()
        print_time = toolhead.get_last_move_time()
        move_time = self._submit_manual_move(
            print_time, distance, speed, accel)
        print_time += move_time
        if self.motion_queuing is None:
            self._gen_steps(print_time)
            self.trapq_finalize_moves(
                self.manual_trapq,
                print_time + LARGE_TIME_OFFSET,
                print_time + LARGE_TIME_OFFSET)
            toolhead.note_mcu_movequeue_activity(print_time)
        else:
            self.motion_queuing.note_mcu_movequeue_activity(print_time)
        toolhead.dwell(move_time)
        toolhead.flush_step_generation()
        self._manual_axis_pos += distance
        toolhead.wait_moves()

    def _submit_manual_move(self, movetime, distance, speed, accel):
        # Standalone move starts from rest: forget any streamed velocity so
        # the next control tick ramps up from zero again.
        self._stream_v = 0.
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
            distance, speed, accel)
        self.trapq_append(
            self.manual_trapq, movetime, accel_t, cruise_t, accel_t,
            self._trapq_pos, 0., 0., axis_r, 0., 0.,
            0., cruise_v, accel, 0.)
        self._trapq_pos += distance
        return accel_t + cruise_t + accel_t

    def _drip_update_time(self, toolhead, max_time, drip_completion):
        toolhead.special_queuing_state = "Drip"
        toolhead.need_check_pause = self.reactor.NEVER
        self.reactor.update_timer(toolhead.flush_timer, self.reactor.NEVER)
        toolhead.do_kick_flush_timer = False
        toolhead.lookahead.set_flush_time(BUFFER_TIME_HIGH)
        toolhead.check_stall_time = 0.
        flush_delay = DRIP_TIME + STEPCOMPRESS_FLUSH_TIME
        flush_delay += toolhead.kin_flush_delay

        while toolhead.print_time < max_time:
            if drip_completion.test():
                break
            curtime = self.reactor.monotonic()
            est_print_time = toolhead.mcu.estimated_print_time(curtime)
            wait_time = toolhead.print_time - est_print_time - flush_delay
            if wait_time > 0. and toolhead.can_pause:
                drip_completion.wait(curtime + wait_time)
                continue
            npt = min(toolhead.print_time + DRIP_SEGMENT_TIME, max_time)
            toolhead.note_mcu_movequeue_activity(
                npt + toolhead.kin_flush_delay)
            toolhead._advance_move_time(npt)
            # The toolhead flush no longer generates aux steps, so each
            # drip segment must generate its own up to the advanced time.
            self._gen_steps(npt)

    def _perform_drip_move_to(self, target, speed, accel, drip_completion):
        self._sync_print_time()
        toolhead = self.toolhead
        start_axis_pos = self._manual_axis_pos
        distance = target - start_axis_pos
        if not distance:
            return 0., toolhead.get_last_move_time()

        start_time = self.next_cmd_time
        move_time = self._submit_manual_move(
            start_time, distance, speed, accel)
        max_time = start_time + move_time
        end_time = max_time
        if self.motion_queuing is None:
            self._drip_update_time(toolhead, max_time, drip_completion)
            end_time = toolhead.print_time
            self.reactor.update_timer(toolhead.flush_timer,
                                      self.reactor.NOW)
            toolhead.flush_step_generation()
            self.trapq_finalize_moves(self.manual_trapq,
                                      self.reactor.NEVER, 0)
            move_ratio = 1.
            if move_time > 0.:
                move_ratio = max(0., min(1.,
                    (end_time - start_time) / move_time))
            actual_delta = distance * move_ratio
            new_pos = start_axis_pos + actual_delta
            # Resync both the stepper kinematics and the trapq coordinate
            # after a partially executed drip move (the queue was wiped).
            self.stepper.set_position([new_pos, 0., 0.])
            self._manual_axis_pos = new_pos
            self._trapq_pos = new_pos
        else:
            self.motion_queuing.drip_update_time(
                start_time, max_time, drip_completion)
            self._manual_axis_pos = target
            self._trapq_pos = target
        self._sync_print_time()
        return abs(self._manual_axis_pos - start_axis_pos), end_time

    def _calc_endstop_rest_time(self, distance, speed, accel):
        _axis_r, accel_t, cruise_t, _cruise_v = calc_move_time(
            distance, speed, accel)
        move_time = accel_t * 2. + cruise_t
        step_dist = self.stepper.get_step_dist()
        max_steps = abs(distance) / step_dist if step_dist else 0.
        if max_steps <= 0. or move_time <= 0.:
            return ENDSTOP_MIN_REST_TIME
        return move_time / max_steps

    def _move_until_stops(self, distance, speed, accel, mcu_stops=None,
                          adc_stops=None, poll_stops=None):
        mcu_stops = mcu_stops or []
        adc_stops = adc_stops or []
        poll_stops = poll_stops or []
        if not distance:
            return 0., REASON_LENGTH
        self._sync_print_time()
        toolhead = self.toolhead
        toolhead.flush_step_generation()
        print_time = toolhead.get_last_move_time()
        completions = []
        active_mcu_stops = []
        active_adc_stops = []
        active_poll_stops = []
        rest_time = self._calc_endstop_rest_time(distance, speed, accel)

        for reason, endstop_data, triggered in mcu_stops:
            mcu_endstop, endstop_name = endstop_data
            completion = mcu_endstop.home_start(
                print_time, ENDSTOP_SAMPLE_TIME, ENDSTOP_SAMPLE_COUNT,
                rest_time, triggered=triggered)
            completions.append(completion)
            active_mcu_stops.append(
                (reason, mcu_endstop, endstop_name, completion))

        for reason, sensor_name, triggered in adc_stops:
            completion = self._register_adc_waiter(sensor_name, triggered)
            completions.append(completion)
            active_adc_stops.append((reason, completion))

        for reason, stop_check in poll_stops:
            completion = self._register_poll_waiter(stop_check)
            completions.append(completion)
            active_poll_stops.append((reason, completion))

        if not completions:
            self._manual_move(distance, speed, accel)
            return abs(distance), REASON_LENGTH

        drip_completion = AmsLiteAnyCompletion(self.reactor, completions)
        target = self._manual_axis_pos + distance
        moved = 0.
        end_time = print_time
        reason = None
        error = None
        try:
            toolhead.dwell(HOMING_START_DELAY)
            self._sync_print_time()
            try:
                moved, end_time = self._perform_drip_move_to(
                    target, speed, accel, drip_completion)
            except self.printer.command_error as e:
                error = "Error during ams_lite move: %s" % (str(e),)
            finally:
                try:
                    end_time = toolhead.get_last_move_time()
                except Exception:
                    pass
                for stop_reason, mcu_endstop, name, _completion in (
                        active_mcu_stops):
                    try:
                        trigger_time = mcu_endstop.home_wait(end_time)
                    except self.printer.command_error as e:
                        if error is None:
                            error = "Error during ams_lite %s: %s" % (
                                name, str(e))
                        continue
                    if trigger_time > 0. and reason is None:
                        reason = stop_reason
            for stop_reason, completion in (
                    active_adc_stops + active_poll_stops):
                if completion.test():
                    result = completion.wait()
                    if result and reason is None:
                        if isinstance(result, str):
                            reason = result
                        else:
                            reason = stop_reason
        finally:
            for _reason, completion in active_adc_stops:
                self._unregister_adc_waiter(completion)
                if not completion.test():
                    completion.complete(False)
            for _reason, completion in active_poll_stops:
                if not completion.test():
                    completion.complete(False)
        if error is not None:
            raise self.printer.command_error(error)
        return moved, reason or REASON_LENGTH

    def _start_manual_action(self, action):
        if self.action is not None:
            raise self.printer.command_error(
                "ams_lite {} is already {}".format(
                    self.name, self.action))
        if self._is_active_printing():
            raise self.printer.command_error(
                "Cannot {} ams_lite {} while printing".format(
                    action, self.name))
        self.action = action
        self._move_debt = 0.
        # A manual load/unload takes over the path: stop pause-coasting so
        # it cannot fight the manual moves (e.g. feed after an unload).
        self._coast = False
        self._coasting = False
        self._idle_following = False
        self._set_motor_enable(True)

    def _finish_manual_action(self):
        self.action = None

    def _load_stop_reason(self):
        if self._get_toolhead_state():
            return REASON_TOOLHEAD_SENSOR
        if self.adc_states['advance']:
            return REASON_BUFFER_COMPRESSED
        return None

    def _remaining_move_until_load_stop(self, distance, speed, accel):
        adc_stops = []
        poll_stops = []
        if self.toolhead_sensor is not None:
            poll_stops.append(
                (REASON_TOOLHEAD_SENSOR, self._load_stop_reason))
        if self.adc_thresholds['advance'] is not None:
            adc_stops.append((REASON_BUFFER_COMPRESSED, 'advance', True))
        return self._move_until_stops(
            distance, speed, accel, adc_stops=adc_stops,
            poll_stops=poll_stops)

    def _load_push(self, speed, accel):
        # Extra feed after the buffer compresses (so the filament can
        # reach the toolhead) and again once the toolhead triggers (so
        # the extruder can grab the filament). Returns the mm fed.
        if not self.load_push_mm:
            return 0.
        self._manual_move(self.load_push_mm, speed, accel)
        return self.load_push_mm

    def _wait_for_toolhead(self):
        # Give the toolhead sensor up to LOAD_SETTLE_TIME to trigger
        # after a push, polling so a trigger ends the wait early
        # instead of idling out the whole window.
        deadline = self.reactor.monotonic() + LOAD_SETTLE_TIME
        while True:
            if self._get_toolhead_state():
                return True
            now = self.reactor.monotonic()
            if now >= deadline:
                return False
            self.reactor.pause(min(now + 0.1, deadline))

    def _load_with_retries(self, moved, speed, accel, retries,
                           attempt_distance):
        # Retry cycles: feed to compression, push, wait for toolhead;
        # compression alone is not failure. No toolhead sensor: compression is success.
        attempts = 1 + max(0, retries)
        for attempt in range(attempts):
            attempt_moved, attempt_reason = self._remaining_move_until_load_stop(
                attempt_distance, speed, accel)
            moved += attempt_moved
            if self._get_toolhead_state():
                moved += self._load_push(speed, accel)
                return moved, REASON_TOOLHEAD_SENSOR
            if attempt_reason == REASON_LENGTH:
                # Attempt distance spent without compression or a
                # toolhead trigger: fail at once, do not retry.
                break
            if self.toolhead_sensor is None:
                return moved, REASON_BUFFER_COMPRESSED
            # Compressed: push further, then wait for the sensor.
            moved += self._load_push(speed, accel)
            if self._wait_for_toolhead():
                moved += self._load_push(speed, accel)
                return moved, REASON_TOOLHEAD_SENSOR
            if attempt + 1 >= attempts:
                break
            if self.load_retry_retract_mm:
                self._manual_move(-abs(self.load_retry_retract_mm),
                                  speed, accel)
                moved -= abs(self.load_retry_retract_mm)
        self._load_failed = True
        return moved, REASON_LOAD_FAILED

    def _unload_toolhead_no_filament(self):
        if self.toolhead_sensor is not None and not self._get_toolhead_state():
            return REASON_TOOLHEAD_SENSOR
        return None

    def _unload_adc_above_trailing(self):
        if (self.adc_sensor is not None
                and self.adc_thresholds['trailing'] is not None):
            above = ((self.adc_sensor.last_value
                      > self.adc_thresholds['trailing'])
                     if self.reversed else
                     (self.adc_sensor.last_value
                      < self.adc_thresholds['trailing']))
            if above:
                # Wall time, not toolhead.print_time: print_time sits at
                # the queued move end and does not advance during the
                # drip move, so the retreat distance never accrued.
                current_time = self.reactor.monotonic()
                if self._adc_trailing_trigger_time is None:
                    self._adc_trailing_trigger_time = current_time
                elif ((current_time - self._adc_trailing_trigger_time)
                      * self._unload_move_speed
                      >= self.unload_adc_retreat_distance):
                    return REASON_TRAILING_ADC
            else:
                self._adc_trailing_trigger_time = None
        return None

    def _unload_prep_released(self):
        if not self.prep_state:
            return REASON_PREP_SENSOR
        return None

    def _remaining_move_until_unload_stop(self, distance, speed, accel,
                                          stop_mode=''):
        poll_stops = []
        self._adc_trailing_trigger_time = None
        self._unload_move_speed = speed
        if stop_mode == 'TOOLHEAD' and self.toolhead_sensor is not None:
            poll_stops.append(
                (REASON_TOOLHEAD_SENSOR, self._unload_toolhead_no_filament))
        if (stop_mode == 'ADC' and self.adc_sensor is not None
                and self.adc_thresholds['trailing'] is not None):
            poll_stops.append(
                (REASON_TRAILING_ADC, self._unload_adc_above_trailing))
        if not stop_mode and self.prep_state:
            poll_stops.append(
                (REASON_PREP_SENSOR, self._unload_prep_released))
        if not poll_stops:
            self._manual_move(-abs(distance), speed, accel)
            return abs(distance), REASON_LENGTH
        return self._move_until_stops(
            -abs(distance), speed, accel, poll_stops=poll_stops)

    def _load_filament(self, distance, speed, accel, first_move=0.,
                       retries=0):
        self._start_manual_action("loading")
        try:
            self._load_failed = False
            moved = 0.
            reason = self._load_stop_reason()
            first_move = min(max(0., first_move), distance)
            if reason is None and first_move:
                self._manual_move(first_move, speed*2, accel)
                moved += first_move
                reason = self._load_stop_reason()
            if retries > 0 and reason in (None, REASON_BUFFER_COMPRESSED):
                # Manual LOAD (retries=0) is a single sensor-stopped move;
                # compression without toolhead trigger is not a load.
                moved, reason = self._load_with_retries(
                    moved, speed, accel, retries,
                    max(0., distance - moved))
            elif reason is None and moved < distance:
                extra_moved, reason = self._remaining_move_until_load_stop(
                    distance - moved, speed, accel)
                moved += extra_moved
            if reason is None:
                reason = REASON_LENGTH
            if reason in (REASON_TOOLHEAD_SENSOR, REASON_BUFFER_COMPRESSED):
                self.loaded = True
            return moved, reason
        finally:
            self._finish_manual_action()

    def _refuse_cold_unload(self):
        # Refuse cold unload before anything moves; unreadable heater
        # temperature skips the guard.
        try:
            heater = self.extruder_obj.get_heater()
            temp, _target = heater.get_temp(self.reactor.monotonic())
        except Exception:
            return
        min_temp = heater.min_extrude_temp
        if temp is not None and temp < min_temp:
            raise self.printer.command_error(
                "ams_lite %s: extruder at %.1fC, refusing unload "
                "(heat to %.1fC first)" % (self.name, temp, min_temp))

    def _drain_toolhead_queue(self):
        # Drain the toolhead queue before the feeder pull, or the axes
        # fight and kink the filament. Lead loop covers paused prints.
        if self.toolhead is None:
            return
        if self._toolhead_dripping():
            logging.info("ams_lite %s: skipping queue drain, toolhead is "
                         "dripping", self.name)
            return
        paused = False
        try:
            paused = bool(self.printer.is_paused())
        except Exception:
            pass
        lead = 0.
        try:
            lead = (self.toolhead.print_time
                    - self.toolhead.mcu.estimated_print_time(
                        self.reactor.monotonic()))
        except Exception:
            pass
        logging.info("ams_lite %s: draining toolhead queue (lead %.2fs, "
                     "paused=%d)", self.name, lead, int(paused))
        try:
            self.toolhead.wait_moves()
        except Exception:
            logging.exception(
                "ams_lite %s: toolhead wait_moves failed, falling back to "
                "the lead loop", self.name)
        deadline = self.reactor.monotonic() + self.queue_drain_timeout
        while True:
            eventtime = self.reactor.monotonic()
            try:
                lead = (self.toolhead.print_time
                        - self.toolhead.mcu.estimated_print_time(eventtime))
            except Exception:
                break
            if lead <= 0.:
                break
            if eventtime >= deadline:
                logging.info("ams_lite %s: queue still %.2fs ahead after "
                             "%.1fs, continuing", self.name, lead,
                             self.queue_drain_timeout)
                break
            self.reactor.pause(min(eventtime + 0.05, deadline))
        logging.info("ams_lite %s: queue drained, taking over the path",
                     self.name)

    def _unload_filament(self, distance, speed, accel, stop_mode=''):
        # Feeder-only: the UNLOAD_FILAMENT macro owns the extruder
        # retract and calls AMS_LITE_UNLOAD for the feeder pull.
        self._refuse_cold_unload()
        self._drain_toolhead_queue()
        self._start_manual_action("unloading")
        try:
            moved, reason = self._remaining_move_until_unload_stop(
                distance, speed, accel, stop_mode)
            self.loaded = self._get_toolhead_state()
            return moved, reason
        finally:
            self._finish_manual_action()

    # ----------------------------------------------------------------
    # GCODE commands
    # ----------------------------------------------------------------

    cmd_AMS_LITE_LOAD_help = (
        "Load ams lite filament until toolhead sensor or buffer "
        "compression")
    def cmd_AMS_LITE_LOAD(self, gcmd):
        distance = gcmd.get_float('LENGTH', above=0.)
        speed = gcmd.get_float('SPEED', self.load_speed, above=0.)
        moved, reason = self._load_filament(distance, speed, self.accel)
        gcmd.respond_info(
            "ams lite {} load stopped after {:.2f}mm ({})".format(
                self.name, moved, reason))

    cmd_AMS_LITE_UNLOAD_help = (
        "Unload ams lite filament: LENGTH sets the distance, otherwise "
        "unload_length is retracted blind; STOP=TOOLHEAD stops when the "
        "toolhead sensor clears; STOP=ADC stops when the buffer reaches "
        "the drained rail")
    def cmd_AMS_LITE_UNLOAD(self, gcmd):
        length = gcmd.get_float('LENGTH', None, above=0.)
        speed = gcmd.get_float('SPEED', self.unload_speed, above=0.)
        stop = gcmd.get('STOP', '').upper()
        if stop not in ('', 'TOOLHEAD', 'ADC'):
            raise gcmd.error("STOP must be TOOLHEAD or ADC")
        if length is None:
            length = gcmd.get_float(
                'MAX_LENGTH', self.unload_length, above=0.)
        moved, reason = self._unload_filament(length, speed, self.accel,
                                              stop_mode=stop)
        gcmd.respond_info(
            "ams lite {} unload stopped after {:.2f}mm ({})".format(
                self.name, moved, reason))

    cmd_AMS_LITE_QUERY_help = "Report ams lite hare state"
    def cmd_AMS_LITE_QUERY(self, gcmd):
        st = self.get_status(self.reactor.monotonic())
        gcmd.respond_info(
            "ams_lite {name}:\n"
            "  prep={prep} toolhead={toolhead} buffer={buffer} "
            "loaded={loaded} state={state}\n"
            "  s={s:.3f} ({cls}) adc={adc} mid={mid:.3f}\n"
            "  ratio c={c:.4f} (+-{std:.4f}) cmd={ccmd:.4f} "
            "ref={cref:.4f} ext_rate={erate:.1f}mm/s\n"
            "  feed={feed} rate={rate:.1f}mm/s move={move:.2f}mm "
            "priming={priming}\n"
            "  flowguard={fg} armed={armed} level={level:.2f} "
            "fill_relief={fr:.1f}mm drain_relief={dr:.1f}mm\n"
            "  fault={fault} reason={reason}".format(
                name=self.name,
                prep=st['prep'], toolhead=st['toolhead'],
                buffer=st['buffer'], loaded=st['loaded'],
                state=st['state'], s=st['s'], cls=st['s_class'],
                adc="None" if st['adc'] is None
                else "{:.3f}".format(st['adc']),
                mid=self.analog_mid,
                c=st['ratio'], std=st['ratio_std'],
                ccmd=st['ratio_cmd'], cref=st['ratio_ref'],
                erate=st['extruder_rate'],
                feed=st['feed_enabled'], rate=st['feed_rate'],
                move=st['last_move_length'], priming=st['priming'],
                fg=st['flowguard_enabled'], armed=st['flowguard_armed'],
                level=st['flowguard_level'],
                fr=st['flowguard_fill_relief'],
                dr=st['flowguard_drain_relief'],
                fault=st['fault_timer'],
                reason="None" if st['fault_reason'] is None
                else st['fault_reason']))

    cmd_AMS_LITE_FEED_help = (
        "Enable or disable the sync feedback controller")
    def cmd_AMS_LITE_FEED(self, gcmd):
        enable = bool(gcmd.get_int('ENABLE', 1, minval=0, maxval=1))
        self.feed_enabled = enable
        if enable:
            self._move_debt = 0.
        gcmd.respond_info("ams_lite {} feeding {}".format(
            self.name, "enabled" if enable else "disabled"))

    cmd_AMS_LITE_CALIBRATE_help = (
        "Sample the buffer at its two rails and derive the analog_* "
        "parameters (buffer must be free to move)")
    def cmd_AMS_LITE_CALIBRATE(self, gcmd):
        if self.adc_sensor is None:
            raise gcmd.error(
                "ams_lite {} has no hall_pin".format(self.name))
        if self.action is not None:
            raise gcmd.error(
                "ams_lite {} is busy ({})".format(
                    self.name, self.action))
        move = gcmd.get_float('MOVE', 120., minval=10., maxval=200.)
        speed = 8.0
        sign = 1. if gcmd.get_int('REVERSE', 0) else -1.

        def avg(n=10, dwell=0.1):
            acc = self._get_filament_check_adc()
            if acc is None:
                return None
            for _ in range(max(1, n - 1)):
                self.reactor.pause(self.reactor.monotonic() + dwell)
                raw = self._get_filament_check_adc()
                if raw is None:
                    return None
                acc += 0.1 * (raw - acc)
            return acc

        def seek(direction):
            # Step until the adc stops changing: the buffer is at its
            # rail. MOVE caps the travel per direction.
            prev = avg(5, 0.05)
            if prev is None:
                return None
            still = 0
            travelled = 0.
            while travelled < move:
                self._manual_move(direction * 2., speed,
                                  self.control_accel)
                travelled += 2.
                cur = avg(5, 0.05)
                if cur is None:
                    return None
                if abs(cur - prev) < 0.003:
                    still += 1
                    if still >= 2:
                        break
                else:
                    still = 0
                prev = cur
            return avg()

        self._start_manual_action("calibrating")
        try:
            self.gcode.respond_info(
                "ams_lite %s: seeking rest position" % (self.name,))
            rest = seek(sign)
            self.gcode.respond_info(
                "ams_lite %s: seeking compression" % (self.name,))
            other = seek(-sign)
            if rest is None or other is None:
                raise gcmd.error("could not read the hall sensor")
            hi = max(rest, other)
            lo = min(rest, other)
            if (hi - lo) < 0.02:
                raise gcmd.error(
                    "buffer barely moved (adc %.3f -> %.3f); check that the "
                    "filament is gripped and the buffer is free" % (rest, other))
            self.gcode.respond_info(
                "ams_lite %s calibration:\n"
                "  analog_max_compression: %.4f\n"
                "  analog_max_tension:     %.4f\n"
                "Restart klipper after updating the config."
                % (self.name, other, rest))
        finally:
            self._finish_manual_action()

    cmd_AMS_LITE_TUNE_help = (
        "Adjust the sync feedback controller at runtime")
    def cmd_AMS_LITE_TUNE(self, gcmd):
        if gcmd.get_float('NEUTRAL', None) is not None:
            raise gcmd.error(
                "analog_neutral_point was removed: the operating point "
                "is fixed at the midpoint of the two analog_* rails")
        kp = gcmd.get_float('KP', None, minval=0.)
        kd = gcmd.get_float('KD', None, minval=0.)
        tau = gcmd.get_float('TAU', None, minval=0.2)
        deadband = gcmd.get_float('DEADBAND', None, minval=0., maxval=1.)
        fb_limit = gcmd.get_float('FB_LIMIT', None, above=0.)
        tick = gcmd.get_float('TICK', None, minval=0.02, maxval=1.)
        max_feed = gcmd.get_float('FEED_SPEED', None, above=0.)
        max_retract = gcmd.get_float('RETRACT_RATE', None, minval=0.)
        max_step = gcmd.get_float('MAX_STEP', None, above=0.)
        travel = gcmd.get_float('RANGE_MM', None, above=0.)
        if kp is not None:
            self.kp = kp
        if kd is not None:
            self.kd = kd
        if tau is not None:
            self.buffer_tau = tau
        if deadband is not None:
            self.deadband_x = deadband
        if fb_limit is not None:
            self.buffer_fb_limit = fb_limit
        if tick is not None:
            self.control_tick = tick
        if max_feed is not None:
            self.max_feed_speed = max_feed
        if max_retract is not None:
            self.max_retract_rate = max_retract
        if max_step is not None:
            self.max_step_length = max_step
        if travel is not None:
            self.buffer_range_mm = travel
            self.k_per_mm = 2.0 / travel
        gcmd.respond_info(
            "ams_lite {} tune: kp={:.2f} kd={:.3f} "
            "tau={:.2f}s deadband={:.3f} fb_limit={:.1f}mm/s "
            "tick={:.3f}s feed={:.1f}mm/s retract={:.1f}mm/s "
            "max_step={:.1f}mm range={:.1f}mm".format(
                self.name, self.kp, self.kd,
                self.buffer_tau, self.deadband_x, self.buffer_fb_limit,
                self.control_tick, self.max_feed_speed,
                self.max_retract_rate, self.max_step_length,
                self.buffer_range_mm))

    cmd_AMS_LITE_FLOWGUARD_help = (
        "Enable/disable FlowGuard or adjust its trip threshold")
    def cmd_AMS_LITE_FLOWGUARD(self, gcmd):
        enable = gcmd.get_int('ENABLE', None, minval=0, maxval=1)
        relief = gcmd.get_float('MAX_RELIEF', None, above=0.)
        arm = gcmd.get_float('ARM_BAND', None, minval=0., maxval=1.)
        extreme = gcmd.get_float('EXTREME_X', None, minval=0.5, maxval=1.)
        clear = gcmd.get_int('CLEAR', 0, minval=0, maxval=1)
        if enable is not None:
            self.flowguard_enabled = bool(enable)
        if relief is not None:
            self.flowguard_max_relief = relief
            self.flowguard.max_relief = relief
        if arm is not None:
            self.flowguard_arm_band = arm
        if extreme is not None:
            self.flowguard_extreme_x = extreme
            self.flowguard.extreme_x = extreme
        if clear:
            self.flowguard.reset()
            self._trip = None
            self._flowguard_armed = False
            self.fault_reason = None
        st = self.flowguard.status()
        gcmd.respond_info(
            "ams_lite {} flowguard: enabled={} armed={} "
            "max_relief={:.1f}mm extreme_x={:.2f} arm_band={:.2f} "
            "level={:.2f} fill_relief={:.1f}mm drain_relief={:.1f}mm "
            "trip={}".format(
                self.name, self.flowguard_enabled, self._flowguard_armed,
                self.flowguard_max_relief, self.flowguard_extreme_x,
                self.flowguard_arm_band, st['level'], st['fill_relief'],
                st['drain_relief'], st['trigger']))

    cmd_AMS_LITE_SYNC_FEEDBACK_help = (
        "Control the sync feedback loop: NEUTRALISE the buffer, RESET the "
        "learned ratio, or force a re-prime")
    def cmd_AMS_LITE_SYNC_FEEDBACK(self, gcmd):
        enable = gcmd.get_int('ENABLE', None, minval=0, maxval=1)
        neutralise = gcmd.get_int('NEUTRALISE', 0, minval=0, maxval=1)
        reset = gcmd.get_int('RESET', 0, minval=0, maxval=1)
        prime = gcmd.get_int('PRIME', 0, minval=0, maxval=1)
        if enable is not None:
            self.feed_enabled = bool(enable)
        if reset:
            # Re-inflate p11 so the filter can learn a new gain; drop the
            # cached good gain so print start does not restore it.
            self.kf.reset(g0=self.kf_g0, x0=self.s, p_c0=KF_P_C0)
            self._g_good = self.kf_g0
            self.c_ref = self.kf.ratio
            self.flowguard.reset()
            self._trip = None
            self._flowguard_armed = False
        if neutralise:
            if self.action is not None:
                raise gcmd.error(
                    "ams_lite {} is busy ({})".format(
                        self.name, self.action))
            self._start_manual_action("neutralising")
            try:
                moved, ok = self.adjust_buffer_tension(
                    target_x=self.prime_target_x)
            finally:
                self._finish_manual_action()
            gcmd.respond_info(
                "ams_lite {} neutralise {} after {:.1f}mm, s={:.2f}"
                .format(self.name, "ok" if ok else "gave up", moved, self.s))
        if prime:
            self._priming = True
            self._prime_moved = 0.
            self._prime_net_moved = 0.
            self._prime_start_time = self.reactor.monotonic()
            self._prime_start_s = self.s
            self._prime_from_rail = (
                self.buffer_spring_state_num is not None
                and self._vstate == self.buffer_spring_state_num)
            gcmd.respond_info(
                "ams_lite {} re-prime queued".format(self.name))
        gcmd.respond_info(
            "ams_lite {}: feed={} ratio={:.4f} s={:.3f} "
            "range={:.1f}mm".format(
                self.name, self.feed_enabled, self.kf.ratio, self.s,
                self.buffer_range_mm))

    cmd_AMS_LITE_SET_FILAMENT_CHECK_help = (
        "Set ams lite hare filament check distance")
    def cmd_AMS_LITE_SET_FILAMENT_CHECK(self, gcmd):
        distance = gcmd.get_float('DISTANCE', None, minval=0.)
        if distance is not None:
            self.filament_check_distance = distance
            self._validate_check_distance()
        gcmd.respond_info(
            "ams_lite {} filament check distance set to {:.2f}mm "
            "(ADC threshold {:.3f})".format(
                self.name, self.filament_check_distance,
                self.filament_check_adc_threshold))

    # ----------------------------------------------------------------
    # Status
    # ----------------------------------------------------------------

    def get_status(self, eventtime):
        adc_value = self._get_filament_check_adc()
        distance_to_fault = None
        if self.filament_check_end_pos is not None:
            extruder_pos = self._get_extruder_pos(eventtime)
            if extruder_pos is not None:
                distance_to_fault = (
                    self.filament_check_end_pos - extruder_pos)
        s = self.s
        if s > self.deadband_x:
            s_class = "filling"
        elif s < -self.deadband_x:
            s_class = "draining"
        else:
            s_class = "neutral"
        fg = self.flowguard.status()
        return {
            'extruder': self.extruder_name,
            'prep': bool(self.prep_state),
            'toolhead': bool(self._get_toolhead_state()),
            'buffer': self._get_active_buffer_state(),
            'loaded': bool(self.loaded),
            'load_failed': bool(self._load_failed),
            'state': self.action or 'idle',
            'feed_enabled': bool(self.feed_enabled),
            'fault_timer': self.fault_timer_state,
            'fault_reason': self.fault_reason,
            'coasting': bool(self._coasting and not self._idle_following),
            'idle_follow': bool(self._idle_following),
            'fault_detection_enabled': self._fault_detection_enabled(),
            'filament_check_distance': self.filament_check_distance,
            'filament_check_adc_threshold':
                self.filament_check_adc_threshold,
            'filament_check_accum_adc': self.filament_check_accum_adc,
            'adc': adc_value,
            's': s,
            's_class': s_class,
            'analog_mid': self.analog_mid,
            'analog_max_compression': self.analog_max_compression,
            'analog_max_tension': self.analog_max_tension,
            'buffer_spring_state': self.buffer_spring_state,
            'ratio': self.kf.ratio,
            'ratio_std': self.kf.std_ratio(),
            'ratio_cmd': self.c_cmd,
            'ratio_ref': self.c_ref,
            'extruder_rate': self._ext_rate,
            'priming': bool(self._priming),
            'flowguard_enabled': bool(self.flowguard_enabled),
            'flowguard_armed': bool(self._flowguard_armed),
            'flowguard_trip': fg['trigger'],
            'flowguard_level': fg['level'],
            'flowguard_fill_relief': fg['fill_relief'],
            'flowguard_drain_relief': fg['drain_relief'],
            'flowguard_max_relief': self.flowguard_max_relief,
            'feed_rate': self._last_rate,
            'last_move_length': self._last_move_len,
            'feeder_position': self._manual_axis_pos,
            'distance_to_fault': distance_to_fault,
            'tube_slack': self.tube_slack,
            'watchdog_slack_remaining': self._slack_remaining,
            'buffer_range_mm': self.buffer_range_mm,
            'action': self.action,
            'dripping': bool(self._toolhead_dripping()),
            'next_cmd_time': self.next_cmd_time,
            'aux_gen_time': self._aux_gen_time,
        }

def load_config_prefix(config):
    return AmsLite(config)
