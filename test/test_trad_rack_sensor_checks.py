"""Trad Rack lane change checks with the bowden encoder, bowden switch,
toolhead sensor and Belay (bowden_encoder_pin, bowden_switch_sensor,
check_toolhead_clear_before_load, toolhead_load_retries, belay)."""

from types import SimpleNamespace

import pytest

from klippy.extras import trad_rack


class CommandError(Exception):
    pass


TOOLHEAD_SENSOR = [("toolhead endstop", "toolhead_fil_sensor")]
SELECTOR_SENSOR = [("selector endstop", "stepper_tr_fil_driver")]
MM_PER_EDGE = 2.88


class World:
    """The filament as the sensors see it.

    fractions: per motion (homing move or move, in order), the share of the
    commanded distance that really moves at the encoder (default 1.0).
    homings: per homing move, the distance after which its sensor changes
    state (returns there), or None for no change (full move, then error).
    """

    def __init__(self):
        self.pos = 0.0
        self.encoder_mm = 0.0
        self.fractions = []
        self.homings = []
        self.motions = []
        self.extruder_pos = 0.0

    def drive(self, delta, kind):
        fraction = self.fractions.pop(0) if self.fractions else 1.0
        self.encoder_mm += abs(delta) * fraction
        self.pos += delta
        self.motions.append((kind, delta, fraction))


class FakeEncoder:
    def __init__(self, world):
        self.world = world
        self.mm_per_edge = MM_PER_EDGE

    @property
    def edges(self):
        return int(self.world.encoder_mm / MM_PER_EDGE)

    def distance_since(self, mark):
        return (self.edges - mark) * MM_PER_EDGE


@pytest.fixture
def world():
    return World()


@pytest.fixture
def rack(monkeypatch, world):
    events = []
    rack = trad_rack.TradRack.__new__(trad_rack.TradRack)
    rack.events = events
    rack.world = world
    rack.printer = SimpleNamespace(
        command_error=CommandError,
        send_event=lambda event, *args: events.append(("event", event)),
    )
    rack.reactor = SimpleNamespace(
        monotonic=lambda: 0.0,
        pause=lambda t: None,
        register_callback=lambda cb: cb(0.0),
    )
    rack.gcode = SimpleNamespace(
        respond_info=lambda msg: events.append(("info", msg)),
        run_script=lambda script: events.append(("script", script)),
    )
    heater = SimpleNamespace(cold_extrude=False, can_extrude=True)

    def set_cold_extrude(cold_extrude, min_extrude_temp):
        heater.cold_extrude = bool(cold_extrude)
        events.append(("cold extrude", heater.cold_extrude))

    heater.set_cold_extrude = set_cold_extrude
    rack.heater = heater
    rack.toolhead = SimpleNamespace(
        wait_moves=lambda: None,
        get_extruder=lambda: SimpleNamespace(get_heater=lambda: heater),
    )
    last_move = SimpleNamespace(min_move_t=0.5)
    rack.tr_toolhead = SimpleNamespace(
        wait_moves=lambda: None,
        get_last_move_time=lambda: 0.0,
        get_position=lambda: [0.0, world.pos, 0.0, 0.0],
        move=lambda pos, speed: world.drive(pos[1] - world.pos, "move"),
        dwell=lambda t: None,
        lookahead=SimpleNamespace(get_last=lambda: last_move),
        move_queue=SimpleNamespace(get_last=lambda: last_move),
    )

    class SyncManager:
        synced = None

        def sync_extruder_to_fil_driver(self):
            self.synced = "extruder"

        def sync_fil_driver_to_extruder(self):
            self.synced = "fil driver"

        def unsync(self):
            self.synced = None

        def reset_fil_driver(self):
            pass

    rack.extruder_sync_manager = SyncManager()
    rack.selector_sensor = SimpleNamespace(set_active=lambda active: None)
    rack.pre_unload_macro = SimpleNamespace(run_gcode=lambda gcmd: None)
    rack.post_unload_macro = SimpleNamespace(run_gcode=lambda gcmd: None)
    rack.pre_load_macro = SimpleNamespace(
        run_gcode=lambda gcmd: events.append(("pre load",))
    )

    def purge(gcmd):
        events.append(("post load",))
        world.extruder_pos += rack.purge_length
        world.drive(rack.purge_length, "purge")

    rack.toolhead_sensor_macro = None
    rack.toolhead_sensor_gcode_dist = 0.0
    rack.purge_length = 0.0
    rack.post_load_macro = SimpleNamespace(run_gcode=purge)
    rack.toolhead_fil_endstops = TOOLHEAD_SENSOR
    rack.fil_driver_endstops = SELECTOR_SENSOR
    rack.toolhead_tail_sensor = None
    rack.load_with_toolhead_sensor = True
    rack.unload_with_toolhead_sensor = True
    rack.unload_requires_heat = True
    rack.cold_unload_moves_extruder = False
    rack._cold_extrude_restore = None
    rack.fil_homing_lengths = {"unload toolhead": 50.0, "bowden load": 300.0}
    rack.fil_homing_retract_dist = 20.0
    rack.toolhead_sense_speed = 20.0
    rack.toolhead_unload_length = 0.0
    rack.toolhead_unload_speed = 20.0
    rack.bowden_load_length = 1200.0
    rack.bowden_unload_length = 800.0
    rack.extruder_load_length = 42.5
    rack.hotend_load_length = 10.0
    rack.extruder_load_speed = 20.0
    rack.hotend_load_speed = 7.0
    rack.spool_pull_speed = 60.0
    rack.buffer_pull_speed = 100.0
    rack.tail_purge_speed = 4.0
    rack.tail_purge_length = None
    rack.tail_purge_chunk = 50.0
    rack.target_toolhead_homing_dist = 10.0
    rack.servo_wait = 0.2
    rack.sync_to_extruder = True
    rack.bowden_load_calibrated = True
    rack.bowden_unload_calibrated = True
    rack.ignore_next_unload_length = False
    rack.log_bowden_lengths = False
    rack.bowden_load_length_filter = SimpleNamespace(
        update=lambda length: length, get_entry_count=lambda: 1
    )
    rack._save_bowden_length = lambda *args: None
    rack.tail_lane = None
    rack.curr_lane = 1
    rack.active_lane = 1
    rack.next_lane = None
    rack.next_tool = None
    rack.retry_lane = None
    rack.selector_pos_uncertain = False
    rack.lane_count = 5
    rack.lanes_buffered = [False] * 5
    rack.last_heater_target = 240.0
    # sensors
    rack.bowden_encoder = FakeEncoder(world)
    rack.encoder_min_ratio = 0.5
    rack.encoder_blind_length = 300.0
    rack.encoder_min_check_length = 10.0
    rack.encoder_settle_time = 0.1
    rack.switch = SimpleNamespace(filament_present=False)
    rack.bowden_switch = SimpleNamespace(runout_helper=rack.switch)
    rack.belay = SimpleNamespace(last_state=False)
    rack.belay_check_before_load = True
    rack.belay_fault = None
    rack.check_toolhead_clear_before_load = True
    rack.toolhead_load_retries = 0
    rack.toolhead_load_push_dist = 0.0
    rack.toolhead_load_push_speed = 10.0
    rack.encoder_load_edges = None
    rack.selector_load_retries = 0
    rack.soft_lanes = {}
    rack.soft_unload_length = 62.5
    rack.soft_unload_speed = 10.0
    rack.bowden_unload_retries = 0
    rack.toolhead_present = False
    rack.selector_present = True
    rack._query_toolhead_sensor = lambda: rack.toolhead_present
    rack._query_selector_sensor = lambda: rack.selector_present
    rack._can_lower_servo = lambda: True
    rack._check_selector_homed = lambda: None
    rack._lower_servo = lambda *args: events.append(("servo down",))
    rack._raise_servo = lambda *args, **kwargs: events.append(("servo up",))
    rack._set_active_lane = lambda lane, gcmd: setattr(
        rack, "active_lane", lane
    )
    rack._make_lane_default = lambda lane: None
    rack._save_heater_target = lambda **kwargs: None
    rack._extruder_position = lambda: world.extruder_pos
    rack._is_printing = lambda: True
    rack._is_paused = lambda: True

    def wait_for_heater_temp(gcmd, min_temp=0.0, exact_temp=0.0):
        events.append(("heat", min_temp, exact_temp))
        heater.can_extrude = True
        return None

    rack._wait_for_heater_temp = wait_for_heater_temp

    def load_selector(lane, tool=None, gcmd=None):
        events.append(("load selector", lane))
        rack.curr_lane = lane
        return lane

    rack._load_selector = load_selector
    rack._unload_selector = lambda *args, **kwargs: events.append(
        ("unload selector",)
    )

    class FakeHomingMove:
        def __init__(self, printer, endstops, toolhead, gcmd):
            self.endstops = endstops

        def homing_move(self, pos, speed, probe_pos=False, triggered=True):
            delta = pos[1] - world.pos
            result = world.homings.pop(0) if world.homings else None
            name = "toolhead" if self.endstops is TOOLHEAD_SENSOR else "sel"
            if result is None:
                world.drive(delta, name + " home")
                raise CommandError("No trigger on %s" % name)
            moved = result if delta >= 0 else -result
            world.drive(moved, name + " home")
            return [0.0, world.pos, 0.0, 0.0]

    monkeypatch.setattr(trad_rack, "HomingMove", FakeHomingMove)
    return rack


GCMD = SimpleNamespace(run_script=lambda script: None)


def load(rack, lane=2):
    # unload first is a no-op here (empty toolhead), the bowden switch sees
    # the new filament once it is in the bowden
    rack.active_lane = None
    rack._unload_toolhead = lambda **kwargs: None
    real_drive = rack.world.drive

    def drive(delta, kind):
        real_drive(delta, kind)
        if delta > 0:
            rack.switch.filament_present = True

    rack.world.drive = drive
    rack._load_toolhead(lane, gcmd=GCMD)


def infos(rack):
    return " ".join(e[1] for e in rack.events if e[0] == "info")


# load: bowden early-trigger check (no trigger), rest of the bowden move,
# toolhead sensor homing (triggers after 15 mm), extruder load, hotend load
LOAD_HOMINGS = [None, 15.0]


def test_load_with_all_sensors_ok(rack, world):
    world.homings = list(LOAD_HOMINGS)
    load(rack)
    assert rack.active_lane == 2
    assert ("post load",) in rack.events


@pytest.mark.parametrize("dist", [0.0, 10.0, 42.5])
def test_toolhead_sensor_gcode_runs_just_past_the_sensor(rack, world, dist):
    seen = []

    def run_gcode(gcmd):
        seen.append((world.pos, rack.extruder_sync_manager.synced))

    rack.toolhead_sensor_macro = SimpleNamespace(run_gcode=run_gcode)
    rack.toolhead_sensor_gcode_dist = dist
    world.homings = list(LOAD_HOMINGS)
    load(rack)
    # 42.5 + 10 mm are left after the sensor, with or without the stop
    assert seen == [(world.pos - 52.5 + dist, "extruder")]
    assert rack.active_lane == 2


def test_toolhead_sensor_gcode_error_unsyncs_the_extruder(rack, world):
    def run_gcode(gcmd):
        raise CommandError("Must home axis first")

    rack.toolhead_sensor_macro = SimpleNamespace(run_gcode=run_gcode)
    world.homings = list(LOAD_HOMINGS)
    with pytest.raises(CommandError, match="Must home"):
        load(rack)
    assert rack.extruder_sync_manager.synced is None
    assert rack.events[-1] == ("servo up",)
    assert ("post load",) not in rack.events


def test_stuck_stub_in_toolhead_stops_before_the_load(rack, world):
    rack.toolhead_present = True
    with pytest.raises(trad_rack.TradRackLoadError, match="stuck filament"):
        load(rack)
    assert not world.motions
    assert ("pre load",) not in rack.events
    assert "lane 2" in infos(rack)


def test_toolhead_clear_check_can_be_off(rack, world):
    rack.check_toolhead_clear_before_load = False
    rack.toolhead_present = True
    world.homings = list(LOAD_HOMINGS)
    load(rack)
    assert rack.active_lane == 2


def test_belay_compressed_with_empty_bowden_stops(rack, world):
    rack.belay.last_state = True
    with pytest.raises(trad_rack.TradRackLoadError, match="Belay stuck"):
        load(rack)
    assert not world.motions


def test_belay_check_before_load_off_skips_the_check(rack, world):
    rack.belay.last_state = True
    rack.belay_check_before_load = False
    world.homings = list(LOAD_HOMINGS)
    load(rack)
    assert rack.active_lane == 2


def test_no_encoder_motion_during_bowden_load(rack, world):
    world.homings = list(LOAD_HOMINGS)
    world.fractions = [0.0, 0.0]
    with pytest.raises(trad_rack.TradRackLoadError, match="bowden load"):
        load(rack)
    assert rack.retry_lane == 2
    assert ("post load",) not in rack.events
    # it stopped before pushing on to the toolhead sensor
    assert not [m for m in world.motions if m[0] == "toolhead home"][1:]


def test_bowden_switch_never_sees_the_filament(rack, world):
    world.homings = list(LOAD_HOMINGS)
    rack.active_lane = None
    rack._unload_toolhead = lambda **kwargs: None
    with pytest.raises(trad_rack.TradRackLoadError, match="bowden filament"):
        rack._load_toolhead(2, gcmd=GCMD)


def test_toolhead_switch_never_triggers_filament_moving(rack, world):
    world.homings = [None, None]
    with pytest.raises(
        trad_rack.TradRackLoadError, match="No trigger on toolhead"
    ):
        load(rack)
    assert "sensor may be faulty" in infos(rack)
    assert rack.extruder_sync_manager.synced is None
    assert rack.retry_lane == 2


def test_toolhead_switch_never_triggers_filament_stuck(rack, world):
    world.homings = [None, None]
    world.fractions = [1.0, 1.0, 0.0]
    with pytest.raises(
        trad_rack.TradRackLoadError, match="No trigger on toolhead"
    ):
        load(rack)
    assert "jammed or caught" in infos(rack)


def test_stuck_tip_retried_once(rack, world):
    rack.toolhead_load_retries = 1
    world.homings = [None, None, 15.0]
    world.fractions = [1.0, 1.0, 0.0]
    load(rack)
    assert rack.active_lane == 2
    assert "retrying (1 of 1)" in infos(rack)
    backoff = [m for m in world.motions if m[0] == "move" and m[1] == -20.0]
    assert backoff


def test_retried_load_does_not_calibrate(rack, world):
    rack.toolhead_load_retries = 1
    world.homings = [None, None, 15.0]
    world.fractions = [1.0, 1.0, 0.0]
    before = rack.bowden_load_length
    load(rack)
    assert rack.active_lane == 2
    assert rack.toolhead_load_attempts == 1
    assert rack.bowden_load_length == before


def test_stuck_tip_retry_gives_up(rack, world):
    rack.toolhead_load_retries = 1
    world.homings = [None, None, None]
    world.fractions = [1.0, 1.0, 0.0, 1.0, 0.0]
    with pytest.raises(trad_rack.TradRackLoadError):
        load(rack)
    assert infos(rack).count("retrying") == 1


# push to the toolhead sensor (toolhead_load_push_dist). Motions: bowden
# homing, rest of the bowden move (0 mm), 300 mm sensor homing, 50 mm pushes


def test_push_makes_up_for_slip(rack, world):
    # TPU: only a fifth of the bowden load arrives, then it slips by half
    rack.toolhead_load_push_dist = 1500.0
    world.homings = [None, None] + [None] * 10 + [15.0]
    world.fractions = [0.2, 1.0, 0.5] + [0.5] * 10
    before = rack.bowden_load_length
    load(rack)
    assert rack.active_lane == 2
    assert "pushing on slowly" in infos(rack)
    assert "Backing off" not in infos(rack)
    assert rack.bowden_load_length == before


def test_push_not_used_when_the_sensor_triggers(rack, world):
    rack.toolhead_load_push_dist = 1500.0
    world.homings = list(LOAD_HOMINGS)
    load(rack)
    assert rack.active_lane == 2
    assert rack.toolhead_load_attempts == 0
    assert "pushing" not in infos(rack)


def test_push_stops_when_stuck(rack, world):
    rack.toolhead_load_push_dist = 1500.0
    rack.toolhead_load_retries = 2
    world.fractions = [0.2, 1.0, 1.0]
    real = world.drive

    # stuck at 600 mm: every back-off moves, the re-push only gets back there
    def drive(delta, kind):
        if delta > 0 and kind == "toolhead home" and len(world.motions) > 2:
            world.fractions = [min(1.0, 20.0 / delta)] if retreated else [0.0]
        if delta < 0:
            retreated.append(1)
        real(delta, kind)

    retreated = []
    world.drive = drive
    with pytest.raises(trad_rack.TradRackLoadError, match="No trigger"):
        load(rack)
    assert infos(rack).count("Backing off") == 2
    assert "jammed or caught" in infos(rack)
    assert rack.extruder_sync_manager.synced is None
    assert rack.retry_lane == 2


def test_push_stops_past_a_dead_sensor(rack, world):
    rack.toolhead_load_push_dist = 5000.0
    rack.encoder_load_edges = 1200 / MM_PER_EDGE
    with pytest.raises(trad_rack.TradRackLoadError, match="No trigger"):
        load(rack)
    assert "doesn't detect this filament" in infos(rack)
    assert world.pos <= 1500.0


def test_soft_lane_loads_without_the_sensor(rack, world):
    rack.toolhead_load_push_dist = 5000.0
    rack.encoder_load_edges = 1600 / MM_PER_EDGE
    rack.soft_lanes = {2: 220.0}
    before = rack.bowden_load_length
    load(rack)
    assert rack.active_lane == 2
    assert "counting it as loaded" in infos(rack)
    # 10-60 mm past the sensor, then the extruder and hotend load
    assert 1610.0 <= world.pos - 52.5 <= 1665.0
    assert rack.bowden_load_length == before


def test_good_load_is_remembered_for_soft_lanes(rack, world):
    rack.toolhead_load_push_dist = 1500.0
    world.homings = list(LOAD_HOMINGS)
    load(rack)
    assert abs(rack.encoder_load_edges * MM_PER_EDGE - 1215.0) < 3.0


def test_selector_load_retried(rack):
    rack.selector_load_retries = 2
    del rack._load_selector
    tries = []

    def attempt(lane, user_load=False, gcmd=None):
        tries.append(lane)
        if len(tries) < 3:
            raise CommandError("no trigger")

    rack._try_load_selector = attempt
    assert rack._load_selector(4, gcmd=GCMD) == 4
    assert tries == [4, 4, 4]
    tries.clear()
    rack.selector_load_retries = 1
    with pytest.raises(CommandError):
        rack._load_selector(4, gcmd=GCMD)


def test_push_stops_at_the_distance_limit(rack, world):
    rack.bowden_encoder = None
    rack.toolhead_load_push_dist = 200.0
    with pytest.raises(trad_rack.TradRackLoadError, match="No trigger"):
        load(rack)
    assert world.pos == 1200.0 + 300.0 + 200.0


def test_push_gives_up_if_the_bowden_switch_never_sees_it(rack, world):
    rack.toolhead_load_push_dist = 1500.0
    rack.active_lane = None
    rack._unload_toolhead = lambda **kwargs: None
    world.fractions = [0.0] * 100
    with pytest.raises(trad_rack.TradRackLoadError, match="No trigger"):
        rack._load_toolhead(2, gcmd=GCMD)
    assert "never saw the filament" in infos(rack)


def test_push_passes_on_other_homing_errors(rack, world, monkeypatch):
    rack.toolhead_load_push_dist = 1500.0

    class Broken:
        def __init__(self, *args):
            pass

        def homing_move(self, *args, **kwargs):
            raise CommandError("Communication timeout during homing")

    monkeypatch.setattr(trad_rack, "HomingMove", Broken)
    with pytest.raises(CommandError, match="timeout"):
        load(rack)


def test_no_encoder_motion_during_hotend_load_stops_before_purge(rack, world):
    world.homings = list(LOAD_HOMINGS)
    world.fractions = [1.0, 1.0, 1.0, 0.0, 0.0]
    rack.purge_length = 100.0
    with pytest.raises(
        trad_rack.TradRackLoadError, match="extruder and hotend load"
    ):
        load(rack)
    assert ("post load",) not in rack.events
    assert rack.active_lane is None
    assert rack.extruder_sync_manager.synced is None
    assert "Nothing was purged" in infos(rack)


def test_no_encoder_motion_during_purge(rack, world):
    world.homings = list(LOAD_HOMINGS)
    world.fractions = [1.0, 1.0, 1.0, 1.0, 1.0, 0.0]
    rack.purge_length = 100.0
    with pytest.raises(trad_rack.TradRackLoadError, match="purge"):
        load(rack)
    assert rack.active_lane is None
    assert rack.extruder_sync_manager.synced is None


def test_purge_with_motion_passes(rack, world):
    world.homings = list(LOAD_HOMINGS)
    rack.purge_length = 100.0
    load(rack)
    assert rack.active_lane == 2


def test_belay_stuck_during_purge_fails_the_load(rack, world):
    world.homings = list(LOAD_HOMINGS)

    def purge(gcmd):
        rack._handle_belay_stuck(400.0, True)

    rack.next_lane = 2
    rack.post_load_macro = SimpleNamespace(run_gcode=purge)
    with pytest.raises(trad_rack.TradRackLoadError, match="Belay stuck"):
        load(rack)
    assert "stayed compressed for 400 mm" in infos(rack)
    assert rack.active_lane is None
    assert rack.belay_fault is None


def test_belay_stuck_while_printing_pauses(rack):
    rack.next_lane = None
    rack.active_lane = 3
    rack._is_paused = lambda: False
    paused = []
    rack._send_pause = lambda gcmd: paused.append(1)
    rack._handle_belay_stuck(500.0, False)
    assert ("script", "_TR_HANDLE_BELAY_STUCK") in rack.events
    rack._handle_belay_stuck_cmd(GCMD)
    assert paused == [1]
    assert "Lane 3: Belay stayed expanded" in infos(rack)


# unload


def unload(rack):
    rack.toolhead_present = True
    rack._unload_toolhead(gcmd=GCMD)


def test_unload_with_all_sensors_ok(rack, world):
    world.homings = [15.0, None]
    unload(rack)
    assert ("event", "trad_rack:unload_complete") in rack.events


def test_no_encoder_motion_during_bowden_unload(rack, world):
    world.homings = [15.0, None]
    world.fractions = [1.0, 0.0, 0.0]
    with pytest.raises(CommandError, match="Lane 1.*bowden unload"):
        unload(rack)
    assert ("unload selector",) not in rack.events
    assert ("event", "trad_rack:unload_complete") not in rack.events


def test_stuck_bowden_unload_retried(rack, world):
    rack.bowden_unload_retries = 2
    world.homings = [15.0, None, None]
    # first pull: nothing moves at the encoder; push back and second pull move
    world.fractions = [1.0, 0.0, 0.0, 1.0, 1.0, 1.0]
    unload(rack)
    assert "pulling again (1 of 2)" in infos(rack)
    assert ("event", "trad_rack:unload_complete") in rack.events
    assert rack.bowden_unload_attempts == 1
    pushes = [m for m in world.motions if m[0] == "move" and m[1] == 20.0]
    assert pushes


def test_stuck_bowden_unload_retries_give_up(rack, world):
    rack.bowden_unload_retries = 1
    world.homings = [15.0, None, None]
    world.fractions = [1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    with pytest.raises(CommandError, match="bowden unload"):
        unload(rack)
    assert infos(rack).count("pulling again") == 1
    assert ("event", "trad_rack:unload_complete") not in rack.events


def test_bowden_switch_still_present_after_unload(rack, world):
    world.homings = [15.0, None]
    rack.switch.filament_present = True
    with pytest.raises(CommandError, match="still reads filament"):
        unload(rack)
    assert ("event", "trad_rack:unload_complete") not in rack.events


def test_failed_cut_no_encoder_motion_heats_and_retries(rack, world):
    rack.unload_requires_heat = False
    rack.heater.can_extrude = False
    world.homings = [None, 15.0, None]
    world.fractions = [0.0]
    unload(rack)
    assert "saw no filament motion during the pull" in infos(rack)
    assert any(e[0] == "heat" for e in rack.events)
    assert ("event", "trad_rack:unload_complete") in rack.events


def test_failed_cut_without_temperature_stops(rack, world):
    rack.unload_requires_heat = False
    rack.heater.can_extrude = False
    world.homings = [None]
    world.fractions = [0.0]

    def no_temp(*args):
        raise CommandError("no temp")

    rack._wait_for_heater_temp = no_temp
    with pytest.raises(CommandError, match="cut may be incomplete"):
        unload(rack)


# run-out tail purge


def test_tail_purge_stops_when_stub_is_stuck(rack, world):
    rack.tail_lane = 4
    rack.toolhead_present = True
    rack.switch.filament_present = True
    rack._end_tail = lambda gcmd: None
    world.fractions = [0.0]
    with pytest.raises(CommandError, match="Lane 4.*run-out tail"):
        rack._purge_tail(GCMD)
    pushed = sum(m[1] for m in world.motions)
    assert pushed == pytest.approx(50.0)


def test_tail_purge_after_tail_passed_switch_runs_on(rack, world):
    rack.tail_lane = 4
    rack.toolhead_present = True
    rack.switch.filament_present = False
    rack._end_tail = lambda gcmd: None
    world.fractions = [0.0] * 100
    world.homings = [None, None, 30.0]
    rack._purge_tail(GCMD)
    pushed = sum(m[1] for m in world.motions)
    assert pushed == pytest.approx(130.0)


# Belay watch


def test_belay_watch_reports_stuck_state_once():
    positions = [0.0]
    printer = SimpleNamespace(
        get_reactor=lambda: SimpleNamespace(
            register_timer=lambda cb: None,
            update_timer=lambda timer, when: None,
            monotonic=lambda: 0.0,
            NOW=0.0,
            NEVER=9e99,
        ),
        lookup_object=lambda name: {
            "toolhead": SimpleNamespace(
                get_extruder=lambda: SimpleNamespace(
                    find_past_position=lambda t: positions[0]
                )
            ),
            "mcu": SimpleNamespace(estimated_print_time=lambda t: t),
        }[name],
    )
    belay = SimpleNamespace(last_state=False)
    reports = []
    watch = trad_rack.TradRackBelayWatch(
        printer, belay, 100.0, lambda d, s: reports.append((d, s))
    )
    watch.start()
    for pos in (50.0, 90.0):
        positions[0] = pos
        watch.update(0.0)
    belay.last_state = True  # toggled at 90: starts over
    watch.update(0.0)
    positions[0] = 150.0
    watch.update(0.0)
    positions[0] = 60.0  # retract below the toggle point: counts from here
    watch.update(0.0)
    positions[0] = 150.0  # net 90 mm since then
    watch.update(0.0)
    assert not reports
    positions[0] = 165.0
    watch.update(0.0)
    positions[0] = 300.0
    watch.update(0.0)
    assert reports == [(105.0, True)]


@pytest.mark.parametrize(
    "temp, target, expected", [(20.0, 0.0, 220.0), (250.0, 250.0, None)]
)
def test_soft_lane_unloads_hot_and_backs_out(
    rack, world, temp, target, expected
):
    # the sensor never sees the filament, and the lane needs no cut
    rack.unload_requires_heat = False
    rack.soft_lanes = {1: 220.0}
    rack.heater.get_temp = lambda t: (temp, target)
    heated = []
    rack.printer.lookup_object = lambda name: SimpleNamespace(
        set_temperature=lambda h, t, wait, gcmd: heated.append((t, wait))
    )
    world.homings = [0.0, None]
    rack._unload_toolhead(gcmd=GCMD)
    assert heated == ([(expected, True)] if expected else [])
    assert ("move", -62.5, 1.0) in world.motions
    assert ("event", "trad_rack:unload_complete") in rack.events
