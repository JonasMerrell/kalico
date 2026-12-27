"""Trad Rack unloads without heating when the filament is cut first
(unload_requires_heat: False)."""

from types import SimpleNamespace

import pytest

from klippy.extras import trad_rack


class CommandError(Exception):
    pass


TOOLHEAD_SENSOR = [("toolhead endstop", "toolhead_fil_sensor")]
SELECTOR_SENSOR = [("selector endstop", "stepper_tr_fil_driver")]


@pytest.fixture
def rack(monkeypatch):
    """A TradRack with everything around _unload_toolhead faked.

    rack.events records what happens in order; rack.toolhead_moves holds the
    results of the toolhead sensor homing moves to come (True = sensor
    cleared, False = still triggered after the full move)."""
    events = []
    rack = trad_rack.TradRack.__new__(trad_rack.TradRack)
    rack.events = events
    rack.toolhead_moves = []
    rack.printer = SimpleNamespace(
        command_error=CommandError,
        send_event=lambda event, *args: events.append(("event", event)),
    )
    rack.gcode = SimpleNamespace(
        respond_info=lambda msg: events.append(("info", msg))
    )
    heater = SimpleNamespace(cold_extrude=False, can_extrude=False)

    def set_cold_extrude(cold_extrude, min_extrude_temp):
        heater.cold_extrude = bool(cold_extrude)
        events.append(("cold extrude", heater.cold_extrude))

    heater.set_cold_extrude = set_cold_extrude
    rack.heater = heater
    rack.toolhead = SimpleNamespace(
        wait_moves=lambda: None,
        get_extruder=lambda: SimpleNamespace(get_heater=lambda: heater),
    )
    rack.tr_toolhead = SimpleNamespace(
        wait_moves=lambda: None,
        get_last_move_time=lambda: 0.0,
        get_position=lambda: [0.0, 0.0, 0.0, 0.0],
        move=lambda pos, speed: events.append(("move", pos[1])),
    )

    class SyncManager:
        synced = False

        def sync_extruder_to_fil_driver(self):
            self.synced = True
            events.append(("sync extruder",))

        def sync_fil_driver_to_extruder(self):
            events.append(("sync fil driver",))

        def unsync(self):
            if self.synced:
                events.append(("unsync",))
            self.synced = False

    rack.extruder_sync_manager = SyncManager()
    rack.selector_sensor = SimpleNamespace(set_active=lambda active: None)
    rack.pre_unload_macro = SimpleNamespace(
        run_gcode=lambda gcmd: events.append(("pre unload",))
    )
    rack.post_unload_macro = SimpleNamespace(
        run_gcode=lambda gcmd: events.append(("post unload",))
    )
    rack.toolhead_fil_endstops = TOOLHEAD_SENSOR
    rack.fil_driver_endstops = SELECTOR_SENSOR
    rack.unload_with_toolhead_sensor = True
    rack.unload_requires_heat = True
    rack.cold_unload_moves_extruder = False
    rack._cold_extrude_restore = None
    rack.fil_homing_lengths = {"unload toolhead": 50.0}
    rack.toolhead_sense_speed = 20.0
    rack.toolhead_unload_length = 0.0
    rack.toolhead_unload_speed = 20.0
    rack.bowden_unload_length = 800.0
    rack.buffer_pull_speed = 100.0
    rack.fil_homing_retract_dist = 20.0
    rack.bowden_unload_calibrated = True
    rack.ignore_next_unload_length = False
    rack.tail_lane = None
    rack.curr_lane = 2
    rack.active_lane = 2
    rack.lanes_buffered = [False] * 5
    rack.last_heater_target = 240.0
    rack.bowden_encoder = None
    rack.bowden_switch = None
    rack.encoder_blind_length = 0.0
    rack.soft_lanes = {}
    rack._query_selector_sensor = lambda: True
    rack._query_toolhead_sensor = lambda: True
    rack._can_lower_servo = lambda: True
    rack._lower_servo = lambda *args: events.append(("servo down",))
    rack._raise_servo = lambda: events.append(("servo up",))
    rack._reset_fil_driver = lambda: None
    rack._set_active_lane = lambda lane, gcmd: setattr(
        rack, "active_lane", lane
    )
    rack._unload_selector = lambda *args, gcmd: events.append(
        ("unload selector",)
    )

    def wait_for_heater_temp(gcmd, min_temp=0.0, exact_temp=0.0):
        events.append(("heat", min_temp, exact_temp))
        heater.can_extrude = True
        return None

    rack._wait_for_heater_temp = wait_for_heater_temp

    class FakeHomingMove:
        def __init__(self, printer, endstops, toolhead, gcmd):
            self.endstops = endstops

        def homing_move(self, pos, speed, probe_pos=False, triggered=True):
            if self.endstops is SELECTOR_SENSOR:
                # bowden unload: sensor not reached early
                raise CommandError("No trigger")
            synced = rack.extruder_sync_manager.synced
            events.append(("toolhead sensor move", synced))
            if not rack.toolhead_moves.pop(0):
                raise CommandError("No trigger on toolhead_fil_sensor")

    monkeypatch.setattr(trad_rack, "HomingMove", FakeHomingMove)
    return rack


def unload(rack, **kwargs):
    rack._unload_toolhead(gcmd=SimpleNamespace(), **kwargs)


def heats(events):
    return [e for e in events if e[0] == "heat"]


def test_default_unload_heats_and_moves_extruder(rack):
    rack.toolhead_moves = [True]
    unload(rack)
    assert heats(rack.events) == [("heat", 0.0, 0.0)]
    assert ("toolhead sensor move", True) in rack.events
    assert ("event", "trad_rack:unload_complete") in rack.events


def test_cut_filament_unloads_cold_without_moving_extruder(rack):
    rack.unload_requires_heat = False
    rack.toolhead_moves = [True]
    unload(rack)
    assert not heats(rack.events)
    assert ("sync extruder",) not in rack.events
    assert ("toolhead sensor move", False) in rack.events
    assert ("event", "trad_rack:unload_complete") in rack.events
    assert rack.active_lane is None
    assert rack.lanes_buffered[2]
    # the saved heater target for the next load is untouched
    assert rack.last_heater_target == 240.0


def test_cold_unload_works_with_no_known_temperature(rack):
    rack.unload_requires_heat = False
    rack.last_heater_target = 0.0
    rack._wait_for_heater_temp = lambda *args: pytest.fail("must not heat")
    rack.toolhead_moves = [True]
    unload(rack)
    assert ("event", "trad_rack:unload_complete") in rack.events


@pytest.mark.parametrize("temps", [{"min_temp": 200.0}, {"exact_temp": 245.0}])
def test_explicit_temperature_still_heats(rack, temps):
    rack.unload_requires_heat = False
    rack.toolhead_moves = [True]
    unload(rack, **temps)
    assert heats(rack.events) == [
        ("heat", temps.get("min_temp", 0.0), temps.get("exact_temp", 0.0))
    ]
    assert ("toolhead sensor move", True) in rack.events


def test_already_hot_hotend_unloads_as_usual(rack):
    rack.unload_requires_heat = False
    rack.heater.can_extrude = True
    rack.toolhead_moves = [True]
    unload(rack)
    assert not heats(rack.events)
    assert ("toolhead sensor move", True) in rack.events


def test_cutter_below_gears_moves_extruder_cold_and_restores(rack):
    rack.unload_requires_heat = False
    rack.cold_unload_moves_extruder = True
    rack.toolhead_moves = [True]
    unload(rack)
    assert not heats(rack.events)
    # cold extrusion on before the extruder is synced, off again afterwards
    on = rack.events.index(("cold extrude", True))
    sync = rack.events.index(("sync extruder",))
    assert on < sync
    assert ("toolhead sensor move", True) in rack.events
    assert (
        rack.events[-1] == ("cold extrude", False)
        or ("cold extrude", False) in rack.events[sync:]
    )
    assert rack.heater.cold_extrude is False
    assert rack._cold_extrude_restore is None


def test_cutter_below_gears_failed_cut_restores_before_hot_retry(rack):
    rack.unload_requires_heat = False
    rack.cold_unload_moves_extruder = True
    rack.toolhead_moves = [False, True]
    unload(rack)
    off = rack.events.index(("cold extrude", False))
    heat = [i for i, e in enumerate(rack.events) if e in heats(rack.events)][0]
    assert off < heat
    assert rack.heater.cold_extrude is False


def test_cold_extrude_restored_when_unload_fails(rack):
    rack.unload_requires_heat = False
    rack.cold_unload_moves_extruder = True
    rack.toolhead_moves = [False]
    rack.last_heater_target = 0.0

    def no_temp(*args, **kwargs):
        raise CommandError("no temperature")

    rack._wait_for_heater_temp = no_temp
    with pytest.raises(CommandError):
        unload(rack)
    assert rack.heater.cold_extrude is False
    assert rack._cold_extrude_restore is None


def test_incomplete_cut_falls_back_to_heating(rack):
    rack.unload_requires_heat = False
    rack.toolhead_moves = [False, True]
    unload(rack)
    moves = [e for e in rack.events if e[0] == "toolhead sensor move"]
    assert moves == [
        ("toolhead sensor move", False),
        ("toolhead sensor move", True),
    ]
    # heated between the cold try and the hot retry, and the extruder was
    # synced for the retry only
    first, second = (rack.events.index(m) for m in moves)
    heat = rack.events.index(("heat", 0.0, 0.0))
    sync = rack.events.index(("sync extruder",))
    assert first < heat < sync < second
    assert any(e[0] == "info" and "incomplete" in e[1] for e in rack.events)
    assert ("event", "trad_rack:unload_complete") in rack.events


def test_incomplete_cut_without_known_temperature_stops(rack):
    rack.unload_requires_heat = False
    rack.toolhead_moves = [False]

    def no_temp(*args):
        raise CommandError(
            "Extruder temperature must be set above min_extrude_temp"
        )

    rack._wait_for_heater_temp = no_temp
    with pytest.raises(CommandError, match="cut may be incomplete"):
        unload(rack)
    assert rack.events[-1] == ("servo up",)
    assert ("sync extruder",) not in rack.events
    assert ("event", "trad_rack:unload_complete") not in rack.events


def test_still_stuck_after_heating_stops(rack):
    rack.unload_requires_heat = False
    rack.toolhead_moves = [False, False]
    with pytest.raises(CommandError, match="also after heating"):
        unload(rack)
    assert ("servo up",) in rack.events
    assert not rack.extruder_sync_manager.synced


def test_hot_unload_failure_does_not_retry(rack):
    rack.toolhead_moves = [False]
    with pytest.raises(CommandError, match="still triggered after full"):
        unload(rack)
    assert len(heats(rack.events)) == 1


def test_runout_tail_purge_still_heats(rack):
    rack.unload_requires_heat = False
    rack.tail_lane = 1
    rack._is_printing = lambda: True
    rack._is_paused = lambda: True
    purged = []
    rack._purge_tail = lambda gcmd, min_temp, exact_temp: purged.append(1)
    unload(rack)
    assert purged == [1]


def test_unload_needs_heat():
    rack = trad_rack.TradRack.__new__(trad_rack.TradRack)
    rack.unload_requires_heat = True
    assert rack._unload_needs_heat()
    rack.unload_requires_heat = False
    assert not rack._unload_needs_heat()
    assert rack._unload_needs_heat(min_temp=190.0)
    assert rack._unload_needs_heat(exact_temp=230.0)
