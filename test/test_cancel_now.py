"""CANCEL_NOW stops a running script without shutting the printer down."""

from types import SimpleNamespace

import pytest

from klippy.extras import pause_resume, virtual_sdcard
from klippy.gcode import CommandError, GCodeDispatch, WaitInterruption
from klippy.reactor import Reactor
from klippy.toolhead import ToolHeadCommandHelper


class Stats:
    def __init__(self):
        self.notes = []

    def __getattr__(self, name):
        if name.startswith("note_") or name in ("reset", "set_current_file"):
            return lambda *args: self.notes.append(name)
        raise AttributeError(name)


@pytest.fixture
def rig(tmp_path):
    reactor = Reactor()
    objects = {}
    events = []
    log = []
    printer = SimpleNamespace(
        command_error=CommandError,
        config_error=CommandError,
        get_start_args=lambda: {},
        get_reactor=lambda: reactor,
        is_shutdown=lambda: False,
        register_event_handler=lambda name, callback: None,
        lookup_object=lambda name, default=None: objects.get(name, default),
        load_object=lambda config, name: objects[name],
        send_event=lambda name, *args: events.append(name),
        invoke_shutdown=lambda msg: pytest.fail(msg),
    )
    gcode = GCodeDispatch(printer)
    gcode._handle_ready()
    stats = Stats()
    heaters = SimpleNamespace(
        turn_off_all_heaters=lambda: log.append("heaters off")
    )
    objects.update(
        gcode=gcode,
        print_stats=stats,
        heaters=heaters,
        webhooks=SimpleNamespace(register_endpoint=lambda *args: None),
        gcode_macro=SimpleNamespace(
            load_template=lambda *args: SimpleNamespace(
                render=lambda: "ON_ERROR"
            )
        ),
    )
    config = SimpleNamespace(
        get_printer=lambda: printer,
        get=lambda name: str(tmp_path),
        getboolean=lambda name, default: default,
        getfloat=lambda name, default: default,
    )
    v_sd = objects["virtual_sdcard"] = virtual_sdcard.VirtualSD(config)
    pause = pause_resume.PauseResume(config)
    pause.handle_connect()
    gcode.register_command("MARK", lambda gcmd: log.append(gcmd.get("N")))
    gcode.register_command("ON_ERROR", lambda gcmd: log.append("on_error"))
    gcode.register_command("WAIT", lambda gcmd: gcmd.wait_while(lambda e: True))
    yield SimpleNamespace(
        gcode=gcode,
        reactor=reactor,
        v_sd=v_sd,
        pause=pause,
        stats=stats,
        log=log,
        events=events,
        path=tmp_path,
    )
    reactor.finalize()


def run(rig, *steps, until=1.0):
    errors = []

    def guard(step):
        def call(eventtime):
            try:
                step()
            except BaseException as e:
                errors.append(e)

        return call

    start = rig.reactor.monotonic()
    for delay, step in steps:
        rig.reactor.register_callback(guard(step), start + delay)
    rig.reactor.register_callback(lambda e: rig.reactor.end(), start + until)
    rig.reactor.run()
    return errors


def start_print(rig, text):
    (rig.path / "a.gcode").write_text(text)
    rig.gcode.run_script("SDCARD_PRINT_FILE FILENAME=a.gcode")


@pytest.mark.parametrize("source", ["button", "console"])
def test_cancel_aborts_nested_macro_and_cancels_print(rig, source):
    def macro(gcmd):
        gcmd.run_script("MARK N=start\nWAIT\nMARK N=not-reached")

    rig.gcode.register_command("BIG_MACRO", macro)
    cancel = {
        "button": lambda: rig.pause._handle_cancel_request(None),
        "console": lambda: rig.gcode.run_interactive_script("CANCEL_NOW"),
    }[source]
    errors = run(
        rig,
        (0.0, lambda: start_print(rig, "BIG_MACRO\nMARK N=next-line\n")),
        # Queued behind the macro, must survive the abort
        (0.1, lambda: rig.gcode.run_script("MARK N=queued")),
        (0.2, cancel),
    )
    assert not errors
    assert rig.log == ["start", "heaters off", "queued"]
    assert rig.v_sd.file_path() is None and not rig.v_sd.is_active()
    assert "note_cancel" in rig.stats.notes
    assert "note_error" not in rig.stats.notes
    assert "gcode:command_error" not in rig.events
    assert not rig.gcode.is_aborting() and not rig.pause.is_paused


def test_cancel_when_macro_catches_the_error(rig):
    """A handler that swallows errors still can't run more commands."""

    def macro(gcmd):
        for _ in range(3):
            try:
                gcmd.run_script("WAIT")
            except CommandError:
                rig.log.append("caught")

    rig.gcode.register_command("STUBBORN", macro)
    assert not run(
        rig,
        (0.0, lambda: start_print(rig, "STUBBORN\nMARK N=next-line\n")),
        (0.1, lambda: rig.pause.cancel_now()),
    )
    assert rig.log == ["heaters off", "caught", "caught", "caught"]
    assert rig.v_sd.file_path() is None


def test_print_stops_if_cancel_macro_fails(rig):
    def fail(gcmd):
        raise gcmd.error("cancel macro failed")

    rig.gcode.register_command("CANCEL_PRINT", None)
    rig.gcode.register_command("CANCEL_PRINT", fail)
    errors = run(
        rig,
        (0.0, lambda: start_print(rig, "WAIT\nMARK N=next-line\n")),
        (0.1, lambda: rig.pause.cancel_now()),
    )
    assert [str(e) for e in errors] == ["cancel macro failed"]
    assert rig.log == ["heaters off"]
    assert rig.v_sd.file_path() is None and not rig.v_sd.is_active()


def test_second_cancel_does_not_abort_the_first(rig):
    def slow_cancel(gcmd):
        gcmd.sleep(0.3)
        rig.log.append("cancelled")

    rig.gcode.register_command("CANCEL_PRINT", None)
    rig.gcode.register_command("CANCEL_PRINT", slow_cancel)
    assert not run(
        rig,
        (0.0, lambda: start_print(rig, "WAIT\n")),
        (0.1, lambda: rig.pause.cancel_now()),
        (0.2, lambda: rig.pause.cancel_now()),
    )
    assert rig.log == ["heaters off", "cancelled"]


def test_ordinary_error_still_runs_on_error_gcode(rig):
    def fail(gcmd):
        raise gcmd.error("broken")

    rig.gcode.register_command("FAIL", fail)
    run(rig, (0.0, lambda: start_print(rig, "FAIL\nMARK N=next-line\n")))
    assert rig.log == ["on_error"]
    assert "note_error" in rig.stats.notes


def test_abort_when_idle_does_nothing(rig):
    assert not rig.gcode.abort()
    rig.gcode.check_abort()
    run(rig, (0.0, lambda: rig.gcode.run_script("MARK N=ok")), until=0.1)
    assert rig.log == ["ok"]


def test_check_abort_raises_until_script_unwound(rig):
    def handler(gcmd):
        assert rig.gcode.abort("stop")
        with pytest.raises(WaitInterruption, match="stop"):
            rig.gcode.check_abort()

    rig.gcode.register_command("SELF_ABORT", handler)
    assert not run(
        rig, (0.0, lambda: rig.gcode.run_script("SELF_ABORT")), until=0.1
    )
    rig.gcode.check_abort()


def test_abort_ends_a_long_dwell(rig):
    dwells = []

    def dwell(delay):
        dwells.append(delay)
        if len(dwells) == 3:
            rig.gcode.abort("stop")

    helper = SimpleNamespace(
        printer=SimpleNamespace(lookup_object=lambda name: rig.gcode),
        toolhead=SimpleNamespace(dwell=dwell),
    )
    rig.gcode.register_command(
        "DWELL", lambda gcmd: ToolHeadCommandHelper.cmd_G4(helper, gcmd)
    )
    errors = run(
        rig, (0.0, lambda: rig.gcode.run_script("DWELL P=10000")), until=0.1
    )
    assert [type(e) for e in errors] == [WaitInterruption]
    assert dwells == [0.5] * 3

    dwells[:] = [0.0] * 3
    assert not run(
        rig, (0.0, lambda: rig.gcode.run_script("DWELL P=1200")), until=0.1
    )
    assert dwells[3:] == pytest.approx([0.5, 0.7])
