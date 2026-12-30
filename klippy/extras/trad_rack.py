# Trad Rack multimaterial system support
#
# Copyright (C) 2022-2026 Ryan Ghosh <rghosh776@gmail.com>
# based on code by Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
import os
import time
from collections import deque

from klippy import chelper, toolhead
from klippy.gcode import CommandError
from klippy.kinematics import extruder as kinematics_extruder
from klippy.stepper import LookupMultiRail

from .homing import Homing, HomingMove

SERVO_NAME = "servo tr_servo"
SELECTOR_STEPPER_NAME = "stepper_tr_selector"
FIL_DRIVER_STEPPER_NAME = "stepper_tr_fil_driver"


class TradRack:
    # variables saved with save_variables
    VARS_CALIB_BOWDEN_LOAD_LENGTH = "tr_calib_bowden_load_length"
    VARS_CALIB_BOWDEN_UNLOAD_LENGTH = "tr_calib_bowden_unload_length"
    VARS_CONFIG_BOWDEN_LENGTH = "tr_config_bowden_length"
    VARS_TOOL_STATUS = "tr_state_tool_status"
    VARS_HEATER_TARGET = "tr_last_heater_target"
    VARS_ACTIVE_LANE = "tr_active_lane"
    VARS_ENCODER_LOAD_EDGES = "tr_encoder_load_edges"
    VARS_SOFT_LANES = "tr_soft_lanes"

    # push to the toolhead sensor (toolhead_load_push_dist), all in mm
    PUSH_STEP = 50.0
    PUSH_MIN_PROGRESS = 5.0  # less than this per step: the filament is stuck
    SOFT_PAST_SENSOR = 10.0  # soft lanes: this far past counts as loaded
    PUSH_PAST_SENSOR = 100.0  # this far past the sensor: it doesn't work

    # gcode states
    GCODE_STATE_TOOLCHANGE = "TR_TOOLCHANGE_STATE"

    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.printer.register_event_handler(
            "klippy:connect", self.handle_connect
        )
        self.printer.register_event_handler("klippy:ready", self.handle_ready)

        # read spool and buffer pull speeds
        self.spool_pull_speed = config.getfloat(
            "spool_pull_speed", default=100.0, above=0.0
        )
        self.buffer_pull_speed = config.getfloat(
            "buffer_pull_speed", default=self.spool_pull_speed, above=0.0
        )

        # create toolhead
        self.tr_toolhead = TradRackToolHead(
            config,
            self.buffer_pull_speed,
            lambda: self.extruder_sync_manager.is_extruder_synced(),
        )
        self.sel_max_velocity, _ = self.tr_toolhead.get_sel_max_velocity()

        # get servo
        self.servo = TradRackServo(
            self.printer.load_object(config, SERVO_NAME), self.tr_toolhead
        )

        # get kinematics and filament driver endstops
        self.tr_kinematics = self.tr_toolhead.get_kinematics()
        self.fil_driver_endstops = (
            self.tr_kinematics.get_fil_driver_rail().get_endstops()
        )

        # set up toolhead filament sensor
        toolhead_fil_sensor_pin = config.get("toolhead_fil_sensor_pin", None)
        self.toolhead_fil_endstops = []
        if toolhead_fil_sensor_pin is not None:
            # register endstop
            ppins = self.printer.lookup_object("pins")
            mcu_endstop = ppins.setup_pin("endstop", toolhead_fil_sensor_pin)
            name = "toolhead_fil_sensor"
            self.toolhead_fil_endstops.append((mcu_endstop, name))
            query_endstops = self.printer.load_object(config, "query_endstops")
            query_endstops.register_endstop(mcu_endstop, name)

            # add filament driver stepper to endstop
            for (
                stepper
            ) in self.tr_kinematics.get_fil_driver_rail().get_steppers():
                mcu_endstop.add_stepper(stepper)

            # watch the toolhead sensor for the tail of a run-out spool
            # (only active while printing out the tail, see
            # print_runout_tail)
            self.toolhead_tail_sensor = TradRackRunoutSensor(
                config, self.handle_tail_runout, toolhead_fil_sensor_pin
            )
        else:
            self.toolhead_tail_sensor = None

        # set up selector sensor as a runout sensor
        pin = config.getsection(FIL_DRIVER_STEPPER_NAME).get("endstop_pin")
        self.selector_sensor = TradRackRunoutSensor(
            config, self.handle_runout, pin
        )

        # read lane count and get lane positions
        self.lane_count = config.getint("lane_count", minval=2)
        self.lane_position_manager = TradRackLanePositionManager(
            self.lane_count, config
        )
        self.lane_positions = self.lane_position_manager.get_lane_positions()

        # create bowden length filters
        bowden_samples = config.getint(
            "bowden_length_samples", default=10, minval=1
        )
        self.bowden_load_length_filter = MovingAverageFilter(bowden_samples)
        self.bowden_unload_length_filter = MovingAverageFilter(bowden_samples)

        # create extruder sync manager
        self.extruder_sync_manager = TradRackExtruderSyncManager(
            self.printer,
            self.tr_toolhead,
            self.tr_kinematics.get_fil_driver_rail(),
        )

        # read other values
        self.servo_down_angle = config.getfloat("servo_down_angle")
        self.servo_up_angle = config.getfloat("servo_up_angle")
        self.servo_wait = (
            config.getfloat("servo_wait_ms", default=500.0, above=0.0) / 1000.0
        )
        self.selector_unload_length = config.getfloat(
            "selector_unload_length", above=0.0
        )
        self.selector_unload_length_extra = config.getfloat(
            "selector_unload_length_extra", default=0.0, minval=0.0
        )
        self.eject_length = config.getfloat(
            "eject_length", default=30.0, above=0.0
        )
        self.config_bowden_length = self.bowden_load_length = (
            self.bowden_unload_length
        ) = config.getfloat("bowden_length", above=0.0)
        self.extruder_load_length = config.getfloat(
            "extruder_load_length", above=0.0
        )
        self.hotend_load_length = config.getfloat(
            "hotend_load_length", above=0.0
        )
        if self.toolhead_fil_endstops:
            self.toolhead_unload_length = config.getfloat(
                "toolhead_unload_length", minval=0.0
            )
        else:
            self.toolhead_unload_length = config.getfloat(
                "toolhead_unload_length",
                default=self.extruder_load_length + self.hotend_load_length,
                above=0.0,
            )
        self.selector_sense_speed = config.getfloat(
            "selector_sense_speed", default=40.0, above=0.0
        )
        self.selector_unload_speed = config.getfloat(
            "selector_unload_speed", default=60.0, above=0.0
        )
        self.eject_speed = config.getfloat(
            "eject_speed", default=80.0, above=0.0
        )
        self.toolhead_sense_speed = config.getfloat(
            "toolhead_sense_speed", default=self.selector_sense_speed, above=0.0
        )
        self.extruder_load_speed = config.getfloat(
            "extruder_load_speed", default=60.0, above=0.0
        )
        self.hotend_load_speed = config.getfloat(
            "hotend_load_speed", default=7.0, above=0.0
        )
        self.toolhead_unload_speed = config.getfloat(
            "toolhead_unload_speed", default=self.extruder_load_speed, above=0.0
        )
        self.load_with_toolhead_sensor = config.getboolean(
            "load_with_toolhead_sensor", True
        )
        self.unload_with_toolhead_sensor = config.getboolean(
            "unload_with_toolhead_sensor", True
        )
        self.fil_homing_retract_dist = config.getfloat(
            "fil_homing_retract_dist", 20.0, minval=0.0
        )
        self.target_toolhead_homing_dist = config.getfloat(
            "target_toolhead_homing_dist",
            max(10.0, self.toolhead_unload_length),
            above=0.0,
        )
        self.target_selector_homing_dist = config.getfloat(
            "target_selector_homing_dist", 10.0, above=0.0
        )
        self.fil_homing_lengths = {
            "user load lane": (
                config.getint(
                    "load_lane_time",
                    default=15,
                    minval=self.selector_unload_length
                    / self.selector_sense_speed,
                )
                * self.selector_sense_speed
            ),
            "load selector": config.getfloat(
                "load_selector_homing_dist",
                default=self.selector_unload_length * 2,
                above=self.selector_unload_length,
            ),
            "bowden load": config.getfloat(
                "bowden_load_homing_dist",
                default=self.config_bowden_length,
                above=self.target_toolhead_homing_dist,
            ),
            "bowden unload": config.getfloat(
                "bowden_unload_homing_dist",
                default=self.config_bowden_length,
                above=self.target_selector_homing_dist,
            ),
            "unload toolhead": config.getfloat(
                "unload_toolhead_homing_dist",
                default=(self.extruder_load_length + self.hotend_load_length)
                * 2,
                above=0.0,
            ),
        }
        self.sync_to_extruder = config.getboolean("sync_to_extruder", False)
        self.user_wait_time = config.getint(
            "user_wait_time", default=15, minval=-1
        )
        register_toolchange_commands = config.getboolean(
            "register_toolchange_commands", default=True
        )
        self.save_active_lane = config.getboolean("save_active_lane", True)
        self.keep_servo_down_after_lane_load = config.getboolean(
            "keep_servo_down_after_lane_load", False
        )
        self.log_bowden_lengths = config.getboolean("log_bowden_lengths", False)
        self.print_runout_tail = config.getboolean("print_runout_tail", False)
        if self.print_runout_tail and self.toolhead_tail_sensor is None:
            raise config.error(
                "print_runout_tail requires toolhead_fil_sensor_pin"
            )
        self.unload_requires_heat = config.getboolean(
            "unload_requires_heat", True
        )
        self.cold_unload_moves_extruder = config.getboolean(
            "cold_unload_moves_extruder", False
        )
        self._cold_extrude_restore = None
        if not self.unload_requires_heat and not (
            self.toolhead_fil_endstops and self.unload_with_toolhead_sensor
        ):
            raise config.error(
                "unload_requires_heat: False requires toolhead_fil_sensor_pin"
                " and unload_with_toolhead_sensor, so that an incomplete cut"
                " can be detected"
            )

        # lane change sensor checks (all off unless configured)
        encoder_pin = config.get("bowden_encoder_pin", None)
        if encoder_pin is not None:
            self.bowden_encoder = TradRackBowdenEncoder(config, encoder_pin)
        else:
            self.bowden_encoder = None
        self.encoder_min_ratio = config.getfloat(
            "bowden_encoder_min_ratio", 0.5, above=0.0, maxval=1.0
        )
        self.encoder_blind_length = config.getfloat(
            "bowden_encoder_blind_length", 0.0, minval=0.0
        )
        self.encoder_min_check_length = config.getfloat(
            "bowden_encoder_min_check_length", 10.0, minval=0.0
        )
        self.encoder_settle_time = config.getfloat(
            "bowden_encoder_settle_time", 0.1, minval=0.0
        )
        self.bowden_switch_name = config.get("bowden_switch_sensor", None)
        self.bowden_switch = None
        self.belay_name = config.get("belay", None)
        self.belay = None
        self.belay_max_stuck_distance = config.getfloat(
            "belay_max_stuck_distance", 0.0, minval=0.0
        )
        self.belay_check_before_load = config.getboolean(
            "belay_check_before_load", True
        )
        self.check_toolhead_clear_before_load = config.getboolean(
            "check_toolhead_clear_before_load", False
        )
        if self.check_toolhead_clear_before_load and not (
            self.toolhead_fil_endstops
        ):
            raise config.error(
                "check_toolhead_clear_before_load requires"
                " toolhead_fil_sensor_pin"
            )
        self.toolhead_load_attempts = 0
        self.bowden_unload_attempts = 0
        self.bowden_unload_retries = config.getint(
            "bowden_unload_retries", 0, minval=0, maxval=3
        )
        if self.bowden_unload_retries and self.bowden_encoder is None:
            raise config.error(
                "bowden_unload_retries requires bowden_encoder_pin (a retry is"
                " only made when the encoder shows the filament stopped)"
            )
        self.toolhead_load_retries = config.getint(
            "toolhead_load_retries", 0, minval=0, maxval=3
        )
        if self.toolhead_load_retries and self.bowden_encoder is None:
            raise config.error(
                "toolhead_load_retries requires bowden_encoder_pin (a retry is"
                " only made when the encoder shows the filament got stuck)"
            )
        self.selector_load_retries = config.getint(
            "selector_load_retries", 0, minval=0, maxval=5
        )
        # lanes with soft filament (TPU): lane -> unload temperature
        self.soft_lanes = {}
        self.soft_unload_length = config.getfloat(
            "soft_unload_length",
            self.extruder_load_length + self.hotend_load_length + 10.0,
            above=0.0,
        )
        self.soft_unload_speed = config.getfloat(
            "soft_unload_speed", 10.0, above=0.0
        )
        self.encoder_load_edges = None
        self.toolhead_load_push_dist = config.getfloat(
            "toolhead_load_push_dist", 0.0, minval=0.0
        )
        self.toolhead_load_push_speed = config.getfloat(
            "toolhead_load_push_speed",
            min(10.0, self.toolhead_sense_speed),
            above=0.0,
        )
        self.belay_watch = None
        self.belay_fault = None
        self.tail_purge_chunk = config.getfloat(
            "tail_purge_check_length", 50.0, above=0.0
        )
        self.tail_purge_speed = config.getfloat(
            "tail_purge_speed", default=4.0, above=0.0
        )
        self.tail_purge_length = config.getfloat(
            "tail_purge_length", default=None, above=0.0
        )

        # other variables
        self.toolhead = None
        self.curr_lane = None  # which lane the selector is positioned at
        self.active_lane = None  # lane currently loaded in the toolhead
        self.retry_lane = None  # lane to reload before resuming
        self.next_lane = None  # next lane to load to toolhead
        self.next_tool = None  # next tool to load to toolhead
        self.servo_raised = None
        self.lanes_buffered = [False] * self.lane_count
        self.bowden_load_calibrated = False
        self.bowden_unload_calibrated = False
        self.bowden_load_lengths_filename = os.path.expanduser(
            "~/bowden_load_lengths.csv"
        )
        self.bowden_unload_lengths_filename = os.path.expanduser(
            "~/bowden_unload_lengths.csv"
        )
        self.ignore_next_unload_length = False
        self.last_heater_target = 0.0
        self.tr_next_generator = None
        self.selector_pos_uncertain = False
        self.variables = None

        # resume variables
        self.resume_callbacks = {
            "load toolhead": self._resume_load_toolhead,
            "check condition": self._resume_check_condition,
            "runout": self._resume_runout,
        }
        self.resume_stack = deque()

        # tool mapping
        self.lanes_dead = [False] * self.lane_count
        self.tool_map = []
        self.default_lanes = []
        self._reset_tool_map()

        # runout variables
        self.tail_lane = None  # lane whose tail is being printed out
        self.runout_lane = None
        self.runout_steps_done = 0
        self.replacement_lane = None

        # custom user macros
        gcode_macro = self.printer.load_object(config, "gcode_macro")
        self.pre_unload_macro = gcode_macro.load_template(
            config, "pre_unload_gcode", ""
        )
        self.post_unload_macro = gcode_macro.load_template(
            config, "post_unload_gcode", ""
        )
        self.pre_load_macro = gcode_macro.load_template(
            config, "pre_load_gcode", ""
        )
        self.toolhead_sensor_macro = None
        if config.get("toolhead_sensor_gcode", None) is not None:
            self.toolhead_sensor_macro = gcode_macro.load_template(
                config, "toolhead_sensor_gcode"
            )
        self.toolhead_sensor_gcode_dist = config.getfloat(
            "toolhead_sensor_gcode_dist",
            default=0.0,
            minval=0.0,
            maxval=self.extruder_load_length,
        )
        self.post_load_macro = gcode_macro.load_template(
            config, "post_load_gcode", ""
        )
        self.pause_macro = gcode_macro.load_template(
            config, "pause_gcode", "PAUSE"
        )
        self.resume_macro = gcode_macro.load_template(
            config, "resume_gcode", "RESUME"
        )

        # register gcode commands
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode.register_command(
            "_TR_LOAD_SAVED_STATE", self._load_saved_state
        )
        self.gcode.register_command(
            "_TR_HANDLE_BELAY_STUCK", self._handle_belay_stuck_cmd
        )
        self.gcode.register_command("_TR_HANDLE_RUNOUT", self._handle_runout)
        self.gcode.register_command(
            "_TR_HANDLE_TAIL_RUNOUT", self._handle_tail_runout
        )
        self.gcode.register_command(
            "_TR_IDLE_RESUME", self._unload_toolhead_and_resume
        )
        self.gcode.register_command(
            "TR_HOME", self.cmd_TR_HOME, desc=self.cmd_TR_HOME_help
        )
        self.gcode.register_command(
            "TR_GO_TO_LANE",
            self.cmd_TR_GO_TO_LANE,
            desc=self.cmd_TR_GO_TO_LANE_help,
        )
        self.gcode.register_command(
            "TR_LOAD_LANE",
            self.cmd_TR_LOAD_LANE,
            desc=self.cmd_TR_LOAD_LANE_help,
        )
        self.gcode.register_command(
            "TR_LOAD_TOOLHEAD",
            self.cmd_TR_LOAD_TOOLHEAD,
            desc=self.cmd_TR_LOAD_TOOLHEAD_help,
        )
        self.gcode.register_command(
            "TR_UNLOAD_TOOLHEAD",
            self.cmd_TR_UNLOAD_TOOLHEAD,
            desc=self.cmd_TR_UNLOAD_TOOLHEAD_help,
        )
        self.gcode.register_command(
            "TR_SERVO_DOWN",
            self.cmd_TR_SERVO_DOWN,
            desc=self.cmd_TR_SERVO_DOWN_help,
        )
        self.gcode.register_command(
            "TR_SERVO_UP", self.cmd_TR_SERVO_UP, desc=self.cmd_TR_SERVO_UP_help
        )
        self.gcode.register_command(
            "TR_SERVO_TEST",
            self.cmd_TR_SERVO_TEST,
            desc=self.cmd_TR_SERVO_TEST_help,
        )
        self.gcode.register_command(
            "TR_SET_ACTIVE_LANE",
            self.cmd_TR_SET_ACTIVE_LANE,
            desc=self.cmd_TR_SET_ACTIVE_LANE_help,
        )
        self.gcode.register_command(
            "TR_RESET_ACTIVE_LANE",
            self.cmd_TR_RESET_ACTIVE_LANE,
            desc=self.cmd_TR_RESET_ACTIVE_LANE_help,
        )
        self.gcode.register_command(
            "TR_SET_SOFT_LANE",
            self.cmd_TR_SET_SOFT_LANE,
            desc=self.cmd_TR_SET_SOFT_LANE_help,
        )
        self.gcode.register_command(
            "TR_RESUME", self.cmd_TR_RESUME, desc=self.cmd_TR_RESUME_help
        )
        self.gcode.register_command(
            "TR_LOCATE_SELECTOR",
            self.cmd_TR_LOCATE_SELECTOR,
            desc=self.cmd_TR_LOCATE_SELECTOR_help,
        )
        self.gcode.register_command(
            "TR_CALIBRATE_SELECTOR",
            self.cmd_TR_CALIBRATE_SELECTOR,
            desc=self.cmd_TR_CALIBRATE_SELECTOR_help,
        )
        self.gcode.register_command(
            "TR_NEXT", self.cmd_TR_NEXT, desc=self.cmd_TR_NEXT_help
        )
        self.gcode.register_command(
            "TR_SET_HOTEND_LOAD_LENGTH",
            self.cmd_TR_SET_HOTEND_LOAD_LENGTH,
            desc=self.cmd_TR_SET_HOTEND_LOAD_LENGTH_help,
        )
        self.gcode.register_command(
            "TR_DISCARD_BOWDEN_LENGTHS",
            self.cmd_TR_DISCARD_BOWDEN_LENGTHS,
            desc=self.cmd_TR_DISCARD_BOWDEN_LENGTHS_help,
        )
        self.gcode.register_command(
            "TR_SYNC_TO_EXTRUDER",
            self.cmd_TR_SYNC_TO_EXTRUDER,
            desc=self.cmd_TR_SYNC_TO_EXTRUDER_help,
        )
        self.gcode.register_command(
            "TR_UNSYNC_FROM_EXTRUDER",
            self.cmd_TR_UNSYNC_FROM_EXTRUDER,
            desc=self.cmd_TR_UNSYNC_FROM_EXTRUDER_help,
        )
        self.gcode.register_command(
            "TR_ASSIGN_LANE",
            self.cmd_TR_ASSIGN_LANE,
            desc=self.cmd_TR_ASSIGN_LANE_help,
        )
        self.gcode.register_command(
            "TR_SET_DEFAULT_LANE",
            self.cmd_TR_SET_DEFAULT_LANE,
            desc=self.cmd_TR_SET_DEFAULT_LANE_help,
        )
        self.gcode.register_command(
            "TR_RESET_TOOL_MAP",
            self.cmd_TR_RESET_TOOL_MAP,
            desc=self.cmd_TR_RESET_TOOL_MAP_help,
        )
        self.gcode.register_command(
            "TR_PRINT_TOOL_MAP",
            self.cmd_TR_PRINT_TOOL_MAP,
            desc=self.cmd_TR_PRINT_TOOL_MAP_help,
        )
        self.gcode.register_command(
            "TR_PRINT_TOOL_GROUPS",
            self.cmd_TR_PRINT_TOOL_GROUPS,
            desc=self.cmd_TR_PRINT_TOOL_GROUPS_help,
        )
        if register_toolchange_commands:
            for i in range(self.lane_count):
                self.gcode.register_command(
                    "T{}".format(i),
                    lambda params, t=i: self.cmd_TR_LOAD_TOOLHEAD(
                        self.gcode._get_extended_params(params),
                        tool_override=t,
                    ),
                    desc=(
                        "Load filament from Trad Rack into the toolhead from"
                        " tool {}".format(i)
                    ),
                )

    def handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")
        save_variables = self.printer.lookup_object("save_variables", None)
        if save_variables is None:
            raise self.printer.config_error(
                "[save_variables] is required for trad_rack"
            )
        self.variables = save_variables.allVariables
        if self.bowden_switch_name is not None:
            name = "filament_switch_sensor " + self.bowden_switch_name
            self.bowden_switch = self.printer.lookup_object(name, None)
            if self.bowden_switch is None:
                raise self.printer.config_error(
                    "trad_rack: bowden_switch_sensor: no [%s] section" % name
                )
        if self.belay_name is not None:
            name = "belay " + self.belay_name
            self.belay = self.printer.lookup_object(name, None)
            if self.belay is None:
                raise self.printer.config_error(
                    "trad_rack: belay: no [%s] section" % name
                )
            if self.belay_max_stuck_distance:
                self.belay_watch = TradRackBelayWatch(
                    self.printer,
                    self.belay,
                    self.belay_max_stuck_distance,
                    self._handle_belay_stuck,
                )
                self.printer.register_event_handler(
                    "trad_rack:synced_to_extruder", self._start_belay_watch
                )
                self.printer.register_event_handler(
                    "trad_rack:unsyncing_from_extruder", self.belay_watch.stop
                )

    def handle_ready(self):
        self.gcode.run_script("_TR_LOAD_SAVED_STATE")

    def _load_saved_state(self, gcmd):
        # load bowden lengths if the user has not changed the config value
        prev_config_bowden_length = self.variables.get(
            self.VARS_CONFIG_BOWDEN_LENGTH
        )
        if (
            prev_config_bowden_length
            and self.config_bowden_length == prev_config_bowden_length
        ):
            # update load length
            load_length_stats = self.variables.get(
                self.VARS_CALIB_BOWDEN_LOAD_LENGTH
            )
            if load_length_stats:
                self.bowden_load_length = load_length_stats["new_set_length"]
                for _ in range(load_length_stats["sample_count"]):
                    self.bowden_load_length_filter.update(
                        self.bowden_load_length
                    )

            # update unload length
            unload_length_stats = self.variables.get(
                self.VARS_CALIB_BOWDEN_UNLOAD_LENGTH
            )
            if unload_length_stats:
                self.bowden_unload_length = unload_length_stats[
                    "new_set_length"
                ]
                for _ in range(unload_length_stats["sample_count"]):
                    self.bowden_unload_length_filter.update(
                        self.bowden_unload_length
                    )
        else:
            # save bowden_length config value
            gcmd.run_script(
                'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
                % (self.VARS_CONFIG_BOWDEN_LENGTH, self.config_bowden_length)
            )

        # load last heater target
        self.last_heater_target = self.variables.get(
            self.VARS_HEATER_TARGET, 0.0
        )

        # load soft lanes and the encoder distance to the toolhead sensor
        self.soft_lanes = {
            int(lane): float(temp)
            for lane, temp in self.variables.get(
                self.VARS_SOFT_LANES, {}
            ).items()
        }
        self.encoder_load_edges = self.variables.get(
            self.VARS_ENCODER_LOAD_EDGES
        )

    def handle_runout(self, eventtime):
        self.gcode.run_script("_TR_HANDLE_RUNOUT")

    def handle_tail_runout(self, eventtime):
        self.gcode.run_script("_TR_HANDLE_TAIL_RUNOUT")

    def _handle_runout(self, gcmd):
        # print out the filament left in the bowden tube instead of pausing,
        # if the toolhead still has it. The spool's tail has already left the
        # lane module's drive gear by the time it clears the selector sensor,
        # so Trad Rack could not pull the segment back anyway.
        if (
            self.print_runout_tail
            and self.active_lane is not None
            and self._query_toolhead_sensor()
        ):
            self.tail_lane = self.active_lane
            self.lanes_buffered[self.tail_lane] = False
            self.lanes_dead[self.tail_lane] = True
            self.toolhead_tail_sensor.set_active(True)
            self.gcode.respond_info(
                "Runout detected at selector on lane {} (tool {}). Printing"
                " the filament left in the bowden tube; the print will pause"
                " when its tail reaches the toolhead sensor.".format(
                    self.tail_lane, self.tool_map[self.tail_lane]
                )
            )
            self.printer.send_event("trad_rack:tail_started")
            return

        # send pause command
        pause_resume = self.printer.lookup_object("pause_resume")
        pause_resume.send_pause_command()
        # self.printer.get_reactor().pause(eventtime + self.pause_delay)

        # set up resume callback and run pause gcode
        self._set_up_resume_and_pause("runout", {}, gcmd)

        # note runout
        self.runout_lane = self.active_lane
        self._set_active_lane(None, gcmd)
        self.lanes_buffered[self.runout_lane] = False
        self.lanes_dead[self.runout_lane] = True
        self.gcode.respond_info(
            "Runout detected at selector on lane {} (tool {})".format(
                self.runout_lane, self.tool_map[self.runout_lane]
            )
        )

        # unload filament and reload from a new lane
        self.runout_steps_done = 0
        gcmd.run_script("TR_RESUME")

    def _handle_tail_runout(self, gcmd):
        if self.tail_lane is None:
            return

        # send pause command
        pause_resume = self.printer.lookup_object("pause_resume")
        pause_resume.send_pause_command()

        # set up resume callback and run pause gcode
        self._set_up_resume_and_pause("runout", {}, gcmd)

        # note runout. Only a short stub is left, from the toolhead sensor
        # down to the nozzle: there is nothing to cut or unload. Loading the
        # next filament pushes the stub through the nozzle.
        self.runout_lane = self.tail_lane
        self._end_tail(gcmd)
        self.gcode.respond_info(
            "Tail of lane {} (tool {}) reached the toolhead sensor".format(
                self.runout_lane, self.tool_map[self.runout_lane]
            )
        )

        # reload from a new lane (skipping the unload)
        self.runout_steps_done = 1
        gcmd.run_script("TR_RESUME")

    def _end_tail(self, gcmd):
        # leave the print-out-the-tail state: the toolhead no longer holds a
        # lane's filament that Trad Rack can unload
        self._clear_tail()
        self._set_active_lane(None, gcmd)
        self._raise_servo()
        self.tr_toolhead.wait_moves()
        self.extruder_sync_manager.unsync()

    def _purge_tail(self, gcmd, min_temp=0.0, exact_temp=0.0):
        # push the rest of a run-out lane's filament out through the nozzle
        # (it cannot be pulled back: the lane's drive gear no longer holds it)
        lane = self.tail_lane
        if self.toolhead_tail_sensor is not None:
            self.toolhead_tail_sensor.set_active(False)
        if self._query_toolhead_sensor():
            self._wait_for_heater_temp(gcmd, min_temp, exact_temp)
            if self.tail_purge_length is not None:
                length = self.tail_purge_length
            else:
                length = (
                    max(self.bowden_load_length, self.bowden_unload_length)
                    + self.fil_homing_lengths["bowden load"]
                )
            self.gcode.respond_info(
                "Purging the rest of lane {} through the nozzle (up to {:.0f}"
                " mm at {:.1f} mm/s)".format(
                    lane, length, self.tail_purge_speed
                )
            )
            self._raise_servo()
            self.tr_toolhead.wait_moves()
            self.extruder_sync_manager.sync_extruder_to_fil_driver()
            try:
                self._purge_tail_moves(lane, length, gcmd)
            except self.printer.command_error:
                self.extruder_sync_manager.unsync()
                if self.toolhead_tail_sensor is not None:
                    self.toolhead_tail_sensor.set_active(True)
                logging.warning(
                    "trad_rack: Tail purge homing move failed", exc_info=True
                )
                raise
        self._end_tail(gcmd)
        self.gcode.respond_info("Lane {} purged".format(lane))

    def _purge_tail_moves(self, lane, length, gcmd):
        # push until the toolhead sensor clears. With a bowden encoder and
        # switch, push in steps: while the tail is still at the switch the
        # encoder has to see it move, so a stub stuck in the toolhead stops
        # the purge after one step instead of purging into nothing.
        check = (
            self.bowden_encoder is not None and self.bowden_switch is not None
        )
        step = self.tail_purge_chunk if check else length
        done = 0.0
        while done < length:
            move = min(step, length - done)
            at_switch = self._bowden_switch_present()
            mark = self._encoder_mark()
            pos = self.tr_toolhead.get_position()
            pos[1] += move
            hmove = HomingMove(
                self.printer,
                self.toolhead_fil_endstops,
                self.tr_toolhead,
                gcmd,
            )
            try:
                hmove.homing_move(pos, self.tail_purge_speed, triggered=False)
                return
            except self.printer.command_error:
                pass
            done += move
            if check and at_switch:
                shortfall = self._encoder_shortfall(mark, move)
                if shortfall is not None:
                    raise self.printer.command_error(
                        self._encoder_error(
                            lane,
                            "the purge of the run-out tail",
                            shortfall,
                            "Something is stuck in the toolhead (a stub or a"
                            " clog) or the extruder is slipping; stopped after"
                            " {:.0f} mm.".format(done),
                        )
                    )
        raise self.printer.command_error(
            "Failed to purge the rest of lane {}: toolhead sensor"
            " still triggered after {:.0f} mm".format(lane, length)
        )

    # gcode commands
    cmd_TR_HOME_help = "Home Trad Rack's selector"

    def cmd_TR_HOME(self, gcmd):
        # check for filament in the selector
        if self._query_selector_sensor():
            raise self.printer.command_error(
                "Cannot home with filament in selector"
            )

        # reset current lane
        self.curr_lane = None

        # raise servo
        self._raise_servo()

        # home selector
        homing_state = TradRackHoming(self.printer, self.tr_toolhead, gcmd)
        homing_state.set_axes([0])
        try:
            self.tr_kinematics.home(homing_state)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Homing failed due to printer shutdown"
                )
            print_time = self.tr_toolhead.get_last_move_time()
            stepper_enable = self.printer.lookup_object("stepper_enable")
            enable = stepper_enable.lookup_enable(SELECTOR_STEPPER_NAME)
            enable.motor_disable(print_time)
            # home_rails() already marked the selector as homed at an assumed
            # position
            self.tr_kinematics.note_selector_not_homed()
            raise

        # unmark selector position as uncertain
        self.selector_pos_uncertain = False

    cmd_TR_GO_TO_LANE_help = "Move Trad Rack's selector to a filament lane"

    def cmd_TR_GO_TO_LANE(self, gcmd):
        self._go_to_lane(gcmd.get_int("LANE", None))

    cmd_TR_LOAD_LANE_help = (
        "Load filament from the spool into Trad Rack in the specified lane"
    )

    def cmd_TR_LOAD_LANE(self, gcmd):
        lane = gcmd.get_int("LANE", None)
        self._load_lane(lane, gcmd.get_int("RESET_SPEED", 1), True, gcmd=gcmd)
        self.lanes_dead[lane] = False

    cmd_TR_LOAD_TOOLHEAD_help = "Load filament from Trad Rack into the toolhead"

    def cmd_TR_LOAD_TOOLHEAD(self, gcmd, tool_override=None):
        start_lane = self.active_lane
        lane = gcmd.get_int("LANE", None)
        if tool_override is not None:
            tool = tool_override
        else:
            tool = gcmd.get_int("TOOL", None)

        # select lane
        if lane is None:
            # check tool
            self._check_tool_valid(tool)

            # get default lane for the selected tool
            lane = self.default_lanes[tool]
            if lane is None:
                gcmd.respond_info(
                    "Tool {tool} has no lanes assigned to it. Use"
                    " TR_ASSIGN_LANE LANE=&lt;lane index&gt; TOOL={tool} to"
                    " assign a lane to tool {tool}, then use TR_RESUME to"
                    " continue.".format(tool=str(tool))
                )

                # set up resume callback and pause the print
                # (and wait for user to resume)
                resume_kwargs = {
                    "condition": (
                        lambda t=tool: self.default_lanes[t] is not None
                    ),
                    "action": lambda resume_gcmd, g=gcmd, t=tool_override: (
                        self.cmd_TR_LOAD_TOOLHEAD(
                            g.with_new_context(resume_gcmd),
                            tool_override=t,
                        )
                    ),
                    "fail_msg": (
                        "Cannot resume. Please use TR_ASSIGN_LANE to assign a"
                        " lane to tool %d, then use TR_RESUME." % tool
                    ),
                }
                self._set_up_resume_and_pause(
                    "check condition", resume_kwargs, gcmd
                )
                return

        # load toolhead
        try:
            self._load_toolhead(
                lane,
                tool,
                gcmd.get_float("MIN_TEMP", 0.0, minval=0.0),
                gcmd.get_float("EXACT_TEMP", 0.0, minval=0.0),
                gcmd.get_float("BOWDEN_LENGTH", None, minval=0.0),
                gcmd.get_float("EXTRUDER_LOAD_LENGTH", None, minval=0.0),
                gcmd.get_float("HOTEND_LOAD_LENGTH", None, minval=0.0),
                gcmd=gcmd,
            )
        except TradRackLoadError:
            logging.warning(
                "trad_rack: Toolchange from lane {} to {} failed".format(
                    start_lane, lane
                ),
                exc_info=True,
            )

            # set up resume callback and pause the print
            # (and wait for user to resume)
            self._set_up_resume_and_pause("load toolhead", {}, gcmd)
        except SelectorNotHomedError:
            gcmd.respond_info(
                "Selector not homed. Use TR_LOCATE_SELECTOR (or TR_HOME to home"
                " the selector directly), then use TR_RESUME to continue."
            )

            # set up resume callback and pause the print
            # (and wait for user to resume)
            resume_kwargs = {
                "condition": self._is_selector_homed,
                "action": lambda resume_gcmd, g=gcmd, t=tool_override: (
                    self.cmd_TR_LOAD_TOOLHEAD(
                        g.with_new_context(resume_gcmd), tool_override=t
                    )
                ),
                "fail_msg": (
                    "Cannot resume. Please use either TR_LOCATE_SELECTOR or"
                    " TR_HOME to home the selector, then use TR_RESUME."
                ),
            }
            self._set_up_resume_and_pause(
                "check condition", resume_kwargs, gcmd
            )

    cmd_TR_UNLOAD_TOOLHEAD_help = "Unload filament from the toolhead"

    def cmd_TR_UNLOAD_TOOLHEAD(self, gcmd):
        try:
            # unload toolhead
            self._unload_toolhead(
                gcmd.get_float("MIN_TEMP", 0.0, minval=0.0),
                gcmd.get_float("EXACT_TEMP", 0.0, minval=0.0),
                gcmd=gcmd,
            )
        finally:
            # reset lane speed (in case the user is removing/swapping the spool)
            if gcmd.get_int("RESET_SPEED", 1) and self.curr_lane is not None:
                self.lanes_buffered[self.curr_lane] = False

    cmd_TR_SERVO_DOWN_help = "Lower the servo"

    def cmd_TR_SERVO_DOWN(self, gcmd):
        if not gcmd.get_int("FORCE", 0):
            # check that the selector is at a lane
            if not self._can_lower_servo():
                raise self.printer.command_error(
                    "Selector must be moved to a lane before lowering the servo"
                )

        # lower servo
        self._lower_servo()

    cmd_TR_SERVO_UP_help = "Raise the servo"

    def cmd_TR_SERVO_UP(self, gcmd):
        # raise servo
        self._raise_servo()

    cmd_TR_SERVO_TEST_help = (
        "Test an angle for Trad Rack's servo relative to servo_down_angle"
    )

    def cmd_TR_SERVO_TEST(self, gcmd):
        # get commanded and raw angles
        cmd_angle = gcmd.get_float(
            "ANGLE", abs(self.servo_up_angle - self.servo_down_angle)
        )
        if self.servo_up_angle > self.servo_down_angle:
            raw_angle = self.servo_down_angle + cmd_angle

            def raw_to_cmd(raw):
                return raw - self.servo_down_angle

        else:
            raw_angle = self.servo_down_angle - cmd_angle

            def raw_to_cmd(raw):
                return self.servo_down_angle - raw

        # display angles
        gcmd.respond_info(
            "commanded angle: %.3f\nraw angle: %.3f" % (cmd_angle, raw_angle)
        )

        # check raw angle
        max_angle = self.servo.get_max_angle()
        if raw_angle > max_angle:
            raise self.printer.command_error(
                "Raw angle is above the maximum of %.3f (corresponding to a"
                " commanded angle of %.3f). If the servo is not rotating far"
                " enough, try increasing maximum_pulse_width in the [%s]"
                " section in the config file."
                % (max_angle, raw_to_cmd(max_angle), SERVO_NAME)
            )
        elif raw_angle < 0.0:
            raise self.printer.command_error(
                "Raw angle is below the minimum of 0.0 (corresponding to a"
                " commanded angle of %.3f). If the servo is not rotating far"
                " enough, try decreasing minimum_pulse_width in the [%s]"
                " section in the config file." % (raw_to_cmd(0.0), SERVO_NAME)
            )

        # set servo
        self.servo.set_servo(angle=raw_angle)

    cmd_TR_SET_ACTIVE_LANE_help = (
        "Set lane number that is currently loaded in the toolhead"
    )

    def cmd_TR_SET_ACTIVE_LANE(self, gcmd):
        # get lane
        lane = gcmd.get_int("LANE", None)

        # check lane
        self._check_lane_valid(lane)

        # check for filament in the selector
        if not self._query_selector_sensor():
            raise self.printer.command_error(
                "Cannot set active lane without filament in selector"
            )

        # get current selector position and lane position
        print_time = self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        lane_pos = self.lane_positions[lane]

        # mark selector position as uncertain if not homed or current position
        # doesn't match lane position
        if not (self._is_selector_homed() and pos[0] == lane_pos):
            self.selector_pos_uncertain = True

        # set selector position
        pos[0] = lane_pos
        self.tr_toolhead.set_position(pos, homing_axes=(0,))
        stepper_enable = self.printer.lookup_object("stepper_enable")
        enable = stepper_enable.lookup_enable(SELECTOR_STEPPER_NAME)
        enable.motor_enable(print_time)

        # set current lane and active lane
        self._clear_tail()
        self.curr_lane = lane
        self._set_active_lane(lane, gcmd)

        # reset next lane and tool if there is no longer a pending toolchange
        if self._is_next_toolchange_done():
            self.next_lane = None
            self.next_tool = None

        # restore extruder sync
        self._restore_extruder_sync()

        # make lane the new default for its assigned tool
        self._make_lane_default(lane)

        # enable runout detection
        self.selector_sensor.set_active(True)

        # notify active lane was set without loading the toolhead
        self.printer.send_event("trad_rack:forced_active_lane")

    cmd_TR_SET_SOFT_LANE_help = (
        "Mark a lane as holding soft filament (TPU) that can't be cut"
    )

    def cmd_TR_SET_SOFT_LANE(self, gcmd):
        lane = gcmd.get_int("LANE", None)
        self._check_lane_valid(lane)
        if gcmd.get_int("SOFT", 1, minval=0, maxval=1):
            heater = self.toolhead.get_extruder().get_heater()
            self.soft_lanes[lane] = gcmd.get_float(
                "TEMP", 220.0, minval=heater.min_extrude_temp
            )
            gcmd.respond_info(
                "Lane %d: soft filament, unloaded hot (%.0fC) without cutting"
                % (lane, self.soft_lanes[lane])
            )
        else:
            self.soft_lanes.pop(lane, None)
            gcmd.respond_info("Lane %d: normal filament" % lane)
        gcmd.run_script(
            'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
            % (self.VARS_SOFT_LANES, self.soft_lanes)
        )

    cmd_TR_RESET_ACTIVE_LANE_help = (
        "Resets active lane to None to indicate the toolhead is not loaded"
    )

    def cmd_TR_RESET_ACTIVE_LANE(self, gcmd):
        self._clear_tail()
        self._set_active_lane(None, gcmd)
        self._raise_servo()
        self.extruder_sync_manager.unsync()
        self.selector_sensor.set_active(False)
        self.printer.send_event("trad_rack:reset_active_lane")

    cmd_TR_RESUME_help = (
        "Completes necessary actions for Trad Rack to recover and resumes the"
        " print"
    )

    def cmd_TR_RESUME(self, gcmd):
        resume_msg = None

        # loop through all resumes in the stack
        while True:
            # pop the last resume
            try:
                resume_callback, resume_kwargs = self.resume_stack.pop()
            except IndexError:
                break
            curr_stack_size = len(self.resume_stack)

            # run the resume callback
            try:
                retry_resume, resume_msg = resume_callback(
                    gcmd=gcmd, **resume_kwargs
                )
            except self.printer.command_error:
                # if the resume callback raised an error, add the resume back to
                # the stack
                self.resume_stack.append((resume_callback, resume_kwargs))
                raise

            # if a new resume was set up by the callback, return since the user
            # needs to handle that and call TR_RESUME again
            if len(self.resume_stack) > curr_stack_size:
                return

            # if the resume needs to be retried, add it back to the stack and
            # wait for the user to call TR_RESUME again
            if retry_resume:
                self.resume_stack.append((resume_callback, resume_kwargs))
                return

        # resume the print
        self._send_resume(resume_msg, gcmd=gcmd)

    cmd_TR_LOCATE_SELECTOR_help = (
        "Ensures the position of Trad Rack's selector is known so that it is"
        " ready for a print"
    )

    def cmd_TR_LOCATE_SELECTOR(self, gcmd):
        if self._query_selector_sensor():
            if self.active_lane is None and self.save_active_lane:
                # set active lane if a valid lane was saved
                saved_active_lane = self.variables.get(self.VARS_ACTIVE_LANE)
                try:
                    self._check_lane_valid(saved_active_lane)
                    self.active_lane = saved_active_lane
                except self.printer.command_error:
                    pass

            if self.active_lane is None:
                # ask user to set the active lane or unload the lane
                gcmd.respond_info(
                    "Selector sensor is triggered but no active lane is set."
                    " Please use TR_SET_ACTIVE_LANE LANE=&lt;lane index&gt; if"
                    " the toolhead is already loaded, else use"
                    " TR_UNLOAD_TOOLHEAD to unload the filament. Then use"
                    " TR_RESUME to resume the print."
                )
                self.ignore_next_unload_length = True

                # set up callback to run if user takes no action
                if self.user_wait_time != -1:
                    gcmd.respond_info(
                        "If no action is taken within %d seconds, Trad Rack"
                        " will unload the toolhead and resume automatically."
                        % (self.user_wait_time)
                    )
                    RunIfNoActivity(
                        self.tr_toolhead,
                        self.reactor,
                        lambda: self.gcode.run_script("_TR_IDLE_RESUME"),
                        self.user_wait_time,
                    )

                # set up resume callback and pause the print
                # (and wait for user to resume)
                resume_kwargs = {
                    "condition": (
                        lambda: (
                            self.active_lane is not None
                            or not self._query_selector_sensor()
                        )
                    ),
                    "action": self._resume_act_locate_selector,
                    "fail_msg": (
                        "Cannot resume. Please use either TR_SET_ACTIVE_LANE or"
                        " TR_UNLOAD_TOOLHEAD, then use TR_RESUME."
                    ),
                }
                self._set_up_resume_and_pause(
                    "check condition", resume_kwargs, gcmd
                )
            else:
                # (if the selector is homed, nothing needs to be done)
                if not self._is_selector_homed():
                    # set selector position and enable motor
                    # (this allows printing again without reloading the
                    # toolhead if the motor was disabled after the last print)
                    gcmd.run_script(
                        f"TR_SET_ACTIVE_LANE LANE={self.active_lane}"
                    )
                    gcmd.respond_info(
                        "Set lane %d as the active lane" % (self.active_lane)
                    )
        else:
            self._set_active_lane(None, gcmd)
            self.selector_sensor.set_active(False)
            if not self._is_selector_homed():
                gcmd.run_script("TR_HOME")

    cmd_TR_CALIBRATE_SELECTOR_help = (
        "Calibrate lane_spacing and the selector's min, endstop, and max"
        " positions"
    )

    def cmd_TR_CALIBRATE_SELECTOR(self, gcmd):
        self.tr_next_generator = self._calibrate_selector(gcmd)
        next(self.tr_next_generator)

    cmd_TR_NEXT_help = (
        "You will be prompted to use this command if Trad Rack requires user"
        " confirmation"
    )

    def cmd_TR_NEXT(self, gcmd):
        if self.tr_next_generator:
            try:
                self.tr_next_generator.send(gcmd)
            except Exception as e:
                self.tr_next_generator = None
                if not isinstance(e, StopIteration):
                    raise
        else:
            raise self.printer.command_error("TR_NEXT command is inactive")

    cmd_TR_SET_HOTEND_LOAD_LENGTH_help = (
        "Sets hotend_load_length. Does not persist across restarts."
    )

    def cmd_TR_SET_HOTEND_LOAD_LENGTH(self, gcmd):
        value = gcmd.get_float("VALUE", None, minval=0.0)
        if value is None:
            adjust = gcmd.get_float("ADJUST", None)
            if adjust is None:
                raise self.printer.command_error(
                    "VALUE or ADJUST must be specified"
                )
            value = max(0.0, self.hotend_load_length + adjust)
        self.hotend_load_length = value
        gcmd.respond_info("hotend_load_length: %f" % (self.hotend_load_length))

    cmd_TR_DISCARD_BOWDEN_LENGTHS_help = (
        "Discards saved bowden lengths and reverts them to the bowden_length"
        " config value"
    )

    def cmd_TR_DISCARD_BOWDEN_LENGTHS(self, gcmd):
        mode = gcmd.get("MODE", "ALL").upper()
        if mode not in ["ALL", "LOAD", "UNLOAD"]:
            raise gcmd.error("Invalid MODE: %s" % mode)

        # discard load length
        if mode in ["ALL", "LOAD"]:
            self.bowden_load_length = self.config_bowden_length
            self.bowden_load_length_filter.reset()
            gcmd.run_script(
                'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
                % (self.VARS_CALIB_BOWDEN_LOAD_LENGTH, {})
            )

        # discard unload length
        if mode in ["ALL", "UNLOAD"]:
            self.bowden_unload_length = self.config_bowden_length
            self.bowden_unload_length_filter.reset()
            gcmd.run_script(
                'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
                % (self.VARS_CALIB_BOWDEN_UNLOAD_LENGTH, {})
            )

    cmd_TR_SYNC_TO_EXTRUDER_help = (
        "Sync Trad Rack's filament driver to the extruder"
    )

    def cmd_TR_SYNC_TO_EXTRUDER(self, gcmd):
        self.toolhead.wait_moves()
        self.sync_to_extruder = True
        self._restore_extruder_sync()

    cmd_TR_UNSYNC_FROM_EXTRUDER_help = (
        "Unsync Trad Rack's filament driver from the extruder"
    )

    def cmd_TR_UNSYNC_FROM_EXTRUDER(self, gcmd):
        self.toolhead.wait_moves()
        self.sync_to_extruder = False
        self._restore_extruder_sync()

    cmd_TR_ASSIGN_LANE_help = "Assign a lane to a tool"

    def cmd_TR_ASSIGN_LANE(self, gcmd):
        lane = gcmd.get_int("LANE", None)
        tool = gcmd.get_int("TOOL", None)

        # check lane and tool
        self._check_lane_valid(lane)
        self._check_tool_valid(tool)

        # assign lane
        self._assign_lane(lane, tool)

        # mark lane as not dead
        self.lanes_dead[lane] = False

        # make lane the new default for the tool
        if gcmd.get_int("SET_DEFAULT", 0):
            self.default_lanes[tool] = lane

    cmd_TR_SET_DEFAULT_LANE_help = "Set the default lane for a tool"

    def cmd_TR_SET_DEFAULT_LANE(self, gcmd):
        lane = gcmd.get_int("LANE", None)
        tool = gcmd.get_int("TOOL", None)

        # check lane
        self._check_lane_valid(lane)

        if tool is None:
            # set lane as default for its currently-assigned tool
            self._make_lane_default(lane)
        else:
            # check tool
            self._check_tool_valid(tool)

            # set lane as default for the tool
            self._set_default_lane(tool, lane)

    cmd_TR_RESET_TOOL_MAP_help = "Reset tools assigned to each lane"

    def cmd_TR_RESET_TOOL_MAP(self, gcmd):
        self._reset_tool_map()

    cmd_TR_PRINT_TOOL_MAP_help = "Print tool assignment for each lane"

    def cmd_TR_PRINT_TOOL_MAP(self, gcmd):
        num_chars = len(str(self.lane_count - 1))
        lane_msg = "|Lane: |"
        tool_msg = "|Tool: |"
        for lane in range(self.lane_count):
            lane_str = str(lane)
            lane_msg += " " * (num_chars - len(lane_str)) + lane_str + "|"
            tool_str = str(self.tool_map[lane])
            tool_msg += " " * (num_chars - len(tool_str)) + tool_str + "|"
        gcmd.respond_info(lane_msg + "\n" + tool_msg)

    cmd_TR_PRINT_TOOL_GROUPS_help = "Print lanes assigned to each tool"

    def cmd_TR_PRINT_TOOL_GROUPS(self, gcmd):
        tool_groups = []
        for _ in range(self.lane_count):
            tool_groups.append([])
        for lane in range(self.lane_count):
            tool_groups[self.tool_map[lane]].append(lane)
        msg = ""
        for tool in range(len(tool_groups)):
            msg += "Tool {}: {}".format(tool, tool_groups[tool])
            if len(tool_groups[tool]) > 1:
                msg += " (default: {})".format(self.default_lanes[tool])
            msg += "\n"
        gcmd.respond_info(msg)

    # helper functions
    def _lower_servo(self, toolhead_dwell=False):
        self.tr_toolhead.wait_moves()
        self.servo.set_servo(angle=self.servo_down_angle)
        if self.servo_raised or self.servo_raised is None:
            self.tr_toolhead.dwell(self.servo_wait)
            if toolhead_dwell:
                self.toolhead.dwell(self.servo_wait)
        self.servo_raised = False

    def _raise_servo(
        self,
        toolhead_dwell=False,
        tr_toolhead_dwell=True,
        wait_moves=True,
        print_time=None,
    ):
        if wait_moves:
            self.tr_toolhead.wait_moves()
        self.servo.set_servo(angle=self.servo_up_angle, print_time=print_time)
        if not self.servo_raised:
            if tr_toolhead_dwell:
                self.tr_toolhead.dwell(self.servo_wait)
            if toolhead_dwell:
                self.toolhead.dwell(self.servo_wait)
        self.servo_raised = True

    def _is_selector_homed(self):
        return (
            "x"
            in self.tr_toolhead.get_kinematics().get_status(
                self.reactor.monotonic()
            )["homed_axes"]
        )

    def _is_paused(self):
        pause_resume = self.printer.lookup_object("pause_resume")
        return pause_resume.get_status(self.reactor.monotonic())["is_paused"]

    def _is_printing(self):
        print_stats = self.printer.lookup_object("print_stats", None)
        if print_stats is None:
            return False
        state = print_stats.get_status(self.reactor.monotonic())["state"]
        return state in ("printing", "paused")

    def _clear_tail(self):
        self.tail_lane = None
        if self.toolhead_tail_sensor is not None:
            self.toolhead_tail_sensor.set_active(False)

    def _query_selector_sensor(self):
        move_time = self.tr_toolhead.get_last_move_time()
        return not not self.fil_driver_endstops[0][0].query_endstop(move_time)

    def _query_toolhead_sensor(self):
        if not self.toolhead_fil_endstops:
            return None
        move_time = self.tr_toolhead.get_last_move_time()
        return not not self.toolhead_fil_endstops[0][0].query_endstop(move_time)

    def _check_lane_valid(self, lane):
        if lane is None or lane > self.lane_count - 1 or lane < 0:
            raise self.printer.command_error("Invalid LANE")

    def _check_tool_valid(self, tool):
        try:
            self._check_lane_valid(tool)
        except self.printer.command_error:
            raise self.printer.command_error("Invalid TOOL")

    def _check_selector_homed(self):
        if not self._is_selector_homed():
            raise SelectorNotHomedError("Must home selector first")

    def _can_lower_servo(self):
        return (
            self._is_selector_homed() and self.curr_lane is not None
        ) or self._query_selector_sensor()

    def _is_next_toolchange_done(self):
        # return True if there is no pending toolchange
        if self.next_lane is None:
            return True

        # check if an active lane is set
        if self.active_lane is None:
            return False

        # check if active lane matches next lane
        if self.active_lane == self.next_lane:
            return True

        # check if active lane is assigned to next tool
        if (
            self.next_tool is not None
            and self.tool_map[self.active_lane] == self.next_tool
        ):
            return True

        return False

    def _reset_fil_driver(self):
        self.extruder_sync_manager.reset_fil_driver()

    def _restore_extruder_sync(self):
        if self.sync_to_extruder and self.active_lane is not None:
            self.extruder_sync_manager.sync_fil_driver_to_extruder()
            self._lower_servo(True)
        else:
            self._raise_servo()
            self.tr_toolhead.wait_moves()
            self.extruder_sync_manager.unsync()

    def _go_to_lane(self, lane):
        # check if homed
        self._check_selector_homed()

        # check lane
        self._check_lane_valid(lane)
        if lane == self.curr_lane:
            return

        # check for filament in the selector
        if self._query_selector_sensor():
            raise self.printer.command_error(
                "Cannot change lane with filament in selector"
            )

        # raise servo
        self._raise_servo()

        # move to lane
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[0] = self.lane_positions[lane]
        self.tr_toolhead.move(pos, self.sel_max_velocity)

        # set current lane
        self.curr_lane = lane

    def _load_lane(self, lane, reset_speed=False, user_load=False, *, gcmd):
        # check lane
        self._check_lane_valid(lane)

        # reset lane speed
        if reset_speed:
            self.lanes_buffered[lane] = False

        # load filament into the selector
        self._load_selector(lane, user_load=user_load, gcmd=gcmd)

        # retract filament into the module
        self._reset_fil_driver()
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[1] -= (
            self.selector_unload_length + self.selector_unload_length_extra
        )
        self.tr_toolhead.move(pos, self.selector_unload_speed)

        # undo extra unload length offset
        pos[1] += self.selector_unload_length_extra
        self.tr_toolhead.move(pos, self.selector_unload_speed)

        # reset filament driver position
        self._reset_fil_driver()

        if not self.keep_servo_down_after_lane_load:
            # raise servo
            self._raise_servo()

        if user_load:
            self.gcode.respond_info("Load complete")

    def _wait_for_heater_temp(self, gcmd, min_temp=0.0, exact_temp=0.0):
        # get current and target temps
        heater = self.toolhead.get_extruder().get_heater()
        smoothed_temp, target_temp = heater.get_temp(self.reactor.monotonic())
        min_extrude_temp = heater.min_extrude_temp

        # raise an error if no valid temp has been set
        if (
            max(min_temp, exact_temp, target_temp, self.last_heater_target)
            < min_extrude_temp
        ):
            raise self.printer.command_error(
                "Extruder temperature must be set above min_extrude_temp"
            )

        # set temp and wait if below acceptable temp
        min_usable_temp = max(min_temp, min_extrude_temp)
        if exact_temp or smoothed_temp < min_usable_temp:
            if exact_temp:
                temp = save_temp = exact_temp
            elif target_temp > min_usable_temp:
                temp = save_temp = target_temp
            else:
                temp = max(min_temp, self.last_heater_target)
                if min_temp >= min_extrude_temp:
                    save_temp = min_temp
                else:
                    save_temp = None
            pheaters = self.printer.lookup_object("heaters")
            pheaters.set_temperature(heater, temp, True, gcmd)
            return save_temp
        return target_temp

    def _save_heater_target(self, target_temp=None, *, gcmd):
        if target_temp is None:
            heater = self.toolhead.get_extruder().get_heater()
            _, target_temp = heater.get_temp(self.reactor.monotonic())
        gcmd.run_script(
            'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
            % (self.VARS_HEATER_TARGET, target_temp)
        )
        self.last_heater_target = target_temp

    def _note_heater_temps_for_redundant_toolchange(
        self, min_temp=0.0, exact_temp=0.0, *, gcmd
    ):
        min_extrude_temp = (
            self.toolhead.get_extruder().get_heater().min_extrude_temp
        )
        if exact_temp >= min_extrude_temp:
            self._save_heater_target(target_temp=exact_temp, gcmd=gcmd)
        elif min_temp >= min_extrude_temp:
            self._save_heater_target(target_temp=min_temp, gcmd=gcmd)

    def _load_toolhead(
        self,
        lane,
        tool=None,
        min_temp=0.0,
        exact_temp=0.0,
        selector_already_loaded=False,
        bowden_length=None,
        extruder_load_length=None,
        hotend_load_length=None,
        *,
        gcmd,
    ):
        # save gcode state
        gcmd.run_script(
            "SAVE_GCODE_STATE NAME={}".format(self.GCODE_STATE_TOOLCHANGE)
        )

        # reset retry_lane
        self.retry_lane = None

        # check lane, and update next_lane and next_tool unless lane is already
        # active
        try:
            self._check_lane_valid(lane)
        except self.printer.command_error:
            raise
        finally:
            # skip toolchange if lane is already active
            if lane == self.active_lane:
                # save heater target based on temperature arguments
                self._note_heater_temps_for_redundant_toolchange(
                    min_temp=min_temp, exact_temp=exact_temp, gcmd=gcmd
                )
                return

            # keep track of lane in case of an error (and for status)
            self.next_lane = lane

            # keep track of tool for status
            self.next_tool = tool

        # check if homed
        self._check_selector_homed()

        # check and set lengths
        if bowden_length is None:
            bowden_length = self.bowden_load_length
        if extruder_load_length is None:
            extruder_load_length = self.extruder_load_length
        if hotend_load_length is None:
            hotend_load_length = self.hotend_load_length

        # wait for heater temp if needed
        save_temp = self._wait_for_heater_temp(gcmd, min_temp, exact_temp)

        # disable runout detection
        self.selector_sensor.set_active(False)

        # the previous lane ran out and the rest of it is still in the bowden
        # tube: it can only leave through the nozzle
        if self.tail_lane is not None:
            if self._is_printing() and not self._is_paused():
                self.gcode.respond_info(
                    "Lane {lane} ran out and the rest of it is still in the"
                    " bowden tube, so Trad Rack cannot unload it for this"
                    " toolchange. Use TR_RESUME to purge it through the nozzle"
                    " at the park position and continue the toolchange (or"
                    " remove it by hand and use TR_RESET_ACTIVE_LANE first).".format(
                        lane=self.tail_lane
                    )
                )
                raise TradRackLoadError(
                    "Failed to load toolhead. Rest of run-out lane %d is"
                    " still in the bowden tube" % self.tail_lane
                )
            self._purge_tail(gcmd, min_temp, exact_temp)

        if not (selector_already_loaded and self.curr_lane == lane):
            # unload current lane (if filament is detected)
            try:
                self._unload_toolhead(gcmd=gcmd)
            except self.printer.command_error:
                self._raise_servo()
                if self.curr_lane is None:
                    self.gcode.respond_info(
                        "Failed to unload. Please either pull the filament out"
                        " of the toolhead and selector or retry with"
                        " TR_UNLOAD_TOOLHEAD, then use TR_RESUME to continue."
                    )
                else:
                    self.gcode.respond_info(
                        "Failed to unload. Please either pull the filament in"
                        " lane {lane} out of the toolhead and selector or retry"
                        " with TR_UNLOAD_TOOLHEAD, then use TR_RESUME to reload"
                        " lane {lane} and continue.".format(
                            lane=str(self.curr_lane)
                        )
                    )
                    self.lanes_buffered[self.curr_lane] = False
                self.retry_lane = self.curr_lane
                logging.warning(
                    "trad_rack: Failed to unload toolhead", exc_info=True
                )
                raise TradRackLoadError(
                    "Failed to load toolhead. Could not unload toolhead before"
                    " load"
                )

            # home if selector position is uncertain
            if self.selector_pos_uncertain:
                try:
                    gcmd.run_script("TR_HOME")
                except:
                    logging.warning(
                        "trad_rack: Failed to home selector", exc_info=True
                    )
                    raise SelectorNotHomedError("Failed to home selector")

        # the toolhead and bowden must be empty before the new lane goes in
        self._check_toolhead_clear(lane)
        self._check_belay_relaxed(lane)

        # notify toolhead load started
        self.printer.send_event("trad_rack:load_started")

        # run pre-load custom gcode
        self.pre_load_macro.run_gcode(gcmd)
        self.toolhead.wait_moves()
        self.tr_toolhead.wait_moves()

        # load filament into the selector
        try:
            selected_lane = self._load_selector(lane, tool=tool, gcmd=gcmd)
        except self.printer.command_error:
            self._raise_servo()
            if tool is None:
                self.gcode.respond_info(
                    "Failed to load selector from lane {lane}. Use TR_RESUME to"
                    " reload lane {lane} and retry.".format(lane=str(lane))
                )
                self.retry_lane = lane
            else:
                assigned_lanes = self._get_assigned_lanes(tool)
                self.gcode.respond_info(
                    "Failed to load selector from any of the lanes assigned to"
                    " tool {tool}: {lanes}. Use TR_LOAD_LANE LANE=&lt;lane"
                    " index&gt to reload one of these lanes, then use TR_RESUME"
                    " to retry. (If you want to use a different lane, use"
                    " TR_ASSIGN_LANE LANE=&lt;lane index&gt TOOL={tool}"
                    " beforehand.)".format(tool=tool, lanes=assigned_lanes)
                )
            logging.warning("trad_rack: Failed to load selector", exc_info=True)
            raise TradRackLoadError(
                "Failed to load toolhead. Could not load selector from lane %d"
                % lane
            )

        # update lane and next_lane in case the selector was loaded from a lane
        # other than what was initially specified
        lane = self.next_lane = selected_lane

        # move filament through the bowden tube
        self._reset_fil_driver()
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        move_start = pos[1]
        pos[1] += bowden_length
        if self.lanes_buffered[self.curr_lane]:
            speed = self.buffer_pull_speed
        else:
            speed = self.spool_pull_speed
        reached_sensor_early = True
        mark = self._encoder_mark()
        if self.load_with_toolhead_sensor and self.toolhead_fil_endstops:
            hmove = HomingMove(
                self.printer,
                self.toolhead_fil_endstops,
                self.tr_toolhead,
                gcmd,
            )
            try:
                # move and check for early sensor trigger
                trigpos = hmove.homing_move(pos, speed, probe_pos=True)

                # if sensor triggered early, retract before next homing move
                pos[1] = trigpos[1] - self.fil_homing_retract_dist
            except self.printer.command_error:
                reached_sensor_early = False
        self.tr_toolhead.move(pos, speed)
        base_length = pos[1] - move_start

        # the filament must have reached the bowden switch and moved past
        # the encoder
        # (with toolhead_load_push_dist a filament that slipped on the way is
        # not an error yet: the push to the toolhead sensor makes up for it)
        push = bool(
            self.toolhead_load_push_dist
            and self.load_with_toolhead_sensor
            and self.toolhead_fil_endstops
        )
        shortfall = self._encoder_shortfall(
            mark, base_length, blind=self.encoder_blind_length
        )
        if shortfall is not None and push:
            logging.info(
                "trad_rack: lane %d slipped in the bowden load (encoder saw"
                " %.0f mm, expected about %.0f mm), pushing on",
                lane,
                *shortfall,
            )
        elif shortfall is not None:
            self._fail_load(
                lane,
                self._encoder_error(
                    lane,
                    "the bowden load",
                    shortfall,
                    "The filament is stuck or tangled, or the Trad Rack drive"
                    " gear is slipping.",
                ),
            )
        if self._bowden_switch_present() is False and not push:
            self._fail_load(
                lane,
                "Lane {lane}: the bowden filament switch did not see the"
                " filament after the bowden load ({length:.0f} mm). The"
                " filament did not get past the selector (or it broke).".format(
                    lane=lane, length=base_length
                ),
            )

        # sync extruder to filament driver
        self.tr_toolhead.wait_moves()
        self.extruder_sync_manager.sync_extruder_to_fil_driver()

        # move filament until toolhead sensor is triggered
        if self.load_with_toolhead_sensor and self.toolhead_fil_endstops:
            move_start = self.tr_toolhead.get_position()[1]
            if push:
                trigpos = self._push_to_toolhead_sensor(
                    lane, None if reached_sensor_early else mark, gcmd
                )
            else:
                trigpos = self._load_to_toolhead_sensor(lane, gcmd)

            # a load that needed retries (or a long push) measured the
            # back-off, re-push and slip too: don't calibrate from it
            if self.toolhead_load_attempts:
                logging.info(
                    "trad_rack: lane %d loaded after %d toolhead retries or"
                    " extra pushes;"
                    " bowden_load_length not updated",
                    lane,
                    self.toolhead_load_attempts,
                )
            else:
                # update bowden_load_length
                length = (
                    trigpos[1]
                    - move_start
                    + base_length
                    - self.target_toolhead_homing_dist
                )
                old_set_length = self.bowden_load_length
                self.bowden_load_length = self.bowden_load_length_filter.update(
                    length
                )
                samples = self.bowden_load_length_filter.get_entry_count()
                if self.log_bowden_lengths:
                    self._write_bowden_length_data(
                        self.bowden_load_lengths_filename,
                        length,
                        old_set_length,
                        self.bowden_load_length,
                        samples,
                    )
                self._save_bowden_length(
                    "load", self.bowden_load_length, samples, gcmd
                )
                if not (self.bowden_load_calibrated or reached_sensor_early):
                    self.bowden_load_calibrated = True
                    self.gcode.respond_info(
                        "Calibrated bowden_load_length: {}".format(
                            self.bowden_load_length
                        )
                    )

        # finish loading filament into extruder
        self._reset_fil_driver()
        hotend_mark = self._encoder_mark()
        pos = self.tr_toolhead.get_position()
        extruder_load_end = pos[1] + extruder_load_length
        if self.toolhead_sensor_macro is not None:
            # stop just past the toolhead sensor for the custom gcode
            dist = min(self.toolhead_sensor_gcode_dist, extruder_load_length)
            if dist:
                pos[1] += dist
                self.tr_toolhead.move(pos, self.extruder_load_speed)
            self._run_toolhead_sensor_macro(gcmd)
        pos[1] = extruder_load_end
        self.tr_toolhead.move(pos, self.extruder_load_speed)

        # load filament into hotend
        pos[1] += hotend_load_length
        self.tr_toolhead.move(pos, self.hotend_load_speed)

        # check whether servo move might overlap extruder loading move
        if hotend_load_length:
            if hasattr(toolhead, "LookAheadQueue"):
                hotend_load_time = (
                    self.tr_toolhead.lookahead.get_last().min_move_t
                )
            else:
                hotend_load_time = (
                    self.tr_toolhead.move_queue.get_last().min_move_t
                )
        else:
            hotend_load_time = 0.0
        servo_delay = max(0.0, self.servo_wait - hotend_load_time)

        # flush lookahead and raise servo before move ends
        print_time = (
            self.tr_toolhead.get_last_move_time()
            - self.servo_wait
            + servo_delay
        )
        if not self.sync_to_extruder:
            self._raise_servo(
                tr_toolhead_dwell=False, wait_moves=False, print_time=print_time
            )

            # wait for servo move if necessary
            if servo_delay:
                self.tr_toolhead.dwell(servo_delay)

        # the extruder gears must have taken the filament: with a jam or a
        # stuck stub both drives slip and nothing moves at the encoder. Stop
        # here instead of purging into nothing.
        shortfall = self._encoder_shortfall(
            hotend_mark, extruder_load_length + hotend_load_length
        )
        if shortfall is not None:
            self.extruder_sync_manager.unsync()
            self._fail_load(
                lane,
                self._encoder_error(
                    lane,
                    "the extruder and hotend load",
                    shortfall,
                    "The extruder did not take the filament: jam, clogged"
                    " nozzle, stuck stub or slipping extruder gears. Nothing"
                    " was purged. Fix it and unload (TR_UNLOAD_TOOLHEAD)"
                    " before TR_RESUME.",
                ),
            )

        # set active lane
        self._set_active_lane(lane, gcmd)

        # unsync extruder from filament driver
        self.tr_toolhead.wait_moves()
        self._restore_extruder_sync()

        # make lane the new default for its assigned tool
        self._make_lane_default(lane)

        # enable runout detection
        self.selector_sensor.set_active(True)

        # save heater target
        if save_temp is not None:
            self._save_heater_target(target_temp=save_temp, gcmd=gcmd)

        # run post-load custom gcode
        purge_mark = self._encoder_mark()
        if purge_mark is not None:
            purge_start = self._extruder_position()
        self.post_load_macro.run_gcode(gcmd)
        self.toolhead.wait_moves()
        self.tr_toolhead.wait_moves()

        # a purge in post_load_gcode must move filament at the encoder too
        if purge_mark is not None:
            shortfall = self._encoder_shortfall(
                purge_mark, self._extruder_position() - purge_start
            )
            if shortfall is not None:
                self._set_active_lane(None, gcmd)
                self._raise_servo()
                self.tr_toolhead.wait_moves()
                self.extruder_sync_manager.unsync()
                self._fail_load(
                    lane,
                    self._encoder_error(
                        lane,
                        "the purge in post_load_gcode",
                        shortfall,
                        "The extruder is slipping or the nozzle is blocked."
                        " Fix it and unload (TR_UNLOAD_TOOLHEAD) before"
                        " TR_RESUME.",
                    ),
                )
        if self.belay_fault is not None:
            self._set_active_lane(None, gcmd)
            self._raise_servo()
            self.tr_toolhead.wait_moves()
            self.extruder_sync_manager.unsync()
            self._check_belay_fault(lane)

        # restore gcode state
        gcmd.run_script(
            "RESTORE_GCODE_STATE NAME={} MOVE=1".format(
                self.GCODE_STATE_TOOLCHANGE
            )
        )

        # reset next lane and tool
        self.next_lane = None
        self.next_tool = None

        # notify toolhead load complete
        self.printer.send_event("trad_rack:load_complete")

    def _load_selector(self, lane, tool=None, user_load=False, *, gcmd):
        try:
            self._do_load_selector(lane, user_load=user_load, gcmd=gcmd)
        except self.printer.command_error:
            if tool is None:
                raise
            else:
                lane = self._find_replacement_lane(
                    lane, check_runout_lane=False, gcmd=gcmd
                )
                if lane is None:
                    raise self.printer.command_error(
                        "Failed to load filament into selector from any of the"
                        " lanes assigned to tool {}".format(tool)
                    )
        return lane

    def _do_load_selector(self, lane, user_load=False, *, gcmd):
        # lifting the drive gear off the filament and lowering it again gives
        # it a fresh grip if it only slipped
        retries = 0 if user_load else self.selector_load_retries
        for attempt in range(1, retries + 1):
            try:
                return self._try_load_selector(lane, gcmd=gcmd)
            except self.printer.command_error:
                self.gcode.respond_info(
                    "Lane {lane}: filament did not reach the selector sensor."
                    " Gripping it again and retrying ({n} of {m}).".format(
                        lane=lane, n=attempt, m=retries
                    )
                )
        return self._try_load_selector(lane, user_load, gcmd=gcmd)

    def _try_load_selector(self, lane, user_load=False, *, gcmd):
        # move selector
        self._go_to_lane(lane)

        # lower servo
        self._lower_servo()
        self.tr_toolhead.wait_moves()

        # prompt user to insert filament
        if user_load:
            self.gcode.respond_info(
                "Please insert filament in lane %d" % (lane)
            )

        # turn the drive gear until filament is detected
        self._reset_fil_driver()
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        hmove = HomingMove(
            self.printer, self.fil_driver_endstops, self.tr_toolhead, gcmd
        )
        if user_load:
            length_key = "user load lane"
        else:
            length_key = "load selector"
        start = pos[1]
        pos[1] += self.fil_homing_lengths[length_key]
        try:
            trigpos = hmove.homing_move(
                pos, self.selector_sense_speed, probe_pos=True
            )
            # how far the filament had to go to reach the selector sensor
            # (after an unload it should be about selector_unload_length)
            logging.info(
                "trad_rack: lane %d reached the selector sensor after %.1f mm"
                " (%s, max %.1f)",
                lane,
                trigpos[1] - start,
                length_key,
                self.fil_homing_lengths[length_key],
            )
        except self.printer.command_error:
            self._raise_servo()
            logging.warning(
                "trad_rack: Selector homing move failed", exc_info=True
            )
            raise self.printer.command_error(
                "Failed to load filament into selector. No trigger on selector"
                " sensor after full movement"
            )

    def _unload_selector(
        self, base_length=None, mark_calibrated=False, eject=False, *, gcmd
    ):
        # check for filament in selector
        if not self._query_selector_sensor():
            self.gcode.respond_info(
                "No filament detected. Attempting to load selector"
            )
            self._load_selector(self.curr_lane, gcmd=gcmd)
            self.gcode.respond_info(
                "Loaded selector. Retracting filament into module"
            )
        else:
            # lower servo and turn the drive gear until filament
            # is no longer detected
            self._lower_servo()
            self._reset_fil_driver()
            self.tr_toolhead.get_last_move_time()
            pos = self.tr_toolhead.get_position()
            move_start = pos[1]
            hmove = HomingMove(
                self.printer,
                self.fil_driver_endstops,
                self.tr_toolhead,
                gcmd,
            )
            pos[1] -= self.fil_homing_lengths["bowden unload"]
            try:
                trigpos = hmove.homing_move(
                    pos,
                    self.selector_sense_speed,
                    probe_pos=True,
                    triggered=False,
                )
            except self.printer.command_error:
                self._raise_servo()
                logging.warning(
                    "trad_rack: Selector homing move failed", exc_info=True
                )
                raise self.printer.command_error(
                    "Failed to unload filament from selector. Selector sensor"
                    " still triggered after full movement"
                )

            # update bowden_unload_length
            if base_length is not None and not self.ignore_next_unload_length:
                length = (
                    move_start
                    - trigpos[1]
                    + base_length
                    - self.target_selector_homing_dist
                )
                old_set_length = self.bowden_unload_length
                self.bowden_unload_length = (
                    self.bowden_unload_length_filter.update(length)
                )
                samples = self.bowden_unload_length_filter.get_entry_count()
                if self.log_bowden_lengths:
                    self._write_bowden_length_data(
                        self.bowden_unload_lengths_filename,
                        length,
                        old_set_length,
                        self.bowden_unload_length,
                        samples,
                    )
                self._save_bowden_length(
                    "unload", self.bowden_unload_length, samples, gcmd
                )
                if mark_calibrated:
                    self.bowden_unload_calibrated = True
                    self.gcode.respond_info(
                        "Calibrated bowden_unload_length: {}".format(
                            self.bowden_unload_length
                        )
                    )

        # retract filament into the module
        self._reset_fil_driver()
        pos = self.tr_toolhead.get_position()
        if eject:
            pos[1] -= self.selector_unload_length + self.eject_length
            speed = self.eject_speed
        else:
            pos[1] -= (
                self.selector_unload_length + self.selector_unload_length_extra
            )
            speed = self.selector_unload_speed
        self.tr_toolhead.move(pos, speed)

        if not eject:
            # undo extra unload length offset
            pos[1] += self.selector_unload_length_extra
            self.tr_toolhead.move(pos, self.selector_unload_speed)

        # reset filament driver position
        self._reset_fil_driver()

        # raise servo
        self._raise_servo()

    def _unload_toolhead(self, *args, **kwargs):
        # cold extrusion allowed for a cold unload must never outlive it
        try:
            return self._unload_toolhead_inner(*args, **kwargs)
        finally:
            self._restore_cold_extrude()

    def _unload_toolhead_inner(
        self,
        min_temp=0.0,
        exact_temp=0.0,
        force_unload=False,
        sync=False,
        eject=False,
        *,
        gcmd,
    ):
        # a run-out lane's tail is in the bowden: purge it instead
        if self.tail_lane is not None:
            if self._is_printing() and not self._is_paused():
                raise self.printer.command_error(
                    "Lane %d ran out and the rest of it is still in the bowden"
                    " tube. Pause the print before unloading (it is purged"
                    " through the nozzle)" % self.tail_lane
                )
            self._purge_tail(gcmd, min_temp, exact_temp)
            return

        selector_sensor_state = self._query_selector_sensor()
        toolhead_sensor_state = self._query_toolhead_sensor()

        # check for filament
        self.toolhead.wait_moves()
        if not (force_unload or selector_sensor_state or toolhead_sensor_state):
            # reset ignore_next_unload_length
            self.ignore_next_unload_length = False

            return

        # check for faulty toolhead or selector sensor
        if not force_unload:
            if toolhead_sensor_state and not selector_sensor_state:
                self.gcode.respond_info(
                    "WARNING: The toolhead filament sensor is triggered but the"
                    " selector sensor is not. This may indicate that one of the"
                    " sensors is faulty or that there is a short piece of"
                    " filament in the bowden tube that does not reach the"
                    " selector."
                )

        # check that the selector is at a lane
        if not self._can_lower_servo():
            raise self.printer.command_error(
                "Selector must be moved to a lane before unloading"
            )

        # disable runout detection
        self.selector_sensor.set_active(False)

        # notify toolhead unload started
        self.printer.send_event("trad_rack:unload_started")

        # wait for heater temp if needed. With unload_requires_heat: False
        # (a filament cutter in pre_unload_gcode) the unload needs no molten
        # plastic, so it only heats when a temperature is passed explicitly.
        # A cold hotend then keeps the extruder still: the cut stub frozen in
        # the nozzle stays in its gears and only the cut-off piece above it is
        # pulled out. With the cutter below the extruder gears
        # (cold_unload_moves_extruder: True) the cut-off piece is still in the
        # gears, so the extruder turns with the filament driver, with cold
        # extrusion allowed for the unload only.
        # Soft filament can't be cut: it is pulled out of the nozzle whole,
        # so it always needs heat.
        cold = False
        soft_temp = self.soft_lanes.get(self.curr_lane)
        if soft_temp is not None:
            self._heat_for_soft_unload(
                soft_temp, min_temp, exact_temp, gcmd=gcmd
            )
        elif self._unload_needs_heat(min_temp, exact_temp):
            self._wait_for_heater_temp(gcmd, min_temp, exact_temp)
        else:
            cold = not self._extruder_can_extrude()
        move_extruder = not cold
        if cold and self.cold_unload_moves_extruder:
            self._allow_cold_extrude()
            move_extruder = True

        # sync filament driver to extruder for pre-unload custom gcode
        if sync:
            self.extruder_sync_manager.sync_fil_driver_to_extruder()
            self._lower_servo(True)

        # run pre-unload custom gcode
        try:
            self.pre_unload_macro.run_gcode(gcmd)
            self.toolhead.wait_moves()
            self.tr_toolhead.wait_moves()
        finally:
            # unsync filament driver from extruder
            self.extruder_sync_manager.unsync()

            # reset active lane
            self._set_active_lane(None, gcmd)

        # lower servo
        self._lower_servo(True)

        # sync extruder to filament driver (not when cold, see above)
        self.tr_toolhead.wait_moves()
        if move_extruder:
            self.extruder_sync_manager.sync_extruder_to_fil_driver()

        # move filament until toolhead sensor is untriggered
        if self.unload_with_toolhead_sensor and self.toolhead_fil_endstops:
            mark = self._encoder_mark()
            try:
                self._unload_past_toolhead_sensor(gcmd)
            except self.printer.command_error:
                logging.warning(
                    "trad_rack: Toolhead sensor homing move failed",
                    exc_info=True,
                )
                self._report_stuck_pull(mark)
                if not cold:
                    self._raise_servo()
                    self.extruder_sync_manager.unsync()
                    raise self.printer.command_error(
                        "Failed to unload toolhead. Toolhead sensor still"
                        " triggered after full movement"
                    )
                self.tr_toolhead.wait_moves()
                self.extruder_sync_manager.unsync()
                self._restore_cold_extrude()
                self._retry_unload_hot(gcmd, min_temp, exact_temp)

        # get filament out of the extruder
        self._reset_fil_driver()
        pos = self.tr_toolhead.get_position()
        if soft_temp is not None:
            # the toolhead sensor may not see soft filament, so always back
            # it out of the extruder gears
            pos[1] -= max(self.soft_unload_length, self.toolhead_unload_length)
            self.tr_toolhead.move(pos, self.soft_unload_speed)
        else:
            pos[1] -= self.toolhead_unload_length
            self.tr_toolhead.move(pos, self.toolhead_unload_speed)

        # unsync extruder from filament driver
        self.tr_toolhead.wait_moves()
        self.extruder_sync_manager.unsync()
        self._restore_cold_extrude()

        # move filament through the bowden tube. If the bowden encoder shows
        # that the filament stopped (caught on an edge, or a ground-down
        # spot under the drive gear), push it back a little and pull again
        # (bowden_unload_retries).
        attempt = 0
        while True:
            self.tr_toolhead.get_last_move_time()
            pos = self.tr_toolhead.get_position()
            move_start = pos[1]
            pos[1] -= self.bowden_unload_length
            mark = self._encoder_mark()
            hmove = HomingMove(
                self.printer, self.fil_driver_endstops, self.tr_toolhead, gcmd
            )
            reached_sensor_early = True
            try:
                # move and check for early sensor trigger
                trigpos = hmove.homing_move(
                    pos, self.buffer_pull_speed, probe_pos=True, triggered=False
                )

                # if sensor triggered early, retract before next homing move
                pos[1] = trigpos[1] + self.fil_homing_retract_dist
            except self.printer.command_error:
                reached_sensor_early = False
            self.tr_toolhead.move(pos, self.buffer_pull_speed)

            # the bowden encoder must have seen the pull (up to where the end
            # of the filament passed it)
            shortfall = self._encoder_shortfall(
                mark, move_start - pos[1], blind=self.encoder_blind_length
            )
            if shortfall is None:
                break
            if attempt < self.bowden_unload_retries:
                attempt += 1
                self.gcode.respond_info(
                    "Lane {lane}: the filament stopped during the bowden"
                    " unload (encoder saw {seen:.0f} of {exp:.0f} mm). Pushing"
                    " it back {dist:.0f} mm and pulling again ({n} of"
                    " {m}).".format(
                        lane=self._lane_name(self.curr_lane),
                        seen=shortfall[0],
                        exp=shortfall[1],
                        dist=self.fil_homing_retract_dist,
                        n=attempt,
                        m=self.bowden_unload_retries,
                    )
                )
                self.tr_toolhead.wait_moves()
                pos = self.tr_toolhead.get_position()
                pos[1] += self.fil_homing_retract_dist
                self.tr_toolhead.move(pos, self.toolhead_sense_speed)
                continue
            self._raise_servo()
            raise self.printer.command_error(
                self._encoder_error(
                    self.curr_lane,
                    "the bowden unload",
                    shortfall,
                    "The filament is stuck in the bowden or the Trad Rack"
                    " drive gear is slipping.",
                )
            )
        self.bowden_unload_attempts = attempt

        # unload selector
        mark_calibrated = not (
            self.bowden_unload_calibrated or reached_sensor_early or attempt
        )
        # a retried pull only measured its last part: don't calibrate from it
        self._unload_selector(
            None if attempt else move_start - pos[1],
            mark_calibrated,
            eject,
            gcmd=gcmd,
        )

        # the filament is back in its module, so the bowden must be empty
        if self._bowden_switch_present():
            raise self.printer.command_error(
                "Lane {lane}: the bowden filament switch still reads filament"
                " after the unload. A piece of filament is probably left in"
                " the bowden or toolhead (broken filament or incomplete cut)."
                " Remove it before loading.".format(
                    lane=self._lane_name(self.curr_lane)
                )
            )

        # note that the current lane's buffer has been filled
        if self.curr_lane is not None:
            self.lanes_buffered[self.curr_lane] = True

        # reset ignore_next_unload_length
        self.ignore_next_unload_length = False

        # run post-unload custom gcode
        self.post_unload_macro.run_gcode(gcmd)
        self.toolhead.wait_moves()
        self.tr_toolhead.wait_moves()

        # notify toolhead unload complete
        self.printer.send_event("trad_rack:unload_complete")

    def _heat_for_soft_unload(self, soft_temp, min_temp, exact_temp, *, gcmd):
        heater = self.toolhead.get_extruder().get_heater()
        temp, target = heater.get_temp(self.reactor.monotonic())
        want = exact_temp or max(soft_temp, min_temp)
        if not exact_temp and temp >= want - 5.0:
            return
        pheaters = self.printer.lookup_object("heaters")
        pheaters.set_temperature(
            heater, want if exact_temp else max(want, target), True, gcmd
        )

    def _unload_needs_heat(self, min_temp=0.0, exact_temp=0.0):
        return self.unload_requires_heat or min_temp > 0.0 or exact_temp > 0.0

    def _extruder_can_extrude(self):
        return self.toolhead.get_extruder().get_heater().can_extrude

    def _allow_cold_extrude(self):
        heater = self.toolhead.get_extruder().get_heater()
        if self._cold_extrude_restore is None:
            prev = heater.cold_extrude
            self._cold_extrude_restore = lambda: heater.set_cold_extrude(
                prev, None
            )
        heater.set_cold_extrude(True, None)

    def _restore_cold_extrude(self):
        restore, self._cold_extrude_restore = self._cold_extrude_restore, None
        if restore is not None:
            restore()

    def _unload_past_toolhead_sensor(self, gcmd):
        pos = self.tr_toolhead.get_position()
        pos[1] -= self.fil_homing_lengths["unload toolhead"]
        hmove = HomingMove(
            self.printer,
            self.toolhead_fil_endstops,
            self.tr_toolhead,
            gcmd,
        )
        hmove.homing_move(pos, self.toolhead_sense_speed, triggered=False)

    def _report_stuck_pull(self, mark):
        # say what the bowden encoder saw while the toolhead sensor stayed
        # triggered
        if self.bowden_encoder is None or mark is None:
            return
        pull = self.fil_homing_lengths["unload toolhead"]
        if self._encoder_shortfall(mark, pull) is not None:
            self.gcode.respond_info(
                "The bowden encoder saw no filament motion during the pull: the"
                " filament is held in the toolhead (incomplete cut or stuck"
                " filament) or the Trad Rack drive gear is slipping."
            )
        else:
            self.gcode.respond_info(
                "The filament moved at the bowden encoder, but the toolhead"
                " sensor still reads filament: a loose piece is in the"
                " toolhead, or the sensor is stuck."
            )

    def _retry_unload_hot(self, gcmd, min_temp=0.0, exact_temp=0.0):
        # the cold unload pulled the filament driver's full homing distance
        # and the toolhead sensor still sees filament: most likely the cut
        # did not go all the way through and the filament is still joined to
        # the stub frozen in the nozzle. Heat up and unload as usual instead.
        self.gcode.respond_info(
            "Toolhead sensor still triggered after the unheated unload (the"
            " cut may be incomplete). Heating the hotend and retrying."
        )
        try:
            self._wait_for_heater_temp(gcmd, min_temp, exact_temp)
        except self.printer.command_error:
            self._raise_servo()
            raise self.printer.command_error(
                "Failed to unload toolhead without heating: toolhead sensor"
                " still triggered, the cut may be incomplete, and no hotend"
                " temperature is known to retry hot. Check the cutter, then"
                " retry with TR_UNLOAD_TOOLHEAD MIN_TEMP=<temp> (or set a"
                " temperature with M109 first)."
            )
        self.tr_toolhead.wait_moves()
        self.extruder_sync_manager.sync_extruder_to_fil_driver()
        try:
            self._unload_past_toolhead_sensor(gcmd)
        except self.printer.command_error:
            self._raise_servo()
            self.extruder_sync_manager.unsync()
            logging.warning(
                "trad_rack: Toolhead sensor homing move failed after heating",
                exc_info=True,
            )
            raise self.printer.command_error(
                "Failed to unload toolhead. Toolhead sensor still triggered"
                " after full movement, also after heating the hotend"
            )

    # lane change sensor checks
    def _encoder_mark(self):
        if self.bowden_encoder is None:
            return None
        return self.bowden_encoder.edges

    def _encoder_shortfall(self, mark, moved, blind=0.0):
        # compare the filament the bowden encoder saw since mark with the
        # distance the filament was commanded to move there. Returns None if
        # it is fine (or can't be checked), else (seen, expected) in mm.
        # blind: part of the move during which the filament end was between
        # the selector and the encoder (so the encoder couldn't see it).
        if self.bowden_encoder is None or mark is None:
            return None
        self.tr_toolhead.wait_moves()
        if self.encoder_settle_time:
            self.reactor.pause(
                self.reactor.monotonic() + self.encoder_settle_time
            )
        expected = max(0.0, abs(moved) - blind)
        if expected * self.encoder_min_ratio < self.encoder_min_check_length:
            return None
        seen = self.bowden_encoder.distance_since(mark)
        if seen >= expected * self.encoder_min_ratio:
            return None
        return seen, expected

    def _encoder_error(self, lane, step, shortfall, cause):
        seen, expected = shortfall
        return (
            "Lane {lane}: the filament did not move at the bowden encoder"
            " during {step} (saw {seen:.0f} mm, expected about {expected:.0f}"
            " mm). {cause}".format(
                lane=self._lane_name(lane),
                step=step,
                seen=seen,
                expected=expected,
                cause=cause,
            )
        )

    def _lane_name(self, lane):
        return "?" if lane is None else str(lane)

    def _bowden_switch_present(self):
        if self.bowden_switch is None:
            return None
        return bool(self.bowden_switch.runout_helper.filament_present)

    def _fail_load(self, lane, msg):
        self._raise_servo()
        self.retry_lane = lane
        self.gcode.respond_info(msg)
        raise TradRackLoadError("Failed to load lane %d: %s" % (lane, msg))

    def _run_toolhead_sensor_macro(self, gcmd):
        # the extruder is synced to the filament driver here, so the gcode
        # can move the toolhead but not the extruder
        self.tr_toolhead.wait_moves()
        try:
            self.toolhead_sensor_macro.run_gcode(gcmd)
            self.toolhead.wait_moves()
        except Exception:
            self._raise_servo()
            self.extruder_sync_manager.unsync()
            raise
        self.tr_toolhead.wait_moves()

    def _extruder_position(self):
        self.toolhead.wait_moves()
        print_time = self.toolhead.get_last_move_time()
        return self.toolhead.get_extruder().find_past_position(print_time)

    def _load_to_toolhead_sensor(self, lane, gcmd):
        # move filament until the toolhead sensor triggers. If the encoder
        # shows that the filament stopped (tip caught on an edge), back off
        # and try again (toolhead_load_retries).
        attempt = 0
        self.toolhead_load_attempts = 0
        while True:
            pos = self.tr_toolhead.get_position()
            pos[1] += self.fil_homing_lengths["bowden load"]
            mark = self._encoder_mark()
            hmove = HomingMove(
                self.printer,
                self.toolhead_fil_endstops,
                self.tr_toolhead,
                gcmd,
            )
            try:
                return hmove.homing_move(
                    pos, self.toolhead_sense_speed, probe_pos=True
                )
            except self.printer.command_error:
                logging.warning(
                    "trad_rack: Toolhead sensor homing move failed",
                    exc_info=True,
                )
            shortfall = self._encoder_shortfall(
                mark, self.fil_homing_lengths["bowden load"]
            )
            if shortfall is not None and attempt < self.toolhead_load_retries:
                attempt += 1
                self.toolhead_load_attempts = attempt
                self.gcode.respond_info(
                    "Lane {lane}: the filament stopped before the toolhead"
                    " sensor. Backing off {dist:.0f} mm and retrying ({n} of"
                    " {m}).".format(
                        lane=lane,
                        dist=self.fil_homing_retract_dist,
                        n=attempt,
                        m=self.toolhead_load_retries,
                    )
                )
                self.tr_toolhead.wait_moves()
                pos = self.tr_toolhead.get_position()
                pos[1] -= self.fil_homing_retract_dist
                self.tr_toolhead.move(pos, self.toolhead_sense_speed)
                continue
            break
        if self.bowden_encoder is None:
            cause = ""
        elif shortfall is not None:
            cause = (
                " The bowden encoder saw the filament stop: it is jammed or"
                " caught before the toolhead, or the drive gear is slipping."
            )
        else:
            cause = (
                " The bowden encoder saw the filament move the whole way, so"
                " the toolhead sensor may be faulty or the filament left the"
                " path."
            )
        self._fail_toolhead_sensor(lane, cause)

    def _fail_toolhead_sensor(self, lane, cause):
        self._raise_servo()
        self.extruder_sync_manager.unsync()
        self.gcode.respond_info(
            "Failed to load toolhead from lane {lane} (no trigger on"
            " toolhead sensor).{cause} Please either pull the filament in lane"
            " {lane} out of the toolhead and selector or use"
            " TR_UNLOAD_TOOLHEAD. Then use TR_RESUME to reload lane"
            " {lane} and retry.".format(lane=str(lane), cause=cause)
        )
        self.retry_lane = lane
        raise TradRackLoadError(
            "Failed to load toolhead from lane %d. No trigger on toolhead"
            " sensor after full movement" % lane
        )

    def _push_to_toolhead_sensor(self, lane, load_mark, gcmd):
        # Push the filament (extruder synced to the filament driver) until
        # the toolhead sensor triggers. The drive gear may slip, so the
        # distance the drive moved says little: keep pushing in short steps
        # for as long as the bowden encoder shows that the filament still
        # gets further. Give up when it stays stuck (after backing off
        # toolhead_load_retries times), when it must be past the sensor, or
        # after toolhead_load_push_dist.
        # load_mark: encoder mark from before the bowden load, or None if
        # the travel since then isn't known
        self.toolhead_load_attempts = 0
        encoder = self.bowden_encoder
        step = self.fil_homing_lengths["bowden load"]
        speed = self.toolhead_sense_speed
        # filament travel at the encoder; a back-off counts as negative
        travel = best = 0.0
        if encoder is not None and load_mark is not None:
            travel = best = encoder.distance_since(load_mark)
        path = None
        if load_mark is not None:
            edges = self.encoder_load_edges
            if encoder is not None and edges:
                path = edges * encoder.mm_per_edge
            else:
                path = self.bowden_load_length
        pushed = unseen = 0.0
        stalls = 0
        while True:
            mark = self._encoder_mark()
            pos = self.tr_toolhead.get_position()
            pos[1] += step
            hmove = HomingMove(
                self.printer,
                self.toolhead_fil_endstops,
                self.tr_toolhead,
                gcmd,
            )
            try:
                trigpos = hmove.homing_move(pos, speed, probe_pos=True)
            except self.printer.command_error as e:
                if "No trigger" not in str(e):
                    raise
            else:
                if encoder is not None and load_mark is not None:
                    travel += self._encoder_travel(mark)
                    logging.info(
                        "trad_rack: lane %d reached the toolhead sensor after"
                        " %.0f mm at the bowden encoder (%.0f mm extra push)",
                        lane,
                        travel,
                        pushed,
                    )
                    if not stalls:
                        self.encoder_load_edges = round(
                            travel / encoder.mm_per_edge
                        )
                        gcmd.run_script(
                            "SAVE_VARIABLE VARIABLE=%s VALUE=%d"
                            % (
                                self.VARS_ENCODER_LOAD_EDGES,
                                self.encoder_load_edges,
                            )
                        )
                return trigpos

            if not self.toolhead_load_attempts:
                self.gcode.respond_info(
                    "Lane {lane}: filament not at the toolhead sensor yet,"
                    " pushing on slowly until it gets there (up to {dist:.0f}"
                    " mm).".format(lane=lane, dist=self.toolhead_load_push_dist)
                )
            else:
                pushed += step
            self.toolhead_load_attempts += 1

            if encoder is not None:
                travel += self._encoder_travel(mark)
                if self._bowden_switch_present() is False:
                    # the tip isn't at the encoder yet, so it can't tell
                    # whether the filament moves
                    unseen += step
                    if unseen > max(step, self.encoder_blind_length):
                        self._fail_toolhead_sensor(
                            lane,
                            " The bowden filament switch never saw the"
                            " filament: it did not get past the selector, or"
                            " the drive gear is slipping.",
                        )
                elif travel >= best + self.PUSH_MIN_PROGRESS:
                    best = travel
                    stalls = 0
                else:
                    stalls += 1
                    if stalls > self.toolhead_load_retries:
                        self._fail_toolhead_sensor(
                            lane,
                            " The bowden encoder saw the filament stop: it is"
                            " jammed or caught before the toolhead, or the"
                            " drive gear is slipping.",
                        )
                    self.gcode.respond_info(
                        "Lane {lane}: the filament stopped before the toolhead"
                        " sensor. Backing off {dist:.0f} mm and retrying ({n}"
                        " of {m}).".format(
                            lane=lane,
                            dist=self.fil_homing_retract_dist,
                            n=stalls,
                            m=self.toolhead_load_retries,
                        )
                    )
                    mark = self._encoder_mark()
                    pos = self.tr_toolhead.get_position()
                    pos[1] -= self.fil_homing_retract_dist
                    self.tr_toolhead.move(pos, self.toolhead_sense_speed)
                    travel -= self._encoder_travel(mark)
                if (
                    path is not None
                    and lane in self.soft_lanes
                    and best >= path + self.SOFT_PAST_SENSOR
                ):
                    self.gcode.respond_info(
                        "Lane {lane}: the toolhead sensor didn't see this soft"
                        " filament, but {seen:.0f} mm went by the bowden"
                        " encoder ({path:.0f} mm to the sensor): counting it"
                        " as loaded.".format(lane=lane, seen=best, path=path)
                    )
                    return self.tr_toolhead.get_position()
                if path is not None and best > path + self.PUSH_PAST_SENSOR:
                    self._fail_toolhead_sensor(
                        lane,
                        " The bowden encoder saw {seen:.0f} mm of filament go"
                        " by, more than the way to the toolhead sensor"
                        " ({path:.0f} mm), so the sensor probably doesn't"
                        " detect this filament.".format(seen=best, path=path),
                    )
            if pushed >= self.toolhead_load_push_dist:
                self._fail_toolhead_sensor(
                    lane,
                    " Pushed {dist:.0f} mm more than a normal load.".format(
                        dist=pushed
                    ),
                )
            step = self.PUSH_STEP
            speed = self.toolhead_load_push_speed

    def _encoder_travel(self, mark):
        # filament moved at the encoder since mark, once the move is done
        self.tr_toolhead.wait_moves()
        if self.encoder_settle_time:
            self.reactor.pause(
                self.reactor.monotonic() + self.encoder_settle_time
            )
        return self.bowden_encoder.distance_since(mark)

    def _check_toolhead_clear(self, lane):
        # nothing of the new lane can be at the toolhead yet, and the unload
        # (or the last load's bookkeeping) said it was empty. Filament there
        # now is a stub stuck in the toolhead: loading on top of it would
        # purge into nothing (2026-11-23).
        if not self.check_toolhead_clear_before_load:
            return
        if self.tail_lane is not None or not self._query_toolhead_sensor():
            return
        self._raise_servo()
        self.gcode.respond_info(
            "Toolhead sensor reads filament before loading lane {lane},"
            " although the toolhead was unloaded. A piece of filament is"
            " probably stuck in the toolhead. Remove it (heat and pull it),"
            " then use TR_RESUME to load lane {lane}.".format(lane=lane)
        )
        raise TradRackLoadError(
            "Failed to load lane %d: toolhead sensor triggered before the load"
            " (stuck filament in the toolhead)" % lane
        )

    def _check_belay_relaxed(self, lane):
        # with the bowden empty nothing can compress Belay
        if (
            self.belay is None
            or not self.belay_check_before_load
            or not self.belay.last_state
        ):
            return
        self._raise_servo()
        self.gcode.respond_info(
            "Belay reads compressed before loading lane {lane}, with no"
            " filament in the bowden: its slider or sensor is stuck. Check"
            " Belay, then use TR_RESUME to load lane {lane}.".format(lane=lane)
        )
        raise TradRackLoadError(
            "Failed to load lane %d: Belay stuck compressed" % lane
        )

    def _start_belay_watch(self):
        # a fault from an earlier sync is stale
        self.belay_fault = None
        self.belay_watch.start()

    def _handle_belay_stuck(self, distance, state):
        state_name = "compressed" if state else "expanded"
        lane = self.active_lane
        self.belay_fault = (
            "Lane {lane}: Belay stayed {state} for {dist:.0f} mm of"
            " extrusion while synced to the extruder. The filament is"
            " probably slipping at the Trad Rack drive gear, or Belay is"
            " stuck.".format(
                lane=self._lane_name(lane), state=state_name, dist=distance
            )
        )
        if self.next_lane is None and self._is_printing():
            # not in a toolchange (those check belay_fault themselves)
            self.reactor.register_callback(
                lambda e: self.gcode.run_script("_TR_HANDLE_BELAY_STUCK")
            )

    def _handle_belay_stuck_cmd(self, gcmd):
        if self.belay_fault is None or self._is_paused():
            return
        self.gcode.respond_info(self.belay_fault + " Pausing.")
        self.belay_fault = None
        self._send_pause(gcmd)

    def _check_belay_fault(self, lane):
        if self.belay_fault is None:
            return
        msg = self.belay_fault
        self.belay_fault = None
        self.retry_lane = lane
        self.gcode.respond_info(
            msg + " Check it, then use TR_RESUME to reload lane %d." % lane
        )
        raise TradRackLoadError(
            "Failed to load lane %d: Belay stuck after the load" % lane
        )

    def _send_pause(self, gcmd):
        pause_resume = self.printer.lookup_object("pause_resume")
        if pause_resume.get_status(self.reactor.monotonic())["is_paused"]:
            return

        # run pause macro
        self.pause_macro.run_gcode(gcmd)

        # if a toolchange is in progress, replace the PAUSE_STATE gcode state
        # with the state from right before the toolchange was initiated
        if not self._is_next_toolchange_done():
            saved_states = self.printer.lookup_object("gcode_move").saved_states
            saved_states["PAUSE_STATE"] = saved_states[
                self.GCODE_STATE_TOOLCHANGE
            ]

    def _send_resume(self, resume_msg=None, *, gcmd):
        pause_resume = self.printer.lookup_object("pause_resume")
        if not pause_resume.get_status(self.reactor.monotonic())["is_paused"]:
            return
        if resume_msg:
            self.gcode.respond_info(resume_msg)
        self.resume_macro.run_gcode(gcmd)

    def _set_active_lane(self, lane, gcmd):
        self.active_lane = lane
        if self.save_active_lane:
            gcmd.run_script(
                'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
                % (self.VARS_ACTIVE_LANE, lane)
            )

    def _reset_tool_map(self):
        self.tool_map = list(range(self.lane_count))
        self.default_lanes = list(range(self.lane_count))

    def _find_replacement_lane(
        self, runout_lane, check_runout_lane=True, *, gcmd
    ):
        tool = self.tool_map[runout_lane]
        pre_dead_lanes = []

        # home if selector position is uncertain
        if self.selector_pos_uncertain:
            gcmd.run_script("TR_HOME")

        # 1st pass - check lanes not marked as dead
        lane = (runout_lane + 1) % self.lane_count
        while True:
            if lane == runout_lane and not check_runout_lane:
                break
            if self.tool_map[lane] == tool:
                if self.lanes_dead[lane]:
                    pre_dead_lanes.append(lane)
                else:
                    try:
                        self._load_selector(lane, gcmd=gcmd)
                        self.default_lanes[tool] = lane
                        return lane
                    except self.printer.command_error:
                        self.lanes_dead[lane] = True
            if lane == runout_lane:
                break
            lane = (lane + 1) % self.lane_count

        # 2nd pass - check lanes previously marked as dead
        for lane in pre_dead_lanes:
            try:
                self._load_selector(lane, gcmd=gcmd)
                self.lanes_dead[lane] = False
                self.default_lanes[tool] = lane
                return lane
            except self.printer.command_error:
                pass
        return None

    def _set_default_lane(self, tool, lane=None):
        # set lane that was passed in
        if lane is not None:
            self._assign_lane(lane, tool)
            self.default_lanes[tool] = lane
            return

        # find a lane that is already assigned to the tool
        for lane in range(self.lane_count):
            if self.tool_map[lane] == tool:
                self.default_lanes[tool] = lane
                return
        self.default_lanes[tool] = None

    def _make_lane_default(self, lane):
        self.default_lanes[self.tool_map[lane]] = lane

    def _assign_lane(self, lane, tool):
        prev_tool = self.tool_map[lane]

        # assign lane to tool
        self.tool_map[lane] = tool

        # reassign default lane for previous tool if needed
        if self.default_lanes[prev_tool] == lane:
            self._set_default_lane(prev_tool)

        # ensure new tool has a default lane assigned
        if self.default_lanes[tool] is None:
            self.default_lanes[tool] = lane

    def _get_assigned_lanes(self, tool):
        lanes = []
        for lane in range(self.lane_count):
            if self.tool_map[lane] == tool:
                lanes.append(lane)
        return lanes

    def _runout_replace_filament(self, gcmd):
        check_runout_lane = True

        # unload
        if self.runout_steps_done < 1:
            try:
                self._unload_toolhead(
                    force_unload=True, sync=True, eject=True, gcmd=gcmd
                )
                check_runout_lane = False
            except self.printer.command_error:
                self._raise_servo()
                self.gcode.respond_info(
                    "Failed to unload. Please pull filament {} out of the"
                    " toolhead and selector, then use TR_RESUME to"
                    " continue.".format(self.runout_lane)
                )
                logging.warning(
                    "trad_rack: Failed to unload toolhead", exc_info=True
                )
                return False
            self.runout_steps_done = 1

        # find a new lane to use
        selector_already_loaded = False
        if self.runout_steps_done < 2:
            lane = self._find_replacement_lane(
                self.runout_lane, check_runout_lane=check_runout_lane, gcmd=gcmd
            )
            if lane is None:
                runout_tool = self.tool_map[self.runout_lane]
                assigned_lanes = self._get_assigned_lanes(runout_tool)
                self.gcode.respond_info(
                    "No replacement lane found for tool {tool}. The following"
                    " lanes are assigned to tool {tool}: {lanes}. Use"
                    " TR_LOAD_LANE LANE=&lt;lane index&gt; to load one of these"
                    " lanes, or use TR_ASSIGN_LANE LANE=&lt;lane index&gt;"
                    " TOOL={tool} to assign another lane. Then use TR_RESUME to"
                    " continue.".format(
                        tool=str(runout_tool), lanes=str(assigned_lanes)
                    )
                )
                return False
            self.replacement_lane = lane
            selector_already_loaded = True
            self.runout_lane = None
            self.runout_steps_done = 2

        # load toolhead
        self._load_toolhead(
            self.replacement_lane,
            selector_already_loaded=selector_already_loaded,
            gcmd=gcmd,
        )
        return True

    def _write_bowden_length_data(
        self, filename, length, old_set_length, new_set_length, samples
    ):
        try:
            with open(filename, "a+") as f:
                if os.stat(filename).st_size == 0:
                    f.write(
                        "time,length,diff_from_set_length,new_set_length,"
                        "new_sample_count\n"
                    )
                f.write(
                    "{},{:.3f},{:.3f},{:.3f},{}\n".format(
                        time.strftime("%Y%m%d_%H%M%S"),
                        length,
                        length - old_set_length,
                        new_set_length,
                        samples,
                    )
                )
        except IOError as e:
            raise self.printer.command_error(
                "Error writing to file '%s': %s", filename, str(e)
            )

    def _save_bowden_length(self, mode, new_set_length, samples, gcmd):
        length_stats = {
            "new_set_length": new_set_length,
            "sample_count": samples,
        }
        if mode == "load":
            gcmd.run_script(
                'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
                % (self.VARS_CALIB_BOWDEN_LOAD_LENGTH, length_stats)
            )
        else:
            gcmd.run_script(
                'SAVE_VARIABLE VARIABLE=%s VALUE="%s"'
                % (self.VARS_CALIB_BOWDEN_UNLOAD_LENGTH, length_stats)
            )

    def _calibrate_selector(self, gcmd):
        extra_travel_base = 1.0
        extra_travel_per_lane = 0.3

        # prompt user to set the selector at lane 0
        self._prompt_selector_calibration(0, gcmd)
        gcmd = yield

        # measure position of lane 0 relative to endstop
        pos_endstop = (
            self.tr_kinematics.get_selector_rail()
            .get_homing_info()
            .position_endstop
        )
        max_travel = self.lane_positions[0] - pos_endstop + extra_travel_base
        endstop_to_lane0 = self._measure_selector_to_endstop(max_travel, gcmd)

        # prompt user to set the selector at the last lane
        self._prompt_selector_calibration(self.lane_count - 1, gcmd)
        gcmd = yield

        # measure position of last lane relative to endstop
        max_travel = (
            self.lane_positions[self.lane_count - 1]
            - self.lane_positions[0]
            + endstop_to_lane0
            + extra_travel_base
            + (self.lane_count - 1) * extra_travel_per_lane
        )
        endstop_to_last_lane = self._measure_selector_to_endstop(
            max_travel, gcmd
        )

        # process calibration and set new lane positions
        pos_endstop, lane_spacing, self.lane_positions = (
            self.lane_position_manager.process_selector_calibration(
                endstop_to_lane0, endstop_to_last_lane, 6
            )
        )

        # round new config values
        pos_endstop = round(pos_endstop, 3)
        pos_min = (
            math.floor(min(pos_endstop, self.lane_positions[0]) * 1000) / 1000
        )
        pos_max = (
            math.ceil(self.lane_positions[self.lane_count - 1] * 1000) / 1000
        )

        # set new selector values
        rail = self.tr_kinematics.get_selector_rail()
        rail.position_min = pos_min
        rail.position_endstop = pos_endstop
        rail.position_max = pos_max

        # set current selector position
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[0] = pos_endstop
        self.tr_toolhead.set_position(pos, homing_axes=(0,))

        # show results and prompt user to save config
        self.gcode.respond_info(
            "trad_rack: lane_spacing: {lane_spacing:.6f}\n{stepper}:"
            " position_min: {pos_min:.3f}\n{stepper}: position_endstop:"
            " {pos_endstop:.3f}\n{stepper}: position_max: {pos_max:.3f}\nMake"
            " sure to update the printer config file with these parameters so"
            " they will be kept across restarts.".format(
                lane_spacing=lane_spacing,
                stepper=SELECTOR_STEPPER_NAME,
                pos_min=pos_min,
                pos_endstop=pos_endstop,
                pos_max=pos_max,
            )
        )

    def _prompt_selector_calibration(self, lane, gcmd):
        # go to lane
        if not self._is_selector_homed():
            gcmd.run_script("TR_HOME")
        self._go_to_lane(lane)

        # disable selector motor
        self.tr_toolhead.wait_moves()
        print_time = self.tr_toolhead.get_last_move_time()
        stepper_enable = self.printer.lookup_object("stepper_enable")
        enable = stepper_enable.lookup_enable(SELECTOR_STEPPER_NAME)
        enable.motor_disable(print_time)

        # load filament into the selector
        self._load_selector(lane, user_load=True, gcmd=gcmd)

        # extend filament past the sensor
        self._reset_fil_driver()
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[1] += 15.0
        self.tr_toolhead.move(pos, self.selector_unload_speed)

        # reset filament driver position
        self._reset_fil_driver()

        # raise servo
        self._raise_servo()

        # prompt user to position selector
        self.tr_toolhead.wait_moves()
        self.gcode.respond_info(
            "To ensure that the filament paths of the lane module and selector"
            " are aligned, adjust the selector's position by hand until the"
            " filament can slide smoothly with very little resistance. Then use"
            " TR_NEXT to continue selector calibration."
        )

    def _measure_selector_to_endstop(self, max_travel, gcmd):
        # set selector position
        print_time = self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[0] = max_travel
        self.tr_toolhead.set_position(pos, homing_axes=(0,))
        stepper_enable = self.printer.lookup_object("stepper_enable")
        enable = stepper_enable.lookup_enable(SELECTOR_STEPPER_NAME)
        enable.motor_enable(print_time)

        # unload selector into current lane
        self._unload_selector(gcmd=gcmd)

        # clear current lane
        self.curr_lane = None

        # prepare for homing move
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[0] = 0.0
        rail = self.tr_kinematics.get_selector_rail()
        endstops = rail.get_endstops()
        hi = rail.get_homing_info()
        if hi.retract_dist:
            speed = hi.second_homing_speed
        else:
            speed = hi.speed

        # retract first if endstop is already triggered
        self.selector_endstops = (
            self.tr_kinematics.get_selector_rail().get_endstops()
        )
        move_time = self.tr_toolhead.get_last_move_time()
        if not not self.selector_endstops[0][0].query_endstop(move_time):
            curr_pos = self.tr_toolhead.get_position()
            curr_pos[0] += 5.0
            self.tr_toolhead.move(curr_pos, hi.speed)
            self.tr_toolhead.wait_moves()

        # homing move
        hmove = HomingMove(self.printer, endstops, self.tr_toolhead, gcmd)
        trigpos = hmove.homing_move(pos, speed, probe_pos=True)

        # set selector position
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[0] = hi.position_endstop
        self.tr_toolhead.set_position(pos, homing_axes=(0,))

        # return distance traveled
        return max_travel - trigpos[0]

    # resume callbacks
    def _resume_load_toolhead(self, gcmd):
        if not self._is_next_toolchange_done():
            selector_already_loaded = False

            # retry loading lane
            if self.retry_lane is not None:
                if self.retry_lane == self.next_lane:
                    self._load_selector(
                        self.retry_lane, user_load=True, gcmd=gcmd
                    )
                    selector_already_loaded = True
                else:
                    self._load_lane(self.retry_lane, user_load=True, gcmd=gcmd)

            # load next filament into toolhead
            self._load_toolhead(
                self.next_lane,
                tool=self.next_tool,
                selector_already_loaded=selector_already_loaded,
                gcmd=gcmd,
            )

        return False, "Toolhead loaded successfully. Resuming print"

    def _resume_check_condition(
        self,
        condition,
        action=None,
        resume_msg="Resuming print",
        fail_msg="Condition not met to resume",
        *,
        gcmd,
    ):
        if condition():
            if action is not None:
                action(gcmd)
            return False, resume_msg
        self.gcode.respond_info(fail_msg)
        return True, None

    def _resume_runout(self, gcmd):
        if self._runout_replace_filament(gcmd):
            return False, "Toolhead loaded successfully. Resuming print"
        return True, None

    # other resume helper functions
    def _set_up_resume_and_pause(self, resume_type, resume_kwargs, gcmd):
        # a cancelled print must not leave anything to resume
        self.gcode.check_abort()

        # clear the resume stack if the print is not paused
        # (if the stack is not already empty but the print is not paused, then
        # the user likely resumed the print manually without using TR_RESUME, so
        # the existing resume setup is no longer relevant)
        pause_resume = self.printer.lookup_object("pause_resume")
        if not pause_resume.get_status(self.reactor.monotonic())["is_paused"]:
            self.resume_stack.clear()

        # add resume callback and arguments
        self.resume_stack.append(
            (self.resume_callbacks[resume_type], resume_kwargs)
        )

        # pause the print
        self._send_pause(gcmd)

    def _unload_toolhead_and_resume(self, gcmd):
        pause_resume = self.printer.lookup_object("pause_resume")
        if pause_resume.get_status(self.reactor.monotonic())["is_paused"]:
            self.gcode.respond_info("Unloading toolhead")
            gcmd.run_script("TR_UNLOAD_TOOLHEAD")
            gcmd.run_script("TR_RESUME")

    def _resume_act_locate_selector(self, gcmd):
        if not self._is_selector_homed():
            gcmd.run_script("TR_HOME")
        self.ignore_next_unload_length = False

    # other functions
    def set_fil_driver_multiplier(self, multiplier):
        self.extruder_sync_manager.set_fil_driver_multiplier(multiplier)

    def is_fil_driver_synced(self):
        return self.extruder_sync_manager.is_fil_driver_synced()

    def get_status(self, eventtime):
        return {
            "curr_lane": self.curr_lane,
            "active_lane": self.active_lane,
            "tail_lane": self.tail_lane,
            "bowden_encoder_distance": (
                None
                if self.bowden_encoder is None
                else self.bowden_encoder.distance_since(0)
            ),
            "next_lane": self.next_lane,
            "next_tool": self.next_tool,
            "tool_map": self.tool_map,
            "selector_homed": self._is_selector_homed(),
            "selector_sensor": self.selector_sensor.filament_present,
            "toolhead_sensor": (
                None
                if self.toolhead_tail_sensor is None
                else self.toolhead_tail_sensor.filament_present
            ),
            "soft_lanes": sorted(self.soft_lanes),
            "synced_to_extruder": self.is_fil_driver_synced(),
        }


class TradRackToolHead(toolhead.ToolHead, object):
    def __init__(self, config, buffer_pull_speed, is_extruder_synced):
        self.printer = config.get_printer()
        try:
            self.danger_options = self.printer.lookup_object("danger_options")
        except config.error:
            pass
        self.reactor = self.printer.get_reactor()
        self.mcu = self.printer.lookup_object("mcu")
        self.lookahead = toolhead.LookAheadQueue()
        self.lookahead.set_flush_time(toolhead.BUFFER_TIME_HIGH)
        self.commanded_pos = [0.0, 0.0, 0.0, 0.0]
        # Velocity and acceleration control
        tr_config = config.getsection("trad_rack")
        self.sel_max_velocity = tr_config.getfloat(
            "selector_max_velocity", above=0.0
        )
        self.fil_max_velocity = tr_config.getfloat(
            "filament_max_velocity", default=buffer_pull_speed, above=0.0
        )
        self.max_velocity = max(self.sel_max_velocity, self.fil_max_velocity)
        self.sel_max_accel = tr_config.getfloat("selector_max_accel", above=0.0)
        self.fil_max_accel = tr_config.getfloat(
            "filament_max_accel", default=1500.0, above=0.0
        )
        self.max_accel = max(self.sel_max_accel, self.fil_max_accel)
        self.min_cruise_ratio = tr_config.getfloat(
            "minimum_cruise_ratio", 0.0, below=1.0, minval=0.0
        )
        self.square_corner_velocity = tr_config.getfloat(
            "square_corner_velocity", 0.0, minval=0.0
        )
        self.junction_deviation = self.mcr_pseudo_accel = 0.0
        self._calc_junction_deviation()
        # Input stall detection
        self.check_stall_time = 0.0
        self.print_stall = 0
        # Input pause tracking
        self.can_pause = True
        if self.mcu.is_fileoutput():
            self.can_pause = False
        self.need_check_pause = -1.0
        # Print time tracking
        self.print_time = 0.0
        self.special_queuing_state = "NeedPrime"
        self.priming_timer = None
        # Setup for generating moves
        self.motion_queuing = self.printer.load_object(config, "motion_queuing")
        self.motion_queuing.register_flush_callback(
            self._handle_step_flush, can_add_trapq=True
        )
        self.trapq = self.motion_queuing.allocate_trapq()
        self.trapq_append = self.motion_queuing.lookup_trapq_append()
        # Create kinematic class
        gcode = self.printer.lookup_object("gcode")
        self.Coord = gcode.Coord
        extruder = kinematics_extruder.DummyExtruder(self.printer)
        self.extra_axes = [extruder]
        try:
            self.kin = TradRackKinematics(self, config, is_extruder_synced)
        except config.error as e:
            raise
        except self.printer.lookup_object("pins").error as e:
            raise
        except:
            msg = "Error loading kinematics 'trad_rack'"
            logging.exception(msg)
            raise config.error(msg)
        self.printer.register_event_handler(
            "klippy:shutdown", self._handle_shutdown
        )

    def set_position(self, newpos, homing_axes=()):
        for _ in range(4 - len(newpos)):
            newpos.append(0.0)
        super(TradRackToolHead, self).set_position(newpos, homing_axes)

    def get_sel_max_velocity(self):
        return self.sel_max_velocity, self.sel_max_accel

    def get_fil_max_velocity(self):
        return self.fil_max_velocity, self.fil_max_accel


class TradRackKinematics:
    def __init__(self, toolhead, config, is_extruder_synced):
        self.printer = config.get_printer()
        # Setup axis rails
        selector_stepper_section = config.getsection(SELECTOR_STEPPER_NAME)
        fil_driver_stepper_section = config.getsection(FIL_DRIVER_STEPPER_NAME)
        selector_rail = LookupMultiRail(selector_stepper_section)
        fil_driver_rail = LookupMultiRail(fil_driver_stepper_section)
        self.rails = [selector_rail, fil_driver_rail]
        for rail, axis in zip(self.rails, "xy"):
            rail.setup_itersolve("cartesian_stepper_alloc", axis.encode())
        for s in self.get_steppers():
            s.set_trapq(toolhead.get_trapq())
        # Setup boundary checks
        self.sel_max_velocity, self.sel_max_accel = (
            toolhead.get_sel_max_velocity()
        )
        self.fil_max_velocity, self.fil_max_accel = (
            toolhead.get_fil_max_velocity()
        )
        self.stepper_count = len(self.rails)
        self.limits = [(1.0, -1.0)] * self.stepper_count
        self.selector_min = selector_stepper_section.getfloat(
            "position_min", note_valid=False
        )
        self.selector_max = selector_stepper_section.getfloat(
            "position_max", note_valid=False
        )

        self.is_extruder_synced = is_extruder_synced

    def get_steppers(self):
        return [s for rail in self.rails for s in rail.get_steppers()]

    def calc_position(self, stepper_positions):
        return [stepper_positions[rail.get_name()] for rail in self.rails]

    def set_position(self, newpos, homing_axes):
        for i, rail in enumerate(self.rails):
            rail.set_position(newpos)
            if i in homing_axes:
                self.limits[i] = rail.get_range()

    def note_selector_not_homed(self):
        self.limits[0] = (1.0, -1.0)

    def home_axis(self, homing_state, axis, rail):
        # Determine movement
        position_min, position_max = rail.get_range()
        hi = rail.get_homing_info()
        homepos = [None, None, None, None]
        homepos[axis] = hi.position_endstop
        forcepos = list(homepos)
        if hi.positive_dir:
            forcepos[axis] -= 1.5 * (hi.position_endstop - position_min)
        else:
            forcepos[axis] += 1.5 * (position_max - hi.position_endstop)
        # Perform homing
        homing_state.home_rails([rail], forcepos, homepos)

    def home(self, homing_state):
        # Each axis is homed independently and in order
        for axis in homing_state.get_axes():
            self.home_axis(homing_state, axis, self.rails[axis])

    def _check_endstops(self, move):
        end_pos = move.end_pos
        for i in range(self.stepper_count):
            if move.axes_d[i] and (
                end_pos[i] < self.limits[i][0] or end_pos[i] > self.limits[i][1]
            ):
                if self.limits[i][0] > self.limits[i][1]:
                    raise move.move_error("Must home axis first")
                raise move.move_error()

    def check_move(self, move):
        limits = self.limits
        xpos, ypos = move.end_pos[:2]
        if (
            xpos < limits[0][0]
            or xpos > limits[0][1]
            or ypos < limits[1][0]
            or ypos > limits[1][1]
        ):
            self._check_endstops(move)

        # Get filament driver speed and accel limits
        if self.is_extruder_synced():
            extruder = self.printer.lookup_object("toolhead").get_extruder()
            fil_max_velocity = min(
                self.fil_max_velocity, extruder.max_e_velocity
            )
            fil_max_accel = min(self.fil_max_accel, extruder.max_e_accel)
        else:
            fil_max_velocity = self.fil_max_velocity
            fil_max_accel = self.fil_max_accel

        # Move with both axes - update velocity and accel
        if move.axes_d[0] and move.axes_d[1]:
            vel = move.move_d * min(
                self.sel_max_velocity / abs(move.axes_d[0]),
                fil_max_velocity / abs(move.axes_d[1]),
            )
            accel = move.move_d * min(
                self.sel_max_accel / abs(move.axes_d[0]),
                fil_max_accel / abs(move.axes_d[1]),
            )
            move.limit_speed(vel, accel)

        # Move with selector - update velocity and accel
        elif move.axes_d[0]:
            move.limit_speed(self.sel_max_velocity, self.sel_max_accel)

        # Move with filament driver - update velocity and accel
        elif move.axes_d[1]:
            move.limit_speed(fil_max_velocity, fil_max_accel)

    def get_status(self, eventtime):
        axes = [a for a, (l, h) in zip("xy", self.limits) if l <= h]
        return {
            "homed_axes": "".join(axes),
            "selector_min": self.selector_min,
            "selector_max": self.selector_max,
        }

    def get_selector_rail(self):
        return self.rails[0]

    def get_fil_driver_rail(self):
        return self.rails[1]


class TradRackHoming(Homing, object):
    def __init__(self, printer, toolhead, gcmd):
        super(TradRackHoming, self).__init__(printer, gcmd)
        self.toolhead = toolhead

    def home_rails(self, rails, forcepos, movepos):
        self.homing_successful = False
        try:
            self.printer.send_event("homing:home_rails_begin", self, rails)
            # Alter kinematics class to think printer is at forcepos
            homing_axes = [
                axis for axis in range(3) if forcepos[axis] is not None
            ]
            startpos = self._fill_coord(forcepos)
            homepos = self._fill_coord(movepos)
            self.toolhead.set_position(startpos, homing_axes=homing_axes)
            # Perform first home
            endstops = [es for rail in rails for es in rail.get_endstops()]
            hi = rails[0].get_homing_info()
            hmove = HomingMove(self.printer, endstops, self.toolhead, self.gcmd)
            hmove.homing_move(homepos, hi.speed)
            # Perform second home
            if hi.retract_dist:
                # Retract
                startpos = self._fill_coord(forcepos)
                homepos = self._fill_coord(movepos)
                axes_d = [hp - sp for hp, sp in zip(homepos, startpos)]
                move_d = math.sqrt(sum([d * d for d in axes_d[:3]]))
                retract_r = min(1.0, hi.retract_dist / move_d)
                retractpos = [
                    hp - ad * retract_r for hp, ad in zip(homepos, axes_d)
                ]
                self.toolhead.move(retractpos, hi.retract_speed)
                # Home again
                startpos = [
                    rp - ad * retract_r for rp, ad in zip(retractpos, axes_d)
                ]
                self.toolhead.set_position(startpos)
                hmove = HomingMove(
                    self.printer, endstops, self.toolhead, self.gcmd
                )
                hmove.homing_move(homepos, hi.second_homing_speed)
                if hmove.check_no_movement() is not None:
                    raise self.printer.command_error(
                        "Endstop %s still triggered after retract"
                        % (hmove.check_no_movement(),)
                    )
            # Signal home operation complete
            self.toolhead.flush_step_generation()
            self.trigger_mcu_pos = {
                sp.stepper_name: sp.trig_pos for sp in hmove.stepper_positions
            }
            self.adjust_pos = {}
            self.homing_successful = True
        finally:
            self.printer.send_event("homing:home_rails_end", self, rails)
        if any(self.adjust_pos.values()):
            # Apply any homing offsets
            kin = self.toolhead.get_kinematics()
            homepos = self.toolhead.get_position()
            kin_spos = {
                s.get_name(): s.get_commanded_position()
                + self.adjust_pos.get(s.get_name(), 0.0)
                for s in kin.get_steppers()
            }
            newpos = kin.calc_position(kin_spos)
            for axis in homing_axes:
                homepos[axis] = newpos[axis]
            self.toolhead.set_position(homepos)


class TradRackServo:
    def __init__(self, servo, toolhead):
        self.servo = servo
        self.toolhead = toolhead

    def set_servo(self, width=None, angle=None, print_time=None):
        if print_time is None:
            print_time = self.toolhead.get_last_move_time()
        if width is not None:
            value = self.servo._get_pwm_from_pulse_width(width)
        else:
            value = self.servo._get_pwm_from_angle(angle)
        self.servo.gcrq.send_async_request(value, print_time=print_time)

    def get_max_angle(self):
        return self.servo.max_angle


class TradRackLanePositionManager:
    def __init__(self, lane_count, config):
        self.lane_count = lane_count
        self.lane_spacing = config.getfloat("lane_spacing", above=0.0)
        self.lane_spacing_mods = []
        self.lane_spacing_mod_internal = 0.0
        self.lane_offsets = []
        for i in range(lane_count):
            self.lane_spacing_mods.append(
                config.getfloat("lane_spacing_mod_" + str(i), default=0.0)
            )
            self.lane_spacing_mod_internal += self.lane_spacing_mods[i]
            self.lane_offsets.append(
                config.getfloat("lane_offset_" + str(i), default=0.0)
            )
        self.lane_spacing_mod_internal -= self.lane_spacing_mods[0]

    def get_lane_positions(self):
        lane_positions = []
        curr_pos = 0.0
        for i in range(self.lane_count):
            curr_pos += self.lane_spacing_mods[i]
            lane_positions.append(curr_pos + self.lane_offsets[i])
            curr_pos += self.lane_spacing
        return lane_positions

    def process_selector_calibration(
        self, endstop_to_lane0, endstop_to_last_lane, lane_spacing_ndigits=6
    ):
        # account for lane offsets
        endstop_to_lane0 -= self.lane_offsets[0]
        endstop_to_last_lane -= self.lane_offsets[self.lane_count - 1]

        # calculate endstop position and lane settings
        pos_endstop = self.lane_spacing_mods[0] - endstop_to_lane0
        lane_span = endstop_to_last_lane - endstop_to_lane0
        lane_spacing = (lane_span - self.lane_spacing_mod_internal) / (
            self.lane_count - 1
        )
        self.lane_spacing = round(lane_spacing, lane_spacing_ndigits)
        lane_positions = self.get_lane_positions()

        return pos_endstop, self.lane_spacing, lane_positions


EXTRUDER_TO_FIL_DRIVER = 0
FIL_DRIVER_TO_EXTRUDER = 1


class TradRackExtruderSyncManager:
    def __init__(self, printer, tr_toolhead, fil_driver_rail):
        self.printer = printer
        self.toolhead = None
        self.tr_toolhead = tr_toolhead
        self.fil_driver_rail = fil_driver_rail

        self.printer.register_event_handler(
            "klippy:connect", self.handle_connect
        )
        self.sync_state = None
        self._prev_sks = None
        self._prev_trapq = None
        self._prev_rotation_dists = None

    def handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")

    def _get_extruder_mcu_steppers(self):
        extruder = self.toolhead.get_extruder()
        if hasattr(extruder, "get_extruder_steppers"):
            steppers = []
            for extruder_stepper in extruder.get_extruder_steppers():
                steppers.append(extruder_stepper.stepper)
            return steppers
        else:
            return [extruder.extruder_stepper.stepper]

    def reset_fil_driver(self):
        self.tr_toolhead.get_last_move_time()
        pos = self.tr_toolhead.get_position()
        pos[1] = 0.0
        self.tr_toolhead.set_position(pos, homing_axes=(1,))
        if self.sync_state == EXTRUDER_TO_FIL_DRIVER:
            steppers = self._get_extruder_mcu_steppers()
            for stepper in steppers:
                stepper.set_position((0.0, 0.0, 0.0))

    def _sync(self, sync_type):
        self.unsync()
        self.toolhead.flush_step_generation()
        self.tr_toolhead.flush_step_generation()

        ffi_main, ffi_lib = chelper.get_ffi()
        if sync_type == EXTRUDER_TO_FIL_DRIVER:
            steppers = self._get_extruder_mcu_steppers()
            self._prev_trapq = steppers[0].get_trapq()
            external_trapq = self.tr_toolhead.get_trapq()
            stepper_alloc = ffi_lib.cartesian_stepper_alloc(b"y")
            self.reset_fil_driver()
            new_pos = [0.0, 0.0, 0.0]
        elif sync_type == FIL_DRIVER_TO_EXTRUDER:
            steppers = self.fil_driver_rail.get_steppers()
            self._prev_trapq = self.tr_toolhead.get_trapq()
            extruder = self.toolhead.get_extruder()
            external_trapq = extruder.get_trapq()
            stepper_alloc = ffi_lib.extruder_stepper_alloc()
            new_pos = extruder.last_position
            if not isinstance(new_pos, list):
                new_pos = [new_pos, 0.0, 0.0]
        else:
            raise Exception("Invalid sync_type: %d" % sync_type)

        self._prev_sks = []
        self._prev_rotation_dists = []
        for stepper in steppers:
            stepper_kinematics = ffi_main.gc(stepper_alloc, ffi_lib.free)
            self._prev_rotation_dists.append(stepper.get_rotation_distance()[0])
            self._prev_sks.append(
                stepper.set_stepper_kinematics(stepper_kinematics)
            )
            stepper.set_trapq(external_trapq)
            stepper.set_position(new_pos)
        self.sync_state = sync_type

    def sync_extruder_to_fil_driver(self):
        self._sync(EXTRUDER_TO_FIL_DRIVER)

    def sync_fil_driver_to_extruder(self):
        self._sync(FIL_DRIVER_TO_EXTRUDER)
        self.printer.send_event("trad_rack:synced_to_extruder")

    def unsync(self):
        if self.sync_state is None:
            return

        self.toolhead.flush_step_generation()
        self.tr_toolhead.flush_step_generation()

        if self.sync_state == EXTRUDER_TO_FIL_DRIVER:
            steppers = self._get_extruder_mcu_steppers()
        elif self.sync_state == FIL_DRIVER_TO_EXTRUDER:
            self.printer.send_event("trad_rack:unsyncing_from_extruder")
            steppers = self.fil_driver_rail.get_steppers()
        else:
            raise Exception("Invalid sync_state: %d" % self.sync_state)

        for i in range(len(steppers)):
            stepper = steppers[i]
            stepper.set_trapq(self._prev_trapq)
            stepper.set_stepper_kinematics(self._prev_sks[i])
            stepper.set_rotation_distance(self._prev_rotation_dists[i])
        self.sync_state = None

    def is_extruder_synced(self):
        return self.sync_state == EXTRUDER_TO_FIL_DRIVER

    def is_fil_driver_synced(self):
        return self.sync_state == FIL_DRIVER_TO_EXTRUDER

    def set_fil_driver_multiplier(self, multiplier):
        if not self.is_fil_driver_synced():
            raise Exception(
                "Cannot set stepper multiplier when filament driver is not"
                " synced to extruder"
            )
        steppers = self.fil_driver_rail.get_steppers()
        for i in range(len(steppers)):
            steppers[i].set_rotation_distance(
                self._prev_rotation_dists[i] / multiplier
            )


class RunIfNoActivity:
    def __init__(self, toolhead, reactor, callback, delay):
        self.toolhead = toolhead
        self.initial_print_time = self.toolhead.get_last_move_time()
        self.callback = callback
        reactor.register_callback(
            self._run_if_no_activity, reactor.monotonic() + delay
        )

    def _run_if_no_activity(self, eventtime):
        print_time, _, lookahead_empty = self.toolhead.check_busy(eventtime)
        if lookahead_empty and print_time == self.initial_print_time:
            self.callback()


class MovingAverageFilter:
    def __init__(self, max_entries):
        self.max_entries = max_entries
        self.queue = deque()
        self.total = 0.0

    def update(self, value):
        if len(self.queue) >= self.max_entries:
            self.total -= self.queue.popleft()
        self.total += value
        self.queue.append(value)
        return self.total / len(self.queue)

    def reset(self):
        self.queue.clear()
        self.total = 0.0

    def get_entry_count(self):
        return len(self.queue)


class TradRackBowdenEncoder:
    """Counts the level changes of a filament motion encoder on the bowden
    (e.g. a BTT SFS V2, which changes level every 2.88 mm of filament). The
    pin may be shared with a [filament_motion_sensor] through
    [duplicate_pin_override]."""

    def __init__(self, config, pin):
        printer = config.get_printer()
        self.mm_per_edge = config.getfloat(
            "bowden_encoder_mm_per_edge", 2.88, above=0.0
        )
        self.edges = 0
        buttons = printer.load_object(config, "buttons")
        buttons.register_buttons([pin], self._edge)

    def _edge(self, eventtime, state):
        self.edges += 1

    def distance_since(self, mark):
        return (self.edges - mark) * self.mm_per_edge


class TradRackBelayWatch:
    """While the filament driver is synced to the extruder, Belay's sensor
    has to change state every so often (it switches the drive between its
    high and low multiplier). Calls callback(distance, state) once when it
    has kept the same state for more than max_distance mm of extrusion."""

    CHECK_INTERVAL = 0.25

    def __init__(self, printer, belay, max_distance, callback):
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.belay = belay
        self.max_distance = max_distance
        self.callback = callback
        self.timer = self.reactor.register_timer(self._check)
        self.state = None
        self.change_pos = 0.0
        self.reported = False

    def _extruder_pos(self, eventtime):
        toolhead = self.printer.lookup_object("toolhead")
        mcu = self.printer.lookup_object("mcu")
        print_time = mcu.estimated_print_time(eventtime)
        return toolhead.get_extruder().find_past_position(print_time)

    def start(self):
        self.state = self.belay.last_state
        self.change_pos = self._extruder_pos(self.reactor.monotonic())
        self.reported = False
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    def stop(self):
        self.reactor.update_timer(self.timer, self.reactor.NEVER)

    def update(self, eventtime):
        pos = self._extruder_pos(eventtime)
        state = self.belay.last_state
        if state != self.state:
            self.state = state
            self.change_pos = pos
            self.reported = False
        elif pos < self.change_pos:
            # retracts don't count
            self.change_pos = pos
        elif not self.reported and pos - self.change_pos > self.max_distance:
            self.reported = True
            self.callback(pos - self.change_pos, state)

    def _check(self, eventtime):
        self.update(eventtime)
        return eventtime + self.CHECK_INTERVAL


class TradRackLoadError(CommandError):
    pass


class SelectorNotHomedError(CommandError):
    pass


class TradRackRunoutSensor:
    def __init__(self, config, runout_callback, pin):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.runout_callback = runout_callback

        # disable config checks for duplicate pins
        pin_desc = pin
        if pin_desc.startswith("^") or pin_desc.startswith("~"):
            pin_desc = pin_desc[1:].strip()
        if pin_desc.startswith("!"):
            pin_desc = pin_desc[1:].strip()
        ppins = self.printer.lookup_object("pins")
        ppins.allow_multi_use_pin(pin_desc)

        # register button
        buttons = config.get_printer().load_object(config, "buttons")
        buttons.register_buttons([pin], self.sensor_callback)

        self.active = False
        self.filament_present = False

    def sensor_callback(self, eventtime, state):
        self.filament_present = bool(state)
        if self.active and not state:
            idle_timeout = self.printer.lookup_object("idle_timeout")
            if idle_timeout.get_status(eventtime)["state"] == "Printing":
                self.active = False
                self.reactor.register_callback(self.runout_callback)

    def set_active(self, active):
        self.active = active


def load_config(config):
    return TradRack(config)
