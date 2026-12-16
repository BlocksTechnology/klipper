###############################
# Example configuration
#
# [bed_custom_bound]
# custom_boundary_x: 0.0, 500.0
# custom_boundary_y: 0.0, 500.0
# travel_speed: 50.0
# park_xy: 0., 500
###############################


def _parse_bool(value):
    # gcode parameters arrive as strings and bool("False") is True,
    # so read the word itself
    text = str(value).strip().lower()
    if text in ("1", "true", "yes", "on"):
        return True
    if text in ("0", "false", "no", "off"):
        return False
    raise ValueError(value)


class BedCustomBound:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.register_event_handler("klippy:ready", self.handle_ready)
        self.debug = config.getint("debug", default=0)
        self.custom_boundary_x = None
        if config.getfloatlist("custom_boundary_x", None, count=2) is not None:
            self.custom_boundary_x = config.getfloatlist(
                "custom_boundary_x", count=2
            )
        self.custom_boundary_y = None
        if config.getfloatlist("custom_boundary_y", None, count=2) is not None:
            self.custom_boundary_y = config.getfloatlist(
                "custom_boundary_y", count=2
            )
        self.park = None
        if config.getfloatlist("park_xy", None, count=2) is not None:
            self.park = config.getfloatlist("park_xy", count=2)

        self.travel_speed = config.getfloat(
            "travel_speed", 100.0, above=1.0, minval=1.0, maxval=300.0
        )
        self.default_limits = [None, None]
        self.gcode.register_command(
            "SET_CUSTOM_BOUNDARY",
            self.cmd_SET_CUSTOM_BOUNDARY,
            "Sets a custom boundary for the bed",
        )
        self.gcode.register_command(
            "RESTORE_DEFAULT_BOUNDARY",
            self.cmd_RESTORE_DEFAULT_BOUNDARY,
            "Restores the axis boundaries to the ones found when homing.",
        )

        self.current_boundary: str = "default"

    def handle_ready(self):
        self.toolhead = self.printer.lookup_object("toolhead")

    def cmd_SET_CUSTOM_BOUNDARY(self, gcmd):
        if not self.toolhead:
            return
        if not self.custom_boundary_x or not self.custom_boundary_y:
            return
        move_to_custom_pos = gcmd.get(
            "MOVE_TO_PARK", False, parser=_parse_bool
        )
        self.set_custom_boundary()

        if move_to_custom_pos and self.park:
            self.toolhead.manual_move(
                [float(self.park[0]), float(self.park[1])],
                self.travel_speed,
            )

    def cmd_RESTORE_DEFAULT_BOUNDARY(self, gcmd):
        self.restore_default_boundary()

    def restore_default_boundary(self, eventtime=None):
        if not self.toolhead:
            return
        if self.debug:
            self.gcode.respond_info(
                f"[CUSTOM BED BOUNDARY] Restoring printer boundary limits"
            )
        kin = self.toolhead.get_kinematics()
        if not self._xy_homed(kin):
            return
        for axis in (0, 1):
            default = self.default_limits[axis]
            if default and kin.limits[axis] == self._custom_limits()[axis]:
                kin.limits[axis] = default
        self.current_boundary = "default"

    def set_custom_boundary(self, eventtime=None):
        if not self.toolhead:
            return
        if not self.custom_boundary_x or not self.custom_boundary_y:
            return
        if self.debug:
            self.gcode.respond_info(
                "[CUSTOM BED BOUNDARY] Setting specified custom boundary"
            )
        kin = self.toolhead.get_kinematics()
        if not self._xy_homed(kin):
            self.gcode.respond_info(
                "[CUSTOM BED BOUNDARY] X/Y not homed, custom boundary not set"
            )
            return
        for axis, custom in enumerate(self._custom_limits()):
            if kin.limits[axis] != custom:
                self.default_limits[axis] = kin.limits[axis]
            kin.limits[axis] = custom
        self.current_boundary = "custom"

    def _xy_homed(self, kin):
        return all(low <= high for low, high in kin.limits[:2])

    def _custom_limits(self):
        return [
            (float(r[0]), float(r[1]))
            for r in (self.custom_boundary_x, self.custom_boundary_y)
        ]

    def move_to_park(self):
        if self.park:
            self.toolhead.manual_move(
                [self.park[0], self.park[1]], self.travel_speed
            )

    def check_boundary_limits(self, position: tuple[float, float]):
        """Checks if a position is within the current kinematic limits."""
        if not self.toolhead or not position:
            return {"x": True, "y": True}
        kin = self.toolhead.get_kinematics()
        _limits = {
            "x": kin.limits[0][0] <= position[0] <= kin.limits[0][1],
            "y": kin.limits[1][0] <= position[1] <= kin.limits[1][1],
        }
        return _limits

    def get_status(self, eventtime=None):
        """Get the status of the current boundary"""
        return {"status": self.current_boundary}


def load_config(config):
    return BedCustomBound(config)
