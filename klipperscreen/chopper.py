"""KlipperScreen panel for chopper-autotune. Tune the motors, review the results,
save them if wanted, and play the audible before/after show from the touchscreen.

Buttons send the CHOPPER_* macros over the Klippy websocket; those macros launch the tool
detached, so the screen stays responsive. Progress comes back on display_status.message
(the tool's M117) and is shown live under the buttons; when idle the same area shows each
motor's default vs currently-saved registers.
"""
import fcntl
import hashlib
import json
import os
import re

import gi

gi.require_version("Gtk", "3.0")
from gi.repository import GLib, Gtk, Pango
from ks_includes.screen_panel import ScreenPanel

REGISTERS = ("driver_tbl", "driver_toff", "driver_hstrt", "driver_hend")
DRIVERS = ("tmc2209", "tmc2208", "tmc2240", "tmc5160", "tmc2130", "tmc2660")
# Klipper's stock chopper per driver (klippy/extras/tmcXXXX.py) — the "before" the show
# compares against; the TPFD drivers carry a fifth register
DEFAULTS = {
    "tmc2209": (2, 3, 5, 0), "tmc2208": (2, 3, 5, 0),
    "tmc2240": (2, 3, 5, 2, 4), "tmc5160": (2, 3, 5, 2, 4),
    "tmc2130": (1, 4, 0, 7), "tmc2660": (2, 4, 3, 3),
}
STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/state.json")
REVIEW = os.path.expanduser("~/printer_data/config/chopper-autotune/review.json")
VERIFY_PLAN = os.path.expanduser("~/printer_data/config/chopper-autotune/verify-plan.json")
# Verify must preview without moving. Map must not lose MOTOR=B and default to A.
MACRO_PARAMS = r'''PARAMS="{% for key in params %}{key}='{params[key]|replace('\\', '\\\\')|replace("'", "'\\''")|replace('"', '\\"')}' {% endfor %}"'''
RESTORE_PREVIEW = os.path.expanduser("~/printer_data/config/chopper-autotune/restore-preview.json")
RESTORE_CURRENT = "CHOPPER_RESTORE CURRENT=1"
CURRENT_READY = "Restore current ready"
CURRENT_ALREADY_BACK = "Current already back"
UNDO_ALL = "CHOPPER_RESTORE ALL=1"
UNDO_READY = "Undo all ready"
BELTS_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/belts.json")
ENVELOPE_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/envelope.json")
MAP_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/map.json")
CURRENT_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/current.json")


def positive(value, maximum):
    return type(value) in (float, int) and 0 < value <= maximum


class Panel(ScreenPanel):

    @property
    def printer(self):
        """Always the CURRENT printer object: the panel is cached across Klipper
        restarts, and KlipperScreen may rebuild its
        printer state on reconnect — the constructor-captured reference then shows the
        pre-restart config (measured: a Restore left the old registers on screen until
        KlipperScreen itself was restarted)."""
        return getattr(self._screen, "printer", None) or self._printer

    def is_generic_cartesian(self):
        printer = self.printer.get_config_section("printer") or {}
        return str(printer.get("kinematics") or "").strip() == "generic_cartesian"

    def _generic_xy_steppers(self):
        """Discover X/Y [stepper <name>] sections on generic_cartesian when KlipperScreen's
        Printer.get_config_section_list is available, excluding Z-axis steppers."""
        get_list = getattr(self.printer, "get_config_section_list", None)
        if not callable(get_list):
            return []
        try:
            all_sections = list(get_list())
        except Exception:
            return []
        xy_carriages = set()
        primary_axes = {}
        for sec in all_sections:
            if not isinstance(sec, str):
                continue
            parts = sec.split()
            if len(parts) != 2:
                continue
            kind, cname = parts
            if kind == "carriage":
                opts = self.printer.get_config_section(sec) or {}
                ax = str(opts.get("axis") or cname).strip().lower()
                primary_axes[cname] = ax
                if ax in ("x", "y"):
                    xy_carriages.add(cname)
        for sec in all_sections:
            if not isinstance(sec, str):
                continue
            parts = sec.split()
            if len(parts) != 2:
                continue
            kind, cname = parts
            if kind in ("dual_carriage", "extra_carriage"):
                opts = self.printer.get_config_section(sec) or {}
                ref = str(opts.get("primary_carriage") or "").strip()
                ax = primary_axes.get(ref) or str(opts.get("axis") or "").strip().lower()
                if ax in ("x", "y"):
                    xy_carriages.add(cname)
        found = []
        for sec in all_sections:
            if not isinstance(sec, str) or not sec.startswith("stepper "):
                continue
            parts = sec.split()
            if len(parts) != 2:
                continue
            opts = self.printer.get_config_section(sec) or {}
            raw_expr = str(opts.get("carriages") or "").strip()
            if not raw_expr:
                continue
            terms = [
                t.split("*", 1)[0].strip()
                for t in re.split(r"[+-]", raw_expr)
                if t.strip()
            ]
            if terms and all(t in xy_carriages for t in terms):
                found.append((sec, parts[1]))
        return found

    def homing_refusal(self):
        """Current and Envelope compare step counts at both physical switches."""
        section = self.printer.get_config_section
        for name in ("homing_override", "gcode_macro G28", "gcode_macro g28", "ratos_homing", "dual_carriage"):
            if isinstance(section(name), dict):  # An empty section can also override homing.
                return _("Cannot verify repeatable X/Y homing with [%s].") % name
        xy_steppers = {"stepper_x", "stepper_y"}
        for root in ("stepper_x", "stepper_y"):
            for index in range(1, 99):
                twin = f"{root}{index}"
                if not isinstance(section(twin), dict):
                    break
                xy_steppers.add(twin)
        get_list = getattr(self.printer, "get_config_section_list", None)
        if callable(get_list):
            try:
                for sec in get_list():
                    if not isinstance(sec, str):
                        continue
                    parts = sec.split()
                    if (len(parts) == 2 and parts[0].lower() == "endstop_phase"
                            and parts[1].lower() in xy_steppers):
                        return _("Cannot verify repeatable X/Y homing with [%s].") % sec
            except Exception:
                pass
        for stepper in sorted(xy_steppers):
            sec = f"endstop_phase {stepper}"
            if isinstance(section(sec), dict):
                return _("Cannot verify repeatable X/Y homing with [%s].") % sec
        if (section("beacon") or {}).get("home_xy_position") is not None:
            return _("Cannot verify repeatable X/Y homing with [beacon] home_xy_position.")
        kinematics = (section("printer") or {}).get("kinematics")
        if kinematics and kinematics not in ("corexy", "hbot", "limited_corexy", "cartesian", "limited_cartesian"):
            return _("Cannot verify X/Y position on %s.") % kinematics
        for stepper in ("stepper_x", "stepper_y"):
            pin = (section(stepper) or {}).get("endstop_pin", "")
            if "virtual_endstop" in str(pin).lower():
                return _("This printer uses sensorless homing (StallGuard).")
        return None

    def two_motors(self, *steppers):
        """A second motor on the axis of any of these (stepper_x1 next to stepper_x):
        Klipper steps such an axis whole, and the tools that drive one motor refuse it
        (#129)."""
        return any(self.printer.get_config_section(stepper + "1") for stepper in steppers)

    def autotune_steppers(self, *roots):
        managed = []
        for root in roots:
            if self.autotune(root):
                managed.append(root)
            if root in ("stepper_x", "stepper_y"):
                for index in range(1, 99):
                    name = f"{root}{index}"
                    has_step = bool(self.printer.get_config_section(name))
                    has_auto = self.autotune(name)
                    has_tmc = bool(self.tmc_section(name)[0])
                    if has_auto:
                        managed.append(name)
                    if not (has_step or has_auto or has_tmc):
                        break
        return managed

    def unavailable(self):
        """The buttons whose command would refuse to run here before anything moves, each
        with what a tap says instead."""
        blocked = {}
        if self.is_generic_cartesian():
            blocked["CHOPPER_TUNE MOTOR=AB"] = _(
                "This printer uses generic_cartesian kinematics. Run CHOPPER_TUNE DRY_RUN=1 "
                "or CHOPPER_STATUS in the console to inspect carriages, then tune with "
                "CHOPPER_TUNE CARRIAGE=<name> (plus CHIP=<sensor> on multi-carriage axes)."
            )
            blocked["CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2"] = _(
                "This printer uses generic_cartesian kinematics. Play the before/after "
                "comparison from the console with CHOPPER_DEMO CARRIAGE=<name>."
            )
            for cmd in ("CHOPPER_BELTS", "CHOPPER_BELTS SHOW=A", "CHOPPER_BELTS SHOW=B"):
                blocked[cmd] = _(
                    "Belts is for classic A/B gantry motors and is not supported on "
                    "generic_cartesian."
                )
        reason = self.homing_refusal()
        if reason:
            need = _("%s needs physical X and Y endstops for repeatable homing.")
            advice = " " + reason + " " + _("Skip Current. One Tune is enough.")
            blocked["CHOPPER_CURRENT"] = need % _("Current") + advice
            blocked["CHOPPER_ENVELOPE"] = need % _("Envelope") + advice
        elif self.two_motors("stepper_x", "stepper_y"):
            blocked["CHOPPER_CURRENT"] = _("Current does not work yet on an axis with two motors "
                                           "(chopper-autotune issue #129 on GitHub). "
                                           "Skip Current. One Tune is enough.")
        managed_xy = self.autotune_steppers("stepper_x", "stepper_y")
        if managed_xy:
            sections = ", ".join(f"[autotune_tmc {name}]" for name in managed_xy)
            managed_a = self.autotune_steppers("stepper_x")
            managed_b = self.autotune_steppers("stepper_y")
            single = ""
            if not managed_a and self.tmc_section("stepper_x")[0]:
                single = " " + _(
                    "To tune only motor A, preview first with CHOPPER_TUNE MOTOR=A DRY_RUN=1 "
                    "in the console; without DRY_RUN=1, Tune homes and moves immediately "
                    "(clear the bed and stay with the printer)."
                )
            elif not managed_b and self.tmc_section("stepper_y")[0]:
                single = " " + _(
                    "To tune only motor B, preview first with CHOPPER_TUNE MOTOR=B DRY_RUN=1 "
                    "in the console; without DRY_RUN=1, Tune homes and moves immediately "
                    "(clear the bed and stay with the printer)."
                )
            blocked["CHOPPER_TUNE MOTOR=AB"] = (
                _("klipper_tmc_autotune (%s) overwrites saved registers at every Klipper start. "
                  "Run CHOPPER_STATUS in the console for the [tmc…] lines to copy before removing "
                  "[autotune_tmc …] and running RESTART (re-tune sensorless StallGuard homing first "
                  "if used).") % sections
                + single
                + " " + _(
                    "To preview an unsaved measurement, run CHOPPER_TUNE ALLOW_AUTOTUNE=1 "
                    "DRY_RUN=1 in the console; without DRY_RUN=1, Tune homes and moves immediately "
                    "(clear the bed and stay with the printer)."
                )
            )
        if self.autotune("extruder"):
            blocked["CHOPPER_EXTRUDER"] = _(
                "klipper_tmc_autotune ([autotune_tmc extruder]) overwrites saved registers at every "
                "Klipper start. Run CHOPPER_STATUS in the console for any [tmc… extruder] lines to "
                "copy before removing [autotune_tmc extruder] and running RESTART. To preview an "
                "unsaved measurement, run CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1 in the "
                "console; without DRY_RUN=1, Extruder immediately heats the hotend (200°C by "
                "default; check filament suitability) and moves loaded filament (stay and check "
                "the heater turns off)."
            )
        return blocked

    def explain_unavailable(self, widget, reason):
        self.status.set_markup("<span size='large'>" + GLib.markup_escape_text(reason) + "</span>")

    def _close_restore_menu(self):
        menu = getattr(self, "restore_menu", None)
        if menu is not None and menu.get_visible():
            menu.hide()
            self.advanced_button.show()
            self.grid.show()

    def activate(self):
        """Called whenever the panel is (re)shown — recompute the marks and the idle
        table from the live config, not from whatever was true when it was built."""
        self.verify_request = self.undo_request = None
        if self.results_open:
            self.hide_results()
        self._close_restore_menu()
        self.refresh_operation(force=True)
        if self.refresh_timer is None:
            self.refresh_timer = GLib.timeout_add_seconds(1, self.refresh_operation)
        self.show_status(self.printer.get_stat("display_status", "message"))

    def deactivate(self):
        if self.refresh_timer is not None:
            GLib.source_remove(self.refresh_timer)
            self.refresh_timer = None

    @staticmethod
    def job_running():
        # A crash can leave the marker. Only a live process holds the directory lock.
        directory = os.path.dirname(REVIEW)
        if not os.path.isfile(os.path.join(directory, ".running")):
            return False
        try:
            fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
            finally:
                os.close(fd)
        except OSError:
            return True
        return False

    def refuse_busy(self):
        if not self.job_running():
            return False
        self.show_status(_("A Chopper command is running. Wait for it to finish."))
        return True

    def refresh_operation(self, force=False):
        busy = self.job_running()
        if force or busy != self.busy:
            self.busy = busy
            for button in self.start_buttons:
                button.set_sensitive(not busy)
            if not busy:
                force = True
        if busy:
            return True
        stamps = tuple(self.preview_stamp(path) for path in
                       (REVIEW, STATE, BELTS_STATE, ENVELOPE_STATE, MAP_STATE, CURRENT_STATE,
                        os.path.join(os.path.dirname(REVIEW), "extruder.json"),
                        os.path.join(os.path.dirname(REVIEW), "restored.json")))
        if self.verify_request and self.show_verify():
            return True
        if force or stamps != self.stamps:
            self.stamps = stamps
            self.mark_done_steps()
            if self.map_menu.get_visible():
                self.label_maps()
            if self.results_open and not self.undo:
                if self.review and self.load_review(REVIEW) != self.review:
                    self.show_status(_("Result changed. Reopen Results to review it."))
                else:
                    self.show_results()
        return True

    def __init__(self, screen, title):
        super().__init__(screen, title or _("Chopper Autotune"))

        # the chopper is a property of the motor: A = stepper_x, B = stepper_y on any
        # kinematics (on CoreXY those two steppers literally are motors A and B);
        # the extruder's TMC section is "tmcXXXX extruder", so the same lookup works
        self.motors = (("stepper_x", "A"), ("stepper_y", "B"), ("extruder", "E"))

        tune_prompt = _("Tune A and B without saving? Clear the bed and stay with the printer. "
                        "The printer will home and move. When Tune finishes, open Results "
                        "to verify, save or keep your settings.")
        actions = [
            ("fine-tune", _("Tune"), "color2", "CHOPPER_TUNE MOTOR=AB", tune_prompt),
            ("resume", _("Show"), "color3", "CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2",
             _("Play the driver defaults against the tuned registers on both motors so you can hear the difference?")),
        ]
        advanced = [
            ("move", _("Belts"), "color1", "CHOPPER_BELTS",
             _("Measure the vibration peaks of the belts? Follow the display and pluck the longest "
               "free span of each belt when prompted. The peaks may be different harmonics.")),
            ("settings", _("Current"), "color3", "CHOPPER_CURRENT",
             _("Estimate run current without saving? Clear the bed and stay with the printer. "
               "This test runs in free air at 100–200 mm/s belt speed. It does not test nozzle "
               "contact or higher speeds. Open Results to save or keep your settings.")),
            ("extrude", _("Extruder"), "color4", "CHOPPER_EXTRUDER",
             _("Tune the extruder without saving? The hotend heats to 200°C and the extruder "
               "moves loaded filament back and forth for about 10 minutes. Cancel if 200°C is "
               "unsuitable for your filament or hotend. Stay and check the heater turns off. "
               "Open Results to save or keep your settings.")),
            ("increase", _("Envelope"), "color1", "CHOPPER_ENVELOPE",
             _("Optional check — verify the speed/acceleration headroom: worst-case stress with the endstop referee, ~7 minutes. Finish the plan with Klipper's Input Shaper panel.")),
            ("move", _("Motor A"), "color4", "CHOPPER_BELTS SHOW=A",
             _("Jog motor A (stepper_x) briefly so you can see which motor and belt it is, then release the motors?")),
            ("move", _("Motor B"), "color1", "CHOPPER_BELTS SHOW=B",
             _("Jog motor B (stepper_y) briefly so you can see which motor and belt it is, then release the motors?")),
            ("move", _("Map"), "color2", "CHOPPER_MAP", None),
        ]

        self.grid = Gtk.Grid(column_homogeneous=True, row_homogeneous=True, vexpand=False)
        self.advanced_menu = Gtk.Grid(column_homogeneous=True, row_homogeneous=True,
                                      vexpand=False, no_show_all=True)
        self.buttons = {}
        self.commands = {}
        for grid, entries in ((self.grid, actions), (self.advanced_menu, advanced)):
            for index, (icon, label, style, command, confirm) in enumerate(entries):
                button = self._gtk.Button(icon, label, style)
                if command == "CHOPPER_MAP":
                    button.connect("clicked", self.show_maps)
                else:
                    button.connect("clicked", self.run, command, confirm)
                self.buttons[label] = button
                self.commands[label] = command
                grid.attach(button, index % 4, index // 4, 1, 1)
        self.map_menu = Gtk.Grid(column_homogeneous=True, vexpand=False, no_show_all=True)
        self.map_buttons = {}
        for column, motor in enumerate("AB"):
            button = self._gtk.Button("move", _("Map %s") % motor, "color2")
            button.connect("clicked", self.pick_map, motor)
            self.map_menu.attach(button, column, 0, 1, 1)
            self.map_buttons[motor] = button
        # local buttons (no printer action): Results shows everything measured so far
        restore = self._gtk.Button("refresh", _("Restore"), "color2")
        restore.connect("clicked", self.show_restore)
        self.grid.attach(restore, 3, 0, 1, 1)
        results = self._gtk.Button("info", _("Results"), "color1")
        results.connect("clicked", self.show_results)
        self.grid.attach(results, 2, 0, 1, 1)
        self.footer = Gtk.Grid(column_homogeneous=True, vexpand=False)
        self.advanced_button = self._gtk.Button("settings", _("Advanced"), "color1")
        self.advanced_button.connect("clicked", self.toggle_advanced)
        self.footer.attach(self.advanced_button, 0, 0, 1, 1)
        stop = self._gtk.Button("stop", _("Stop"), "color4")
        stop.connect("clicked", self.stop)
        # listed for the replaced-macro mark only: their taps open a menu / stop
        self.buttons[_("Restore")], self.commands[_("Restore")] = restore, "CHOPPER_RESTORE"
        self.buttons[_("Stop")], self.commands[_("Stop")] = stop, "CHOPPER_STOP"
        self.footer.attach(stop, 1, 0, 1, 1)

        self.results_open = False
        self.review = None
        self.undo_request = None
        self.verify_request = None
        self.review_menu = Gtk.Grid(column_homogeneous=True, vexpand=False, no_show_all=True)
        self.verify_buttons = {}
        for column, motor in enumerate("AB"):
            button = self._gtk.Button("info", _("Verify %s") % motor, "color2")
            button.connect("clicked", self.preview_verify, motor)
            self.review_menu.attach(button, column, 0, 1, 1)
            self.verify_buttons[motor] = button
        self.save_button = self._gtk.Button("complete", _("Save"), "color3")
        self.save_button.connect("clicked", self.save_review)
        self.review_menu.attach(self.save_button, 2, 0, 1, 1)
        keep = self._gtk.Button("back", _("Keep settings"), "color1")
        keep.connect("clicked", self.close_results)
        self.review_menu.attach(keep, 3, 0, 1, 1)

        # the Restore chooser: swapped in instead of the buttons, like Results
        self.restore_menu = Gtk.Grid(column_homogeneous=True, row_homogeneous=True,
                                     vexpand=False, no_show_all=True)
        restore_actions = []
        for column, (icon, label, style, command, confirm) in enumerate((
                ("refresh", _("Klipper defaults"), "color1", "CHOPPER_RESTORE DEFAULTS=1",
                 _("Write each driver's stock chopper registers into every tuned motor and restart Klipper? run_current stays as saved.")),
                ("complete", _("Backup"), "color3", "CHOPPER_RESTORE BACKUP=1",
                 _("Undo the last save and restart Klipper? Only the registers and currents from that save change. If you edited those values or the record is missing or damaged, Backup stops. Check the console before confirming any further changes.")),
                ("settings", _("Restore current"), "color3", RESTORE_CURRENT, None),
                ("refresh", _("Undo all"), "color2", UNDO_ALL, None),
                ("stop", _("Cancel"), "color4", None, None))):
            button = self._gtk.Button(icon, label, style)
            button.connect("clicked", self.pick_restore, command, confirm)
            if command:
                restore_actions.append(button)
            button.set_no_show_all(False)
            self.restore_menu.attach(button, column % 3, column // 3, 1, 1)

        self.status = Gtk.Label(hexpand=True, vexpand=True, halign=Gtk.Align.CENTER,
                                valign=Gtk.Align.CENTER, wrap=True,
                                wrap_mode=Pango.WrapMode.WORD_CHAR)
        # the full-screen results close on TAP only — a scroll gesture also ends in a
        # button-release, so the press position is remembered and a real drag is let be
        tappable = Gtk.EventBox()
        tappable.connect("button-press-event", self.remember_press)
        tappable.connect("button-release-event", self.close_results)
        tappable.add(self.status)

        # Scroll from anywhere on the page, keeping Stop within reach on every menu.
        page = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        page.add(self.grid)
        page.add(self.advanced_menu)
        page.add(self.map_menu)
        page.add(self.restore_menu)
        page.add(self.review_menu)
        page.pack_start(tappable, True, True, 0)
        scroll = Gtk.ScrolledWindow(vexpand=True)
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroll.set_overlay_scrolling(False)         # touch overlay hides the bar: keep the
                                                    # overflow visible as an affordance
        scroll.add(page)

        frame = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        frame.pack_start(scroll, True, True, 0)
        frame.add(self.footer)
        self.content.add(frame)
        self.content.show_all()

        self.refresh_timer = None
        self.busy = False
        self.stamps = ()
        self.start_buttons = [button for button in self.buttons.values() if button is not stop]
        self.start_buttons.extend([self.save_button, *self.verify_buttons.values()])
        self.start_buttons.extend(restore_actions)
        self.start_buttons.extend(self.map_buttons.values())
        self.refresh_operation(force=True)
        self.show_status(self.printer.get_stat("display_status", "message"))

    def replaced(self, command):
        """A config file read after ours that defines this macro or shell command name
        again replaces ours without a word (Klipper keeps the last definition), and the
        button would run another tool (#132). Each of our macros calls CMD=<its own
        name>, and each such command runs a script of ours."""
        name = command.split()[0]
        macro = self.printer.get_config_section("gcode_macro " + name) or {}
        shell = self.printer.get_config_section("gcode_shell_command " + name.lower()) or {}
        if name in ("CHOPPER_VERIFY", "CHOPPER_MAP"):
            expected = f"RUN_SHELL_COMMAND CMD={name.lower()} {MACRO_PARAMS}"
            script = name.partition("_")[2].lower()
            return (macro.get("gcode", "").strip() != expected
                    or shell.get("command", "").strip() != f"~/chopper-autotune/{script}.sh")
        if "gcode" not in macro:
            return False                            # Klipper answers an unknown name itself
        return ("CMD=" + name.lower() not in macro["gcode"]
                or "chopper-autotune/" not in shell.get("command", ""))

    def refuse_replaced(self, command):
        if not self.replaced(command):
            return False
        name = command.split()[0]
        if name == "CHOPPER_MAP":
            self.explain_unavailable(None, _("Map needs the original CHOPPER_MAP macro and map.sh "
                                             "to run the motor you selected. Nothing sent."))
            return True
        if name == "CHOPPER_VERIFY":
            self.explain_unavailable(None, _("Verify needs the original CHOPPER_VERIFY macro "
                                             "and verify.sh to preview without moving. Nothing sent."))
            return True
        self.status.set_markup("<span size='large'>" + GLib.markup_escape_text(_(
            "%s here runs another tool: a config file read after "
            "chopper_autotune.cfg defines the same name, and Klipper keeps the last "
            "one. Nothing was sent. Keep one of the two tools: see 'Macro name "
            "conflicts' in docs/SETUP.md."
        ) % name) + "</span>")
        return True

    def map_refusal(self, motor=None):
        if self.is_generic_cartesian():
            return _(
                "Map is not supported on generic_cartesian. Use CHOPPER_FIND_SPEED "
                "CARRIAGE=<name> in the console to scan resonance speeds."
            )
        if motor is None:
            if self.two_motors("stepper_x") and self.two_motors("stepper_y"):
                return _("Both axes have multiple motors. Map needs a single motor on the selected axis.")
            return None
        stepper = "stepper_x" if motor == "A" else "stepper_y"
        printer = self.printer.get_config_section("printer") or {}
        if str(printer.get("kinematics", "")).endswith("corexz"):
            return _("Map cannot run on CoreXZ because moving one motor can also move Z.")
        if self.two_motors(stepper):
            return _("Map needs one motor on this axis. %s and %s1 drive it together.") % (stepper, stepper)
        if not self.tmc_section(stepper)[0]:
            return _("Map needs a supported TMC driver on %s.") % stepper

    def show_maps(self, widget):
        if self.refuse_replaced("CHOPPER_MAP") or self.refuse_busy():
            return
        reason = self.map_refusal()
        if reason:
            self.explain_unavailable(widget, reason)
            return
        self.advanced_menu.hide()
        self.map_menu.show()
        self.label_maps()
        self.show_status(_("Choose one motor to map."))

    def label_maps(self):
        complete, _earlier = self.map_results()
        for motor, button in self.map_buttons.items():
            label = _("Map %s") % motor
            if self.map_refusal(motor):
                label += " ✗"
            elif motor in complete:
                label = "✓ " + label
            self.relabel(button, label)
            button.show_all()

    def pick_map(self, widget, motor):
        reason = self.map_refusal(motor)
        if reason:
            self.explain_unavailable(widget, reason)
            return
        self.leave_advanced()
        self.run(widget, "CHOPPER_MAP MOTOR=" + motor,
                 _("Map vibration by belt speed on motor %s? The printer will home and move "
                   "for about two minutes. Clear the bed and stay with the printer.") % motor)

    def leave_advanced(self):
        self.map_menu.hide()
        self.advanced_menu.hide()
        self.grid.show()
        self.relabel(self.advanced_button, _("Advanced"))

    def toggle_advanced(self, widget):
        self.verify_request = self.undo_request = None
        if self.advanced_menu.get_visible():
            self.leave_advanced()
        else:
            self.map_menu.hide()
            self.grid.hide()
            self.advanced_menu.show()
            for child in self.advanced_menu.get_children():
                child.show_all()
            self.relabel(widget, _("Back"))
        self.show_status(self.printer.get_stat("display_status", "message"))

    def run(self, widget, command, confirm):
        self.undo_request = None
        self.verify_request = None
        if self.refuse_replaced(command) or self.refuse_busy():
            return
        unavailable = self.unavailable()
        if command in unavailable:
            self.explain_unavailable(widget, unavailable[command])
            return
        if command == "CHOPPER_TUNE MOTOR=AB" and "CHOPPER_CURRENT" not in unavailable:
            confirm += " " + _("Repeat Tune if you save a change in Advanced → Current.")
        if self.advanced_menu.get_visible():
            self.toggle_advanced(self.advanced_button)
        self._screen._confirm_send_action(widget, confirm, "printer.gcode.script",
                                          {"script": command})

    def stop(self, widget):
        self.undo_request = None
        self.verify_request = None
        if self.refuse_replaced("CHOPPER_STOP"):
            return
        self._close_restore_menu()
        # no widget: Stop never waits busy for the answer, a second tap still goes out
        self._screen._send_action(None, "printer.gcode.script", {"script": "CHOPPER_STOP"})
        # the job undoes its changes before exiting (~10 s), so give immediate feedback
        # that the tap registered
        self.show_status(_("Stopping — the job undoes its changes before it exits…"))

    def process_update(self, action, data):
        # fire whenever the message field is in the update (progress-only updates omit it),
        # including a clear back to None/"" so the panel returns to the register table
        if action == "notify_status_update" and "message" in data.get("display_status", {}):
            message = data["display_status"]["message"]
            if message in (UNDO_READY, CURRENT_READY):
                self.show_undo()
                return
            if message and (message.startswith("FAIL ")
                            or message in ("Already restored", CURRENT_ALREADY_BACK)):
                self.undo_request = None
                self.verify_request = None
            self.show_status(message)
        elif action == "notify_gcode_response" and "ERROR: chopper-autotune" in data:
            # run.sh failures (not installed, start-up crash) print to the console only
            self.undo_request = None
            self.verify_request = None
            self.show_status("ERROR:" + data.split("ERROR:", 1)[1].split("\n")[0])
        elif action == "notify_gcode_response" and self.verify_request:
            if "To start, run CHOPPER_VERIFY" in data:
                self.show_verify()
            elif "Command {chopper_verify} timed out" in data:
                self.verify_request = None
                self.show_status(_("Verify preview timed out. Check the console."))
            elif "Command {chopper_verify} exited with status" in data:
                self.verify_request = None
                self.show_status(_("Verify preview failed. Check the console. For a single peak, "
                                   "add a second speed with SPEEDS= in CHOPPER_VERIFY."))
            elif "Command {chopper_verify} finished" in data:
                if not self.show_verify():
                    self.verify_request = None
                    self.show_status(_("No Verify plan. Check the console. For a single peak, "
                                       "add a second speed with SPEEDS= in CHOPPER_VERIFY."))
        elif action == "notify_gcode_response" and self.undo_request is not None:
            if ("restore FAILED:" in data
                    or "The series has already been restored" in data
                    or "already back to its previous value" in data):
                self.undo_request = None
                self.show_status(data)
            elif ("Command {chopper_restore} exited with status" in data
                  or "Command {chopper_restore} timed out" in data):
                self.undo_request = None
                self.show_status(_("Restore preview failed. Check the console before retrying."))
            elif UNDO_READY in data or CURRENT_READY in data:
                self.show_undo()

    def map_results(self):
        complete, earlier = {}, []
        data = self.load_json(MAP_STATE)
        for name in ("A", "B"):
            entry = data.get(name)
            if not isinstance(entry, dict):
                continue
            if not all(isinstance(entry.get(key), list) and all(positive(v, 9999) for v in entry[key])
                       for key in ("peaks", "dips")):
                continue
            # Even a complete map from an older version could swap peaks and dips.
            if entry.get("method") != "unsmoothed_median":
                earlier.append(name)
            elif entry.get("complete") is True and (entry.get("advice") is None
                                                    or isinstance(entry["advice"], str)):
                complete[name] = entry
        return complete, earlier

    def current_results(self):
        data = self.load_json(CURRENT_STATE)
        results = {}
        for name in ("A", "B"):
            row = data.get(name)
            if (isinstance(row, dict)
                    and positive(row.get("recommended"), 100)
                    and positive(row.get("threshold"), row["recommended"])):
                results[name] = row
        return results

    def belt_result(self):
        """Return the pluck completion mark and its text in Results."""
        peaks = self.load_json(BELTS_STATE)
        if not all(positive(peaks.get(motor), 10000) for motor in ("A", "B")):
            return False, ""
        if set(peaks) == {"A", "B"}:
            # Older versions sometimes halved the measured frequencies before saving.
            return False, _("Earlier belt estimates. Repeat Belts for measured peaks.")
        # A current pluck must lie inside belts.PLUCK_BAND. A frequency gap
        # relative to the mean of two positive frequencies is always below 200%.
        gap = peaks.get("gap_pct")
        if (not all(40 <= peaks[motor] <= 1000 for motor in ("A", "B"))
                or "harmonic_order" not in peaks or peaks["harmonic_order"] is not None
                or type(gap) not in (int, float) or not 0 <= gap < 200):
            return False, ""
        return True, _("Measured belt peaks: A %.0f / B %.0f Hz. Harmonic unknown.") % (
            peaks["A"], peaks["B"])

    def envelope_results(self):
        def ceiling(value):
            if not isinstance(value, str):
                return False
            match = re.fullmatch(r"<?([0-9]{1,6}(?:\.[0-9]+)?)k?\+?", value)
            return match and float(match[1]) > 0

        data = self.load_json(ENVELOPE_STATE)
        motors = {}
        for name in ("A", "B"):
            row = data.get(name)
            if isinstance(row, dict) and all(ceiling(row.get(field)) for field in ("speed", "accel")):
                motors[name] = row
        limits = data.get("recommend")
        if not motors or not isinstance(limits, dict):
            return motors, None
        untested = limits.get("untested", [])
        if not isinstance(untested, list) or not all(item in ("A", "B") for item in untested):
            return motors, None
        axes = limits.get("per_axis")
        if axes is not None and (not isinstance(axes, dict) or axes and not all(
                positive(axes.get("max_" + key), 1000000) for key in
                ("x_velocity", "x_accel", "y_velocity", "y_accel"))):
            return motors, None
        if (not positive(limits.get("max_velocity"), 9999)
                or not positive(limits.get("max_accel"), 1000000)
                or any(limits.get(key) is not None and not positive(limits[key], 1000000)
                       for key in ("print_accel", "print_accel_crisp"))
                or limits.get("approximate") not in (None, "AWD")):
            return motors, None
        return motors, limits

    def step_states(self):
        """A changed register is not evidence that a measurement finished."""
        state = self.load_state()
        return {
            _("Belts"): self.belt_result()[0],
            _("Tune"): all(self.completed_tune(axis, state) for axis in "xy"),
            _("Current"): bool(self.current_results()),
            _("Extruder"): self.completed_extruder(),
            _("Envelope"): bool(self.envelope_results()[0]),
            _("Map"): bool(self.map_results()[0]),
        }

    def measurement_matches(self, stepper, before):
        """The panel only sees the loaded config. Save checks the files again."""
        driver, section = self.tmc_section(stepper)
        if not driver or not isinstance(before, dict) or before.get("driver") != driver[3:]:
            return False
        managed = self.printer.get_config_section("autotune_tmc " + stepper)
        goal = str(managed.get("tuning_goal") or "auto").lower() if managed else None
        removed_2208 = (stepper == "extruder" and driver == "tmc2208" and goal is None
                        and isinstance(before.get("autotune"), str))
        if (before.get("autotune") != goal and not removed_2208) or (goal and stepper == "extruder"):
            return False
        motion = self.printer.get_config_section(stepper) or {}
        printer = self.printer.get_config_section("printer") or {}
        interpolate = str(section.get("interpolate", True)).lower()
        if interpolate not in ("true", "1", "on", "yes", "false", "0", "off", "no"):
            return False
        if before.get("interpolate") is not (interpolate in ("true", "1", "on", "yes")):
            return False
        if "kinematics" in before and before["kinematics"] != printer.get("kinematics"):
            return False
        if not positive(before.get("run_current"), 100) or not positive(before.get("microsteps"), 256):
            return False
        try:
            if (float(section["run_current"]) != before["run_current"]
                    or int(motion["microsteps"]) != before["microsteps"]):
                return False
            if driver == "tmc2240" and int(section.get("driver_slope_control", 0)) != before["slope_control"]:
                return False
            if "rotation_distance" in before and float(motion["rotation_distance"]) != before["rotation_distance"]:
                return False
            if ("stealthchop_threshold" in before
                    and float(section.get("stealthchop_threshold", 0)) != before["stealthchop_threshold"]):
                return False
        except (KeyError, ValueError, TypeError, OverflowError):
            return False
        if "registers" in before:
            fields = before["registers"]
            names = ("tbl", "toff", "hstrt", "hend", "tpfd")[:len(DEFAULTS[driver])]
            if not isinstance(fields, dict) or any(type(fields.get(key)) is not int for key in names):
                return False
            return self.config_registers(stepper) == "/".join(str(fields[key]) for key in names)
        return True

    def completed_tune(self, axis, state):
        row = state.get(axis)
        tune = row.get("tune") if isinstance(row, dict) else None
        return self.tune_matches(axis, tune)

    def tune_matches(self, axis, tune, pending=False):
        """A completed Tune stays marked after saving. A pending Tune still needs the old registers."""
        settings = tune.get("settings") if isinstance(tune, dict) else None
        if not isinstance(settings, dict) or not settings:
            return False
        # Klipper numbers extra drivers consecutively, starting with stepper_x1 or stepper_y1.
        stepper = "stepper_" + axis
        for index in range(len(settings)):
            name = stepper + (str(index) if index else "")
            values = settings.get(name)
            if not isinstance(values, dict):
                return False
            before = dict(values, driver=tune.get("driver"))
            if pending:
                before["registers"] = tune.get("registers")
            if not self.measurement_matches(name, before):
                return False
        return not self.printer.get_config_section(stepper + str(len(settings)))

    def completed_extruder(self):
        path = os.path.join(os.path.dirname(REVIEW), "extruder.json")
        stamp = self.preview_stamp(path)
        if not stamp:
            return False
        rollback = os.path.join(os.path.dirname(REVIEW), "restored.json")
        if os.path.exists(rollback):
            times = self.load_json(rollback)
            since = times.get("E", times.get("time"))
            if type(since) not in (int, float) or not 0 <= since < stamp[1] / 1e9:
                return False
        result = self.load_json(path)
        token = result.pop("id", None)
        before, fields = result.get("before"), result.get("fields")
        if (not isinstance(before, dict) or not isinstance(before.get("registers"), dict)
                or not isinstance(fields, dict) or result.get("driver") != before.get("driver")
                or token != self.code([[], [result]])):
            return False
        registers = {**before["registers"], **fields}
        return self.measurement_matches("extruder", dict(before, registers=registers))

    def changed_tune_motors(self, review):
        if "tune_settings" not in review:
            return ""  # Earlier Tune reviews lack a snapshot.
        snapshots = review["tune_settings"]
        axes = {"A": "x", "B": "y"}
        changed = ""
        for motor in review["motors"]:
            snapshot = snapshots.get(motor) if isinstance(snapshots, dict) else None
            if motor not in axes or not self.tune_matches(axes[motor], snapshot, pending=True):
                changed += motor
        return changed

    def pending_matches(self, review):
        if "kind" not in review:
            return not self.changed_tune_motors(review)
        settings = review.get("settings")
        if settings is None:
            return True  # Earlier results lack a settings snapshot.
        motors = {"A": "stepper_x", "B": "stepper_y", "E": "extruder"}
        return (isinstance(settings, dict) and set(review["motors"]) <= settings.keys()
                and all(motor in motors and self.measurement_matches(motors[motor], before)
                        for motor, before in settings.items()))

    @staticmethod
    def relabel(widget, text):
        """Set a button's text by finding its Label child: Gtk.Button.set_label would
        replace the icon+label box some KlipperScreen versions build inside."""
        if isinstance(widget, Gtk.Label):
            widget.set_text(text)
            return True
        if hasattr(widget, "get_children"):
            return any(Panel.relabel(child, text) for child in widget.get_children())
        return False

    def mark_done_steps(self):
        done = self.step_states()
        unavailable = self.unavailable()
        for label, button in self.buttons.items():
            command = self.commands[label]
            if self.replaced(command):
                self.relabel(button, "\u26a0 " + label)
            elif command in unavailable or (command == "CHOPPER_MAP" and self.map_refusal()):
                self.relabel(button, label + " \u2717")
            else:
                self.relabel(button, ("\u2713 " + label) if done.get(label) else label)

    def show_status(self, message):
        if message in (UNDO_READY, CURRENT_READY):  # Klipper keeps this message after the preview closes.
            message = None
        if self.results_open:
            if not (message and message.strip()):
                return                              # stay on the results page while idle
            self.hide_results()
        if message and message.strip():
            self.status.set_markup(f"<span size='large'>{GLib.markup_escape_text(message.strip())}</span>")
        else:
            self.status.set_markup(
                f"<span font_family='monospace' size='medium'>{GLib.markup_escape_text(self.register_table())}</span>")

    def show_restore(self, widget=None):
        """What exactly to roll back to is a real choice — swap the button grid for it."""
        self.verify_request = None
        if self.show_undo():  # Also works when the printer has no display or console response.
            return
        self.grid.hide()
        self.advanced_button.hide()
        self.restore_menu.show()
        for child in self.restore_menu.get_children():
            child.show()
        self.status.set_markup(
            "<span size='large'>" + GLib.markup_escape_text(_(
                "Choose Klipper defaults for stock registers with run_current unchanged. "
                "Backup undoes the last save. Restore current previews returning the latest "
                "saved run_current while keeping later registers. Undo all previews the "
                "settings from before the first save in this series.")) + "</span>")

    def pick_restore(self, widget, command, confirm):
        self.restore_menu.hide()
        self.advanced_button.show()
        self.grid.show()
        self.undo_request = None
        if command in (UNDO_ALL, RESTORE_CURRENT):
            if self.refuse_replaced(command) or self.refuse_busy():
                return
            mode = "current" if command == RESTORE_CURRENT else "all"
            self.undo_request = (self.preview_stamp(RESTORE_PREVIEW), mode)
            self.show_status(_("Preparing the preview. If it does not open, tap Restore again "
                               "or check the console."))
            self._screen._send_action(None, "printer.gcode.script", {"script": command})
            return
        self.show_status(self.printer.get_stat("display_status", "message"))
        if command:
            self.run(widget, command, confirm)

    @staticmethod
    def preview_stamp(path):
        # A new preview of the same settings can have the same identifier.
        try:
            stat = os.stat(path)
            return stat.st_ino, stat.st_mtime_ns
        except OSError:
            return ()

    def show_undo(self):
        if self.undo_request is None:
            return False
        previous_stamp, requested_mode = self.undo_request
        stamp = self.preview_stamp(RESTORE_PREVIEW)
        if not stamp or stamp == previous_stamp:
            return False
        self.undo_request = None
        self.restore_menu.hide()
        preview = self.load_review(RESTORE_PREVIEW)
        actual_mode = "current" if preview and preview.get("mode") == "current" else "all"
        if not preview or actual_mode != requested_mode:
            self.grid.show()
            self.advanced_button.show()
            action_name = _("Restore current") if requested_mode == "current" else _("Undo all")
            self.show_status(_("Cannot read the preview. Open Restore and try %s again.") % action_name)
        else:
            heading = (_("Restore current preview") if actual_mode == "current"
                       else _("Undo all preview"))
            text = heading + "\n" + "\n".join(preview["lines"])
            self.show_summary(text, preview, undo=True)
        return True

    def show_results(self, widget=None):
        """Show the last recommendation separately from the settings Klipper has loaded."""
        self.undo_request = None
        if self.show_verify():
            return
        self.verify_request = None
        review = self.load_review(REVIEW)
        text = self.results_text()
        changed = ""
        is_generic_tune_review = bool(review and "group_keys" in review and "kind" not in review)
        if review and is_generic_tune_review:
            group_keys = review["group_keys"]
            carriages_csv = ",".join(review["carriages"])
            text = (
                _("Last Tune") + "\n" + "\n".join(review["lines"])
                + "\n\n" + _("Loaded settings") + "\n" + text
            )
            lower = review.get("verify_lower", {})
            lower_lines = [
                _("Verify %s. Lower vibration at %s mm/s in both directions.") % (
                    gk, ", ".join(map(str, lower[gk]))
                )
                for gk in group_keys if gk in lower
            ]
            if lower_lines:
                text = "\n\n".join(lower_lines) + "\n\n" + text
            if review.get("verify_warnings"):
                text = self.verify_warnings(review) + "\n\n" + text
            verified = lower.keys() | review.get("verify_warnings", {}).keys()
            repeatability = review.get("verify_repeatability")
            advice_map = review.get("verify_advice")
            unfinished = review.get("verify_unfinished") or []
            if unfinished:
                advice = _(
                    "Verify has not finished for %s. If it stopped, check verify.log "
                    "before repeating CHOPPER_VERIFY."
                ) % ", ".join(unfinished)
                text = advice + "\n\n" + text
            else:
                if isinstance(advice_map, dict):
                    warnings_map = review.get("verify_warnings") or {}
                    for gk in group_keys:
                        if gk not in warnings_map:
                            continue
                        steps = advice_map.get(gk)
                        if (isinstance(steps, list) and steps
                                and all(isinstance(line, str) and line.strip() and line.isprintable()
                                        for line in steps)):
                            text += "\n\n" + "\n".join(steps)
                code = (
                    self.save_code(review)
                    if review.get("verify_warnings")
                    else review["id"]
                )
                text += "\n\n" + _(
                    "Confirm save manually in the console: CHOPPER_SAVE CARRIAGE=%s REVIEW=%s"
                ) % (carriages_csv, code)
            if isinstance(repeatability, dict):
                for gk in sorted(verified):
                    lines = repeatability.get(gk)
                    if (isinstance(lines, list) and lines
                            and all(isinstance(line, str) and line.strip() and line.isprintable()
                                    for line in lines)):
                        text += "\n\n" + _("Latest Verify %s. Repeatability") % gk + "\n" + "\n".join(lines)
            self.show_summary(text, None, changed="")
            return
        if review:
            titles = {None: _("Last Tune"), "current": _("Last Current"), "extruder": _("Last Extruder")}
            text = (titles[review.get("kind")] + "\n" + "\n".join(review["lines"])
                    + "\n\n" + _("Loaded settings") + "\n" + text)
            lower = review.get("verify_lower", {})
            lower_lines = [
                _("Verify %s. Lower vibration at %s mm/s in both directions.") % (
                    motor, ", ".join(map(str, lower[motor])))
                for motor in ("A", "B") if motor in lower
            ]
            if lower_lines:
                text = "\n\n".join(lower_lines) + "\n\n" + text
            if review.get("verify_warnings"):
                text = self.verify_warnings(review) + "\n\n" + text
            verified = review.get("verify_lower", {}).keys() | review.get("verify_warnings", {}).keys()
            repeatability = review.get("verify_repeatability")
            advice_map = review.get("verify_advice")
            if "kind" in review and review["motors"] and not self.pending_matches(review):
                text = _("Settings changed since the measurement. Measure again before saving.") + "\n\n" + text
                review = None
            elif review.get("verify_unfinished"):
                advice = _("Verify has not finished for %s. If it stopped, check verify.log "
                           "before repeating CHOPPER_VERIFY.") % review["verify_unfinished"]
                text = advice + "\n\n" + text
                review = None
            else:
                changed = self.changed_tune_motors(review)
                if changed:
                    advice = _("Settings changed for %s since Tune. Repeat Tune before saving.") % changed
                    text = advice + "\n\n" + text
                if isinstance(advice_map, dict):
                    warnings_map = review.get("verify_warnings") or {}
                    for motor in ("A", "B"):
                        if motor in changed or motor not in warnings_map:
                            continue
                        steps = advice_map.get(motor)
                        if (isinstance(steps, list) and steps
                                and all(isinstance(line, str) and line.strip() and line.isprintable()
                                        for line in steps)):
                            text += "\n\n" + "\n".join(steps)
                counts = review.get("verify_speed_counts", {})
                for motor in ("A", "B"):
                    count = counts.get(motor)
                    if (count == 1 and motor not in verified and motor not in changed
                            and self.verify_supported(motor)):
                        text += "\n\n" + _("Only one speed for %s. Add another motor speed in the "
                                           "console with CHOPPER_VERIFY MOTOR=%s SPEEDS=…") % (motor, motor)
            # Warnings can cover earlier speeds. The ranges describe only the latest check.
            if isinstance(repeatability, dict):
                for motor in sorted(verified):
                    lines = repeatability.get(motor)
                    if (isinstance(lines, list) and lines
                            and all(isinstance(line, str) and line.strip() and line.isprintable()
                                    for line in lines)):
                        text += "\n\n" + _("Latest Verify %s. Repeatability") % motor + "\n" + "\n".join(lines)
        self.show_summary(text, review if review and review["motors"] else None, changed=changed)

    def can_verify(self, motor):
        return (self.review and not self.undo and "kind" not in self.review
                and motor in self.review["motors"] and self.verify_supported(motor)
                and self.review.get("verify_speed_counts", {}).get(motor) != 1)

    def verify_supported(self, motor):
        stepper = "stepper_x" if motor == "A" else "stepper_y"
        return (not self.two_motors(stepper) and not self.autotune(stepper)
                and not any(self.printer.get_config_section("tmc2660 stepper_" + axis)
                            for axis in ("x", "y", "x1", "y1")))

    def preview_verify(self, widget, motor):
        if not self.can_verify(motor) or self.refuse_busy():
            return
        review = self.review
        self.close_results()
        if self.load_review(REVIEW) != review or motor in self.changed_tune_motors(review):
            self.show_status(_("Result changed. Reopen Results to review it."))
            return
        command = "CHOPPER_VERIFY MOTOR=" + motor
        if self.refuse_replaced(command):
            return
        self.verify_request = (motor, review, self.preview_stamp(VERIFY_PLAN))
        self.show_status(_("Preparing Verify %s without moving. If the plan does not open, "
                           "tap Results again or check the console.") % motor)
        self._screen._send_action(None, "printer.gcode.script", {"script": command})

    def show_verify(self):
        """Only a fresh preview for the selected Tune result can open a motion dialog."""
        if not self.verify_request:
            return False
        motor, review, previous = self.verify_request
        stamp = self.preview_stamp(VERIFY_PLAN)
        if not stamp or stamp == previous:
            return False
        if self.job_running():
            # The preview message can arrive just before the command releases its lock.
            return True
        self.verify_request = None
        preview = self.load_json(VERIFY_PLAN)
        plan = preview.get("plan") if isinstance(preview, dict) else None
        speeds = plan.get("speeds") if isinstance(plan, dict) else None
        # Match the Verify code to the exact speeds and move count displayed here.
        if (not isinstance(speeds, list) or len(speeds) < 2
                or not all(type(speed) is int and speed > 0 for speed in speeds)
                or type(plan.get("moves")) is not int or plan["moves"] <= 0
                or plan.get("motor") != motor or plan.get("tune") != review["id"]
                or self.load_review(REVIEW) != review or motor in self.changed_tune_motors(review)
                or preview.get("id") != self.code([[preview.get("created")], [plan]])):
            self.show_status(_("Cannot confirm this Verify plan. Reopen Results and try again."))
            return True

        def registers(fields):
            if not isinstance(fields, dict):
                return ""
            values = [fields.get(name) for name in ("tbl", "toff", "hstrt", "hend")]
            if "tpfd" in fields:
                values.append(fields["tpfd"])
            return "/".join(map(str, values)) if all(type(v) is int for v in values) else ""

        original, candidate = registers(plan.get("original")), registers(plan.get("candidate"))
        if not original or not candidate:
            self.show_status(_("Cannot read the registers. Reopen Results and try again."))
            return True
        confirm = _("Verify %s at %s mm/s?\nYours %s vs Tune %s.\n"
                    "%d measurement moves plus XY homing and parking. Temporary registers only. "
                    "No config write or restart. Check the sensor mount, clear the bed "
                    "and stay with the printer.") % (
                        motor, ", ".join(map(str, speeds)), original, candidate, plan["moves"])
        if plan.get("audible"):
            confirm += " " + _("The motor may whine.")
        command = "CHOPPER_VERIFY MOTOR=%s REVIEW=%s" % (motor, preview["id"])
        self.show_status(_("Open Results after Verify to check for warnings before saving."))
        self.run(None, command, confirm)
        return True

    @staticmethod
    def verify_warnings(review):
        warnings = review["verify_warnings"]
        keys = review["group_keys"] if isinstance(review.get("group_keys"), list) else review["motors"]
        return "\n".join(warnings[m] for m in keys if m in warnings)

    def show_summary(self, text, review, undo=False, changed=""):
        self.grid.hide()
        self.advanced_button.hide()
        self.results_open = True
        self.status.set_valign(Gtk.Align.START)
        self.status.set_markup(
            f"<span font_family='monospace' size='medium'>{GLib.markup_escape_text(text)}</span>"
            + "\n<span size='small'>" + _("tap to close") + "</span>")
        self.review = review
        self.undo = undo
        if review:
            warning = "\u26a0 " if self.replaced("CHOPPER_RESTORE" if undo else "CHOPPER_SAVE") else ""
            undo_label = _("Restore current") if review.get("mode") == "current" else _("Undo all")
            label = undo_label if undo else _("Save %s") % review["motors"]
            self.relabel(self.save_button, warning + label)
            self.review_menu.show()
            for child in self.review_menu.get_children():
                child.show_all()
            if changed:
                self.save_button.hide()
            for motor, button in self.verify_buttons.items():
                if motor not in changed and self.can_verify(motor):
                    warning = "\u26a0 " if self.replaced("CHOPPER_VERIFY") else ""
                    self.relabel(button, warning + _("Verify %s") % motor)
                    button.show()
                else:
                    button.hide()
        else:
            self.review_menu.hide()

    @staticmethod
    def valid_code(value):
        return isinstance(value, str) and re.fullmatch("[0-9a-f]{16}", value)

    def load_review(self, path):
        review = self.load_json(path)
        if not isinstance(review, dict):
            return None
        # Only motor letters and a confirmation code may cross from this file into G-code.
        if path == REVIEW:
            if "kind" in review and review["kind"] not in ("current", "extruder"):
                return None
            if "group_keys" in review and "kind" not in review:
                carriages = review.get("carriages")
                gks = review.get("group_keys")
                if (not isinstance(carriages, list) or not carriages
                        or not isinstance(gks, list) or len(gks) != len(carriages)
                        or not all(isinstance(c, str) and re.fullmatch(r"[A-Za-z0-9_.-]{1,48}", c)
                                   for c in carriages)
                        or not all(isinstance(g, str)
                                   and re.fullmatch(r"(?:carriage|dual_carriage):[A-Za-z0-9_.-]{1,48}", g)
                                   for g in gks)
                        or review.get("motors") != ",".join(carriages)):
                    return None
                if "verify_revision" in review and not self.valid_code(review["verify_revision"]):
                    return None
                unf = review.get("verify_unfinished", [])
                if unf == "":
                    unf = []
                if not isinstance(unf, list) or not set(unf) <= set(gks):
                    return None
                counts = review.get("verify_speed_counts", {})
                if (not isinstance(counts, dict) or not counts.keys() <= set(gks)
                        or any(type(n) is not int or n < 1 for n in counts.values())):
                    return None
                lower = review.get("verify_lower", {})
                if (not isinstance(lower, dict) or not lower.keys() <= set(gks)
                        or lower.keys() & set(unf)
                        or any(not isinstance(speeds, list) or len(speeds) < 2
                               or not all(type(v) is int and v > 0 for v in speeds)
                               for speeds in lower.values())):
                    return None
                if "verify_warnings" in review:
                    warnings = review["verify_warnings"]
                    if (not isinstance(warnings, dict)
                            or not warnings.keys() <= set(gks)
                            or warnings.keys() & lower.keys()
                            or not all(isinstance(line, str) and line.strip() and line.isprintable()
                                       for line in warnings.values())):
                        return None
            else:
                motors = ("", "E") if review.get("kind") == "extruder" else ("", "A", "B", "AB")
                if review.get("motors") not in motors:
                    return None
                if "verify_revision" in review and not self.valid_code(review["verify_revision"]):
                    return None
                if review.get("verify_unfinished", "") not in ("", "A", "B", "AB"):
                    return None
                counts = review.get("verify_speed_counts", {})
                if (not isinstance(counts, dict) or not counts.keys() <= set(review["motors"])
                        or (counts and "kind" in review)
                        or any(type(n) is not int or n < 1 for n in counts.values())):
                    return None
                lower = review.get("verify_lower", {})
                if (not isinstance(lower, dict) or not lower.keys() <= set(review["motors"])
                        or (lower and "kind" in review)
                        or lower.keys() & set(review.get("verify_unfinished", ""))
                        or any(not isinstance(speeds, list) or len(speeds) < 2
                               or not all(type(v) is int and v > 0 for v in speeds)
                               for speeds in lower.values())):
                    return None
                if "verify_warnings" in review:
                    warnings = review["verify_warnings"]
                    if ("kind" in review or not isinstance(warnings, dict)
                            or not warnings.keys() <= set(review["motors"])
                            or warnings.keys() & lower.keys()
                            or not all(isinstance(line, str) and line.strip() and line.isprintable()
                                       for line in warnings.values())):
                        return None
        elif path == RESTORE_PREVIEW and "mode" in review and review["mode"] != "current":
            return None
        token, lines = review.get("id"), review.get("lines")
        if (self.valid_code(token) and isinstance(lines, list) and lines
                and all(isinstance(line, str) and line.strip() for line in lines)):
            return review
        return None

    @staticmethod
    def code(parts):
        return hashlib.sha256(json.dumps(parts, sort_keys=True).encode()).hexdigest()[:16]

    @staticmethod
    def save_code(review):
        # Match review.warning_id. A further Verify can finish while the dialog
        # is open and find another increase without changing the worst one.
        if "verify_warnings" not in review:
            return review["id"]
        displayed = [review["id"], review["verify_warnings"], review.get("verify_revision")]
        return Panel.code(displayed)

    def save_review(self, widget):
        review = self.review
        if not review:
            return
        path = RESTORE_PREVIEW if self.undo else REVIEW
        if self.load_json(path) != review or (not self.undo and not self.pending_matches(review)):
            if self.undo:
                action_name = _("Restore current") if review.get("mode") == "current" else _("Undo all")
                self.show_status(_("Preview changed. Open Restore and request %s again.") % action_name)
            else:
                self.show_status(_("Result changed. Reopen Results to review it."))
            return
        if self.undo:
            if review.get("mode") == "current":
                command = RESTORE_CURRENT + " REVIEW=" + review["id"]
                confirm = _("Restore the previous run_current in the listed config files and "
                            "restart Klipper? Later driver_* registers stay as saved. Repeat "
                            "Tune after restarting and check a test print.")
            else:
                command = UNDO_ALL + " REVIEW=" + review["id"]
                confirm = _("Apply this preview and close the series? This will restart Klipper "
                            "only if the preview says so.")
        else:
            motors = review["motors"]
            command = "CHOPPER_SAVE MOTOR=%s REVIEW=%s" % (motors, self.save_code(review))
            if review.get("kind") == "current":
                confirm = _("Save run_current for %s and restart Klipper? Repeat Tune, then check "
                            "a typical print. If you lose steps, restore the previous current and "
                            "tune again.") % motors
            elif review.get("kind") == "extruder":
                confirm = _("Save the reviewed extruder registers and restart Klipper?")
            elif review.get("verify_warnings"):
                # KlipperScreen renders the question as a Jinja template, then as Pango markup.
                warnings = GLib.markup_escape_text(self.verify_warnings(review)).replace("{", "&#123;")
                question = _("Save the Tune result for %s anyway and restart Klipper?") % motors
                confirm = warnings + "\n\n" + question
            else:
                confirm = _("Save the reviewed settings for %s to the config and restart Klipper?") % motors
        self.close_results()
        # A new run can also finish while the confirmation is open. The command checks
        # the same identifier again before writing.
        self.run(widget, command, confirm)

    def hide_results(self):
        self.results_open = False
        self.review = None
        self.review_menu.hide()
        self.status.set_valign(Gtk.Align.CENTER)
        self.grid.show()
        self.advanced_button.show()

    def remember_press(self, _widget, event):
        self.press_at = (event.x_root, event.y_root)
        return False

    def close_results(self, _widget=None, event=None):
        if event is not None and getattr(self, "press_at", None) is not None:
            moved = abs(event.x_root - self.press_at[0]) + abs(event.y_root - self.press_at[1])
            if moved > 10:                          # a drag = scrolling, not a close tap
                return False
        if self.results_open:
            self.hide_results()
            self.show_status(self.printer.get_stat("display_status", "message"))
        return False

    def _display_motors(self):
        if not self.is_generic_cartesian():
            return self.motors
        entries = list(self._generic_xy_steppers())
        if self.printer.get_config_section("extruder") or self.tmc_section("extruder")[0]:
            entries.append(("extruder", "E"))
        return tuple(entries)

    def results_text(self):
        lines = [self.register_table()]
        currents = []
        for stepper, name in self._display_motors():
            section = self.tmc_section(stepper)[1]
            if section and section.get("run_current") is not None:
                currents.append("%s %sA" % (name, section["run_current"]))
        if currents:
            lines.append(_("run_current: ") + "  ".join(currents))
        skip = self.current_results()
        if skip:
            lines.append(_("skip threshold: ") + "  ".join(
                _("%s %sA (suggested %sA)") % (name, values["threshold"], values["recommended"])
                for name, values in skip.items()))
        belt_text = self.belt_result()[1]
        if belt_text:
            lines.append(belt_text)
        envelope, recommend = self.envelope_results()
        if envelope:
            # "350+" = held the whole tested range (the motor is not the limit there)
            lines.append(_("envelope: ") + "  ".join(
                "%s %s mm/s, %s acc" % (name, values.get("speed"), values.get("accel"))
                for name, values in envelope.items()))
        if recommend:
            crisp = recommend.get("print_accel_crisp")
            # Kalico's limited_cartesian: each axis has its own, the head limits pair them
            axes = recommend.get("per_axis") or {}

            def per_axis(kind):
                return (" (X ≤%s, Y ≤%s)" % (axes["max_x_" + kind], axes["max_y_" + kind])
                        if axes else "")
            # untested: no skip, the test stopped short of the velocity it could check
            lines.append((_("tested: ") if recommend.get("untested") else _("set: "))
                         + "[printer] velocity ≤%s%s · accel ≤%s%s · print accel ≤%s%s%s"
                         % (recommend.get("max_velocity"), per_axis("velocity"),
                            recommend.get("max_accel"), per_axis("accel"),
                            recommend.get("print_accel") or "?",
                            " (crisp ≤%s)" % crisp if crisp else "",
                            " (%s, approximate)" % recommend["approximate"]
                            if recommend.get("approximate") else ""))
        maps, earlier = self.map_results()
        for name in earlier:
            lines.append(_("Repeat Map %s in Advanced → Map or review the old scan with check.py.") % name)
        for name, entry in maps.items():
            peaks = ",".join(str(s) for s in entry.get("peaks", [])) or "—"
            dips = ",".join(str(s) for s in entry.get("dips", [])) or "—"
            advice = entry.get("advice")
            lines.append(_("map ") + "%s: %s %s · %s %s%s"
                         % (name, _("peaks"), peaks, _("dips"), dips,
                            " · %s" % advice if advice else ""))
        return "\n".join(lines)

    def register_table(self):
        state = self.load_state()
        display_motors = self._display_motors()
        width = max([3] + [len(name) for _stepper, name in display_motors])
        rows = ["%-*s %9s   %-10s %s" % (width, "", _("default"), _("loaded"), _("last vibration"))]
        partial = False
        for stepper, name in display_motors:
            default = self.default_registers(stepper)
            tuned = self.tuned_registers(stepper)
            axis = "extruder" if stepper == "extruder" else (
                stepper.rsplit("_", 1)[-1] if stepper.startswith("stepper_") else ""
            )
            shown = tuned or _("unknown")
            driver, section = self.tmc_section(stepper)
            if tuned:
                keys = REGISTERS + ("driver_tpfd",) if len(DEFAULTS[driver]) == 5 else REGISTERS
                count = sum(key in section for key in keys)
                if 0 < count < len(keys):
                    partial = True
                    shown += "*"
                elif not count:
                    shown = _("default")
            if self.autotune(stepper):
                shown = _("autotune")
            vib = self.noise_change(axis, tuned, state) if axis else ""
            rows.append("%-*s %9s → %-10s %s" % (width, name, default, shown, vib))
        if self.is_generic_cartesian() and not self._generic_xy_steppers():
            rows.append(_("generic_cartesian: run CHOPPER_STATUS in console for carriage groups"))
        if partial:
            rows.append(_("* includes defaults for omitted registers"))
        return "\n".join(rows)

    def tmc_section(self, stepper):
        for driver in DRIVERS:
            section = self.printer.get_config_section(f"{driver} {stepper}")
            if section:
                return driver, section
        return None, None

    def default_registers(self, stepper):
        driver = self.tmc_section(stepper)[0]
        return "/".join(str(v) for v in DEFAULTS.get(driver, ())) or "—"

    def autotune(self, stepper):
        """klipper_tmc_autotune writes its own chopper over the driver_* lines at every
        Klipper start: on its motors those lines are not what the driver runs."""
        return bool(self.printer.get_config_section("autotune_tmc " + stepper))

    def tuned_registers(self, stepper):
        return "" if self.autotune(stepper) else self.config_registers(stepper)

    def config_registers(self, stepper):
        driver, section = self.tmc_section(stepper)
        if not section:
            return ""
        values = []
        for field, default, limit in zip(REGISTERS + ("driver_tpfd",), DEFAULTS[driver], (3, 15, 7, 15, 15)):
            try:
                value = int(str(section.get(field, default)), 0)
            except ValueError:
                return ""
            if not 0 <= value <= limit:
                return ""
            values.append(str(value))
        return "/".join(values)

    def noise_change(self, axis, tuned, state):
        entry = state.get(axis)
        if (not tuned or not isinstance(entry, dict) or not positive(entry.get("quieter"), 1e12)
                or entry["quieter"] < 1e-12):
            return ""
        saved = str(entry.get("regs", ""))
        at_speed = ""
        if axis in ("x", "y"):
            # Identical registers can win at one speed and lose at another (#180).
            # The column compares one motor against its defaults, never a custom reference.
            speed = entry.get("speed")
            if (entry.get("own") is not True or entry.get("custom") or type(speed) is not int
                    or not 0 < speed <= 9999 or saved != tuned):
                return ""
            at_speed = " @%d mm/s" % speed
        elif saved != tuned and saved.split("/") != tuned.split("/")[:4]:
            # Older extruder results have no fifth (TPFD) register.
            return ""
        pct = round((1 / entry["quieter"] - 1) * 100)
        return ("%+d%%" % pct if pct else "0%") + at_speed

    @staticmethod
    def load_json(path):
        try:
            with open(path) as handle:
                result = json.load(handle)
                return result if isinstance(result, dict) else {}
        except (OSError, ValueError, RecursionError):
            return {}

    @classmethod
    def load_state(cls):
        return cls.load_json(STATE)
