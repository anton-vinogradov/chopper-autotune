"""KlipperScreen panel for chopper-autotune. Tune the motors, review the results,
save them if wanted, and play the audible before/after show from the touchscreen.

Buttons send the CHOPPER_* macros over the Klippy websocket; those macros launch the tool
detached, so the screen stays responsive. Progress comes back on display_status.message
(the tool's M117) and is shown live under the buttons; when idle the same area shows each
motor's default vs currently-saved registers.
"""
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
# A preview runs before motion confirmation. Only the shipped macro can request one.
VERIFY_MACRO = r'''RUN_SHELL_COMMAND CMD=chopper_verify PARAMS="{% for key in params %}{key}='{params[key]|replace('\\', '\\\\')|replace("'", "'\\''")|replace('"', '\\"')}' {% endfor %}"'''
RESTORE_PREVIEW = os.path.expanduser("~/printer_data/config/chopper-autotune/restore-preview.json")
UNDO_ALL = "CHOPPER_RESTORE ALL=1"
UNDO_READY = "Undo all ready"
BELTS_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/belts.json")
ENVELOPE_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/envelope.json")
MAP_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/map.json")
CURRENT_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/current.json")


class Panel(ScreenPanel):

    @property
    def printer(self):
        """Always the CURRENT printer object: the panel is cached across Klipper
        restarts, and KlipperScreen may rebuild its
        printer state on reconnect — the constructor-captured reference then shows the
        pre-restart config (measured: a Restore left the old registers on screen until
        KlipperScreen itself was restarted)."""
        return getattr(self._screen, "printer", None) or self._printer

    def sensorless(self):
        """virtual_endstop = StallGuard homing: the endstop referee (Current/Envelope)
        physically cannot work — better to say so BEFORE the button is pressed."""
        for stepper in ("stepper_x", "stepper_y"):
            section = self.printer.get_config_section(stepper) or {}
            if "virtual_endstop" in str(section.get("endstop_pin", "")):
                return True
        return False

    def two_motors(self, *steppers):
        """A second motor on the axis of any of these (stepper_x1 next to stepper_x):
        Klipper steps such an axis whole, and the tools that drive one motor refuse it
        (#129)."""
        return any(self.printer.get_config_section(stepper + "1") for stepper in steppers)

    def unavailable(self):
        """The buttons whose command would refuse to run here before anything moves, each
        with what a tap says instead."""
        reasons = {}
        if self.sensorless():
            for label in (_("Current"), _("Envelope")):
                reasons[label] = _(
                    "%s needs a physical endstop — this machine homes sensorless (StallGuard), "
                    "and the skip referee cannot creep into a virtual switch. Skip Current. "
                    "One Tune is enough."
                ) % label
        rail = _("%s does not work yet on an axis with two motors (chopper-autotune issue #129 "
                 "on GitHub).")
        if self.two_motors("stepper_x", "stepper_y"):
            reasons.setdefault(_("Current"), rail % _("Current") + " " + _(
                "Skip Current. One Tune is enough."))
        # Map runs motor A alone: a second motor on Y does not stop it
        if self.two_motors("stepper_x"):
            reasons.setdefault(_("Map"), rail % _("Map") + " " + _(
                "It maps motor A (stepper_x), and stepper_x1 here drives the same axis."))
        return reasons

    def explain_unavailable(self, widget, reason):
        self.status.set_markup("<span size='large'>" + GLib.markup_escape_text(reason) + "</span>")

    def activate(self):
        """Called whenever the panel is (re)shown — recompute the marks and the idle
        table from the live config, not from whatever was true when it was built."""
        self.verify_request = None
        if self.results_open:
            self.hide_results()
        self.show_status(self.printer.get_stat("display_status", "message"))

    def __init__(self, screen, title):
        super().__init__(screen, title or _("Chopper Autotune"))

        # the chopper is a property of the motor: A = stepper_x, B = stepper_y on any
        # kinematics (on CoreXY those two steppers literally are motors A and B);
        # the extruder's TMC section is "tmcXXXX extruder", so the same lookup works
        self.motors = (("stepper_x", "A"), ("stepper_y", "B"), ("extruder", "E"))

        unavailable = self.unavailable()
        tune_prompt = _("Tune A and B without saving? Clear the bed and stay with the printer. "
                        "The printer will home and move. When Tune finishes, open Results "
                        "to verify, save or keep your settings.")
        if _("Current") not in unavailable:
            tune_prompt += " " + _("Repeat Tune if you save a change in Advanced → Current.")
        actions = [
            ("fine-tune", _("Tune"), "color2", "CHOPPER_TUNE MOTOR=AB", tune_prompt),
            ("resume", _("Show"), "color3", "CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2",
             _("Play the driver defaults against the tuned registers on both motors so you can hear the difference?")),
        ]
        advanced = [
            ("move", _("Belts"), "color1", "CHOPPER_BELTS",
             _("Measure belt tension? Follow the display and pluck the longest free span of each belt hard, like a guitar string, twice per belt. That is a side span on a small printer and the front span on a big one.")),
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
            ("move", _("Map"), "color2", "CHOPPER_MAP",
             _("Map vibration vs speed on the current registers (~2 min, motor A)? Shows which speeds ring (VFAs) and which stay quiet; the peaks land in Results.")),
        ]

        self.grid = Gtk.Grid(column_homogeneous=True, row_homogeneous=True, vexpand=False)
        self.advanced_menu = Gtk.Grid(column_homogeneous=True, row_homogeneous=True,
                                      vexpand=False, no_show_all=True)
        self.buttons = {}
        self.commands = {}
        for grid, entries in ((self.grid, actions), (self.advanced_menu, advanced)):
            for index, (icon, label, style, command, confirm) in enumerate(entries):
                if label in unavailable:
                    button = self._gtk.Button(icon, label + " \u2717", style)
                    button.connect("clicked", self.explain_unavailable, unavailable[label])
                else:
                    button = self._gtk.Button(icon, label, style)
                    button.connect("clicked", self.run, command, confirm)
                    self.buttons[label] = button
                    self.commands[label] = command
                grid.attach(button, index % 4, index // 4, 1, 1)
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
        for column, (icon, label, style, command, confirm) in enumerate((
                ("refresh", _("Klipper defaults"), "color1", "CHOPPER_RESTORE DEFAULTS=1",
                 _("Write each driver's stock chopper registers into every tuned motor and restart Klipper? run_current stays as saved.")),
                ("complete", _("Backup"), "color3", "CHOPPER_RESTORE BACKUP=1",
                 _("Undo the last save and restart Klipper? Only the registers and currents from that save change. If you edited those values or the record is missing or damaged, Backup stops. Check the console before confirming any further changes.")),
                ("refresh", _("Undo all"), "color2", UNDO_ALL, None),
                ("stop", _("Cancel"), "color4", None, None))):
            button = self._gtk.Button(icon, label, style)
            button.connect("clicked", self.pick_restore, command, confirm)
            button.set_no_show_all(False)
            self.restore_menu.attach(button, column, 0, 1, 1)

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

        self.mark_done_steps()
        self.show_status(self.printer.get_stat("display_status", "message"))

    def replaced(self, command):
        """A config file read after ours that defines this macro or shell command name
        again replaces ours without a word (Klipper keeps the last definition), and the
        button would run another tool (#132). Each of our macros calls CMD=<its own
        name>, and each such command runs a script of ours."""
        name = command.split()[0]
        macro = self.printer.get_config_section("gcode_macro " + name) or {}
        shell = self.printer.get_config_section("gcode_shell_command " + name.lower()) or {}
        if name == "CHOPPER_VERIFY":
            return (macro.get("gcode", "").strip() != VERIFY_MACRO
                    or shell.get("command", "").strip() != "~/chopper-autotune/verify.sh")
        if "gcode" not in macro:
            return False                            # Klipper answers an unknown name itself
        return ("CMD=" + name.lower() not in macro["gcode"]
                or "chopper-autotune/" not in shell.get("command", ""))

    def refuse_replaced(self, command):
        if not self.replaced(command):
            return False
        if command.split()[0] == "CHOPPER_VERIFY":
            self.explain_unavailable(None, _("Verify needs the original CHOPPER_VERIFY macro "
                                             "and verify.sh to preview without moving. Nothing sent."))
            return True
        self.status.set_markup("<span size='large'>" + GLib.markup_escape_text(_(
            "%s here runs another tool: a config file read after "
            "chopper_autotune.cfg defines the same name, and Klipper keeps the last "
            "one. Nothing was sent. Keep one of the two tools: see 'Macro name "
            "conflicts' in the chopper-autotune README."
        ) % command.split()[0]) + "</span>")
        return True

    def toggle_advanced(self, widget):
        self.verify_request = self.undo_request = None
        if self.advanced_menu.get_visible():
            self.advanced_menu.hide()
            self.grid.show()
            self.relabel(widget, _("Advanced"))
        else:
            self.grid.hide()
            self.advanced_menu.show()
            for child in self.advanced_menu.get_children():
                child.show_all()
            self.relabel(widget, _("Back"))
        self.show_status(self.printer.get_stat("display_status", "message"))

    def run(self, widget, command, confirm):
        self.undo_request = None
        self.verify_request = None
        if self.advanced_menu.get_visible():
            self.toggle_advanced(self.advanced_button)
        if self.refuse_replaced(command):
            return
        self._screen._confirm_send_action(widget, confirm, "printer.gcode.script",
                                          {"script": command})

    def stop(self, widget):
        self.undo_request = None
        self.verify_request = None
        if self.refuse_replaced("CHOPPER_STOP"):
            return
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
            if message == UNDO_READY:
                self.show_undo()
                return
            if message and (message.startswith("FAIL ") or message == "Already restored"):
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
            elif "Command {chopper_verify} finished" in data:
                if not self.show_verify():
                    self.verify_request = None
                    self.show_status(_("No Verify plan. Check the console. For a single peak, "
                                       "add a second speed with SPEEDS= in CHOPPER_VERIFY."))
        elif action == "notify_gcode_response" and self.undo_request is not None:
            if "restore FAILED:" in data or "The series has already been restored" in data:
                self.undo_request = None
                self.show_status(data)
            elif UNDO_READY in data:
                self.show_undo()

    def complete_maps(self):
        # Older versions recorded peaks even when a move failed.
        return {name: entry for name, entry in self.load_json(MAP_STATE).items()
                if isinstance(entry, dict) and entry.get("complete") is True}

    def step_states(self):
        """Which plan steps already left their mark — read from the same sources
        Results uses: saved registers in the live config and the state files."""
        def tuned(stepper):
            return self.tuned_registers(stepper) not in ("", self.default_registers(stepper))

        return {
            _("Belts"): bool(self.load_json(BELTS_STATE)),
            _("Tune"): tuned("stepper_x") and tuned("stepper_y"),
            _("Current"): bool(self.load_json(CURRENT_STATE)),
            _("Extruder"): tuned("extruder"),
            _("Envelope"): bool(self.load_json(ENVELOPE_STATE)),
            _("Map"): bool(self.complete_maps()),
        }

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
        for label, button in self.buttons.items():
            if self.replaced(self.commands[label]):
                self.relabel(button, "\u26a0 " + label)
            else:
                self.relabel(button, ("\u2713 " + label) if done.get(label) else label)

    def show_status(self, message):
        if message == UNDO_READY:  # Klipper keeps this message after the preview closes.
            message = None
        self.mark_done_steps()                      # a finished run may have advanced the plan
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
                "Backup undoes the last save. Undo all previews the settings from before "
                "the first save in this series.")) + "</span>")

    def pick_restore(self, widget, command, confirm):
        self.restore_menu.hide()
        self.advanced_button.show()
        self.grid.show()
        self.undo_request = None
        if command == UNDO_ALL:
            if self.refuse_replaced(command):
                return
            self.undo_request = self.preview_stamp(RESTORE_PREVIEW)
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
        stamp = self.preview_stamp(RESTORE_PREVIEW)
        if not stamp or stamp == self.undo_request:
            return False
        self.undo_request = None
        self.restore_menu.hide()
        preview = self.load_review(RESTORE_PREVIEW)
        if not preview:
            self.grid.show()
            self.show_status(_("Cannot read the preview. Open Restore and try Undo all again."))
        else:
            text = _("Undo all preview") + "\n" + "\n".join(preview["lines"])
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
        if review:
            titles = {None: _("Last Tune"), "current": _("Last Current"), "extruder": _("Last Extruder")}
            text = (titles[review.get("kind")] + "\n" + "\n".join(review["lines"])
                    + "\n\n" + _("Loaded settings") + "\n" + text)
            for motor, speeds in review.get("verify_lower", {}).items():
                text = _("Verify %s. Lower vibration at %s mm/s in both directions.") % (
                    motor, ", ".join(map(str, speeds))) + "\n\n" + text
            if review.get("verify_warnings"):
                text = self.verify_warnings(review) + "\n\n" + text
            if review.get("verify_unfinished"):
                advice = _("Verify has not finished for %s. If it stopped, check verify.log "
                           "before repeating CHOPPER_VERIFY.") % review["verify_unfinished"]
                text = advice + "\n\n" + text
                review = None
        self.show_summary(text, review if review and review["motors"] else None)

    def can_verify(self, motor):
        stepper = "stepper_x" if motor == "A" else "stepper_y"
        return (self.review and not self.undo and "kind" not in self.review
                and motor in self.review["motors"]
                and not self.two_motors(stepper) and not self.autotune(stepper)
                and not any(self.printer.get_config_section("tmc2660 stepper_" + axis)
                            for axis in ("x", "y", "x1", "y1")))

    def preview_verify(self, widget, motor):
        if not self.can_verify(motor):
            return
        review = self.review
        self.close_results()
        if self.load_review(REVIEW) != review:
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
        self.verify_request = None
        preview = self.load_json(VERIFY_PLAN)
        plan = preview.get("plan") if isinstance(preview, dict) else None
        speeds = plan.get("speeds") if isinstance(plan, dict) else None
        # Match the Verify code to the exact speeds and move count displayed here.
        if (not isinstance(speeds, list) or len(speeds) < 2
                or not all(type(speed) is int and speed > 0 for speed in speeds)
                or type(plan.get("moves")) is not int or plan["moves"] <= 0
                or plan.get("motor") != motor or plan.get("tune") != review["id"]
                or self.load_review(REVIEW) != review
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
        return "\n".join(warnings[m] for m in review["motors"] if m in warnings)

    def show_summary(self, text, review, undo=False):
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
            label = _("Undo all") if undo else _("Save %s") % review["motors"]
            self.relabel(self.save_button, warning + label)
            self.review_menu.show()
            for child in self.review_menu.get_children():
                child.show_all()
            for motor, button in self.verify_buttons.items():
                if self.can_verify(motor):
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
            motors = ("", "E") if review.get("kind") == "extruder" else ("", "A", "B", "AB")
            if review.get("motors") not in motors:
                return None
            if "verify_revision" in review and not self.valid_code(review["verify_revision"]):
                return None
            if review.get("verify_unfinished", "") not in ("", "A", "B", "AB"):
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
        if self.load_json(path) != review:
            self.show_status(_("Preview changed. Open Restore and request Undo all again.") if self.undo
                             else _("Result changed. Reopen Results to review it."))
            return
        if self.undo:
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

    def results_text(self):
        lines = [self.register_table()]
        currents = []
        for stepper, name in self.motors:
            section = self.tmc_section(stepper)[1]
            if section and section.get("run_current") is not None:
                currents.append("%s %sA" % (name, section["run_current"]))
        if currents:
            lines.append(_("run_current: ") + "  ".join(currents))
        skip = self.load_json(CURRENT_STATE)
        if skip:
            lines.append(_("skip threshold: ") + "  ".join(
                _("%s %sA (suggested %sA)") % (name, values["threshold"], values["recommended"])
                for name, values in skip.items() if "threshold" in values))
        belts = self.load_json(BELTS_STATE)
        if belts.get("A") and belts.get("B"):
            # tension ~ f^2: a 3% frequency gap is a ~6% tension gap — show percent,
            # a bare 0.94 next to the frequencies reads as a contradiction
            gap = ((belts["A"] / belts["B"]) ** 2 - 1) * 100
            lines.append(_("belts: ") + "A %.0f / B %.0f Hz (%s %+.0f%%, T~f²)"
                         % (belts["A"], belts["B"], _("tension"), gap))
        envelope = self.load_json(ENVELOPE_STATE)
        recommend = envelope.pop("recommend", None) if envelope else None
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
        for name, entry in self.complete_maps().items():
            peaks = ",".join(str(s) for s in entry.get("peaks", [])) or "—"
            dips = ",".join(str(s) for s in entry.get("dips", [])) or "—"
            advice = entry.get("advice")
            lines.append(_("map ") + "%s: %s %s · %s %s%s"
                         % (name, _("peaks"), peaks, _("dips"), dips,
                            " · %s" % advice if advice else ""))
        return "\n".join(lines)

    def register_table(self):
        state = self.load_state()
        rows = ["%-3s %9s   %-10s %s" % ("", _("default"), _("tuned"), _("last vibration"))]
        for stepper, name in self.motors:
            default = self.default_registers(stepper)
            tuned = self.tuned_registers(stepper)
            axis = stepper.rsplit("_", 1)[-1]
            # explicit stock lines (a defaults-Restore writes them) read as untuned too:
            # "2/3/5/0 -> 2/3/5/0" looks like a comparison of something with something
            shown = tuned if tuned and tuned != default else _("untuned")
            if self.autotune(stepper):
                shown = _("autotune")
            rows.append("%-3s %9s → %-10s %s" % (name, default, shown,
                                                 self.noise_change(axis, tuned, state)))
        return "\n".join(rows)

    def tmc_section(self, stepper):
        for driver in DRIVERS:
            section = self.printer.get_config_section(f"{driver} {stepper}")
            if section:
                return driver, section
        return None, None

    def default_registers(self, stepper):
        driver = self.tmc_section(stepper)[0]
        return "/".join(str(v) for v in DEFAULTS.get(driver, DEFAULTS["tmc2209"]))

    def autotune(self, stepper):
        """klipper_tmc_autotune writes its own chopper over the driver_* lines at every
        Klipper start: on its motors those lines are not what the driver runs."""
        return bool(self.printer.get_config_section("autotune_tmc " + stepper))

    def tuned_registers(self, stepper):
        driver, section = self.tmc_section(stepper)
        if section and not self.autotune(stepper):
            values = [section.get(reg) for reg in REGISTERS]
            if all(value is not None for value in values):
                default = DEFAULTS.get(driver, DEFAULTS["tmc2209"])
                if len(default) == 5:
                    # TPFD drivers: a missing line runs Klipper's stock value, and the
                    # tuned/state strings must carry the register or a 2240 never matches
                    values.append(section.get("driver_tpfd", default[4]))
                return "/".join(str(value) for value in values)
        return ""

    def noise_change(self, axis, tuned, state):
        entry = state.get(axis)
        if not tuned or not entry or not entry.get("quieter"):
            return ""
        saved = str(entry.get("regs", ""))
        at_speed = ""
        if axis in ("x", "y"):
            # Identical registers can win at one speed and lose at another (#180).
            # The column compares one motor against its defaults, never a custom reference.
            speed = entry.get("speed")
            if (not entry.get("own") or entry.get("custom") or type(speed) is not int
                    or speed <= 0 or saved != tuned):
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
                return json.load(handle)
        except (OSError, ValueError):
            return {}

    @classmethod
    def load_state(cls):
        return cls.load_json(STATE)
