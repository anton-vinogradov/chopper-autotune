"""KlipperScreen panel for chopper-autotune. Tune the motors, review the results,
save them if wanted, and play the audible before/after show from the touchscreen.

Buttons send the CHOPPER_* macros over the Klippy websocket; those macros launch the tool
detached, so the screen stays responsive. Progress comes back on display_status.message
(the tool's M117) and is shown live under the buttons; when idle the same area shows each
motor's default vs currently-saved registers.
"""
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
BELTS_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/belts.json")
ENVELOPE_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/envelope.json")
MAP_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/map.json")
CURRENT_STATE = os.path.expanduser("~/printer_data/config/chopper-autotune/current.json")


class Panel(ScreenPanel):

    @property
    def printer(self):
        """Always the CURRENT printer object: the panel is cached across Klipper
        restarts (every Save/Restore ends in one), and KlipperScreen may rebuild its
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
            for label in (_("3 Current"), _("Envelope")):
                reasons[label] = _(
                    "%s needs a physical endstop — this machine homes sensorless (StallGuard), "
                    "and the skip referee cannot creep into a virtual switch. The plan here is "
                    "1 Belts, one Tune, then 5 Extruder: without Current there is no second Tune."
                ) % label
        rail = _("%s does not work yet on an axis with two motors (chopper-autotune issue #129 "
                 "on GitHub).")
        if self.two_motors("stepper_x", "stepper_y"):
            reasons.setdefault(_("3 Current"), rail % _("3 Current") + " " + _(
                "The plan here is 1 Belts, one Tune, then 5 Extruder: without Current there is "
                "no second Tune."))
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
                        "to save or keep your settings.")
        if _("3 Current") in unavailable:
            tune_prompt += " " + _("Tune once, then continue with 5 Extruder.")
        else:
            tune_prompt += " " + _("If you change the current with 3 Current, repeat Tune.")
        actions = [
            ("move", _("1 Belts"), "color1", "CHOPPER_BELTS",
             _("Step 1 — mechanics first. Measure belt tension: follow the display and pluck the longest free span of each belt hard, like a guitar string, twice per belt. That is a side span on a small printer and the front span on a big one.")),
            ("fine-tune", _("2,4 Tune"), "color2", "CHOPPER_TUNE MOTOR=AB", tune_prompt),
            ("settings", _("3 Current"), "color3", "CHOPPER_CURRENT SAVE=1",
             _("Step 3 — estimate run current from free-air stress at 100–200 mm/s belt speed and WRITE it into the config. Nozzle contact and higher speeds are not tested. Afterwards step 4 = Tune again, then verify with representative prints. If steps are lost, restore the previous working run_current and tune again.")),
            ("extrude", _("5 Extruder"), "color4", "CHOPPER_EXTRUDER SAVE=1",
             _("Step 5 — tune the extruder chopper, SAVE the winner and restart Klipper. The hotend will HEAT to 200C (filament stays in), ~10 minutes; the heater turns off when done. Restore undoes.")),
            # row 2 — the optional check + supporting actions
            ("increase", _("Envelope"), "color1", "CHOPPER_ENVELOPE",
             _("Optional check — verify the speed/acceleration headroom: worst-case stress with the endstop referee, ~7 minutes. Finish the plan with Klipper's Input Shaper panel.")),
            ("resume", _("Show"), "color3", "CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2",
             _("Play the driver defaults against the tuned registers on both motors so you can hear the difference?")),
            ("move", _("Motor A"), "color4", "CHOPPER_BELTS SHOW=A",
             _("Jog motor A (stepper_x) briefly so you can see which motor and belt it is, then release the motors?")),
            ("move", _("Motor B"), "color1", "CHOPPER_BELTS SHOW=B",
             _("Jog motor B (stepper_y) briefly so you can see which motor and belt it is, then release the motors?")),
            ("move", _("Map"), "color2", "CHOPPER_MAP",
             _("Map vibration vs speed on the current registers (~2 min, motor A)? Shows which speeds ring (VFAs) and which stay quiet; the peaks land in Results.")),
        ]

        grid = Gtk.Grid(column_homogeneous=True, row_homogeneous=True, vexpand=False)
        self.buttons = {}
        self.commands = {}
        for index, (icon, label, style, command, confirm) in enumerate(actions):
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
        grid.attach(restore, len(actions) % 4, len(actions) // 4, 1, 1)
        results = self._gtk.Button("info", _("Results"), "color1")
        results.connect("clicked", self.show_results)
        grid.attach(results, (len(actions) + 1) % 4, (len(actions) + 1) // 4, 1, 1)
        stop = self._gtk.Button("stop", _("Stop"), "color4")
        stop.connect("clicked", self.stop)
        # listed for the replaced-macro mark only: their taps open a menu / stop
        self.buttons[_("Restore")], self.commands[_("Restore")] = restore, "CHOPPER_RESTORE"
        self.buttons[_("Stop")], self.commands[_("Stop")] = stop, "CHOPPER_STOP"
        # 4 columns keep the buttons to three rows, leaving the status area its height
        grid.attach(stop, (len(actions) + 2) % 4, (len(actions) + 2) // 4, 1, 1)

        self.results_open = False
        self.review = None
        self.review_menu = Gtk.Grid(column_homogeneous=True, vexpand=False, no_show_all=True)
        self.save_button = self._gtk.Button("complete", _("Save"), "color3")
        self.save_button.connect("clicked", self.save_review)
        self.review_menu.attach(self.save_button, 0, 0, 1, 1)
        keep = self._gtk.Button("back", _("Keep settings"), "color1")
        keep.connect("clicked", self.close_results)
        self.review_menu.attach(keep, 1, 0, 1, 1)

        # the Restore chooser: swapped in instead of the buttons, like Results
        self.restore_menu = Gtk.Grid(column_homogeneous=True, row_homogeneous=True,
                                     vexpand=False, no_show_all=True)
        for column, (icon, label, style, command, confirm) in enumerate((
                ("refresh", _("Klipper defaults"), "color1", "CHOPPER_RESTORE DEFAULTS=1",
                 _("Write each driver's stock chopper registers into every tuned motor and restart Klipper? run_current stays as saved.")),
                ("complete", _("Backup"), "color3", "CHOPPER_RESTORE BACKUP=1",
                 _("Undo the last save and restart Klipper? The registers and currents that the last save changed get their old values back. The rest of the config stays, including what SAVE_CONFIG wrote after the save. Some older versions of the tool keep no record of the lines they save. If one of them made the last save, whole files go back from the copies in chopper-autotune/backups. This also undoes what SAVE_CONFIG wrote after that save.")),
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

        # ONE scroll for the whole page, buttons included: the strip left under three
        # button rows was too small to even grab with a finger (measured by a finger) —
        # dragging anywhere, buttons included, now scrolls the page
        page = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        page.add(grid)
        page.add(self.restore_menu)
        page.add(self.review_menu)
        page.pack_start(tappable, True, True, 0)
        scroll = Gtk.ScrolledWindow(vexpand=True)
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroll.set_overlay_scrolling(False)         # touch overlay hides the bar: keep the
                                                    # overflow visible as an affordance
        scroll.add(page)

        self.grid = grid
        self.content.add(scroll)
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
        if "gcode" not in macro:
            return False                            # Klipper answers an unknown name itself
        return ("CMD=" + name.lower() not in macro["gcode"]
                or "chopper-autotune/" not in shell.get("command", ""))

    def refuse_replaced(self, command):
        if not self.replaced(command):
            return False
        self.status.set_markup("<span size='large'>" + GLib.markup_escape_text(_(
            "%s here runs another tool: a config file read after "
            "chopper_autotune.cfg defines the same name, and Klipper keeps the last "
            "one. Nothing was sent. Keep one of the two tools: see 'Macro name "
            "conflicts' in the chopper-autotune README."
        ) % command.split()[0]) + "</span>")
        return True

    def run(self, widget, command, confirm):
        if self.refuse_replaced(command):
            return
        self._screen._confirm_send_action(widget, confirm, "printer.gcode.script",
                                          {"script": command})

    def stop(self, widget):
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
            self.show_status(data["display_status"]["message"])
        elif action == "notify_gcode_response" and "ERROR: chopper-autotune" in data:
            # run.sh failures (not installed, start-up crash) print to the console only
            self.show_status("ERROR:" + data.split("ERROR:", 1)[1].split("\n")[0])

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
            _("1 Belts"): bool(self.load_json(BELTS_STATE)),
            _("2,4 Tune"): tuned("stepper_x") and tuned("stepper_y"),
            _("3 Current"): bool(self.load_json(CURRENT_STATE)),
            _("5 Extruder"): tuned("extruder"),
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
        self.grid.hide()
        self.restore_menu.show()
        for child in self.restore_menu.get_children():
            child.show()
        self.status.set_markup(
            "<span size='large'>" + GLib.markup_escape_text(_(
                "Restore what? Klipper defaults = stock chopper registers, tuning off "
                "(run_current stays). Backup = the old values of the registers and currents "
                "that the last save changed.")) + "</span>")

    def pick_restore(self, widget, command, confirm):
        self.restore_menu.hide()
        self.grid.show()
        self.show_status(self.printer.get_stat("display_status", "message"))
        if command:
            self.run(widget, command, confirm)

    def show_results(self, widget=None):
        """Show the last Tune separately from the settings Klipper has loaded."""
        review = self.load_review()
        text = self.results_text()
        if review:
            text = (_("Last Tune") + "\n" + "\n".join(review["lines"])
                    + "\n\n" + _("Loaded settings") + "\n" + text)
        self.grid.hide()
        self.results_open = True
        self.status.set_valign(Gtk.Align.START)
        self.status.set_markup(
            f"<span font_family='monospace' size='medium'>{GLib.markup_escape_text(text)}</span>"
            + "\n<span size='small'>" + _("tap to close") + "</span>")
        self.review = review
        if review and review["motors"]:
            warning = "\u26a0 " if self.replaced("CHOPPER_SAVE") else ""
            self.relabel(self.save_button, warning + _("Save %s") % review["motors"])
            self.review_menu.show()
            for child in self.review_menu.get_children():
                child.show_all()
        else:
            self.review_menu.hide()

    def load_review(self):
        review = self.load_json(REVIEW)
        if not isinstance(review, dict) or review.get("motors") not in ("", "A", "B", "AB"):
            return None
        # Only the motor letters and a run identifier may cross from this file into G-code.
        token, lines = review.get("id"), review.get("lines")
        if (isinstance(token, str) and re.fullmatch("[0-9a-f]{16}", token)
                and isinstance(lines, list) and lines
                and all(isinstance(line, str) and line.strip() for line in lines)):
            return review
        return None

    def save_review(self, widget):
        review = self.review
        if not review or not review["motors"]:
            return
        if self.load_review() != review:
            self.show_status(_("Tune result changed. Reopen Results to review it."))
            return
        self.close_results()
        # A new run can also finish while the confirmation is open. The command checks
        # the same identifier again before writing.
        self.run(widget, "CHOPPER_SAVE MOTOR=%s REVIEW=%s" % (review["motors"], review["id"]),
                 _("Save the reviewed settings for %s to the config and restart Klipper?")
                 % review["motors"])

    def hide_results(self):
        self.results_open = False
        self.review = None
        self.review_menu.hide()
        self.status.set_valign(Gtk.Align.CENTER)
        self.grid.show()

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
            # the measured skip threshold behind the configured current (margin = ratio)
            lines.append(_("skip threshold: ") + "  ".join(
                "%s %.2fA (run %.2fA)" % (name, values["threshold"], values["recommended"])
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
