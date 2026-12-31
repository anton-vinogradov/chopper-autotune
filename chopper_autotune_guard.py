# Live generic_cartesian kinematics and IDEX safety guard for chopper-autotune
#
# Installed into klippy/extras/chopper_autotune_guard.py by install.sh and loaded
# via chopper-autotune/chopper_autotune_guard.cfg when present.
import json
import math
import uuid

GUARD_VERSION = 1
VALID_AXES = ('x', 'y')
GUARD_COMMANDS = (
    'CHOPPER_GUARD_CHECK',
    'CHOPPER_GUARD_HOME',
    'CHOPPER_GUARD_ACTIVATE_CARRIAGE',
    'CHOPPER_GUARD_MOVE',
    'CHOPPER_GUARD_CLEAR_XY_HOMING',
)
CHECK_ALLOWED_PARAMS = frozenset({
    'TOKEN',
    'AXES',
    'REQUIRE_HOMED',
    'EXPECTED',
    'TMC_EXPECT',
    'CARRIAGE',
    'AXIS',
    'PEER_POS',
    'PRIMARY_X',
    'PRIMARY_Y',
    'PARKED_X',
    'PARKED_Y',
})
HOME_ALLOWED_PARAMS = frozenset({
    'TOKEN',
    'AXES',
    'EXPECTED',
    'REQUIRE_HOLDING',
    'ACCEL',
    'SET_G90',
})
ACTIVATE_ALLOWED_PARAMS = frozenset({
    'TOKEN',
    'EXPECTED',
    'CARRIAGE',
})
MOVE_ALLOWED_PARAMS = frozenset({
    'TOKEN',
    'EXPECTED',
    'CARRIAGE',
    'AXIS',
    'X',
    'Y',
    'F',
    'ACCEL',
    'SET_ACCEL',
    'CHECK_MCR',
    'BASE_X',
    'BASE_Y',
    'SPEED_FACTOR',
    'WAIT',
    'PEER_POS',
    'PRIMARY_X',
    'PRIMARY_Y',
    'PARKED_X',
    'PARKED_Y',
})
CLEAR_ALLOWED_PARAMS = frozenset({
    'TOKEN',
})
_SENTINEL = object()


def encode_expected_steppers(spec):
    return json.dumps(spec, sort_keys=True, separators=(',', ':')).encode('utf-8').hex()


def encode_tmc_expect(spec):
    return json.dumps(spec, sort_keys=True, separators=(',', ':')).encode('utf-8').hex()


def _is_finite_number(val):
    if val is None or isinstance(val, bool):
        return False
    try:
        num = float(val)
    except (TypeError, ValueError):
        return False
    return math.isfinite(num)


def _json_num(val, non_finite, label):
    if val is None:
        return None
    if _is_finite_number(val):
        return float(val)
    non_finite.append(label)
    return None


class ChopperAutotuneGuard:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.instance_id = uuid.uuid4().hex
        self.last_token = None
        self.last_op = None
        self._own_handlers = {}
        self._trusted_holding = set()
        self._lost_holding = set()
        self._watched_enable_lines = set()
        self._configured_max_velocity = None
        self._configured_max_accel = None
        try:
            psec = config.getsection('printer')
            mv = psec.getfloat('max_velocity', None)
            ma = psec.getfloat('max_accel', None)
            if _is_finite_number(mv) and mv > 0.:
                self._configured_max_velocity = float(mv)
            if _is_finite_number(ma) and ma > 0.:
                self._configured_max_accel = float(ma)
        except Exception:
            pass
        registrations = (
            (
                'CHOPPER_GUARD_CHECK',
                self.cmd_CHOPPER_GUARD_CHECK,
                'Verify live generic_cartesian stepper coefficients and IDEX state',
            ),
            (
                'CHOPPER_GUARD_HOME',
                self.cmd_CHOPPER_GUARD_HOME,
                'Verify live generic_cartesian coefficients around G28 homing',
            ),
            (
                'CHOPPER_GUARD_ACTIVATE_CARRIAGE',
                self.cmd_CHOPPER_GUARD_ACTIVATE_CARRIAGE,
                'Activate an IDEX dual_carriage rail in PRIMARY mode without executing macros or G1',
            ),
            (
                'CHOPPER_GUARD_MOVE',
                self.cmd_CHOPPER_GUARD_MOVE,
                'Atomically verify generic_cartesian/IDEX safety invariants and execute single-axis move',
            ),
            (
                'CHOPPER_GUARD_CLEAR_XY_HOMING',
                self.cmd_CHOPPER_GUARD_CLEAR_XY_HOMING,
                'Clear X and Y homing state while preserving Z homing',
            ),
        )
        ready_handlers = getattr(self.gcode, 'ready_gcode_handlers', None)
        for cmd, handler, desc in registrations:
            self.gcode.register_command(cmd, handler, desc=desc)
            if isinstance(ready_handlers, dict):
                self._own_handlers[cmd] = ready_handlers.get(cmd)
        self.printer.register_event_handler('klippy:connect', self._handle_connect)
        self.printer.register_event_handler('klippy:ready', self._handle_connect)
        self.printer.register_event_handler('homing:home_rails_end', self._handle_home_rails_end)
        self.printer.register_event_handler('stepper_enable:motor_off', self._handle_motor_off)

    def _handle_connect(self):
        self._attach_enable_callbacks()

    def _attach_enable_callbacks(self):
        se = self.printer.lookup_object('stepper_enable', None)
        if se is None:
            return None
        names = (
            se.get_steppers() if hasattr(se, 'get_steppers')
            else list(getattr(se, 'enable_lines', ()))
        )
        for st_name in names:
            if st_name in self._watched_enable_lines:
                continue
            try:
                el = se.lookup_enable(st_name)
            except Exception:
                continue
            if hasattr(el, 'register_state_callback'):
                el.register_state_callback(
                    lambda _pt, enabled, name=st_name: self._on_stepper_state(name, enabled)
                )
                self._watched_enable_lines.add(st_name)
        return se

    @staticmethod
    def _xy_steppers_for_axes(kin, axes='xy'):
        indices = tuple('xyz'.index(ax) for ax in axes if ax in ('x', 'y'))
        out = []
        for ks in getattr(kin, 'kin_steppers', ()):
            raw_coeffs = ks.get_kin_coeffs()
            if any(
                idx < len(raw_coeffs)
                and _is_finite_number(raw_coeffs[idx])
                and abs(float(raw_coeffs[idx])) > 1e-9
                for idx in indices
            ):
                out.append(ks.get_name())
        return sorted(dict.fromkeys(out))

    def _on_stepper_state(self, st_name, is_enabled):
        if is_enabled:
            return
        if st_name in self._trusted_holding:
            self._trusted_holding.discard(st_name)
            self._lost_holding.add(st_name)
            return
        _th, kin = self._toolhead_and_kin()
        if self._is_generic_cartesian(kin):
            homed = kin.get_status(0.).get('homed_axes', '')
            homed_xy = ''.join(ax for ax in ('x', 'y') if ax in homed)
            if homed_xy and st_name in self._xy_steppers_for_axes(kin, homed_xy):
                self._lost_holding.add(st_name)

    def _handle_motor_off(self):
        self._lost_holding.update(self._trusted_holding)
        self._trusted_holding.clear()

    def _handle_home_rails_end(self, _homing_state, rails):
        se = self._attach_enable_callbacks()
        if se is None:
            return
        for rail in rails or ():
            if not hasattr(rail, 'get_steppers'):
                continue
            for st in rail.get_steppers():
                st_name = st.get_name()
                try:
                    is_on = bool(se.lookup_enable(st_name).is_motor_enabled())
                except Exception:
                    is_on = False
                if is_on:
                    self._trusted_holding.add(st_name)
                    self._lost_holding.discard(st_name)

    def _holding_summary(self, kin, axes='xy'):
        se = self._attach_enable_callbacks()
        if not self._is_generic_cartesian(kin):
            return False, [], [], []
        if se is None:
            return False, sorted(self._trusted_holding), sorted(self._lost_holding), [
                'stepper_enable object unavailable'
            ]
        xy_steppers = self._xy_steppers_for_axes(kin, axes)
        problems = []
        for st_name in xy_steppers:
            try:
                is_on = bool(se.lookup_enable(st_name).is_motor_enabled())
            except Exception:
                is_on = False
            if not is_on:
                problems.append('%s (currently disabled)' % (st_name,))
            elif st_name not in self._trusted_holding or st_name in self._lost_holding:
                if st_name in self._lost_holding:
                    problems.append('%s (disabled and re-enabled since homing)' % (st_name,))
                else:
                    problems.append('%s (not continuously held since homing)' % (st_name,))
        homed = kin.get_status(0.).get('homed_axes', '')
        all_homed = all(ax in homed for ax in axes if ax in ('x', 'y'))
        ok = bool(xy_steppers) and all_homed and not problems
        return ok, sorted(self._trusted_holding), sorted(self._lost_holding), problems

    def _verify_continuous_xy_holding(self, gcmd, kin, axes='xy'):
        ok, _trusted, _lost, problems = self._holding_summary(kin, axes)
        if not ok:
            detail = ', '.join(problems) if problems else 'X/Y axes are not homed'
            raise gcmd.error(
                'X/Y continuous holding lost since homing: %s; run a fresh G28 before moving'
                % (detail,)
            )

    def _toolhead_and_kin(self):
        toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is None:
            return None, None
        return toolhead, toolhead.get_kinematics()

    @staticmethod
    def _is_generic_cartesian(kin):
        return (
            kin is not None
            and hasattr(kin, 'kin_steppers')
            and hasattr(kin, 'carriages')
        )

    def _command_integrity(self):
        hijacked = []
        ready_map = getattr(self.gcode, 'ready_gcode_handlers', None)
        active_map = getattr(self.gcode, 'gcode_handlers', None)
        macro_names = {
            name.split(None, 1)[1].strip().upper()
            for name, _obj in self.printer.lookup_objects()
            if isinstance(name, str) and name.lower().startswith('gcode_macro ')
            and len(name.split(None, 1)) == 2
        }
        for cmd in GUARD_COMMANDS:
            expected_fn = self._own_handlers.get(cmd)
            bad = cmd in macro_names
            if isinstance(ready_map, dict) and expected_fn is not None:
                if ready_map.get(cmd) is not expected_fn:
                    bad = True
            if isinstance(active_map, dict) and active_map and expected_fn is not None:
                if getattr(self.gcode, 'is_printer_ready', True) and active_map.get(cmd) is not expected_fn:
                    bad = True
            if bad:
                hijacked.append(cmd)
        return (not hijacked), hijacked

    def _g28_integrity(self):
        for name, _obj in self.printer.lookup_objects():
            if not isinstance(name, str):
                continue
            low = name.strip().lower()
            if low in ('homing_override', 'ratos_homing', 'gcode_macro g28'):
                return False, None, 'G28 is overridden by [%s]' % (name,)
        homing_obj = self.printer.lookup_object('homing', None)
        expected_g28 = getattr(homing_obj, 'cmd_G28', None) if homing_obj is not None else None
        if not callable(expected_g28):
            return False, None, 'Klipper homing object cmd_G28 is unavailable'
        ready_map = getattr(self.gcode, 'ready_gcode_handlers', None)
        if isinstance(ready_map, dict) and ready_map.get('G28') != expected_g28:
            return False, None, 'G28 handler in ready_gcode_handlers was replaced'
        active_map = getattr(self.gcode, 'gcode_handlers', None)
        if (isinstance(active_map, dict) and active_map
                and getattr(self.gcode, 'is_printer_ready', True)
                and active_map.get('G28') != expected_g28):
            return False, None, 'active G28 handler was replaced'
        return True, expected_g28, ''

    @staticmethod
    def _handler_matches(registered, expected):
        if registered == expected:
            return True
        for cell in getattr(registered, '__closure__', None) or ():
            try:
                if cell.cell_contents == expected:
                    return True
            except ValueError:
                continue
        return False

    def _dual_carriage_integrity(self, kin):
        for name, _obj in self.printer.lookup_objects():
            if not isinstance(name, str):
                continue
            low = ' '.join(name.strip().lower().split())
            if low == 'gcode_macro set_dual_carriage':
                return False, 'SET_DUAL_CARRIAGE is overridden by [%s]' % (name,)
        dc_mod = getattr(kin, 'dc_module', None) if kin is not None else None
        if dc_mod is None:
            return True, ''
        expected_dc = getattr(dc_mod, 'cmd_SET_DUAL_CARRIAGE', None)
        if not callable(expected_dc):
            return False, 'Klipper dual_carriage cmd_SET_DUAL_CARRIAGE is unavailable'
        ready_map = getattr(self.gcode, 'ready_gcode_handlers', None)
        if (isinstance(ready_map, dict)
                and not self._handler_matches(ready_map.get('SET_DUAL_CARRIAGE'), expected_dc)):
            return False, 'SET_DUAL_CARRIAGE handler in ready_gcode_handlers was replaced'
        active_map = getattr(self.gcode, 'gcode_handlers', None)
        if (isinstance(active_map, dict) and active_map
                and getattr(self.gcode, 'is_printer_ready', True)
                and not self._handler_matches(active_map.get('SET_DUAL_CARRIAGE'), expected_dc)):
            return False, 'active SET_DUAL_CARRIAGE handler was replaced'
        return True, ''

    def _is_native_mux_handler(self, mux_cmd, reg_fn):
        if not callable(reg_fn):
            return False
        candidates = [reg_fn]
        for cell in getattr(reg_fn, '__closure__', None) or ():
            try:
                inner = cell.cell_contents
            except ValueError:
                continue
            if callable(inner):
                candidates.append(inner)
        for fn in candidates:
            if type(getattr(fn, '__self__', None)).__name__ == 'GCodeMacro':
                return False
        mux_table = getattr(self.gcode, 'mux_commands', None)
        if not isinstance(mux_table, dict):
            return True
        if mux_cmd not in mux_table:
            return False
        for fn in candidates:
            code = getattr(fn, '__code__', None)
            co_names = getattr(code, 'co_names', ()) or ()
            if '_cmd_mux' not in co_names:
                continue
            cell_vals = []
            for cell in getattr(fn, '__closure__', None) or ():
                try:
                    cell_vals.append(cell.cell_contents)
                except ValueError:
                    continue
            if mux_cmd in cell_vals and any(v is self.gcode for v in cell_vals):
                return True
        return False

    def _driver_commands_integrity(self):
        protected = ('set_stepper_enable', 'set_tmc_field', 'dump_tmc')
        for name, _obj in self.printer.lookup_objects():
            if not isinstance(name, str):
                continue
            low = ' '.join(name.strip().lower().split())
            for cmd_low in protected:
                if low == 'gcode_macro ' + cmd_low:
                    return False, '%s is overridden by [%s]' % (cmd_low.upper(), name)

        ready_map = getattr(self.gcode, 'ready_gcode_handlers', None)
        active_map = getattr(self.gcode, 'gcode_handlers', None)
        is_ready = bool(getattr(self.gcode, 'is_printer_ready', True))
        mux_table = getattr(self.gcode, 'mux_commands', None)

        se = self.printer.lookup_object('stepper_enable', None)
        expected_se = getattr(se, 'cmd_SET_STEPPER_ENABLE', None) if se is not None else None
        if isinstance(mux_table, dict) and 'SET_STEPPER_ENABLE' in mux_table and callable(expected_se):
            key, entries = mux_table['SET_STEPPER_ENABLE']
            if key != 'STEPPER' or not isinstance(entries, dict) or any(
                fn != expected_se for fn in entries.values()
            ):
                return False, 'SET_STEPPER_ENABLE mux_commands table was modified'

        for mux_cmd in ('SET_STEPPER_ENABLE', 'SET_TMC_FIELD', 'DUMP_TMC'):
            for label, table in (
                ('ready_gcode_handlers', ready_map),
                ('active gcode_handlers', active_map if is_ready else None),
            ):
                if not isinstance(table, dict) or not table or mux_cmd not in table:
                    continue
                if not self._is_native_mux_handler(mux_cmd, table.get(mux_cmd)):
                    return False, '%s handler in %s was replaced' % (mux_cmd, label)
        return True, ''

    @staticmethod
    def _unwrap_registered_methods(reg_fn):
        if not callable(reg_fn):
            return []
        candidates = [reg_fn]
        for cell in getattr(reg_fn, '__closure__', None) or ():
            try:
                inner = cell.cell_contents
            except ValueError:
                continue
            if callable(inner):
                candidates.append(inner)
        return candidates

    def _modal_commands_integrity(self):
        protected = (
            'g0', 'g1', 'g4', 'g90', 'g91', 'm204', 'm220', 'm400',
            'set_velocity_limit', 'bed_mesh_clear', 'bed_mesh_profile', 'set_input_shaper',
        )
        for name, _obj in self.printer.lookup_objects():
            if not isinstance(name, str):
                continue
            low = ' '.join(name.strip().lower().split())
            for cmd_low in protected:
                if low == 'gcode_macro ' + cmd_low:
                    return False, '%s is overridden by [%s]' % (cmd_low.upper(), name)

        gm = self.printer.lookup_object('gcode_move', None)
        toolhead, _kin = self._toolhead_and_kin()
        bm = self.printer.lookup_object('bed_mesh', None)
        ish = self.printer.lookup_object('input_shaper', None)
        ready_map = getattr(self.gcode, 'ready_gcode_handlers', None)
        active_map = getattr(self.gcode, 'gcode_handlers', None)
        is_ready = bool(getattr(self.gcode, 'is_printer_ready', True))

        def is_th_owner(owner):
            return toolhead is not None and (
                owner is toolhead or getattr(owner, 'toolhead', None) is toolhead
            )

        checks = []
        if gm is not None and hasattr(gm, 'cmd_G90'):
            checks.extend((
                ('G0', lambda s: s is gm, 'cmd_G1', True),
                ('G1', lambda s: s is gm, 'cmd_G1', True),
                ('G90', lambda s: s is gm, 'cmd_G90', True),
                ('G91', lambda s: s is gm, 'cmd_G91', True),
                ('M220', lambda s: s is gm, 'cmd_M220', True),
            ))
        if toolhead is not None and gm is not None and hasattr(gm, 'cmd_G90'):
            checks.extend((
                ('G4', is_th_owner, 'cmd_G4', True),
                ('M204', is_th_owner, 'cmd_M204', True),
                ('M400', is_th_owner, 'cmd_M400', True),
                ('SET_VELOCITY_LIMIT', is_th_owner, 'cmd_SET_VELOCITY_LIMIT', True),
            ))
        if bm is not None and hasattr(bm, 'cmd_BED_MESH_CLEAR'):
            def is_bm_owner(owner, bm=bm):
                return (
                    owner is bm
                    or owner is getattr(bm, 'pmgr', None)
                    or getattr(owner, 'bedmesh', None) is bm
                )

            checks.extend((
                ('BED_MESH_CLEAR', lambda s, bm=bm: s is bm, 'cmd_BED_MESH_CLEAR', True),
                ('BED_MESH_PROFILE', is_bm_owner, 'cmd_BED_MESH_PROFILE', True),
            ))
        if ish is not None and hasattr(ish, 'cmd_SET_INPUT_SHAPER'):
            checks.append(
                ('SET_INPUT_SHAPER', lambda s, ish=ish: s is ish, 'cmd_SET_INPUT_SHAPER', False)
            )

        for cmd_name, owner_ok, meth_name, required in checks:
            for label, table in (
                ('ready_gcode_handlers', ready_map),
                ('active gcode_handlers', active_map if is_ready else None),
            ):
                if not isinstance(table, dict) or not table:
                    continue
                if cmd_name not in table:
                    if required:
                        return False, '%s handler is missing from %s' % (cmd_name, label)
                    continue
                inners = self._unwrap_registered_methods(table.get(cmd_name))
                if any(
                    type(getattr(fn, '__self__', None)).__name__ == 'GCodeMacro'
                    for fn in inners
                ):
                    return False, '%s handler in %s is a GCodeMacro' % (cmd_name, label)
                if not any(
                    getattr(fn, '__name__', '') == meth_name
                    and owner_ok(getattr(fn, '__self__', None))
                    for fn in inners
                ):
                    return False, '%s handler in %s was replaced' % (cmd_name, label)
        return True, ''

    def _apply_native_accel(self, gcmd, toolhead, target_accel):
        if (self._configured_max_accel is not None
                and target_accel > self._configured_max_accel * (1.0 + 1e-6)):
            raise gcmd.error(
                'requested acceleration %g exceeds configured [printer] max_accel %g'
                % (target_accel, self._configured_max_accel)
            )
        ready_map = getattr(self.gcode, 'ready_gcode_handlers', None) or {}
        m204_reg = ready_map.get('M204')
        inners = self._unwrap_registered_methods(m204_reg)
        native_m204 = next(
            (
                fn for fn in inners
                if getattr(fn, '__name__', '') == 'cmd_M204'
                and (
                    getattr(fn, '__self__', None) is toolhead
                    or getattr(getattr(fn, '__self__', None), 'toolhead', None) is toolhead
                )
            ),
            None,
        )
        if native_m204 is None:
            raise gcmd.error('native M204 handler is unavailable')
        s_str = '%.6f' % (target_accel,)
        m204_cmd = self.gcode.create_gcode_command('M204', 'M204 S' + s_str, {'S': s_str})
        native_m204(m204_cmd)

    def _active_blocking_transforms(self, toolhead):
        problems = []
        bt = self.printer.lookup_object('bed_tilt', None)
        if bt is not None:
            for attr in ('x_adjust', 'y_adjust', 'z_adjust'):
                raw_v = getattr(bt, attr, 0.0)
                v = 0.0 if raw_v is None else raw_v
                if not _is_finite_number(v) or abs(float(v)) > 1e-12:
                    problems.append('bed_tilt')
                    break
        sk = self.printer.lookup_object('skew_correction', None)
        if sk is not None:
            has_skew = getattr(sk, 'skew', None) is not None
            for attr in ('xy_factor', 'xz_factor', 'yz_factor'):
                raw_f = getattr(sk, attr, 0.0)
                f = 0.0 if raw_f is None else raw_f
                if not _is_finite_number(f) or abs(float(f)) > 1e-12:
                    has_skew = True
            if has_skew:
                problems.append('skew_correction')
        gm = self.printer.lookup_object('gcode_move', None)
        bm = self.printer.lookup_object('bed_mesh', None)
        if gm is not None and toolhead is not None:
            seen = set()
            cur = getattr(gm, 'move_transform', None)
            while cur is not None and cur is not toolhead:
                if id(cur) in seen:
                    problems.append('cyclic_move_transform')
                    break
                seen.add(id(cur))
                cls_name = type(cur).__name__
                inst_dict = getattr(cur, '__dict__', {})
                if cur is bm and cls_name == 'BedMesh' and 'move' not in inst_dict:
                    cur = getattr(cur, 'next_transform', None) or getattr(cur, 'toolhead', None)
                elif cur is sk and cls_name == 'SkewCorrection' and 'move' not in inst_dict:
                    cur = getattr(cur, 'next_transform', None)
                elif cur is bt and cls_name == 'BedTilt' and 'move' not in inst_dict:
                    cur = getattr(cur, 'next_transform', None)
                else:
                    problems.append(cls_name)
                    break
        return problems

    def _require_intact_commands(self, gcmd):
        ok, hijacked = self._command_integrity()
        if not ok:
            raise gcmd.error(
                'CHOPPER_GUARD command handler intercepted or replaced (%s)'
                % (', '.join(hijacked),)
            )

    def get_status(self, eventtime=None):
        toolhead, kin = self._toolhead_and_kin()
        is_gc = self._is_generic_cartesian(kin)
        cmds_ok, hijacked = self._command_integrity()
        g28_ok, _g28_fn, g28_reason = self._g28_integrity()
        dc_ok, dc_reason = self._dual_carriage_integrity(kin)
        tmc_ok, tmc_reason = self._driver_commands_integrity()
        modal_ok, modal_reason = self._modal_commands_integrity()
        active_transforms = self._active_blocking_transforms(toolhead) if is_gc else []
        holding_ok, holding_trusted, holding_lost, holding_problems = (
            self._holding_summary(kin, 'xy') if is_gc else (False, [], [], [])
        )
        non_finite = []
        kin_steppers = {}
        kin_limits = []
        dc_info = {}
        kin_ranges = {}
        if is_gc:
            for ks in kin.kin_steppers:
                st_name = ks.get_name()
                raw_coeffs = ks.get_kin_coeffs()
                kin_steppers[st_name] = {
                    'short_name': ks.get_name(short=True),
                    'carriages': [c.get_name() for c in ks.get_carriages()],
                    'coeffs': [
                        _json_num(v, non_finite, '%s.coeffs[%d]' % (st_name, idx))
                        for idx, v in enumerate(raw_coeffs)
                    ],
                }
            for idx, pair in enumerate(getattr(kin, 'limits', ())):
                lo, hi = pair
                kin_limits.append([
                    _json_num(lo, non_finite, 'kin_limits[%d][0]' % (idx,)),
                    _json_num(hi, non_finite, 'kin_limits[%d][1]' % (idx,)),
                ])
            dc_mod = getattr(kin, 'dc_module', None)
            if dc_mod is not None and toolhead is not None:
                pos = toolhead.get_position()
                for short_name, dc in dc_mod.dc_rails.items():
                    dc_info[short_name] = {
                        'rail_name': dc.get_name(),
                        'mode': dc.mode,
                        'axis': int(dc.axis),
                        'scale': _json_num(dc.scale, non_finite, '%s.scale' % (short_name,)),
                        'offset': _json_num(dc.offset, non_finite, '%s.offset' % (short_name,)),
                        'safe_dist': (
                            None if dc.safe_dist is None
                            else _json_num(dc.safe_dist, non_finite, '%s.safe_dist' % (short_name,))
                        ),
                        'has_peer': dc.dual_rail is not None,
                        'tracked_pos': _json_num(
                            dc.get_axis_position(pos), non_finite, '%s.tracked_pos' % (short_name,)
                        ),
                    }
                for ax_idx in dc_mod.get_axes():
                    if 0 <= ax_idx < 3:
                        lo, hi = dc_mod.get_kin_range(toolhead, ax_idx)
                        ax_name = 'xyz'[ax_idx]
                        kin_ranges[ax_name] = [
                            _json_num(lo, non_finite, 'kin_ranges.%s[0]' % (ax_name,)),
                            _json_num(hi, non_finite, 'kin_ranges.%s[1]' % (ax_name,)),
                        ]
        return {
            'version': GUARD_VERSION,
            'generic_cartesian': is_gc,
            'commands_intact': cmds_ok,
            'hijacked_commands': hijacked,
            'g28_intact': g28_ok,
            'g28_reason': g28_reason,
            'dc_intact': dc_ok,
            'dc_reason': dc_reason,
            'tmc_intact': tmc_ok,
            'tmc_reason': tmc_reason,
            'modal_intact': modal_ok,
            'modal_reason': modal_reason,
            'active_transforms': active_transforms,
            'holding_ok': holding_ok,
            'holding_trusted': holding_trusted,
            'holding_lost': holding_lost,
            'holding_problems': holding_problems,
            'non_finite': non_finite,
            'kin_steppers': kin_steppers,
            'kin_limits': kin_limits,
            'dual_carriage': dc_info,
            'kin_ranges': kin_ranges,
            'instance_id': self.instance_id,
            'last_token': self.last_token,
            'last_op': self.last_op,
        }

    @staticmethod
    def _require_allowed_params(gcmd, cmd_name, allowed):
        unexpected = sorted(set(gcmd.get_command_parameters()) - allowed)
        if unexpected:
            raise gcmd.error(
                '%s forbids extra parameters: %s' % (cmd_name, ', '.join(unexpected))
            )

    @staticmethod
    def _require_token(gcmd):
        token = gcmd.get('TOKEN', '').strip()
        if not token:
            raise gcmd.error('CHOPPER_GUARD requires non-empty TOKEN')
        return token

    @staticmethod
    def _require_finite(gcmd, val, label):
        if not _is_finite_number(val):
            raise gcmd.error('%s must be a finite number (got %r)' % (label, val))
        return float(val)

    @classmethod
    def _get_finite_float(cls, gcmd, key, default=_SENTINEL, above=None):
        raw = gcmd.get(key, None)
        if raw is None:
            if default is not _SENTINEL:
                return default
            raise gcmd.error('Missing required parameter %s' % (key,))
        val = cls._require_finite(gcmd, raw, key)
        if above is not None and not (val > above):
            raise gcmd.error('%s must be finite and > %g (got %r)' % (key, above, raw))
        return val

    @staticmethod
    def _parse_axes(gcmd, key='AXES', default='xy', allow_empty=False):
        raw = gcmd.get(key, default).strip().lower()
        if not raw and allow_empty:
            return ''
        if not raw or any(ch not in VALID_AXES for ch in raw):
            raise gcmd.error('Invalid %s=%r (expected x, y, or xy)' % (key, raw))
        return ''.join(ax for ax in VALID_AXES if ax in raw)

    @classmethod
    def _decode_expected(cls, gcmd):
        raw_hex = gcmd.get('EXPECTED', '').strip()
        if not raw_hex:
            raise gcmd.error('CHOPPER_GUARD requires EXPECTED hex specification')
        try:
            decoded = json.loads(bytes.fromhex(raw_hex).decode('utf-8'))
        except Exception as exc:
            raise gcmd.error('Malformed EXPECTED payload: %s' % (exc,))
        if not isinstance(decoded, dict) or not decoded:
            raise gcmd.error('EXPECTED payload must be a non-empty stepper mapping')
        cleaned = {}
        for st_name, entry in decoded.items():
            if not isinstance(st_name, str) or not isinstance(entry, dict):
                raise gcmd.error('Invalid stepper entry in EXPECTED')
            carriages = entry.get('carriages')
            coeffs = entry.get('coeffs')
            if (not isinstance(carriages, list)
                    or not all(isinstance(c, str) and c for c in carriages)
                    or not isinstance(coeffs, list)
                    or len(coeffs) != 3):
                raise gcmd.error('Invalid carriages/coeffs for %s in EXPECTED' % (st_name,))
            fcoeffs = [
                cls._require_finite(gcmd, v, 'EXPECTED[%s].coeffs[%d]' % (st_name, idx))
                for idx, v in enumerate(coeffs)
            ]
            cleaned[st_name] = {'carriages': carriages, 'coeffs': fcoeffs}
        return cleaned

    def _require_generic_kin(self, gcmd):
        toolhead, kin = self._toolhead_and_kin()
        if toolhead is None or not self._is_generic_cartesian(kin):
            raise gcmd.error('chopper_autotune_guard requires generic_cartesian kinematics')
        toolhead.flush_step_generation()
        max_v, max_a = toolhead.get_max_velocity()
        if not (_is_finite_number(max_v) and max_v > 0. and _is_finite_number(max_a) and max_a > 0.):
            raise gcmd.error('toolhead max_velocity/max_accel must be finite and positive')
        for idx, coord in enumerate(toolhead.get_position()[:4]):
            self._require_finite(gcmd, coord, 'toolhead.position[%d]' % (idx,))
        return toolhead, kin

    def _verify_kinematics(self, gcmd, kin, expected_map, axes):
        live_map = {}
        for ks in kin.kin_steppers:
            st_name = ks.get_name()
            raw_coeffs = ks.get_kin_coeffs()
            if len(raw_coeffs) != 3:
                raise gcmd.error("live stepper '%s' has invalid kin_coeffs length" % (st_name,))
            fcoeffs = [
                self._require_finite(gcmd, v, "live stepper '%s' kin_coeffs[%d]" % (st_name, idx))
                for idx, v in enumerate(raw_coeffs)
            ]
            live_map[st_name] = ([c.get_name() for c in ks.get_carriages()], fcoeffs)

        for st_name in sorted(expected_map):
            spec = expected_map[st_name]
            if st_name not in live_map:
                raise gcmd.error(
                    "expected stepper '%s' is missing from live generic_cartesian kinematics"
                    % (st_name,)
                )
            live_carriages, live_coeffs = live_map[st_name]
            if live_carriages != spec['carriages']:
                raise gcmd.error(
                    "live stepper '%s' controls carriages %r != expected %r"
                    % (st_name, live_carriages, spec['carriages'])
                )
            if not all(
                math.isfinite(a) and math.isfinite(b) and abs(a - b) <= 1e-9
                for a, b in zip(live_coeffs, spec['coeffs'])
            ):
                raise gcmd.error(
                    "live stepper '%s' has kin_coeffs %s != expected %s "
                    '(SET_STEPPER_CARRIAGES modified runtime kinematics)'
                    % (st_name, live_coeffs, spec['coeffs'])
                )
        for ax in axes:
            idx = 'xyz'.index(ax)
            for st_name in sorted(live_map):
                if st_name not in expected_map:
                    coeff = live_map[st_name][1][idx]
                    if not (math.isfinite(coeff) and abs(coeff) <= 1e-9):
                        raise gcmd.error(
                            "unexpected stepper '%s' has non-zero %s coefficient %r"
                            % (st_name, ax.upper(), coeff)
                        )

    def _verify_no_coupled_idex_modes(self, gcmd, dc_mod, axes='xy'):
        if dc_mod is None:
            return
        axis_indices = {'xyz'.index(ax) for ax in axes}
        for short_name, dc in dc_mod.dc_rails.items():
            if dc.axis in axis_indices:
                self._require_finite(gcmd, dc.scale, "dual_carriage '%s' scale" % (short_name,))
                self._require_finite(gcmd, dc.offset, "dual_carriage '%s' offset" % (short_name,))
                if dc.mode in ('COPY', 'MIRROR'):
                    raise gcmd.error(
                        "dual_carriage '%s' on axis %s is in mode %s (COPY/MIRROR forbidden)"
                        % (short_name, 'XYZ'[dc.axis], dc.mode)
                    )

    def _verify_idex_structural_safety(self, gcmd, dc_mod, axes='xy'):
        """Verify before homing or moving that every multi-carriage XY axis has paired
        rails, finite bounds/endstops, positive safe_distance > 0, and no COPY/MIRROR."""
        if dc_mod is None:
            return
        self._verify_no_coupled_idex_modes(gcmd, dc_mod, 'xy')
        check_indices = {'xyz'.index(ax) for ax in axes} | ({0, 1} & set(dc_mod.get_axes()))
        for ax_idx in sorted(check_indices):
            if ax_idx not in dc_mod.get_axes():
                continue
            axis_dcs = [
                (name, dc) for name, dc in dc_mod.dc_rails.items() if dc.axis == ax_idx
            ]
            for short_name, dc in axis_dcs:
                pmin = self._require_finite(
                    gcmd, dc.rail.position_min, "carriage '%s' position_min" % (short_name,)
                )
                pmax = self._require_finite(
                    gcmd, dc.rail.position_max, "carriage '%s' position_max" % (short_name,)
                )
                if not (pmin < pmax):
                    raise gcmd.error(
                        "carriage '%s' has invalid range [%g, %g]" % (short_name, pmin, pmax)
                    )
                self._require_finite(
                    gcmd,
                    dc.rail.get_homing_info().position_endstop,
                    "carriage '%s' position_endstop" % (short_name,),
                )
                if len(axis_dcs) > 1:
                    if dc.dual_rail is None or dc.safe_dist is None:
                        raise gcmd.error(
                            "carriage '%s' on multi-carriage axis %s lacks confirmed peer link "
                            'or positive safe_distance (%r)'
                            % (short_name, 'XYZ'[ax_idx], dc.safe_dist)
                        )
                    sdist = self._require_finite(
                        gcmd, dc.safe_dist, "carriage '%s' safe_distance" % (short_name,)
                    )
                    if not (sdist > 0.):
                        raise gcmd.error(
                            "carriage '%s' on multi-carriage axis %s requires safe_distance > 0 "
                            '(got %g)'
                            % (short_name, 'XYZ'[ax_idx], sdist)
                        )
            if len(axis_dcs) == 2:
                (_n0, dc0), (_n1, dc1) = axis_dcs
                e0 = float(dc0.rail.get_homing_info().position_endstop)
                e1 = float(dc1.rail.get_homing_info().position_endstop)
                order = dc_mod.get_dc_order(dc0, dc1)
                endstop_gap = (e1 - e0) if order < 0 else (e0 - e1) if order > 0 else 0.0
                req_safe = max(float(dc0.safe_dist), float(dc1.safe_dist))
                if not (endstop_gap > req_safe):
                    raise gcmd.error(
                        'empty or zero-width post-homing safe IDEX range on axis %s '
                        '(endstop gap %g <= safe_distance %g)'
                        % ('XYZ'[ax_idx], endstop_gap, req_safe)
                    )

    def _allowed_axis_range(self, gcmd, kin, toolhead, axis_idx):
        lim_lo, lim_hi = kin.limits[axis_idx]
        lo = self._require_finite(gcmd, lim_lo, 'kin.limits[%d][0]' % (axis_idx,))
        hi = self._require_finite(gcmd, lim_hi, 'kin.limits[%d][1]' % (axis_idx,))
        if lo > hi:
            raise gcmd.error('axis %s is not homed' % ('XYZ'[axis_idx],))
        dc_mod = getattr(kin, 'dc_module', None)
        if dc_mod is not None and axis_idx in dc_mod.get_axes():
            dc_lo, dc_hi = dc_mod.get_kin_range(toolhead, axis_idx)
            f_dc_lo = self._require_finite(gcmd, dc_lo, 'dc_range[%d][0]' % (axis_idx,))
            f_dc_hi = self._require_finite(gcmd, dc_hi, 'dc_range[%d][1]' % (axis_idx,))
            lo = max(lo, f_dc_lo)
            hi = min(hi, f_dc_hi)
        if not (lo < hi):
            raise gcmd.error(
                'empty or zero-width safe IDEX/kinematic range [%g, %g] on axis %s'
                % (lo, hi, 'XYZ'[axis_idx])
            )
        return lo, hi

    def _verify_axis_idex_state(self, gcmd, dc_mod, toolhead, axis_idx,
                                expected_primary=None, expected_parked_pos=None,
                                target_phys=None):
        if dc_mod is None or axis_idx not in dc_mod.get_axes():
            return
        cur_pos = toolhead.get_position()
        axis_dcs = [
            (name, dc) for name, dc in dc_mod.dc_rails.items() if dc.axis == axis_idx
        ]
        if expected_primary is None:
            prim_list = [r.rail.get_name(short=True) for r in dc_mod.primary_rails if r.axis == axis_idx]
            if not prim_list:
                raise gcmd.error('no primary dual_carriage rail configured on axis %s' % ('XYZ'[axis_idx],))
            expected_primary = prim_list[0]
        if expected_primary not in dc_mod.dc_rails:
            raise gcmd.error(
                "expected PRIMARY carriage '%s' is missing from dual_carriage rails on axis %s"
                % (expected_primary, 'XYZ'[axis_idx])
            )
        primary_dc = dc_mod.dc_rails[expected_primary]
        if primary_dc.axis != axis_idx:
            raise gcmd.error(
                "carriage '%s' belongs to axis %s, expected %s"
                % (expected_primary, 'XYZ'[primary_dc.axis], 'XYZ'[axis_idx])
            )
        p_scale = self._require_finite(gcmd, primary_dc.scale, "carriage '%s' scale" % (expected_primary,))
        p_offset = self._require_finite(gcmd, primary_dc.offset, "carriage '%s' offset" % (expected_primary,))
        p_pos = self._require_finite(
            gcmd, primary_dc.get_axis_position(cur_pos), "carriage '%s' tracked_pos" % (expected_primary,)
        )
        if (primary_dc.mode != 'PRIMARY'
                or not (abs(p_scale - 1.0) <= 1e-9)
                or not (abs(p_offset) <= 1e-5)):
            raise gcmd.error(
                "carriage '%s' on axis %s is not cleanly active in PRIMARY mode "
                '(mode=%s, scale=%g, offset=%g)'
                % (expected_primary, 'XYZ'[axis_idx], primary_dc.mode, p_scale, p_offset)
            )

        check_phys = p_pos if target_phys is None else target_phys
        for peer_name, peer_dc in axis_dcs:
            if peer_dc is primary_dc:
                continue
            peer_scale = self._require_finite(gcmd, peer_dc.scale, "carriage '%s' scale" % (peer_name,))
            peer_pos = self._require_finite(
                gcmd, peer_dc.get_axis_position(cur_pos), "carriage '%s' tracked_pos" % (peer_name,)
            )
            if peer_dc.mode != 'INACTIVE' or not (abs(peer_scale) <= 1e-9):
                raise gcmd.error(
                    "peer carriage '%s' on axis %s is in mode %s (expected INACTIVE)"
                    % (peer_name, 'XYZ'[axis_idx], peer_dc.mode)
                )
            want_park = (
                expected_parked_pos if expected_parked_pos is not None
                else self._require_finite(
                    gcmd,
                    peer_dc.rail.get_homing_info().position_endstop,
                    "peer carriage '%s' position_endstop" % (peer_name,),
                )
            )
            if not (abs(peer_pos - want_park) <= 1e-3):
                raise gcmd.error(
                    "peer carriage '%s' on axis %s is at %g != expected parked position %g"
                    % (peer_name, 'XYZ'[axis_idx], peer_pos, want_park)
                )
            sdist = self._require_finite(
                gcmd, primary_dc.safe_dist, "carriage '%s' safe_distance" % (expected_primary,)
            )
            order = dc_mod.get_dc_order(primary_dc, peer_dc)
            if order < 0:
                cur_gap = peer_pos - p_pos
                end_gap = peer_pos - check_phys
            elif order > 0:
                cur_gap = p_pos - peer_pos
                end_gap = check_phys - peer_pos
            else:
                raise gcmd.error(
                    "ambiguous dual_carriage order between '%s' and '%s'"
                    % (expected_primary, peer_name)
                )
            if not (cur_gap >= sdist - 1e-6 and end_gap >= sdist - 1e-6):
                raise gcmd.error(
                    "IDEX clearance violation between '%s' and parked peer '%s' on axis %s "
                    '(min gap %g < safe_distance %g)'
                    % (expected_primary, peer_name, 'XYZ'[axis_idx], min(cur_gap, end_gap), sdist)
                )

    def _verify_carriage_and_idex(self, gcmd, kin, toolhead, carriage, axis,
                                  peer_pos=None, primary_overrides=None,
                                  parked_overrides=None, target_phys=None):
        axis_idx = 'xyz'.index(axis)
        if carriage not in kin.carriages:
            raise gcmd.error("unknown carriage '%s'" % (carriage,))
        c_obj = kin.carriages[carriage]
        if c_obj.get_axis() != axis_idx:
            raise gcmd.error(
                "carriage '%s' belongs to axis %s, expected %s"
                % (carriage, 'xyz'[c_obj.get_axis()], axis)
            )
        dc_mod = getattr(kin, 'dc_module', None)
        self._verify_idex_structural_safety(gcmd, dc_mod, 'xy')
        if dc_mod is None:
            return
        primary_map = dict(primary_overrides or {})
        parked_map = dict(parked_overrides or {})
        if axis_idx in dc_mod.get_axes():
            if primary_map.get(axis) is not None and primary_map[axis] != carriage:
                raise gcmd.error(
                    'PRIMARY_%s=%s conflicts with CARRIAGE=%s'
                    % (axis.upper(), primary_map[axis], carriage)
                )
            primary_map[axis] = carriage
            if peer_pos is not None:
                if (parked_map.get(axis) is not None
                        and not (abs(parked_map[axis] - peer_pos) <= 1e-6)):
                    raise gcmd.error(
                        'PARKED_%s=%g conflicts with PEER_POS=%g'
                        % (axis.upper(), parked_map[axis], peer_pos)
                    )
                parked_map[axis] = peer_pos
        elif peer_pos is not None:
            raise gcmd.error(
                'PEER_POS is only valid when AXIS=%s is a dual_carriage axis' % (axis,)
            )
        for check_idx in (0, 1):
            if check_idx in dc_mod.get_axes():
                ax_name = 'xy'[check_idx]
                self._verify_axis_idex_state(
                    gcmd,
                    dc_mod,
                    toolhead,
                    check_idx,
                    expected_primary=primary_map.get(ax_name),
                    expected_parked_pos=parked_map.get(ax_name),
                    target_phys=(target_phys if check_idx == axis_idx else None),
                )

    def _verify_no_active_coordinate_transforms(self, gcmd, gm, toolhead):
        bm = self.printer.lookup_object('bed_mesh', None)
        if bm is not None:
            bm_status = bm.get_status(0.) if hasattr(bm, 'get_status') else {}
            active_profile = bm_status.get('profile_name') or getattr(bm, 'loaded', '')
            active_zmesh = bm.get_mesh() if hasattr(bm, 'get_mesh') else None
            fade_target = getattr(bm, 'fade_target', 0.0)
            f_fade = self._require_finite(gcmd, 0.0 if fade_target is None else fade_target,
                                          'bed_mesh.fade_target')
            if active_profile or active_zmesh is not None or not (abs(f_fade) <= 1e-9):
                raise gcmd.error(
                    'active bed_mesh transform must be cleared with BED_MESH_CLEAR '
                    'before CHOPPER_GUARD_MOVE'
                )

        bt = self.printer.lookup_object('bed_tilt', None)
        if bt is not None:
            raw_x = getattr(bt, 'x_adjust', 0.0)
            raw_y = getattr(bt, 'y_adjust', 0.0)
            raw_z = getattr(bt, 'z_adjust', 0.0)
            x_adj = self._require_finite(gcmd, 0.0 if raw_x is None else raw_x, 'bed_tilt.x_adjust')
            y_adj = self._require_finite(gcmd, 0.0 if raw_y is None else raw_y, 'bed_tilt.y_adjust')
            z_adj = self._require_finite(gcmd, 0.0 if raw_z is None else raw_z, 'bed_tilt.z_adjust')
            if not (abs(x_adj) <= 1e-12 and abs(y_adj) <= 1e-12 and abs(z_adj) <= 1e-12):
                raise gcmd.error(
                    'active bed_tilt transform (%g, %g, %g) couples Z into X/Y moves'
                    % (x_adj, y_adj, z_adj)
                )

        sk = self.printer.lookup_object('skew_correction', None)
        if sk is not None:
            has_skew = getattr(sk, 'skew', None) is not None
            for attr in ('xy_factor', 'xz_factor', 'yz_factor'):
                raw_f = getattr(sk, attr, 0.0)
                val_f = self._require_finite(gcmd, 0.0 if raw_f is None else raw_f,
                                             'skew_correction.' + attr)
                if not (abs(val_f) <= 1e-12):
                    has_skew = True
            if has_skew:
                raise gcmd.error(
                    'active skew_correction transform must be cleared before CHOPPER_GUARD_MOVE'
                )

        seen = set()
        cur = getattr(gm, 'move_transform', None)
        while cur is not None and cur is not toolhead:
            if id(cur) in seen:
                raise gcmd.error('cyclic gcode_move move_transform chain detected')
            seen.add(id(cur))
            cls_name = type(cur).__name__
            inst_dict = getattr(cur, '__dict__', {})
            if cur is bm and cls_name == 'BedMesh' and 'move' not in inst_dict:
                cur = getattr(cur, 'next_transform', None) or getattr(cur, 'toolhead', None)
            elif cur is sk and cls_name == 'SkewCorrection' and 'move' not in inst_dict:
                cur = getattr(cur, 'next_transform', None)
            elif cur is bt and cls_name == 'BedTilt' and 'move' not in inst_dict:
                cur = getattr(cur, 'next_transform', None)
            else:
                raise gcmd.error(
                    'active or unverified gcode_move transform (%s) is forbidden during '
                    'CHOPPER_GUARD_MOVE'
                    % (cls_name,)
                )

        tr_pos = gm.position_with_transform()
        th_pos = toolhead.get_position()
        for idx in range(min(4, len(tr_pos), len(th_pos))):
            f_tr = self._require_finite(gcmd, tr_pos[idx], 'transform_position[%d]' % (idx,))
            f_th = self._require_finite(gcmd, th_pos[idx], 'toolhead_position[%d]' % (idx,))
            if not (abs(f_tr - f_th) <= 1e-5):
                raise gcmd.error(
                    'coordinate transform offset detected on axis %d (%g != %g)'
                    % (idx, f_tr, f_th)
                )

    @classmethod
    def _decode_tmc_expect(cls, gcmd):
        raw_hex = gcmd.get('TMC_EXPECT', '').strip()
        if not raw_hex:
            return None
        try:
            decoded = json.loads(bytes.fromhex(raw_hex).decode('utf-8'))
        except Exception as exc:
            raise gcmd.error('Malformed TMC_EXPECT payload: %s' % (exc,))
        if not isinstance(decoded, dict) or not decoded:
            raise gcmd.error('TMC_EXPECT payload must be a non-empty TMC section mapping')
        cleaned = {}
        for tmc_sec, fields_map in decoded.items():
            if (not isinstance(tmc_sec, str) or not tmc_sec.strip()
                    or not isinstance(fields_map, dict) or not fields_map):
                raise gcmd.error('Invalid TMC section entry in TMC_EXPECT')
            fmap = {}
            for field_name, val in fields_map.items():
                if not isinstance(field_name, str) or not field_name or type(val) is not int:
                    raise gcmd.error(
                        'Invalid field %r=%r for [%s] in TMC_EXPECT' % (field_name, val, tmc_sec)
                    )
                fmap[field_name] = int(val)
            cleaned[tmc_sec] = fmap
        return cleaned

    def _verify_tmc_fields(self, gcmd, expected_tmc):
        for tmc_sec in sorted(expected_tmc):
            fields_map = expected_tmc[tmc_sec]
            tmc_obj = self.printer.lookup_object(tmc_sec, None)
            if tmc_obj is None:
                raise gcmd.error(
                    "expected TMC object '[%s]' is missing from running Klipper" % (tmc_sec,)
                )
            mcu_tmc = getattr(tmc_obj, 'mcu_tmc', None)
            fields_helper = getattr(tmc_obj, 'fields', None)
            if fields_helper is None and mcu_tmc is not None and hasattr(mcu_tmc, 'get_fields'):
                fields_helper = mcu_tmc.get_fields()
            if mcu_tmc is None or fields_helper is None:
                raise gcmd.error(
                    "TMC object '[%s]' does not expose live register fields" % (tmc_sec,)
                )
            cmdhelper = getattr(getattr(tmc_obj, 'get_status', None), '__self__', None)
            read_regs = getattr(cmdhelper, 'read_registers', None)
            if read_regs is None:
                read_regs = ('CHOPCONF',)
            read_tr = getattr(cmdhelper, 'read_translate', None)
            reg_cache = {}
            for field_name in sorted(fields_map):
                want = fields_map[field_name]
                reg_name = fields_helper.lookup_register(field_name)
                if reg_name is None:
                    raise gcmd.error("[%s] unknown TMC field '%s'" % (tmc_sec, field_name))
                if reg_name not in reg_cache:
                    if reg_name in read_regs:
                        try:
                            raw_val = mcu_tmc.get_register(reg_name)
                        except Exception as exc:
                            raise gcmd.error(
                                "[%s] failed reading %s from driver: %s" % (tmc_sec, reg_name, exc)
                            )
                        eff_reg = reg_name
                        if callable(read_tr):
                            eff_reg, raw_val = read_tr(reg_name, raw_val)
                        reg_cache[reg_name] = (eff_reg, raw_val)
                    elif reg_name in getattr(fields_helper, 'registers', {}):
                        reg_cache[reg_name] = (reg_name, fields_helper.registers[reg_name])
                    else:
                        raise gcmd.error(
                            "[%s] register %s is unavailable for readback" % (tmc_sec, reg_name)
                        )
                eff_reg, raw_val = reg_cache[reg_name]
                actual = fields_helper.get_field(field_name, raw_val, eff_reg)
                if type(actual) is not int or int(actual) != int(want):
                    raise gcmd.error(
                        "[%s] live field '%s' is %r != expected %r"
                        % (tmc_sec, field_name, actual, want)
                    )

    def cmd_CHOPPER_GUARD_CHECK(self, gcmd):
        self._require_intact_commands(gcmd)
        self._require_allowed_params(gcmd, 'CHOPPER_GUARD_CHECK', CHECK_ALLOWED_PARAMS)
        token = self._require_token(gcmd)
        axes = self._parse_axes(gcmd, 'AXES', 'xy')
        req_homed = self._parse_axes(gcmd, 'REQUIRE_HOMED', '', allow_empty=True)
        expected = self._decode_expected(gcmd)
        tmc_expect = self._decode_tmc_expect(gcmd)
        toolhead, kin = self._require_generic_kin(gcmd)
        dc_ok, dc_reason = self._dual_carriage_integrity(kin)
        if not dc_ok:
            raise gcmd.error('refusing guarded check: %s' % (dc_reason,))
        tmc_ok, tmc_reason = self._driver_commands_integrity()
        if not tmc_ok:
            raise gcmd.error('refusing guarded check: %s' % (tmc_reason,))
        modal_ok, modal_reason = self._modal_commands_integrity()
        if not modal_ok:
            raise gcmd.error('refusing guarded check: %s' % (modal_reason,))
        self._verify_kinematics(gcmd, kin, expected, axes)
        dc_mod = getattr(kin, 'dc_module', None)
        self._verify_idex_structural_safety(gcmd, dc_mod, axes)
        if tmc_expect is not None:
            self._verify_tmc_fields(gcmd, tmc_expect)
        if req_homed:
            homed = kin.get_status(0.).get('homed_axes', '')
            missing = [ax.upper() for ax in req_homed if ax not in homed]
            if missing:
                raise gcmd.error('axes not homed: %s' % (', '.join(missing),))
            self._verify_continuous_xy_holding(gcmd, kin, req_homed)
        carriage = gcmd.get('CARRIAGE', '').strip()
        if carriage:
            axis = self._parse_axes(gcmd, 'AXIS', '')
            if len(axis) != 1:
                raise gcmd.error('AXIS=x or AXIS=y is required with CARRIAGE=')
            peer_pos = self._get_finite_float(gcmd, 'PEER_POS', None)
            primary_ov = {
                'x': gcmd.get('PRIMARY_X', '').strip() or None,
                'y': gcmd.get('PRIMARY_Y', '').strip() or None,
            }
            parked_ov = {
                'x': self._get_finite_float(gcmd, 'PARKED_X', None),
                'y': self._get_finite_float(gcmd, 'PARKED_Y', None),
            }
            self._verify_carriage_and_idex(
                gcmd, kin, toolhead, carriage, axis,
                peer_pos=peer_pos, primary_overrides=primary_ov, parked_overrides=parked_ov,
            )
        self.last_token = token
        self.last_op = 'check'

    def cmd_CHOPPER_GUARD_HOME(self, gcmd):
        self._require_intact_commands(gcmd)
        self._require_allowed_params(gcmd, 'CHOPPER_GUARD_HOME', HOME_ALLOWED_PARAMS)
        token = self._require_token(gcmd)
        axes = self._parse_axes(gcmd, 'AXES', 'xy')
        req_holding = bool(gcmd.get_int('REQUIRE_HOLDING', 0, minval=0, maxval=1))
        expected_accel = self._get_finite_float(gcmd, 'ACCEL', None, above=0.)
        set_g90 = bool(gcmd.get_int('SET_G90', 0, minval=0, maxval=1))
        expected = self._decode_expected(gcmd)
        toolhead, kin = self._require_generic_kin(gcmd)
        g28_ok, expected_g28, g28_reason = self._g28_integrity()
        if not g28_ok:
            raise gcmd.error('refusing guarded G28: %s' % (g28_reason,))
        dc_ok, dc_reason = self._dual_carriage_integrity(kin)
        if not dc_ok:
            raise gcmd.error('refusing guarded G28: %s' % (dc_reason,))
        tmc_ok, tmc_reason = self._driver_commands_integrity()
        if not tmc_ok:
            raise gcmd.error('refusing guarded G28: %s' % (tmc_reason,))
        modal_ok, modal_reason = self._modal_commands_integrity()
        if not modal_ok:
            raise gcmd.error('refusing guarded G28: %s' % (modal_reason,))
        if expected_accel is not None:
            self._apply_native_accel(gcmd, toolhead, expected_accel)
        raw_max_v, raw_max_a = toolhead.get_max_velocity()
        max_v = self._require_finite(gcmd, raw_max_v, 'toolhead.max_velocity')
        max_a = self._require_finite(gcmd, raw_max_a, 'toolhead.max_accel')
        if not (max_v > 0.) or (
            self._configured_max_velocity is not None
            and max_v > self._configured_max_velocity * (1.0 + 1e-6)
        ):
            raise gcmd.error(
                'live toolhead max_velocity %g exceeds configured [printer] max_velocity %s'
                % (max_v, self._configured_max_velocity)
            )
        if not (max_a > 0.) or (
            self._configured_max_accel is not None
            and max_a > self._configured_max_accel * (1.0 + 1e-6)
        ):
            raise gcmd.error(
                'live toolhead max_accel %g exceeds configured [printer] max_accel %s'
                % (max_a, self._configured_max_accel)
            )
        if expected_accel is not None and not (
            abs(max_a - expected_accel) <= max(1e-2, expected_accel * 1e-5)
        ):
            raise gcmd.error(
                'live toolhead max_accel %g does not match expected %g before G28'
                % (max_a, expected_accel)
            )
        if set_g90:
            gm = self.printer.lookup_object('gcode_move')
            gm.cmd_G90(self.gcode.create_gcode_command('G90', 'G90', {}))
        self._verify_kinematics(gcmd, kin, expected, axes)
        dc_mod = getattr(kin, 'dc_module', None)
        self._verify_idex_structural_safety(gcmd, dc_mod, axes)
        if req_holding:
            self._verify_continuous_xy_holding(gcmd, kin, axes)

        before_homed = kin.get_status(0.).get('homed_axes', '')
        se_obj = self.printer.lookup_object('stepper_enable', None)
        before_steppers = (
            dict(se_obj.get_status(0.).get('steppers', {}))
            if se_obj is not None and hasattr(se_obj, 'get_status') else {}
        )

        # Clear homing state and pre-existing holding trust on the requested axes first so
        # a skipped/failed homing cannot leave stale coordinates trusted.
        self._attach_enable_callbacks()
        for st_name in self._xy_steppers_for_axes(kin, axes):
            self._trusted_holding.discard(st_name)
        kin.clear_homing_state(axes)
        g28_line = 'G28 ' + ' '.join(ax.upper() for ax in axes)
        g28_params = {ax.upper(): '' for ax in axes}
        g28_cmd = self.gcode.create_gcode_command('G28', g28_line, g28_params)
        try:
            expected_g28(g28_cmd)
        except self.printer.command_error as exc:
            # Preserve Klipper's native PrinterHoming.cmd_G28 protection (stepper_enable.motor_off):
            # never re-enable Z or retry G28 after a firmware homing failure.
            after_homed = kin.get_status(0.).get('homed_axes', '')
            after_steppers = (
                dict(se_obj.get_status(0.).get('steppers', {}))
                if se_obj is not None and hasattr(se_obj, 'get_status') else {}
            )
            all_off = bool(after_steppers) and not any(after_steppers.values())
            z_steppers = {
                ks.get_name() for ks in kin.kin_steppers
                if len(ks.get_kin_coeffs()) >= 3
                and _is_finite_number(ks.get_kin_coeffs()[2])
                and abs(float(ks.get_kin_coeffs()[2])) > 1e-9
            }
            z_dropped = ('z' in before_homed and 'z' not in after_homed) or any(
                before_steppers.get(st_name, False) and not after_steppers.get(st_name, False)
                for st_name in z_steppers
            )
            if all_off:
                raise gcmd.error(
                    '%s (Klipper G28 failure disabled all motors and cleared homing; '
                    'check Z position before continuing)'
                    % (exc,)
                )
            if z_dropped:
                raise gcmd.error(
                    '%s (Klipper G28 failure dropped Z holding or homing; '
                    'check Z position before continuing)'
                    % (exc,)
                )
            raise
        toolhead.wait_moves()
        toolhead.flush_step_generation()

        self._require_intact_commands(gcmd)
        g28_ok_after, _, g28_reason_after = self._g28_integrity()
        if not g28_ok_after:
            raise gcmd.error('G28 handler changed during homing: %s' % (g28_reason_after,))
        self._verify_kinematics(gcmd, kin, expected, axes)
        homed = kin.get_status(0.).get('homed_axes', '')
        missing = [ax.upper() for ax in axes if ax not in homed]
        if missing:
            raise gcmd.error('G28 did not leave expected axes homed: %s' % (', '.join(missing),))
        self._verify_continuous_xy_holding(gcmd, kin, axes)
        self._verify_idex_structural_safety(gcmd, dc_mod, axes)
        cur_pos = toolhead.get_position()
        for idx, coord in enumerate(cur_pos[:4]):
            self._require_finite(gcmd, coord, 'post-G28 toolhead.position[%d]' % (idx,))
        if dc_mod is not None:
            for ax in axes:
                ax_idx = 'xyz'.index(ax)
                if ax_idx in dc_mod.get_axes():
                    kin.update_limits(ax_idx, dc_mod.get_kin_range(toolhead, ax_idx))
        for ax in axes:
            self._allowed_axis_range(gcmd, kin, toolhead, 'xyz'.index(ax))
        if dc_mod is not None:
            for ax in axes:
                ax_idx = 'xyz'.index(ax)
                if ax_idx in dc_mod.get_axes():
                    self._verify_axis_idex_state(gcmd, dc_mod, toolhead, ax_idx)
                    prim_dc = next(r for r in dc_mod.primary_rails if r.axis == ax_idx)
                    prim_endstop = self._require_finite(
                        gcmd, prim_dc.rail.get_homing_info().position_endstop, 'primary endstop'
                    )
                    if not (abs(float(cur_pos[ax_idx]) - prim_endstop) <= 1e-3):
                        raise gcmd.error(
                            'G28 did not place primary carriage on axis %s at endstop %g (got %g)'
                            % (ax.upper(), prim_endstop, cur_pos[ax_idx])
                        )
        for ax in axes:
            ax_idx = 'xyz'.index(ax)
            if dc_mod is None or ax_idx not in dc_mod.get_axes():
                prim_c = next(c for c in kin.primary_carriages if c.get_axis() == ax_idx)
                endstop = self._require_finite(
                    gcmd, prim_c.get_rail().get_homing_info().position_endstop, 'axis endstop'
                )
                if not (abs(float(cur_pos[ax_idx]) - endstop) <= 1e-3):
                    raise gcmd.error(
                        'G28 did not place axis %s at endstop %g (got %g)'
                        % (ax.upper(), endstop, cur_pos[ax_idx])
                    )
        self.last_token = token
        self.last_op = 'home'

    def cmd_CHOPPER_GUARD_ACTIVATE_CARRIAGE(self, gcmd):
        self._require_intact_commands(gcmd)
        self._require_allowed_params(
            gcmd, 'CHOPPER_GUARD_ACTIVATE_CARRIAGE', ACTIVATE_ALLOWED_PARAMS
        )
        token = self._require_token(gcmd)
        expected = self._decode_expected(gcmd)
        carriage = gcmd.get('CARRIAGE', '').strip()
        if not carriage:
            raise gcmd.error('CHOPPER_GUARD_ACTIVATE_CARRIAGE requires CARRIAGE=')
        toolhead, kin = self._require_generic_kin(gcmd)
        dc_ok, dc_reason = self._dual_carriage_integrity(kin)
        if not dc_ok:
            raise gcmd.error('refusing carriage activation: %s' % (dc_reason,))
        tmc_ok, tmc_reason = self._driver_commands_integrity()
        if not tmc_ok:
            raise gcmd.error('refusing carriage activation: %s' % (tmc_reason,))
        modal_ok, modal_reason = self._modal_commands_integrity()
        if not modal_ok:
            raise gcmd.error('refusing carriage activation: %s' % (modal_reason,))
        self._verify_kinematics(gcmd, kin, expected, 'xy')
        homed = kin.get_status(0.).get('homed_axes', '')
        if 'x' not in homed or 'y' not in homed:
            raise gcmd.error(
                'X and Y must both be homed before carriage activation (homed=%r)' % (homed,)
            )
        self._verify_continuous_xy_holding(gcmd, kin, 'xy')
        dc_mod = getattr(kin, 'dc_module', None)
        if dc_mod is None or carriage not in dc_mod.dc_rails:
            raise gcmd.error(
                "carriage '%s' is not a dual_carriage rail on generic_cartesian" % (carriage,)
            )
        self._verify_idex_structural_safety(gcmd, dc_mod, 'xy')
        target_dc = dc_mod.dc_rails[carriage]
        if target_dc.axis not in (0, 1):
            raise gcmd.error(
                "carriage '%s' is on axis %s (only X/Y supported)"
                % (carriage, 'XYZ'[target_dc.axis])
            )
        dc_mod.activate_dc_mode(target_dc, 'PRIMARY')
        toolhead.flush_step_generation()
        self._verify_continuous_xy_holding(gcmd, kin, 'xy')
        p_scale = self._require_finite(gcmd, target_dc.scale, "carriage '%s' scale" % (carriage,))
        p_offset = self._require_finite(
            gcmd, target_dc.offset, "carriage '%s' offset" % (carriage,)
        )
        if (target_dc.mode != 'PRIMARY'
                or not (abs(p_scale - 1.0) <= 1e-9)
                or not (abs(p_offset) <= 1e-5)):
            raise gcmd.error(
                "carriage '%s' did not enter clean PRIMARY mode (mode=%s, scale=%g, offset=%g)"
                % (carriage, target_dc.mode, p_scale, p_offset)
            )
        for peer_name, peer_dc in dc_mod.dc_rails.items():
            if peer_dc is not target_dc and peer_dc.axis == target_dc.axis:
                peer_scale = self._require_finite(
                    gcmd, peer_dc.scale, "carriage '%s' scale" % (peer_name,)
                )
                if peer_dc.mode != 'INACTIVE' or not (abs(peer_scale) <= 1e-9):
                    raise gcmd.error(
                        "peer carriage '%s' is not INACTIVE after activating '%s' (mode=%s)"
                        % (peer_name, carriage, peer_dc.mode)
                    )
        cur_pos = toolhead.get_position()
        for idx, coord in enumerate(cur_pos[:4]):
            self._require_finite(gcmd, coord, 'post-activate toolhead.position[%d]' % (idx,))
        self.last_token = token
        self.last_op = 'activate_carriage'

    def cmd_CHOPPER_GUARD_MOVE(self, gcmd):
        self._require_intact_commands(gcmd)
        token = self._require_token(gcmd)
        self._require_allowed_params(gcmd, 'CHOPPER_GUARD_MOVE', MOVE_ALLOWED_PARAMS)
        expected = self._decode_expected(gcmd)
        carriage = gcmd.get('CARRIAGE', '').strip()
        if not carriage:
            raise gcmd.error('CHOPPER_GUARD_MOVE requires CARRIAGE=')
        axis = self._parse_axes(gcmd, 'AXIS', '')
        if len(axis) != 1:
            raise gcmd.error('CHOPPER_GUARD_MOVE requires single AXIS=x or AXIS=y')
        other_axis = 'Y' if axis == 'x' else 'X'
        if gcmd.get(other_axis, None) is not None:
            raise gcmd.error(
                'CHOPPER_GUARD_MOVE with AXIS=%s forbids %s= cross-axis coordinate'
                % (axis, other_axis)
            )
        target_coord = self._get_finite_float(gcmd, axis.upper())
        feed = self._get_finite_float(gcmd, 'F', above=0.)
        expected_accel = self._get_finite_float(gcmd, 'ACCEL', None, above=0.)
        set_accel = bool(gcmd.get_int('SET_ACCEL', 0, minval=0, maxval=1))
        check_mcr = bool(gcmd.get_int('CHECK_MCR', 0, minval=0, maxval=1))
        base_x = self._get_finite_float(gcmd, 'BASE_X')
        base_y = self._get_finite_float(gcmd, 'BASE_Y')
        expected_sf = self._get_finite_float(gcmd, 'SPEED_FACTOR', 1.0, above=0.)
        wait = bool(gcmd.get_int('WAIT', 0, minval=0, maxval=1))
        peer_pos = self._get_finite_float(gcmd, 'PEER_POS', None)
        primary_ov = {
            'x': gcmd.get('PRIMARY_X', '').strip() or None,
            'y': gcmd.get('PRIMARY_Y', '').strip() or None,
        }
        parked_ov = {
            'x': self._get_finite_float(gcmd, 'PARKED_X', None),
            'y': self._get_finite_float(gcmd, 'PARKED_Y', None),
        }

        toolhead, kin = self._require_generic_kin(gcmd)
        dc_ok, dc_reason = self._dual_carriage_integrity(kin)
        if not dc_ok:
            raise gcmd.error('refusing guarded move: %s' % (dc_reason,))
        tmc_ok, tmc_reason = self._driver_commands_integrity()
        if not tmc_ok:
            raise gcmd.error('refusing guarded move: %s' % (tmc_reason,))
        modal_ok, modal_reason = self._modal_commands_integrity()
        if not modal_ok:
            raise gcmd.error('refusing guarded move: %s' % (modal_reason,))
        if set_accel and expected_accel is not None:
            self._apply_native_accel(gcmd, toolhead, expected_accel)
        raw_max_v, raw_max_a = toolhead.get_max_velocity()
        max_v = self._require_finite(gcmd, raw_max_v, 'toolhead.max_velocity')
        max_a = self._require_finite(gcmd, raw_max_a, 'toolhead.max_accel')
        if (self._configured_max_accel is not None
                and max_a > self._configured_max_accel * (1.0 + 1e-6)):
            raise gcmd.error(
                'toolhead max_accel %g exceeds configured [printer] max_accel %g'
                % (max_a, self._configured_max_accel)
            )
        if expected_accel is not None and not (
                abs(max_a - expected_accel) <= max(1e-2, expected_accel * 1e-5)):
            raise gcmd.error(
                'live toolhead max_accel %g does not match expected %g '
                '(M204 override or SET_VELOCITY_LIMIT active)'
                % (max_a, expected_accel)
            )
        if check_mcr:
            mcr = getattr(toolhead, 'min_cruise_ratio', _SENTINEL)
            if mcr is not _SENTINEL and mcr is not None:
                f_mcr = self._require_finite(gcmd, mcr, 'toolhead.min_cruise_ratio')
                if abs(f_mcr) > 1e-6:
                    raise gcmd.error(
                        'live toolhead minimum_cruise_ratio %g is non-zero '
                        '(SET_VELOCITY_LIMIT active)'
                        % (f_mcr,)
                    )
            else:
                mad = getattr(toolhead, 'max_accel_to_decel', _SENTINEL)
                if mad is not _SENTINEL and mad is not None and expected_accel is not None:
                    f_mad = self._require_finite(gcmd, mad, 'toolhead.max_accel_to_decel')
                    if f_mad + max(1e-2, expected_accel * 1e-5) < expected_accel:
                        raise gcmd.error(
                            'live toolhead max_accel_to_decel %g caps acceleration below expected %g'
                            % (f_mad, expected_accel)
                        )
        self._verify_kinematics(gcmd, kin, expected, 'xy')
        homed = kin.get_status(0.).get('homed_axes', '')
        if 'x' not in homed or 'y' not in homed:
            raise gcmd.error('X and Y must both be homed before guarded move (homed=%r)' % (homed,))
        self._verify_continuous_xy_holding(gcmd, kin, 'xy')

        gm = self.printer.lookup_object('gcode_move')
        self._verify_no_active_coordinate_transforms(gcmd, gm, toolhead)
        gm_status = gm.get_status()
        if not gm_status.get('absolute_coordinates', False):
            raise gcmd.error('G90 absolute coordinates required; G91 relative mode is active')
        live_sf = self._require_finite(gcmd, gm_status.get('speed_factor', None), 'speed_factor')
        if not (abs(live_sf - expected_sf) <= 1e-6):
            raise gcmd.error(
                'speed_factor changed (%g != expected %g; M220 active)' % (live_sf, expected_sf)
            )
        cur_th = list(toolhead.get_position())
        gm_pos = gm_status['position']
        gm_gpos = gm_status['gcode_position']
        for idx in range(4):
            p_i = self._require_finite(gcmd, gm_pos[idx], 'gcode_move.position[%d]' % (idx,))
            self._require_finite(gcmd, gm_gpos[idx], 'gcode_move.gcode_position[%d]' % (idx,))
            self._require_finite(
                gcmd, gm_status['homing_origin'][idx], 'gcode_move.homing_origin[%d]' % (idx,)
            )
            if not (abs(p_i - float(cur_th[idx])) <= 1e-5):
                raise gcmd.error(
                    'gcode_move position[%d]=%g is out of sync with toolhead=%g'
                    % (idx, p_i, cur_th[idx])
                )
        live_bx = float(gm_pos[0]) - float(gm_gpos[0])
        live_by = float(gm_pos[1]) - float(gm_gpos[1])
        if not (abs(live_bx - base_x) <= 1e-4 and abs(live_by - base_y) <= 1e-4):
            raise gcmd.error(
                'G-code base offset changed (X=%g Y=%g != expected X=%g Y=%g; '
                'G92 or SET_GCODE_OFFSET active)'
                % (live_bx, live_by, base_x, base_y)
            )

        axis_idx = 'xyz'.index(axis)
        live_base = (live_bx, live_by)
        target_phys = self._require_finite(
            gcmd, target_coord + live_base[axis_idx], 'target_physical_position'
        )
        self._verify_carriage_and_idex(
            gcmd,
            kin,
            toolhead,
            carriage,
            axis,
            peer_pos=peer_pos,
            primary_overrides=primary_ov,
            parked_overrides=parked_ov,
            target_phys=target_phys,
        )

        lo_x, hi_x = self._allowed_axis_range(gcmd, kin, toolhead, 0)
        lo_y, hi_y = self._allowed_axis_range(gcmd, kin, toolhead, 1)
        phys_x = target_phys if axis_idx == 0 else float(cur_th[0])
        phys_y = target_phys if axis_idx == 1 else float(cur_th[1])
        if not (lo_x - 1e-6 <= phys_x <= hi_x + 1e-6):
            raise gcmd.error(
                'target physical X=%g is outside safe IDEX/kinematic range [%g, %g]'
                % (phys_x, lo_x, hi_x)
            )
        if not (lo_y - 1e-6 <= phys_y <= hi_y + 1e-6):
            raise gcmd.error(
                'target physical Y=%g is outside safe IDEX/kinematic range [%g, %g]'
                % (phys_y, lo_y, hi_y)
            )

        move_speed = self._require_finite(gcmd, feed * float(gm.speed_factor), 'move_speed')
        if not (move_speed > 0.):
            raise gcmd.error('computed move speed must be positive')
        if move_speed > max_v * (1.0 + 1e-6):
            raise gcmd.error(
                'requested head velocity %g exceeds live toolhead max_velocity %g '
                '(SET_VELOCITY_LIMIT active)'
                % (move_speed, max_v)
            )
        if (self._configured_max_velocity is not None
                and move_speed > self._configured_max_velocity * (1.0 + 1e-6)):
            raise gcmd.error(
                'requested head velocity %g exceeds configured [printer] max_velocity %g'
                % (move_speed, self._configured_max_velocity)
            )
        newpos = list(cur_th)
        newpos[axis_idx] = target_phys
        gm.last_position = list(newpos)
        toolhead.move(newpos, move_speed)
        if wait:
            toolhead.wait_moves()
            toolhead.flush_step_generation()
        self.last_token = token
        self.last_op = 'move'

    def cmd_CHOPPER_GUARD_CLEAR_XY_HOMING(self, gcmd):
        self._require_intact_commands(gcmd)
        self._require_allowed_params(
            gcmd, 'CHOPPER_GUARD_CLEAR_XY_HOMING', CLEAR_ALLOWED_PARAMS
        )
        token = self._require_token(gcmd)
        _toolhead, kin = self._require_generic_kin(gcmd)
        for st_name in self._xy_steppers_for_axes(kin, 'xy'):
            if st_name in self._trusted_holding:
                self._trusted_holding.discard(st_name)
                self._lost_holding.add(st_name)
        kin.clear_homing_state('xy')
        self.last_token = token
        self.last_op = 'clear_xy_homing'


def load_config(config):
    return ChopperAutotuneGuard(config)
