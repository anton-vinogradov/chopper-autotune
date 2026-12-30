# Live generic_cartesian kinematics and IDEX safety guard for chopper-autotune
#
# Installed into klippy/extras/chopper_autotune_guard.py by install.sh and loaded
# via chopper-autotune/chopper_autotune_guard.cfg when present.
import json
import math

GUARD_VERSION = 1
VALID_AXES = ('x', 'y')


def encode_expected_steppers(spec):
    return json.dumps(spec, sort_keys=True, separators=(',', ':')).encode('utf-8').hex()


class ChopperAutotuneGuard:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.last_token = None
        self.last_op = None
        self.gcode.register_command(
            'CHOPPER_GUARD_CHECK',
            self.cmd_CHOPPER_GUARD_CHECK,
            desc='Verify live generic_cartesian stepper coefficients and IDEX state',
        )
        self.gcode.register_command(
            'CHOPPER_GUARD_HOME',
            self.cmd_CHOPPER_GUARD_HOME,
            desc='Verify live generic_cartesian coefficients around G28 homing',
        )
        self.gcode.register_command(
            'CHOPPER_GUARD_MOVE',
            self.cmd_CHOPPER_GUARD_MOVE,
            desc='Atomically verify generic_cartesian/IDEX safety invariants and execute G1',
        )
        self.gcode.register_command(
            'CHOPPER_GUARD_CLEAR_XY_HOMING',
            self.cmd_CHOPPER_GUARD_CLEAR_XY_HOMING,
            desc='Clear X and Y homing state while preserving Z homing',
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

    def get_status(self, eventtime=None):
        toolhead, kin = self._toolhead_and_kin()
        is_gc = self._is_generic_cartesian(kin)
        kin_steppers = {}
        kin_limits = []
        dc_info = {}
        kin_ranges = {}
        if is_gc:
            for ks in kin.kin_steppers:
                kin_steppers[ks.get_name()] = {
                    'short_name': ks.get_name(short=True),
                    'carriages': [c.get_name() for c in ks.get_carriages()],
                    'coeffs': [float(v) for v in ks.get_kin_coeffs()],
                }
            kin_limits = [[float(lo), float(hi)] for lo, hi in getattr(kin, 'limits', ())]
            dc_mod = getattr(kin, 'dc_module', None)
            if dc_mod is not None and toolhead is not None:
                pos = toolhead.get_position()
                for short_name, dc in dc_mod.dc_rails.items():
                    dc_info[short_name] = {
                        'rail_name': dc.get_name(),
                        'mode': dc.mode,
                        'axis': int(dc.axis),
                        'scale': float(dc.scale),
                        'offset': float(dc.offset),
                        'safe_dist': None if dc.safe_dist is None else float(dc.safe_dist),
                        'has_peer': dc.dual_rail is not None,
                        'tracked_pos': float(dc.get_axis_position(pos)),
                    }
                for ax_idx in dc_mod.get_axes():
                    if 0 <= ax_idx < 3:
                        lo, hi = dc_mod.get_kin_range(toolhead, ax_idx)
                        kin_ranges['xyz'[ax_idx]] = [float(lo), float(hi)]
        return {
            'version': GUARD_VERSION,
            'generic_cartesian': is_gc,
            'kin_steppers': kin_steppers,
            'kin_limits': kin_limits,
            'dual_carriage': dc_info,
            'kin_ranges': kin_ranges,
            'last_token': self.last_token,
            'last_op': self.last_op,
        }

    @staticmethod
    def _require_token(gcmd):
        token = gcmd.get('TOKEN', '').strip()
        if not token:
            raise gcmd.error('CHOPPER_GUARD requires non-empty TOKEN')
        return token

    @staticmethod
    def _parse_axes(gcmd, key='AXES', default='xy', allow_empty=False):
        raw = gcmd.get(key, default).strip().lower()
        if not raw and allow_empty:
            return ''
        if not raw or any(ch not in VALID_AXES for ch in raw):
            raise gcmd.error('Invalid %s=%r (expected x, y, or xy)' % (key, raw))
        ordered = ''.join(ax for ax in VALID_AXES if ax in raw)
        return ordered

    @staticmethod
    def _decode_expected(gcmd):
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
            try:
                fcoeffs = [float(v) for v in coeffs]
            except (TypeError, ValueError):
                raise gcmd.error('Non-numeric coeffs for %s in EXPECTED' % (st_name,))
            if not all(math.isfinite(v) for v in fcoeffs):
                raise gcmd.error('Non-finite coeffs for %s in EXPECTED' % (st_name,))
            cleaned[st_name] = {'carriages': carriages, 'coeffs': fcoeffs}
        return cleaned

    def _require_generic_kin(self, gcmd):
        toolhead, kin = self._toolhead_and_kin()
        if toolhead is None or not self._is_generic_cartesian(kin):
            raise gcmd.error('chopper_autotune_guard requires generic_cartesian kinematics')
        toolhead.flush_step_generation()
        return toolhead, kin

    def _verify_kinematics(self, gcmd, kin, expected_map, axes):
        live_map = {
            ks.get_name(): (
                [c.get_name() for c in ks.get_carriages()],
                [float(v) for v in ks.get_kin_coeffs()],
            )
            for ks in kin.kin_steppers
        }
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
            if any(abs(a - b) > 1e-9 for a, b in zip(live_coeffs, spec['coeffs'])):
                raise gcmd.error(
                    "live stepper '%s' has kin_coeffs %s != expected %s "
                    '(SET_STEPPER_CARRIAGES modified runtime kinematics)'
                    % (st_name, live_coeffs, spec['coeffs'])
                )
        for ax in axes:
            idx = 'xyz'.index(ax)
            for st_name in sorted(live_map):
                if st_name not in expected_map and abs(live_map[st_name][1][idx]) > 1e-9:
                    raise gcmd.error(
                        "unexpected stepper '%s' has non-zero %s coefficient %g"
                        % (st_name, ax.upper(), live_map[st_name][1][idx])
                    )

    @staticmethod
    def _verify_no_coupled_idex_modes(gcmd, dc_mod, axes='xy'):
        if dc_mod is None:
            return
        axis_indices = {'xyz'.index(ax) for ax in axes}
        for short_name, dc in dc_mod.dc_rails.items():
            if dc.axis in axis_indices and dc.mode in ('COPY', 'MIRROR'):
                raise gcmd.error(
                    "dual_carriage '%s' on axis %s is in mode %s (COPY/MIRROR forbidden)"
                    % (short_name, 'XYZ'[dc.axis], dc.mode)
                )

    def _verify_carriage_and_idex(self, gcmd, kin, toolhead, carriage, axis):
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
        self._verify_no_coupled_idex_modes(gcmd, dc_mod, 'xy')
        if dc_mod is not None and axis_idx in dc_mod.get_axes():
            if carriage not in dc_mod.dc_rails:
                raise gcmd.error("carriage '%s' is missing from dual_carriage rails" % (carriage,))
            target_dc = dc_mod.dc_rails[carriage]
            if (target_dc.mode != 'PRIMARY'
                    or abs(float(target_dc.scale) - 1.0) > 1e-9
                    or abs(float(target_dc.offset)) > 1e-5):
                raise gcmd.error(
                    "carriage '%s' is not cleanly active in PRIMARY mode "
                    '(mode=%s, scale=%g, offset=%g)'
                    % (carriage, target_dc.mode, target_dc.scale, target_dc.offset)
                )
            axis_dcs = [
                (name, dc) for name, dc in dc_mod.dc_rails.items() if dc.axis == axis_idx
            ]
            for peer_name, peer_dc in axis_dcs:
                if peer_dc is target_dc:
                    continue
                if peer_dc.mode != 'INACTIVE' or abs(float(peer_dc.scale)) > 1e-9:
                    raise gcmd.error(
                        "peer carriage '%s' on axis %s is in mode %s (expected INACTIVE)"
                        % (peer_name, axis.upper(), peer_dc.mode)
                    )
            if len(axis_dcs) > 1:
                safe_dist = target_dc.safe_dist
                if (target_dc.dual_rail is None
                        or safe_dist is None
                        or not math.isfinite(float(safe_dist))
                        or float(safe_dist) <= 0.):
                    raise gcmd.error(
                        "carriage '%s' on multi-carriage axis %s lacks confirmed peer link "
                        'or positive safe_distance (%r)'
                        % (carriage, axis.upper(), safe_dist)
                    )

    @staticmethod
    def _allowed_axis_range(gcmd, kin, toolhead, axis_idx):
        lim_lo, lim_hi = kin.limits[axis_idx]
        if lim_lo > lim_hi:
            raise gcmd.error('axis %s is not homed' % ('XYZ'[axis_idx],))
        lo, hi = float(lim_lo), float(lim_hi)
        dc_mod = getattr(kin, 'dc_module', None)
        if dc_mod is not None and axis_idx in dc_mod.get_axes():
            dc_lo, dc_hi = dc_mod.get_kin_range(toolhead, axis_idx)
            lo = max(lo, float(dc_lo))
            hi = min(hi, float(dc_hi))
        if lo >= hi:
            raise gcmd.error(
                'empty or zero-width safe IDEX/kinematic range [%g, %g] on axis %s'
                % (lo, hi, 'XYZ'[axis_idx])
            )
        return lo, hi

    def cmd_CHOPPER_GUARD_CHECK(self, gcmd):
        token = self._require_token(gcmd)
        axes = self._parse_axes(gcmd, 'AXES', 'xy')
        req_homed = self._parse_axes(gcmd, 'REQUIRE_HOMED', '', allow_empty=True)
        expected = self._decode_expected(gcmd)
        toolhead, kin = self._require_generic_kin(gcmd)
        self._verify_kinematics(gcmd, kin, expected, axes)
        if req_homed:
            homed = kin.get_status(0.).get('homed_axes', '')
            missing = [ax.upper() for ax in req_homed if ax not in homed]
            if missing:
                raise gcmd.error('axes not homed: %s' % (', '.join(missing),))
        carriage = gcmd.get('CARRIAGE', '').strip()
        if carriage:
            axis = self._parse_axes(gcmd, 'AXIS', '')
            if len(axis) != 1:
                raise gcmd.error('AXIS=x or AXIS=y is required with CARRIAGE=')
            self._verify_carriage_and_idex(gcmd, kin, toolhead, carriage, axis)
        self.last_token = token
        self.last_op = 'check'

    def cmd_CHOPPER_GUARD_HOME(self, gcmd):
        token = self._require_token(gcmd)
        axes = self._parse_axes(gcmd, 'AXES', 'xy')
        expected = self._decode_expected(gcmd)
        toolhead, kin = self._require_generic_kin(gcmd)
        self._verify_kinematics(gcmd, kin, expected, axes)
        home_cmd = 'G28 ' + ' '.join(ax.upper() for ax in axes)
        self.gcode.run_script_from_command(home_cmd)
        toolhead.wait_moves()
        toolhead.flush_step_generation()
        self._verify_kinematics(gcmd, kin, expected, axes)
        homed = kin.get_status(0.).get('homed_axes', '')
        missing = [ax.upper() for ax in axes if ax not in homed]
        if missing:
            raise gcmd.error('G28 did not leave expected axes homed: %s' % (', '.join(missing),))
        dc_mod = getattr(kin, 'dc_module', None)
        self._verify_no_coupled_idex_modes(gcmd, dc_mod, axes)
        if dc_mod is not None:
            for ax in axes:
                ax_idx = 'xyz'.index(ax)
                if ax_idx in dc_mod.get_axes():
                    kin.update_limits(ax_idx, dc_mod.get_kin_range(toolhead, ax_idx))
        for ax in axes:
            self._allowed_axis_range(gcmd, kin, toolhead, 'xyz'.index(ax))
        self.last_token = token
        self.last_op = 'home'

    def cmd_CHOPPER_GUARD_MOVE(self, gcmd):
        token = self._require_token(gcmd)
        expected = self._decode_expected(gcmd)
        carriage = gcmd.get('CARRIAGE', '').strip()
        if not carriage:
            raise gcmd.error('CHOPPER_GUARD_MOVE requires CARRIAGE=')
        axis = self._parse_axes(gcmd, 'AXIS', '')
        if len(axis) != 1:
            raise gcmd.error('CHOPPER_GUARD_MOVE requires single AXIS=x or AXIS=y')
        if gcmd.get('Z', None) is not None or gcmd.get('E', None) is not None:
            raise gcmd.error('CHOPPER_GUARD_MOVE forbids Z and E motion')
        feed = gcmd.get_float('F', above=0.)
        base_x = gcmd.get_float('BASE_X')
        base_y = gcmd.get_float('BASE_Y')
        expected_sf = gcmd.get_float('SPEED_FACTOR', 1.0, above=0.)
        wait = bool(gcmd.get_int('WAIT', 0))
        x_val = gcmd.get_float('X', None)
        y_val = gcmd.get_float('Y', None)
        if (x_val if axis == 'x' else y_val) is None:
            raise gcmd.error('CHOPPER_GUARD_MOVE requires target %s= coordinate' % (axis.upper(),))

        toolhead, kin = self._require_generic_kin(gcmd)
        self._verify_kinematics(gcmd, kin, expected, 'xy')
        homed = kin.get_status(0.).get('homed_axes', '')
        if 'x' not in homed or 'y' not in homed:
            raise gcmd.error('X and Y must both be homed before guarded move (homed=%r)' % (homed,))

        gm = self.printer.lookup_object('gcode_move')
        gm_status = gm.get_status()
        if not gm_status.get('absolute_coordinates', False):
            raise gcmd.error('G90 absolute coordinates required; G91 relative mode is active')
        live_sf = float(gm_status.get('speed_factor', 0.))
        if abs(live_sf - expected_sf) > 1e-6:
            raise gcmd.error(
                'speed_factor changed (%g != expected %g; M220 active)' % (live_sf, expected_sf)
            )
        live_bx = float(gm_status['position'][0]) - float(gm_status['gcode_position'][0])
        live_by = float(gm_status['position'][1]) - float(gm_status['gcode_position'][1])
        if abs(live_bx - base_x) > 1e-4 or abs(live_by - base_y) > 1e-4:
            raise gcmd.error(
                'G-code base offset changed (X=%g Y=%g != expected X=%g Y=%g; '
                'G92 or SET_GCODE_OFFSET active)'
                % (live_bx, live_by, base_x, base_y)
            )

        self._verify_carriage_and_idex(gcmd, kin, toolhead, carriage, axis)
        lo_x, hi_x = self._allowed_axis_range(gcmd, kin, toolhead, 0)
        lo_y, hi_y = self._allowed_axis_range(gcmd, kin, toolhead, 1)
        phys_x = (x_val + live_bx) if x_val is not None else float(gm_status['position'][0])
        phys_y = (y_val + live_by) if y_val is not None else float(gm_status['position'][1])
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

        g1_params = {'F': repr(feed)}
        parts = ['G1']
        if x_val is not None:
            g1_params['X'] = repr(x_val)
            parts.append('X%s' % g1_params['X'])
        if y_val is not None:
            g1_params['Y'] = repr(y_val)
            parts.append('Y%s' % g1_params['Y'])
        parts.append('F%s' % g1_params['F'])
        g1_cmd = self.gcode.create_gcode_command('G1', ' '.join(parts), g1_params)
        gm.cmd_G1(g1_cmd)
        if wait:
            toolhead.wait_moves()
            toolhead.flush_step_generation()
        self.last_token = token
        self.last_op = 'move'

    def cmd_CHOPPER_GUARD_CLEAR_XY_HOMING(self, gcmd):
        token = self._require_token(gcmd)
        toolhead, kin = self._toolhead_and_kin()
        if toolhead is None or kin is None:
            raise gcmd.error('toolhead kinematics unavailable')
        toolhead.flush_step_generation()
        kin.clear_homing_state('xy')
        self.last_token = token
        self.last_op = 'clear_xy_homing'


def load_config(config):
    return ChopperAutotuneGuard(config)
