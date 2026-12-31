"""Minimal Moonraker HTTP client, stdlib only."""
from __future__ import annotations

import http.client
import io
import json
import posixpath
import urllib.error
import urllib.parse
import urllib.request
import uuid

from . import tmc
from .klippy import PRINT_FIELDS, print_job_active


class MoonrakerError(RuntimeError):
    pass


class UploadNotSent(MoonrakerError):
    """The first connection failed before Moonraker could receive the upload."""


def check_upload_name(name: str):
    if any(ch in name for ch in ('\r', '\n', '"', '\\')):
        raise MoonrakerError('invalid config filename %r' % name)


class Moonraker:
    def __init__(self, url: str = 'http://127.0.0.1:7125', timeout: float = 600.0):
        self.url = url.rstrip('/')
        self.timeout = timeout

    def _redacted_url(self) -> str:
        from . import groups
        return groups.redact_moonraker_url(self.url)

    def _request(self, method: str, path: str, params: dict = None):
        url = self.url + path
        data = None
        if params is not None:
            if method == 'GET':
                url += '?' + urllib.parse.urlencode(params)
            else:
                data = urllib.parse.urlencode(params).encode()
        req = urllib.request.Request(url, data=data, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                payload = json.load(resp)
        except urllib.error.HTTPError as e:
            try:
                detail = json.load(e)['error']['message']
            except Exception:
                detail = str(e)
            raise MoonrakerError('%s %s failed: %s' % (method, path, detail)) from e
        except OSError as e:
            raise MoonrakerError('cannot reach Moonraker at %s: %s' % (self._redacted_url(), e)) from e
        except (http.client.HTTPException, ValueError, RecursionError) as e:
            raise MoonrakerError('invalid Moonraker response to %s %s: %s' % (method, path, e)) from e
        if not isinstance(payload, dict) or payload.get('result') is None or 'error' in payload:
            raise MoonrakerError('invalid Moonraker response to %s %s' % (method, path))
        return payload['result']

    def gcode(self, script: str):
        result = self._request('POST', '/printer/gcode/script', {'script': script})
        if result != 'ok':
            raise MoonrakerError('Moonraker did not confirm the G-code script')
        return result

    def set_tmc_fields(self, stepper: str, fields: dict):
        self.gcode(tmc.set_fields_script(stepper, fields))

    def settings(self) -> dict:
        result = self._request('GET', '/printer/objects/query', {'configfile': 'settings'})
        return result['status']['configfile']['settings']

    def config_and_settings(self) -> 'tuple[dict, dict]':
        result = self._request('GET', '/printer/objects/query', {'configfile': 'config,settings'})
        cf = result['status']['configfile']
        config = cf.get('config')
        return (config if isinstance(config, dict) else {}), cf['settings']

    def dual_carriage_status(self) -> 'dict | None':
        result = self._request('GET', '/printer/objects/query?dual_carriage')
        dc = (result.get('status') or {}).get('dual_carriage')
        return dc if isinstance(dc, dict) else None

    def guard_status(self) -> 'dict | None':
        try:
            result = self._request('GET', '/printer/objects/query?chopper_autotune_guard')
        except MoonrakerError:
            return None
        guard = (result.get('status') or {}).get('chopper_autotune_guard')
        return guard if isinstance(guard, dict) else None

    def accepted_commands(self) -> 'set[str] | None':
        """As collect.accepted_commands, through Moonraker."""
        try:
            result = self._request('GET', '/printer/objects/query', {'gcode': 'commands'})
            return set(result['status']['gcode']['commands'])
        except Exception:
            return None

    def is_printing(self) -> bool:
        return print_job_active(lambda: self._request('GET', '/printer/objects/query', PRINT_FIELDS),
                                lambda: self._request('GET', '/printer/objects/list')['objects'])

    def list_config_files(self) -> 'list[str]':
        """Every file under the config root, whatever its name ends in: an [include] takes
        any file, and the tool's copies do not end in .cfg."""
        result = self._request('GET', '/server/files/list', {'root': 'config'})
        return [item['path'] for item in result]

    def download_config(self, name: str, missing_ok: bool = False) -> 'str | None':
        """A file under the config root; with missing_ok, None when there is no such file."""
        req = urllib.request.Request('%s/server/files/config/%s' % (self.url, urllib.parse.quote(name)))
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                return resp.read().decode()
        except UnicodeDecodeError as e:
            raise MoonrakerError('Cannot read %s as UTF-8. Keep a copy and check its encoding.'
                                 % name) from e
        except (OSError, http.client.HTTPException) as e:
            if missing_ok and isinstance(e, urllib.error.HTTPError) and e.code == 404:
                return None
            raise MoonrakerError('cannot download %s: %s' % (name, e)) from e

    def upload_config(self, name: str, content: str):
        # the folder goes in its own field: Moonraker creates a folder it names there, while
        # a folder in the file name has to exist
        check_upload_name(name)
        folder, filename = posixpath.split(name)
        boundary = '----chopper-autotune-' + uuid.uuid4().hex
        while boundary in content or boundary in name:
            boundary = '----chopper-autotune-' + uuid.uuid4().hex
        fields = [('root', 'config')] + ([('path', folder)] if folder else [])
        body = ''.join(['--%s\r\nContent-Disposition: form-data; name="%s"\r\n\r\n%s\r\n'
                        % (boundary, field, value) for field, value in fields] + [
            '--%s\r\nContent-Disposition: form-data; name="file"; filename="%s"\r\n'
            'Content-Type: text/plain\r\n\r\n%s\r\n' % (boundary, filename, content),
            '--%s--\r\n' % boundary,
        ]).encode()
        # A refused connection can also follow a redirect. Keep track of
        # whether the HTTP client has started reading the original upload.
        payload = io.BytesIO(body)
        req = urllib.request.Request(
            self.url + '/server/files/upload', data=payload, method='POST',
            headers={'Content-Type': 'multipart/form-data; boundary=%s' % boundary,
                     'Content-Length': str(len(body))})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                resp.read()
        except (http.client.HTTPException, OSError) as e:
            message = 'cannot upload %s: %s' % (name, e)
            if (isinstance(e, urllib.error.URLError) and isinstance(e.reason, ConnectionRefusedError)
                    and not payload.closed and payload.tell() == 0):
                raise UploadNotSent(message) from e
            raise MoonrakerError(message) from e

    def delete_config(self, name: str):
        req = urllib.request.Request('%s/server/files/config/%s' % (self.url, urllib.parse.quote(name)),
                                     method='DELETE')
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                resp.read()
        except (http.client.HTTPException, OSError) as e:
            raise MoonrakerError('cannot delete %s: %s' % (name, e)) from e
