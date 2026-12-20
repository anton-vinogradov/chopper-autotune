"""Run GitDeploy against the disposable Debian installation. No Moonraker daemon or services."""
import asyncio
import os
from pathlib import Path
import shlex
import subprocess
from unittest.mock import Mock, AsyncMock

from moonraker.confighelper import get_configuration
from moonraker.components.update_manager.git_deploy import GitDeploy


async def check():
    server = Mock()
    server.get_event_loop.return_value.run_in_thread = asyncio.to_thread
    args = dict(config_file=Path.home() / 'printer_data/config/moonraker.conf', is_backup_config=False)
    config = get_configuration(server, args)
    helper = Mock()
    helper.get_server.return_value = server
    GitDeploy.set_command_helper(helper)
    app = GitDeploy(config['update_manager chopper-autotune'])
    root = Path.home() / 'chopper-autotune'
    assert app.path == root.resolve()
    assert app.managed_services == ['klipper'] and app.primary_branch == 'main'
    assert app.py_exec == app.path / '.venv/bin/python' and app.pip_cmd
    assert app.python_reqs == app.path / 'requirements.txt'
    assert app.system_deps_json == app.path / 'scripts/system-dependencies.json'
    deps = await app._collect_dependency_info()
    assert set(deps['system_packages']) == {'python3-venv', 'libopenblas-dev'}
    assert 'plotly' in deps['python_modules']
    # Exercise GitDeploy through the actual pip command. Only the server and
    # its shell transport are absent from this disposable installation.
    app._update_pip = AsyncMock()
    shell = server.lookup_component('shell_command')
    shell.run_cmd_async = AsyncMock()
    await app._update_dependencies(deps)
    shell.run_cmd_async.assert_not_awaited()
    deps['python_modules'].remove('plotly')
    await app._update_dependencies(deps)
    shell.run_cmd_async.assert_awaited_once()
    cmd = shlex.split(shell.run_cmd_async.await_args.args[0])
    assert cmd == [str(app.py_exec), '-m', 'pip', 'install', '-U', '-r', str(app.python_reqs)]
    return cmd


if __name__ == '__main__':
    if os.environ.get('CHOPPER_SMOKE_THROWAWAY') != '1' or Path.home() != Path('/home/pi'):
        raise SystemExit('Run only from tests/install_smoke.sh in a disposable Debian container.')
    command = asyncio.run(check())
    subprocess.run(command, check=True)
    subprocess.run([command[0], '-I', '-c', 'import chopper_autotune.cli, plotly'], check=True)
