"""Exercise entry points in disposable workspaces; never clean the real checkout."""

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import pytest


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


@pytest.fixture
def workspace(tmp_path):
    root = tmp_path / 'workspace with spaces'
    shutil.copytree(SCRIPTS, root / 'scripts')
    return root


def run(root, script, *args, env=None):
    return subprocess.run(
        ['bash', str(root / 'scripts' / script), *args], cwd='/', env=env,
        capture_output=True, text=True, timeout=30,
    )


@pytest.mark.parametrize('script', sorted(path.name for path in SCRIPTS.glob('*.sh')))
def test_help_does_not_install_or_build(workspace, script):
    result = run(workspace, script, '--help')
    assert result.returncode == 0, result.stderr
    assert 'Usage:' in result.stdout
    assert not (workspace / '.conda').exists()
    assert not (workspace / 'build').exists()


@pytest.mark.parametrize('script', sorted(path.name for path in SCRIPTS.glob('*.sh')))
def test_invalid_options_fail_before_mutating_workspace(workspace, script):
    result = run(workspace, script, '--invalid-option')
    assert result.returncode != 0
    assert 'Usage:' in result.stderr
    assert not (workspace / '.conda').exists()


def test_sourcing_setup_only_loads_helpers(workspace):
    result = subprocess.run(
        ['bash', '-c', 'source "$1"; declare -F agv_activate_conda', 'bash',
         str(workspace / 'scripts/setup.sh')],
        cwd='/', capture_output=True, text=True, timeout=5,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == 'agv_activate_conda'
    assert not (workspace / '.conda').exists()
    assert not (workspace / 'build').exists()


def test_build_reports_missing_environment(workspace):
    env = dict(os.environ, AGV_CONDA_PREFIX=str(workspace / '.conda'))
    result = run(workspace, 'build.sh', env=env)
    assert result.returncode != 0
    assert 'Run scripts/setup.sh first' in result.stderr


@pytest.mark.parametrize(('options', 'expected'), [
    ([], ['mode:=localization', 'use_planning:=true', 'use_mpc:=true']),
    (['--mapping'], ['mode:=mapping', 'use_planning:=false', 'use_mpc:=false']),
    (['--localization-only'], ['mode:=localization', 'use_planning:=false', 'use_mpc:=false']),
    (['--no-mpc', 'world:=/tmp/world with spaces.world'],
     ['mode:=localization', 'use_planning:=true', 'use_mpc:=false', 'world:=/tmp/world with spaces.world']),
])
def test_run_routes_modes_and_preserves_argument_boundaries(workspace, options, expected):
    # Isolate CLI dispatch from Conda and the simulator.
    (workspace / 'scripts/setup.sh').write_text(
        'agv_activate_conda() { :; }\nagv_check_dependencies() { :; }\n'
        'agv_source_workspace() { :; }\n'
    )
    binary_dir = workspace / 'bin'
    binary_dir.mkdir()
    ros2 = binary_dir / 'ros2'
    ros2.write_text(f'#!{sys.executable}\nimport json, sys\nprint(json.dumps(sys.argv[1:]))\n')
    ros2.chmod(0o755)
    result = run(workspace, 'run.sh', *options,
                 env=dict(os.environ, PATH=f'{binary_dir}:{os.environ["PATH"]}'))
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout) == ['launch', 'agv_main', 'system.launch.py', *expected]


def test_clean_stops_workspace_jobs_and_keeps_other_processes(workspace, tmp_path):
    for name in ('build', 'install', 'log', '.conda', 'src/__pycache__'):
        directory = workspace / name
        directory.mkdir(parents=True, exist_ok=True)
        (directory / 'sentinel').write_text('keep until cleaned')
    (workspace / '.conda/__pycache__').mkdir()
    worker = workspace / 'src/worker.py'
    worker.write_text('import time\nprint("ready", flush=True)\ntime.sleep(120)\n')
    jobs = []
    unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)'], cwd=tmp_path)
    try:
        for _ in range(2):
            job = subprocess.Popen([sys.executable, str(worker)], cwd='/',
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            jobs.append(job)
            assert job.stdout.readline().strip() == 'ready'
        os.kill(jobs[1].pid, signal.SIGSTOP)
        result = run(workspace, 'clean_ws.sh', '--stop-only')
        assert result.returncode == 0, result.stderr
        for job in jobs:
            job.wait(timeout=5)
        assert unrelated.poll() is None
        assert (workspace / 'build/sentinel').is_file()
        result = run(workspace, 'clean_ws.sh')
        assert result.returncode == 0, result.stderr
        assert all(not (workspace / name).exists() for name in ('build', 'install', 'log', 'src/__pycache__'))
        assert (workspace / '.conda/sentinel').is_file()
        assert (workspace / '.conda/__pycache__').is_dir()
        assert worker.is_file()
        assert unrelated.poll() is None
    finally:
        for job in [*jobs, unrelated]:
            if job.poll() is None:
                job.kill()
            job.wait(timeout=5)


def test_clean_tracks_children_outside_workspace(workspace, tmp_path):
    child_pid_file = tmp_path / 'child.pid'
    worker = workspace / 'worker.py'
    worker.write_text(
        'import subprocess, sys, time\n'
        'from pathlib import Path\n'
        'child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)"], cwd="/")\n'
        'Path(sys.argv[1]).write_text(str(child.pid))\n'
        'time.sleep(120)\n'
    )
    job = subprocess.Popen([sys.executable, str(worker), str(child_pid_file)],
                           cwd='/', stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    child_pid = None
    try:
        deadline = time.monotonic() + 5
        while not child_pid_file.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        child_pid = int(child_pid_file.read_text())
        result = run(workspace, 'clean_ws.sh', '--stop-only')
        assert result.returncode == 0, result.stderr
        job.wait(timeout=5)
        stat = Path(f'/proc/{child_pid}/stat')
        assert not stat.exists() or stat.read_text().rsplit(') ', 1)[1].startswith('Z ')
    finally:
        if job.poll() is None:
            job.kill()
        job.wait(timeout=5)
        if child_pid is not None:
            try:
                os.kill(child_pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
