"""Select the installed interpreter before an application imports dependencies."""
import os
from pathlib import Path
import platform
import shutil
import sys


def ensure_runtime(script, *, camera=False):
    """Re-exec a direct Python entry point without requiring shell activation."""
    script = Path(script).resolve()
    root = script.parents[2]
    persistent = Path(os.environ.get('T1_DEPS_DIR') or
                      Path.home() / '.local/share/t1-deploy' / platform.machine())
    dependency_roots = [persistent, root / '.deps', root.parent / '.deps']
    override = os.environ.get('PYTHON_BIN')
    interpreter = None
    if override:
        interpreter = shutil.which(override)
        if interpreter is None:
            raise SystemExit(f'Python interpreter not found: {override}')
    else:
        for directory in dependency_roots:
            candidate = directory / 'python/bin/python3'
            if os.access(candidate, os.X_OK):
                interpreter = str(candidate.absolute())
                wrapper = directory / 'python/bin/python3-realsense'
                if camera and os.access(wrapper, os.X_OK):
                    interpreter = str(wrapper.absolute())
                break
    interpreter = interpreter or sys.executable
    identity = f'{script}:{interpreter}'
    if os.environ.get('_T1_PYTHON_RUNTIME') == identity:
        os.environ.pop('_T1_PYTHON_RUNTIME', None)
        return

    env = os.environ.copy()
    env['_T1_PYTHON_RUNTIME'] = identity
    env['PATH'] = str(Path(interpreter).parent) + os.pathsep + env.get('PATH', '')
    env.pop('PYTHONHOME', None)
    libraries = []
    if camera:
        for directory in dependency_roots:
            if (directory / 'realsense/lib').is_dir():
                libraries.append(str(directory / 'realsense/lib'))
                break
    if libraries:
        env['LD_LIBRARY_PATH'] = os.pathsep.join(libraries +
            ([env['LD_LIBRARY_PATH']] if env.get('LD_LIBRARY_PATH') else []))
    local_packages = root / '.python-deps'
    if local_packages.is_dir():
        env['PYTHONPATH'] = str(local_packages) + (
            os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    os.execve(interpreter, [interpreter, '-u', str(script), *sys.argv[1:]], env)
