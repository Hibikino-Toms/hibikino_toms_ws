"""Start the realtime detector with the operator's YOLO26 virtual environment."""
import os
from pathlib import Path
import sys


def main():
    # ROS console scripts retain the build interpreter in their shebang. Merely
    # activating a venv in the launching shell does not change that interpreter.
    python = Path.home() / 'yolo26_env' / 'bin' / 'python'
    if not python.is_file() or not os.access(python, os.X_OK):
        raise RuntimeError(f'Realtime vision Python was not found: {python}')
    # Do not resolve the symlink: both interpreters can point to /usr/bin/python3.
    if os.path.abspath(sys.executable) != str(python):
        env = os.environ.copy()
        env['VIRTUAL_ENV'] = str(python.parent.parent)
        env['PATH'] = str(python.parent) + os.pathsep + env.get('PATH', '')
        os.execve(str(python), [str(python), *sys.argv], env)
    from .vison_sevice_realtime import main as detector_main
    detector_main()
