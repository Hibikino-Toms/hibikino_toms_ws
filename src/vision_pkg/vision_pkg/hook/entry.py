"""Use the already-installed vision venv without changing system Python."""
import os
from pathlib import Path
import sys


def ensure_python():
    python=Path.home()/'yolo26_env/bin/python'
    if not python.is_file():raise RuntimeError(f'Vision venv is missing: {python}')
    if os.path.abspath(sys.executable)!=str(python):
        env=os.environ.copy();env['VIRTUAL_ENV']=str(python.parent.parent)
        env['PATH']=str(python.parent)+os.pathsep+env.get('PATH','')
        os.execve(str(python),[str(python),*sys.argv],env)


def main():
    ensure_python()
    from .node import main as run
    run()


def tools_main():
    ensure_python()
    from .tools import main as run
    run()
