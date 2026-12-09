"""Check the optional EMCL2 executable before launching the robot stack."""

import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_prefix


EMCL2_EXECUTABLE = 'emcl2_patrol_node'


def require_localization_backend(backend):
    if backend == 'amcl':
        return
    if backend != 'emcl2':
        raise ValueError('localization must be amcl or emcl2')
    try:
        executable = Path(get_package_prefix('emcl2')) / 'lib' / 'emcl2' / EMCL2_EXECUTABLE
        if executable.is_file() and os.access(executable, os.X_OK):
            return
    except PackageNotFoundError:
        pass
    raise RuntimeError(
        'EMCL2 requires the patched emcl2 package. See '
        'src/my_nav_package/README_imu_fusion_ja.md, then source install/setup.bash.'
    )
