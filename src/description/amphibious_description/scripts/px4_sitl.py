#!/usr/bin/env python3
import os
from pathlib import Path
import sys


def main():
    # roslaunch 先找到本包启动器，再由它执行 NX 对应的 PX4 二进制。
    executable = (
        Path(os.environ['AMPHIBIOUS_PX4_ROOT'])
        / 'runtime/px4_sitl_default/bin/px4'
    )
    if not executable.is_file() or not os.access(executable, os.X_OK):
        raise RuntimeError('Missing executable PX4 runtime: ' + str(executable))

    # 原样透传 launch 参数；exec 替换当前进程，使停止信号直接交给 PX4。
    if '-w' in sys.argv:
        directory_index = sys.argv.index('-w') + 1
        if directory_index >= len(sys.argv):
            raise RuntimeError('PX4 -w requires a working directory')
        Path(sys.argv[directory_index]).mkdir(parents=True, exist_ok=True)
    os.execv(str(executable), [str(executable)] + sys.argv[1:])


if __name__ == '__main__':
    main()
