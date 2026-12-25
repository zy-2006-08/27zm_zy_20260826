"""隔离构建只带跟踪文件与明确列出的新增编译依赖，保留 NUL 分隔的文件名。"""
from pathlib import Path
import subprocess
import sys


def snapshot(paths):
    names = subprocess.check_output(['git', 'ls-files', '-z', '--', *paths]).decode().split('\0')[:-1]
    # 候选补丁未暂存时 git ls-files 不包含新增的求解器文件。
    if 'vision' in paths:
        for name in ('vision/planning/tinympc/box.cpp', 'vision/planning/tinympc/box.hpp'):
            if name not in names:
                names.append(name)
    files = []
    for name in names:
        path = Path(name)
        # 未暂存的删除还在索引中；源文件退役后必须同步清理构建清单和 include。
        if path.suffix in ('.cpp', '.hpp') and not path.exists() and not path.is_symlink():
            result = subprocess.run(['git', 'grep', '-qF', '-e', path.name, '--', '*CMakeLists.txt',
                                     '*.cmake', '*.cpp', '*.hpp', '*.cc', '*.h'])
            if result.returncode == 1:
                continue
        if not path.is_file() or path.resolve() != Path.cwd() / name:
            raise ValueError('拒绝打包缺失或非普通文件：' + name)
        files.append(name)
    return files


if __name__ == '__main__':
    for file in snapshot(sys.argv[1:]):
        sys.stdout.buffer.write(file.encode() + b'\0')
