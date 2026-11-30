"""Docker 빌드에서만 제조사 FK/IK 응답의 null 역참조를 방지한다."""
from pathlib import Path
import sys


def guard(text):
    for name, variable, call in (('fkin_cb', 'task_pos', 'fkin'), ('ikin_cb', 'joint_pos', 'ikin')):
        start = text.index('auto ' + name + ' =')
        end = text.index('\n};', start)
        block = text[start:end]
        declaration = next(line for line in block.splitlines() if f'LPROBOT_POSE {variable} = Drfl->{call}(' in line)
        check = f'    if ({variable} == nullptr) {{ res->success = false; return; }}'
        if check not in block:
            text = text[:start] + block.replace(declaration, declaration + '\n' + check, 1) + text[end:]
    return text


if __name__ == '__main__':
    path = Path(sys.argv[1])
    path.write_text(guard(path.read_text()))
