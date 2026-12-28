"""Read-only startup observations over the existing CSPACE SSH connection."""
import json
import os
from pathlib import Path
import shlex
import subprocess
from typing import NamedTuple

from cspace_protocol import REMOTE

CONTROL_DIR = Path.home() / '.local' / 'share' / 'tbd6-monitor'
CONTROL_PATH = str(CONTROL_DIR / 'ssh-%h-%p')


def ssh(command, timeout, data=None, *, multiplex=True):
    options = ['-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4']
    if multiplex:
        try:
            CONTROL_DIR.mkdir(parents=True, exist_ok=True)
            os.chmod(CONTROL_DIR, 0o700)
        except OSError:
            pass
        options.extend([
            '-o', 'ControlMaster=auto',
            '-o', 'ControlPersist=60s',
            '-o', f'ControlPath={CONTROL_PATH}',
            '-o', 'ServerAliveInterval=5',
            '-o', 'ServerAliveCountMax=2',
        ])
    result = subprocess.run(
        ['ssh', *options, f'root@{REMOTE}', command],
        input=data, stdin=subprocess.DEVNULL if data is None else None,
        capture_output=True, encoding="utf-8",
        errors='replace', timeout=timeout)
    if multiplex and result.returncode == 255:
        socket_path = CONTROL_DIR / f'ssh-{REMOTE}-22'
        try:
            socket_path.unlink(missing_ok=True)
        except OSError:
            pass
        return ssh(command, timeout, data=data, multiplex=False)
    return result


SEM_READER = """
import ctypes as c

def read_tokens(name):
    lib = c.CDLL(None)
    lib.sem_open.restype = c.c_void_p
    lib.sem_getvalue.argtypes = [c.c_void_p, c.POINTER(c.c_int)]
    lib.sem_close.argtypes = [c.c_void_p]
    sem = lib.sem_open(name.encode('ascii'), 0)
    if sem in (None, c.c_void_p(-1).value):
        return None
    try:
        value = c.c_int()
        if lib.sem_getvalue(sem, c.byref(value)) == 0 and value.value >= 0:
            return value.value
    finally:
        lib.sem_close(sem)
    return None
"""


def read_semaphores():
    script = SEM_READER + "\nimport json\nprint(json.dumps([read_tokens(n) for n in ('sem_1', 'sem_2')]))"
    result = ssh(shlex.join(['python3', '-c', script]), timeout=2)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f'SSH 退出 {result.returncode}')
    values = json.loads(result.stdout)
    if not isinstance(values, list) or len(values) != 2 or any(
        value is not None and (type(value) is not int or value < 0) for value in values
    ):
        raise ValueError('信号量响应格式错误')
    return tuple(values)


PROBE = SEM_READER + """
import hashlib
import json
import os
import sys

path = '/tmp/' + sys.argv[1]
try:
    with open(path, 'rb') as f:
        digest = hashlib.sha256(f.read()).hexdigest()
except FileNotFoundError:
    digest = ''
pids = []
for pid in os.listdir('/proc'):
    if pid.isdecimal():
        try:
            exe = '/proc/' + pid + '/exe'
            if os.readlink(exe) == path:
                with open(exe, 'rb') as f:
                    running_digest = hashlib.sha256(f.read()).hexdigest()
                pids.append([pid, running_digest])
        except OSError:
            pass
print(json.dumps([digest, pids, read_tokens('sem_2')]))
"""


class StartupReport(NamedTuple):
    file: str
    process: str
    issue: str
    verified: bool = False


def inspect_management():
    script = (
        'for exe in /proc/[0-9]*/exe; do '
        '[ -e "$exe" ] || continue; '
        'target=$(readlink "$exe" 2>/dev/null) || continue; '
        'case "$target" in '
        '/tmp/*|*/cspace5|cspace5) '
        'p=${exe#/proc/}; p=${p%/exe}; '
        'printf "%s\\t%s\\n" "$p" "$target" ;; '
        'esac; '
        'done'
    )
    result = ssh(script, timeout=8)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f'SSH 退出 {result.returncode}')
    entries = []
    for line in result.stdout.splitlines():
        if '\t' not in line:
            continue
        pid, path = line.split('\t', 1)
        if not pid.isdecimal():
            continue
        name = os.path.basename(path)
        if name == 'cspace5' or (path.startswith('/tmp/') and name.lower().endswith('.elf')):
            entries.append((pid, name))
    apps = [(pid, name) for pid, name in entries if name != 'cspace5']
    if apps:
        names = '、'.join(sorted({name for _, name in apps}))
        pids = ', '.join(pid for pid, _ in apps)
        return StartupReport(f'{names} · 已检测到运行文件', f'运行中，PID {pids}', '')
    pids = ', '.join(pid for pid, name in entries if name == 'cspace5')
    return StartupReport('未发现运行中的 ELF',
                         f'cspace5 PID {pids}' if pids else '未发现 cspace5', '')


def inspect_upload(name, expected):
    if not name or any(ch in name for ch in '/\r\n\0') or name in ('.', '..'):
        raise ValueError('非法固件文件名')
    target = '/tmp/' + name
    quoted = shlex.quote(target)
    script = (
        f'target={quoted}; '
        'if [ -f "$target" ]; then '
        'd=$(sha256sum "$target" 2>/dev/null); '
        'printf "FILE %s\\n" "${d%% *}"; '
        'else printf "FILE \\n"; fi; '
        'for exe in /proc/[0-9]*/exe; do '
        '[ -e "$exe" ] || continue; '
        'if [ "$(readlink "$exe" 2>/dev/null)" = "$target" ]; then '
        'p=${exe#/proc/}; p=${p%/exe}; '
        'h=$(sha256sum "$exe" 2>/dev/null); '
        'printf "PID %s %s\\n" "$p" "${h%% *}"; '
        'fi; '
        'done'
    )
    result = ssh(script, timeout=8)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f'SSH 退出 {result.returncode}')
    digest = ''
    pids = []
    for line in result.stdout.splitlines():
        if line.startswith('FILE '):
            digest = line[5:].strip()
        elif line.startswith('PID '):
            parts = line.split(None, 2)
            if len(parts) == 3 and parts[1].isdecimal():
                pids.append((parts[1], parts[2].strip()))
    file_state = ('SHA-256 一致' if digest == expected else
                  'SHA-256 不一致' if digest else '控制器未找到文件')
    same = [pid for pid, running_digest in pids if running_digest == expected]
    process = '运行中，PID ' + ', '.join(pid for pid, _ in pids) if pids else '未发现该 ELF 进程'
    reason = ''
    if digest != expected:
        reason = '控制器文件尚未确认'
    elif not pids:
        reason = '未取得启动退出信息'
        if name in {'TBD6_ReadOnly.elf', 'TBD6_CSP_Candidate.elf'}:
            try:
                _, tokens = read_semaphores()
            except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired):
                tokens = None
            if tokens is not None and tokens >= 128:
                reason += f'。当前 sem_2={tokens} ≥128，疑似触发反馈队列启动检查'
    elif len(same) != 1 or len(pids) != 1:
        reason = '运行工件的 SHA-256 或进程数量未通过核验'
    return StartupReport(f'{name} · {file_state}', process, reason,
                         digest == expected and len(same) == len(pids) == 1)
