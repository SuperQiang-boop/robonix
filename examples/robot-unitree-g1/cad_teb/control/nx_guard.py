"""The NX accepts one SSH stream per boot. A missed challenge ends that stream."""
import os
from pathlib import Path
import secrets
import select
import subprocess
import sys
import time

PULSE = Path('/tmp/g1-navigation.pulse')
EXPIRY = .22


def fresh(path):
    try:
        age = time.monotonic() - float(path.read_text())
        return 0 <= age < EXPIRY
    except (OSError, ValueError):
        return False


def guard(path=PULSE):
    # Timestamp the challenge, never the arrival of a potentially queued response.
    path.unlink(missing_ok=True)
    try:
        previous = None
        while True:
            start = time.monotonic()
            challenge = secrets.token_hex(16) + '\n'
            print(challenge, end='', flush=True)
            if not select.select([sys.stdin], [], [], .17)[0]:
                break
            if sys.stdin.readline() != challenge or time.monotonic() - start >= .17:
                break
            if previous is not None and time.monotonic() - previous >= EXPIRY:
                break
            previous = start
            tmp = path.with_suffix('.new')
            tmp.write_text(str(start))
            tmp.replace(path)
            time.sleep(.03)
    finally:
        path.unlink(missing_ok=True)


def panel():
    import tkinter as tk

    root = tk.Tk()
    root.title('G1 语义导航')
    root.attributes('-topmost', True)
    status = tk.StringVar(value='等待 NX')
    tk.Label(root, textvariable=status).pack()
    tk.Button(root, text='STOP 停车', bg='#bb2020', fg='white', font=('', 24, 'bold'),
              width=14, command=root.quit).pack()
    root.protocol('WM_DELETE_WINDOW', root.quit)
    proc = subprocess.Popen(['ssh', '-F', os.environ['G1_WIFI_SSH'], '-S', os.environ['NX_CONTROL'],
        os.environ['NX_HOST'], 'docker exec -i g1-robonix-core python3 -u cad_teb/control/nx_guard.py nx'],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    last = time.monotonic()
    received = False

    task = None
    target = tk.Entry(root, width=22, font=('', 14))
    tk.Label(root, text='输入区域、地标或物体名称').pack()
    target.pack()

    def submit():
        nonlocal task
        name = target.get().strip()
        if not name or task or not received or time.monotonic() - last >= EXPIRY:
            return
        start.config(state='disabled')
        target.delete(0, tk.END)
        status.set('正在请求导航 · ' + name)
        task = subprocess.Popen([sys.executable, 'semantic_goal.py', name])

    start = tk.Button(root, text='开始实机导航', state='disabled', command=submit)
    start.pack(fill='x')

    def respond(stream, mask):
        nonlocal last, received
        data = stream.readline(34)
        now = time.monotonic()
        if len(data) != 33 or (received and now - last >= EXPIRY):
            root.quit()
            return
        try:
            proc.stdin.write(data)
        except OSError:
            root.quit()
            return
        if not received:
            status.set('心跳已连接 · 关闭窗口即停车')
            start.config(state='normal')
        last, received = now, True

    def check():
        nonlocal task
        if task and task.poll() is not None:
            if task.returncode != 0:
                print('导航未完成，退出运控。请查阅目标日志。', flush=True)
                root.quit()
                return
            task = None
            status.set('已到达 · 等待新目标')
            start.config(state='normal')
        if time.monotonic() - last > (EXPIRY if received else 6):
            root.quit()
        root.after(30, check)

    root.createfilehandler(proc.stdout, tk.READABLE, respond)
    check()
    try:
        root.mainloop()
    finally:
        proc.stdin.close()
        if task and task.poll() is None:
            task.terminate()
        proc.terminate()
        proc.wait(timeout=3)


if __name__ == '__main__':
    if sys.argv[1:] == ['nx']:
        guard()
    else:
        panel()
