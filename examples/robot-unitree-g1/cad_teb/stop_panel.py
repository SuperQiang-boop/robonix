"""A local, latching software stop for G1 navigation and direct movement."""
import sys
import tkinter as tk
from pathlib import Path

pulse = Path(sys.argv[1])
root = tk.Tk()
root.title('G1 底盘控制')
root.attributes('-topmost', True)


def stop():
    pulse.unlink(missing_ok=True)
    button.config(text='已锁定底盘', state='disabled')
    reset.config(state='normal')


def arm():
    button.config(text='STOP 停车', state='normal')
    reset.config(state='disabled')


def update():
    if button['state'] == 'normal':
        pulse.touch()
    root.after(50, update)


button = tk.Button(root, command=stop, bg='#bb2020', fg='white', font=('', 24, 'bold'), width=14)
button.pack()
reset = tk.Button(root, text='恢复待命（不续跑）', command=arm)
reset.pack(fill='x')
root.protocol('WM_DELETE_WINDOW', root.quit)
arm()
update()
try:
    root.mainloop()
finally:
    pulse.unlink(missing_ok=True)
