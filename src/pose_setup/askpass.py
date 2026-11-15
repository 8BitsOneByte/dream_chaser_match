#!/usr/bin/env python3
import sys,tkinter as tk
from tkinter import simpledialog,messagebox
root=tk.Tk();root.withdraw()
prompt=sys.argv[1] if len(sys.argv)>1 else 'SSH password'
if 'yes/no' in prompt:
    value='yes' if messagebox.askyesno('确认SSH主机',prompt,parent=root) else 'no'
else:
    value=simpledialog.askstring('树莓派SSH登录',prompt,show='*',parent=root)
if value is None:sys.exit(1)
print(value)
root.destroy()
