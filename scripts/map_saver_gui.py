#!/usr/bin/env python3
"""Small Tk window to save the ORB-SLAM3 map on demand.

Shows the map folder (editable, with a folder picker), the map name and the
maps already in that folder. "Save" calls /orbslam3/save_map
(orbslam3/srv/SaveMap), which writes <folder>/<name>.osa and <folder>/<name>.yaml
(settings copy that reloads the map when passed as config_file:=).

Parameters:
  map_dir   (string) initial folder
  map_name  (string) initial map name; empty -> map_YYYYmmdd_HHMMSS
  service   (string) SaveMap service name, default /orbslam3/save_map
"""

import os
import time
import tkinter as tk
from tkinter import filedialog, messagebox

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from orbslam3.srv import SaveMap


def default_map_name():
    return time.strftime('map_%Y%m%d_%H%M%S')


class MapSaverGui(Node):

    def __init__(self, root):
        super().__init__('orbslam3_map_saver_gui')
        map_dir = self.declare_parameter('map_dir', os.path.join(os.getcwd(), 'map')).value
        map_name = self.declare_parameter('map_name', '').value
        service = self.declare_parameter('service', '/orbslam3/save_map').value

        self.client = self.create_client(SaveMap, service)
        self.future = None

        self.root = root
        root.title('ORB-SLAM3 Map Saver')
        root.minsize(460, 320)

        self.dir_var = tk.StringVar(value=os.path.abspath(os.path.expanduser(map_dir)))
        self.name_var = tk.StringVar(value=map_name or default_map_name())
        self.status_var = tk.StringVar()

        frm = tk.Frame(root, padx=10, pady=10)
        frm.pack(fill=tk.BOTH, expand=True)
        frm.columnconfigure(1, weight=1)
        frm.rowconfigure(3, weight=1)

        tk.Label(frm, text='Map folder:').grid(row=0, column=0, sticky='w')
        dir_entry = tk.Entry(frm, textvariable=self.dir_var)
        dir_entry.grid(row=0, column=1, sticky='ew', padx=4)
        dir_entry.bind('<Return>', lambda _e: self.refresh_list())
        dir_entry.bind('<FocusOut>', lambda _e: self.refresh_list())
        tk.Button(frm, text='Browse...', command=self.browse).grid(row=0, column=2)

        tk.Label(frm, text='Map name:').grid(row=1, column=0, sticky='w', pady=(6, 0))
        tk.Entry(frm, textvariable=self.name_var).grid(
            row=1, column=1, sticky='ew', padx=4, pady=(6, 0))
        tk.Button(frm, text='New name', command=lambda: self.name_var.set(default_map_name())).grid(
            row=1, column=2, pady=(6, 0))

        tk.Label(frm, text='Saved maps in folder (click to reuse the name):').grid(
            row=2, column=0, columnspan=3, sticky='w', pady=(10, 0))
        list_frm = tk.Frame(frm)
        list_frm.grid(row=3, column=0, columnspan=3, sticky='nsew')
        self.listbox = tk.Listbox(list_frm, height=8)
        scroll = tk.Scrollbar(list_frm, command=self.listbox.yview)
        self.listbox.configure(yscrollcommand=scroll.set)
        self.listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.listbox.bind('<<ListboxSelect>>', self.on_select)

        btn_frm = tk.Frame(frm)
        btn_frm.grid(row=4, column=0, columnspan=3, sticky='ew', pady=(10, 0))
        self.save_btn = tk.Button(btn_frm, text='Save', width=12, command=self.save)
        self.save_btn.pack(side=tk.RIGHT)
        tk.Button(btn_frm, text='Refresh', command=self.refresh_list).pack(side=tk.RIGHT, padx=6)

        tk.Label(frm, textvariable=self.status_var, anchor='w', justify=tk.LEFT,
                 wraplength=440).grid(row=5, column=0, columnspan=3, sticky='ew', pady=(8, 0))

        self.refresh_list()

    # --- folder view -------------------------------------------------------
    def current_dir(self):
        return os.path.abspath(os.path.expanduser(self.dir_var.get().strip()))

    def browse(self):
        start = self.current_dir()
        if not os.path.isdir(start):
            start = os.path.dirname(start)
        chosen = filedialog.askdirectory(initialdir=start, title='Select map folder')
        if chosen:
            self.dir_var.set(chosen)
            self.refresh_list()

    def refresh_list(self):
        self.listbox.delete(0, tk.END)
        d = self.current_dir()
        if not os.path.isdir(d):
            self.listbox.insert(tk.END, '(folder does not exist yet; it is created on save)')
            return
        maps = sorted(
            (f for f in os.listdir(d) if f.endswith('.osa')),
            key=lambda f: os.path.getmtime(os.path.join(d, f)), reverse=True)
        if not maps:
            self.listbox.insert(tk.END, '(no maps)')
        for f in maps:
            path = os.path.join(d, f)
            size_mb = os.path.getsize(path) / 1e6
            stamp = time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(path)))
            yaml_mark = '' if os.path.isfile(path[:-4] + '.yaml') else '  (no yaml)'
            self.listbox.insert(tk.END, f'{f[:-4]}    {stamp}    {size_mb:.1f} MB{yaml_mark}')

    def on_select(self, _event):
        sel = self.listbox.curselection()
        if not sel:
            return
        text = self.listbox.get(sel[0])
        if not text.startswith('('):
            self.name_var.set(text.split()[0])

    # --- saving ------------------------------------------------------------
    def save(self):
        if self.future is not None:
            return
        d = self.current_dir()
        name = self.name_var.get().strip()
        if name.endswith('.osa'):
            name = name[:-4]
        if not name or '/' in name or name in ('.', '..'):
            messagebox.showerror('Map Saver', f"Invalid map name '{name}'.")
            return
        if os.path.exists(os.path.join(d, name + '.osa')) and not messagebox.askyesno(
                'Map Saver', f"'{name}' already exists in\n{d}\n\nOverwrite?"):
            return
        if not self.client.service_is_ready():
            self.status_var.set('SLAM node not available (service '
                                f'{self.client.srv_name} not found).')
            return

        req = SaveMap.Request()
        req.map_dir = d
        req.map_name = name
        self.future = self.client.call_async(req)
        self.save_btn.configure(state=tk.DISABLED)
        self.status_var.set(f'Saving {name} ... (tracking pauses until done)')
        self.get_logger().info(f'Requesting map save: {os.path.join(d, name)}')

    def poll(self):
        """Called periodically from the Tk loop."""
        rclpy.spin_once(self, timeout_sec=0)
        if self.future is not None and self.future.done():
            try:
                res = self.future.result()
                ok, msg = res.success, res.message
            except Exception as e:  # noqa: BLE001
                ok, msg = False, f'service call failed: {e}'
            self.future = None
            self.save_btn.configure(state=tk.NORMAL)
            self.status_var.set(('Saved: ' if ok else 'Error: ') + msg)
            (self.get_logger().info if ok else self.get_logger().error)(msg)
            self.refresh_list()
            if ok:
                self.name_var.set(default_map_name())


def main():
    rclpy.init()
    root = tk.Tk()
    node = MapSaverGui(root)

    def tick():
        if not rclpy.ok():
            root.destroy()
            return
        try:
            node.poll()
        except ExternalShutdownException:
            root.destroy()
            return
        root.after(50, tick)

    root.after(50, tick)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
