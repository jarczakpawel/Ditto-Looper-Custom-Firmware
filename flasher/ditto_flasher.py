import hashlib
from pathlib import Path
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import mido
from mido.backends import rtmidi

mido.set_backend('mido.backends.rtmidi')

PREFIX = bytes.fromhex('00 20 1f 00 75')
DIAG = PREFIX + b'\x15'
FIRMWARE_SHA256 = 'adcddec9522362a51ee2dc31d854c085ab3034afaf09a83d70ab0dadf9dd025a'
FIRMWARE_VERSION = '2.0.00'
FIRMWARE_BUILD = '401'


def firmware_packets():
    root = Path(getattr(sys, '_MEIPASS', Path(__file__).resolve().parent))
    data = (root / 'firmware.syx').read_bytes()
    if hashlib.sha256(data).hexdigest() != FIRMWARE_SHA256:
        raise ValueError('Niezgodna suma kontrolna wbudowanego firmware.')
    parts = data.split(b'\xf7')
    if parts[-1] != b'' or len(parts) < 4 or parts[0] != b'\xf0' + PREFIX + b'\x51\x01' or parts[-2] != b'\xf0' + PREFIX + b'\x52\x01':
        raise ValueError('Nieprawidłowy format aktualizacji Ditto.')
    count = len(parts) - 3
    for number, packet in enumerate(parts[1:-2]):
        if len(packet) != 159 or not packet.startswith(b'\xf0' + PREFIX + b'\x52\x00'):
            raise ValueError('Nieprawidłowa ramka firmware.')
        encoded = packet[8:]
        if len(encoded) != 151 or any(byte > 127 for byte in encoded):
            raise ValueError('Uszkodzone dane SysEx.')
        raw = bytes(byte | (128 if encoded[i] & (64 >> j) else 0)
                    for i in range(0, len(encoded), 8)
                    for j, byte in enumerate(encoded[i + 1:i + 8]))
        if len(raw) != 132 or struct.unpack_from('>HH', raw) != (number, count):
            raise ValueError('Nieprawidłowa kolejność ramek firmware.')
    return [mido.Message.from_bytes(packet + b'\xf7') for packet in parts[:-1]]


def discover():
    return [(name, 'BOOT' if 'boot' in name.casefold() else 'APP' if 'looper' in name.casefold() else '?')
            for name in mido.get_output_names() if 'ditto' in name.casefold()]


def midi_input_for(output):
    inputs = [name for name in mido.get_input_names() if 'ditto' in name.casefold()]
    if output in inputs:
        return output
    mode = 'boot' if 'boot' in output.casefold() else 'looper'
    matching = [name for name in inputs if mode in name.casefold()]
    if len(matching) == 1:
        return matching[0]
    if len(inputs) == 1 and len(discover()) == 1:
        return inputs[0]
    raise RuntimeError('Nie można jednoznacznie dobrać wejścia MIDI Ditto.')


def encode(data):
    packed = bytearray()
    for i in range(0, len(data), 7):
        block = data[i:i + 7]
        packed.append(sum((value >> 7) << (6 - index) for index, value in enumerate(block)))
        packed.extend(value & 127 for value in block)
    return bytes(packed)


def decode(data):
    if any(value > 127 for value in data):
        raise ValueError('Niepoprawna odpowiedź MIDI.')
    return bytes(value | (128 if data[i] & (64 >> j) else 0)
                 for i in range(0, len(data), 8)
                 for j, value in enumerate(data[i + 1:i + 8]))


def query_version(output):
    input_name = midi_input_for(output)
    with mido.open_input(input_name) as incoming, mido.open_output(output) as outgoing:
        result = []
        for command in ('getswver 1', 'getswver 2'):
            outgoing.send(mido.Message('sysex', data=DIAG + encode(command.encode('ascii'))))
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                message = incoming.poll()
                if message and message.type == 'sysex':
                    data = bytes(message.data)
                    if data.startswith(DIAG):
                        answer = decode(data[len(DIAG):]).rstrip(b'\0').decode('ascii').strip()
                        if not (answer == 'OK' or answer.startswith('OK ')):
                            raise RuntimeError('Ditto odrzuciło zapytanie o wersję.')
                        result.append(answer[3:] if answer != 'OK' else '')
                        break
                time.sleep(0.01)
            else:
                raise TimeoutError('Ditto nie odpowiada na diagnostykę USB-MIDI.')
        return result


class Flasher:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title('Ditto Looper - Firmware Updater')
        self.root.geometry('510x325')
        self.root.resizable(False, False)
        self.events = queue.Queue()
        self.devices = []
        self.busy = False
        self.selected = tk.StringVar()
        self.version = tk.StringVar(value='-')
        self.status = tk.StringVar(value='Podłącz Ditto przez USB.')
        frame = ttk.Frame(self.root, padding=22)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='Ditto Looper', font=('TkDefaultFont', 18, 'bold')).pack(anchor='w')
        ttk.Label(frame, text=f'Firmware {FIRMWARE_VERSION}  |  Build {FIRMWARE_BUILD}').pack(anchor='w', pady=(0, 17))
        ttk.Label(frame, text='Urządzenie MIDI').pack(anchor='w')
        controls = ttk.Frame(frame)
        controls.pack(fill='x', pady=(5, 10))
        self.device = ttk.Combobox(controls, textvariable=self.selected, state='readonly', width=42)
        self.device.pack(side='left', fill='x', expand=True, padx=(0, 9))
        self.device.bind('<<ComboboxSelected>>', self.selection_changed)
        self.refresh_button = ttk.Button(controls, text='Odśwież', command=self.refresh)
        self.refresh_button.pack(side='left')
        info = ttk.Frame(frame)
        info.pack(fill='x', pady=(0, 14))
        ttk.Label(info, text='Wersja w urządzeniu:').pack(side='left')
        ttk.Label(info, textvariable=self.version).pack(side='left', padx=(6, 12))
        self.version_button = ttk.Button(info, text='Sprawdź wersję', command=self.check_version)
        self.version_button.pack(side='right')
        self.flash_button = ttk.Button(frame, text='Flash firmware', command=self.flash)
        self.flash_button.pack(fill='x', ipady=5)
        self.progress = ttk.Progressbar(frame, mode='determinate', maximum=100)
        self.progress.pack(fill='x', pady=(10, 5))
        ttk.Label(frame, textvariable=self.status, wraplength=460).pack(anchor='w')
        self.root.after(100, self.drain)
        self.refresh()

    def run_job(self, task):
        self.busy = True
        self.update_buttons()

        def execute():
            try:
                task()
            except Exception as exc:
                self.events.put(('error', str(exc)))
            finally:
                self.events.put(('idle', None))

        threading.Thread(target=execute, daemon=True).start()

    def update_buttons(self):
        name = self.selected.get()
        mode = next((mode for port, mode in self.devices if port == name), None)
        self.device.configure(state='disabled' if self.busy else 'readonly')
        self.refresh_button.configure(state='disabled' if self.busy else 'normal')
        self.version_button.configure(state='normal' if not self.busy and mode == 'APP' else 'disabled')
        self.flash_button.configure(state='normal' if not self.busy and mode == 'BOOT' else 'disabled')

    def refresh(self):
        def task():
            found = discover()
            self.events.put(('devices', found))
            if not found:
                self.events.put(('status', 'Nie znaleziono Ditto. Sprawdź USB i zasilanie 9 V.'))

        self.run_job(task)

    def selection_changed(self, _event=None):
        self.version.set('-')
        self.update_buttons()
        if self.selected.get() and not self.busy:
            self.check_version()

    def check_version(self):
        name = self.selected.get()
        mode = next((mode for port, mode in self.devices if port == name), None)
        if mode != 'APP' or self.busy:
            return

        def task():
            self.events.put(('status', 'Odczyt wersji Ditto...'))
            version, build = query_version(name)
            self.events.put(('version', f'{version}  |  Build {build}'))
            self.events.put(('status', 'Urządzenie działa w trybie aplikacji. Aby flashować, uruchom bootloader.'))

        self.run_job(task)

    def flash(self):
        name = self.selected.get()
        if self.busy or (name, 'BOOT') not in self.devices:
            return
        if not messagebox.askyesno('Potwierdź aktualizację',
                f'Wgrać Ditto Custom Firmware {FIRMWARE_VERSION} Build {FIRMWARE_BUILD}?\n\n'
                'Nie odłączaj USB ani zasilania 9 V podczas aktualizacji.\n'
                'Przed aktualizacją zachowaj ważne nagrania.'):
            return

        def task():
            frames = firmware_packets()
            boot = discover()
            if boot != [(name, 'BOOT')]:
                raise RuntimeError('Do aktualizacji podłącz dokładnie jedno Ditto Boot.')
            self.events.put(('status', 'Wysyłanie firmware przez USB-MIDI...'))
            with mido.open_output(name) as outgoing:
                for number, packet in enumerate(frames):
                    try:
                        outgoing.send(packet)
                    except Exception:
                        if number < len(frames) - 32:
                            raise
                        break
                    if number == 0:
                        time.sleep(0.1)
                    elif number < len(frames) - 1:
                        page = number - 1
                        time.sleep(0.12 if page % 32 == 0 else 0.09 if page % 32 == 31 else 0.024)
                    if number % 16 == 0 or number == len(frames) - 1:
                        self.events.put(('progress', int(100 * (number + 1) / len(frames))))
            self.events.put(('status', 'Oczekiwanie na uruchomienie Ditto...'))
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                apps = [port for port, mode in discover() if mode == 'APP']
                if len(apps) == 1:
                    try:
                        version, build = query_version(apps[0])
                    except (OSError, RuntimeError, TimeoutError):
                        time.sleep(0.3)
                        continue
                    self.events.put(('devices', discover()))
                    self.events.put(('version', f'{version}  |  Build {build}'))
                    if (version, build) != (FIRMWARE_VERSION, FIRMWARE_BUILD):
                        raise RuntimeError(f'Ditto zgłasza {version}, build {build}, zamiast oczekiwanej wersji.')
                    self.events.put(('status', f'Ditto uruchomione: {version}, build {build}. Pełny PFlash nie był weryfikowany.'))
                    self.events.put(('complete', None))
                    return
                time.sleep(0.25)
            raise TimeoutError('Nie potwierdzono ponownego uruchomienia Ditto. Nie ponawiaj flashowania bez diagnostyki.')

        self.progress['value'] = 0
        self.run_job(task)

    def drain(self):
        try:
            while True:
                event, value = self.events.get_nowait()
                if event == 'devices':
                    previous = self.selected.get()
                    self.devices = value
                    names = [name for name, _ in value]
                    self.device['values'] = names
                    self.selected.set(previous if previous in names else names[0] if names else '')
                    self.version.set('-')
                    if value:
                        mode = dict(value)[self.selected.get()]
                        self.status.set('Ditto Boot - gotowe do flashowania.' if mode == 'BOOT'
                                        else 'Ditto Looper - można sprawdzić wersję.' if mode == 'APP'
                                        else 'Nieznany tryb urządzenia.')
                elif event == 'version':
                    self.version.set(value)
                elif event == 'status':
                    self.status.set(value)
                elif event == 'progress':
                    self.progress['value'] = value
                elif event == 'error':
                    self.status.set('Błąd: ' + value)
                    messagebox.showerror('Ditto Flasher', value)
                elif event == 'complete':
                    messagebox.showinfo('Ditto Flasher', 'Firmware wysłany. Ditto uruchomiło oczekiwaną wersję.')
                elif event == 'idle':
                    self.busy = False
                self.update_buttons()
        except queue.Empty:
            pass
        self.root.after(100, self.drain)


if __name__ == '__main__':
    Flasher().root.mainloop()
