"""Simple GUI serial monitor for the LG290P."""

import queue
import threading
import tkinter as tk
from tkinter import scrolledtext, ttk

import serial


PORT = "COM15"
BAUD_RATE = 460800


class SerialMonitor:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.connection: serial.Serial | None = None
        self.reader: threading.Thread | None = None
        self.stop_event = threading.Event()
        self.messages: queue.Queue[tuple[str, str]] = queue.Queue()

        root.title("LG290P Serial Monitor")
        root.geometry("720x480")
        root.minsize(480, 320)

        frame = ttk.Frame(root, padding=10)
        frame.pack(fill=tk.BOTH, expand=True)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(1, weight=1)

        toolbar = ttk.Frame(frame)
        toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self.status = ttk.Label(toolbar, text=f"Disconnected ({PORT}, {BAUD_RATE} baud)")
        self.status.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.connect_button = ttk.Button(
            toolbar, text="Connect", command=self.toggle_connection
        )
        self.connect_button.pack(side=tk.RIGHT)

        self.output = scrolledtext.ScrolledText(frame, wrap=tk.WORD, state=tk.DISABLED)
        self.output.grid(row=1, column=0, sticky="nsew", pady=(0, 8))

        command_frame = ttk.Frame(frame)
        command_frame.grid(row=2, column=0, sticky="ew")
        command_frame.columnconfigure(0, weight=1)
        self.command = ttk.Entry(command_frame)
        self.command.grid(row=0, column=0, sticky="ew", padx=(0, 8))
        self.command.bind("<Return>", self.send_command)
        self.send_button = ttk.Button(
            command_frame, text="Send", command=self.send_command, state=tk.DISABLED
        )
        self.send_button.grid(row=0, column=1)

        root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.process_messages)
        self.connect()

    def connect(self) -> None:
        try:
            connection = serial.Serial(
                PORT, BAUD_RATE, timeout=0.1, write_timeout=1
            )
        except serial.SerialException as error:
            self.status.config(text=f"Could not open {PORT}: {error}")
            self.connect_button.config(text="Connect")
            return

        self.connection = connection
        self.stop_event = threading.Event()
        self.reader = threading.Thread(
            target=self.read_serial,
            args=(connection, self.stop_event),
            daemon=True,
        )
        self.reader.start()
        self.status.config(text=f"Connected to {PORT} at {BAUD_RATE} baud")
        self.connect_button.config(text="Disconnect")
        self.send_button.config(state=tk.NORMAL)
        self.command.focus_set()

    def read_serial(
        self, connection: serial.Serial, stop_event: threading.Event
    ) -> None:
        while not stop_event.is_set():
            try:
                data = connection.readline()
            except serial.SerialException as error:
                self.messages.put(("error", str(error)))
                return
            if data:
                self.messages.put(("data", data.decode("utf-8", errors="replace")))

    def process_messages(self) -> None:
        while True:
            try:
                message_type, message = self.messages.get_nowait()
            except queue.Empty:
                break

            if message_type == "data":
                self.output.configure(state=tk.NORMAL)
                self.output.insert(tk.END, message)
                self.output.see(tk.END)
                self.output.configure(state=tk.DISABLED)
            elif self.connection is not None:
                self.disconnect(f"Serial read error: {message}")

        self.root.after(50, self.process_messages)

    def send_command(self, event: tk.Event | None = None) -> str:
        if event is not None:
            event.widget.focus_set()

        if self.connection is None:
            self.status.config(text="Not connected")
            return "break"

        command = self.command.get()
        try:
            self.connection.write((command + "\r\n").encode("utf-8"))
        except serial.SerialException as error:
            self.disconnect(f"Serial write error: {error}")
            return "break"

        self.output.configure(state=tk.NORMAL)
        self.output.insert(tk.END, f"> {command}\n")
        self.output.see(tk.END)
        self.output.configure(state=tk.DISABLED)
        self.command.delete(0, tk.END)
        return "break"

    def toggle_connection(self) -> None:
        if self.connection is None:
            self.connect()
        else:
            self.disconnect()

    def disconnect(self, status: str | None = None) -> None:
        self.stop_event.set()
        connection = self.connection
        self.connection = None
        if connection is not None and connection.is_open:
            connection.close()

        self.connect_button.config(text="Connect")
        self.send_button.config(state=tk.DISABLED)
        self.status.config(
            text=status or f"Disconnected ({PORT}, {BAUD_RATE} baud)"
        )

    def close(self) -> None:
        self.disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    SerialMonitor(root)
    root.mainloop()


if __name__ == "__main__":
    main()
