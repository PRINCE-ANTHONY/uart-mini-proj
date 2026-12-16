import csv
import random
from datetime import datetime

import serial
from serial.tools import list_ports
from PySide6.QtCore import QObject, QThread, Signal, Slot
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel,
    QPushButton, QComboBox, QLineEdit, QTabWidget, QTextEdit, QGroupBox,
    QSpinBox, QCheckBox, QFileDialog, QMessageBox, QProgressBar, QFrame
)

from communication.protocol import BoardProtocol, BAUD

STYLE = """
QMainWindow, QWidget { background: #0b1220; color: #e5e7eb; font-family: Segoe UI; font-size: 10pt; }
QGroupBox { border: 1px solid #263449; border-radius: 10px; margin-top: 12px; padding: 12px; font-weight: 600; }
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 5px; color: #93c5fd; }
QPushButton { background: #2563eb; color: white; border: 0; border-radius: 7px; padding: 9px 14px; font-weight: 600; }
QPushButton:hover { background: #3b82f6; }
QPushButton:disabled { background: #334155; color: #94a3b8; }
QLineEdit, QComboBox, QSpinBox { background: #111c2e; color: #f8fafc; border: 1px solid #334155; border-radius: 6px; padding: 7px; }
QTextEdit { background: #07101d; color: #cbd5e1; border: 1px solid #263449; border-radius: 8px; font-family: Consolas; }
QTabWidget::pane { border: 1px solid #263449; border-radius: 8px; }
QTabBar::tab { background: #111c2e; padding: 10px 18px; margin-right: 4px; border-radius: 6px; }
QTabBar::tab:selected { background: #1d4ed8; }
QLabel#muted { color: #94a3b8; }
QLabel#metric { font-size: 21pt; font-weight: 700; color: #60a5fa; }
QProgressBar { border: 1px solid #334155; border-radius: 5px; text-align: center; background: #111c2e; }
QProgressBar::chunk { background: #2563eb; border-radius: 5px; }
"""

class TaskWorker(QObject):
    finished = Signal(object)
    failed = Signal(str)
    progress = Signal(int, str)
    log = Signal(str)

    def __init__(self, port, task, args):
        super().__init__()
        self.port, self.task, self.args = port, task, args

    @Slot()
    def run(self):
        ser = None
        try:
            ser = serial.Serial(self.port, BAUD, timeout=1.5, write_timeout=1.5)
            ser.reset_input_buffer()
            board = BoardProtocol(ser)
            result = None
            if self.task == "connect_probe":
                board.set_mask(0)
                result = board.send_word(0x0123456789ABCDEF)
            elif self.task == "send":
                mask, word = self.args
                board.set_mask(mask)
                result = board.send_word(word)
            elif self.task == "counters":
                result = board.read_counters()
            elif self.task == "set_mask_only":
                board.set_mask(self.args)
                result = None
            elif self.task == "campaign":
                n_clean, n_double, n_triple, seed = self.args
                rng = random.Random(seed)
                rows = []
                total = n_clean + 72 + n_double + n_triple
                done = 0

                def run_case(kind, positions, count):
                    nonlocal done
                    mask = sum(1 << p for p in positions)
                    board.set_mask(mask)
                    for _ in range(count):
                        sent = rng.getrandbits(64)
                        try:
                            reply = board.send_word(sent)
                            flags = reply.flags
                            if flags & 0x06:
                                outcome = "detected"
                            elif flags & 0x01:
                                outcome = "corrected" if reply.data == sent else "miscorrected"
                            else:
                                outcome = "ok" if reply.data == sent else "silent"
                            received = f"{reply.data:016X}"
                        except Exception as exc:
                            outcome, received, flags = "timeout", "", ""
                            self.log.emit(f"Timeout/error during {kind}: {exc}")
                        rows.append({
                            "error_type": kind,
                            "bit_positions": ",".join(map(str, positions)),
                            "sent": f"{sent:016X}",
                            "received": received,
                            "flags": flags,
                            "outcome": outcome,
                        })
                        done += 1
                        self.progress.emit(int(done * 100 / total), f"{kind}: {done}/{total}")
                run_case("none", [], n_clean)
                for pos in range(72):
                    run_case("single", [pos], 1)
                for _ in range(n_double):
                    run_case("double", sorted(rng.sample(range(72), 2)), 1)
                for _ in range(n_triple):
                    run_case("triple", sorted(rng.sample(range(72), 3)), 1)
                board.set_mask(0)
                result = rows
            self.finished.emit(result)
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("UART + (72,64) SECDED | FPGA Control & Monitor")
        self.resize(1120, 760)
        self.setMinimumSize(900, 650)
        self.worker_thread = None
        self.worker = None
        self.last_campaign = []
        self.connected = False

        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(14)

        header = QHBoxLayout()
        title_col = QVBoxLayout()
        title = QLabel("UART / SECDED CONTROL CENTER")
        title.setStyleSheet("font-size: 19pt; font-weight: 800; color: #f8fafc;")
        subtitle = QLabel("Basys 3 FPGA  •  72-bit fault injection  •  64-bit payload  •  115200 baud")
        subtitle.setObjectName("muted")
        title_col.addWidget(title)
        title_col.addWidget(subtitle)
        header.addLayout(title_col)
        header.addStretch()
        self.status = QLabel("● DISCONNECTED")
        self.status.setStyleSheet("color:#f87171;font-weight:700;")
        header.addWidget(self.status)
        layout.addLayout(header)

        conn = QGroupBox("FPGA CONNECTION")
        cl = QHBoxLayout(conn)
        self.port = QComboBox()
        self.port.setMinimumWidth(180)
        self.refresh_ports()
        refresh = QPushButton("Refresh")
        refresh.clicked.connect(self.refresh_ports)
        self.connect_btn = QPushButton("Connect / Probe")
        self.connect_btn.clicked.connect(self.connect_probe)
        self.disconnect_btn = QPushButton("Disconnect")
        self.disconnect_btn.setEnabled(False)
        self.disconnect_btn.clicked.connect(self.disconnect_board)
        cl.addWidget(QLabel("Serial port"))
        cl.addWidget(self.port)
        cl.addWidget(refresh)
        cl.addWidget(self.connect_btn)
        cl.addWidget(self.disconnect_btn)
        cl.addStretch()
        cl.addWidget(QLabel("115200 · 8-N-1"))
        layout.addWidget(conn)

        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)
        self.tabs.addTab(self.dashboard_tab(), "Dashboard")
        self.tabs.addTab(self.transmit_tab(), "Transmit & Inspect")
        self.tabs.addTab(self.fault_tab(), "Fault Injection")
        self.tabs.addTab(self.results_tab(), "Campaign Results")
        self.tabs.addTab(self.log_tab(), "Activity Log")

        self.setStyleSheet(STYLE)
        self.log("GUI ready. Connect the Basys 3 after loading the correct bitstream.")

    def dashboard_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        grid = QGridLayout()
        self.metric_connection = self.metric_card("Board", "Not connected")
        self.metric_corrected = self.metric_card("Corrected errors", "—")
        self.metric_uncorrectable = self.metric_card("Uncorrectable", "—")
        self.metric_resync = self.metric_card("Resynchronisations", "—")
        self.metric_overflow = self.metric_card("Output overflows", "—")
        for i, card in enumerate([self.metric_connection, self.metric_corrected, self.metric_uncorrectable, self.metric_resync, self.metric_overflow]):
            grid.addWidget(card, i // 3, i % 3)
        l.addLayout(grid)
        note = QLabel("Counters are read from the FPGA using command 'C'. They are cumulative hardware counters.")
        note.setObjectName("muted"); note.setWordWrap(True)
        l.addWidget(note)
        row = QHBoxLayout()
        self.counter_btn = QPushButton("Refresh hardware counters")
        self.counter_btn.clicked.connect(self.read_counters)
        row.addWidget(self.counter_btn); row.addStretch()
        l.addLayout(row)
        l.addStretch()
        return w

    def metric_card(self, name, value):
        box = QGroupBox(name)
        v = QVBoxLayout(box)
        label = QLabel(value); label.setObjectName("metric")
        v.addWidget(label)
        box.value_label = label
        return box

    def transmit_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        group = QGroupBox("Send one 64-bit data word")
        g = QGridLayout(group)
        self.word = QLineEdit("0123456789ABCDEF")
        self.word.setMaxLength(16)
        self.word.setPlaceholderText("16 hexadecimal digits")
        self.send_btn = QPushButton("Send word")
        self.send_btn.clicked.connect(self.send_word)
        self.reply = QLabel("No reply yet"); self.reply.setWordWrap(True)
        g.addWidget(QLabel("Payload (HEX)"), 0, 0); g.addWidget(self.word, 0, 1)
        g.addWidget(self.send_btn, 0, 2)
        g.addWidget(QLabel("FPGA response"), 1, 0); g.addWidget(self.reply, 1, 1, 1, 2)
        l.addWidget(group)
        flags = QGroupBox("Reply flag definitions")
        fl = QVBoxLayout(flags)
        fl.addWidget(QLabel("Bit 0: corrected   |   Bit 1: uncorrectable   |   Bit 2: UART framing error"))
        l.addWidget(flags)
        l.addStretch()
        return w

    def fault_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        group = QGroupBox("72-bit fault injection mask")
        g = QGridLayout(group)
        self.sw_warning = QLabel("IMPORTANT: Set Basys 3 switch SW0 UP to enable injection.")
        self.sw_warning.setStyleSheet("color:#fbbf24;font-weight:700;")
        g.addWidget(self.sw_warning, 0, 0, 1, 4)
        self.bit_pos = QSpinBox(); self.bit_pos.setRange(0, 71); self.bit_pos.setValue(0)
        self.add_bit_btn = QPushButton("Set single-bit mask")
        self.add_bit_btn.clicked.connect(self.set_single_mask)
        self.clear_mask_btn = QPushButton("Clear mask")
        self.clear_mask_btn.clicked.connect(self.clear_mask)
        g.addWidget(QLabel("Codeword bit position (0–71)"), 1, 0)
        g.addWidget(self.bit_pos, 1, 1); g.addWidget(self.add_bit_btn, 1, 2)
        g.addWidget(self.clear_mask_btn, 1, 3)
        self.mask_display = QLineEdit("000000000000000000")
        self.mask_display.setReadOnly(True)
        g.addWidget(QLabel("Current mask (18 HEX digits)"), 2, 0)
        g.addWidget(self.mask_display, 2, 1, 1, 3)
        l.addWidget(group)
        info = QLabel("The mask is sent as 9 little-endian bytes using command 'M'. The Verilog wrapper forces the mask to zero unless SW0 is high.")
        info.setWordWrap(True); info.setObjectName("muted")
        l.addWidget(info)
        l.addStretch()
        self.current_mask = 0
        return w

    def results_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        group = QGroupBox("Automated hardware fault campaign")
        g = QGridLayout(group)
        self.clean_n = QSpinBox(); self.clean_n.setRange(1, 500); self.clean_n.setValue(20)
        self.double_n = QSpinBox(); self.double_n.setRange(0, 2000); self.double_n.setValue(100)
        self.triple_n = QSpinBox(); self.triple_n.setRange(0, 2000); self.triple_n.setValue(100)
        self.run_campaign_btn = QPushButton("Run campaign")
        self.run_campaign_btn.clicked.connect(self.run_campaign)
        self.export_btn = QPushButton("Export CSV")
        self.export_btn.setEnabled(False)
        self.export_btn.clicked.connect(self.export_csv)
        g.addWidget(QLabel("Clean words"), 0, 0); g.addWidget(self.clean_n, 0, 1)
        g.addWidget(QLabel("Random double-bit cases"), 0, 2); g.addWidget(self.double_n, 0, 3)
        g.addWidget(QLabel("Random triple-bit cases"), 1, 0); g.addWidget(self.triple_n, 1, 1)
        g.addWidget(self.run_campaign_btn, 1, 2); g.addWidget(self.export_btn, 1, 3)
        l.addWidget(group)
        self.progress = QProgressBar(); self.progress.setValue(0)
        l.addWidget(self.progress)
        self.summary = QTextEdit(); self.summary.setReadOnly(True)
        self.summary.setPlaceholderText("Campaign summary will appear here.")
        l.addWidget(self.summary, 1)
        return w

    def log_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.activity = QTextEdit(); self.activity.setReadOnly(True)
        l.addWidget(self.activity)
        return w

    def refresh_ports(self):
        current = self.port.currentText() if hasattr(self, "port") else ""
        ports = [p.device for p in list_ports.comports()]
        if hasattr(self, "port"):
            self.port.clear()
            self.port.addItems(ports)
            if current in ports: self.port.setCurrentText(current)

    def log(self, message):
        if hasattr(self, "activity"):
            stamp = datetime.now().strftime("%H:%M:%S")
            self.activity.append(f"[{stamp}] {message}")

    def start_task(self, task, args=None):
        if self.worker_thread is not None:
            QMessageBox.information(self, "Busy", "A serial operation is already running.")
            return
        if not self.port.currentText():
            QMessageBox.warning(self, "No serial port", "Select the FPGA COM port first.")
            return
        self.set_busy(True)
        self.worker_thread = QThread()
        self.worker = TaskWorker(self.port.currentText(), task, args)
        self.worker.moveToThread(self.worker_thread)
        self.worker_thread.started.connect(self.worker.run)
        self.worker.finished.connect(self.task_finished)
        self.worker.failed.connect(self.task_failed)
        self.worker.log.connect(self.log)
        self.worker.finished.connect(self.worker_thread.quit)
        self.worker.failed.connect(self.worker_thread.quit)
        self.worker_thread.finished.connect(self.cleanup_worker)
        self.worker_thread.start()

    def cleanup_worker(self):
        self.worker_thread = None
        self.worker = None
        self.set_busy(False)

    def set_busy(self, busy):
        for widget in [self.connect_btn, self.send_btn, self.counter_btn, self.add_bit_btn,
                       self.clear_mask_btn, self.run_campaign_btn]:
            widget.setEnabled(not busy)
        if busy: self.status.setText("● COMMUNICATING")
        elif self.connected: self.status.setText("● CONNECTED")
        else: self.status.setText("● DISCONNECTED")

    def connect_probe(self):
        self.start_task("connect_probe")

    def disconnect_board(self):
        self.connected = False
        self.status.setText("● DISCONNECTED")
        self.status.setStyleSheet("color:#f87171;font-weight:700;")
        self.metric_connection.value_label.setText("Not connected")
        self.log("Disconnected (no persistent serial handle is held by this GUI).")

    def send_word(self):
        try:
            text = self.word.text().strip()
            if not text: raise ValueError("Enter a 64-bit hexadecimal word.")
            word = int(text, 16)
            if len(text) > 16 or word >= (1 << 64): raise ValueError("Enter at most 16 hexadecimal digits.")
        except ValueError as exc:
            QMessageBox.warning(self, "Invalid data", str(exc)); return
        self.start_task("send", (self.current_mask, word))

    def set_single_mask(self):
        self.current_mask = 1 << self.bit_pos.value()
        self.mask_display.setText(f"{self.current_mask:018X}")
        self.start_task("set_mask_only", self.current_mask)

    def clear_mask(self):
        self.current_mask = 0
        self.mask_display.setText(f"{0:018X}")
        self.start_task("set_mask_only", 0)

    def read_counters(self):
        self.start_task("counters")

    def run_campaign(self):
        self.start_task("campaign", (self.clean_n.value(), self.double_n.value(),
                                     self.triple_n.value(), 1))

    def task_finished(self, result):
        if isinstance(result, list):
            self.last_campaign = result
            counts = {}
            for row in result:
                key = (row["error_type"], row["outcome"])
                counts[key] = counts.get(key, 0) + 1
            lines = ["ERROR TYPE       WORDS    OK  CORRECTED  DETECTED  MISCORRECTED  SILENT  TIMEOUT"]
            for kind in ["none", "single", "double", "triple"]:
                subset = [r for r in result if r["error_type"] == kind]
                if subset:
                    vals = [sum(1 for r in subset if r["outcome"] == out)
                            for out in ["ok", "corrected", "detected", "miscorrected", "silent", "timeout"]]
                    lines.append(f"{kind:<12}{len(subset):>5}  " + "  ".join(f"{v:>5}" for v in vals))
            self.summary.setPlainText("\n".join(lines))
            self.export_btn.setEnabled(True)
            self.log(f"Campaign completed: {len(result)} test cases.")
            self.progress.setValue(100)
        elif hasattr(result, "corrected"):
            self.metric_corrected.value_label.setText(str(result.corrected))
            self.metric_uncorrectable.value_label.setText(str(result.uncorrectable))
            self.metric_resync.value_label.setText(str(result.resync))
            self.metric_overflow.value_label.setText(str(result.overflow))
            self.log(f"Counters: corrected={result.corrected}, uncorrectable={result.uncorrectable}, resync={result.resync}, overflow={result.overflow}")
        elif result is None:
            self.log("Operation completed.")
        else:
            self.reply.setText(f"Received: {result.data:016X}   |   flags: {result.flags:03b} (0x{result.flags:X})")
            self.log(f"Probe/reply: {result.data:016X}, flags={result.flags:03b}")
            if self.worker and self.worker.task == "connect_probe":
                self.connected = True
                self.metric_connection.value_label.setText("Probe OK")
                self.status.setStyleSheet("color:#4ade80;font-weight:700;")
        if self.worker and self.worker.task == "set_mask_only":
            self.log(f"Fault mask sent: 0x{self.worker.args:018X}")
        self.set_busy(False)

    def task_failed(self, message):
        self.log("ERROR: " + message)
        self.set_busy(False)
        QMessageBox.critical(self, "Communication error", message)

    def export_csv(self):
        if not self.last_campaign: return
        path, _ = QFileDialog.getSaveFileName(self, "Save campaign results", "secded_results.csv", "CSV files (*.csv)")
        if not path: return
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(self.last_campaign[0].keys()))
            writer.writeheader(); writer.writerows(self.last_campaign)
        self.log(f"Exported {len(self.last_campaign)} rows to {path}")
        QMessageBox.information(self, "Export complete", f"Saved results to:\n{path}")
