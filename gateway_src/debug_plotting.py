import sys
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel, QPushButton
from PyQt5.QtCore import pyqtSlot, QThread, pyqtSignal
import paho.mqtt.client as mqtt
import json
import csv
from datetime import datetime
from dataclasses import dataclass, field

# Configuration
WINDOW_SIZE = 1600     # Number of samples to keep on screen
DOWN_SAMPLE = 1         # Set to 2 or 4 if plotting gets too heavy at high sample rates

# MQTT Topics
class Topics:
    ECG_WF = "seambp/uah/debug_ecg"
    ECG_FEAT = "seambp/uah/ecg_features"
    PPG_WF = "seambp/uah/debug_ppg"
    PPG_FEAT = "seambp/uah/ppg_features"

@dataclass
class WavelengthData:
    """Wavelength data: waveform buffers plus all PPG features for that wavelength."""
    plot_buffer: np.ndarray = field(default_factory=lambda: np.zeros(WINDOW_SIZE))
    csv_buf: list = field(default_factory=list) # waveform buffer
    csv_ppg_hr: list = field(default_factory=list) # PPG features
    csv_ppg_rr_int: list = field(default_factory=list)
    csv_pulse_st: list = field(default_factory=list)
    csv_pulse_midt: list = field(default_factory=list)
    csv_pulse_endt: list = field(default_factory=list)
    csv_pulse_height: list = field(default_factory=list)
    csv_pulse_width: list = field(default_factory=list)
    csv_ppg_hrv: list = field(default_factory=list)


class DebugWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SEAM-BP Waveform Debugger (3x PPG + 1x ECG)")
        self.resize(1200, 800)

        # 1. Main Layout
        self.central_widget = QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QVBoxLayout(self.central_widget)

        # 2. Status Bar (Top)
        self.status_label = QLabel("Waiting for MQTT stream...")
        self.status_label.setStyleSheet("font-size: 14px; color: #888; font-weight: bold;")
        self.layout.addWidget(self.status_label)

        # 3. Initialize Data Buffers
        self.ptr = 0
        self.buffer_ecg = np.zeros(WINDOW_SIZE)
        self.wl_950 = WavelengthData()
        self.wl_810 = WavelengthData()
        self.wl_670 = WavelengthData()

        self.csv_buf_ecg = []
        self.timestamp_ecg = []
        self.timestamp_ppg = []

        # ECG Feature Variables
        self.rr_interval_ms = None
        self.r_peak_amplitude = None
        self.baseline_amplitude = None
        self.heart_rate = None
        self.hrv_ms = None
        self.csv_buf_rrint = []
        self.csv_buf_rpeak = []
        self.csv_buf_bl = []
        self.csv_buf_hr = []
        self.csv_buf_hrv = []

        # PPG features are now in WavelengthData (wl_950, wl_810, wl_670)

        # 4. Setup Graphs
        self.setup_plots()

    def closeEvent(self, event):
        # Will be called either when the application window is closed
        current_date = datetime.now().strftime("%m-%d_%H-%M")
        csv_filename = str(current_date) + "_seambp_debug_data.csv"
        print("Writing debug data to file " + csv_filename)
        with open(csv_filename, 'w', newline='') as csvfile:
            csv_writer = csv.writer(csvfile, delimiter=',')
            csv_writer.writerow(["ECG Timestamp (ms)", "ECG", "PPG Timestamp (ms)", "950nm", "810nm", "670nm",
                                "RR Interval (ms)", "R Peak Amplitude", "Baseline Amplitude", "Heart Rate (BPM)", "HRV (ms)",
                                "950nm HR", "950nm RR Int", "950nm Pulse Start", "950nm Pulse Mid", "950nm Pulse End", "950nm Pulse Height", "950nm Pulse Width", "950nm HRV",
                                "810nm HR", "810nm RR Int", "810nm Pulse Start", "810nm Pulse Mid", "810nm Pulse End", "810nm Pulse Height", "810nm Pulse Width", "810nm HRV",
                                "670nm HR", "670nm RR Int", "670nm Pulse Start", "670nm Pulse Mid", "670nm Pulse End", "670nm Pulse Height", "670nm Pulse Width", "670nm HRV"])
            n_ecg = len(self.csv_buf_ecg)
            n_ppg = len(self.wl_950.csv_buf)
            n = max(n_ecg, n_ppg)
            if n == 0:
                print("No data to write")
            for i in range(n):
                ts_ecg = self.timestamp_ecg[i] if i < n_ecg else ""
                ecg = self.csv_buf_ecg[i] if i < n_ecg else ""
                ts_ppg = self.timestamp_ppg[i] if i < n_ppg else ""
                p950 = self.wl_950.csv_buf[i] if i < n_ppg else ""
                p810 = self.wl_810.csv_buf[i] if i < n_ppg else ""
                p670 = self.wl_670.csv_buf[i] if i < n_ppg else ""
                rrint_ecg = self.csv_buf_rrint[i] if i < len(self.csv_buf_rrint) else ""
                rp_amp_ecg = self.csv_buf_rpeak[i] if i < len(self.csv_buf_rpeak) else ""
                bl_amp_ecg = self.csv_buf_bl[i] if i < len(self.csv_buf_bl) else ""
                hr_ecg = self.csv_buf_hr[i] if i < len(self.csv_buf_hr) else ""
                hrv_ecg = self.csv_buf_hrv[i] if i < len(self.csv_buf_hrv) else ""
                # Per-wavelength PPG features
                w950 = (self.wl_950.csv_ppg_hr[i] if i < len(self.wl_950.csv_ppg_hr) else "",
                        self.wl_950.csv_ppg_rr_int[i] if i < len(self.wl_950.csv_ppg_rr_int) else "",
                        self.wl_950.csv_pulse_st[i] if i < len(self.wl_950.csv_pulse_st) else "",
                        self.wl_950.csv_pulse_midt[i] if i < len(self.wl_950.csv_pulse_midt) else "",
                        self.wl_950.csv_pulse_endt[i] if i < len(self.wl_950.csv_pulse_endt) else "",
                        self.wl_950.csv_pulse_height[i] if i < len(self.wl_950.csv_pulse_height) else "",
                        self.wl_950.csv_pulse_width[i] if i < len(self.wl_950.csv_pulse_width) else "",
                        self.wl_950.csv_ppg_hrv[i] if i < len(self.wl_950.csv_ppg_hrv) else "")
                w810 = (self.wl_810.csv_ppg_hr[i] if i < len(self.wl_810.csv_ppg_hr) else "",
                        self.wl_810.csv_ppg_rr_int[i] if i < len(self.wl_810.csv_ppg_rr_int) else "",
                        self.wl_810.csv_pulse_st[i] if i < len(self.wl_810.csv_pulse_st) else "",
                        self.wl_810.csv_pulse_midt[i] if i < len(self.wl_810.csv_pulse_midt) else "",
                        self.wl_810.csv_pulse_endt[i] if i < len(self.wl_810.csv_pulse_endt) else "",
                        self.wl_810.csv_pulse_height[i] if i < len(self.wl_810.csv_pulse_height) else "",
                        self.wl_810.csv_pulse_width[i] if i < len(self.wl_810.csv_pulse_width) else "",
                        self.wl_810.csv_ppg_hrv[i] if i < len(self.wl_810.csv_ppg_hrv) else "")
                w670 = (self.wl_670.csv_ppg_hr[i] if i < len(self.wl_670.csv_ppg_hr) else "",
                        self.wl_670.csv_ppg_rr_int[i] if i < len(self.wl_670.csv_ppg_rr_int) else "",
                        self.wl_670.csv_pulse_st[i] if i < len(self.wl_670.csv_pulse_st) else "",
                        self.wl_670.csv_pulse_midt[i] if i < len(self.wl_670.csv_pulse_midt) else "",
                        self.wl_670.csv_pulse_endt[i] if i < len(self.wl_670.csv_pulse_endt) else "",
                        self.wl_670.csv_pulse_height[i] if i < len(self.wl_670.csv_pulse_height) else "",
                        self.wl_670.csv_pulse_width[i] if i < len(self.wl_670.csv_pulse_width) else "",
                        self.wl_670.csv_ppg_hrv[i] if i < len(self.wl_670.csv_ppg_hrv) else "")

                csv_writer.writerow([ts_ecg, ecg, ts_ppg, p950, p810, p670, rrint_ecg, rp_amp_ecg, bl_amp_ecg,
                                    hr_ecg, hrv_ecg, *w950, *w810, *w670])
        print("Wrote data to file -> ", csv_filename)

    def setup_plots(self):
        pg.setConfigOption('background', '#0d0d0d')
        pg.setConfigOption('foreground', '#d0d0d0')
        pg.setConfigOptions(antialias=True) 

        self.graphics_layout = pg.GraphicsLayoutWidget()
        self.layout.addWidget(self.graphics_layout)

        # Plot 1: ECG (Yellow)
        self.p_ecg = self.graphics_layout.addPlot(row=0, col=0, title="ECG Lead I")
        self.p_ecg.setLabel('left', 'ADC', units='raw')
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen('#FFD700', width=1.5)) # Gold
        self.p_ecg.showGrid(x=True, y=True, alpha=0.2)

        self.p_950 = self.graphics_layout.addPlot(row=1, col=0, title="PPG WL1 (950nm)")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen("#066DCD", width=1.5)) # Blue

        self.p_810 = self.graphics_layout.addPlot(row=3, col=0, title="PPG WL2 (810nm)")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen('#00FF7F', width=1.5)) #  Green

        self.p_670 = self.graphics_layout.addPlot(row=4, col=0, title="PPG WL3 (670nm)")
        self.curve_670 = self.p_670.plot(pen=pg.mkPen("#E2120B", width=1.5))

        self.p_ecg.enableAutoRange(axis='y')
        self.p_950.enableAutoRange(axis='y')
        self.p_810.enableAutoRange(axis='y')
        self.p_670.enableAutoRange(axis='y')

    @pyqtSlot(dict)
    def update_data_slot(self, packet):
        self.ptr += 1
        p_topic = packet.get("topic")
        if p_topic != Topics.ECG_FEAT:
            # set csv buffers to empty string for non-feature packets (ensures alignment in CSV)
            # so that timestamps align
            self.csv_buf_rrint.append("")
            self.csv_buf_rpeak.append("")
            self.csv_buf_bl.append("")
            self.csv_buf_hr.append("")
            self.csv_buf_hrv.append("")

        if p_topic != Topics.PPG_FEAT:
            for wl in (self.wl_950, self.wl_810, self.wl_670):
                wl.csv_ppg_hr.append("")
                wl.csv_ppg_rr_int.append("")
                wl.csv_pulse_st.append("")
                wl.csv_pulse_midt.append("")
                wl.csv_pulse_endt.append("")
                wl.csv_pulse_height.append("")
                wl.csv_pulse_width.append("")
                wl.csv_ppg_hrv.append("")

        match p_topic:

            case Topics.ECG_WF:
                # Roll ECG buffer
                self.buffer_ecg[:-1] = self.buffer_ecg[1:]
                # Insert new val
                self.buffer_ecg[-1] = packet.get('ECG', 0)
                self.csv_buf_ecg.append(self.buffer_ecg[-1])
                self.timestamp_ecg.append(packet.get('ECG timestamp (ms)', 0))
                # Update plot
                self.curve_ecg.setData(self.buffer_ecg)
            
            case Topics.ECG_FEAT:
                # This is an ECG feature packet, handle accordingly (display for view on UI)
                self.rr_interval_ms = packet.get("rr_interval_ms", None) # set no default value
                self.r_peak_amplitude = packet.get("r_peak_amplitude", None)
                self.baseline_amplitude = packet.get("baseline_amplitude", None)
                self.heart_rate = packet.get("heart_rate", None)
                self.hrv_ms = packet.get("hrv_ms", None)
                self.csv_buf_rrint.append(self.rr_interval_ms)
                self.csv_buf_rpeak.append(self.r_peak_amplitude)
                self.csv_buf_bl.append(self.baseline_amplitude)
                self.csv_buf_hr.append(self.heart_rate)
                self.csv_buf_hrv.append(self.hrv_ms)
                print(f"Received feature packet: RR Interval (ms): {self.rr_interval_ms}, R Peak Amplitude: {self.r_peak_amplitude}, "
                    + f"Baseline Amplitude: {self.baseline_amplitude}, Heart Rate: {self.heart_rate}, HRV (ms): {self.hrv_ms}")
            
            case Topics.PPG_WF:
                self.wl_950.plot_buffer[:-1] = self.wl_950.plot_buffer[1:]
                self.wl_810.plot_buffer[:-1] = self.wl_810.plot_buffer[1:]
                self.wl_670.plot_buffer[:-1] = self.wl_670.plot_buffer[1:]

                self.wl_950.plot_buffer[-1] = packet.get('950nm', 0)
                self.wl_810.plot_buffer[-1] = packet.get('810nm', 0)
                self.wl_670.plot_buffer[-1] = packet.get('670nm', 0)
                self.wl_950.csv_buf.append(self.wl_950.plot_buffer[-1])
                self.wl_810.csv_buf.append(self.wl_810.plot_buffer[-1])
                self.wl_670.csv_buf.append(self.wl_670.plot_buffer[-1])
                self.timestamp_ppg.append(packet.get('PPG timestamp (ms)', 0))
            
            case Topics.PPG_FEAT:
                # Support per-wavelength keys ("950nm_ppg_hr", etc.) or flat keys (-> 950nm, backward compat)
                wl_map = {"950nm": self.wl_950, "810nm": self.wl_810, "670nm": self.wl_670}
                flat_keys = ("ppg_hr", "ppg_rr_int", "pulse_st", "pulse_midt", "pulse_endt", "pulse_height", "pulse_width", "ppg_hrv")
                wl_attrs = ("csv_ppg_hr", "csv_ppg_rr_int", "csv_pulse_st", "csv_pulse_midt", "csv_pulse_endt", "csv_pulse_height", "csv_pulse_width", "csv_ppg_hrv")
                for nm, wl in wl_map.items():
                    for flat_key, attr in zip(flat_keys, wl_attrs):
                        val = packet.get(f"{nm}_{flat_key}") or (packet.get(flat_key) if nm == "950nm" else None)
                        getattr(wl, attr).append(val)

        self.curve_950.setData(self.wl_950.plot_buffer)
        self.curve_810.setData(self.wl_810.plot_buffer)
        self.curve_670.setData(self.wl_670.plot_buffer)

        if self.ptr % 100 == 0:
            self.status_label.setText(f"Streaming Active | Samples Processed: {self.ptr}")

class MqttThread(QThread): # QThread derived class
    data_signal = pyqtSignal(dict) # Used for communication between threads (Declared at class level)
    def __init__(self):
        super().__init__()
        self.broker = "10.86.24.213"
        self.port = 1883

        # MQTT definitions
        self.client = mqtt.Client() # Create mqtt client
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

    def run(self): # Thread entrance when start() is called
        # Connect MQTT
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_forever() # starts MQTT keep alive loop

    def on_connect(self, client, userdata, flags, rc):
        # Once connected, call subscribe to topic for debugging
        print(f"Connected with result code {rc}")
        self.client.subscribe(Topics.PPG_WF)
        self.client.subscribe(Topics.ECG_WF)
        self.client.subscribe(Topics.PPG_FEAT)
        self.client.subscribe(Topics.ECG_FEAT)
        print(f"Subscribed to topic: {Topics.PPG_WF}")
        print(f"Subscribed to topic: {Topics.ECG_WF}")
        print(f"Subscribed to topic: {Topics.PPG_FEAT}")
        print(f"Subscribed to topic: {Topics.ECG_FEAT}")

    def on_message(self, client, userdata, message):
        payload = message.payload.decode('utf-8')
        data = json.loads(payload)
        data["topic"] = message.topic
        self.data_signal.emit(data)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = DebugWindow()
    window.show()
    mqtt_thread = MqttThread()
    mqtt_thread.data_signal.connect(window.update_data_slot) # Connect to UI's slot function
    mqtt_thread.start() # Start thread

    sys.exit(app.exec_())
