import sys
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot, QThread, pyqtSignal
import paho.mqtt.client as mqtt
import json
import csv
from datetime import datetime
from dataclasses import dataclass, field

# Configuration: ECG @ 200 Hz, PPG @ 100 Hz
ECG_WINDOW_SIZE = 1000   # ECG samples on screen (~5 s at 200 Hz)
PPG_WINDOW_SIZE = 400   # PPG samples on screen (~4 s at 100 Hz)

# MQTT Topics
class Topics:
    ECG_WF = "seambp/uah/debug_ecg"
    ECG_FEAT = "seambp/uah/ecg_features"
    PPG_WF = "seambp/uah/debug_ppg"
    PPG_FEAT = "seambp/uah/ppg_features"

@dataclass
class WavelengthData:
    plot_buffer: np.ndarray = field(default_factory=lambda: np.zeros(PPG_WINDOW_SIZE))
    csv_buf: list = field(default_factory=list)
    csv_ppg_hr: list = field(default_factory=list)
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

        self.central_widget = QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QVBoxLayout(self.central_widget)

        self.status_label = QLabel("Waiting for MQTT stream...")
        self.status_label.setStyleSheet("font-size: 14px; color: #888; font-weight: bold;")
        self.layout.addWidget(self.status_label)

        self.ptr = 0
        self.buffer_ecg = np.zeros(ECG_WINDOW_SIZE)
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

        # PPG Feature Variables (three sets, one for each wavelength)
        self.csv_ppg_hr_950 = []
        self.csv_ppg_rr_int_950 = []
        self.csv_pulse_st_950 = []
        self.csv_pulse_midt_950 = []
        self.csv_pulse_endt_950 = []
        self.csv_pulse_height_950 = []
        self.csv_pulse_width_950 = []
        self.csv_ppg_hrv_950 = []
        self.csv_ppg_hr_810 = []
        self.csv_ppg_rr_int_810 = []
        self.csv_pulse_st_810 = []
        self.csv_pulse_midt_810 = []
        self.csv_pulse_endt_810 = []
        self.csv_pulse_height_810 = []
        self.csv_pulse_width_810 = []
        self.csv_ppg_hrv_810 = []
        self.csv_ppg_hr_670 = []
        self.csv_ppg_rr_int_670 = []
        self.csv_pulse_st_670 = []
        self.csv_pulse_midt_670 = []
        self.csv_pulse_endt_670 = []
        self.csv_pulse_height_670 = []
        self.csv_pulse_width_670 = []
        self.csv_ppg_hrv_670 = []
        self.csv_ptt = []  # Pulse Transit Time (950nm-based)
        self.csv_pat = []  # Pulse Arrival Time (950nm-based)
        self.feat_num_950 = 0
        self.feat_num_810 = 0
        self.feat_num_670 = 0
        self.setup_plots()

    def closeEvent(self, event):
        # Will be called either when the application window is closed
        current_date = datetime.now().strftime("%m-%d_%H-%M")
        csv_filename = str(current_date) + "_seambp_debug_data.csv"
        print("Writing debug data to file " + csv_filename)
        with open(csv_filename, 'w', newline='') as csvfile:
            csv_writer = csv.writer(csvfile, delimiter=',')
            csv_writer.writerow(["ECG Timestamp (ms)", "ECG", "PPG Timestamp (ms)", "950nm", "810nm", "670nm",
                                "RR Interval (ms)", "R Peak Amplitude", "Baseline Amplitude", "Heart Rate (BPM)", "HRV (ms)", "PTT (950nm)", "PAT (950nm)",
                                "PPG HR 950nm", "PPG RR Int 950nm", "Pulse Start 950nm", "Pulse Mid 950nm", "Pulse End 950nm", "Pulse Height 950nm", "Pulse Width 950nm", "PPG HRV 950nm",
                                "PPG HR 810nm", "PPG RR Int 810nm", "Pulse Start 810nm", "Pulse Mid 810nm", "Pulse End 810nm", "Pulse Height 810nm", "Pulse Width 810nm", "PPG HRV 810nm",
                                "PPG HR 670nm", "PPG RR Int 670nm", "Pulse Start 670nm", "Pulse Mid 670nm", "Pulse End 670nm", "Pulse Height 670nm", "Pulse Width 670nm", "PPG HRV 670nm"])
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
                ptt = self.csv_ptt[i] if i < len(self.csv_ptt) else ""
                pat = self.csv_pat[i] if i < len(self.csv_pat) else ""
                ppg_hr_950 = self.csv_ppg_hr_950[i] if i < len(self.csv_ppg_hr_950) else ""
                ppg_rr_int_950 = self.csv_ppg_rr_int_950[i] if i < len(self.csv_ppg_rr_int_950) else ""
                pulse_st_950 = self.csv_pulse_st_950[i] if i < len(self.csv_pulse_st_950) else ""
                pulse_midt_950 = self.csv_pulse_midt_950[i] if i < len(self.csv_pulse_midt_950) else ""
                pulse_endt_950 = self.csv_pulse_endt_950[i] if i < len(self.csv_pulse_endt_950) else ""
                pulse_height_950 = self.csv_pulse_height_950[i] if i < len(self.csv_pulse_height_950) else ""
                pulse_width_950 = self.csv_pulse_width_950[i] if i < len(self.csv_pulse_width_950) else ""
                ppg_hrv_950 = self.csv_ppg_hrv_950[i] if i < len(self.csv_ppg_hrv_950) else ""
                ppg_hr_810 = self.csv_ppg_hr_810[i] if i < len(self.csv_ppg_hr_810) else ""
                ppg_rr_int_810 = self.csv_ppg_rr_int_810[i] if i < len(self.csv_ppg_rr_int_810) else ""
                pulse_st_810 = self.csv_pulse_st_810[i] if i < len(self.csv_pulse_st_810) else ""
                pulse_midt_810 = self.csv_pulse_midt_810[i] if i < len(self.csv_pulse_midt_810) else ""
                pulse_endt_810 = self.csv_pulse_endt_810[i] if i < len(self.csv_pulse_endt_810) else ""
                pulse_height_810 = self.csv_pulse_height_810[i] if i < len(self.csv_pulse_height_810) else ""
                pulse_width_810 = self.csv_pulse_width_810[i] if i < len(self.csv_pulse_width_810) else ""
                ppg_hrv_810 = self.csv_ppg_hrv_810[i] if i < len(self.csv_ppg_hrv_810) else ""
                ppg_hr_670 = self.csv_ppg_hr_670[i] if i < len(self.csv_ppg_hr_670) else ""
                ppg_rr_int_670 = self.csv_ppg_rr_int_670[i] if i < len(self.csv_ppg_rr_int_670) else ""
                pulse_st_670 = self.csv_pulse_st_670[i] if i < len(self.csv_pulse_st_670) else ""
                pulse_midt_670 = self.csv_pulse_midt_670[i] if i < len(self.csv_pulse_midt_670) else ""
                pulse_endt_670 = self.csv_pulse_endt_670[i] if i < len(self.csv_pulse_endt_670) else ""
                pulse_height_670 = self.csv_pulse_height_670[i] if i < len(self.csv_pulse_height_670) else ""
                pulse_width_670 = self.csv_pulse_width_670[i] if i < len(self.csv_pulse_width_670) else ""
                ppg_hrv_670 = self.csv_ppg_hrv_670[i] if i < len(self.csv_ppg_hrv_670) else ""

                csv_writer.writerow([ts_ecg, ecg, ts_ppg, p950, p810, p670, rrint_ecg, rp_amp_ecg, bl_amp_ecg,
                                    hr_ecg, hrv_ecg, ptt, pat, ppg_hr_950, ppg_rr_int_950, pulse_st_950, pulse_midt_950, pulse_endt_950,
                                    pulse_height_950, pulse_width_950, ppg_hrv_950, ppg_hr_810, ppg_rr_int_810, pulse_st_810, pulse_midt_810, pulse_endt_810,
                                    pulse_height_810, pulse_width_810, ppg_hrv_810, ppg_hr_670, ppg_rr_int_670, pulse_st_670, pulse_midt_670, pulse_endt_670,
                                    pulse_height_670, pulse_width_670, ppg_hrv_670])
        print("Wrote data to file -> ", csv_filename)

    def setup_plots(self):
        pg.setConfigOption('background', '#0d0d0d')
        pg.setConfigOption('foreground', '#d0d0d0')
        pg.setConfigOptions(antialias=True)

        self.graphics_layout = pg.GraphicsLayoutWidget()
        self.layout.addWidget(self.graphics_layout)

        self.p_ecg = self.graphics_layout.addPlot(row=0, col=0, title="ECG Lead I")
        self.p_ecg.setLabel('left', 'ADC', units='raw')
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen('#FFD700', width=1.5))
        self.p_ecg.showGrid(x=True, y=True, alpha=0.2)

        self.p_950 = self.graphics_layout.addPlot(row=1, col=0, title="PPG WL1 (950nm)")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen("#066DCD", width=1.5))

        self.p_810 = self.graphics_layout.addPlot(row=2, col=0, title="PPG WL2 (810nm)")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen('#00FF7F', width=1.5))

        self.p_670 = self.graphics_layout.addPlot(row=3, col=0, title="PPG WL3 (670nm)")
        self.curve_670 = self.p_670.plot(pen=pg.mkPen("#E2120B", width=1.5))

    @pyqtSlot(dict)
    def update_data_slot(self, packet):
        self.ptr += 1
        p_topic = packet.get("topic")
        if p_topic != Topics.ECG_FEAT:
            self.csv_buf_rrint.append("")
            self.csv_buf_rpeak.append("")
            self.csv_buf_bl.append("")
            self.csv_buf_hr.append("")
            self.csv_buf_hrv.append("")

        if p_topic != Topics.PPG_FEAT:
            self.csv_ptt.append("")
            self.csv_pat.append("")
            self.csv_ppg_hr_950.append("")
            self.csv_ppg_rr_int_950.append("")
            self.csv_pulse_st_950.append("")
            self.csv_pulse_midt_950.append("")
            self.csv_pulse_endt_950.append("")
            self.csv_pulse_height_950.append("")
            self.csv_pulse_width_950.append("")
            self.csv_ppg_hrv_950.append("")
            self.csv_ppg_hr_810.append("")
            self.csv_ppg_rr_int_810.append("")
            self.csv_pulse_st_810.append("")
            self.csv_pulse_midt_810.append("")
            self.csv_pulse_endt_810.append("")
            self.csv_pulse_height_810.append("")
            self.csv_pulse_width_810.append("")
            self.csv_ppg_hrv_810.append("")
            self.csv_ppg_hr_670.append("")
            self.csv_ppg_rr_int_670.append("")
            self.csv_pulse_st_670.append("")
            self.csv_pulse_midt_670.append("")
            self.csv_pulse_endt_670.append("")
            self.csv_pulse_height_670.append("")
            self.csv_pulse_width_670.append("")
            self.csv_ppg_hrv_670.append("")

        match p_topic:
            case Topics.ECG_WF:
                self.buffer_ecg[:-1] = self.buffer_ecg[1:]
                self.buffer_ecg[-1] = packet.get('ECG', 0)
                self.csv_buf_ecg.append(self.buffer_ecg[-1])
                self.timestamp_ecg.append(packet.get('ECG timestamp (ms)', 0))
                self.curve_ecg.setData(self.buffer_ecg)

            case Topics.ECG_FEAT:
                self.rr_interval_ms = packet.get("rr_interval_ms", None)
                self.r_peak_amplitude = packet.get("r_peak_amplitude", None)
                self.baseline_amplitude = packet.get("baseline_amplitude", None)
                self.heart_rate = packet.get("heart_rate", None)
                self.hrv_ms = packet.get("hrv_ms", None)
                print(f"ECG feature received: RR={self.rr_interval_ms}ms HR={self.heart_rate}bpm HRV={self.hrv_ms}ms R_peak={self.r_peak_amplitude} baseline={self.baseline_amplitude}")
                self.csv_buf_rrint.append(self.rr_interval_ms)
                self.csv_buf_rpeak.append(self.r_peak_amplitude)
                self.csv_buf_bl.append(self.baseline_amplitude)
                self.csv_buf_hr.append(self.heart_rate)
                self.csv_buf_hrv.append(self.hrv_ms)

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
                wl = packet.get("wavelength", "?")
                ptt = packet.get("PTT")
                pat = packet.get("PAT")
                self.csv_ptt.append(ptt if ptt is not None else "")
                self.csv_pat.append(pat if pat is not None else "")
                if packet.get("wavelength") == "950nm":
                    self.feat_num_950 += 1
                    print(f"PPG feature received #{self.feat_num_950}({wl}): hr={packet.get(f'{wl}_ppg_hr')} rr_int={packet.get(f'{wl}_ppg_rr_int')} pulse_height={packet.get(f'{wl}_pulse_height')} PTT={ptt} ms PAT={pat} ms")
                    self.csv_ppg_hr_950.append(packet.get("950nm_ppg_hr"))
                    self.csv_ppg_rr_int_950.append(packet.get("950nm_ppg_rr_int"))
                    self.csv_pulse_st_950.append(packet.get("950nm_pulse_st"))
                    self.csv_pulse_midt_950.append(packet.get("950nm_pulse_midt"))
                    self.csv_pulse_endt_950.append(packet.get("950nm_pulse_endt"))
                    self.csv_pulse_height_950.append(packet.get("950nm_pulse_height"))
                    self.csv_pulse_width_950.append(packet.get("950nm_pulse_width"))
                    self.csv_ppg_hrv_950.append(packet.get("950nm_ppg_hrv"))
                elif packet.get("wavelength") == "810nm":
                    self.feat_num_810 += 1
                    print(f"PPG feature received #{self.feat_num_810}({wl}): hr={packet.get(f'{wl}_ppg_hr')} rr_int={packet.get(f'{wl}_ppg_rr_int')} pulse_height={packet.get(f'{wl}_pulse_height')}")
                    self.csv_ppg_hr_810.append(packet.get("810nm_ppg_hr"))
                    self.csv_ppg_rr_int_810.append(packet.get("810nm_ppg_rr_int"))
                    self.csv_pulse_st_810.append(packet.get("810nm_pulse_st"))
                    self.csv_pulse_midt_810.append(packet.get("810nm_pulse_midt"))
                    self.csv_pulse_endt_810.append(packet.get("810nm_pulse_endt"))
                    self.csv_pulse_height_810.append(packet.get("810nm_pulse_height"))
                    self.csv_pulse_width_810.append(packet.get("810nm_pulse_width"))
                    self.csv_ppg_hrv_810.append(packet.get("810nm_ppg_hrv"))
                elif packet.get("wavelength") == "670nm":
                    self.feat_num_670 += 1
                    print(f"PPG feature received #{self.feat_num_670}({wl}): hr={packet.get(f'{wl}_ppg_hr')} rr_int={packet.get(f'{wl}_ppg_rr_int')} pulse_height={packet.get(f'{wl}_pulse_height')}")
                    self.csv_ppg_hr_670.append(packet.get("670nm_ppg_hr"))
                    self.csv_ppg_rr_int_670.append(packet.get("670nm_ppg_rr_int"))
                    self.csv_pulse_st_670.append(packet.get("670nm_pulse_st"))
                    self.csv_pulse_midt_670.append(packet.get("670nm_pulse_midt"))
                    self.csv_pulse_endt_670.append(packet.get("670nm_pulse_endt"))
                    self.csv_pulse_height_670.append(packet.get("670nm_pulse_height"))
                    self.csv_pulse_width_670.append(packet.get("670nm_pulse_width"))
                    self.csv_ppg_hrv_670.append(packet.get("670nm_ppg_hrv"))

        self.curve_950.setData(self.wl_950.plot_buffer)
        self.curve_810.setData(self.wl_810.plot_buffer)
        self.curve_670.setData(self.wl_670.plot_buffer)
     
        if self.ptr % 100 == 0:
            self.status_label.setText(f"Streaming Active | Samples Processed: {self.ptr}")


class MqttThread(QThread):
    data_signal = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.broker = "192.168.30.122"
        self.port = 1883
        self.client = mqtt.Client()
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

    def run(self):
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_forever()

    def on_connect(self, client, userdata, flags, rc):
        print(f"Connected with result code {rc}")
        self.client.subscribe(Topics.PPG_WF)
        self.client.subscribe(Topics.ECG_WF)
        self.client.subscribe(Topics.PPG_FEAT)
        self.client.subscribe(Topics.ECG_FEAT)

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
    mqtt_thread.data_signal.connect(window.update_data_slot)
    mqtt_thread.start()
    sys.exit(app.exec_())
