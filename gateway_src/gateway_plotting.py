"""
Production Waveform Overlay Viewer for SEAM-BP.
Receives seam_waveforms data via on_data_received (connected from external MQTT thread).
Appends each packet to buffers and plots the last 5 seconds.
In debug mode, accumulates all data and writes CSV on close for ML learning.
"""
import csv
from datetime import datetime

import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot
from PyQt5.QtGui import QCloseEvent

# Each SeamWaveformPacket = 1s: 250 ECG @ 250Hz, 100 PPG @ 100Hz per wavelength
ECG_SAMPLES_PER_PACKET = 250
PPG_SAMPLES_PER_PACKET = 100
SECONDS_TO_DISPLAY = 5
ECG_WINDOW = ECG_SAMPLES_PER_PACKET * SECONDS_TO_DISPLAY   # 1250
PPG_WINDOW = PPG_SAMPLES_PER_PACKET * SECONDS_TO_DISPLAY   # 500


class GatewayPlottingWindow(QMainWindow):
    """Rolling waveform viewer: appends each seam_waveforms packet to buffers."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("SEAM-BP Overlay Plotter")
        self.resize(1200, 800)
        self.setStyleSheet("background-color: #0d0d0d;")

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(2)

        self.status_label = QLabel("Waiting for seam_waveforms...")
        self.status_label.setStyleSheet("color: #666; font: bold 12px; padding: 2px 0;")
        layout.addWidget(self.status_label)

        # Rolling buffers: append new data, trim to window size
        self.buf_ecg = np.zeros(ECG_WINDOW, dtype=np.float64)
        self.buf_950 = np.zeros(PPG_WINDOW, dtype=np.float64)
        self.buf_810 = np.zeros(PPG_WINDOW, dtype=np.float64)
        self.buf_670 = np.zeros(PPG_WINDOW, dtype=np.float64)
        self.ecg_len = 0
        self.ppg_len = 0
        self.packet_count = 0

        # Accumulate all packets for CSV export on close (ML learning)
        self._csv_ecg: list[list[float]] = []
        self._csv_950: list[list[float]] = []
        self._csv_810: list[list[float]] = []
        self._csv_670: list[list[float]] = []
        self._csv_timestamp_ms: list[int] = []  # packet-level timestamp for alignment
        self._csv_features: list[dict] = []  # feature packets for alignment with waveforms

        self._setup_plots(layout)

    def _setup_plots(self, layout: QVBoxLayout):
        pg.setConfigOption("background", "#0d0d0d")
        pg.setConfigOption("foreground", "#d0d0d0")
        pg.setConfigOptions(antialias=True)

        gfx = pg.GraphicsLayoutWidget()
        layout.addWidget(gfx)

        self.p_ecg = gfx.addPlot(row=0, col=0, title="ECG Lead I")
        self.p_ecg.setLabel("left", "ADC", units="raw")
        self.p_ecg.setLabel("bottom", "samples")
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen("#FFD700", width=1.5))
        self.p_ecg.showGrid(x=True, y=True, alpha=0.2)

        self.p_950 = gfx.addPlot(row=1, col=0, title="PPG WL1 (950nm)")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen("#066DCD", width=1.5))
        self.p_950.showGrid(x=True, y=True, alpha=0.2)

        self.p_810 = gfx.addPlot(row=2, col=0, title="PPG WL2 (810nm)")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen("#00FF7F", width=1.5))
        self.p_810.showGrid(x=True, y=True, alpha=0.2)

        self.p_670 = gfx.addPlot(row=3, col=0, title="PPG WL3 (670nm)")
        self.curve_670 = self.p_670.plot(pen=pg.mkPen("#E2120B", width=1.5))
        self.p_670.showGrid(x=True, y=True, alpha=0.2)

    def _append_ecg(self, arr: np.ndarray):
        n = len(arr)
        if n == 0:
            return
        self.buf_ecg = np.roll(self.buf_ecg, -n)
        self.buf_ecg[-n:] = np.asarray(arr, dtype=np.float64)
        self.ecg_len = min(self.ecg_len + n, ECG_WINDOW)

    def _append_ppg(self, arr_950, arr_810, arr_670):
        n = min(len(arr_950), len(arr_810), len(arr_670))
        if n == 0:
            return
        self.buf_950 = np.roll(self.buf_950, -n)
        self.buf_810 = np.roll(self.buf_810, -n)
        self.buf_670 = np.roll(self.buf_670, -n)
        self.buf_950[-n:] = np.asarray(arr_950[:n], dtype=np.float64)
        self.buf_810[-n:] = np.asarray(arr_810[:n], dtype=np.float64)
        self.buf_670[-n:] = np.asarray(arr_670[:n], dtype=np.float64)
        self.ppg_len = min(self.ppg_len + n, PPG_WINDOW)

    @pyqtSlot(dict)
    def on_data_received(self, packet: dict):
        """Slot: receives dict from SeamWaveformPacket or SeamFeaturePacket."""
        if "ecgTransmitBuffer" in packet or "ecg_transmit_buffer" in packet:
            self._on_waveform(packet)
        elif "ecgFeaturePacket" in packet or "ecg_feature_packet" in packet:
            self._csv_features.append(dict(packet))

    def _on_waveform(self, packet: dict):
        """Handle waveform packet."""
        self.packet_count += 1
        ecg = packet.get("ecgTransmitBuffer") or packet.get("ecg_transmit_buffer", [])
        p950 = packet.get("ppgTransmitBuffer950") or packet.get("ppg_transmit_buffer_950", [])
        p810 = packet.get("ppgTransmitBuffer810") or packet.get("ppg_transmit_buffer_810", [])
        p670 = packet.get("ppgTransmitBuffer670") or packet.get("ppg_transmit_buffer_670", [])

        ts = packet.get("timestampMs") or packet.get("timestamp_ms")
        if ts is not None:
            ts = int(ts)

        if ecg:
            ecg = np.flip(ecg)  # Since using 0 index as newest on controller
            self._append_ecg(ecg)
            self._csv_ecg.append(ecg.tolist())
            if ts is not None:
                self._csv_timestamp_ms.append(ts)
        if p950 and p810 and p670:
            p950 = np.flip(p950)
            p810 = np.flip(p810)
            p670 = np.flip(p670)
            self._append_ppg(p950, p810, p670)
            self._csv_950.append(p950.tolist())
            self._csv_810.append(p810.tolist())
            self._csv_670.append(p670.tolist())
            if ts is not None and len(self._csv_timestamp_ms) < len(self._csv_ecg):
                self._csv_timestamp_ms.append(ts)

        # Plot
        self.curve_ecg.setData(self.buf_ecg)
        self.curve_950.setData(self.buf_950)
        self.curve_810.setData(self.buf_810)
        self.curve_670.setData(self.buf_670)

        self.status_label.setText(f"Packets: {self.packet_count} | ECG: {self.ecg_len} samp | PPG: {self.ppg_len} samp")

    def closeEvent(self, event: QCloseEvent):
        """On close (debug mode): write accumulated waveform data to CSV for ML learning."""
        self._write_ml_csv()
        super().closeEvent(event)

    def _write_ml_csv(self):
        """Write accumulated ECG/PPG data to timestamped CSV. Uses packet timestamp_ms + sample offset."""
        n_ecg = len(self._csv_ecg)
        n_ppg = min(len(self._csv_950), len(self._csv_810), len(self._csv_670))
        n_ts = len(self._csv_timestamp_ms)
        n_packets = min(n_ecg, n_ppg) if (n_ecg and n_ppg) else max(n_ecg, n_ppg)
        if n_packets == 0 and not self._csv_features:
            return

        fname = datetime.now().strftime("%m-%d_%H-%M") + "_seambp_debug_data.csv"
        print(f"Writing ML data to {fname} ({n_packets} waveform packets, {len(self._csv_features)} feature packets)")

        with open(fname, "w", newline="") as f:
            w = csv.writer(f, delimiter=",")

            if n_packets > 0:
                w.writerow(["ecg_timestamp_ms", "ppg_timestamp_ms", "ecg", "ppg_950", "ppg_810", "ppg_670"])
            for p in range(n_packets):
                ts = self._csv_timestamp_ms[p] if p < n_ts else (p * 1000)
                ecg = self._csv_ecg[p] if p < n_ecg else []
                p950 = self._csv_950[p] if p < n_ppg else []
                p810 = self._csv_810[p] if p < n_ppg else []
                p670 = self._csv_670[p] if p < n_ppg else []
                n = max(len(ecg), len(p950), len(p810), len(p670), 1)
                for i in range(n):
                    ecg_ts = ts + (i * 4) if i < len(ecg) else ""
                    ppg_ts = ts + (i * 10) if i < len(p950) else ""
                    w.writerow([
                        ecg_ts,
                        ppg_ts,
                        ecg[i] if i < len(ecg) else "",
                        p950[i] if i < len(p950) else "",
                        p810[i] if i < len(p810) else "",
                        p670[i] if i < len(p670) else "",
                    ])

            # Features section (align with waveforms via timestamp_ms later)
            if self._csv_features:
                w.writerow([])
                w.writerow(["--- FEATURES ---"])
                w.writerow([
                    "timestamp_ms",
                    "rr_interval_ms", "r_peak_amplitude", "ecg_baseline_amplitude",
                    "pulse_height_950", "pulse_width_950", "pat_950", "ptt_950", "dn_time_950", "baseline_950",
                    "pulse_height_810", "pulse_width_810", "pat_810", "ptt_810", "dn_time_810", "baseline_810",
                    "pulse_height_670", "pulse_width_670", "pat_670", "ptt_670", "dn_time_670", "baseline_670",
                ])
                for feat in self._csv_features:
                    ecg_f = feat.get("ecgFeaturePacket") or feat.get("ecg_feature_packet") or {}
                    ppg950 = feat.get("ppgFeaturePacket950") or feat.get("ppg_feature_packet_950") or {}
                    ppg810 = feat.get("ppgFeaturePacket810") or feat.get("ppg_feature_packet_810") or {}
                    ppg670 = feat.get("ppgFeaturePacket670") or feat.get("ppg_feature_packet_670") or {}
                    ts_f = feat.get("timestampMs") or feat.get("timestamp_ms") or ""
                    w.writerow([
                        ts_f,
                        ecg_f.get("rrIntervalMs", ecg_f.get("rr_interval_ms", "")),
                        ecg_f.get("rPeakAmplitude", ecg_f.get("r_peak_amplitude", "")),
                        ecg_f.get("baselineAmplitude", ecg_f.get("baseline_amplitude", "")),
                        ppg950.get("pulseHeight", ppg950.get("pulse_height", "")),
                        ppg950.get("pulseWidthMs", ppg950.get("pulse_width_ms", "")),
                        ppg950.get("pat", ""), ppg950.get("ptt", ""), ppg950.get("dnTime", ppg950.get("dn_time", "")), ppg950.get("baselineAmplitude", ppg950.get("baseline_amplitude", "")),
                        ppg810.get("pulseHeight", ppg810.get("pulse_height", "")),
                        ppg810.get("pulseWidthMs", ppg810.get("pulse_width_ms", "")),
                        ppg810.get("pat", ""), ppg810.get("ptt", ""), ppg810.get("dnTime", ppg810.get("dn_time", "")), ppg810.get("baselineAmplitude", ppg810.get("baseline_amplitude", "")),
                        ppg670.get("pulseHeight", ppg670.get("pulse_height", "")),
                        ppg670.get("pulseWidthMs", ppg670.get("pulse_width_ms", "")),
                        ppg670.get("pat", ""), ppg670.get("ptt", ""), ppg670.get("dnTime", ppg670.get("dn_time", "")), ppg670.get("baselineAmplitude", ppg670.get("baseline_amplitude", "")),
                    ])

        print(f"Wrote {fname} ({n_packets} waveform packets, {len(self._csv_features)} feature packets)")
