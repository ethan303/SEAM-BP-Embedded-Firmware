"""
Production Waveform Overlay Viewer for SEAM-BP.
Receives seam_waveforms data via on_data_received (connected from external MQTT thread).
Appends each packet to buffers and plots the last 5 seconds.
"""
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot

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
        """Slot: receives dict from SeamWaveformPacket (ecg_transmit_buffer, ppg_transmit_buffer_*)."""
        self.packet_count += 1

        ecg = packet.get("ecgTransmitBuffer") or packet.get("ecg_transmit_buffer", [])
        p950 = packet.get("ppgTransmitBuffer950") or packet.get("ppg_transmit_buffer_950", [])
        p810 = packet.get("ppgTransmitBuffer810") or packet.get("ppg_transmit_buffer_810", [])
        p670 = packet.get("ppgTransmitBuffer670") or packet.get("ppg_transmit_buffer_670", [])

        
        if ecg:
            ecg = np.flip(ecg) # Since using 0 index as newest on controller
            self._append_ecg(ecg)
        if p950 and p810 and p670:        
            p950 = np.flip(p950)
            p810 = np.flip(p810)
            p670 = np.flip(p670)
            self._append_ppg(p950, p810, p670)

        # Plot
        self.curve_ecg.setData(self.buf_ecg)
        self.curve_950.setData(self.buf_950)
        self.curve_810.setData(self.buf_810)
        self.curve_670.setData(self.buf_670)

        self.status_label.setText(f"Packets: {self.packet_count} | ECG: {self.ecg_len} samp | PPG: {self.ppg_len} samp")
