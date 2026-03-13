import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot, pyqtSignal, QThread
import sys
import asyncio
import aiomqtt
import json

from gateway_config import (
    BROKER, PORT, WINDOW_SIZE,
    TOPIC_ECG_WF, TOPIC_PPG_WF,
    TOPIC_ECG_FEATURES, TOPIC_PPG_FEATURES,
)


class GatewayWindow(QMainWindow):
    """Minimal real-time waveform viewer for SEAM-BP debugging."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("SEAM-BP Debug Viewer")
        self.resize(1100, 750)
        self.setStyleSheet("background-color: #0d0d0d;")

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(2)

        self.status_label = QLabel("Waiting for MQTT data...")
        self.status_label.setStyleSheet(
            "color: #666; font: bold 12px; padding: 2px 0;"
        )
        layout.addWidget(self.status_label)

        self.ptr = 0
        self.buffer_ecg = np.zeros(WINDOW_SIZE)
        self.buffer_950 = np.zeros(WINDOW_SIZE)
        self.buffer_810 = np.zeros(WINDOW_SIZE)
        self.buffer_670 = np.zeros(WINDOW_SIZE)

        self._setup_plots(layout)

    def _setup_plots(self, layout: QVBoxLayout):
        pg.setConfigOption("background", "#0d0d0d")
        pg.setConfigOption("foreground", "#d0d0d0")
        pg.setConfigOptions(antialias=True)

        gfx = pg.GraphicsLayoutWidget()
        layout.addWidget(gfx)

        self.p_ecg = gfx.addPlot(row=0, col=0, title="ECG")
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen("#FFD700", width=1.5))
        self.p_ecg.showGrid(x=True, y=True, alpha=0.15)
        self.p_ecg.enableAutoRange(axis="y")

        self.p_950 = gfx.addPlot(row=1, col=0, title="PPG 950 nm")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen("#066DCD", width=1.5))
        self.p_950.showGrid(x=True, y=True, alpha=0.15)
        self.p_950.enableAutoRange(axis="y")

        self.p_810 = gfx.addPlot(row=2, col=0, title="PPG 810 nm")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen("#00FF7F", width=1.5))
        self.p_810.showGrid(x=True, y=True, alpha=0.15)
        self.p_810.enableAutoRange(axis="y")

        self.p_670 = gfx.addPlot(row=3, col=0, title="PPG 670 nm")
        self.curve_670 = self.p_670.plot(pen=pg.mkPen("#E2120B", width=1.5))
        self.p_670.showGrid(x=True, y=True, alpha=0.15)
        self.p_670.enableAutoRange(axis="y")

    @pyqtSlot(dict)
    def on_data_received(self, packet: dict):
        """Slot connected to AsyncMqttThread.data_signal."""
        topic = packet.pop("_topic", "")
        self.ptr += 1

        if topic == TOPIC_ECG_WF:
            self.buffer_ecg[:-1] = self.buffer_ecg[1:]
            self.buffer_ecg[-1] = packet.get("ECG", 0)
            self.curve_ecg.setData(self.buffer_ecg)

        elif topic == TOPIC_PPG_WF:
            self.buffer_950[:-1] = self.buffer_950[1:]
            self.buffer_810[:-1] = self.buffer_810[1:]
            self.buffer_670[:-1] = self.buffer_670[1:]
            self.buffer_950[-1] = packet.get("950nm", 0)
            self.buffer_810[-1] = packet.get("810nm", 0)
            self.buffer_670[-1] = packet.get("670nm", 0)
            self.curve_950.setData(self.buffer_950)
            self.curve_810.setData(self.buffer_810)
            self.curve_670.setData(self.buffer_670)

        elif topic == TOPIC_ECG_FEATURES:
            print(f"[ECG Features] {packet}")

        elif topic == TOPIC_PPG_FEATURES:
            print(f"[PPG Features] {packet}")

        if self.ptr % 100 == 0:
            self.status_label.setText(f"Samples: {self.ptr}")


class AsyncMqttQThread(QThread): # This is all for debugging
    """Runs an asyncio event loop hosting the aiomqtt subscriber."""
    data_signal = pyqtSignal(dict)

    def __init__(self, broker=BROKER, port=PORT, parent=None):
        super().__init__(parent)
        self.broker = broker
        self.port = port
        self._loop: asyncio.AbstractEventLoop | None = None

    def run(self):
        if sys.platform == "win32": # weird thing we gotta do for windows
            asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
        else:
            asyncio.set_event_loop_policy(asyncio.DefaultEventLoopPolicy())
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._mqtt_loop())
        finally:
            self._loop.close()

    async def _mqtt_loop(self):
        async with aiomqtt.Client(hostname=self.broker, port=self.port) as client:
            await client.subscribe(TOPIC_ECG_WF)
            await client.subscribe(TOPIC_PPG_WF)
            await client.subscribe(TOPIC_ECG_FEATURES)
            await client.subscribe(TOPIC_PPG_FEATURES)

            async for message in client.messages:
                self._handle_message(message)

    def _handle_message(self, message):
        try:
            payload = json.loads(message.payload.decode("utf-8"))
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        payload["_topic"] = str(message.topic)
        self.data_signal.emit(payload)