"""
Overlay waveform viewer for SEAM-BP.
No rolling buffers: each message replaces/overlays the plot data.
Subscribes to debug_ecg and debug_ppg (same topics as debug_plotting).
"""
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot, pyqtSignal, QThread
import sys
import asyncio
import aiomqtt
import json
import protobufs.seambp_pb2 as seambp_pb
from google.protobuf import json_format # for dictionary conversion

BROKER = "192.168.30.122"
PORT = 1883
WINDOW_SIZE = 1600

TOPIC_ECG_WF = "seambp/uah/ecg_wf"
TOPIC_PPG_WF = "seambp/uah/ppg_wf"
TOPIC_DEBUG_ECG = "seambp/uah/debug_ecg"
TOPIC_DEBUG_PPG = "seambp/uah/debug_ppg"
TOPIC_ECG_FEATURES = "seambp/uah/ecg_features"
TOPIC_PPG_FEATURES = "seambp/uah/ppg_features"
TOPIC_SEAMPACKET = "seambp/uah/seampacket"

class GatewayPlottingWindow(QMainWindow):
    """Overlay waveform viewer: each message replaces plot data (no rolling buffers)."""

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

        self.status_label = QLabel("Waiting for MQTT data...")
        self.status_label.setStyleSheet(
            "color: #666; font: bold 12px; padding: 2px 0;"
        )
        layout.addWidget(self.status_label)

        # Overlay mode: no rolling buffers. Store arrays directly.
        self.data_ecg = np.array([])
        self.data_950 = np.array([])
        self.data_810 = np.array([])
        self.data_670 = np.array([])
        self.msg_count = 0

        self._setup_plots(layout)

    def _setup_plots(self, layout: QVBoxLayout):
        pg.setConfigOption("background", "#0d0d0d")
        pg.setConfigOption("foreground", "#d0d0d0")
        pg.setConfigOptions(antialias=True)

        gfx = pg.GraphicsLayoutWidget()
        layout.addWidget(gfx)

        self.p_ecg = gfx.addPlot(row=0, col=0, title="ECG Lead I")
        self.p_ecg.setLabel("left", "ADC", units="raw")
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen("#FFD700", width=1.5))
        self.p_ecg.showGrid(x=True, y=True, alpha=0.2)
        self.p_ecg.enableAutoRange(axis="y")

        self.p_950 = gfx.addPlot(row=1, col=0, title="PPG WL1 (950nm)")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen("#066DCD", width=1.5))
        self.p_950.showGrid(x=True, y=True, alpha=0.2)
        self.p_950.enableAutoRange(axis="y")

        self.p_810 = gfx.addPlot(row=2, col=0, title="PPG WL2 (810nm)")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen("#00FF7F", width=1.5))
        self.p_810.showGrid(x=True, y=True, alpha=0.2)
        self.p_810.enableAutoRange(axis="y")

        self.p_670 = gfx.addPlot(row=3, col=0, title="PPG WL3 (670nm)")
        self.curve_670 = self.p_670.plot(pen=pg.mkPen("#E2120B", width=1.5))
        self.p_670.showGrid(x=True, y=True, alpha=0.2)
        self.p_670.enableAutoRange(axis="y")

    @pyqtSlot(dict)
    def on_data_received(self, packet: dict):
        """Slot connected to AsyncMqttThread.data_signal. Overlay mode: replace data."""
        self.msg_count += 1

        # Only topic we are listening to is seampacket topic here
        # Handle features first
        print("ECG Features")
        print(packet["ecgFeaturePacket"])
        print("PPG Features 950nm")
        print(packet["ppgFeaturePacket950"])
        print("PPG Features 810nm")
        print(packet["ppgFeaturePacket810"])
        print("PPG Features 670nm")
        print(packet["ppgFeaturePacket670"])

        # Handle buffers next
        # Assemble into arrays for plotting and emit signals
        self.data_ecg = np.array(packet["ecgTransmitBuffer"])
        self.data_950 = np.array(packet["ppgTransmitBuffer950"])
        self.data_810 = np.array(packet["ppgTransmitBuffer810"])
        self.data_670 = np.array(packet["ppgTransmitBuffer670"])
        
        # Plot data
        self.curve_ecg.setData(self.data_ecg)
        self.curve_950.setData(self.data_950)
        self.curve_810.setData(self.data_810)
        self.curve_670.setData(self.data_670)


class AsyncMqttQThread(QThread):
    """Runs an asyncio event loop hosting the aiomqtt subscriber."""

    data_signal = pyqtSignal(dict)

    def __init__(self, broker=BROKER, port=PORT, parent=None):
        super().__init__(parent)
        self.broker = broker
        self.port = port
        self._loop: asyncio.AbstractEventLoop | None = None

    def run(self):
        if sys.platform == "win32":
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
        print("MQTTQTHREAD: Connecting to broker...")
        async with aiomqtt.Client(hostname=self.broker, port=self.port) as client:
            await client.subscribe(TOPIC_SEAMPACKET)
            print("MQTTQTHREAD: Connected to broker and subcribed to SeamPacket topic!")
            async for message in client.messages:
                self._handle_message(message)

    def _handle_message(self, message):
        packet = seambp_pb.SeamPacket()
        print("Received SEAMPacket, decoding...")
        try:
            packet.ParseFromString(message.payload)
        except Exception as e:
            print("Error parsing protobuf message")
        packet_dict = json_format.MessageToDict(packet)
        #print(packet_dict)
        self.data_signal.emit(packet_dict)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = GatewayPlottingWindow()
    window.show()
    mqtt_thread = AsyncMqttQThread()
    mqtt_thread.data_signal.connect(window.on_data_received)
    mqtt_thread.start()
    sys.exit(app.exec_())
