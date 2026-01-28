import sys
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot, QThread, pyqtSignal
import paho.mqtt.client as mqtt
import json
import struct

# --- Configuration ---
WINDOW_SIZE = 400     # Number of samples to keep on screen
DOWN_SAMPLE = 1         # Set to 2 or 4 if plotting gets too heavy at high sample rates

class DebugWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Biosignal Debugger (4x PPG + 1x ECG)")
        self.resize(1200, 800)

        # 1. Main Layout
        self.central_widget = QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QVBoxLayout(self.central_widget)

        # 2. Status Bar (Top)
        self.status_label = QLabel("Waiting for MQTT stream...")
        self.status_label.setStyleSheet("font-size: 14px; color: #888; font-weight: bold;")
        self.layout.addWidget(self.status_label)

        # 3. Initialize Data Buffers (Rolling arrays)
        # Using float for potentially filtered data, zeros for startup
        self.ptr = 0
        self.buffer_ecg = np.zeros(WINDOW_SIZE)
        self.buffer_950 = np.zeros(WINDOW_SIZE)
        self.buffer_850 = np.zeros(WINDOW_SIZE)
        self.buffer_810  = np.zeros(WINDOW_SIZE)
        self.buffer_670_770 = np.zeros(WINDOW_SIZE)

        # 4. Setup Graphs
        self.setup_plots()

    def setup_plots(self):
        """Configures the PyQtGraph canvas and the 4 stacked plots."""
        # Global Look: Dark background, light text
        pg.setConfigOption('background', '#0d0d0d')
        pg.setConfigOption('foreground', '#d0d0d0')
        pg.setConfigOptions(antialias=True) 

        self.graphics_layout = pg.GraphicsLayoutWidget()
        self.layout.addWidget(self.graphics_layout)

        # --- Plot 1: ECG (Yellow) ---
        self.p_ecg = self.graphics_layout.addPlot(row=0, col=0, title="ECG Lead I")
        self.p_ecg.setLabel('left', 'ADC', units='raw')
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen('#FFD700', width=2)) # Gold
        self.p_ecg.showGrid(x=True, y=True, alpha=0.2)

        self.p_950 = self.graphics_layout.addPlot(row=1, col=0, title="PPG WL0 (950nm)")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen('#FF4444', width=2)) # Red

        self.p_850 = self.graphics_layout.addPlot(row=2, col=0, title="PPG WL1 (850nm)")
        self.curve_850 = self.p_850.plot(pen=pg.mkPen('#E0E0E0', width=2)) # Off-White

        self.p_810 = self.graphics_layout.addPlot(row=3, col=0, title="PPG WL2 (810nm)")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen('#00FF7F', width=2)) # Spring Green

        self.p_670_770 = self.graphics_layout.addPlot(row=4, col=0, title="PPG WL3 (670/770nm)")
        self.curve_670_770 = self.p_670_770.plot(pen=pg.mkPen('#00FF7F', width=2)) # Spring Green

        # Link X-Axes: Zooming ECG zooms everything else
        # self.p_950.setXLink(self.p_ecg)
        # self.p_850.setXLink(self.p_ecg)
        # self.p_810.setXLink(self.p_ecg)
        # self.p_670_770.setXLink(self.p_ecg)

        self.p_ecg.enableAutoRange(axis='y')
        self.p_950.enableAutoRange(axis='y')
        self.p_850.enableAutoRange(axis='y')
        self.p_810.enableAutoRange(axis='y')
        self.p_670_770.enableAutoRange(axis='y')

    @pyqtSlot(dict)
    def update_data_slot(self, packet):
        """
        Slot function, reads and updates UI
        Expected packet on 'seambp/uah/debug_ecg: [array]
        Expected packet on 'seambp/uah/debug_ppg: { "950nm" : <VAL>, "850nm" : <VAL>, "810nm" : <VAL>, "670/770nm" : <VAL>}
        """

        if "ECG" in packet:
            for s in packet["ECG"]:
                # Roll ECG buffer
                self.buffer_ecg[:-1] = self.buffer_ecg[1:]

                # Insert new val
                self.buffer_ecg[-1] = s

                # Update plot
                self.curve_ecg.setData(self.buffer_ecg)

        else:

            # Roll PPG buffers
            self.buffer_950[:-1] = self.buffer_950[1:]
            self.buffer_850[:-1]  = self.buffer_850[1:]
            self.buffer_810[:-1] = self.buffer_810[1:]
            self.buffer_670_770[:-1] = self.buffer_670_770[1:]

            # Insert new val
            # Using .get() ensures we don't crash if a key is missing (defaults to last known or 0)
            self.buffer_950[-1] = packet.get('950nm', 0)
            self.buffer_850[-1]  = packet.get('850nm', 0)
            self.buffer_810[-1] = packet.get('810nm', 0)
            self.buffer_670_770[-1] = packet.get('670/770nm', 0)

            # 3. Update Curves
            # We assume your thread emits fast, so we update the plot every time.
            # If CPU usage is too high, we can throttle this.
            self.ptr += 1
            
            
            self.curve_950.setData(self.buffer_950)
            self.curve_850.setData(self.buffer_850)
            self.curve_810.setData(self.buffer_810)
            self.curve_670_770.setData(self.buffer_670_770)
        
        # Optional: Update status text every 100 samples to verify liveness
        if self.ptr % 100 == 0:
            self.status_label.setText(f"Streaming Active | Samples Processed: {self.ptr}")



class MqttThread(QThread): # QThread derived class
    data_signal = pyqtSignal(dict) # Used for communication between threads (Declared at class level)
    def __init__(self):
        super().__init__()
        self.broker = "192.168.1.159"
        self.port = 1883
        self.topic_ppg = "seambp/uah/debug_ppg"
        self.topic_ecg = "seambp/uah/debug_ecg"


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
        self.client.subscribe(self.topic_ppg)
        self.client.subscribe(self.topic_ecg)
        print(f"Subcribed to topic: {self.topic_ppg}")
        print(f"Subcribed to topic: {self.topic_ecg}")

    def on_message(self, client, userdata, message):
        # Callback when message is received on debug topic
        

        if message.topic == "seambp/uah/debug_ecg":
            ecg_dict = {"ECG" : []}
            # We received on debug ECG topic, so handle this case
            msg_size = len(message.payload) # payload size in bytes
            while msg_size > 0:
                # Read in 4 byte chunks
                curr_samp = int.from_bytes(message.payload[:4], byteorder="little", signed=True)
                ecg_dict["ECG"].append(curr_samp)
                message.payload = message.payload[4:]
                msg_size -= 4
            
            ecg_temp_dict = ecg_dict.copy()
            self.data_signal.emit(ecg_temp_dict) # emit the copied payload array (so we can erase the original)
            ecg_dict.clear()
        else:
            # Else, received on PPG debug topic
            try:
                incoming_data = message.payload.decode('utf-8') # Decode as string first
                data_dict = json.loads(incoming_data)  # Convert to python dict
                self.data_signal.emit(data_dict) # EMIT dictionary to be received by UI SLOT
            except json.JSONDecodeError:
                print(f"Received non-JSON message from '{message.topic}'")



# --- Example Integration ---
if __name__ == "__main__":
    # 1. Standard PyQt Setup
    app = QApplication(sys.argv)
    window = DebugWindow()
    window.show()

    mqtt_thread = MqttThread()
    mqtt_thread.data_signal.connect(window.update_data_slot) # Connect to UI's slot function
    mqtt_thread.start() # Start thread

    sys.exit(app.exec_())