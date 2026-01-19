import sys
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import pyqtSlot, QThread, pyqtSignal
import paho.mqtt.client as mqtt
import json

# --- Configuration ---
WINDOW_SIZE = 1000      # Number of samples to keep on screen
DOWN_SAMPLE = 1         # Set to 2 or 4 if plotting gets too heavy at high sample rates

class DebugWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Biosignal Debugger (3x PPG + 1x ECG)")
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
        self.buffer_red = np.zeros(WINDOW_SIZE)
        self.buffer_ir  = np.zeros(WINDOW_SIZE)
        self.buffer_grn = np.zeros(WINDOW_SIZE)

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

        # --- Plot 2: PPG Red (Red) ---
        self.p_red = self.graphics_layout.addPlot(row=1, col=0, title="PPG Red (660nm)")
        self.curve_red = self.p_red.plot(pen=pg.mkPen('#FF4444', width=2)) # Red

        # --- Plot 3: PPG IR (White/Grey) ---
        self.p_ir = self.graphics_layout.addPlot(row=2, col=0, title="PPG IR (880nm)")
        self.curve_ir = self.p_ir.plot(pen=pg.mkPen('#E0E0E0', width=2)) # Off-White

        # --- Plot 4: PPG Green (Green) ---
        self.p_grn = self.graphics_layout.addPlot(row=3, col=0, title="PPG Green (530nm)")
        self.curve_grn = self.p_grn.plot(pen=pg.mkPen('#00FF7F', width=2)) # Spring Green

        # Link X-Axes: Zooming ECG zooms everything else
        self.p_red.setXLink(self.p_ecg)
        self.p_ir.setXLink(self.p_ecg)
        self.p_grn.setXLink(self.p_ecg)

    @pyqtSlot(dict)
    def update_data_slot(self, packet):
        """
        The SLOT. Connect your QThread signal to this method.
        Expected packet: {"ecg": int, "red": int, "ir": int, "green": int}
        """
        # 1. Roll buffers (shift left)
        # Using numpy.roll is cleaner than manual slicing for fixed windows
        self.buffer_ecg[:-1] = self.buffer_ecg[1:]
        self.buffer_red[:-1] = self.buffer_red[1:]
        self.buffer_ir[:-1]  = self.buffer_ir[1:]
        self.buffer_grn[:-1] = self.buffer_grn[1:]

        # 2. Insert new data at the end
        # Using .get() ensures we don't crash if a key is missing (defaults to last known or 0)
        self.buffer_ecg[-1] = packet.get('ecg', 0)
        self.buffer_red[-1] = packet.get('red', 0)
        self.buffer_ir[-1]  = packet.get('ir', 0)
        self.buffer_grn[-1] = packet.get('green', 0)

        # 3. Update Curves
        # We assume your thread emits fast, so we update the plot every time.
        # If CPU usage is too high, we can throttle this.
        self.ptr += 1
        
        self.curve_ecg.setData(self.buffer_ecg)
        self.curve_red.setData(self.buffer_red)
        self.curve_ir.setData(self.buffer_ir)
        self.curve_grn.setData(self.buffer_grn)
        
        # Optional: Update status text every 100 samples to verify liveness
        if self.ptr % 100 == 0:
            self.status_label.setText(f"Streaming Active | Samples Processed: {self.ptr}")



class MqttThread(QThread): # QThread derived class
    data_signal = pyqtSignal(dict) # Used for communication between threads
    def __init__(self):
        super().__init__()
        self.broker = "192.168.30.119"
        self.port = 1883
        self.topic = "seambp/uah/debug"

        # MQTT definitions
        self.client = mqtt.Client() # Create mqtt client
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

    def run(self): # Thread entrance when start() is called
        # Connect MQTT
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_forever() # starts MQTT keep alive loop

    def on_connect(client, userdata, flags, rc, self):
        # Once connected, call subscribe to topic for debugging
        print(f"Connected with result code {rc}")
        self.client.subscribe(self.topic)
        print(f"Subcribed to topic: {self.topic}")

    def on_message(client, userdata, message):
        # Callback when message is received on debug topic
        try:
            incoming_data = message.payload.decode('utf-8') # Decode as string first
            
            

        except json.JSONDecodeError:
            print(f"Received non-JSON message from '{message.topic}'")



# --- Example Integration ---
if __name__ == "__main__":
    # 1. Standard PyQt Setup
    app = QApplication(sys.argv)
    window = DebugWindow()
    window.show()

    # ---------------------------------------------------------
    # YOUR PART:
    # This is where you would instantiate your background thread
    # ---------------------------------------------------------
    # from my_mqtt_thread import MqttThread
    # mqtt_worker = MqttThread()
    #
    # CONNECT THE SIGNAL:
    # mqtt_worker.new_data_signal.connect(window.update_data_slot)
    #
    # mqtt_worker.start()
    # ---------------------------------------------------------

    sys.exit(app.exec_())