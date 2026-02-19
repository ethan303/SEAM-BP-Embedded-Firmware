import sys
import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel, QPushButton
from PyQt5.QtCore import pyqtSlot, QThread, pyqtSignal
import paho.mqtt.client as mqtt
import json
import csv
from datetime import datetime

# --- Configuration ---
WINDOW_SIZE = 1600     # Number of samples to keep on screen
DOWN_SAMPLE = 1         # Set to 2 or 4 if plotting gets too heavy at high sample rates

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

        # 3. Initialize Data Buffers (Rolling arrays)
        # Using float for potentially filtered data, zeros for startup
        self.ptr = 0
        self.buffer_ecg = np.zeros(WINDOW_SIZE)
        self.buffer_950 = np.zeros(WINDOW_SIZE)
        self.buffer_810  = np.zeros(WINDOW_SIZE)
        self.buffer_670_770 = np.zeros(WINDOW_SIZE)

        self.csv_buf_ecg = []
        self.csv_buf_950 = []
        self.csv_buf_810 = []
        self.csv_buf_670_770 = []
        self.timestamp_ecg = []
        self.timestamp_ppg = []

        # 4. Setup Graphs
        self.setup_plots()
    
    def closeEvent(self, event):
        # Will be called either when the application window is closed
        current_date = datetime.now().strftime("%m-%d_%H-%M")
        csv_filename = str(current_date) + "_seambp_debug_data.csv"
        print("Writing debug data to file " + csv_filename)
        with open(csv_filename, 'w', newline='') as csvfile:
            csv_writer = csv.writer(csvfile, delimiter=',')
            csv_writer.writerow(["ECG Timestamp (ms)", "ECG", "PPG Timestamp (ms)", "950nm", "810nm", "670/770nm"])
            # Align by index; use empty string when a stream has no sample at this index (keeps 6 columns per row)
            n_ecg = len(self.csv_buf_ecg)
            n_ppg = len(self.csv_buf_950)
            n = max(n_ecg, n_ppg)
            if n == 0:
                print("No data to write")
            for i in range(n):
                ts_ecg = self.timestamp_ecg[i] if i < n_ecg else ""
                ecg = self.csv_buf_ecg[i] if i < n_ecg else ""
                ts_ppg = self.timestamp_ppg[i] if i < n_ppg else ""
                p950 = self.csv_buf_950[i] if i < n_ppg else ""
                p810 = self.csv_buf_810[i] if i < n_ppg else ""
                p670 = self.csv_buf_670_770[i] if i < n_ppg else ""
                csv_writer.writerow([ts_ecg, ecg, ts_ppg, p950, p810, p670])
            
        print("Wrote data to file -> ", csv_filename)

            




    def setup_plots(self):
        """ Configures the PyQtGraph plots """
        # Global Look: Dark background, light text
        pg.setConfigOption('background', '#0d0d0d')
        pg.setConfigOption('foreground', '#d0d0d0')
        pg.setConfigOptions(antialias=True) 

        self.graphics_layout = pg.GraphicsLayoutWidget()
        self.layout.addWidget(self.graphics_layout)

        # --- Plot 1: ECG (Yellow) ---
        self.p_ecg = self.graphics_layout.addPlot(row=0, col=0, title="ECG Lead I")
        self.p_ecg.setLabel('left', 'ADC', units='raw')
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen('#FFD700', width=1.5)) # Gold
        self.p_ecg.showGrid(x=True, y=True, alpha=0.2)

        self.p_950 = self.graphics_layout.addPlot(row=1, col=0, title="PPG WL1 (950nm)")
        self.curve_950 = self.p_950.plot(pen=pg.mkPen("#066DCD", width=1.5)) # Blue

        self.p_810 = self.graphics_layout.addPlot(row=3, col=0, title="PPG WL2 (810nm)")
        self.curve_810 = self.p_810.plot(pen=pg.mkPen('#00FF7F', width=1.5)) #  Green

        self.p_670_770 = self.graphics_layout.addPlot(row=4, col=0, title="PPG WL3 (670/770nm)")
        self.curve_670_770 = self.p_670_770.plot(pen=pg.mkPen("#E2120B", width=1.5)) # Red

        # Link X-Axes: Zooming ECG zooms everything else
        # self.p_950.setXLink(self.p_ecg)
        # self.p_850.setXLink(self.p_ecg)
        # self.p_810.setXLink(self.p_ecg)
        # self.p_670_770.setXLink(self.p_ecg)

        self.p_ecg.enableAutoRange(axis='y')
        self.p_950.enableAutoRange(axis='y')
        self.p_810.enableAutoRange(axis='y')
        self.p_670_770.enableAutoRange(axis='y')

    @pyqtSlot(dict)
    def update_data_slot(self, packet):
        """
        Slot function, reads and updates UI
        Expected packet on 'seambp/uah/debug_ecg: {"ECG timestamp (ms): <VAL>", "ECG": <VAL>}
        Expected packet on 'seambp/uah/debug_ppg: { "PPG timestamp (ms): <VAL>", 950nm" : <VAL>, "810nm" : <VAL>, "670/770nm" : <VAL>}
        """
        self.ptr += 1 # update sample count every time
        if "ECG" in packet:
            
            
            # Roll ECG buffer
            self.buffer_ecg[:-1] = self.buffer_ecg[1:]

            # Insert new val
            self.buffer_ecg[-1] = packet.get('ECG', 0)
            self.csv_buf_ecg.append(self.buffer_ecg[-1])
            self.timestamp_ecg.append(packet.get('ECG timestamp (ms)', 0))


            # Update plot
            self.curve_ecg.setData(self.buffer_ecg)

        else:

            # Roll PPG buffers
            self.buffer_950[:-1] = self.buffer_950[1:]
            self.buffer_810[:-1] = self.buffer_810[1:]
            self.buffer_670_770[:-1] = self.buffer_670_770[1:]

            # Insert new val
            # Using .get() ensures we don't crash if a key is missing (defaults to last known or 0)
            self.buffer_950[-1] = packet.get('950nm', 0)
            self.buffer_810[-1] = packet.get('810nm', 0)
            self.buffer_670_770[-1] = packet.get('670/770nm', 0)
            self.csv_buf_950.append(self.buffer_950[-1])
            self.csv_buf_810.append(self.buffer_810[-1])
            self.csv_buf_670_770.append(self.buffer_670_770[-1])
            self.timestamp_ppg.append(packet.get('PPG timestamp (ms)', 0))



            # 3. Update Curves
            # We assume your thread emits fast, so we update the plot every time.
            # If CPU usage is too high, we can throttle this.
            
            
            
            self.curve_950.setData(self.buffer_950)
            self.curve_810.setData(self.buffer_810)
            self.curve_670_770.setData(self.buffer_670_770)
        
        # Optional: Update status text every 100 samples to verify liveness
        if self.ptr % 100 == 0:
            self.status_label.setText(f"Streaming Active | Samples Processed: {self.ptr}")



class MqttThread(QThread): # QThread derived class
    data_signal = pyqtSignal(dict) # Used for communication between threads (Declared at class level)
    def __init__(self):
        super().__init__()
        self.broker = "10.86.24.213"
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
        print(f"Subscribed to topic: {self.topic_ppg}")
        print(f"Subscribed to topic: {self.topic_ecg}")

    def on_message(self, client, userdata, message):
        # Callback when message is received on debug topic
        if message.topic == "seambp/uah/debug_ecg":
            incoming_ecg = message.payload.decode('utf-8') # Decode as string first
            data_ecg_dict = json.loads(incoming_ecg)  # Convert to python dict
            self.data_signal.emit(data_ecg_dict) # emit the copied payload array (so we can erase the original)
        elif message.topic == "seambp/uah/debug_ppg":
            # Else, received on PPG debug topic
            try:
                incoming_ppg = message.payload.decode('utf-8') # Decode as string first
                data_ppg_dict = json.loads(incoming_ppg)  # Convert to python dict
                self.data_signal.emit(data_ppg_dict) # EMIT dictionary to be received by UI SLOT
            except json.JSONDecodeError:
                print(f"Received non-JSON message from '{message.topic}'")
        elif message.topic == "seambp/uah/ecg_features":
            # Handle incoming feature data
            incoming_ecg_features = message.payload.decode('utf-8') # Decode as string
            ecg_feat_dict = json.loads(incoming_ecg_features)  # Convert to python dict
            self.data_signal.emit(ecg_feat_dict) # Send feature dict to UI thread
            pass
        elif message.topic == "seambp/uah/ppg_features":
            # Handle incoming feature data
            pass



if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = DebugWindow()
    window.show()

    mqtt_thread = MqttThread()
    mqtt_thread.data_signal.connect(window.update_data_slot) # Connect to UI's slot function
    mqtt_thread.start() # Start thread

    sys.exit(app.exec_())