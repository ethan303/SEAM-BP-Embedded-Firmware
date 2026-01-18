import sys
import json
import numpy as np
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import QThread, pyqtSignal, Qt
import pyqtgraph as pg
import paho.mqtt.client as mqtt

# --- Configuration ---
MQTT_BROKER = "192.168.1.100"  # REPLACE with your Broker IP
MQTT_PORT = 1883
MQTT_TOPIC = "sensor/data"

# Plot Settings
WINDOW_WIDTH = 1000
WINDOW_SIZE = 500  # Number of data points to keep on screen
REFRESH_RATE_MS = 10 # GUI update interval

class MqttWorker(QThread):
    """
    Runs the MQTT loop in a separate thread to prevent freezing the GUI.
    """
    data_received = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.client = mqtt.Client()
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.running = True

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            print("Connected to MQTT Broker!")
            client.subscribe(MQTT_TOPIC)
        else:
            print(f"Failed to connect, return code {rc}")

    def on_message(self, client, userdata, msg):
        try:
            payload = msg.payload.decode()
            data = json.loads(payload)
            self.data_received.emit(data)
        except json.JSONDecodeError:
            print(f"Invalid JSON: {msg.payload}")
        except Exception as e:
            print(f"Error processing message: {e}")

    def run(self):
        try:
            self.client.connect(MQTT_BROKER, MQTT_PORT, 60)
            self.client.loop_start() # Use non-blocking loop
            while self.running:
                self.sleep(1) 
        except Exception as e:
            print(f"Connection Error: {e}")
        finally:
            self.client.loop_stop()

    def stop(self):
        self.running = False
        self.client.disconnect()
        self.quit()

class Dashboard(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Real-Time Biosignal Debugger (ESP32 via MQTT)")
        self.resize(1200, 800)

        # Main Layout
        self.central_widget = QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QVBoxLayout(self.central_widget)

        # Header Status
        self.status_label = QLabel("Waiting for data...")
        self.status_label.setStyleSheet("font-size: 14px; font-weight: bold; color: #555;")
        self.layout.addWidget(self.status_label)

        # Initialize Data Buffers (Zeros)
        self.ptr = 0
        self.data_buffer = {
            'ecg': np.zeros(WINDOW_SIZE),
            'ppg_red': np.zeros(WINDOW_SIZE),
            'ppg_ir': np.zeros(WINDOW_SIZE),
            'ppg_green': np.zeros(WINDOW_SIZE)
        }

        # Setup Plotting Canvas
        self.setup_plots()

        # Start MQTT Thread
        self.mqtt_thread = MqttWorker()
        self.mqtt_thread.data_received.connect(self.update_data)
        self.mqtt_thread.start()

    def setup_plots(self):
        # Global PyQtGraph config
        pg.setConfigOption('background', 'k')
        pg.setConfigOption('foreground', 'd')
        pg.setConfigOptions(antialias=True)

        self.graphics_layout = pg.GraphicsLayoutWidget()
        self.layout.addWidget(self.graphics_layout)

        # 1. ECG Plot
        self.p_ecg = self.graphics_layout.addPlot(title="ECG Channel")
        self.p_ecg.setLabel('left', 'Voltage', units='mV')
        self.curve_ecg = self.p_ecg.plot(pen=pg.mkPen('y', width=2)) # Yellow
        self.graphics_layout.nextRow()

        # 2. PPG Red (e.g., 660nm)
        self.p_red = self.graphics_layout.addPlot(title="PPG Red (660nm)")
        self.curve_red = self.p_red.plot(pen=pg.mkPen('r', width=2)) # Red
        self.graphics_layout.nextRow()

        # 3. PPG IR (e.g., 880nm)
        self.p_ir = self.graphics_layout.addPlot(title="PPG Infrared (880nm)")
        self.curve_ir = self.p_ir.plot(pen=pg.mkPen((200, 200, 200), width=2)) # White/Grey
        self.graphics_layout.nextRow()

        # 4. PPG Green (e.g., 530nm)
        self.p_green = self.graphics_layout.addPlot(title="PPG Green (530nm)")
        self.curve_green = self.p_green.plot(pen=pg.mkPen('g', width=2)) # Green

        # Link X-axes so zooming one zooms all
        self.p_red.setXLink(self.p_ecg)
        self.p_ir.setXLink(self.p_ecg)
        self.p_green.setXLink(self.p_ecg)

    def update_data(self, data):
        """
        Slot called when MQTT thread receives a JSON packet.
        Expected JSON: {"ecg": 1024, "red": 23000, "ir": 21000, "green": 15000}
        """
        # Shift buffers to the left
        self.data_buffer['ecg'][:-1] = self.data_buffer['ecg'][1:]
        self.data_buffer['ppg_red'][:-1] = self.data_buffer['ppg_red'][1:]
        self.data_buffer['ppg_ir'][:-1] = self.data_buffer['ppg_ir'][1:]
        self.data_buffer['ppg_green'][:-1] = self.data_buffer['ppg_green'][1:]

        # Append new data (add default 0 if key missing)
        self.data_buffer['ecg'][-1] = data.get('ecg', 0)
        self.data_buffer['ppg_red'][-1] = data.get('red', 0)
        self.data_buffer['ppg_ir'][-1] = data.get('ir', 0)
        self.data_buffer['ppg_green'][-1] = data.get('green', 0)
        
        # Update curves
        self.curve_ecg.setData(self.data_buffer['ecg'])
        self.curve_red.setData(self.data_buffer['ppg_red'])
        self.curve_ir.setData(self.data_buffer['ppg_ir'])
        self.curve_green.setData(self.data_buffer['ppg_green'])

    def closeEvent(self, event):
        self.mqtt_thread.stop()
        event.accept()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = Dashboard()
    window.show()
    sys.exit(app.exec_())