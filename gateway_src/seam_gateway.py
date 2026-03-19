import sys
import asyncio
import json
import aiomqtt
import numpy as np
import requests
import protobufs.seambp_pb2 as seambp_pb
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QThread, pyqtSignal
from google.protobuf import json_format # for dictionary conversion
from gateway_plotting import GatewayPlottingWindow

BROKER = "10.86.24.213"
PORT = 1883
WINDOW_SIZE = 1600

TOPIC_ECG_WF = "seambp/uah/ecg_wf"
TOPIC_PPG_WF = "seambp/uah/ppg_wf"
TOPIC_DEBUG_ECG = "seambp/uah/debug_ecg"
TOPIC_DEBUG_PPG = "seambp/uah/debug_ppg"
TOPIC_ECG_FEATURES = "seambp/uah/ecg_features"
TOPIC_PPG_FEATURES = "seambp/uah/ppg_features"
TOPIC_SEAM_WF = "seambp/uah/seam_waveforms"
TOPIC_SEAM_FEATURES = "seambp/uah/seam_features"

DEBUG = None
ML_ENDPOINT = "https://seambp-api-n5tnnlmoxq-uc.a.run.app/predict_bp"
VITALS_ENDPOINT = "https://post-vitals-n5tnnlmoxq-uc.a.run.app"
CA_CERT_PATH = "./seam_cert.pem"

if sys.platform == 'win32':
    asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())


class AsyncMqttQThread(QThread):
    ''' Runs an asyncio event loop, ran as a QThread derived class for ease of connecting
        a debug window using GatewayPlottingWindow() declaration

        In production (non-debug mode), this will just be used as a normal thread execution running an asyncio event loop    
    '''

    data_signal = pyqtSignal(dict)

    def __init__(self, broker=BROKER, port=PORT, parent=None):
        super().__init__(parent)
        self.broker = broker
        self.port = port
        self._loop: asyncio.AbstractEventLoop | None = None
        self.endpoint_data = {}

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
        print("MQTT THREAD: Connecting to broker...")
        async with aiomqtt.Client(hostname=self.broker, port=self.port) as client:
            await client.subscribe(TOPIC_SEAM_WF)
            await client.subscribe(TOPIC_SEAM_FEATURES)
            print("MQTT THREAD: Connected to broker and subcribed to seam_waveforms and seam_features topics!")
            async for message in client.messages:
                self._handle_message(message)

    def _handle_message(self, message):
        if message.topic.matches(TOPIC_SEAM_WF):
            print("MQTT THREAD: Received SeamWaveformPacket, decoding...")
            packet = seambp_pb.SeamWaveformPacket()
            try:
                packet.ParseFromString(message.payload)
            except Exception as e:
                print("MQTT THREAD: Error parsing waveform protobuf message")
            packet_dict = json_format.MessageToDict(packet)
            if DEBUG == 1: # Only send to UI window if we are in a debug build
                self.data_signal.emit(packet_dict)
                pass
            else:
                print("MQTT THREAD: Saving SeamWaveformPacket for transmission with endpoints...")
                # Append new data from protobuf packet (reverse since backwards on our device and how we transmit)
                self.endpoint_data["inputs"]["pleth_1"].extend(packet_dict["ppgTransmitBuffer950"].reverse())
                self.endpoint_data["inputs"]["pleth_2"].extend(packet_dict["ppgTransmitBuffer810"].reverse())
                self.endpoint_data["inputs"]["pleth_2"].extend(packet_dict["ppgTransmitBuffer670"].reverse())
                self.endpoint_data["inputs"]["ecg"].extend(packet_dict["ecgTransmitBuffer"].reverse())
                # End of endpoint window?
                if len(self.endpoint_data["inputs"]["pleth_1"]) == 1000: # In same packet, so all others should be same
                    print("MQTT THREAD: Waveform data ready, assembling endpoint data")
                    #self._endpoint_send()


        if message.topic.matches(TOPIC_SEAM_FEATURES):
            print("MQTT THREAD: Received SeamFeaturesPacket, decoding...")
            packet = seambp_pb.SeamFeaturePacket()
            try:
                packet.ParseFromString(message.payload)
            except Exception as e:
                print("MQTT THREAD: Error parsing feature protobuf message")
            packet_dict = json_format.MessageToDict(packet, always_print_fields_with_no_presence=True) # include default values for missing fields (since we may not have all features ready at once)
            print(packet_dict)
            if DEBUG == 1:
                self.data_signal.emit(packet_dict)
            else:
                print("MQTT THREAD: Saving SeamFeaturePacket for transmission with endpoints...")
                # TODO: add features append here, will send whatever we have when the waveforms are ready
        

    def _endpoint_send(self):
        ''' Assembles into endpoint data json for transmission
            Each transmission with endpoint needs 10 waveform packets
            and however many feature packets it is for the heartbeats in the window
        '''
        response = requests.post(ML_ENDPOINT, json=self.endpoint_data, verify=CA_CERT_PATH)
        print(response.status_code)
        self.endpoint_data.clear() # clear for next window


        

if __name__ == "__main__":
    try:
        DEBUG = int(sys.argv[1]) # Get debug setting (1 or 0) from input
    except (IndexError) as e:
        print("SETUP: Please enter a DEBUG option")
        sys.exit(1)
    app = QApplication(sys.argv)
    mqtt_thread = AsyncMqttQThread() # Create an instance of the AsyncMqttQThread (QThread) class
    mqtt_thread.start() # Start the thread
    if DEBUG == 1: # Debug mode should not be run on the pi server in eb205
        print("SETUP: Entering debug mode, beginning debug window and attaching signal...")
        window = GatewayPlottingWindow() # Create an instance of the GatewayWindow class
        mqtt_thread.data_signal.connect(window.on_data_received) # Connect the data_signal to the on_data_received slot
        window.show()
    else:
        print("SETUP: Entering production mode...")
    sys.exit(app.exec_())
    
    



    
