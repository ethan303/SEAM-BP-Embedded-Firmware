import sys
import asyncio
import json
import aiomqtt
import protobufs.seambp_pb2 as seambp_pb
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QThread, pyqtSignal
from google.protobuf import json_format # for dictionary conversion

from gateway_config import ( # Configuration constants
    BROKER, PORT,
    TOPIC_ECG_WF, TOPIC_PPG_WF,
    TOPIC_ECG_FEATURES, TOPIC_PPG_FEATURES,
    TOPIC_SEAMPACKET
)
from gateway_debug import GatewayWindow
from gateway_debug import AsyncMqttQThread # custom QThread for running aiomqtt for sending to UI

if sys.platform == 'win32':
    asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())

DEBUG = 0 # Set to 1 to show the main window

async def mqtt_handler():
    print("MQTT HANDLER: Connecting to broker")
    async with aiomqtt.Client(hostname=BROKER, port=PORT) as client:
        print("MQTT HANDLER: Connected to broker!")
        await client.subscribe(TOPIC_ECG_WF)
        await client.subscribe(TOPIC_PPG_WF)
        await client.subscribe(TOPIC_ECG_FEATURES)
        await client.subscribe(TOPIC_PPG_FEATURES)
        await client.subscribe(TOPIC_SEAMPACKET)
        print("MQTT HANDLER: Subscribed to topics!")
        packet = seambp_pb.SeamPacket()
        async for message in client.messages:
            if message.topic.matches("seambp/uah/seampacket"):
                print("Received SEAMPacket, decoding...")
                try:
                    packet.ParseFromString(message.payload)
                except Exception as e:
                    print("Error parsing protobuf message")
                    continue
                packet_dict = json_format.MessageToDict(packet)
                print(packet_dict)



if __name__ == "__main__":
    if DEBUG != 0: # Debug mode should not be run on the pi server in eb205
        app = QApplication(sys.argv)
        window = GatewayWindow() # Create an instance of the GatewayWindow class
        window.show()
        mqtt_thread = AsyncMqttQThread() # Create an instance of the AsyncMqttQThread (QThread) class
        mqtt_thread.data_signal.connect(window.on_data_received) # Connect the data_signal to the on_data_received slot
        mqtt_thread.start() # Start the thread
        sys.exit(app.exec_())
    else:
        asyncio.run(mqtt_handler())

    
    



    
