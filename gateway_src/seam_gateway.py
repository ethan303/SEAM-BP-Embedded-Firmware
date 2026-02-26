import sys
import asyncio
import json
import aiomqtt
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QThread, pyqtSignal

from gateway_config import ( # Configuration constants
    BROKER, PORT,
    TOPIC_ECG_WF, TOPIC_PPG_WF,
    TOPIC_ECG_FEATURES, TOPIC_PPG_FEATURES,
)
from gateway_debug import GatewayWindow
from gateway_debug import AsyncMqttQThread # custom QThread for running aiomqtt for sending to UI

DEBUG = 1 # Set to 1 to show the main window

async def mqtt_handler():
    async with aiomqtt.Client(hostname=BROKER, port=PORT) as client:
        await client.subscribe(TOPIC_ECG_WF)
        await client.subscribe(TOPIC_PPG_WF)
        await client.subscribe(TOPIC_ECG_FEATURES)
        await client.subscribe(TOPIC_PPG_FEATURES)
        async for message in client.messages:
            print(f"Received message on topic: {message.topic}")
            print(f"Message payload: {message.payload}")


if __name__ == "__main__":
    app = QApplication(sys.argv)

    if DEBUG: # Debug mode should not be run on the pi server in eb205
        window = GatewayWindow() # Create an instance of the GatewayWindow class
        window.show()
        mqtt_thread = AsyncMqttQThread() # Create an instance of the AsyncMqttQThread (QThread) class
        mqtt_thread.data_signal.connect(window.on_data_received) # Connect the data_signal to the on_data_received slot
        mqtt_thread.start() # Start the thread
        sys.exit(app.exec_())
    else:
        asyncio.run(mqtt_handler())

    
    



    
