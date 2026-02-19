# File to hold running code on the Raspberry Pi gateway
import asyncio
import aiomqtt

BROKER = "10.86.24.213"
PORT = 1883

async def mqtt_handler():
    ''' Handles all MQTT traffic and tasks using aiomqtt '''
    async with aiomqtt.Client(hostname=BROKER, port=PORT) as mqttclient:
        print(f"SEAM-GATEWAY: Connected to MQTT broker at {BROKER}:{PORT}")
        await mqttclient.subscribe("seambp/uah/ecg_wf")
        await mqttclient.subscribe("seambp/uah/ppg_wf")
        await mqttclient.subscribe("seambp/uah/ecg_features")
        await mqttclient.subscribe("seambp/uah/ppg_features")
    






if __name__ == "__main__":
    pass


