"""Tiny MQTT helpers shared by all nodes."""
import os
import paho.mqtt.client as mqtt


def new_client(cid):
    try:  # paho-mqtt >= 2.0
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
    except AttributeError:  # paho-mqtt 1.x
        return mqtt.Client(client_id=cid)


def connect(client):
    client.connect(os.environ.get("MQTT_HOST", "localhost"), 1883)
    client.loop_start()  # network thread; callbacks run there
    return client
