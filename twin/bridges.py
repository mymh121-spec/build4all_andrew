"""가상 창고의 상태 한 건을 로컬 프로토콜로 보내고 다시 읽어 검증한다."""
import argparse
import asyncio
import json
import os
import socket
import time
from traffic_lab import create, restore, run
from wms_lab import telemetry


def local_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


async def mqtt(payload):
    from amqtt.broker import Broker
    import paho.mqtt.client as paho
    port = local_port()
    broker = Broker({"listeners": {"default": {"type": "tcp", "bind": f"127.0.0.1:{port}"}},
                     "plugins": {"amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True}}})
    loop = asyncio.get_running_loop()
    received = loop.create_future()
    client = paho.Client(paho.CallbackAPIVersion.VERSION2)
    topic = "warehouse/simulation/status"
    client.on_connect = lambda c, *_: c.subscribe(topic, qos=0)
    client.on_subscribe = lambda c, *_: c.publish(topic, payload, qos=0)

    def on_message(_, __, msg):
        if not received.done():
            loop.call_soon_threadsafe(received.set_result, msg.payload.decode())
    client.on_message = on_message
    await broker.start()
    try:
        client.connect("127.0.0.1", port)
        client.loop_start()
        try:
            return await asyncio.wait_for(received, 8)
        finally:
            client.disconnect()
            await asyncio.to_thread(client.loop_stop)
    finally:
        await broker.shutdown()


async def opcua(payload):
    from asyncua import Server, Client
    server = Server()
    await server.init()
    endpoint = f"opc.tcp://127.0.0.1:{local_port()}/lab/"
    server.set_endpoint(endpoint)
    ns = await server.register_namespace("urn:warehouse:simulation")
    node = await server.nodes.objects.add_variable(ns, "Status", payload)
    async with server:
        async with Client(url=endpoint, timeout=5) as client:
            return await client.get_node(node.nodeid).read_value()


def ros2(payload):
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node("warehouse_lab")
    try:
        received = []
        topic = f"/warehouse/sim_{os.getpid()}/status"
        node.create_subscription(String, topic, lambda msg: received.append(msg.data), 1)
        tx = node.create_publisher(String, topic, 1)
        deadline = time.monotonic() + 8
        while not received:
            if time.monotonic() > deadline:
                raise TimeoutError("ROS 2 수신 시간 초과")
            tx.publish(String(data=payload))
            rclpy.spin_once(node, timeout_sec=.1)
        return received[0]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def verify(protocol, state):
    payload = json.dumps(telemetry(state), sort_keys=True)
    response = ros2(payload) if protocol == "ros2" else asyncio.run(
        {"mqtt": mqtt, "opcua": opcua}[protocol](payload))
    if response != payload:
        raise RuntimeError("수신 데이터 불일치")
    return {"protocol": protocol, "tick": state["tick"], "bytes": len(payload.encode()), "match": True}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("protocol", choices=["mqtt", "opcua", "ros2"], nargs="+")
    parser.add_argument("--state")
    args = parser.parse_args()
    if args.state:
        state = restore(args.state)
    else:
        state = create(policy="queue")
        run(state, 12)
    for protocol in args.protocol:
        print(json.dumps(verify(protocol, state)))
