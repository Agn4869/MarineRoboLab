# -*- coding: utf-8 -*-
# Copyright 2026 WangHR
# Licensed under the MIT License.

"""定时发送固定的 0361 油门、舵角和翻斗指令."""

import json
import time

import paho.mqtt.client as mqtt


# ==================== 只需要修改这里 ====================

# 船端 MQTT 地址。局域网测试使用 192.168.3.123:2883。
MQTT_HOST = '192.168.3.123'
MQTT_PORT = 2883
MQTT_TOPIC = '0361'

# 每秒发送次数。必须持续发送，建议保持 10 Hz。
SEND_HZ = 10.0

# 油门范围：0～100。
ACC_L = 25.0
ACC_R = 25.0

# 舵角范围：-100～100，左负右正。
RUDDER_L = 0.0
RUDDER_R = 0.0

# 翻斗范围：-100～100。
TIP_BUCKET_L = 0.0
TIP_BUCKET_R = 0.0

# ========================================================


def main():
    """连接 MQTT，并持续发送固定控制指令."""
    command = {
        'accL': ACC_L,
        'accR': ACC_R,
        'rudderL': RUDDER_L,
        'rudderR': RUDDER_R,
        'tipBuckL': TIP_BUCKET_L,
        'tipBuckR': TIP_BUCKET_R,
    }
    stop_command = {
        'accL': 0,
        'accR': 0,
        'rudderL': 0,
        'rudderR': 0,
        'tipBuckL': 0,
        'tipBuckR': 0,
    }

    payload = json.dumps(command, separators=(',', ':'))
    stop_payload = json.dumps(stop_command, separators=(',', ':'))

    try:
        client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id='fixed-0361-sender',
        )
    except AttributeError:
        client = mqtt.Client(client_id='fixed-0361-sender')

    client.connect(MQTT_HOST, MQTT_PORT, keepalive=30)
    client.loop_start()

    print(f'已连接 MQTT：{MQTT_HOST}:{MQTT_PORT}')
    print(f'发送主题：{MQTT_TOPIC}')
    print(f'控制指令：{payload}')
    print('按 Ctrl+C 停止。')

    count = 0
    try:
        while True:
            client.publish(MQTT_TOPIC, payload, qos=1)
            count += 1
            print(f'\r已发送 {count} 条', end='', flush=True)
            time.sleep(1.0 / SEND_HZ)
    except KeyboardInterrupt:
        print('\n正在发送停止指令……')
        for _ in range(3):
            client.publish(
                MQTT_TOPIC,
                stop_payload,
                qos=1,
            ).wait_for_publish()
            time.sleep(0.05)
    finally:
        client.loop_stop()
        client.disconnect()
        print('已停止。')


if __name__ == '__main__':
    main()
