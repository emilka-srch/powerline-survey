#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Чистый вывод /insulators в терминал для видеоотчёта.

rostopic echo экранирует не-ASCII-символы payload'а в \\xNN-последовательности
и в кадре видео это нечитабельно. Этот дисплей печатает только изменившийся
JSON (без stamp-шума) в нормальном UTF-8.
"""

import json

import rospy
from std_msgs.msg import String

_last = None


def on_insulators(msg):
    global _last
    try:
        data = json.loads(msg.data)
        data.pop("stamp", None)
        text = json.dumps(data, ensure_ascii=False, indent=1)
    except Exception:
        text = msg.data
    if text != _last:
        _last = text
        print(text, flush=True)


rospy.init_node("ins_display")
rospy.Subscriber("/insulators", String, on_insulators, queue_size=2)
rospy.spin()