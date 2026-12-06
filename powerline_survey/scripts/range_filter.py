#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Фильтр «промахов» дальномера для mavros.

Зачем: датчик VL53L1X у Clover стоит внутри collision-бокса дрона, а его
луч имеет штатный min=0.03 — на земле датчик в ~2 см от пола, луч не
достаёт и плагин отдаёт max_range (4.0).  PX4 принимает такое значение как
валидное измерение высоты, innovation-тест preflight проваливается
(«height estimate not stable»), и arm блокируется.

Узел принимает /rangefinder/raw (сырой топик датчика из нашего xacro) и
републикует в штатный /rangefinder/range только валидные измерения:
  - reading < 3.9 м (меньше max_range — реальный эхо-сигнал);
  - reading > 0.
«Промахи» (4.0) отбрасываются: на земле mavros получит молчаливый топик,
preflight height-тест не провалится, а в воздухе (выше ~7 см) дальномер
валиден непрерывно и даёт EKF2 устойчивую высоту (EKF2_HGT_MODE=2).
"""

import rospy
from sensor_msgs.msg import Range

# max_range датчика 4.0; всё, что >= порога, — «промах» луча (no-hit).
NO_HIT_THRESHOLD = 3.9


class RangeFilter(object):
    def __init__(self):
        self.dropped = 0
        self.passed = 0
        self.reported = False
        self.pub = rospy.Publisher("rangefinder/range", Range, queue_size=5)
        rospy.Subscriber("rangefinder/raw", Range, self.on_range,
                         queue_size=5)
        rospy.Timer(rospy.Duration(10.0), self.report_stats)
        rospy.loginfo("range_filter: /rangefinder/raw -> /rangefinder/range "
                      "(отбрасываются промахи >= %.1f м)", NO_HIT_THRESHOLD)

    def on_range(self, msg):
        if msg.range <= 0.0 or msg.range >= NO_HIT_THRESHOLD:
            self.dropped += 1
            if not self.reported:
                rospy.loginfo("range_filter: на земле/промах луча — "
                              "измерения не публикуются (dropped=%d)",
                              self.dropped)
                self.reported = True
            return
        self.reported = False
        self.passed += 1
        self.pub.publish(msg)

    def report_stats(self, _event):
        if self.passed or self.dropped:
            rospy.loginfo_throttle(30.0, "range_filter: passed=%d dropped=%d",
                                   self.passed, self.dropped)


def main():
    rospy.init_node("range_filter")
    RangeFilter()
    rospy.spin()


if __name__ == "__main__":
    main()