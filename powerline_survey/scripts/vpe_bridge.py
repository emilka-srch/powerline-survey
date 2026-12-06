#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VPE из ArUco-карты для PX4/EKF2 без экстраполяции TF в будущее.

Зачем этот узел вместо штатного clover/vpe_publisher:

* EKF2 в симуляторном airframe `clover` настроен на внешнюю позицию
  (EKF2_AID_MASK=26, EKF2_HGT_MODE=3): optical flow даёт только скорость,
  а высоту и абсолютную позицию должен давать vision pose.  Без него после
  короткой инициализации PX4 теряет local position и уходит в failsafe.
* Штатный vpe_publisher при `frame_id` берёт позу из TF на момент штампа
  изображения.  В Gazebo камера публикует кадры немного «впереди»
  mavros/local_position (в логе — 0.156 с), поэтому lookupTransform падает
  с ExtrapolationException и VPE не публикуется вообще.
* Здесь TF читается на `rospy.Time(0)`, то есть по последним доступным
  данным.  Поза `base_link` в `aruco_map_detected` уже содержит всю цепочку
  камера -> база, а карта ArUco в этом проекте построена прямо в мировых
  координатах Gazebo, поэтому `map -> aruco_map` — единичное статическое
  преобразование.

Узел публикует:
  * `/mavros/vision_pose/pose` (PoseStamped, frame `map`);
  * статический TF `map -> aruco_map` (identity), чтобы `/navigate` в
    `aruco_map` не зависел от задержек камеры.

Если детекция пропала, реальная поза не публикуется: PX4 некоторое время
летит по инерции и optical flow, а «замороженная» абсолютная позиция не
тянет EKF в сторону.

Инициализация на земле (аналог штатного force_init): пока нет ни свежей
детекции ArUco, ни свежего local position, публикуется нулевая поза —
EKF2 инициализируется и local position появляется ещё до взлёта, иначе
 Clover /navigate отклоняется с "No local position".  Как только local
position пошёл, нулевые позы прекращаются.
"""

import math

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped


def yaw_from_quaternion(q):
    """Курс из кватерниона (roll/pitch не важны)."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class VpeBridge(object):
    def __init__(self):
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.detected_frame = rospy.get_param("~detected_frame",
                                               "aruco_map_detected")
        self.aruco_frame = rospy.get_param("~aruco_frame", "aruco_map")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.rate = float(rospy.get_param("~rate", 30.0))
        self.max_age = float(rospy.get_param("~max_age", 0.6))
        self.yaw_only = bool(rospy.get_param("~yaw_only", True))
        self.publish_offset = bool(rospy.get_param("~publish_offset", True))
        # Фильтр правдоподобия: миссия летает на высотах до ~2 м; PnP по
        # единице маркеров при взлёте может дать мусорную позу (в логах
        # было z=14.89 и z=4.98), которая уводит EKF2 и убьёт local
        # position.  Пороги с запасом от реальной высоты миссии.
        self.max_z = float(rospy.get_param("~max_z", 3.0))
        self.max_jump = float(rospy.get_param("~max_jump", 3.0))
        self.last_pose = None
        # Задержка перед первой публикацией: дрон спавнится на z=0.3 и
        # падает; камера в этот момент ловит «настоящие» позы (z~0.3),
        # которые вперемешку с нулевой позой дают разовый сбой innovation
        # теста высоты в EKF2 — флаг pre_flt_fail_innov_height залипает и
        # arm блокируется навсегда («height estimate not stable»).  Ждём,
        # пока дрон усядется, и начинаем инициализацию на стоянке.
        self.init_delay = float(rospy.get_param("~init_delay", 6.0))
        self.start_time = rospy.Time.now().to_sec()
        self.delay_reported = False

        self.buffer = tf2_ros.Buffer(rospy.Duration(10.0))
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.publisher = rospy.Publisher("mavros/vision_pose/pose",
                                         PoseStamped, queue_size=1)
        self.static = tf2_ros.StaticTransformBroadcaster()

        self.have_fix = False
        self.lost_reported = False

        # force_init по образцу штатного clover/vpe_publisher: пока нет ни
        # детекции ArUco, ни свежего local position, публикуем нулевую позу,
        # чтобы EKF2 инициализировал local position на земле (иначе PX4
        # запрещает arm и navigate отклоняется с "No local position").
        self.local_pose_time = 0.0
        self.zero_reported = False
        # Нулевая поза публикуется НЕПРЕРЫВНО до первой реальной детекции
        # ArUco: на земле камера маркеров не видит, а при взлёте (0–0.4 м)
        # EKF2 с EKF2_HGT_MODE=3 остаётся без источника высоты —
        # local_position_valid пропадает и PX4 сажает дрон ("invalid
        # setpoints" + offboard-фейсейф).  Ноль держит высоту наблюдаемой,
        # пока дрон не поднимется достаточно, чтобы маркеры попали в кадр.
        # После первой реальной позы нули больше не публикуются — иначе
        # в полёте EKF притянется к земле при краткой потере детекции.
        self.first_fix = False
        rospy.Subscriber("mavros/local_position/pose", PoseStamped,
                         self.on_local_pose, queue_size=1)

        if self.publish_offset:
            self.broadcast_map_offset()

        period = 1.0 / max(self.rate, 1.0)
        self.timer = rospy.Timer(rospy.Duration(period), self.tick)
        rospy.loginfo("VPE bridge: %s -> %s, TF %s -> %s, %.0f Hz",
                      self.detected_frame, self.base_frame,
                      self.map_frame, self.aruco_frame, self.rate)

    def broadcast_map_offset(self):
        """Единичный статический offset map -> aruco_map.

        Карта маркеров сгенерирована в координатах мира Gazebo, поэтому
        начала координат совпадают.  Публикуем один раз (latched /tf_static).
        """
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.aruco_frame
        transform.transform.rotation.w = 1.0
        self.static.sendTransform(transform)

    def on_local_pose(self, msg):
        self.local_pose_time = msg.header.stamp.to_sec()

    def publish_zero(self):
        """Нулевая поза для инициализации EKF2 (force_init)."""
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = rospy.Time.now()
        pose.pose.orientation.w = 1.0
        self.publisher.publish(pose)
        if not self.zero_reported:
            rospy.loginfo("VPE bridge: force_init — публикация нулевой позы "
                          "для инициализации EKF2")
            self.zero_reported = True

    def tick(self, _event):
        now = rospy.Time.now()

        # до усадки дрона VPE не публикуем (см. init_delay)
        if now.to_sec() - self.start_time < self.init_delay:
            if not self.delay_reported:
                rospy.loginfo("VPE bridge: ожидание усадки дрона %.1f с "
                              "перед инициализацией EKF2", self.init_delay)
                self.delay_reported = True
            return

        try:
            tr = self.buffer.lookup_transform(self.detected_frame,
                                             self.base_frame,
                                             rospy.Time(0),
                                             rospy.Duration(0.05))
        except tf2_ros.TransformException as exc:
            if not self.lost_reported:
                rospy.logwarn_throttle(5.0,
                                       "VPE bridge: нет TF %s -> %s: %s",
                                       self.detected_frame, self.base_frame,
                                       exc)
            self.have_fix = False
            self.lost_reported = True
            if not self.first_fix:
                self.publish_zero()
            return

        age = (now - tr.header.stamp).to_sec()
        if age > self.max_age:
            if not self.lost_reported:
                rospy.logwarn("VPE bridge: поза ArUco устарела (%.2f с), "
                              "публикация приостановлена", age)
            self.have_fix = False
            self.lost_reported = True
            if not self.first_fix:
                self.publish_zero()
            return

        self.zero_reported = False

        # --- фильтр правдоподобия позы ---
        p = tr.transform.translation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            rospy.logwarn_throttle(5.0, "VPE bridge: некорректная поза ArUco"
                                   " (NaN/inf), публикация пропущена")
            self.have_fix = False
            self.lost_reported = True
            if not self.first_fix:
                self.publish_zero()
            return
        if abs(p.z) > self.max_z:
            rospy.logwarn_throttle(5.0, "VPE bridge: мусорная высота ArUco"
                                   " (%.2f м > %.1f), публикация пропущена",
                                   p.z, self.max_z)
            self.have_fix = False
            self.lost_reported = True
            if not self.first_fix:
                self.publish_zero()
            return
        if self.last_pose is not None:
            dx = p.x - self.last_pose[0]
            dy = p.y - self.last_pose[1]
            dz = p.z - self.last_pose[2]
            jump = math.sqrt(dx * dx + dy * dy + dz * dz)
            if jump > self.max_jump:
                rospy.logwarn_throttle(5.0, "VPE bridge: скачок позы ArUco"
                                       " (%.2f м > %.1f), публикация пропущена",
                                       jump, self.max_jump)
                self.have_fix = False
                self.lost_reported = True
                if not self.first_fix:
                    self.publish_zero()
                return
        # --- конец фильтра ---

        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = now
        pose.pose.position.x = tr.transform.translation.x
        pose.pose.position.y = tr.transform.translation.y
        pose.pose.position.z = tr.transform.translation.z
        q = tr.transform.rotation
        if self.yaw_only:
            # EKF2_AID_MASK=26 использует из vision только положение и курс;
            # крен/тангаж берём из IMU, чтобы ошибки solvePnP не влияли.
            yaw = yaw_from_quaternion(q)
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
        else:
            pose.pose.orientation = q
        self.publisher.publish(pose)

        if not self.have_fix:
            rospy.loginfo("VPE bridge: первая поза (%.2f, %.2f, %.2f)",
                          pose.pose.position.x, pose.pose.position.y,
                          pose.pose.position.z)
        self.have_fix = True
        self.lost_reported = False
        self.first_fix = True
        self.last_pose = (p.x, p.y, p.z)


def main():
    rospy.init_node("vpe_bridge")
    VpeBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
