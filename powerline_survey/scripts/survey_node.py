#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Автономный облёт ЛЭП: поиск опор, распознавание изоляторов, отчёт.

Нода не читает ни world-файл, ни reference.json: единственный источник
информации о мире — камера и бортовые датчики.  Позиция берётся из
aruco_map (TF), при отсутствии — из mavros/local_position/pose.

Публикует:
  /insulators        std_msgs/String   JSON с результатами обследования
  /survey/markers    visualization_msgs/MarkerArray

Слушает:
  /survey/command    std_msgs/String   start | pause | resume | land | kill
  /front_camera/image_raw, /front_camera/camera_info
"""

import json
import math
import os
import shutil
import sys
import threading
import time
from collections import deque

import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, Twist
from visualization_msgs.msg import Marker, MarkerArray

try:
    from cv_bridge import CvBridge, CvBridgeError
except ImportError:  # pragma: no cover - only when ROS is missing
    CvBridge = None

    class CvBridgeError(Exception):
        pass

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vision  # noqa: E402

try:
    from clover.srv import Navigate, NavigateRequest, GetTelemetry
except ImportError:  # pragma: no cover
    Navigate = NavigateRequest = GetTelemetry = None

try:
    from mavros_msgs.srv import CommandBool, SetMode
except ImportError:  # pragma: no cover
    CommandBool = None


# Высота поиска выше проводов (не выше 1.05 м) и верхушек опор (1.5 м):
# ArUco-камера видит достаточно маркеров, а маршрут не пересекает ЛЭП.
SEARCH_Z = 1.90
# Осмотр — спереди опоры. Высота поднята 0.8 -> 1.6 м: на 0.8-1.2 м нижняя
# камера видит лишь 2-4 ArUco-маркера (пятно обзора ~1.6-2.4 м) плюс опора
# закрывает часть — оценщик карты теряет лок, и поза ArUco «умирает» во
# время осмотра (сценарии срыва pylon_0/pylon_1). На 1.6 м маркеров 4-7,
# табличка (~24° ниже оси, короткая сторона ~15.5 px > порога 14) и
# изоляторы (у оси) остаются в поле зрения фронтальной камеры, а спуск
# стал плавным (1.9 -> 1.6 м)
INSPECT_Z = 1.60
TAKEOFF_Z = SEARCH_Z
INSPECT_RANGE = 2.2      # расстояние до центра опоры при осмотре
LOOKS = 4                # камера 120°, четырёх курсов хватает на полный круг
                         # с запасом: табличка гарантированно попадает в центр
                         # кадра хотя бы на одном курсе
CAMERA_OFFSET = (0.06, 0.0, 0.03)  # передняя камера в системе base_link
MAX_TOWERS = 3
PLATE_SIZE = vision.PLATE_SIZE
STATE_BY_COLOR = vision.STATE_BY_COLOR
COLOR_BY_STATE = {"ok": "black", "wear": "brown", "defect": "red"}


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def median(values):
    values = sorted(values)
    if not values:
        return None
    return values[len(values) // 2]


class SurveyNode(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.bridge = CvBridge()
        self.camera = vision.CameraModel(640, 480, 2.0 * math.pi / 3.0)

        self.state = "idle"
        self.complete = False
        self.pose = None
        self.pose_time = 0.0
        self.pose_source = "none"
        self.local_pose = None
        self.local_time = 0.0
        self.last_nav_pose = None     # последняя правдоподобная поза ArUco
        self.nav_frame_id = None      # фиксируется один раз после взлёта
        self.towers = []
        self.log_lines = deque(maxlen=40)
        self.command_note = ""

        self.frames = deque(maxlen=60)        # найденные таблички при поиске
        self.class_frames = deque(maxlen=60)  # кадры классификации
        self.last_class_positions = []        # позиции таблички из кадров осмотра
        self.last_class_found = 0             # кадров с изоляторами в последнем осмотре
        # отладочное сохранение кадров осмотра (параметр ~debug_dir)
        self.debug_dir = rospy.get_param("~debug_dir", "")
        if self.debug_dir:
            # чистим кадры прошлого прогона: свалка старых файлов путала
            # offline-разбор
            shutil.rmtree(self.debug_dir, ignore_errors=True)
        self.last_debug_save = 0.0
        self.debug_count = 0
        self.last_process = 0.0
        self.last_frame_stamp = 0.0

        self.pause_event = threading.Event()
        self.abort_event = threading.Event()
        self.start_event = threading.Event()
        self.landed_event = threading.Event()
        self.kill_requested = False

        self.autostart = rospy.get_param("~autostart", True)
        self.speed = rospy.get_param("~speed", 0.6)
        self.start_delay = float(rospy.get_param("~start_delay", 4.0))

        self.bridge_ready = CvBridge is not None
        self.nav = None
        self.land_srv = None
        self.release_srv = None
        self.arming_srv = None
        self.get_telemetry_srv = None

        self._init_tf()

        rospy.Subscriber("/front_camera/image_raw", Image, self.on_image,
                         queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber("/front_camera/camera_info", CameraInfo,
                         self.on_camera_info, queue_size=1)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                         self.on_local_pose, queue_size=1)
        rospy.Subscriber("/survey/command", String, self.on_command, queue_size=5)

        self.ins_pub = rospy.Publisher("/insulators", String, queue_size=2, latch=True)
        self.marker_pub = rospy.Publisher("/survey/markers", MarkerArray,
                                          queue_size=2, latch=True)
        rospy.Timer(rospy.Duration(1.0), self.publish_state)

        # watchdog восстановления: при долгой смерти позы ArUco оценщик
        # не может заново захватить карту, пока дрон висит неподвижно —
        # нужен параллакс. Velocity-setpoint'ы не требуют TF и работают
        # при мёртвой позе: поднимаем дрон на ~1 м и ждём re-lock
        self.vel_pub = rospy.Publisher(
            "/mavros/setpoint_velocity/cmd_vel_unstamped", Twist,
            queue_size=2)
        self.pose_dead_since = None
        self.last_recovery = 0.0
        rospy.Timer(rospy.Duration(5.0), self._pose_watchdog)

        self.worker = threading.Thread(target=self.mission, name="mission")
        self.worker.daemon = True
        self.worker.start()

    # ------------------------------------------------------------------ tf
    def _init_tf(self):
        self.tf_buffer = None
        self.tf_listener = None
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        except Exception as exc:  # pragma: no cover
            rospy.logwarn("TF недоступен: %s", exc)

    def current_pose(self):
        now = rospy.Time.now().to_sec()
        with self.lock:
            nav_frame = self.nav_frame_id
        # 1) ArUco map -> base_link: точные глобальные координаты.
        #    Если миссия уже выбрала локальную систему (карта не была видна
        #    при взлёте), ArUco больше не подмешивается: иначе одни и те же
        #    числа означали бы разные точки.
        if nav_frame != "map" and self.tf_buffer is not None:
            try:
                tr = self.tf_buffer.lookup_transform("aruco_map", "base_link",
                                                     rospy.Time(0), rospy.Duration(0.05))
                t = tr.transform.translation
                yaw = yaw_from_quaternion(tr.transform.rotation)
                # Фильтр правдоподобия TF: PnP по единице маркеров при
                # взлёте/набегах может дать мусорную позу (z до 15 м),
                # которая уведёт и навигацию, и детекцию изоляторов.
                # Миссия летает на высотах до ~2 м.
                plausible = (-0.5 < t.z < 3.0 and
                             all(math.isfinite(v) for v in (t.x, t.y, t.z)))
                if plausible and self.last_nav_pose is not None:
                    dx = t.x - self.last_nav_pose[0]
                    dy = t.y - self.last_nav_pose[1]
                    dz = t.z - self.last_nav_pose[2]
                    if math.sqrt(dx * dx + dy * dy + dz * dz) > 3.0:
                        plausible = False
                if plausible:
                    with self.lock:
                        self.pose = (t.x, t.y, t.z, yaw)
                        self.pose_time = now
                        self.pose_source = "aruco_map"
                        self.last_nav_pose = (t.x, t.y, t.z)
                    return self.pose
            except Exception:
                pass
        if nav_frame == "aruco_map":
            # не смешиваем aruco_map с PX4 local position
            return None
        # 2) PX4 local position: запасной источник при потере карты
        with self.lock:
            if self.local_pose is not None and now - self.local_time < 1.5:
                self.pose = self.local_pose
                self.pose_time = now
                self.pose_source = "local_position"
                return self.pose
        return None

    def on_local_pose(self, msg):
        p = msg.pose.position
        yaw = yaw_from_quaternion(msg.pose.orientation)
        with self.lock:
            self.local_pose = (p.x, p.y, p.z, yaw)
            self.local_time = rospy.Time.now().to_sec()

    def pose_matches_frame(self):
        """True when current_pose() is expressed in the fixed navigation frame.

        A brief loss of the ArUco map makes current_pose() fall back to PX4
        local position, whose origin differs from aruco_map.  Mixing the two
        would corrupt all detections, so such frames are simply ignored.
        """
        with self.lock:
            source = self.pose_source
            nav_frame = self.nav_frame_id
        if nav_frame == "aruco_map":
            return source == "aruco_map"
        if nav_frame == "map":
            return source == "local_position"
        return True

    # -------------------------------------------------------------- topics
    def on_camera_info(self, msg):
        with self.lock:
            self.camera.from_camera_info(msg)

    def on_image(self, msg):
        if not self.bridge_ready:
            return
        now = rospy.Time.now().to_sec()
        with self.lock:
            state = self.state
        # обработка кадров: 0.09 с — проверенный режим (8-17 кадров с
        # изоляторами на осмотр → медиана центра 0.05-0.18 м). Экономия
        # 0.18 с на осмотре резала кадры до 3 и выводила координаты
        # за допуск 0.2 м — откачены
        if now - self.last_process < 0.09:
            return
        if state not in ("searching", "inspecting"):
            return
        # На поиске нужна точная поза в aruco_map, чтобы перевести табличку
        # в мировые координаты.  При осмотре классификация идёт по картинке
        # и поза не нужна: на высоте 0.4 м нижняя камера может временно
        # потерять маркеры, и это не должно ломать распознавание.
        pose = None
        if state == "searching":
            pose = self.current_pose()
            if pose is None or not self.pose_matches_frame():
                return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError:
            return
        self.last_process = now
        self.last_frame_stamp = msg.header.stamp.to_sec()

        # отладка: сохранение ВСЕХ кадров фазы осмотра на диск
        # (параметр ~debug_dir), чтобы offline разобрать, что видит камера
        if self.debug_dir and cv2 is not None and state == "inspecting" and \
                now - self.last_debug_save > 0.5:
            self.last_debug_save = now
            try:
                os.makedirs(self.debug_dir, exist_ok=True)
                cv2.imwrite(os.path.join(self.debug_dir,
                                         "insp_%04d.png" % self.debug_count), bgr)
                self.debug_count += 1
            except Exception:
                pass
        plate = vision.detect_blue_plate(bgr)
        if plate is None:
            return
        if state == "searching":
            # Табличка мельче ~12 px даёт шумную Quad-контуру: IPPE по ней
            # ошибается на метры, и ложные кандидаты уводили осмотр не к
            # опоре. Такие кадры отбрасываются, кандидат строится только
            # по достаточно крупным детекциям.
            apparent = max(plate.get("w", 0.0), plate.get("h", 0.0))
            if apparent < 14.0:
                return
            estimate = vision.plate_to_world(plate, self.camera, pose, PLATE_SIZE,
                                             camera_offset=CAMERA_OFFSET)
            if estimate is not None:
                with self.lock:
                    self.frames.append((now, estimate))
            return
        # state == "inspecting"
        blobs = vision.detect_insulators(bgr)
        found = vision.assign_numbers(plate, blobs)
        estimate = None
        if pose is None:
            pose = self.current_pose()
        if pose is not None and self.pose_matches_frame():
            estimate = vision.plate_to_world(plate, self.camera, pose, PLATE_SIZE,
                                             camera_offset=CAMERA_OFFSET)
        apparent = min(float(plate.get("w", 0.0)), float(plate.get("h", 0.0)))
        with self.lock:
            self.class_frames.append((now, estimate, found, apparent))

    # ------------------------------------------------------------- commands
    def on_command(self, msg):
        command = msg.data.strip().lower()
        rospy.loginfo("Команда: %s", command)
        if command in ("start", "старт"):
            self.command_note = "получен старт"
            self.start_event.set()
            self.pause_event.clear()
        elif command in ("pause", "пауза"):
            self.command_note = "пауза"
            self.pause_event.set()
        elif command in ("resume", "продолжить"):
            self.command_note = "продолжение"
            self.pause_event.clear()
        elif command in ("land", "посадка"):
            self.command_note = "посадка"
            self.abort_event.set()
            self.pause_event.clear()
        elif command in ("kill", "стоп"):
            self.command_note = "KILL"
            self.abort_event.set()
            self.pause_event.clear()
            self.kill()
        else:
            self.command_note = "неизвестная команда: " + command

    def kill(self):
        with self.lock:
            self.state = "killed"
            self.kill_requested = True
        self.landed_event.set()
        threading.Thread(target=self._disarm, name="kill").start()

    def _disarm(self):
        # Clover does not expose /set_mode: release offboard control, then
        # cut the motors through MAVROS.
        try:
            if self.release_srv is not None:
                rospy.wait_for_service("/release", timeout=1.0)
                self.release_srv()
        except Exception as exc:
            rospy.logwarn("release: %s", exc)
        try:
            if self.arming_srv is not None:
                rospy.wait_for_service("/mavros/cmd/arming", timeout=2.0)
                self.arming_srv(False)
        except Exception as exc:
            rospy.logwarn("disarm: %s", exc)

    # -------------------------------------------------------------- helpers
    def log(self, text):
        rospy.loginfo(text)
        with self.lock:
            self.log_lines.append(text)

    def set_state(self, state):
        with self.lock:
            self.state = state
        rospy.loginfo("Состояние: %s", state)

    def wait_if_paused(self):
        while self.pause_event.is_set() and not self.abort_event.is_set() and not rospy.is_shutdown():
            rospy.sleep(0.2)

    def wait_pose(self, timeout=15.0):
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            if self.current_pose() is not None:
                return True
            rospy.sleep(0.3)
        return False

    def wait_local_height(self, timeout=15.0):
        """Дождаться свежей оценки высоты от EKF (vision pose уже идёт)."""
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            with self.lock:
                pose = self.local_pose
                stamp = self.local_time
            if pose is not None and now - stamp < 1.0:
                z = pose[2]
                if math.isfinite(z) and -0.5 < z < 5.0:
                    return True
            rospy.sleep(0.2)
        return False

    def wait_services(self, timeout=20.0):
        names = ["/navigate", "/land", "/get_telemetry"]
        for name in names:
            try:
                rospy.wait_for_service(name, timeout=timeout)
            except rospy.ROSException:
                self.log("Сервис не найден: " + name)
                return False
        try:
            self.nav = rospy.ServiceProxy("/navigate", Navigate)
            self.land_srv = rospy.ServiceProxy("/land", Trigger)
            if GetTelemetry is not None:
                self.get_telemetry_srv = rospy.ServiceProxy("/get_telemetry", GetTelemetry)
            # вспомогательные сервисы: без них миссия тоже выполнима
            try:
                rospy.wait_for_service("/release", timeout=3.0)
                self.release_srv = rospy.ServiceProxy("/release", Trigger)
            except rospy.ROSException:
                self.release_srv = None
            if CommandBool is not None:
                try:
                    rospy.wait_for_service("/mavros/cmd/arming", timeout=5.0)
                    self.arming_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
                except rospy.ROSException:
                    self.arming_srv = None
        except Exception as exc:
            self.log("Не удалось подключить сервисы: {}".format(exc))
            return False
        return True

    def nav_frame(self):
        """Coordinate frame used for the coordinates passed to /navigate.

        The frame is latched once after take-off.  Switching it on the fly
        would make the same numeric coordinates mean different places.
        """
        with self.lock:
            frame = self.nav_frame_id
        return frame or "map"

    def wait_target(self, tolerance=0.25, yaw_tolerance=0.25, timeout=20.0):
        """Clover's /navigate is non-blocking: wait until the setpoint is reached.

        Дедлайн считается по времени СИМУЛЯЦИИ (rospy.Time.now при
        use_sim_time): в VM real-time factor < 1, и wall-таймаут в 45 с
        соответствует всего ~20 с симуляции — дрон не успевает долететь
        до точки, и миссия сыпется фейсейфом.
        """
        if self.get_telemetry_srv is None or GetTelemetry is None:
            rospy.sleep(1.0)
            return True
        deadline = rospy.Time.now().to_sec() + timeout
        while not rospy.is_shutdown() and rospy.Time.now().to_sec() < deadline:
            if self.abort_event.is_set():
                return False
            try:
                telem = self.get_telemetry_srv(frame_id="navigate_target")
            except rospy.ServiceException:
                rospy.sleep(0.2)
                continue
            distance = math.sqrt(telem.x ** 2 + telem.y ** 2 + telem.z ** 2)
            if not (math.isfinite(telem.x) and math.isfinite(telem.y)
                    and math.isfinite(telem.z)):
                rospy.sleep(0.2)
                continue
            dyaw = abs(wrap(telem.yaw)) if math.isfinite(telem.yaw) else 0.0
            if distance < tolerance and dyaw < yaw_tolerance:
                return True
            rospy.sleep(0.2)
        self.log("Цель не достигнута за {:.0f} с".format(timeout))
        return False

    def navigate(self, x, y, z, yaw, frame_id=None, auto_arm=True,
                 wait=True, tolerance=0.25, timeout=20.0, attempts=3):
        if self.nav is None or self.abort_event.is_set():
            return False
        frame = frame_id if frame_id is not None else self.nav_frame()
        # гейт правдоподобия: в кадре aruco_map setpoint трансформируется
        # через TF оценщика карты — не даём мусорному TF увести дрон
        if frame == "aruco_map" and not self.wait_plausible_pose(8.0):
            self.log("navigate пропущен: поза ArUco не стала правдоподобной")
            return False
        req = NavigateRequest()
        req.frame_id = frame
        req.x = float(x)
        req.y = float(y)
        req.z = float(z)
        req.yaw = float(wrap(yaw))
        req.speed = float(self.speed)
        req.auto_arm = bool(auto_arm)
        response = None
        for attempt in range(max(1, attempts)):
            if self.abort_event.is_set():
                return False
            if attempt:
                self.log("navigate: повтор {}/{} в {} (карта могла пропасть)"
                         .format(attempt + 1, attempts, frame))
                rospy.sleep(0.8)
            try:
                response = self.nav(req)
            except rospy.ServiceException as exc:
                self.log("navigate: {}".format(exc))
                response = None
                continue
            if response.success:
                break
            self.log("navigate не выполнен: {}".format(response.message))
        if response is None or not response.success:
            return False
        if wait:
            return self.wait_target(tolerance=tolerance, timeout=timeout)
        return True

    # ------------------------------------------------------------- mission
    def search_path(self, half=6.0, step=2.5):
        points = []
        # центральние полосы сгущены (шаг 2 м вместо 4): у каждой опоры
        # должно быть 1-3 точки схода в зоне фронтального обзора таблички
        # (нормаль таблицы смотрит в «лицевую» сторону опоры).
        # Крайняя полоса y=+half убрана: в дальнем углу она не даёт
        # полезных ракурсов, а длинный вылет там нагружал оценщик карты
        ys = [-half, -half / 3.0, half / 3.0, 2.0 * half / 3.0]
        xs = []
        value = -half
        while value <= half + 1e-6:
            xs.append(round(value, 3))
            value += step
        for index, y in enumerate(ys):
            lane = xs if index % 2 == 0 else list(reversed(xs))
            for x in lane:
                points.append((x, y))
        return points

    def wait_map_frame(self, timeout=12.0):
        """Ждать свежую детекцию ArUco-карты (aruco_map_detected -> base_link).

        Дедлайн по времени симуляции (см. wait_target)."""
        if self.tf_buffer is None:
            return False
        deadline = rospy.Time.now().to_sec() + timeout
        while rospy.Time.now().to_sec() < deadline and not rospy.is_shutdown():
            try:
                tr = self.tf_buffer.lookup_transform(
                    "aruco_map_detected", "base_link",
                    rospy.Time(0), rospy.Duration(0.05))
                age = (rospy.Time.now() - tr.header.stamp).to_sec()
                if age <= 0.8:
                    return True
            except Exception:
                pass
            rospy.sleep(0.3)
        return False

    def ensure_search_altitude(self):
        """Подняться обратно на высоту поиска, если остались ниже.

        После осмотра дрон может остаться на 0.4 м, где нижняя камера не
        видит маркеры (пятно обзора меньше маркера) — поза навигации
        недоступна и гейт правдоподобия блокирует все точки маршрута.
        """
        with self.lock:
            lz = self.local_pose[2] if self.local_pose else None
        if lz is not None and lz < SEARCH_Z - 0.7:
            self.log("Подъём на высоту поиска: z=%.2f" % lz)
            self.navigate(0.0, 0.0, SEARCH_Z - lz, 0.0, frame_id="body",
                          tolerance=0.3, timeout=25.0, auto_arm=False)

    def wait_plausible_pose(self, timeout=4.0):
        """Ждать правдоподобную позу ArUco перед выдачей setpoint.

        Оценщик карты (aruco_map nodelet) при размытии кадра/резком наборе
        высоты может отдать мусорный TF (в логах z до 15 м).  simple_offboard
        трансформирует через этот TF каждый offboard-setpoint, поэтому
        мусорный TF уводит дрон прямо в полёте.  current_pose() уже отдаёт
        None для правдоподобия-фильтра; ждём, пока TF снова станет осмысленным.
        """
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            if self.abort_event.is_set():
                return False
            if self.current_pose() is not None:
                return True
            rospy.sleep(0.3)
        return False

    def _pose_watchdog(self, _event):
        """Recovery-подъём при долгой смерти позы ArUco.

        Оценщик карты не может заново захватить маркеры, пока дрон висит
        неподвижно (нужен параллакс), а навигация заблокирована гейпом
        правдоподобия — порочный круг. Velocity-setpoint'ы PX4 не требуют
        TF и работают при мёртвой позе: поднимаем дрон на ~1 м, ждём
        re-lock, кулдаун 30 с.
        """
        with self.lock:
            state = self.state
            lz = self.local_pose[2] if self.local_pose else None
        if state not in ("searching", "inspecting") or lz is None or lz < 0.5:
            self.pose_dead_since = None
            return
        if self.current_pose() is not None:
            self.pose_dead_since = None
            return
        now = rospy.Time.now().to_sec()
        if self.pose_dead_since is None:
            self.pose_dead_since = now
            return
        dead = now - self.pose_dead_since
        if dead < 20.0 or lz >= 2.6 or now - self.last_recovery < 30.0:
            return
        self.last_recovery = now
        rospy.loginfo("Watchdog: поза ArUco мертва %.0f с, z=%.2f — "
                      "recovery-подъём", dead, lz)
        try:
            if rospy.wait_for_service("/mavros/set_mode", timeout=2.0):
                rospy.ServiceProxy("/mavros/set_mode", SetMode)("OFFBOARD")
        except Exception as exc:
            rospy.logwarn("Watchdog: set_mode OFFBOARD: %s", exc)
        t_end = now + 4.0
        while rospy.Time.now().to_sec() < t_end and not rospy.is_shutdown():
            twist = Twist()
            twist.linear.z = 0.25
            self.vel_pub.publish(twist)
            rospy.sleep(0.1)

    def wait_ekf_stable(self, hold=3.0, timeout=30.0):
        """Ждать стабилизацию EKF2 перед взлётом.

        PX4 отказывает в arm, пока оценщик не сошёлся
        ("velocity invalid" / "position invalid").  Нулевая поза от
        vpe_bridge инициализирует позицию сразу, но скорости/позиция
        требуют нескольких секунд.  Возвращает True, если локальная поза
        была свежей непрерывно не менее `hold` секунд.
        """
        deadline = time.time() + timeout
        stable_since = None
        while time.time() < deadline and not rospy.is_shutdown():
            with self.lock:
                local_time = self.local_time
            fresh = (local_time > 0.0 and
                     rospy.Time.now().to_sec() - local_time < 1.0)
            if fresh:
                if stable_since is None:
                    stable_since = time.time()
                elif time.time() - stable_since >= hold:
                    self.log("EKF стабилизирован: local position стабильна")
                    return True
            else:
                stable_since = None
            rospy.sleep(0.3)
        self.log("EKF не стабилизирован за {:.0f} с, пробую взлёт".format(timeout))
        return False

    def run_mission(self):
        self.set_state("takeoff")
        # Ждём сходимость EKF2 (иначе arm отклоняется как "velocity/position
        # invalid"), затем штатный взлёт Clover: navigate в осевой системе
        # base_link с auto_arm.  vpe_bridge инициализирует EKF2 нулевой
        # позой (force_init), simple_offboard сам переключает режим и
        # армится; attempts=6 переживает медленный arm после загрузки.
        self.wait_ekf_stable()
        # таймаут с запасом: камеры в VM работают на ~6 Гц, детекция может
        # пропадать на секунды, телеметрия (TF) иногда отстаёт — набор
        # высоты физически быстрый, но подтверждение цели должно переживать
        # провалы
        if not self.navigate(0.0, 0.0, TAKEOFF_Z, 0.0, frame_id="body",
                             auto_arm=True, tolerance=0.25, attempts=6,
                             timeout=45.0):
            self.log("Взлёт не удался, миссия остановлена")
            self.safe_land()
            return
        self.log("Взлёт выполнен")
        if self.wait_map_frame(12.0):
            self.log("Карта ArUco распознана, координаты в aruco_map")
        else:
            self.log("Карта ArUco пропала после взлёта, продолжаю в aruco_map")
        # Кадр фиксируется один раз: map -> aruco_map статический identity,
        # поэтому координаты не меняют смысл при краткой потере маркеров.
        with self.lock:
            self.nav_frame_id = "aruco_map"
        self.current_pose()
        self.set_state("searching")

        points = self.search_path()
        for index, (x, y) in enumerate(points):
            if self.abort_event.is_set():
                break
            self.wait_if_paused()
            if self.abort_event.is_set():
                break
            # курс по направлению движения
            if index + 1 < len(points):
                nx, ny = points[index + 1]
                travel_yaw = math.atan2(ny - y, nx - x)
            else:
                travel_yaw = 0.0
            self.ensure_search_altitude()
            # пролёт до 12 м при скорости 0.6 м/с занимает ~20 с — таймаут
            # с запасом, иначе точка «не достигается» и осмотр не начинается
            self.navigate(x, y, SEARCH_Z, travel_yaw, tolerance=0.35,
                          timeout=45.0)

            for look in range(LOOKS):
                if self.abort_event.is_set():
                    break
                self.wait_if_paused()
                # Остановиться и осмотреться по сторонам.  Повторный navigate
                # в ту же точку нужен только для смены курса.
                # auto_arm=False: дрон уже в воздухе; с auto_arm при нулевой
                # дистанции (поворот на месте) getNavigateSetpoint выдаёт
                # NaN-setpoint'ы (0/0 при wait_armed) и спамит TF_NAN_INPUT
                self.navigate(x, y, SEARCH_Z, look * 2.0 * math.pi / LOOKS,
                              tolerance=0.45, timeout=8.0, auto_arm=False)
                # каждый новый взгляд начинает набор кадров с нуля
                with self.lock:
                    self.frames.clear()
                # пауза для съёма кадров: дрон неподвижен, детекция стабильнее.
                # 3 с дают больше выборок для медианы кандидата (камеры ~6 Гц)
                rospy.sleep(3.0)
                candidate = self.candidate()
                if candidate is not None:
                    self.set_state("inspecting")
                    self.inspect(candidate)
                    with self.lock:
                        killed = self.kill_requested
                    if not killed and not self.abort_event.is_set():
                        self.set_state("searching")
                    with self.lock:
                        if len(self.towers) >= MAX_TOWERS:
                            break
            with self.lock:
                if len(self.towers) >= MAX_TOWERS:
                    self.log("Найдены все {} опоры, возвращаюсь".format(MAX_TOWERS))
                    break

        with self.lock:
            killed = self.kill_requested
        if killed:
            self.log("Аварийный стоп: миссия прервана")
            return
        self.set_state("returning")
        self.navigate(0.0, 0.0, SEARCH_Z, 0.0, timeout=45.0)
        self.safe_land()

    def safe_land(self):
        if self.kill_requested or self.landed_event.is_set():
            return
        self.set_state("landing")
        try:
            response = self.land_srv()
            self.log("Посадка: {}".format(response.message))
        except Exception as exc:
            self.log("Посадка не удалась: {}".format(exc))
        self.set_state("landed")
        with self.lock:
            self.complete = True
        self.landed_event.set()

    def mission(self):
        rospy.sleep(3.0)
        if not self.wait_pose(15.0):
            self.log("Нет данных о позиции, жду...")
        if not self.wait_services(30.0):
            self.set_state("error")
            return
        self.log("Сервисы Clover доступны")

        if not self.autostart:
            self.set_state("idle")
            self.log("Ожидаю команду start")
            self.start_event.wait()
        else:
            self.start_event.set()
        if rospy.is_shutdown():
            return
        if self.start_delay > 0.0:
            # Дать Gazebo/PX4/EKF подняться и появиться первым кадрам карты.
            self.log("Пауза {:.1f} с перед взлётом".format(self.start_delay))
            rospy.sleep(self.start_delay)
            if rospy.is_shutdown():
                return
        # На земле нисходящая камера в ~3 см от поля маркеров, поэтому
        # распознать их до взлёта невозможно и ждать детекции бессмысленно.
        # Высоту для EKF даёт нисходящий дальномер (EKF2_HGT_MODE=2
        # выставляется узлом ekf_setup), абсолютную позу из ArUco
        # подхватим уже в воздухе, как только маркеры окажутся в кадре.
        with self.lock:
            self.nav_frame_id = "aruco_map"
        self.run_mission()

    # ---------------------------------------------------------- perception
    def candidate(self):
        now = rospy.Time.now().to_sec()
        pose = self.current_pose()
        if pose is None or not self.pose_matches_frame():
            return None
        with self.lock:
            # окно 4 с вместо 2: больше выборок медианы — меньше шум
            # координат центра опоры (допуск задачи 0.2 м)
            recent = [(t, e) for (t, e) in self.frames if now - t <= 4.0]
            known = [(tower["x"], tower["y"]) for tower in self.towers]
        if len(recent) < 5:
            return None
        mx = median([e[0] for _, e in recent])
        my = median([e[1] for _, e in recent])
        # радиус 0.35 м и не менее 5 выборок: координаты центра должны быть
        # согласованы, иначе медиана ловит шум (допуск задачи 0.2 м)
        inliers = [e for _, e in recent
                   if math.hypot(e[0] - mx, e[1] - my) <= 0.35]
        if len(inliers) < 5:
            return None
        mx = median([e[0] for e in inliers])
        my = median([e[1] for e in inliers])
        distance = math.hypot(pose[0] - mx, pose[1] - my)
        if distance < 1.2 or distance > 5.0:
            return None
        for kx, ky in known:  # эта опора уже обследована
            if math.hypot(kx - mx, ky - my) < 1.3:
                return None
        # устойчивое среднее азимута внешней нормали таблички
        nx = median([math.cos(e[4]) for e in inliers])
        ny = median([math.sin(e[4]) for e in inliers])
        if math.hypot(nx, ny) < 0.3:
            return None
        return (mx, my, len(inliers), math.atan2(ny, nx))

    def classify_here(self, tower_x, tower_y, normal_yaw, distance):
        # Подлетаем спереди: вдоль внешней нормали таблички, лицом к опоре.
        # На высоте осмотра поза может быть недоступна (нижняя камера видит
        # слишком мало маркеров), поэтому координаты уже известны из поиска,
        # а для классификации достаточно самого изображения.
        vx = tower_x + math.cos(normal_yaw) * distance
        vy = tower_y + math.sin(normal_yaw) * distance
        yaw = math.atan2(tower_y - vy, tower_x - vx)
        # Явное снижение по оси body, затем горизонтальный подвод к опоре.
        # Одиночный navigate в aruco_map на снижение иногда не выполнялся:
        # дрон оставался на SEARCH_Z и снимал опору сверху — табличка видна
        # ребром и не детектится (кадры осмотра пустые).
        self.navigate(0.0, 0.0, -(SEARCH_Z - INSPECT_Z), 0.0,
                      frame_id="body", tolerance=0.3, timeout=25.0,
                      auto_arm=False)
        with self.lock:
            lz = self.local_pose[2] if self.local_pose else None
        self.log("Осмотр: z после снижения: {}".format(
            "{:.2f}".format(lz) if lz is not None else "n/a"))
        if not self.navigate(vx, vy, INSPECT_Z, yaw, tolerance=0.3,
                             timeout=25.0, auto_arm=False):
            if self.abort_event.is_set():
                return None
            # команда могла быть принята, но wait_target не дождался —
            # всё равно пробуем снять кадры
            self.log("Осмотр: цель не подтверждена, снимаю кадры")
        rospy.sleep(1.0)
        with self.lock:
            self.class_frames.clear()
        # Оборот на 360°: нормаль таблички с поиска может быть неверна, и
        # дрон оказывается не с лицевой стороны (кадры пустые). Плавный
        # разворот гарантирует, что табличка попадёт в кадр на одном из
        # курсов; в class_frames попадают только кадры с распознанной
        # табличкой, поэтому съём идёт лишь с лицевой стороны.
        # 10 курсов по 36° с паузой 1.4 с: больше кадров с табличкой —
        # устойчивее голосование изоляторов и точнее медиана центра.
        # Если поза ArUco умерла (на высоте осмотра нижняя камера видит
        # всего 2-3 маркера и оценщик теряет лок), sweep прерываем:
        # вслепую крутиться бессмысленно, а гейп inspect() поднимет
        # дрон и дождётся восстановления
        sweep_steps = 10
        for k in range(sweep_steps):
            if self.abort_event.is_set():
                break
            if not self.wait_plausible_pose(8.0):
                self.log("Осмотр: sweep прерван, поза ArUco недоступна")
                break
            heading = yaw + 2.0 * math.pi * k / sweep_steps
            self.navigate(vx, vy, INSPECT_Z, heading, tolerance=0.5,
                          timeout=8.0, auto_arm=False)
            # первый курс фронтальный (вдоль нормали таблички) — даём ему
            # больше времени съёма
            rospy.sleep(2.2 if k == 0 else 1.4)
        with self.lock:
            frames = list(self.class_frames)
        n_found = sum(1 for _, _, f, _ in frames if f)
        with self.lock:
            self.last_class_found = n_found
        self.log("Осмотр: кадров {} (с изоляторами {})".format(len(frames), n_found))
        # Возврат на высоту поиска: на 0.4 м нижняя камера не видит маркеры
        # (пятно обзора меньше маркера), поза навигации недоступна и гейт
        # правдоподобия блокирует все точки маршрута — дрон «застревает».
        self.navigate(0.0, 0.0, SEARCH_Z - INSPECT_Z, 0.0, frame_id="body",
                      tolerance=0.3, timeout=25.0, auto_arm=False)
        # позиции таблички берём из кадров с estimate, но только с лицевой
        # стороны: нормаль оценки должна смотреть в ту же полуплоскость, что
        # и нормаль схода.  Кадры с тыла смещают центр примерно на 0.44 м
        # (табличка вычитается вдоль «своей» нормали) и выводили координаты
        # за допуск 0.2 м
        positions = [(estimate[0], estimate[1])
                     for _, estimate, _, _ in frames
                     if estimate is not None
                     and math.cos(estimate[4] - normal_yaw) > 0.0]
        with self.lock:
            self.last_class_positions = list(positions)
        if len(frames) < 3 or n_found < 2:
            return None
        votes = {1: {}, 2: {}, 3: {}, 4: {}}
        total = 0
        for _, estimate, found, apparent in frames:
            # голоса принимаем только с достаточно крупной табличкой:
            # на дальней дистанции цвета изоляторов неразличимы и крадут
            # голоса у фронтальных кадров
            if not found or apparent < 14.0:
                continue
            total += 1
            for item in found:
                votes[item["number"]][item["color"]] = \
                    votes[item["number"]].get(item["color"], 0) + 1
        result = []
        for number in (1, 2, 3, 4):
            if not votes[number]:
                return None
            color, count = max(votes[number].items(), key=lambda kv: kv[1])
            # слабый расклад голосов — не угадываем, а уходим в ретрай
            # с другим углом схода
            if count < max(3, total // 3):
                return None
            result.append({"number": number, "color": color,
                           "state": STATE_BY_COLOR[color],
                           "confidence": round(float(count) / max(total, 1), 2)})
        # Координаты опоры уточняем по кадрам с РАСПОЗНАННЫМИ изоляторами:
        # они фронтальные и близкие — лучшая оценка позы таблички; скошенные
        # кадры дают смещение оценки до ~0.3 м. Отсечка выбросов (0.4 м от
        # медианы) страхует от единичных мусорных оценок. Уточнение
        # принимается, если близко к кандидату поиска (≤1.5 м)
        centre = (tower_x, tower_y)
        good = [(estimate[0], estimate[1])
                for _, estimate, found, _ in frames
                if estimate is not None and found
                and math.cos(estimate[4] - normal_yaw) > 0.0]
        src = good if len(good) >= 6 else positions
        if len(src) >= 6:
            cx = median([p[0] for p in src])
            cy = median([p[1] for p in src])
            near = [p for p in src
                    if math.hypot(p[0] - cx, p[1] - cy) <= 0.4]
            if len(near) >= 4:
                cx = median([p[0] for p in near])
                cy = median([p[1] for p in near])
            if math.hypot(cx - tower_x, cy - tower_y) <= 1.5:
                centre = (cx, cy)
        return centre, result

    def inspect(self, candidate):
        tower_x, tower_y, _, normal_yaw = candidate
        centre = (tower_x, tower_y)
        result = None
        # до 4 попыток: уточняем центр по кадрам осмотра и перебираем
        # углы схода.  Нормаль кандидата поиска может быть повёрнута на
        # 90-180° (ошибка курса ArUco-карты), и тогда подлёты «вдоль
        # нормали» и «зеркально» оказываются боковыми: табличка видна
        # скошенной, геометрия изоляторов не сходится. Углы {0, 180, +90,
        # -90} гарантированно включают примерно фронтальный (в пределах
        # 45° от настоящей нормали).
        normals = [normal_yaw,
                   wrap(normal_yaw + math.pi),
                   wrap(normal_yaw + math.pi / 2),
                   wrap(normal_yaw - math.pi / 2),
                   wrap(normal_yaw + math.pi / 4),
                   wrap(normal_yaw - math.pi / 4)]
        distances = [INSPECT_RANGE, INSPECT_RANGE,
                     INSPECT_RANGE - 0.2, INSPECT_RANGE - 0.2,
                     INSPECT_RANGE, INSPECT_RANGE - 0.2]
        for attempt in range(6):
            # гейп перед попыткой: если поза ArUco мертва (оценщик
            # деградирует под нагрузкой ВМ у основания опор), взлетаем на
            # высоту поиска — вдали от базы опоры оценщик имеет шанс
            # восстановиться, — ждём до 40 с; прерываем попытки лишь если
            # поза так и не ожила
            if not self.wait_plausible_pose(15.0):
                with self.lock:
                    lz = self.local_pose[2] if self.local_pose else None
                if lz is not None and lz < SEARCH_Z - 0.2:
                    self.log("Осмотр: поза мертва, подъём на высоту поиска")
                    self.navigate(0.0, 0.0, SEARCH_Z - lz, 0.0,
                                  frame_id="body", tolerance=0.3,
                                  timeout=25.0, auto_arm=False)
                if not self.wait_plausible_pose(60.0):
                    self.log("Осмотр: попытки прерваны, поза ArUco недоступна")
                    break
            result = self.classify_here(centre[0], centre[1],
                                        normals[attempt], distances[attempt])
            if result is not None:
                break
            with self.lock:
                positions = list(self.last_class_positions)
                found = self.last_class_found
            # коррекция только когда изоляторы были видны (>=2 кадров):
            # оценки скошенных/фоновых кадров уводят центр уточнения,
            # и следующие попытки летят не к опоре
            if found >= 2 and len(positions) >= 4:
                cx = median([p[0] for p in positions])
                cy = median([p[1] for p in positions])
                shift = math.hypot(cx - centre[0], cy - centre[1])
                # коррекция только в разумных пределах: большие смещения —
                # это шум скошенных кадров, а не настоящий центр
                if 0.2 <= shift <= 1.0 and math.hypot(cx - tower_x,
                                                      cy - tower_y) <= 2.5:
                    self.log("Осмотр: попытка {}: центр ({:.2f}, {:.2f}) -> "
                             "({:.2f}, {:.2f}) по {} кадрам".format(
                                 attempt + 1, centre[0], centre[1], cx, cy,
                                 len(positions)))
                    centre = (cx, cy)
        if result is None:
            self.log("Опора в ({:.2f}, {:.2f}): изоляторы не распознаны".format(tower_x, tower_y))
            return False
        centre, insulators = result
        with self.lock:
            for tower in self.towers:
                if math.hypot(tower["x"] - centre[0], tower["y"] - centre[1]) < 1.3:
                    return False
            tower = {
                "id": "tower_{}".format(len(self.towers) + 1),
                "x": round(centre[0], 3),
                "y": round(centre[1], 3),
                "yaw": round(wrap(normal_yaw), 3),
                "insulators": insulators,
            }
            self.towers.append(tower)
        states = ", ".join("{}:{}".format(i["number"], i["state"]) for i in insulators)
        self.log("Опора {} ({:.2f}, {:.2f}) — {}".format(
            tower["id"], tower["x"], tower["y"], states))
        self.publish_state()
        return True

    # ----------------------------------------------------------- publishing
    def state_payload(self):
        with self.lock:
            towers = json.loads(json.dumps(self.towers))
            state = self.state
            complete = self.complete
            logs = list(self.log_lines)[-8:]
            pose = self.pose
            source = self.pose_source
            note = self.command_note
        counts = {"ok": 0, "wear": 0, "defect": 0}
        for tower in towers:
            for unit in tower.get("insulators", []):
                counts[unit["state"]] = counts.get(unit["state"], 0) + 1
        payload = {
            "stamp": round(rospy.Time.now().to_sec(), 3),
            "state": state,
            "complete": complete,
            "command": note,
            "pose_source": source,
            "towers": towers,
            "tower_count": len(towers),
            "insulator_counts": counts,
            "log": logs,
        }
        if pose is not None:
            payload["drone"] = {"x": round(pose[0], 3), "y": round(pose[1], 3),
                                "z": round(pose[2], 3), "yaw": round(pose[3], 3)}
        return payload

    def publish_state(self, _event=None):
        payload = self.state_payload()
        self.ins_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.marker_pub.publish(self.build_markers(payload))

    def build_markers(self, payload):
        array = MarkerArray()
        frame = self.nav_frame()
        colors = {"ok": (0.1, 0.8, 0.1), "wear": (0.7, 0.4, 0.1),
                  "defect": (0.9, 0.1, 0.1)}
        for tower in payload.get("towers", []):
            marker = Marker()
            marker.header.frame_id = frame
            marker.header.stamp = rospy.Time.now()
            marker.ns = "towers"
            marker.id = int(tower["id"].split("_")[-1])
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = tower["x"]
            marker.pose.position.y = tower["y"]
            marker.pose.position.z = 0.75
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.15
            marker.scale.y = 0.15
            marker.scale.z = 1.5
            marker.color.r, marker.color.g, marker.color.b = 0.7, 0.7, 0.8
            marker.color.a = 0.35
            array.markers.append(marker)
            yaw = float(tower.get("yaw", 0.0))
            c, s = math.cos(yaw), math.sin(yaw)
            for unit in tower.get("insulators", []):
                dot = Marker()
                dot.header = marker.header
                dot.ns = "insulators"
                dot.id = marker.id * 10 + unit["number"]
                dot.type = Marker.SPHERE
                dot.action = Marker.ADD
                side = 0.6 if unit["number"] in (1, 4) else -0.6
                dot.pose.position.x = tower["x"] - side * s
                dot.pose.position.y = tower["y"] + side * c
                dot.pose.position.z = 1.2 if unit["number"] in (1, 2) else 0.9
                dot.pose.orientation.w = 1.0
                dot.scale.x = dot.scale.y = dot.scale.z = 0.12
                r, g, b = colors[unit["state"]]
                dot.color.r, dot.color.g, dot.color.b, dot.color.a = r, g, b, 1.0
                array.markers.append(dot)
        return array


def main():
    rospy.init_node("powerline_survey")
    node = SurveyNode()
    rospy.loginfo("powerline_survey запущен (autostart=%s)", node.autostart)
    rospy.spin()


if __name__ == "__main__":
    main()
