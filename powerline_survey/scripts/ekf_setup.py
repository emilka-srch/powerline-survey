#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Настраивает источники высоты и устойчивость EKF2 для полёта миссии.

EKF2_HGT_MODE=3 (высота по vision, штатно для airframe clover):
  Высота по дальномеру (HGT_MODE=2) в этом симуляторе неработоспособна —
  датчик VL53L1X стоит внутри collision-бокса дрона (body_height=0.124,
  датчик на z=-0.04), луч с штатным min=0.03 всегда упирается в стенку
  бокса (~2.2 см) и датчик отдаёт max_range=4.0 всегда.  Высота берётся
  по vision: ArUco-позы из vpe_bridge (в воздухе) + нулевая поза для
  инициализации EKF2 на земле (камера в 3 см от маркеров их не видит).

PX4 SITL мог сохранить прежнее значение параметра в eeprom, поэтому
задаём явно.  PX4 в момент старта mavros может отклонить PARAM_SET
(ACK failure), поэтому параметр задаётся с повторами и проверяется чтением.

Дополнительно настраивается устойчивость полёта:
  COM_OBL_ACT=1   — при потере offboard дрон зависает (Hold), а не садится;
  COM_OF_LOSS_T=3 — фейсейф offboard срабатывает через 3 с, давая EKF2
                    время восстановиться после короткой потери детекции.
"""

import rospy
from mavros_msgs.srv import ParamSet, ParamSetRequest, ParamGet

RETRIES = 10
RETRY_DELAY = 3.0


def _call(set_srv, name, value):
    req = ParamSetRequest()
    req.param_id = name
    req.value.integer = int(value)
    req.value.real = 0.0
    return set_srv(req)


def _read(get_srv, name):
    resp = get_srv(name)
    return resp.value.integer if resp.success else None


def set_param(name, value):
    try:
        rospy.wait_for_service("/mavros/param/set", timeout=120)
        rospy.wait_for_service("/mavros/param/get", timeout=30)
    except rospy.ROSException:
        rospy.logerr("ekf_setup: сервисы /mavros/param/* недоступны")
        return False
    setter = rospy.ServiceProxy("/mavros/param/set", ParamSet)
    getter = rospy.ServiceProxy("/mavros/param/get", ParamGet)

    for attempt in range(1, RETRIES + 1):
        try:
            resp = _call(setter, name, value)
            if not resp.success:
                rospy.logwarn("ekf_setup: %s -> отклонено PX4 (попытка %d/%d)",
                              name, attempt, RETRIES)
                rospy.sleep(RETRY_DELAY)
                continue
            rospy.loginfo("ekf_setup: %s -> %d (установлено)", name, value)
            # контроль чтения: PX4 может не принять значение сразу
            rospy.sleep(1.0)
            got = _read(getter, name)
            if got == value:
                return True
            rospy.logwarn("ekf_setup: чтение %s дало %s (ожидали %d)",
                          name, got, value)
        except Exception as exc:
            rospy.logerr("ekf_setup: ошибка установки %s: %s", name, exc)
        rospy.sleep(RETRY_DELAY)
    rospy.logerr("ekf_setup: не удалось установить %s=%d после %d попыток",
                 name, value, RETRIES)
    return False


def set_param_float(name, value):
    """Аналог set_param для float-параметров (ParamValue.real)."""
    try:
        rospy.wait_for_service("/mavros/param/set", timeout=120)
        rospy.wait_for_service("/mavros/param/get", timeout=30)
    except rospy.ROSException:
        rospy.logerr("ekf_setup: сервисы /mavros/param/* недоступны")
        return False
    setter = rospy.ServiceProxy("/mavros/param/set", ParamSet)
    getter = rospy.ServiceProxy("/mavros/param/get", ParamGet)

    for attempt in range(1, RETRIES + 1):
        try:
            req = ParamSetRequest()
            req.param_id = name
            req.value.real = float(value)
            req.value.integer = 0
            resp = setter(req)
            if not resp.success:
                rospy.logwarn("ekf_setup: %s -> отклонено PX4 (попытка %d/%d)",
                              name, attempt, RETRIES)
                rospy.sleep(RETRY_DELAY)
                continue
            rospy.loginfo("ekf_setup: %s -> %.2f (установлено)", name, value)
            rospy.sleep(1.0)
            resp = getter(name)
            got = resp.value.real if resp.success else None
            if got is not None and abs(got - value) < 1e-3:
                return True
            rospy.logwarn("ekf_setup: чтение %s дало %s (ожидали %.2f)",
                          name, got, value)
        except Exception as exc:
            rospy.logerr("ekf_setup: ошибка установки %s: %s", name, exc)
        rospy.sleep(RETRY_DELAY)
    rospy.logerr("ekf_setup: не удалось установить %s после %d попыток",
                 name, RETRIES)
    return False


def main():
    rospy.init_node("ekf_setup")
    set_param("EKF2_HGT_MODE", 3)
    # Устойчивость к кратким провалам offboard/local position в полёте:
    # вместо посадки (COM_OBL_ACT=0) — зависание, а порог срабатывания
    # COM_OF_LOSS_T=1 с увеличиваем до 3 с, чтобы EKF успевал восстановиться
    # после короткой потери детекции ArUco.
    set_param("COM_OBL_ACT", 1)
    set_param_float("COM_OF_LOSS_T", 3.0)
    # Допуски валидности позиции: камеры в VM работают на ~6 Гц, детекция
    # ArUco пропадает; пока EKF2 коастит, eph растёт.  При eph >= COM_POS_FS_EPH
    # (дефолт 5 м) или устаревании lpos > COM_POS_FS_DELAY (дефолт 1 с)
    # commander объявляет local_position_valid=false, offboard-фейсейф
    # срабатывает, а mc_pos_control уходит в blind land.  Поднимаем допуски,
    # чтобы провалы детекции миссия переживала.
    set_param_float("COM_POS_FS_EPH", 15.0)
    set_param("COM_POS_FS_DELAY", 3)
    # Шум vision-позиции: у Clover EVP_NOISE=0.1 (жёсткий innovation-гейт);
    # после провала детекции поза прилетает с невязкой и отбраковывается,
    # eph продолжает расти.  0.3 открывает гейт и якорит EKF после gap'ов.
    set_param_float("EKF2_EVP_NOISE", 0.3)


if __name__ == "__main__":
    main()