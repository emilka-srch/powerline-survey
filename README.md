# Мониторинг ЛЭП — автономный облёт опор

Решение задачи **«Летающая робототехника» (НТО, этап 2)**: дрон Clover в
Gazebo находит опоры ЛЭП по синим табличкам, осматривает изоляторы
передней камерой, определяет их состояние и публикует результат в
`/insulators`. Все данные о мире нода получает с камеры и датчиков —
файлы генератора (`powerline_reference.json`) в полёте не читаются.

![Схема работы](docs/scheme.svg)

## Что умеет решение

| Требование | Реализация |
|---|---|
| 3 решётчатые опоры | параметрическая SDF-модель `models/pylon` |
| 12 изоляторов, 3 цвета | `models/insulator_{black,brown,red}`, 4 на опору |
| 2 пролёта по 4 провода | 8 провисающих проводов, концы на изоляторах |
| карта ArUco на весь макет | 225 маркеров 0.33 м с шагом 1 м, поле 14×14 м |
| две камеры | нижняя `main_camera` + передняя `front_camera` |
| автономный облёт | поиск, осмотр, возврат и посадка в точке старта |
| веб-интерфейс | `http://localhost:8080`, карта, статусы, команды |

## Требования

* Ubuntu 20.04;
* ROS Noetic (`ros-noetic-desktop-full`);
* Gazebo 11;
* установленный Clover: пакеты `clover`, `clover_description`,
  `clover_simulation`, `aruco_pose`, `mavros`, `px4`;
* Python 3.8+, `opencv-python`, `numpy` (входят в образ Clover).

Если Clover ещё не установлен, удобнее всего взять готовый образ с
[clover.coex.tech](https://clover.coex.tech/ru/); отдельная установка
описана в репозитории [CopterExpress/clover](https://github.com/CopterExpress/clover).

## Установка и запуск

```bash
# 1. клонировать решение в рабочее пространство catkin
cd ~/catkin_ws/src
git clone https://github.com/emilka-srch/powerline-survey.git powerline-survey
chmod +x powerline-survey/powerline_survey/scripts/*.py

# 2. собрать
cd ~/catkin_ws
catkin_make
source devel/setup.bash

# 3. запустить весь стенд одной командой
roslaunch powerline_survey survey.launch
```

Репозиторий: **https://github.com/emilka-srch/powerline-survey**

Через несколько секунд после старта дрон взлетает, начинает облёт,
находит опоры и садится в точке старта. Откройте
**http://localhost:8080** — там карта, найденные опоры и состояния
изоляторов.

Полезные аргументы запуска:

```bash
roslaunch powerline_survey survey.launch autostart:=false   # ждать кнопку «Старт»
roslaunch powerline_survey survey.launch gui:=false         # без окна Gazebo
roslaunch powerline_survey survey.launch web_port:=8081     # другой порт
roslaunch powerline_survey survey.launch speed:=0.4         # медленнее
```

## Случайная генерация мира

В репозитории уже лежит собранный мир (seed `20261103`). Чтобы получить
новый случайный полигон:

```bash
rosrun powerline_gazebo generate.py --seed $RANDOM
# либо: rosrun powerline_gazebo generate.py            # seed по времени
roslaunch powerline_survey survey.launch
```

Генератор создаёт:

* `worlds/powerline.world` — опоры, изоляторы, провода;
* `worlds/powerline_reference.json` — эталон **только для проверки**;
* `maps/aruco_map.txt` — описание карты (`id length x y z rot_z rot_y rot_x`);
* `models/aruco_powerline` — те же маркеры в виде текстур Gazebo.

Случайными являются положение и ориентация линии, расстояние между
опорами (5–10 м), цвета изоляторов и их состояние. Ограничения
проверяются автоматически: опоры не ближе 1.6 м к точке взлёта, не
выходят за карту, все три цвета присутствуют.

## Как это работает

1. **Взлёт** — один вызов `/navigate` с `auto_arm:=true` на высоту 1.9 м.
2. **Поиск** — «змейка» по полю ±6 м; в каждой точке дрон зависает и
   осматривается на 4 курса (камера 120°). Передняя камера ищет синюю
   табличку 0.2×0.2 м.
3. **Оценка опоры** — табличка решается как квадрат известного размера
   (`cv2.solvePnP`, IPPE): получаются её центр и внешняя нормаль; центр
   опоры = центр таблички минус нормаль × 0.22 м. Несколько кадров
   объединяются медианой, азимут нормали тоже усредняется.
4. **Осмотр** — дрон подлетает спереди, вдоль найденной нормали, зависает
   в 2.2 м от центра опоры и поворачивается к ней. Цветные пятна
   изоляторов классифицируются по HSV и привязываются к номерам 1–4 по
   геометрии опоры (1 — верхний правый, далее по часовой стрелке).
5. **Возврат и посадка** — `/navigate` в точку старта, затем один вызов
   `/land`. Миссия завершается, JSON фиксируется в `/insulators`.

Навигационный frame фиксируется один раз после взлёта: при краткой потере
ArUco координаты не начинают внезапно означать другое место, а `/navigate`
повторяется. Поскольку карта маркеров построена в мировых координатах
Gazebo, `aruco_map` и локальный `map` совпадают: узел `vpe_bridge`
публикует статический identity-TF `map -> aruco_map`.

Кадры разделены так же, как в штатном Clover: `aruco_map_detected` —
динамический потомок камеры (обновляется на каждом кадре), а `aruco_map` —
неподвижный кадр, не зависящий от задержки камеры.

`vpe_bridge` публикует позу в `/mavros/vision_pose/pose`. Симуляторный
airframe `clover` настроен на vision-позицию (`EKF2_AID_MASK=26`,
`EKF2_HGT_MODE=3`), поэтому именно VPE даёт PX4 горизонтальные координаты и
высоту, а optical flow — резервная скорость. Штатный `vpe_publisher` здесь
не используется: он читает TF на штамп кадра, а в Gazebo камера опережает
`mavros/local_position` примерно на 0.15 с, из-за чего lookup падает с
экстраполяцией и VPE не публикуется. `vpe_bridge` берёт последний
доступный TF (`Time(0)`) и при устаревшей детекции временно перестаёт
публиковать позу, чтобы не тянуть EKF за «замороженными» координатами.

Никаких заранее известных координат опор нода не использует: только
изображения и текущая поза.

## Топики и сервисы

| Топик | Тип | Назначение |
|---|---|---|
| `/front_camera/image_raw` | `sensor_msgs/Image` | передняя камера 640×480 |
| `/front_camera/camera_info` | `sensor_msgs/CameraInfo` | внутренние параметры |
| `/main_camera/image_raw` | `sensor_msgs/Image` | нижняя камера (ArUco) |
| `/insulators` | `std_msgs/String` | JSON с результатами |
| `/survey/markers` | `visualization_msgs/MarkerArray` | визуализация в RViz |
| `/survey/command` | `std_msgs/String` | `start`, `pause`, `resume`, `land`, `kill` |

Пример `/insulators`:

```json
{
  "stamp": 1767225600.0,
  "state": "landed",
  "complete": true,
  "pose_source": "aruco_map",
  "tower_count": 3,
  "insulator_counts": {"ok": 5, "wear": 4, "defect": 3},
  "towers": [
    {
      "id": "tower_1",
      "x": -3.633,
      "y": 3.254,
      "yaw": 1.863,
      "insulators": [
        {"number": 1, "color": "red", "state": "defect", "confidence": 1.0},
        {"number": 2, "color": "brown", "state": "wear", "confidence": 1.0},
        {"number": 3, "color": "red", "state": "defect", "confidence": 1.0},
        {"number": 4, "color": "brown", "state": "wear", "confidence": 1.0}
      ]
    }
  ],
  "drone": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
}
```

Состояния: `black` → `ok` (исправен), `brown` → `wear` (износ),
`red` → `defect` (дефект).

## Системы координат

* Мир Gazebo и карта ArUco совмещены: начало координат — центр поля,
  ось Z вверх.
* `maps/aruco_map.txt` — стандартный формат Clover
  `# id length x y z rot_z rot_y rot_x`; ID, размер и координаты в
  описании и в модели `aruco_powerline` совпадают (проверяется
  `selftest.py`).
* Поза берётся из TF `aruco_map → base_link`; если карта ещё не
  распознана, используется `/mavros/local_position/pose` (в симуляции
  эти системы совпадают, о чём сообщает поле `pose_source`).

## Проверка без Gazebo

```bash
make selftest
```

Скрипт проверяет геометрию мира (число опор/изоляторов/проводов,
расстояния, границы карты, совпадение маркеров) и модуль зрения на
синтетическом изображении (табличка, нумерация, цвета, ошибка оценки
центра < 0.15 м).

## Структура репозитория

```
powerline_gazebo/
  models/            SDF-модели опоры, изоляторов, ArUco-поля
  worlds/            сгенерированный мир и эталон
  maps/              aruco_map.txt
  tools/             генератор мира и selftest
powerline_survey/
  launch/            survey.launch
  urdf/              Clover + передняя камера
  scripts/           survey_node.py, web_server.py, vision.py
  web/               веб-интерфейс
  test/              офлайн-тест зрения
docs/                чек-лист критериев и сценарий видео
```

## Ограничения и меры безопасности

* Поиск идёт на высоте 1.9 м — выше проводов (до 1.05 м) и верхушек
  опор (1.5 м), чтобы не пересекать ЛЭП. Осмотр выполняется на 1.6 м
  спереди опоры: у самой опоры провода подвешены выше, а на этой высоте
  нижняя камера видит достаточно ArUco-маркеров для устойчивой позы.
  Столкновения в модели отключены, но маршрут построен с запасом.
* Кнопка **KILL** в веб-интерфейсе снимает offboard-управление
  (`/release`) и арминг через `/mavros/cmd/arming`; сервиса `/set_mode`
  в Clover нет. Команда `land` инициирует посадку.
* Скрипт не отправляет данные в интернет и не требует сторонних
  сервисов.

## Контакты

Telegram: `@emilka_srch`

Лицензия: MIT.
