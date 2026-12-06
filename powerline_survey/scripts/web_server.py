#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Веб-интерфейс мониторинга ЛЭП.

Лёгкий HTTP-сервер на стандартной библиотеке Python: отдаёт страницу,
состояние миссии и принимает команды.  Никаких внешних зависимостей,
кроме rospy.
"""

import json
import os
import posixpath
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

import rospy
from std_msgs.msg import String


HERE = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(os.path.dirname(HERE), "web")
PACKAGE_ROOT = os.path.dirname(os.path.dirname(HERE))


def default_map_path():
    try:
        import rospkg
        return os.path.join(rospkg.RosPack().get_path("powerline_gazebo"),
                            "maps", "aruco_map.txt")
    except Exception:
        return os.path.join(PACKAGE_ROOT, "powerline_gazebo", "maps", "aruco_map.txt")


def read_map(path):
    markers = []
    half = 0.0
    try:
        with open(path, encoding="utf-8") as handle:
            for line in handle:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split()
                if len(parts) < 4:
                    continue
                markers.append({"id": int(parts[0]),
                                "length": float(parts[1]),
                                "x": float(parts[2]),
                                "y": float(parts[3])})
                half = max(half, abs(float(parts[2])), abs(float(parts[3])))
    except OSError:
        pass
    return {"half_extent": half, "markers": markers}


class StateStore(object):
    def __init__(self, map_path):
        self.lock = threading.Lock()
        self.payload = {"state": "нет данных", "towers": [], "tower_count": 0,
                        "insulator_counts": {"ok": 0, "wear": 0, "defect": 0},
                        "log": []}
        self.map = read_map(map_path)
        self.map_path = map_path

    def update(self, text):
        try:
            payload = json.loads(text)
        except ValueError:
            return
        with self.lock:
            self.payload = payload

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.payload))


class App(object):
    def __init__(self, port, map_path):
        self.port = port
        self.store = StateStore(map_path)
        self.command_pub = rospy.Publisher("/survey/command", String, queue_size=5)
        rospy.Subscriber("/insulators", String, self.on_insulators, queue_size=2)
        self.server = None

    def on_insulators(self, msg):
        self.store.update(msg.data)

    def start(self):
        store = self.store
        command_pub = self.command_pub

        class Handler(BaseHTTPRequestHandler):
            server_version = "PowerlineSurvey/1.0"

            def log_message(self, fmt, *args):
                pass

            def _send(self, code, payload, content_type="application/json"):
                body = payload if isinstance(payload, bytes) else \
                    json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", content_type + "; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _file(self, relative):
                relative = posixpath.normpath(relative).lstrip("/")
                if relative.startswith(".."):
                    return None
                path = os.path.join(WEB_DIR, relative)
                if not os.path.isfile(path):
                    return None
                with open(path, "rb") as handle:
                    return handle.read()

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path
                if path == "/api/state":
                    return self._send(200, store.snapshot())
                if path == "/api/map":
                    return self._send(200, store.map)
                if path == "/health":
                    return self._send(200, {"ok": True})
                if path in ("/", "/index.html"):
                    data = self._file("index.html")
                    return self._send(200, data, "text/html") if data else \
                        self._send(404, {"error": "index.html не найден"})
                data = self._file(path.lstrip("/"))
                if data is None:
                    return self._send(404, {"error": "not found"})
                if path.endswith(".css"):
                    return self._send(200, data, "text/css")
                if path.endswith(".js"):
                    return self._send(200, data, "application/javascript")
                if path.endswith(".svg"):
                    return self._send(200, data, "image/svg+xml")
                return self._send(200, data, "application/octet-stream")

            def do_POST(self):
                parsed = urlparse(self.path)
                if parsed.path != "/api/command":
                    return self._send(404, {"error": "not found"})
                length = int(self.headers.get("Content-Length", "0") or 0)
                raw = self.rfile.read(min(length, 4096)) if length else b""
                command = ""
                try:
                    data = json.loads(raw.decode("utf-8")) if raw else {}
                    command = str(data.get("command", "")).strip()
                except (ValueError, UnicodeDecodeError):
                    return self._send(400, {"error": "bad json"})
                allowed = {"start", "pause", "resume", "land", "kill"}
                if command not in allowed:
                    return self._send(400, {"error": "unknown command",
                                            "allowed": sorted(allowed)})
                command_pub.publish(String(data=command))
                rospy.loginfo("Веб-команда: %s", command)
                return self._send(200, {"ok": True, "command": command})

        self.server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        self.server.daemon_threads = True
        rospy.loginfo("Веб-интерфейс: http://localhost:%d", self.port)
        thread = threading.Thread(target=self.server.serve_forever, name="http")
        thread.daemon = True
        thread.start()


def main():
    rospy.init_node("powerline_web")
    port = rospy.get_param("~port", 8080)
    map_path = rospy.get_param("~map", default_map_path())
    app = App(port, map_path)
    app.start()
    rospy.loginfo("Карта ArUco: %s (%d маркеров)",
                  map_path, len(app.store.map["markers"]))
    rospy.spin()


if __name__ == "__main__":
    main()
