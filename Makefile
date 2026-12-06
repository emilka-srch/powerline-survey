.PHONY: selftest generate check

# Быстрая проверка без ROS/Gazebo: геометрия мира + модуль зрения.
selftest:
	@python3 powerline_gazebo/tools/selftest.py
	@python3 powerline_survey/test/vision_selftest.py

# Перегенерировать случайный полигон (SEED=... для воспроизводимости).
generate:
	@python3 powerline_gazebo/tools/generate.py $(if $(SEED),--seed $(SEED),)

# Проверка синтаксиса всех Python-скриптов.
check:
	@python3 -m compileall -q powerline_gazebo/tools powerline_survey/scripts powerline_survey/test
