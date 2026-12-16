# Проверка границы аппаратного вывода — 16.12.2026

Исходная публичная база IvanTarKon/iron-fly main:
`53a4f224e8fda0e14878048a41d184578a1734c9`. Работа выполнялась в отдельном
чистом клоне. Контроллер, brain_control и SimulationSink совпали с локальной
рабочей версией; их реализации и закреплённые версии upstream не менялись.
Ветка: `feat/actuator-output-boundary`.

Среда проверки: Linux x86_64, Python 3.14.10, g++ C++17; Python-зависимости из
существующего окружения. Bootstrap чистого клона восстановил четыре закреплённых
репозитория и подтвердил существующий патч. Зависимости и сборка находятся в
игнорируемых vendor/build; приватные материалы и память в diff не включены.

Выполнено из корня клона:

| Проверка | Результат |
|---|---|
| `python3 tests/test_actuator_sink.py` | 7 тестов, OK |
| `python3 -m py_compile src/actuator_sink.py examples/actuator_fake.py tests/test_actuator_sink.py` | Успех |
| `bash scripts/build.sh` | Сборка libmuha_fw.so успешна |
| `python examples/actuator_fake.py` | 0 кадров, IDLE, backend disabled после завершения |
| `python examples/actuator_fake.py --authorize-fake-output` | 450 кадров, IDLE, backend disabled после завершения |
| `python tests/test_motion.py` | 8 тестов, OK |
| `python tests/test_brain_control.py` | 5 тестов, OK |
| `bash vendor/Hexapod-Simulation/Hexapod-Firmware/test/run.sh` | Четыре набора проходят; test_robot: 25 failures, HOST TESTS FAILED |
| `git diff --check` | Успех |

Здесь `python` означает интерпретатор с зависимостями проекта. Тесты границы
проверяют запрет записи без разрешения, каналирование всех 18 имён независимо от
порядка профиля, прямую/обратную калибровку и крайние точки, отказ конфигурации до
I/O, отказ целого кадра без частичной записи, потерю permission/power, повтор
времени, ошибку записи и невозможность подтвердить disable, явное восстановление
и повторное разрешение. Новый набор включён в scripts/check.sh.

Матрица 36 сценариев PyBullet не повторялась: алгоритм и симуляционный sink не
менялись. Полная строгая upstream-приёмка остаётся неуспешной; зелёные проверки
новой границы не отменяют эти ошибки.

Проверен только memory backend. Физический драйвер PCA9685, шина/плата Repka,
частота и реальные импульсы PWM, питание, калибровка MG996R и движение робота не
проверялись. Профиль примера синтетический и не пригоден для аппаратного запуска.
Следующий шаг — получить параметры устройства/механики и индивидуальную
калибровку, затем реализовать и испытать backend. Подробный контракт и ограничения:
[ACTUATOR_OUTPUT.md](../docs/ACTUATOR_OUTPUT.md).

## Дополнение: выдача именованных углов JSON Lines

Добавлен явно включаемый `examples/controller_only.py --jsonl`; обычный режим
сохранён. Имена вынесены в общий src/joint_names.py, используемый контроллером,
actuator sink и JSON-выходом. Реализация походок не менялась.

Настоящий CLI smoke: `python examples/controller_only.py --seconds 1 --jsonl`.
Весь stdout захвачен subprocess и разобран json.loads построчно: 50/50 кадров,
по 18 имён в общем порядке, единицы rad для углов и s для времени,
возрастающее время с шагом 0.02, булевы valid/armed/powered/command_ready.
На первом кадре OFF, valid=true, armed=false, powered=false, command_ready=false.
Никакого текстового footer и вывода в stderr в этом запуске нет.

Повторные проверки: 3 теста сериализации, 7 actuator, 8 motion, 5 brain — OK,
всего 23. `git diff --check` прошёл. Полный PyBullet не повторялся. Прежние
25 upstream failures и ограничения непроверенного оборудования сохраняются.
Инструкция передачи и выдержка реального кадра: docs/ANGLE_OUTPUT.md.
