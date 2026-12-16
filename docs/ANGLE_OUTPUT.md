# Получение выходных углов без двигателей

После установки зависимостей и сборки по README из корня проекта:

```sh
.venv/bin/python examples/controller_only.py --seconds 10 --jsonl > angles.jsonl
```

stdout в режиме `--jsonl` содержит только JSON Lines: один объект на каждый
расчётный шаг 0.02 с, всего 500 строк за 10 секунд. Время — логическое время
контроллера, в секундах; Linux не гарантирует точный период исполнения. Пример
сам подаёт команду forward, а за две секунды до окончания — stop. Короткий запуск
на 1–2 секунды подаёт stop сразу, выдавая исходные углы без включения контроллера.
Прежний режим без `--jsonl` сохранён: периодическая печать и текст о завершении.

Поля первого реального кадра проверки `--seconds 1 --jsonl` (показана выдержка):

```json
{
  "timestamp": 0.02,
  "time_unit": "s",
  "angle_unit": "rad",
  "state": "OFF",
  "valid": true,
  "armed": false,
  "powered": false,
  "command_ready": false,
  "angles_rad": {
    "front_left.coxa": -0.0,
    "front_left.femur": 1.5707963267948966,
    "front_left.tibia": -2.8448866807507573
  }
}
```

Полный допустимый кадр содержит 18 именованных целевых углов в радианах. Имена
и порядок заданы один раз в `src/joint_names.py`: front_left, middle_left,
rear_left, front_right, middle_right, rear_right; у каждой ноги coxa, femur, tibia.
Это кинематические цели, а не PWM и не измеренные положения приводов.

`valid` описывает допустимость углов. `armed` и `powered` — отдельные признаки
разрешения из MotionOutput; `command_ready` истинно только при всех трёх.
При `valid=false`, неверной длине или неконечных углах `angles_rad=null`,
`command_ready=false`: такой кадр не содержит пригодной команды. Даже
`command_ready=true` в демонстрации не подтверждает совместимость реального робота.

В Python расчёт вызывается внутри цикла `examples/controller_only.py`:

```python
output = controller.update_motion(brain.next_command(controller), PERIOD)
frame = output_frame(output)
# frame['angles_rad'] — именованные цели, либо None при недопустимом результате
```

Потребление потока другой программой, без аппаратного вывода:

```python
import json
import subprocess
import sys

with subprocess.Popen(
    [sys.executable, 'examples/controller_only.py', '--seconds', '10', '--jsonl'],
    stdout=subprocess.PIPE, text=True,
) as process:
    for line in process.stdout:
        frame = json.loads(line)
        if frame['command_ready']:
            angle = frame['angles_rad']['front_left.coxa']
            # Передать в собственную обработку/журнал; angle в радианах.
    if process.wait() != 0:
        raise RuntimeError('Генератор углов завершился с ошибкой')
```

Используется закреплённая demo-геометрия. PWM/I²C и физический драйвер здесь
отсутствуют. Позднее заполняются реальные размеры и крепления ног, нули и пределы,
калибровка угол/импульс, схема каналов и данные платы/шины. Ограничения текущего
профиля и отдельная граница будущего аппаратного вывода:
[ACTUATOR_OUTPUT.md](ACTUATOR_OUTPUT.md).
