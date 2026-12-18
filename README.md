# labyrinth-drone

Дрон Iris сам пролітає лабіринт у симуляторі Gazebo: злітає, будує карту за LiDAR, шукає шлях
алгоритмом Дейкстри, проходить п'ять контрольних точок, обходить нові перешкоди і сідає.
Курсовий проєкт з дисципліни «Програмно-апаратне забезпечення систем рухомих об'єктів».

| Варіант 45 | |
| --- | --- |
| Маршрут | R03 |
| Алгоритм | D - Dijkstra, 8 сусідів, без евристики |
| Безпечний відступ | 0,6 м |
| Гранична швидкість | 0,6 м/с |
| Досліджуваний параметр | згладжування: вимкнене, одна ітерація, до припинення змін |

Друга точка R03 (7,0; 0,5) за старту в (0; 0) лежить на стіні, тому до польоту її перенесено
на (6,2; 0,5). Див. `config/routes/r03.yaml`.

## Що потрібно

- Ubuntu 22.04 або WSL2, ROS 2 Humble, Gazebo Harmonic;
- зібраний робочий простір з `ardupilot_gz` ([інструкція ArduPilot](https://ardupilot.org/dev/docs/ros2-gazebo.html));
- `sudo apt install make ffmpeg python3-opencv python3-matplotlib python3-pytest-cov ros-humble-topic-tools`;
- `pip install pymavlink`.

Робочий простір ArduPilot шукається в `/opt/ardu_ws`, `~/ardu_ws` і `~/ros2_ws`. Якщо він в
іншому місці, додайте до команди `ARDU_WS=/шлях`.

## Команди

```bash
make build        # скласти пакет
make test         # модульні тести, симулятор не потрібен
make fly          # політ без додаткових перешкод (Т2)
make obstacles    # політ зі статичною та динамічною перешкодами (Т3, Т4)
make study        # три польоти для дослідження згладжування (Т5)
make figures      # графіки й таблиці з results у docs
```

Політ завершується сам після посадки. Зупинити його раніше - `Ctrl+C`.

Параметри передаються через `ARGS`:

```bash
make fly ARGS="gui:=true"                            # показати вікно Gazebo
make fly ARGS="smoothing:=off max_speed:=0.5"        # змінити параметри
make obstacles ARGS="dynamic_at:=-6.2,4.0"           # перешкода в заданих координатах x,y
make fly ARGS="instance:=1"                          # якщо вже працює інша симуляція
```

Усі аргументи: `ros2 launch labyrinth_drone flight.launch.py --show-args`.

## Результат польоту

Каталог `results/<назва>`: `summary.json` (показники), `events.jsonl` (стани, шляхи, помилки),
`track.csv` (траєкторія), `map.npz` (карта).

## Будова

```
labyrinth_drone/domain   алгоритми без ROS: карта, пошук, згладжування, рух за шляхом,
                         автомат місії, сценарії, показники
labyrinth_drone/ros      вузли: autopilot, mapper, planner, pilot, scene, recorder, camera
config                   параметри, маршрути, сценарії перешкод
launch                   запуск симулятора і вузлів
tests                    модульні тести
tools                    графіки та відео за журналами
```

| Щоб додати | Треба |
| --- | --- |
| алгоритм | функцію з `@algorithm("код")` у `domain/search.py` |
| маршрут | файл у `config/routes` і аргумент `route:=назва` |
| сценарій | файл у `config/scenarios` і аргумент `scenario:=назва` |

## Використане

Світ `maze.sdf`, модель Iris і LiDAR - з [ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz)
та [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo). Код у цьому репозиторії
лише змінює опис моделі під час запуску. Усі польоти виконуються тільки в симуляторі.
