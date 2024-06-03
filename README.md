# Gyrobro

## Зависимости

`touch ./venv/COLCON_IGNORE`

Для разработки:

- [just](https://github.com/casey/just)
- `requirements.dev.txt`

1. Стойка:
    - `ros2 service call /stand cyphal_bridge/srv/Stand "{move_up: true}"` - поднять
    - `ros2 service call /stand cyphal_bridge/srv/Stand "{move_up: false}"` - опустить
2. Колеса. Момент может быть и отрицательным, это контролирует направление вращения:
    - `ros2 topic pub -r 10 /wheels/left/voltage std_msgs/msg/Float64 "data: 2"` - левое
    - `ros2 topic pub -r 10 /wheels/right/voltage std_msgs/msg/Float64 "data: 2"` - правое
3. Состояние колес: `ros2 topic echo /wheels/state`. Сообщение: `sensor_msgs/msg/JointState`
```
header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
name: []
position:
- 3.560472011566162
- 4.258603572845459
velocity:
- -0.16128262877464294
- 0.10347568988800049
effort: []
```

Включить все сервисы: `sudo systemctl start ros.target`. Это за собой тянет `bridge.service`, `imu.service`.
Сервисы описаны в `/opt/voltbro`, в частности в `/opt/voltbro/ros`.

Список всего прочего можно получить с помощью `ros2 topic list`.
