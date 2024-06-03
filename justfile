python := "/home/pi/control/.venv/bin/python"

# Компиляция dsdl
compile-types:
    {{python}} ${PROJECT_ROOT}/_utils/compile.py

# Установка зависимостей
install-deps:
    poetry install --no-root
    rosdep install --from-paths src -y --ignore-src

# Собрать все пакеты драйверов
build-drivers:
    cd external/drivers
    make build

# ROS билд
build-ros:
    colcon build --packages-skip o1heap libcxxcanard
