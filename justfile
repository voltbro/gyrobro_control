python := "/home/pi/control/.venv/bin/python"

# Компиляция dsdl
compile-types:
    {{python}} ${PROJECT_ROOT}/_utils/compile.py

# Установка зависимостей
install-deps:
    poetry install --no-root

# Собрать все пакеты драйверов
build-drivers:
    cd external/drivers
    make build
