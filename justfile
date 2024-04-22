python := "/usr/bin/python3"

# Меню запуска скриптов
run-script script="":
    {{python}} -m scripts {{script}}

# Компиляция dsdl
compile-types:
    {{python}} ./scripts/dev/compile.py

# Собрать все пакеты драйверов
build-drivers:
    cd external/drivers
    make build
