ros_build_cmd="VERBOSE=1 MAKE_JOBS=1 colcon build --symlink-install --parallel-workers 1 --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_VERBOSE_MAKEFILE=ON"

function run_string() {
    echo "${1}"
    eval "${1}"
}

function ros-build() {
    run_string "${ros_build_cmd}"
}

function ros-build-clean() {
    run_string "${ros_build_cmd} --cmake-clean-first"
}
