source /opt/ros/galactic/setup.sh

if [ -z "$CONTROL_ROOT" ]; then
    toplevel_dir="/home/pi/control"
else
    toplevel_dir=${CONTROL_ROOT}
fi

echo "Root is - ${toplevel_dir}"

export PROJECT_ROOT=${toplevel_dir}

# Setup scripts
export PROJECT_SCRIPTS_ROOT=${PROJECT_ROOT}/scripts
if [ -z "$CONTROL_ROOT" ]; then
    # Not in systemd
    source ${PROJECT_SCRIPTS_ROOT}/_utils/_base.sh
else
    # In systemd - do not have term and tput
    function cecho() {
        echo "${3}"
    }
fi

# Dirs variabless
export PATH=${PROJECT_SCRIPTS_ROOT}:$PATH
export DSDL_OUTPUT=${PROJECT_ROOT}/common
export EXTERNAL_DIR=${PROJECT_ROOT}/external
export ROS_DIR=${PROJECT_ROOT}/ros

# ROS2 ws
source "${EXTERNAL_DIR}/drivers/install/setup.bash"
source "${ROS_DIR}/install/setup.bash"

# Python config
export PYTHONPATH=${PROJECT_ROOT}/network_tools:${DSDL_OUTPUT}:${PROJECT_SCRIPTS_ROOT}:$PYTHONPATH

# Yakut defaults
export YAKUT_FORMAT=json
export YAKUT_COMPILE_OUTPUT=${DSDL_OUTPUT}
export YAKUT_PATH=${YAKUT_COMPILE_OUTPUT}
# and some more in .bashrc

pushd . > /dev/null
cd $PROJECT_ROOT
# Any commands relative to top dir go here
popd > /dev/null

# Usefull functions

function clear_ros() {
    rm -rf "${EXTERNAL_DIR}/drivers/build" "${EXTERNAL_DIR}/drivers/devel" "${EXTERNAL_DIR}/drivers/install"
    rm -rf "${ROS_DIR}/build" "${ROS_DIR}/devel" "${ROS_DIR}/install"
}

function link_common() {
    cwd=`pwd`
    ln -s $(realpath --relative-to=. "$DSDL_OUTPUT") ${1:-$cwd}/include
}

function link_libcyphal() {
    cwd=`pwd`
    mkdir -p ${1:-$cwd}/libs
    ln -s $(realpath --relative-to=./libs "$EXTERNAL_DIR"/libcyphal) ${1:-$cwd}/libs/libcyphal
}

function network() {
    python3 -m network_tools "${@:1}"
}

cecho -c 'green' "Sourced all"
return 0
