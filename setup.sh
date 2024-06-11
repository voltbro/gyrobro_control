source /opt/ros/jazzy/setup.sh

if [ -z "$CONTROL_ROOT" ]; then
    toplevel_dir="/home/pi/control"
else
    toplevel_dir=${CONTROL_ROOT}
fi

echo "Root is - ${toplevel_dir}"
if [ ! -f "${toplevel_dir}/setup.sh" ]; then
  echo "Not in main workspace"
  return 0
fi

export PROJECT_ROOT=${toplevel_dir}

# Setup utils
export PROJECT_UTILS_ROOT=${PROJECT_ROOT}/_utils
if [ -z "$CONTROL_ROOT" ]; then
    # Not in systemd
    source ${PROJECT_UTILS_ROOT}/_base.sh
    information "Sourced base script"
else
    # In systemd - do not have term and tput
    function cecho() {
        echo "${3}"
    }
    function information() {
        cecho "${1}"
    }
    function success() {
        cecho "${1}"
    }
fi

env_file="${PROJECT_ROOT}/.env"
if [ -f "${env_file}" ]; then
    export $(cat ${env_file} | xargs)
    information "Sourced .env"
fi

# Dirs variables
export PATH=${PROJECT_UTILS_ROOT}:$PATH
export COMMON_DIR=${PROJECT_ROOT}/common
export EXTERNAL_DIR=${PROJECT_ROOT}/external
export ROS_DIR=${PROJECT_ROOT}/src
export DSDL_OUTPUT=${COMMON_DIR}

# ROS2 ws
drivers_setup_file="${EXTERNAL_DIR}/install/setup.sh"
if [ -f "${drivers_setup_file}" ]; then
    information "Source drivers setup"
    source ${drivers_setup_file}
fi
ros_setup_file="${PROJECT_ROOT}/install/setup.sh"
if [ -f "${ros_setup_file}" ]; then
    information "Source ROS setup"
    source ${ros_setup_file}
fi

# Python config
export PYTHONPATH=${EXTERNAL_DIR}:${COMMON_DIR}:${PROJECT_UTILS_ROOT}:$PYTHONPATH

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

function run_string() {
    echo "${1}"
    eval "${1}"
}

function clear_ros() {
    rm -rf "${EXTERNAL_DIR}/drivers/build" "${EXTERNAL_DIR}/drivers/devel" "${EXTERNAL_DIR}/drivers/install"
    rm -rf "${ROS_DIR}/build" "${ROS_DIR}/devel" "${ROS_DIR}/install"
}

function link_common() {
    cwd=`pwd`
    ln -s $(realpath --relative-to=. "$DSDL_OUTPUT") ${1:-$cwd}/include
}

function network() {
    python3 -m network_tools "${@:1}"
}

if [ -z "$CONTROL_ROOT" ]; then
    information "Source .venv"
    source /home/pi/control/.venv/bin/activate
fi

success 'green' "Setup done"
return 0
