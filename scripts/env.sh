# Loads ROS 2 Jazzy. Used by the other scripts. In your own terminal: source ~/sar_ws/scripts/env.sh
# Forget any other ROS that ~/.bashrc loaded, so two versions never mix
unset PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION \
  ROS_PYTHON_VERSION RMW_IMPLEMENTATION GZ_CONFIG_PATH GZ_SIM_RESOURCE_PATH GZ_SIM_SYSTEM_PLUGIN_PATH
SAR_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SAR_ROS="${SAR_ROS:-$HOME/.sar_ros}"
if [ -f "$SAR_ROS/ready" ]; then                  # self-contained ROS, works on any Ubuntu version
  export MAMBA_ROOT_PREFIX="$SAR_ROS"
  eval "$("$SAR_ROS/bin/micromamba" shell hook -s bash)"
  micromamba activate ros
  export GZ_IP=127.0.0.1
elif [ -f /opt/ros/jazzy/setup.bash ]; then       # ROS from apt, Ubuntu 24.04
  source /opt/ros/jazzy/setup.bash
else
  echo "ROS 2 is not installed yet. Run: bash scripts/1_install.sh"; return 1
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST    # keep ROS traffic on this computer
[ -f "$SAR_ROOT/install/setup.bash" ] && source "$SAR_ROOT/install/setup.bash"
true
