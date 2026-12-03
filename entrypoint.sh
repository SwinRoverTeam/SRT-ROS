#!/bin/bash

# Exit on error, undefined variables, and pipe failures
set -euo pipefail

# Environment variables
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
WORKSPACE_DIR="${WORKSPACE_DIR:-$(pwd)}"
MICRO_ROS_PORT="${MICRO_ROS_PORT:-8888}"
LAUNCH_MODE="${LAUNCH_MODE:-integrated}"


# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

# Logging functions
log_info() {
    echo -e "${GREEN}[INFO]${NC} $(date '+%Y-%m-%d %H:%M:%S') - $1"
}

log_warn() {
    echo -e "${YELLOW}[WARN]${NC} $(date '+%Y-%m-%d %H:%M:%S') - $1"
}

log_error() {
    echo -e "${RED}[ERROR]${NC} $(date '+%Y-%m-%d %H:%M:%S') - $1" >&2
}

log_step() {
    echo -e "${BLUE}[STEP]${NC} $(date '+%Y-%m-%d %H:%M:%S') - $1"
}

# Error handler
error_exit() {
    log_error "$1"
    exit 1
}

# Cleanup function
cleanup() {
    local exit_code=$?
    if [ $exit_code -ne 0 ]; then
        log_error "Script failed with exit code:  $exit_code"
    fi
}

trap cleanup EXIT

# Check if package exists
check_ros_package() {
    local package_name="$1"
    local pkg_list
    
    pkg_list=$(ros2 pkg list 2>/dev/null || true)
    
    if echo "$pkg_list" | grep -q "^${package_name}$"; then
        return 0
    else
        return 1
    fi
}

# Load and verify the workspace built into the Docker image.
setup_micro_ros_agent() {
    log_step "Loading prebuilt micro-ROS agent..."
    
    cd "$WORKSPACE_DIR" || error_exit "Failed to change to workspace directory: $WORKSPACE_DIR"

    if [ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
        error_exit "ROS $ROS_DISTRO setup file not found"
    fi
    if [ ! -f "install/local_setup.bash" ]; then
        error_exit "Prebuilt workspace setup file not found; rebuild the Docker image"
    fi

    set +u
    source "/opt/ros/$ROS_DISTRO/setup.bash"
    source install/local_setup.bash
    set -u

    if check_ros_package "micro_ros_agent"; then
        log_info "Prebuilt micro_ros_agent package verified"
    else
        error_exit "Prebuilt micro_ros_agent package not found; rebuild the Docker image"
    fi

    if ! check_ros_package "rover_control"; then
        error_exit "Prebuilt rover_control package not found; rebuild the Docker image"
    fi
}

# Launch the complete rover system
launch_rover_system() {
    log_step "Launching complete rover ground control system..."
    
    cd "$WORKSPACE_DIR" || error_exit "Failed to change to workspace"
    set +u
    source install/local_setup.bash
    set -u
    
    # Check if control node package exists
    if ! check_ros_package "rover_control"; then
        log_error "rover_control package not found!"
        log_info "Available packages:"
        ros2 pkg list | grep -E "(joy|micro_ros|rover)" || true
        error_exit "rover_control package must be built first"
    fi
    
    # Check if joy package exists
    if ! check_ros_package "joy"; then
        log_warn "joy package not found! Installing..."
        apt-get update && apt-get install -y ros-${ROS_DISTRO}-joy
    fi
    
    log_info "=========================================="
    log_info "Starting Rover Ground Control System"
    log_info "  - Joy Node (controller input)"
    log_info "  - Control Node (command processing)"
    log_info "  - Micro-ROS Agent (UDP port $MICRO_ROS_PORT)"
    log_info "=========================================="
    log_info "Press Ctrl+C to stop all nodes"
    log_info "=========================================="
    
    # Launch the system using the launch file
    ros2 launch rover_control system_launch.py
}

# Launch only the micro-ROS agent
launch_agent_only() {
    log_step "Launching micro-ROS agent only..."
    
    cd "$WORKSPACE_DIR" || error_exit "Failed to change to workspace"
    source install/local_setup.bash
    
    log_info "=========================================="
    log_info "Starting micro-ROS agent on UDP4 port $MICRO_ROS_PORT"
    log_info "Press Ctrl+C to stop"
    log_info "=========================================="
    
    ros2 run micro_ros_agent micro_ros_agent udp4 --port "$MICRO_ROS_PORT"
}

# Main script
main() {
    log_info "=========================================="
    log_info "Rover Ground Control System - Entrypoint"
    log_info "=========================================="
    log_info "ROS Distribution: $ROS_DISTRO"
    log_info "Workspace: $WORKSPACE_DIR"
    log_info "Micro-ROS Port: $MICRO_ROS_PORT"
    log_info "Launch Mode: $LAUNCH_MODE"
    log_info "=========================================="
    
    # Setup micro-ROS agent
    setup_micro_ros_agent
    
    # Update bashrc for persistence
    if ! grep -q "source /opt/ros/$ROS_DISTRO/setup.bash" ~/.bashrc 2>/dev/null; then
        log_info "Adding ROS setup to ~/.bashrc..."
        echo "" >> ~/.bashrc
        echo "# ROS setup - added $(date '+%Y-%m-%d')" >> ~/.bashrc
        echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
    fi
    
    if ! grep -q "source $WORKSPACE_DIR/install/local_setup.bash" ~/.bashrc 2>/dev/null; then
        log_info "Adding workspace setup to ~/.bashrc..."
        echo "source $WORKSPACE_DIR/install/local_setup.bash" >> ~/.bashrc
    fi
    
    # Launch based on mode
    if [ "$LAUNCH_MODE" = "integrated" ]; then
        launch_rover_system
    else
        launch_agent_only
    fi
}

# Execute main function
main

# Execute additional commands if provided
if [ $# -gt 0 ]; then
    log_info "Entrypoint:  executing $*"
    exec "$@"
fi