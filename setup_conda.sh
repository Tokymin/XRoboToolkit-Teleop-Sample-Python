#!/bin/bash

# 适配ROS 2 Humble：修复ROS版本检测逻辑，兼容无ros2 version命令的情况

# Check the operating system
OS_NAME=$(uname -s)
OS_VERSION=""

if [[ "$OS_NAME" == "Linux" ]]; then
    if command -v lsb_release &>/dev/null; then
        OS_VERSION=$(lsb_release -rs)
    elif [[ -f /etc/os-release ]]; then
        . /etc/os-release
        OS_VERSION=$VERSION_ID
    fi
    if [[ "$OS_VERSION" != "22.04" ]]; then
        echo "Warning: ROS 2 Humble only officially supports Ubuntu 22.04"
        echo "Your system is running Ubuntu $OS_VERSION. Installation may fail."
        read -p "Do you want to continue anyway? (y/N): " -n 1 -r
        echo
        if [[ ! $REPLY =~ ^[Yy]$ ]]; then
            echo "Installation cancelled."
            exit 1
        fi
    fi
else
    echo "Unsupported operating system: $OS_NAME (ROS 2 Humble requires Linux)"
    exit 1
fi

echo "Operating system check passed: $OS_NAME $OS_VERSION (ROS 2 Humble compatible)"

# Check if the --conda parameter is passed
if [[ "$1" == "--conda" ]]; then
    if [[ -n "$2" ]]; then
        ENV_NAME="$2"
    else
        ENV_NAME="xr-robotics-humble"
    fi

    ROS2_HUMBLE_PYTHON="3.10"
    echo "ROS 2 Humble requires Python $ROS2_HUMBLE_PYTHON. Will create conda env with this version."

    if [ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]; then
        . "$HOME/miniconda3/etc/profile.d/conda.sh"
    elif [ -f "$HOME/anaconda3/etc/profile.d/conda.sh" ]; then
        . "$HOME/anaconda3/etc/profile.d/conda.sh"
    else
        echo "Error: Conda not found. Please install Miniconda first."
        exit 1
    fi

    conda deactivate &>/dev/null
    echo "Removing old conda env '$ENV_NAME' (if exists)..."
    conda remove -n "$ENV_NAME" --all -y &>/dev/null
    echo "Creating conda env '$ENV_NAME' with Python $ROS2_HUMBLE_PYTHON..."
    conda create -n "$ENV_NAME" python=$ROS2_HUMBLE_PYTHON -y
    if [[ $? -ne 0 ]]; then
        echo "Error: Failed to create conda env"
        exit 1
    fi

    CONDA_ENV_PATH=$(conda info --envs | grep "$ENV_NAME" | awk '{print $2}')
    ROS2_SETUP_CMD="source /opt/ros/humble/setup.bash"
    mkdir -p "$CONDA_ENV_PATH/etc/conda/activate.d"
    echo "# Auto-load ROS 2 Humble env" > "$CONDA_ENV_PATH/etc/conda/activate.d/ros2_humble_setup.sh"
    echo "$ROS2_SETUP_CMD" >> "$CONDA_ENV_PATH/etc/conda/activate.d/ros2_humble_setup.sh"
    chmod +x "$CONDA_ENV_PATH/etc/conda/activate.d/ros2_humble_setup.sh"

    echo -e "\nConda env '$ENV_NAME' created successfully!"
    echo -e "  - Python version: $ROS2_HUMBLE_PYTHON"
    echo -e "  - Auto-load ROS 2 Humble: Yes"

    echo -e "\n[Next Steps]"
    echo -e "  1. Activate env:        conda activate $ENV_NAME"
    echo -e "  2. Install dependencies: bash $(basename $0) --install"
    echo -e "  3. Deactivate env:      conda deactivate"
    echo -e "\n"

elif [[ "$1" == "--install" ]]; then
    if [[ -z "${CONDA_DEFAULT_ENV}" ]]; then
        echo "Error: No conda env activated!"
        echo "Please run 'conda activate xr-robotics-humble' first"
        exit 1
    fi
    ENV_NAME=${CONDA_DEFAULT_ENV}

    CURRENT_PYTHON=$(python --version 2>&1 | grep -oP '\d+\.\d+')
    if [[ "$CURRENT_PYTHON" != "3.10" ]]; then
        echo "Error: Conda env Python version mismatch (need 3.10 for ROS 2 Humble)"
        echo "Current Python: $CURRENT_PYTHON. Please recreate env with --conda parameter."
        exit 1
    fi

    # 核心修复：用环境变量$ROS_DISTRO检测ROS 2发行版（所有版本兼容）
    if [[ -z "$ROS_DISTRO" ]]; then
        echo "Error: ROS 2 environment not loaded! Please activate conda env first (it should auto-load ROS 2)"
        exit 1
    fi
    ROS2_DISTRO="$ROS_DISTRO"  # 直接读取环境变量，替代ros2 version命令
    if [[ "$ROS2_DISTRO" != "humble" ]]; then
        echo "Error: ROS 2 distro mismatch (need Humble, current: $ROS2_DISTRO)"
        exit 1
    fi

    echo -e "\nStarting dependency installation for env '$ENV_NAME' (ROS 2 Humble)..."
    
    conda install -c conda-forge libstdcxx-ng -y &>/dev/null
    pip install uv &>/dev/null
    uv pip install --upgrade pip &>/dev/null

    rm -rf dependencies &>/dev/null
    mkdir -p dependencies && cd dependencies

    echo "1. Installing XRoboToolkit-PC-Service-Pybind..."
    # git clone https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind.git &>/dev/null
    cd XRoboToolkit-PC-Service-Pybind
    bash setup_ubuntu.sh &>/dev/null
    cd ..

    echo "2. Installing R5 (dev/python_pkg branch)..."
    # git clone https://github.com/zhigenzhao/R5.git &>/dev/null
    cd R5
    git checkout dev/python_pkg &>/dev/null
    cd py/ARX_R5_python/
    uv pip install . &>/dev/null
    cd ../../../..

    echo "3. Installing xrobotoolkit_teleop..."
    uv pip install -e . 
    if [[ $? -eq 0 ]]; then
        echo -e "\nSuccess! All dependencies installed in conda env '$ENV_NAME'."
        echo -e "Test ROS 2 compatibility: Run 'python -c \"import rclpy\"'"
    else
        echo "Error: Failed to install xrobotoolkit_teleop"
        exit 1
    fi

else
    echo "Invalid argument! Usage:"
    echo "  1. Create conda env: bash $(basename $0) --conda [env-name]"
    echo "  2. Install dependencies: bash $(basename $0) --install"
    exit 1
fi
