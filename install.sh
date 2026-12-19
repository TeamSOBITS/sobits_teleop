# !/bin/bash

echo "╔══╣ Setup: SOBITS TELEOP (STARTING) ╠══╗"


# Keep track of the current directory
DIR=`pwd`
cd ..

# Download required packages
ros_packages=(
    "keyboard_joy"
    "ros_tcp_endpoint"
    "sobits_interfaces"
    # Hand description packages (end effectors of the robots and the floating rigs).
    "en02_op_description|https://github.com/MrKeith99/en02_op_description.git|jazzy-devel"
    # yubi_description: airoa-org/yubi-sw with our hand-package split until airoa-org merges it.
    "yubi-sw|${YUBI_SW_URL:-https://github.com/MrKeith99/yubi-sw.git}|${YUBI_SW_BRANCH:-feat/hand-description-split}"
    "sobits_robot_descriptor"
)

names=()
for entry in "${ros_packages[@]}"; do
    IFS='|' read -r name url branch <<< "${entry}"
    url=${url:-https://github.com/TeamSOBITS/${name}.git}
    branch=${branch:-$ROS_DISTRO-devel}
    names+=("${name}")
    if [ -d "${name}" ]; then
        echo "Skipping clone: ${name} already exists."
    else
        echo "Cloning: ${name} (${branch})"
        git clone --recurse-submodules -b "${branch}" "${url}" "${name}"
    fi

    # Check if install.sh exists in each package
    if [ -f ${name}/install.sh ]; then
        echo "Running install.sh in ${name}."
        (cd ${name} && bash install.sh)
    fi
done

# Every ROS dependency is declared in the package.xml files and comes from
# rosdep; jstest-gtk is the only apt package here (it has no rosdep key).
sudo apt-get update
sudo apt-get install -y jstest-gtk

# Rosdep also resolves the cloned sibling packages' dependencies
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update
rosdep install -r -y -i --from-paths ${DIR}
for pkg in "${names[@]}"; do
    rosdep install -r -y -i --from-paths ${DIR}/../${pkg}
done

# Hand retargeting backend:=dex (EN02-OP): dex_retargeting into the user site. Its pinocchio wheel
# clashes with ros-jazzy-eigenpy on import; scripts/hand_retarget_dex.py:import_dex() handles that.
python3 -m pip install --user --break-system-packages dex_retargeting==0.5.0

# Download ds4drv for dualshock 4
sudo pip install ds4drv --break-system-packages
sudo apt update
sudo apt install bluez -y
PYTHON_VER=$(python3 -c "import sys; print(f'python{sys.version_info.major}.{sys.version_info.minor}')")
sudo sed -i 's/SafeConfigParser/ConfigParser/g' /usr/local/lib/${PYTHON_VER}/dist-packages/ds4drv/config.py
sudo pip install evdev==1.8.0 --break-system-packages


# Download adb for android controller support
sudo apt install adb -y
sudo usermod -aG plugdev $USERNAME
cat <<'EOF' | sudo tee /etc/udev/rules.d/50-oculus.rules
SUBSYSTEM=="usb", ATTR{idVendor}=="2833", ATTR{idProduct}=="5013", MODE="0666", GROUP="plugdev", SYMLINK+="oculus%n"
SUBSYSTEM=="usb", ATTR{idVendor}=="2833", ATTR{idProduct}=="5012", MODE="0666", GROUP="plugdev", SYMLINK+="oculus%n"
SUBSYSTEM=="usb", ATTR{idVendor}=="2833", ATTR{idProduct}=="5011", MODE="0666", GROUP="plugdev", SYMLINK+="oculus%n"
SUBSYSTEM=="usb", ATTR{idVendor}=="2833", ATTR{idProduct}=="5010", MODE="0666", GROUP="plugdev", SYMLINK+="oculus%n"
EOF
sudo udevadm control --reload-rules
sudo udevadm trigger

# Install udev rules for ds4drv (/dev/uinput write access)
sudo curl -fsSL https://raw.githubusercontent.com/chrippa/ds4drv/master/udev/50-ds4drv.rules \
    -o /etc/udev/rules.d/50-ds4drv.rules
sudo udevadm control --reload-rules
sudo udevadm trigger


# Go back to previous directory
cd ${DIR}

echo "╚══╣ Setup: SOBITS TELEOP (FINISHED) ╠══╝"
