# The container the arm programs are built and run in: Ubuntu 20.04, ROS Noetic, the
# compilers and the gripper's library. The two libbarretts and the programs are not in
# it: `wam build` builds them from the folders on the computer (docs/two-libbarretts.md).
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget ca-certificates procps psmisc tmux iproute2 iputils-ping can-utils \
        libeigen3-dev libgsl-dev libncurses-dev libboost-system-dev libboost-thread-dev libboost-python-dev \
        python3-pip python3-dev python3-yaml \
        ros-noetic-joy ros-noetic-joy-teleop ros-noetic-std-srvs ros-noetic-sensor-msgs ros-noetic-diagnostic-updater \
        ros-noetic-geometry-msgs ros-noetic-visualization-msgs ros-noetic-rostest \
    && rm -rf /var/lib/apt/lists/*

# libconfig with Barrett's patch; both libbarretts read their .conf files with it
ARG LIBCONFIG=libconfig-1.4.5-PATCHED-NOTHROW.tar.gz
RUN cd /tmp && wget -q https://web.barrett.com/support/WAM_Installer/$LIBCONFIG \
    && echo "8dafa6806ff51d239350d2aed3cb5b74e5c856c2d194e2a597472fe09c3c947f  $LIBCONFIG" | sha256sum -c \
    && tar xf $LIBCONFIG && cd libconfig-1.4.5 && ./configure && make -j4 && make install && ldconfig \
    && rm -r /tmp/libconfig*

# libgripper (Robotiq and BarrettHand), and the ROS packages for the BarrettHand
RUN git clone -q https://github.com/dmiller12/libgripper.git /opt/libgripper \
    && git -C /opt/libgripper checkout -q 2ddb4c7 \
    && cmake -S /opt/libgripper/libgripper -B /tmp/gripper -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/gripper -j4 && cmake --install /tmp/gripper && ldconfig && rm -r /tmp/gripper \
    && mkdir -p /opt/gripper_ws/src && ln -s /opt/libgripper/gripper_ros_common /opt/gripper_ws/src/ \
    && git clone -q https://github.com/dmiller12/bhand_mux.git /opt/gripper_ws/src/bhand_mux \
    && git -C /opt/gripper_ws/src/bhand_mux checkout -q a25de36 \
    && . /opt/ros/noetic/setup.sh && cd /opt/gripper_ws && catkin_make

# the dynamics fit (wam cal fit)
COPY ident/requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --no-cache-dir --upgrade pip && python3 -m pip install --no-cache-dir -r /tmp/requirements.txt

# the folders belong to the computer's user, the container runs as root
RUN git config --system --add safe.directory '*'

WORKDIR /home/user/wam_ros
CMD ["sleep", "infinity"]
