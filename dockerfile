FROM arm64v8/ros:noetic

ENV DEBIAN_FRONTEND=noninteractive

ARG USERNAME=ubuntu
ARG USER_UID=1000
ARG USER_GID=$USER_UID

RUN if ! id -u $USER_UID >/dev/null 2>&1; then \
        groupadd --gid $USER_GID $USERNAME && \
        useradd -s /bin/bash --uid $USER_UID --gid $USER_GID -m $USERNAME; \
    fi && \
    apt-get update && \
    apt-get install -y --no-install-recommends sudo && \
    echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME && \
    chmod 0440 /etc/sudoers.d/$USERNAME && \
    rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-venv \
    python3-empy \
    python3-opencv \
    ros-noetic-backward-ros \
    ros-noetic-image-transport \
    ros-noetic-camera-info-manager \
    ros-noetic-image-geometry \
    ros-noetic-joy \
    ros-noetic-ackermann-msgs \
    ros-noetic-rqt \
    ros-noetic-rqt-graph \
    ros-noetic-robot-state-publisher \
    ros-noetic-xacro \
    ros-noetic-rtabmap-ros \
    ros-noetic-backward-ros \
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    ros-noetic-image-geometry \
    ros-noetic-camera-info-manager \
    python3-pyside2.qtcore \
    python3-pyside2.qtgui \
    python3-pyside2.qtwidgets \
    ros-noetic-python-qt-binding \
    python3-pyqt5 \
    python3-pyqt5.qtquick \
    python3-pyqt5.qtsvg \
    python3-pyqt5.qtwebkit
    nano \
    git \
    x11-apps \
    udev \
    v4l-utils \
    usbutils \
    mesa-utils \
    libuvc-dev \
    libusb-1.0-0-dev \
    ros-noetic-rviz \
    && rm -rf /var/lib/apt/lists/*


# 2. 在 Docker 內建立專屬的 Python 虛擬環境
RUN python3 -m venv /opt/yolo_env
# 3. 升級 pip 並安裝 Ultralytics 及 ROS Python 核心套件
RUN /opt/yolo_env/bin/pip install --no-cache-dir --upgrade pip && \
    /opt/yolo_env/bin/pip install --no-cache-dir \
    ultralytics \
    rospkg \
    catkin_pkg \
    wheel \
    pyyaml \
    netifaces &&\
    /opt/yolo_env/bin/pip install --no-build-isolation --no-use-pep517 git+https://github.com/eric-wieser/ros_numpy.git
    #/opt/yolo_env/bin/pip install --no-cache-dir git+https://github.com/RobLibs/Rosmaster_Lib@V3.3.9 ipywidgets

USER $USERNAME

RUN sudo usermod --append --groups video $USERNAME

RUN git config --global user.name willywillywill && \
    git config --global user.email 11013063@gm.hnvs.cy.edu.tw

RUN rosdep update

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc && \
    echo "source ./devel/setup.bash" >> ~/.bashrc
ENV PATH="/opt/yolo_env/bin:$PATH"

# pip install --no-cache-dir git+https://github.com/RobLibs/Rosmaster_Lib@V3.3.9 ipywidgets