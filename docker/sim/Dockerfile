FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
ca-certificates curl gnupg lsb-release \
&& curl -fsSL --proto '=https' --proto-redir '=https' --tlsv1.2 https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
&& echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
> /etc/apt/sources.list.d/gazebo-stable.list \
&& apt-get update && apt-get install -y --no-install-recommends \
gz-harmonic libgz-sim8-dev libzmq3-dev cppzmq-dev \
libqt5svg5 qt5-image-formats-plugins libgl1-mesa-dri mesa-vulkan-drivers libglx-mesa0 libegl1 x11-utils \
build-essential cmake git python3 python3-pip python3-evdev \
&& apt-get clean && rm -rf /var/lib/apt/lists/*

USER ubuntu
ENV QT_QPA_PLATFORM=xcb
ENV GZ_SIM_RESOURCE_PATH=/sim/models:/sim/worlds
ENV GZ_SIM_SYSTEM_PLUGIN_PATH=/sim/plugin/build

WORKDIR /sim
