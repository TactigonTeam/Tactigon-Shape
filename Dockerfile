#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Project Name:
# Tactigon Soul - Shape
# 
# Release date: 30/09/2025
# Release version: 1.0
#
# Contributors:
# - Massimiliano Bellino
# - Stefano Barbareschi
#********************************************************************************/


FROM eprosima/vulcanexus:jazzy-base

ENV DEBIAN_FRONTEND=noninteractive
ENV PIP_BREAK_SYSTEM_PACKAGES=1

RUN apt-get update && apt-get install -y \
    python3-pip \
    bluetooth \
    bluez \
    libbluetooth-dev \
    pkg-config \
    build-essential \
    libportaudio2 portaudio19-dev \
    xvfb xserver-xorg-core libice6 libxrender1 libfontconfig1 libglib2.0-0 \
    curl \
    iproute2 \
    net-tools \
    bash \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

COPY ros/msgs /app/msgs
COPY tactigon_shapes/modules/ros2/packages/my_package /app/my_package
COPY tactigon_shapes/modules/ros2/packages/federico_package /app/federico_package
COPY tactigon_shapes/modules/ros2/packages/mqtt_connection_package /app/mqtt_connection_package



SHELL ["/bin/bash", "-c"]
RUN rm -rf /app/build /app/install /app/log && \
    source /opt/vulcanexus/jazzy/setup.bash && \
    colcon build
    
COPY ./requirements.txt /app/requirements.txt
COPY tactigon_shapes /app/tactigon_shapes
COPY main.py /app/main.py

RUN pip install --no-cache-dir --ignore-installed -r /app/requirements.txt

EXPOSE 5123
EXPOSE 50007

HEALTHCHECK --interval=30s --timeout=5s --start-period=5s --retries=3 CMD curl -f http://localhost:5123/ || exit 1

CMD ["/bin/bash", "-c", "source /opt/vulcanexus/jazzy/setup.bash && source /app/install/setup.bash && exec python3 -m tactigon_shapes --address=0.0.0.0 --port=5123"]
