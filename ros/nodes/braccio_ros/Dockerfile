FROM eprosima/vulcanexus:jazzy-base

RUN apt-get update && apt-get install -y \
    python3-pip \
    bluez \
    dbus \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir --break-system-packages bleak

WORKDIR /app

COPY ./nodes/braccio_ros /app/braccio_ros
COPY ./msgs/braccio_ros_msgs /app/msgs/braccio_ros_msgs

RUN chmod +x /app/braccio_ros/entrypoint.sh

SHELL ["/bin/bash", "-c"]
RUN source /opt/vulcanexus/jazzy/setup.bash && \
    colcon build --packages-select braccio_ros_msgs && \
    colcon build --packages-select braccio_ros

ENTRYPOINT ["/app/braccio_ros/entrypoint.sh"]
