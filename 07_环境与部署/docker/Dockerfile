# Student ROS2 image: same base and ros_tcp_endpoint pin as the reference image, but only the two student packages
# are built. No reference algorithms, models or test suites are part of this image.
FROM ros:jazzy-ros-base@sha256:8eed0a4669bbf43ee331878a4c39bd8ebddea8e3312a58b4fae8edb14526b617
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY dependencies/apt.sources /etc/apt/sources.list.d/ubuntu.sources
COPY dependencies/ros-snapshots.asc /usr/share/keyrings/hbut-ros-snapshots.asc
ARG APT_DOWNLOAD_JOBS=12
RUN unlink /etc/apt/sources.list.d/ros2.sources \
    && apt-get -o Acquire::Retries=6 -o APT::Update::Error-Mode=any update \
    && packages=(git ca-certificates python3-colcon-common-extensions python3-pytest \
       python3-opencv python3-numpy python3-venv ros-jazzy-cv-bridge \
       ros-jazzy-rclpy ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs \
       ros-jazzy-std-msgs ros-jazzy-rosgraph-msgs ros-jazzy-launch-ros) \
    && apt-get --print-uris install -y --no-install-recommends "${packages[@]}" \
       | sed -n "s/^'\([^']*\)' \([^ ]*\) [0-9][0-9]* \(.*\)$/\1 \2 \3/p" \
       | xargs -r -L 1 -P "$APT_DOWNLOAD_JOBS" sh -c \
         '/usr/lib/apt/apt-helper -o Acquire::Retries=6 download-file "$1" "/var/cache/apt/archives/$2" "$3"' apt-prefetch \
    && apt-get -o Acquire::Retries=6 install -y --no-install-recommends "${packages[@]}" \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv --system-site-packages /opt/vision-env
ENV PATH="/opt/vision-env/bin:${PATH}" \
    PYTHONPATH="/opt/vision-env/lib/python3.12/site-packages" \
    PYTHONUNBUFFERED=1
WORKDIR /opt/restaurant_ws
COPY dependencies/ros-tcp-endpoint src/ros_tcp_endpoint
COPY src/restaurant_sim_bridge src/restaurant_sim_bridge
COPY src/restaurant_delivery_student src/restaurant_delivery_student
RUN source /opt/ros/jazzy/setup.bash && colcon build --event-handlers console_direct+
COPY prior /prior
COPY entrypoint.sh /student_entrypoint.sh
RUN chmod +x /student_entrypoint.sh
EXPOSE 10000 8088
# Runtime only reads the installed workspace and the editable host source.
ENV HOME=/tmp
USER 65532:65532
ENTRYPOINT ["/student_entrypoint.sh"]
CMD ["ros2", "launch", "restaurant_delivery_student", "delivery.launch.py"]
