# Editable MuJoCo support for the student lab. Build the student Jazzy base first.
ARG BASE_IMAGE=hbut-ros2-student:dev
FROM ${BASE_IMAGE}
USER root
COPY requirements.lock /tmp/hbut-motion-requirements.lock
RUN /opt/vision-env/bin/python3 -m pip install --no-cache-dir --only-binary=:all: --require-hashes \
        --target /opt/motion-deps -r /tmp/hbut-motion-requirements.lock
WORKDIR /opt/motion
COPY motion ./motion
COPY config ./config
COPY assets.core.manifest.json .
COPY assets/go2.xml assets/UNITREE_LICENSE ./assets/
COPY scripts ./scripts
ENV PYTHONPATH=/opt/motion-deps:/opt/motion
ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=45 GO2_EDITABLE_LAB=1
# Runtime only reads the installed workspace and the editable host source.
ENV HOME=/tmp
USER 65532:65532
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && exec /opt/vision-env/bin/python3 \"$@\"", "--"]
CMD ["-m", "motion.possession_lidar_node"]
