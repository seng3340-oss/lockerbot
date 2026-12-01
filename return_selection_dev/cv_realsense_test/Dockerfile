ARG BASE_IMAGE=soeun0127/ros2-robot-dev:jazzy-rs
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# Separate environment and image. Existing rs_dev/robot ROS Python is unchanged.
RUN python3 -m venv --without-pip --system-site-packages /opt/cv-venv \
    && python3 -m pip --python /opt/cv-venv install --no-cache-dir \
       torch==2.9.1 torchvision==0.24.1 --index-url https://download.pytorch.org/whl/cpu \
    && python3 -m pip --python /opt/cv-venv install --no-cache-dir \
       ultralytics-opencv-headless==8.4.220 numpy==1.26.4 opencv-python-headless==4.11.0.86
ENV PYTHONDONTWRITEBYTECODE=1 YOLO_CONFIG_DIR=/tmp/ultralytics MPLCONFIGDIR=/tmp/matplotlib \
    YOLO_AUTOINSTALL=false OMP_NUM_THREADS=4 MKL_NUM_THREADS=4
COPY . /opt/object-cv
WORKDIR /opt/object-cv
ENTRYPOINT ["/opt/cv-venv/bin/python", "/opt/object-cv/object_probe.py"]
CMD ["--source", "check"]
