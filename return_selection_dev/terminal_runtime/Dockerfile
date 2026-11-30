FROM lockerbot-return-selection:jazzy-rs
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# Build the existing Doosan source inside Docker only. No hardware is launched.
RUN apt-get update && apt-get install -y --no-install-recommends \
      libpoco-dev ros-jazzy-backward-ros \
    && rm -rf /var/lib/apt/lists/*
COPY robot_src /opt/lockerbot/robot_ws/src
ARG DRCF_VER=2
ARG BUILD_JOBS=2
# Limit compilation memory on 8 GB laptops; cache the interfaces separately.
RUN source /opt/ros/jazzy/setup.bash && cd /opt/lockerbot/robot_ws \
    && MAKEFLAGS=-j${BUILD_JOBS} CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} colcon build --parallel-workers 1 \
       --packages-select dsr_common2 dsr_msgs2 dsr_description2 dsr_hardware2 \
       --cmake-args -DBUILD_TESTING=OFF -DDRCF_VER=${DRCF_VER} -DCMAKE_BUILD_TYPE=Release \
          "-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG"
COPY guard_controller.py /opt/lockerbot/guard_controller.py
RUN python3 /opt/lockerbot/guard_controller.py /opt/lockerbot/robot_ws/src/dsr_controller2/src/dsr_controller2.cpp \
    && source /opt/lockerbot/robot_ws/install/setup.bash && cd /opt/lockerbot/robot_ws \
    && MAKEFLAGS=-j${BUILD_JOBS} CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} colcon build --parallel-workers 1 \
       --packages-select dsr_controller2 \
       --cmake-args -DBUILD_TESTING=OFF -DDRCF_VER=${DRCF_VER} -DCMAKE_BUILD_TYPE=Release \
          "-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG"
# Keep the compiled driver cache when only application/settings/docs change.
COPY app_snapshot /opt/lockerbot/return_selection_dev
CMD ["bash"]
