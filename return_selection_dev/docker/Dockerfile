ARG BASE_IMAGE=soeun0127/ros2-robot-dev:jazzy-rs
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN python3 -c 'import pymodbus; assert pymodbus.__version__ == "3.16.2", pymodbus.__version__'
COPY return_selection_dev /opt/lockerbot/return_selection_dev
COPY ws_cobot2/src/lockerbot_interfaces /opt/lockerbot/ws_cobot2/src/lockerbot_interfaces
COPY ws_cobot2/src/lockerbot_storage /opt/lockerbot/ws_cobot2/src/lockerbot_storage
COPY ws_dsr/src/doosan-robot2/dsr_msgs2 /opt/lockerbot/ws_dsr/src/doosan-robot2/dsr_msgs2
COPY ws_dsr/src/onrobot-ros2/onrobot_rg_msgs /opt/lockerbot/ws_dsr/src/onrobot-ros2/onrobot_rg_msgs
COPY ws_dsr/src/onrobot-ros2/onrobot_rg_control /opt/lockerbot/ws_dsr/src/onrobot-ros2/onrobot_rg_control
RUN bash /opt/lockerbot/return_selection_dev/docker/build_overlay.sh /opt/lockerbot \
    && touch /opt/lockerbot/.lockerbot-project-overlay
ENV PYTHONDONTWRITEBYTECODE=1
WORKDIR /opt/lockerbot/return_selection_dev
ENTRYPOINT ["/bin/bash", "/opt/lockerbot/return_selection_dev/docker/entrypoint.sh"]
CMD ["bash"]
