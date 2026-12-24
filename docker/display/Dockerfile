# The display of docker/compose.macos.yaml: an X server without a screen (Xvnc), shown in the web browser (noVNC).
# From docker/display of https://github.com/MarinhoLab/sas_robot_driver_mujoco
FROM ubuntu:24.04

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        novnc \
        openbox \
        tigervnc-standalone-server \
        websockify && \
    rm -rf /var/lib/apt/lists/*

COPY start_display.sh /usr/local/bin/start_display.sh

EXPOSE 6080
CMD ["bash", "/usr/local/bin/start_display.sh"]
