# ==============================================================================
# Bad Apple!! ROS 2 - standalone development image
#
# This image is completely independent from any other workspace: it only
# needs a ROS 2 "lyrical" base image.  OpenCV (for decoding the mp4) and
# NumPy are already part of that image.
#
# The audio is played on the HOST side (see scripts/host_audio.py), so no
# audio libraries are required inside the container.
#
#   docker compose build
# ==============================================================================
FROM osrf/ros:lyrical-desktop-full

# NOTE: the names are intentionally not "UID"/"GID"/"USERNAME": those are
# often already set in the shell environment (and "UID" even means the user
# *name* in zsh), which would silently break the image.
ARG USER_UID=1000
ARG USER_GID=1000
ARG USER_NAME=rodep

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=lyrical
ENV HOME=/home/${USER_NAME}

# The base image owns uid/gid 1000 (the "ubuntu" user), so replace it with a
# user that matches the host user.  This keeps the mounted workspace
# accessible.
RUN set -eux; \
    if getent group "${USER_GID}" >/dev/null; then \
        groupdel "$(getent group "${USER_GID}" | cut -d: -f1)" || true; \
    fi; \
    if getent passwd "${USER_UID}" >/dev/null; then \
        userdel -r "$(getent passwd "${USER_UID}" | cut -d: -f1)" || true; \
    fi; \
    groupadd -g "${USER_GID}" "${USER_NAME}"; \
    useradd -m -u "${USER_UID}" -g "${USER_GID}" -s /bin/bash "${USER_NAME}"; \
    echo "${USER_NAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USER_NAME}"; \
    chmod 0440 "/etc/sudoers.d/${USER_NAME}"; \
    mkdir -p "/home/${USER_NAME}/.ros"; \
    chown -R "${USER_UID}:${USER_GID}" "/home/${USER_NAME}"

USER ${USER_NAME}
WORKDIR /workspace/ros2_ws

CMD ["/bin/bash"]
