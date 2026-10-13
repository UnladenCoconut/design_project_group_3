FROM osrf/ros:jazzy-desktop-full
RUN apt update -y && apt install -y python3-pip #&& rm -rf /var/lib/apt/lists/*
COPY --from=ghcr.io/casey/just:latest /just /usr/local/bin/
COPY --from=ghcr.io/astral-sh/ruff:latest /ruff /usr/local/bin
RUN pip install --break-system-packages colcon-lint git+https://github.com/ruffsl/colcon-cache.git
COPY justfile /usr/local/share/
RUN echo 'ALL ALL=(ALL:ALL) NOPASSWD:ALL' >> /etc/sudoers
COPY justfile /usr/local/share/