FROM osrf/ros:jazzy-desktop-full
RUN apt update -y && apt install -y python3-pip tmux #&& rm -rf /var/lib/apt/lists/*
COPY --from=ghcr.io/casey/just:latest /just /usr/local/bin/
COPY --from=ghcr.io/astral-sh/ruff:latest /ruff /usr/local/bin
RUN --mount=type=bind,source=requirements.txt,target=requirements.txt \
    pip install --no-cache-dir --break-system-packages -r requirements.txt
COPY justfile /usr/local/share/
RUN echo 'ALL ALL=(ALL:ALL) NOPASSWD:ALL' >> /etc/sudoers
COPY justfile /usr/local/share/
