FROM ros:jazzy-ros-base-noble
RUN apt update -y && apt install -y python3-pip && rm -rf /var/lib/apt/lists/*
COPY --from=ghcr.io/casey/just:latest /just /usr/local/bin/
COPY --from=ghcr.io/astral-sh/ruff:latest /ruff /usr/local/bin
RUN pip install --break-system-packages colcon-lint
COPY justfile /usr/local/share/