# Lightweight Python 3.12 container for KISS-SLAM (MIT).
# kiss-slam==0.0.2 publishes prebuilt manylinux/macOS wheels only (no Windows
# wheel) and its map-closures dependency constrains scipy<1.18, so keeping it
# isolated here leaves the host uv environment untouched (D-021).
FROM python:3.12-slim-bookworm

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libegl1 \
        libgl1 \
        libglib2.0-0 \
        libgomp1 \
        libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir \
    "kiss-slam==0.0.2" \
    "pydantic>=2.0" \
    "pyyaml>=6.0.4" \
    "rosbags>=0.10,<0.12"

ENV PYTHONPATH=/ws/src
WORKDIR /ws
