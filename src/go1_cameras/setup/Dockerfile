# The camera setup screen: docker compose run --rm camera_setup
FROM ubuntu:24.04
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates \
        python3-venv \
        gstreamer1.0-tools \
        gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-bad \
        gstreamer1.0-libav \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /venv \
    && /venv/bin/pip install --no-cache-dir textual==8.2.8 paramiko==5.1.0
WORKDIR /app
COPY internal ./internal
COPY setup/*.py ./setup/
CMD ["/venv/bin/python", "setup/app.py"]
