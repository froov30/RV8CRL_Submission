# Reproducible build/test environment. Build from the repository root:
#   docker build -f docker/Dockerfile -t rv8crl .
#   docker run --rm -it rv8crl ./scripts/reproduce.sh --quick
FROM ros:humble-ros-base@sha256:1813d3c85d7f96ff7d3012d865204583255740182db5d0065f8f8cd029a83138

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip python3-vcstool python3-colcon-common-extensions git \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY requirements.txt rv8crl.repos ./
COPY scripts/bootstrap.sh scripts/
RUN pip3 install --no-cache-dir -r requirements.txt && ./scripts/bootstrap.sh

COPY . .
RUN apt-get update && rosdep update --rosdistro humble \
    && rosdep install -y --rosdistro humble --from-paths . --ignore-src \
    && rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/humble/setup.sh && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
RUN echo "source /ws/install/setup.bash" >> /root/.bashrc
