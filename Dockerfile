# ELite (Gil, Lee, Kim, Kim, "Ephemerality meets LiDAR-based Lifelong Mapping", ICRA 2025)
# Pure Python (Open3D 0.18 + NumPy/SciPy), CPU only. No GPU, no ROS.
#
# Build:
#   docker build -t osrr/dongjae0107__elite:demo .
#
# Default demo (headless, self-terminating). If ParkingLot sessions 01 and 02 are mounted at
# /opt/ELite/data/parkinglot (layout of scripts/download_parkinglot.sh), it runs the upstream
# two-session example; otherwise it generates a synthetic two-session LiDAR scene (moving car,
# removed parked car, new parked car) and checks alignment / dynamic removal / map update:
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --name osrr_elite osrr/dongjae0107__elite:demo
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --name osrr_elite \
#       -v <data>/parkinglot:/opt/ELite/data/parkinglot osrr/dongjae0107__elite:demo
#   DEMO_MODE=synthetic|parkinglot forces one of the two modes.
#
# Download the ParkingLot data (Google Drive, ~365 MB per session) inside the container:
#   docker run --rm -v <data>:/opt/ELite/data osrr/dongjae0107__elite:demo bash scripts/download_parkinglot.sh
#
# Upstream entry point with your own config (viz_* must be false without a display):
#   docker run --rm -v <data>:/opt/ELite/data osrr/dongjae0107__elite:demo python3 run_elite.py <config.yaml>

FROM python:3.10-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 PYTHONUNBUFFERED=1

# libgl1/libgomp1/libx11 are needed to import open3d even when nothing is rendered
RUN apt-get update && apt-get install -y --no-install-recommends \
        libgl1 libgomp1 libx11-6 libusb-1.0-0 unzip \
    && rm -rf /var/lib/apt/lists/*

# requirements.txt only lists open3d/loguru/gdown; the code also imports scipy, tqdm, yaml and
# matplotlib (cm.get_cmap, removed in matplotlib 3.9). open3d 0.18 is built against NumPy 1.x.
RUN pip install "numpy==1.26.4" "open3d==0.18.0" "scipy==1.13.1" "matplotlib==3.8.4" \
        "tqdm" "pyyaml" "loguru" "gdown"

# alignment/map_zipper.py imports alignment/matcher/pygicp_scan_matcher.py, which does
# `import pygicp` unconditionally, so the "optional" fast_gicp bindings are required to run at all.
# Built CPU-only (GICP/VGICP; the CUDA VGICP variant is not needed by PyGICPScanMatcher).
ARG FAST_GICP_COMMIT=0e7ec1441c99f7be453db2ea216d5de029387417
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git libpcl-dev libeigen3-dev \
    && git clone https://github.com/koide3/fast_gicp.git /tmp/fast_gicp \
    && cd /tmp/fast_gicp && git checkout ${FAST_GICP_COMMIT} && git submodule update --init --recursive \
    && pip install setuptools "pybind11==2.13.6" \
    && CMAKE_PREFIX_PATH=$(python3 -m pybind11 --cmakedir) MAKEFLAGS=-j8 python3 setup.py install \
    && cd / && rm -rf /tmp/fast_gicp && rm -rf /var/lib/apt/lists/* \
    && python3 -c "import pygicp; print('pygicp ok')"

WORKDIR /opt/ELite
COPY . /opt/ELite
RUN pip install --no-deps -e . && chmod +x docker/run_demo.sh \
    && python3 -c "import open3d, run_elite; print('open3d', open3d.__version__)"

CMD ["/opt/ELite/docker/run_demo.sh"]
