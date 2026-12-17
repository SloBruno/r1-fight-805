# R1 Fight 805 – Tk control UI + real_runner (+ optional MuJoCo sim), Ubuntu 22.04 / Python 3.10, x86_64.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    LANG=C.UTF-8 LC_ALL=C.UTF-8

# python3.10 + Tk (GUI), DejaVu fonts (GUI font), GL/X11 libs (MuJoCo viewer, sim only), iproute2/iputils (diagnostics)
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-venv python3-pip python3-tk tk \
        fonts-dejavu-core \
        libgl1 libglx-mesa0 libegl1 libglfw3 libxrandr2 libxinerama1 libxcursor1 libxi6 libx11-6 libxext6 \
        iproute2 iputils-ping ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Pinned Python deps (same versions as the validated host env ~/sim/envs/mujoco_g1)
COPY requirements.txt requirements.lock /opt/r1/
RUN python3 -m venv /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir --upgrade pip \
    && /opt/venv/bin/pip install --no-cache-dir -r /opt/r1/requirements.lock

# unitree_sdk2_python @ 814556d (vendored). Used from source: its wheel omits utils/lib/crc_*.so.
COPY vendor/unitree_sdk2_python /opt/unitree_sdk2_python
ENV PYTHONPATH=/opt/unitree_sdk2_python

# App code, policy pack and the R1 MuJoCo model
COPY app /opt/r1/app
COPY models/r1 /opt/r1/models/r1
ENV R1_MODELS_DIR=/opt/r1/models/r1 \
    R1_SIM_PYTHON=/opt/venv/bin/python \
    PATH=/opt/venv/bin:$PATH

# Writable home/state for any --user uid (logs, session lock, incident marker go under /data)
RUN mkdir -p /data && chmod 1777 /data && ln -s /data/logs /opt/r1/app/logs
COPY entrypoint.sh /usr/local/bin/r1-fight
RUN chmod +x /usr/local/bin/r1-fight

WORKDIR /opt/r1/app
ENTRYPOINT ["/usr/local/bin/r1-fight"]
CMD ["real"]
