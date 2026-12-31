# The simulation for Render (render.yaml). On your own computer you don't need this: see README.md.
FROM python:3.12-slim-bookworm

# MediaPipe and OpenCV load these even without a screen
RUN sed -i 's|http://|https://|' /etc/apt/sources.list.d/debian.sources \
 && apt-get update \
 && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 libegl1 libgles2 \
 && rm -rf /var/lib/apt/lists/*

# mediapipe brings OpenCV and numpy with it
RUN pip install --no-cache-dir "mediapipe==0.10.21" "pygame==2.6.1"

RUN useradd --create-home app
WORKDIR /app
COPY config.py main.py sim.py sim_browser.py gestures.py ./
COPY kinematics ./kinematics
COPY web ./web
USER app

ENV HOST=0.0.0.0 PORT=10000 PYTHONUNBUFFERED=1
CMD ["python", "sim_browser.py"]
