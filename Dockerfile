FROM ros:lyrical-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      mosquitto python3-paho-mqtt python3-numpy ros-lyrical-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY TwoGrip-TG200-IODD1.1.xml mosquitto.conf run.sh ./
COPY src src
COPY web web
COPY tests tests
EXPOSE 1883 9001 8080
ENTRYPOINT ["/app/run.sh"]
