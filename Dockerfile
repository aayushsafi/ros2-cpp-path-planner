# Planner library, unit tests and ROS 2 package, built on ROS 2 Jazzy.
FROM ros:jazzy

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-colcon-common-extensions \
 && rm -rf /var/lib/apt/lists/*

# Copy the repo into a colcon workspace
WORKDIR /ws/src/ros2-cpp-path-planner
COPY . .

# 1) Planner library + command-line tool + unit tests
RUN cmake -S core -B core/build \
 && cmake --build core/build \
 && ctest --test-dir core/build --output-on-failure \
 && cp core/build/plan /usr/local/bin/plan

# 2) ROS 2 package
WORKDIR /ws
RUN . /opt/ros/jazzy/setup.sh && colcon build
RUN echo "source /ws/install/setup.bash" >> /root/.bashrc

# Default: plan a path on the included map and write path.ppm to /out
ENV MAP_DIR=/ws/src/ros2-cpp-path-planner/maps
WORKDIR /out
CMD plan 0.1 2.2 2.5 -0.4 $MAP_DIR/room_v2.yaml $MAP_DIR/room_v2.pgm
