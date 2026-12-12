# FUEL (HKUST Aerial Robotics, RA-L 2021) - replication image, ROS Noetic, CPU only, headless.
# "FUEL: Fast UAV Exploration Using Incremental Frontier Structure and Hierarchical Planning"
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__fuel:demo .
# Run the default headless exploration demo (office.pcd, the README Quick Start scene):
#   docker run --rm --name osrr_fuel -e ROS_DOMAIN_ID=4 -e NVIDIA_VISIBLE_DEVICES=void \
#       osrr/hkust-aerial-robotics__fuel:demo
# Options: -e MAPS="office office2 office3 pillar" -e TIMEOUT=400
# The README trigger (RViz "2D Nav Goal") is replaced by a /move_base_simple/goal message.
# The simulator uses the CPU pcl_render depth sensor (ENABLE_CUDA false, the upstream default).
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential libarmadillo-dev python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# NLopt v2.7.1 as required by the README
RUN git clone --depth 1 -b v2.7.1 https://github.com/stevengj/nlopt.git /tmp/nlopt \
    && cmake -S /tmp/nlopt -B /tmp/nlopt/build -DCMAKE_BUILD_TYPE=Release \
         -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
    && make -C /tmp/nlopt/build -j4 install && ldconfig && rm -rf /tmp/nlopt

COPY fuel_planner /catkin_ws/src/FUEL/fuel_planner
COPY uav_simulator /catkin_ws/src/FUEL/uav_simulator
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j6

# map_ros.cpp appends "time:<s>,vol:<m3>" (known volume inside the exploration box) to this
# hard-coded author path; create it so the exploration curve is recorded without code changes.
RUN mkdir -p /home/boboyu/workspaces/plan_ws/src/fast_planner/exploration_manager/resource

COPY docker /opt/demo
ENV ROS_MASTER_URI=http://localhost:11304 ROS_DOMAIN_ID=4
CMD ["/opt/demo/run_demo.sh"]
