# FAST-LIVO (IROS 2022) - Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry.
# ROS 1 Noetic (Ubuntu 20.04, the newest the README supports), CPU only, headless (no rviz).
# Builds Sophus a621ff (non-templated), rpg_vikit (vikit_common/vikit_ros), a message-only
# livox_ros_driver stand-in and fast_livo with catkin_make.
#
# Build:
#   docker build --progress=plain -t osrr/hku-mars__fast-livo:demo .
#
# Data: NTU-VIRAL eee_03 (one of the benchmark sequences supported by launch/mapping_avia_ntu.launch;
# 2.0 GB zip -> 4.0 GB bag, Hugging Face mirror). The demo downloads it into /data if it is not there yet:
#   mkdir -p ntu && docker run --rm -v $PWD/ntu:/data osrr/hku-mars__fast-livo:demo \
#       /catkin_ws/src/fast_livo/docker/fetch_ntu_viral.sh /data eee_03
#
# Demo (roscore on a private port -> fastlivo_mapping with config/NTU_VIRAL.yaml (LIO + VIO) ->
# rosbag play of the sequence -> estimated trajectory vs Leica ground truth, ATE after SE(3)
# alignment; prints "[demo] RESULT: PASS|FAIL"; ~6.5 min at the default 0.5x playback):
#   docker run --rm --name osrr_fastlivo -v $PWD/ntu:/data osrr/hku-mars__fast-livo:demo
#
# Knobs (env): SEQ (default eee_03), PLAY_RATE (default 0.5), MAX_SEC (bag seconds to play, 0 = all),
# ATE_THRESH (m, default 0.5), ROS_MASTER_URI (default http://localhost:11354).

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git curl wget ca-certificates unzip \
        libeigen3-dev libpcl-dev libopencv-dev libboost-all-dev python3-dev \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge ros-noetic-tf \
        ros-noetic-eigen-conversions ros-noetic-image-transport ros-noetic-image-transport-plugins \
        ros-noetic-rosbag ros-noetic-nav-msgs ros-noetic-message-generation ros-noetic-cmake-modules \
        python3-numpy python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# Sophus, non-templated version (README: git checkout a621ff). so2.cpp assigns to
# std::complex::real()/imag(), which newer libstdc++ rejects -> set the complex value instead.
# This old Sophus installs no SophusConfig.cmake (only export(PACKAGE) of the build tree), so the
# source/build tree is kept in /opt/Sophus and Sophus_DIR points there.
RUN git clone https://github.com/strasdat/Sophus.git /opt/Sophus && cd /opt/Sophus && git checkout a621ff \
    && sed -i 's/unit_complex_.real() = 1.;/unit_complex_ = std::complex<double>(1., 0.);/; s/unit_complex_.imag() = 0.;//' sophus/so2.cpp \
    && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF \
    && make -j"$(nproc)" install && ldconfig && ls /opt/Sophus/build/SophusConfig.cmake

ENV Sophus_DIR=/opt/Sophus/build

# rpg_vikit (vikit_common + vikit_ros; vikit_py not needed); OpenCV 4 renamed the C constants
ARG VIKIT_COMMIT=10871da
RUN mkdir -p /catkin_ws/src && git clone https://github.com/uzh-rpg/rpg_vikit.git /catkin_ws/src/rpg_vikit \
    && git -C /catkin_ws/src/rpg_vikit checkout ${VIKIT_COMMIT} \
    && touch /catkin_ws/src/rpg_vikit/vikit_py/CATKIN_IGNORE \
    && sed -i 's/-march=native//g' /catkin_ws/src/rpg_vikit/vikit_common/CMakeLists.txt \
    && grep -rlE "CV_(RANSAC|INTER_LINEAR|WINDOW_AUTOSIZE)" /catkin_ws/src/rpg_vikit | xargs sed -i -E \
         's/\bCV_RANSAC\b/cv::RANSAC/g; s/\bCV_INTER_LINEAR\b/cv::INTER_LINEAR/g; s/\bCV_WINDOW_AUTOSIZE\b/cv::WINDOW_AUTOSIZE/g' 

COPY . /catkin_ws/src/fast_livo
# (in the image only) upstream quotes MP_PROC_NUM when the build host has 4-5 cores, which breaks omp_set_num_threads()
RUN cp -r /catkin_ws/src/fast_livo/docker/livox_ros_driver /catkin_ws/src/livox_ros_driver \
    && touch /catkin_ws/src/fast_livo/docker/CATKIN_IGNORE \
    && sed -i 's/-DMP_PROC_NUM="${PROC_NUM}"/-DMP_PROC_NUM=${PROC_NUM}/' /catkin_ws/src/fast_livo/CMakeLists.txt \
    && mkdir -p /catkin_ws/src/fast_livo/Log /catkin_ws/src/fast_livo/PCD

# messages first: upstream vio target lacks a dependency on the generated headers (race with -j>1)
RUN source /opt/ros/noetic/setup.bash && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release fast_livo_generate_messages_cpp > /tmp/catkin_msgs.log 2>&1 \
    && (catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" > /tmp/catkin.log 2>&1; grep -v "^\[ *[0-9]*%\]" /tmp/catkin.log | tail -n 120) \
    && test -x devel/lib/fast_livo/fastlivo_mapping

RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc
ENV ROS_MASTER_URI=http://localhost:11354
WORKDIR /catkin_ws
CMD ["/catkin_ws/src/fast_livo/docker/run_demo.sh"]
