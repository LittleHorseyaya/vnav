ARG ORB_BASE=orbslam:latest
FROM ${ORB_BASE}
COPY System.cc /workspace/ORB_SLAM3/src/System.cc
RUN touch /workspace/ORB_SLAM3/src/System.cc && cmake --build /workspace/ORB_SLAM3/build --target stereo_inertial_euroc -- -j1
