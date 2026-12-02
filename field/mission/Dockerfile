ARG BASE_IMAGE
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
COPY src/far_planner /opt/p9_ws/src/far_planner
RUN source /opt/ros/jazzy/setup.bash && source /opt/p9_ws/install/setup.bash && cd /opt/p9_ws && \
    CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS="-j2" colcon build --packages-select far_planner \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
COPY field/point-nav/overlay/attended_contract.py field/point-nav/overlay/guard_core.py field/point-nav/overlay/guard_node.py field/point-nav/overlay/terrain_filter.py /opt/p9_ws/install/go2_p9_navigation/lib/python3.12/site-packages/go2_p9_navigation/
COPY field/point-nav/overlay/navigation.launch.py /opt/p9_ws/install/go2_p9_navigation/share/go2_p9_navigation/launch/
COPY field/point-nav/defaults/navigation-point.json /opt/p9-mission/navigation.json
COPY field/mission/far_driver.py field/mission/far.launch.py field/mission/route.py field/mission/posture.py /opt/p9-mission/
ENTRYPOINT ["/usr/local/bin/p9explore-entrypoint"]
