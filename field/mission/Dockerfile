ARG BASE_IMAGE
FROM ${BASE_IMAGE}
COPY field/point-nav/overlay/attended_contract.py field/point-nav/overlay/guard_core.py field/point-nav/overlay/guard_node.py field/point-nav/overlay/terrain_filter.py /opt/p9_ws/install/go2_p9_navigation/lib/python3.12/site-packages/go2_p9_navigation/
COPY field/point-nav/overlay/navigation.launch.py /opt/p9_ws/install/go2_p9_navigation/share/go2_p9_navigation/launch/
COPY field/point-nav/defaults/navigation-point.json /opt/p9-mission/navigation.json
COPY field/mission/far_driver.py field/mission/far.launch.py field/mission/route.py /opt/p9-mission/
ENTRYPOINT ["/usr/local/bin/p9explore-entrypoint"]
