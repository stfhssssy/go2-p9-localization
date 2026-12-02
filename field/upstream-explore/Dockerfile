ARG BASE_IMAGE
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
COPY restore_tare.py /opt/p9-upstream/
RUN python3 /opt/p9-upstream/restore_tare.py /opt/p9-tare-build-inputs/tare-b6760adb4280b379567c76f4e684ce628e28ef71.tar.gz /tare_ws && \
    BUILD_JOBS=2 bash /opt/p9-tare-build/compile_tare.sh && \
    cmp /tare_ws/src/tare_planner/config/indoor.yaml /tare_ws/install/tare_planner/share/tare_planner/indoor.yaml
COPY stack.launch.py sport.py wait_inputs.py smoke.py /opt/p9-upstream/
ENTRYPOINT ["/usr/local/bin/p9explore-entrypoint"]
RUN /usr/local/bin/p9explore-entrypoint python3 /opt/p9-upstream/smoke.py
