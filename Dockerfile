# NVIDIA가 배포하는 같은 버전의 시뮬레이터에 검증한 임무만 추가한다.
FROM nvcr.io/nvidia/isaac-sim:6.0.1

USER root
RUN mkdir -p /workcell/state/kit /workcell/application \
    && chown -R 1234:1234 /workcell
WORKDIR /workcell/application
COPY --chown=1234:1234 desktop.py start_simulation.sh ./
COPY --chown=1234:1234 playback/ ./playback/
COPY --chown=1234:1234 physics/ ./physics/
COPY --chown=1234:1234 verification/ ./verification/
COPY --chown=1234:1234 licenses/ ./licenses/
# Docker Hub에서 이미지를 받은 사람이 복사해서 쓸 실행 파일과 안내서
COPY environment.sh run.sh run_rviz.sh check.sh ./launcher/
COPY docs/launcher.md ./launcher/README.md
RUN cd launcher && sha256sum README.md environment.sh run.sh run_rviz.sh check.sh > launcher.sha256

USER 1234:1234
ENV WORKCELL_CONTAINER=1 \
    ISAAC_SIM_ROOT=/isaac-sim \
    SIMULATION_STATE=/workcell/state \
    SIMULATION_KIT_CACHE=/workcell/state/kit \
    NVIDIA_DRIVER_CAPABILITIES=all \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONNOUSERSITE=1 \
    PRIVACY_CONSENT=N
RUN test -x /isaac-sim/python.sh && test -r /isaac-sim/VERSION \
    && /isaac-sim/kit/python/bin/python3 -sB verification/check_package.py
ENTRYPOINT ["/bin/bash", "/workcell/application/start_simulation.sh"]
CMD ["playback"]
