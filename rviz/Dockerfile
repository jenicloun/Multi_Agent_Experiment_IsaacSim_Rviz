# RViz 2만 실행하는 독립 이미지. Isaac Sim을 설치하지 않아도 성공본을 볼 수 있다.
FROM osrf/ros:jazzy-desktop
USER root
WORKDIR /workcell/application
COPY rviz/ ./rviz/
COPY playback/motion.py playback/task_timeline.json playback/robot_motion.bin ./playback/
COPY physics/workcell/body_names.json ./physics/workcell/
COPY licenses/ ./licenses/
COPY physics/models/robotiq_gripper/LICENSE.md ./physics/models/robotiq_gripper/
COPY environment.sh run.sh run_rviz.sh check.sh ./launcher/
COPY docs/launcher.md ./launcher/README.md
RUN cd launcher && sha256sum README.md environment.sh run.sh run_rviz.sh check.sh > launcher.sha256
RUN sha256sum --check --quiet rviz/files.sha256 \
    && /usr/bin/python3 -sB rviz/parts.py && test -x /opt/ros/jazzy/bin/rviz2
ENV LIBGL_ALWAYS_SOFTWARE=1
USER 1234:1234
ENTRYPOINT ["/bin/bash", "/workcell/application/rviz/start_rviz.sh"]
CMD ["playback"]
