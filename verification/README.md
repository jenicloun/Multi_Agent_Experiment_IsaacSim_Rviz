# 실행 자료와 마지막 결과 확인

프로젝트 최상위 폴더에서 명령을 실행합니다. [실행 방법](../README.md)과 [문제 해결](../INSTALL.md)을 함께 참고하세요.

## 실행 전 파일 확인

```bash
bash check.sh
```

이 검사는 인터넷이나 GPU가 필요하지 않습니다. 파일 내용으로 계산한 SHA-256 값이 배포 시의 검사표와 같은지 확인합니다.

| 검사표 | 확인하는 파일 |
| --- | --- |
| `verification/installer.sha256` | 안내서, 실행 스크립트, Dockerfile과 하위 검사표 |
| `verification/files.sha256` | 지도, 로봇 모델, 재생 자료와 물리 시뮬레이션 코드 |
| `rviz/files.sha256` | RViz 부품, 화면 설정, 표시 코드와 공통 재생 자료 |

Python 3이 있으면 [검사 프로그램](check_package.py)이 [기준값](reference.json)을 읽고 지도와 시작 자세, 주행 경로, 명령 순서와 재생 데이터를 확인합니다. [RViz 부품 검사](../rviz/parts.py)는 형상 파일과 연결된 로봇 부품을 확인합니다. Docker 이미지에서 실행 도구만 복사한 경우에는 `launcher.sha256`으로 그 폴더의 파일을 확인합니다.

## 물리 실행 후 결과 확인

`physics`를 실행한 방식에 맞춰 한 가지 명령만 사용하세요. Docker 명령의 `ACCEPT_EULA=Y`는 NVIDIA 이용 약관에 동의한 경우에만 지정합니다.

| 실행 방식 | 명령 | 결과 위치 |
| --- | --- | --- |
| Docker | `ACCEPT_EULA=Y bash check.sh result` | `robot-packing-state` 볼륨의 `current_state.json` |
| 설치형 | `bash check.sh installed` | 기본 경로 `.runtime/state/current_state.json` |

실행 중에는 `STARTING`, `ACTIVE`, `VERIFYING` 순서로 진행합니다. `DONE`은 완료, `FAILED`는 오류가 발생해 중단된 상태입니다.

완료 검사는 상자별 내용물, 두 상자의 도착 위치, 관절 명령과 주행 예약, 물체를 놓고 팔을 복귀시킨 순서를 확인합니다. 마지막에 표시되는 위치와 회전 차이는 각각 밀리미터와 도 단위의 최대값입니다.

- 결과가 없으면 `playback`을 실행했는지, 물리 계산이 끝났는지 확인하세요.
- 자료 오류가 나오면 처음 표시된 파일명을 확인하고 원본 배포본을 빈 폴더에 다시 풀어 검사하세요.
- `FAILED`가 나오면 시뮬레이션 터미널에 표시된 첫 오류부터 확인하세요.
