# STM32F411 펌웨어와 Mac 제어 도구

[f411](f411/) 안에서 STM32의 [모터 제어 코드](f411/Core/Src/main.c)와 Mac에서 실행하는 Python·Swift 도구를 함께 관리한다. 명령 단위와 출력 제한은 [시스템 설계](../docs/architecture.md)를 참고한다.

## Mac에서 빌드와 메모리 확인

저장소 루트에서 시작한다. [프리셋](f411/CMakePresets.json)은 Ninja와 Arm GNU 도구를 사용한다. CMake, Ninja, arm-none-eabi 도구가 PATH에 있어야 한다.

```bash
cd firmware/f411
cmake --preset Debug
cmake --build --preset Debug
arm-none-eabi-size build/Debug/f411.elf
arm-none-eabi-size -A build/Debug/f411.elf
```

같은 빌드 조건에서 변경 전후의 섹션 크기를 비교한다. 일반적인 1차 비교는 Flash에 text + data, 정적 RAM에 data + bss를 사용한다. 예약 영역의 포함 여부와 실제 배치는 [링커 스크립트](f411/STM32F411xx_FLASH.ld)와 링크 맵에서 확인한다. ELF 파일 자체 크기나 업로드한 바이너리 크기로 실행 중 최대 Stack·Heap 사용량을 판단할 수 없다.

## Jetson을 통한 무선 업로드

> 이 작업은 보드의 기존 펌웨어를 덮어쓰고 리셋한다. 주행을 종료하고 모터 구동을 차단한 뒤 대상 보드를 확인한다.

1. STM32의 ST-LINK를 Jetson에 연결한다. Jetson의 `st-flash`, SSH 호스트 확인, 브리지 종료 여부를 점검한다.
2. [업로드 스크립트](f411/flash_via_jetson.sh)에 고정된 Mac 도구 경로, ST-LINK 일련번호와 기록 주소 `0x08000000`이 실제 환경과 맞는지 확인한다.
3. VS Code에서 `firmware/f411`을 직접 열고 `Tasks: Run Task` → `Jetson으로 STM32 펌웨어 업로드`를 실행한다. [작업 설정](f411/.vscode/tasks.json)의 기본 대상은 `jetson@10.10.16.180`이다.
4. 스크립트가 Debug 빌드 후 바이너리를 전송하고 기록 영역을 다시 읽어 바이트 단위로 비교한다. `STM32 flash verified`가 출력되는지 확인한다. 별도로 통신과 정지 상태도 확인한다.

[업로드 시험 기록](../docs/history/03-wireless-stm32-upload.md)에는 당시의 기록 크기와 무부하 측정값이 있다.

## 통신 확인 및 키보드 조작

Jetson에 USB를 연결했다면 [Jetson 실행 안내](../jetson/README.md)의 수동 주행 절차를 사용한다. Mac에 직접 연결했을 때만 아래 명령을 `firmware/f411`에서 사용한다. 예시 포트 이름을 실제 장치로 바꾼다.

```bash
python3 serial_drive_test.py /dev/cu.usbmodemXXXX
python3 keyboard_drive.py /dev/cu.usbmodemXXXX
```

첫 명령은 PING/PONG만 확인한다. 두 번째 명령은 PING과 STOP 응답을 확인하고 [Swift 주행 창](f411/KeyboardDrive.swift)을 연다. Python 3과 `/usr/bin/swift`가 필요하다.

| 키 | 동작 |
|---|---|
| M | PWM과 RPM 전환, 정지 및 설정값 초기화 |
| J / K | 설정값을 5%p 또는 5 RPM씩 감소 / 증가 |
| W / S | 전진 / 후진 |
| A / D | 전진하면서 좌회전 / 우회전 |
| Q / E | 왼쪽 / 오른쪽 횡이동 |
| Z / X | 제자리 좌회전 / 우회전 |
| 주행 키 해제 또는 Space | 정지 요청 |

초기 모드는 PWM이며 설정값은 0이다. 정지해도 설정값이 남을 수 있으므로 다시 출발하기 전 화면을 확인한다. 명령 응답과 실제 바퀴 정지를 구분하고 적용 PWM과 실측 RPM을 함께 확인한다.

[직접 PWM 개발 기록](../docs/history/01-pwm-control.md) · [PI 제어 실측표](../docs/history/08-pi-speed-control.md)
