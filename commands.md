

## 2. 랩퍼 웹 UI (실제 로봇)

로봇이 움직입니다. 주변을 비우고 **물리 비상정지 버튼에 손을 둔 채** 실행하세요.
`backend/app/poses.yaml` 의 좌표가 비어 있으면 실행이 거부됩니다.

```bash
sod
cd ~/project/R_D2
python3 backend/app/server.py --real
```

## 3. HMI (PyQt5)

```bash
cd ~/project/R_D2/hmi
# 실제 로봇이 움직일 수 있다. 비상정지 버튼에 손을 둘 것
# 환경(도메인 60, 디스커버리 서버)은 R_D2 폴더의 direnv(.envrc)가 맞춘다 (처음 한 번 direnv allow)
python3 main.py
```

순서: `잠금 해제` → `서보 켜기`.

## 4. labter (키보드 조작 / 슬롯 이동)

로봇이 움직입니다. 비상정지 버튼에 손을 두세요.

처음 한 번, 또는 패키지 구조를 바꿨을 때만 빌드합니다. 코드만 고친 경우는 다시 빌드하지 않아도 됩니다.

```bash
sod
cd ~/project/R_D2/labter
colcon build --symlink-install
```

터미널 1: 로봇 연결 (서보가 켜집니다. 로봇에서 떨어져 계세요)

```bash
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
sod
sodreal
```

(가상 로봇은 `sodreal` 대신 `sodvir`)

터미널 2: 키보드 조작

```bash
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
sod
source ~/project/R_D2/labter/install/setup.bash
ros2 run labter key_move
```

슬롯 이동 (`key_move` 는 Q 로 끄고 실행):

```bash
ros2 run labter slot_move        # 동작마다 Enter
ros2 run labter slot_move auto   # 처음 Enter 한 번만
```

키 설명은 `labter/key_move_guide.txt` 에 있습니다.

