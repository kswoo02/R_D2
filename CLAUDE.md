# R_D2 프로젝트 규칙

## 로봇 제어/상태는 dsr_controller2 를 통한다
- 로봇 상태 조회와 제어는 최대한 `dsr_controller2` 가 제공하는 서비스·토픽(`/dsr01/dsr_controller2/...`, `/dsr01/joint_states`)을 쓴다.
- 자체 계산(예: 관절값으로 직접 정기구학 계산)이나 DRFL/컨트롤러 직접 접속으로 우회하지 않는다. 필요하면 먼저 사용자에게 묻는다.
- `dsr_controller2` 서비스 콜백은 한 번에 하나씩 처리된다(MutuallyExclusive). 로봇에 묻는 서비스(`get_current_posx`, `get_tool_force` 등)는 느리게 부르고, 응답이 없으면 더 보내지 않는다. 하나가 막히면 `get_robot_state` 같은 가벼운 서비스까지 전부 응답이 멈춘다.
- `ROS_SUPER_CLIENT=true` 는 `ros2 topic list` 같은 조회용이다. 앱(HMI 등)은 이 모드로 서비스를 호출하면 응답을 못 받는다.
