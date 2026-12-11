import rclpy
from onrobot_rg_msgs.srv import SetCommand


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("rokey_grip_test")
    client = node.create_client(SetCommand, "/onrobot/sendCommand")

    try:
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("가상 RG2 서비스를 찾지 못했습니다.")

        for cycle in range(1, 4):
            for command, label in (("c", "닫기"), ("o", "열기")):
                future = client.call_async(SetCommand.Request(command=command))
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)

                if not future.done():
                    raise RuntimeError(f"{label}: 응답 시간 초과")

                result = future.result()
                if not result.success:
                    raise RuntimeError(f"{label}: {result.message}")

                node.get_logger().info(f"{cycle}/3 그리퍼 {label} 완료")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()