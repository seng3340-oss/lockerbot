"""이미 실행 중인 ROS 발행자·조회 서비스에서 장비 상태를 수집한다."""
import os
from pathlib import Path
import sys
import time

from field_capture import append_row


def main(folder):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    rclpy.init(args=[])
    node = rclpy.create_node('lockerbot_field_capture_' + folder.name.rsplit('-', 1)[-1])
    path = folder / 'ros_samples.jsonl'
    namespace = '/' + os.environ.get('LOCKERBOT_CAPTURE_ROBOT_NS', 'dsr01').strip('/')
    owner_pid = int(os.environ.get('LOCKERBOT_CAPTURE_OWNER_PID', os.getppid()))

    def report(source, message):
        append_row(path, captured_unix=time.time(), time_source='host_receive',
                   source=source, data=message)

    def subscribe(source, message_type, topic):
        node.create_subscription(message_type, topic, lambda msg: report(source, msg),
                                 qos_profile_sensor_data)

    try:
        subscribe('joint_state', JointState, f'{namespace}/joint_states')
        subscribe('rg2_joint_state', JointState, '/onrobot_joint_states')
        try:
            from onrobot_rg_msgs.msg import OnRobotRGInput
            subscribe('rg2_status', OnRobotRGInput, '/onrobot/status')
        except (ImportError, RuntimeError) as exc:
            print(f'RG2 상태 타입을 사용할 수 없습니다: {exc}', flush=True)

        services = []
        try:
            from dsr_msgs2 import srv
            for label, kind, endpoint in (
                ('tcp_base_mm_deg', 'GetCurrentPosx', 'aux_control/get_current_posx'),
                ('flange_base_mm_deg', 'GetCurrentToolFlangePosx', 'aux_control/get_current_tool_flange_posx'),
                ('tool_force_base', 'GetToolForce', 'aux_control/get_tool_force'),
                ('robot_state', 'GetRobotState', 'system/get_robot_state'),
            ):
                service = getattr(srv, kind, None)
                if service is None:
                    continue
                request = service.Request()
                if hasattr(request, 'ref'):
                    request.ref = 0
                client = node.create_client(service, f'{namespace}/dsr_controller2/{endpoint}')
                services.append((label, client, request))
        except (ImportError, RuntimeError) as exc:
            print(f'두산 조회 서비스 타입을 사용할 수 없습니다: {exc}', flush=True)

        # 느리거나 응답이 없는 제어기에 여러 조회 요청을 쌓지 않는다.
        active = None
        index = 0
        next_poll = 0.0
        while rclpy.ok() and os.getppid() == owner_pid:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if active is not None:
                label, future, sent, deadline = active
                if future.done():
                    try:
                        response = future.result()
                        append_row(path, captured_unix=time.time(), requested_unix=sent,
                                   time_source='host_receive', source=label, data=response)
                    except Exception as exc:
                        print(f'{label} 조회 실패: {exc}', flush=True)
                    active = None
                elif now >= deadline:
                    future.cancel()
                    active = None
            if active is None and services and now >= next_poll:
                next_poll = now + .05
                label, client, request = services[index]
                index = (index + 1) % len(services)
                if client.service_is_ready():
                    sent = time.time()
                    active = (label, client.call_async(request), sent, now + .5)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    from rclpy.executors import ExternalShutdownException

    try:
        main(Path(sys.argv[1]))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
