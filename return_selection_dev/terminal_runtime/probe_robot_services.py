"""실행 중인 드라이버의 읽기 서비스만 진단한다. 드라이버를 시작하지 않는다."""
import argparse
import json
import os
import time

READ_SERVICES = (
    ('system/get_robot_state', 'GetRobotState', {}),
    ('tcp/get_current_tcp', 'GetCurrentTcp', {}),
    ('motion/check_motion', 'CheckMotion', {}),
    ('system/get_current_pose', 'GetCurrentPose', {'space_type': 1}),
    ('aux_control/get_current_tool_flange_posx', 'GetCurrentToolFlangePosx', {'ref': 0}),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='/dsr01/dsr_controller2')
    args = parser.parse_args()
    import rclpy
    from dsr_msgs2 import srv
    from rclpy.node import Node
    rclpy.init()
    node = Node('lockerbot_read_only_connection_probe')
    result = dict(ROS_DOMAIN_ID=os.getenv('ROS_DOMAIN_ID', '0'),
                  RMW=os.getenv('RMW_IMPLEMENTATION'), services=[], hardware_commands_sent=False)
    try:
        for suffix, typename, fields in READ_SERVICES:
            name = args.namespace.rstrip('/')+'/'+suffix
            client = node.create_client(getattr(srv, typename), name)
            row = dict(path=name, phase='discovery', available=False, completed=False)
            result['services'].append(row)
            try:
                row['available'] = client.wait_for_service(timeout_sec=1.)
                if not row['available']:
                    continue
                request = getattr(srv, typename).Request(**fields)
                row['phase'] = 'response'
                start = time.monotonic()
                future = client.call_async(request)  # READ_SERVICES 외에는 호출하지 않는다.
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
                row['response_seconds'] = round(time.monotonic()-start, 4)
                if future.done():
                    response = future.result()
                    row.update(completed=True, success=getattr(response, 'success', None), response=str(response))
                else:
                    future.cancel()
                    row['error'] = '읽기 요청 응답 시간 초과'
            except Exception as exc:
                row['error'] = str(exc)
            finally:
                node.destroy_client(client)
        result['related_services'] = [(n,t) for n,t in node.get_service_names_and_types()
                                      if any(word in n for word in ('get_current_tcp','get_robot_state','get_current_tool_flange'))]
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
        return 0 if all(r['completed'] and r.get('success') is True for r in result['services']) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
