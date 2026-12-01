"""Offline disabled-default check. Never initializes ROS or connects hardware."""
from dataclasses import asdict
import json
from pathlib import Path

from lockerbot_return_selection.live_workflow import LiveWorkflowRuntime, load_live_workflow_settings


def main():
    root = Path(__file__).resolve().parent
    settings = load_live_workflow_settings(root / 'live_workflow.json')
    # Even if the file was changed, this checker never passes enablement to a node.
    runtime = LiveWorkflowRuntime()
    print(json.dumps({
        'settings': asdict(settings),
        'checker_execution_enabled': runtime.main.execution_enabled,
        'service_clients_created': 0,
        'robot_motion_executed': False,
        'required_integration': ['live_session_registry', 'measured_empty_slots',
            'visible_blocker_evidence', 'confirmed_item_grasp_profile', 'camera_to_robot_tf',
            'full_path_validation'],
    }, ensure_ascii=False, indent=2))
    runtime.close()


if __name__ == '__main__':
    main()
