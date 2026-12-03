"""world_state_node: keeps the LockerBot world graph and answers named SPARQL queries.

  /lockerbot/world/query   (lockerbot_interfaces/srv/QueryWorld)  ask: named competency query -> JSON rows;
        query "explore" (params user, text) = Explorer: {"items": [...], "empty": bool, "hint": str|null}
  /lockerbot/world/fact    (std_msgs/String, JSON)                 tell: runtime facts from perception/robot:
        {"fact": "drawer_open", "location": "drawer:main:level:1", "value": true}
        {"fact": "occludes", "blocker": "item-a", "target": "item-b", "value": true}
        {"fact": "clear_occlusions"}
        {"fact": "item_at", "item": "item-a", "location": "temp:1", "status": "STORED"}   (executed step)
  /lockerbot/world/snapshot (std_msgs/String, JSON, latched)       published after every change
  ~/reload                 (std_srvs/Trigger)                      re-read the SQLite storage now

The SQLite file is re-read when its modification time changes (poll_sec), so results written by
task_manager through lockerbot_storage show up without restarting this node.
"""
import json
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from lockerbot_interfaces.msg import OperationStatus
from lockerbot_interfaces.srv import QueryWorld

from .queries import QUERIES
from .world import WorldModel


class WorldStateNode(Node):
    def __init__(self):
        super().__init__("world_state_node")
        default_db = os.path.expanduser("~/.local/state/lockerbot/lab.sqlite3")
        self.db_path = os.path.expanduser(self.declare_parameter("db_path", default_db).value)
        self.ontology = self.declare_parameter("ontology", "").value or None
        poll = self.declare_parameter("poll_sec", 1.0).value
        self.world = WorldModel(self.ontology)
        self.mtime = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.snapshot_pub = self.create_publisher(String, "/lockerbot/world/snapshot", latched)
        self.create_service(QueryWorld, "/lockerbot/world/query", self.on_query)
        self.create_service(Trigger, "~/reload", self.on_reload)
        self.create_subscription(String, "/lockerbot/world/fact", self.on_fact, 10)
        self.create_timer(poll, self.poll_db)
        self.poll_db()
        self.get_logger().info(f"world 준비 완료: db={self.db_path}, 질의 {len(QUERIES)}종")

    def reload(self):
        if not os.path.exists(self.db_path):
            self.get_logger().warn(f"DB가 없어요: {self.db_path} (정적 온톨로지만 사용)", once=True)
            return False
        self.world.load_storage(self.db_path)
        self.mtime = os.path.getmtime(self.db_path)
        self.publish_snapshot()
        return True

    def poll_db(self):
        try:
            if os.path.exists(self.db_path) and os.path.getmtime(self.db_path) != self.mtime:
                self.reload()
                self.get_logger().info("DB 변경을 반영했어요.")
        except Exception as error:  # noqa: BLE001 - a busy/locked DB is retried next tick
            self.get_logger().warn(f"DB 읽기 실패: {error}")

    def publish_snapshot(self):
        users = [row["user"] for row in self.world.rows("users")]
        data = {"world": self.world.snapshot(), "users": {u: self.world.snapshot(u) for u in users}}
        self.snapshot_pub.publish(String(data=json.dumps(data, ensure_ascii=False, default=str)))

    def on_query(self, request, response):
        try:
            params = json.loads(request.params_json or "{}")
            if request.query == "explore":
                rows = self.world.ground(params["user"], params["text"])
            else:
                rows = self.world.rows(request.query, **params)
            response.result_json = json.dumps(rows, ensure_ascii=False, default=str)
            response.status = OperationStatus(success=True, code=OperationStatus.OK)
        except KeyError as error:
            response.status = OperationStatus(success=False, code=OperationStatus.NOT_FOUND, message=str(error))
        except (ValueError, TypeError, json.JSONDecodeError) as error:
            response.status = OperationStatus(success=False, code=OperationStatus.INVALID_REQUEST,
                                              message=str(error))
        return response

    def on_reload(self, _request, response):
        response.success = self.reload()
        response.message = "reloaded" if response.success else f"no db at {self.db_path}"
        return response

    def on_fact(self, msg):
        try:
            fact = json.loads(msg.data)
            kind = fact["fact"]
            if kind == "drawer_open":
                self.world.set_drawer_open(fact["location"], bool(fact.get("value", True)))
            elif kind == "occludes":
                self.world.set_occlusion(fact["blocker"], fact["target"], bool(fact.get("value", True)))
            elif kind == "clear_occlusions":
                self.world.clear_occlusions()
            elif kind == "item_at":
                self.world.tell_item(fact["item"], fact.get("location", ""), fact.get("status", "STORED"))
            else:
                raise ValueError(f"unknown fact {kind}")
        except (KeyError, ValueError, json.JSONDecodeError) as error:
            self.get_logger().warn(f"잘못된 world fact 무시: {msg.data} ({error})")
            return
        self.publish_snapshot()


def main(args=None):
    rclpy.init(args=args)
    node = WorldStateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
