"""v5가 사용하는 인식 계층. perception_node와 같은 카메라·모델·판단 함수 사용.

카메라를 직접 여는 단독 실행용입니다. 별도 perception_node와 동시에 실행하지
않습니다. ROS 메시지와 로봇 이동은 이 모듈의 책임이 아닙니다.
"""
from __future__ import annotations

import time

from . import adapters, core
from .vendor import card_seg


class BadgePerception:
    def __init__(self, camera, detector, *, conf=0.70, timeout=10.0, label=None,
                 pose_rules=None, confirm_frames=3, match_iou=0.4,
                 face=None, users_by_face=None, face_confirm_frames=5):
        self.camera = camera
        self.detector = detector
        # 얼굴 인식기 (adapters.FaceRecognizer). None 이면 얼굴 단계 없이 카드만.
        self.face = face
        self.users_by_face = dict(users_by_face or {})
        self.face_confirm_frames = face_confirm_frames
        self.conf = conf
        self.timeout = timeout
        self.label = label
        self.pose_rules = pose_rules or core.PoseRules()
        self.confirm_frames = confirm_frames
        self.match_iou = match_iou
        self.scan_rules = core.ScanRules(confirm_frames=confirm_frames, max_observe_s=timeout)
        self.last_frame = None
        self.last_cards = []
        self.overlay = None

    def _detect(self, frame, label=None):
        self.last_frame = frame
        self.last_cards = self.detector.detect(frame)
        self.overlay = adapters.draw_debug(frame.color, cards=self.last_cards)
        # 여러 장에서 임의로 고르지 않고, 손으로 건네는 시험에서는 한 장만 허용.
        if len(self.last_cards) != 1:
            return []
        card = self.last_cards[0]
        name = core.label_of(card)
        wanted = label or self.label
        if wanted and name != wanted:
            return []
        if frame.intr is not None:
            height, width = frame.color.shape[:2]
            x1, y1, x2, y2 = card.box_xyxy
            if x1 <= 1 or y1 <= 1 or x2 >= width - 1 or y2 >= height - 1:
                return []  # 화면 밖으로 잘린 카드는 집지 않습니다.
        return [card]

    def _confirmer(self):
        return card_seg.DetectionConfirmation(self.confirm_frames, self.match_iou, self.conf, 0)

    def _context(self, render, hint="카드를 한 장만 보여 주세요."):
        def feedback(stage, _progress, _count, message):
            render(self.overlay, f"{stage} · {message}\n{hint}")
        return core.LoopCtx(time.monotonic() + self.timeout, lambda: False, feedback)

    def _recognize_face(self, frame):
        self.last_frame = frame
        hit = self.face.recognize(frame)
        self.overlay = adapters.draw_debug(frame.color, faces=[hit] if hit is not None else [])
        return hit

    def identify_face(self, render):
        """perception_node FACE 모드와 같은 판단: 같은 등록자가 연속으로 잡혀야 인정.

        반환: core.IdentifyOutcome (user_id, display_name, confidence). 실패하면 RuntimeError.
        """
        if self.face is None:
            raise RuntimeError("얼굴 인식기가 준비되지 않았습니다.")
        outcome = core.run_face(
            self.camera.stream(), self._recognize_face,
            self._context(render, "카메라를 바라봐 주세요."),
            self.users_by_face, self.face_confirm_frames, self.timeout,
        )
        if not outcome.success:
            raise RuntimeError(f"얼굴 인식 실패: {outcome.message}")
        return outcome

    def recognize(self, render):
        # BADGE_OWNER와 같은 연속 검출 판단. 여기서는 소유자 인증 대신 모델 라벨 반환.
        users = {str(name): (str(name), str(name)) for name in self.detector.names.values()}
        outcome = core.run_badge_owner(
            self.camera.stream(), self._detect, self._confirmer(), self._context(render),
            users, self.timeout,
        )
        if not outcome.success:
            raise RuntimeError(f"카드 인식 실패: {outcome.message}")
        return outcome.user_id, self.overlay

    def acquire_grasp(self, label, render):
        # perception_node의 BADGE_GRASP 실행 함수를 그대로 호출합니다.
        outcome = core.run_badge_grasp(
            self.camera.stream(), lambda f: self._detect(f, label), self._confirmer(),
            self._context(render), self.pose_rules, self.scan_rules,
        )
        if not outcome.success:
            raise RuntimeError(f"집기점 관측 실패: {outcome.message}")
        geometry = core.badge_edge_geometry(self.last_cards[0], self.last_frame.intr)
        # 기존 모션/hand-eye 코드의 입출력 단위인 mm로 변환하는 경계입니다.
        return {"center_mm": geometry["center_m"] * 1000,
                "corners_mm": geometry["corners_m"] * 1000,
                "long_axis": geometry["long_axis"], "normal": geometry["normal"]}

    def read_color(self):
        # 관측 자세로 이동한 뒤에는 이미 쌓인 프레임을 사용하지 않고 새 프레임 대기.
        seq, _ = self.camera.latest()
        _seq, frame = self.camera.wait_next(seq, timeout=1.0)
        return None if frame is None else frame.color

    def close(self):
        self.camera.close()
