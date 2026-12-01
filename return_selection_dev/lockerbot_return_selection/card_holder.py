"""Card-holder returns, independent from belongings in drawers.

The holder is mounted above the second drawer. Its badge-slot ID never means
drawer level 2. Card storage belongs to the separate check-in flow. Returns
share the existing item executor/journal; no second driver is created.
"""
from .locations import is_card_holder
from .selection import Code, Issue, SelectionError


class CardHolderReturnAdapter:
    """Dedicated card boundary, replaceable by the teammate's return adapter."""
    def validate_item(self, item, teaching):
        if item.kind != 'ACCESS_CARD' or not is_card_holder(item.location):
            raise SelectionError(Code.INVALID_REQUEST, '출입증은 서랍이 아닌 badge-slot:<ID> 카드 홀더에 보관해야 합니다.')
        if item.location not in teaching.station_locations:
            raise SelectionError(Code.STATE_UNKNOWN, '카드 홀더의 실제 티칭 위치가 없습니다: ' + item.location)
        return teaching.station_poses(item.location)

    def return_card(self, executor, run, item):
        self.validate_item(item, executor.item_executor.driver.teaching)
        # _scan observes this external station and checks the individual ID.
        # No drawer side-view, occlusion search or drawer opening for a card.
        observation, _ = executor._scan(run, item.location, item.item_id)
        if observation is None:
            run.issues.append(Issue(Code.NOT_FOUND, '상단 카드 홀더에서 출입증을 확인하지 못했습니다.', item.item_id))
            return
        slot = executor._empty_slot(run, executor.tray, item.item_id)
        executor._transfer(run, 'RETURN_ITEM', item.item_id, item.location, observation, slot)
