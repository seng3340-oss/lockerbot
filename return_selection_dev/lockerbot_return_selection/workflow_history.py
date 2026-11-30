"""메인 작업 이력. 기존 TransferJournal의 잠금·SQLite 파일을 공유한다."""

import json


class WorkflowHistory:
    """작업 전체의 재접수와 중단을 보존하며 물품 실행 기록은 수정하지 않는다.

    RUNNING 상태로 종료된 작업은 자동 재개하지 않는다. 개별 동작의 확정
    결과는 기존 journal에 있으므로 기록 재시도와 실물 확인을 분리할 수 있다.
    """

    def __init__(self, journal):
        self.journal = journal
        with journal.db:
            journal.db.execute(
                "CREATE TABLE IF NOT EXISTS workflow_tasks ("
                "task_key TEXT PRIMARY KEY, fingerprint TEXT NOT NULL, "
                "phase TEXT NOT NULL, report TEXT NOT NULL)"
            )

    def get(self, key):
        row = self.journal.db.execute(
            "SELECT fingerprint, phase, report FROM workflow_tasks WHERE task_key=?",
            (key,),
        ).fetchone()
        return None if row is None else (row[0], row[1], json.loads(row[2]))

    def blocked(self):
        return bool(self.journal.db.execute(
            "SELECT 1 FROM workflow_tasks WHERE phase != 'DONE' LIMIT 1"
        ).fetchone())

    def unfinished(self):
        return tuple((key, json.loads(report)) for key, report in self.journal.db.execute(
            "SELECT task_key, report FROM workflow_tasks WHERE phase != 'DONE'"
        ))

    def begin(self, key, fingerprint, report):
        with self.journal.db:
            self.journal.db.execute(
                "INSERT INTO workflow_tasks VALUES (?, ?, 'RUNNING', ?)",
                (key, fingerprint, json.dumps(report, ensure_ascii=False, allow_nan=False)),
            )

    def save(self, key, report, *, phase="RUNNING"):
        with self.journal.db:
            self.journal.db.execute(
                "UPDATE workflow_tasks SET phase=?, report=? WHERE task_key=?",
                (phase, json.dumps(report, ensure_ascii=False, allow_nan=False), key),
            )
