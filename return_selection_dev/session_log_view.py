"""JSON 실행 기록을 한국어 한 줄 로그로 표시한다. 장비 접근 없음."""
from datetime import datetime, timedelta, timezone
import json
import sys


def format_log(row):
    stamp = datetime.fromisoformat(row['at']).astimezone(timezone(timedelta(hours=9))).strftime('%H:%M:%S')
    parts = [f"[{stamp}] {row['message']}"]
    if 'tcp_base_mm_zyz_deg' in row:
        parts.append('BASE TCP=' + str([round(v, 2) for v in row['tcp_base_mm_zyz_deg']]))
    if 'width_mm' in row:
        parts.append(f"그리퍼 폭={row['width_mm']:.1f}mm")
        parts.append('파지 감지=' + ('있음' if row['grip'] else '없음'))
        parts.append('그리퍼=' + ('동작 중' if row['busy'] else '정지'))
    if row.get('event') == 'CV_TARGET':
        evidence = row['evidence']
        parts.append('CV 목표=' + str([round(v, 2) for v in evidence['target_mm_zyz_deg']]))
        if 'measured_width_mm' in evidence:
            parts.append(f"CV 물품 폭={evidence['measured_width_mm']:.1f}mm")
    return ' | '.join(parts)


if __name__ == '__main__':
    try:
        for line in sys.stdin:
            try:
                print(format_log(json.loads(line)), flush=True)
            except (ValueError, KeyError, TypeError):
                print(line.rstrip(), flush=True)
    except KeyboardInterrupt:
        pass
