"""독립 창에서 한국어 글꼴을 명시적으로 선택한다. import 시 GUI 생성 없음."""

KOREAN_FAMILIES = ('Noto Sans CJK KR', 'Noto Sans KR', 'NanumGothic',
                   'Nanum Gothic', 'NanumSquare', 'Malgun Gothic')


def korean_family(families):
    available = {str(name).casefold(): str(name) for name in families}
    for preferred in KOREAN_FAMILIES:
        if preferred.casefold() in available:
            return available[preferred.casefold()]
    raise RuntimeError('Docker에서 한국어 글꼴을 찾지 못했습니다. 최신 실행 스크립트의 글꼴 마운트 또는 카메라 창 이미지 빌드가 필요합니다.')


def configure_korean_fonts(root):
    import tkinter.font as font
    from tkinter import ttk
    family = korean_family(font.families(root))
    for name in font.names(root):
        font.nametofont(name, root=root).configure(family=family)
    ttk.Style(root).configure('.', font=(family, 11))
    print('한국어 화면 글꼴: ' + family, flush=True)
    return family
