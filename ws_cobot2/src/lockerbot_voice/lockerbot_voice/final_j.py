"""Contextual Whisper 전사를 동결 J 후보로 해석한다."""

import re
from time import perf_counter

from . import final_j_goals as goals, final_j_rules as nlu
from .answers import mentioned_items
from .nlu import Trace

GPT_MODEL = "gpt-4o-2024-08-06"

KEEP_ALL=re.compile(r'(?:소지품|물품|물건|개인\s*물품)(?:은|는|을|를)?\s*(?:전부|모두|다|전체)\s*(?:보관해\s*(?:줘|주세요)|보관(?:해|해주세요)|맡겨\s*(?:줘|주세요))[.!\s]*$')
EXCLUDE=re.compile(r'빼고|말고|제외하고|(?:은|는|이|가)?\s*필요\s*없(?:어|어요|습니다)?')
AMBIG=re.compile(r'취소|정정|아니[\s,]|대신|그리고|그다음|건드리지|하지\s*마|\?')

def guard_goal(text, parsed, goal, pending):
    # 명시적인 전체 보관과 전체 반환 간 충돌만 보정한다.
    # ASK/OFFER 등 기존 경로, always 조건, 이름 있는 물품 조건을 건드리지 않는다.
    if (not pending and not AMBIG.search(text) and KEEP_ALL.search(text)
            and not mentioned_items(text) and parsed.get('intent')=='GO_OUT'
            and goal.get('route')=='TASK' and goal.get('macro')=='GO_OUT'
            and not goal.get('always') and goals.given_items(goal)=={'*'}
            and not goals.kept_items(goal) and not parsed.get('unlisted_requested')
            and not parsed.get('need') and not parsed.get('include') and not parsed.get('exclude')):
        p={**parsed,'scope':'NONE','include':[],'exclude':[]}
        return p,goals.from_intent(p,pending),'explicit_keep_all_conflict'
    return parsed,goal,''

# NLU-02: 기존 C를 유지하고 명시적 반환 범위만 Goal에 반영한다.
EXPLICIT_ALL = re.compile(r'(?:나머지|전부|모두|전체|다)\s*(?:물품|물건|소지품)?\s*(?:다\s*)?(?:가져\s*와\s*줘|가져다\s*줘|갖다\s*줘|돌려\s*줘|주라|줘|주세요)[.!\s]*$')
CONFLICT = re.compile(r'건드리지|하지\s*마|주지\s*마|보관해|맡겨|취소|정정|아니[\s,]|대신|그리고|그다음|\?')
def scope_goal(text, p, g, pending):
    # 정답 라벨을 참조하지 않으며 기존 ASK, OFFER, QUERY는 변경하지 않는다.
    if (pending or g.get('route')!='TASK' or g.get('macro') not in ('GO_OUT','CHECK_OUT')
        or p.get('intent')!=g.get('macro') or g.get('always') or p.get('need')
        or p.get('unlisted_requested') or CONFLICT.search(text)):
        return p,g,''
    m=EXPLICIT_ALL.search(text)
    if not m or goals.given_items(g) or p.get('include'): return p,g,''
    named=set(mentioned_items(text)); kept=goals.kept_items(g); excluded=set(p.get('exclude') or [])
    if '*' in kept or 'badge' in named|kept|excluded: return p,g,''
    if named or kept or excluded:
        hits=list(EXCLUDE.finditer(text[:m.start()]))
        if len(hits)!=1 or not named or named!=kept or named!=excluded or set(mentioned_items(text[:hits[0].start()]))!=named:
            return p,g,''
    elif EXCLUDE.search(text): return p,g,''
    # 기존 보관 조건을 유지한다. CHECK_OUT의 기본 반환과 명시적 전체 반환을 구분한다.
    q={**p,'scope':'ALL'}
    h={**g,'at_end':[*g.get('at_end',[]),goals.cond('onTray','*')]}
    return q,h,'explicit_all_goal'


# NLU-03: distinguish an indirect request from a status query.
# No gold labels or evaluation IDs enter these functions.
REQUEST_END = re.compile(r'(?:갖다\s*줘|가져다\s*줘|가져와\s*줘|꺼내\s*줘|돌려\s*줘|줘|주세요|줄\s*수\s*있(?:어|어요|나요|습니까))\s*[.?!]*$')
PURPOSE_REQUEST = re.compile(r'(?:필요한\s*(?:것|거|물품)|쓸\s*(?:것|거|물품))\s*(?:좀\s*)?(?:갖다\s*줘|가져다\s*줘|가져와\s*줘|꺼내\s*줘|줘|주세요)\s*[.?!]*$')
PURPOSE_CUES = {'drive':r'운전|차\s*문', 'lip_care':r'입술', 'listen':r'음악|노래|통화', 'sweet':r'당\s*떨|단\s*것|단\s*거|간식'}
ATTENDANCE_CUE = re.compile(r'외출|외근|출근|퇴근|복귀|나갔다|나가[는갈]|돌아왔|집\s*갈')
BLOCK = re.compile(r'취소|정정|아니[\s,]|대신|그리고|그다음|건드리지|하지\s*마|주지\s*마|모르겠|아무거나|전부|모두|나머지|빼고|말고|제외')
KEEP_TAIL = re.compile(r'\s*(?:은|는|이|가)?\s*(?:괜찮아(?:요)?|필요\s*없(?:어|어요|습니다))\s*[.?!]*$')

def purpose_offer(text,p,g,pending):
    # An implicit need can yield an OFFER, never automatic physical return.
    if pending or g.get('route')!='QUERY' or ATTENDANCE_CUE.search(text) or nlu.attendance_hits(text) or BLOCK.search(text) or mentioned_items(text) or not PURPOSE_REQUEST.search(text):
        return p,g,''
    hits=[k for k,rx in PURPOSE_CUES.items() if re.search(rx,text)]
    if len(hits)!=1 or p.get('unlisted_requested'): return p,g,''
    q={'intent':'NEED','need':hits[0],'scope':'DEFAULT','include':[],'exclude':[],'unlisted_requested':[]}
    h=goals.from_intent(q,pending)
    if h.get('route')!='OFFER' or len(goals.given_items(h))!=1: return p,g,''
    return q,h,'purpose_offer'

def named_request(text,p,g,pending):
    # Only recover direct, named requests from QUERY. Explicit keep clauses
    # must identify exactly one different item; no inferred inventory.
    if pending or g.get('route')!='QUERY' or ATTENDANCE_CUE.search(text) or nlu.attendance_hits(text) or BLOCK.search(text) or p.get('unlisted_requested'):
        return p,g,''
    # Split at an action ending, then check the optional second clause.
    action=re.search(r'(?:갖다\s*줘|가져다\s*줘|가져와\s*줘|꺼내\s*줘|돌려\s*줘|줘|주세요|줄\s*수\s*있(?:어요|어|나요|습니까))(?=\s|[.?!]|$)',text)
    if not action:return p,g,''
    first=text[:action.end()]; tail=text[action.end():].strip(' .?!,')
    if re.search(r'안\s*|않|보관|맡겨|어디|언제|왜|필요\s*없',first) or not REQUEST_END.search(first):return p,g,''
    give=set(mentioned_items(first)); keep=set(mentioned_items(tail))
    if len(give)!=1 or 'badge' in give:return p,g,''
    if tail and (len(keep)!=1 or not KEEP_TAIL.search(tail) or give&keep or 'badge' in keep):return p,g,''
    if set(mentioned_items(text))!=give|keep:return p,g,''
    q={'intent':'RETURN','scope':'ONLY','include':sorted(give),'exclude':sorted(keep),'unlisted_requested':[]}
    h=goals.from_intent(q,pending)
    return q,h,'named_request'


# NLU-04: clarify an unspecified prospective item request, not inventory queries.
ADVICE = re.compile(r'(?:뭘|무엇을|어떤\s*(?:물건|물품)(?:을|를)?)\s*(?:가져가|챙겨가|챙기|꺼내)(?:야\s*(?:될까|할까)|면\s*(?:될까)|야\s*할까)\s*[.?!]*$')
def clarify_advice(text,p,g,pending):
    if pending or g.get('route')!='QUERY' or mentioned_items(text) or p.get('unlisted_requested') or BLOCK.search(text):
        return p,g,''
    if ATTENDANCE_CUE.search(text) or nlu.attendance_hits(text) or re.search(r'맡겨|보관|있더라|있었|어디|운전|입술|음악|노래|통화|간식|단\s*것',text):
        return p,g,''
    if not ADVICE.search(text): return p,g,''
    q={'intent':'UNKNOWN','scope':'DEFAULT','include':[],'exclude':[],'unlisted_requested':[]}
    return q,goals.goal('ASK_USER',question='어떤 용도로 필요한 물품인가요?'),'unspecified_item_advice'


class FinalJPipeline:
    """규칙이 확정하지 못한 발화에만 GPT를 한 번 호출한다."""

    def __init__(self, env_file=None, model=GPT_MODEL):
        self.env_file = env_file
        self.model = model or GPT_MODEL
        self.gpt = None

    def __call__(self, text, pending=None, items=None, explore=None):
        started = perf_counter()
        parsed, trusted = nlu.rules_stage(text, pending)
        stages = [dict(stage="rules", parsed=parsed, confident=trusted, seconds=perf_counter()-started)]
        stage = "rules"
        if not trusted:
            stage = "gpt"
            started = perf_counter()
            try:
                if self.gpt is None:
                    self.gpt = nlu.GptStage(self.model, self.env_file)
                # 평가와 동일한 전체 카탈로그와 규칙 힌트를 사용한다.
                parsed, trusted, tokens = self.gpt(text, pending, None, hint=nlu.rules_hint(parsed))
                stages.append(dict(stage=stage, parsed=parsed, confident=trusted,
                                   seconds=perf_counter()-started, tokens=tokens))
            except Exception as error:
                parsed = {"intent": "UNKNOWN"}
                stages.append(dict(stage=stage, parsed=parsed, confident=False,
                                   seconds=perf_counter()-started, error=type(error).__name__))
        parsed, goal = nlu.normalize_turn(text, parsed, None)
        if goal is None:
            goal = goals.from_intent(parsed, pending)
        for transform in (guard_goal, scope_goal, purpose_offer, named_request, clarify_advice):
            parsed, goal, _ = transform(text, parsed, goal, pending)
        return Trace(parsed, stage, stages, goal)

    def repair(self, text, previous, diagnosis, explore=None):
        """J 평가에는 추가 모델 재추론 경로가 없다."""
        return None
