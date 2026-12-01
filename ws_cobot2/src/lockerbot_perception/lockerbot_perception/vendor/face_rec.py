#!/usr/bin/env python3
"""
팀원 얼굴 인식 테스트 (학습 없음, 사전 학습 모델 + 임베딩 비교)

  1) 등록   : 사진(1인당 1~3장)에서 얼굴 임베딩을 뽑아 DB 파일에 저장
  2) 인식   : 카메라/사진 속 얼굴을 등록된 임베딩과 코사인 유사도로 비교
              -> 가장 비슷한 사람이 기준값 이상이면 그 이름, 아니면 "Unknown"
  3) 평가   : 테스트 사진 폴더로 정확도와 추천 기준값(threshold) 계산

모델(--backend)
  insightface : InsightFace buffalo_l (RetinaFace 검출 + ArcFace R50 인식, 512차원)  [기본, 정확]
  sface       : OpenCV YuNet 검출 + SFace 인식 (128차원)  [가벼움, insightface 설치가 안 될 때]

입력(--source)
  realsense   : RealSense D435i 컬러 카메라 (pyrealsense2)
  webcam:0    : 일반 웹캠 (번호)
  사진파일 / 사진폴더

사용 예
  python face_test.py enroll --dir photos                 # photos/이름/*.jpg 일괄 등록
  python face_test.py enroll --name 홍길동 --source realsense   # 카메라로 찍어서 등록
  python face_test.py list
  python face_test.py recognize --source realsense
  python face_test.py recognize --source ./test.jpg
  python face_test.py eval --dir test_photos              # test_photos/이름/*.jpg, test_photos/unknown/*.jpg
"""
import argparse
import csv
import datetime as dt
import glob
import os
import sys
import time
import urllib.request

import cv2
import numpy as np

IMG_EXTS = (".jpg", ".jpeg", ".png", ".bmp", ".webp")
UNKNOWN = "Unknown"
UNKNOWN_DIR_NAMES = {"unknown", "미등록", "_unknown", "others"}

# 모델별 기본 기준값 (코사인 유사도가 이 값 이상이면 같은 사람)
#  - insightface(ArcFace): 흔히 0.3~0.5 사이를 씀. 실측(eval)으로 조정 권장
#  - sface: OpenCV 공식 기준값 0.363
DEFAULT_THRESHOLD = {"insightface": 0.40, "sface": 0.363}

YUNET_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_detection_yunet/face_detection_yunet_2023mar.onnx")
SFACE_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_recognition_sface/face_recognition_sface_2021dec.onnx")

HERE = os.path.dirname(os.path.abspath(__file__))


# ----------------------------------------------------------------------------
# 한글 글자 그리기 (cv2.putText는 한글이 ?로 나옴 -> Pillow 사용)
# ----------------------------------------------------------------------------
FONT_CANDIDATES = [
    "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
    "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "C:/Windows/Fonts/malgun.ttf",
    "/System/Library/Fonts/AppleSDGothicNeo.ttc",
]


class TextDrawer:
    def __init__(self):
        self.fonts = {}
        self.font_path = None
        try:
            from PIL import Image, ImageDraw, ImageFont  # noqa: F401
            self.pil = True
            for p in FONT_CANDIDATES + self._fc_korean_fonts():
                if os.path.exists(p):
                    self.font_path = p
                    break
        except ImportError:
            self.pil = False
        if self.font_path is None:
            print("※ 한글 폰트를 못 찾았습니다. 이름이 한글이면 화면에 ? 로 보일 수 있어요. "
                  "(sudo apt install fonts-nanum)")

    @staticmethod
    def _fc_korean_fonts():
        """위 목록에 없으면 fontconfig 에게 한글 되는 폰트를 물어봄."""
        try:
            import subprocess
            out = subprocess.run(["fc-list", ":lang=ko", "file"], capture_output=True,
                                 text=True, timeout=5).stdout
            return [line.split(":")[0].strip() for line in out.splitlines() if line.strip()]
        except Exception:
            return []

    def _font(self, size):
        from PIL import ImageFont
        if size not in self.fonts:
            self.fonts[size] = ImageFont.truetype(self.font_path, size)
        return self.fonts[size]

    def draw(self, img, items):
        """items: [(text, (x, y), (b, g, r), size)] 를 한 번에 그림 (y = 글자 윗줄)."""
        if not items:
            return img
        if not (self.pil and self.font_path):
            for text, (x, y), color, size in items:
                cv2.putText(img, text, (int(x), int(y + size)), cv2.FONT_HERSHEY_SIMPLEX,
                            size / 32, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(img, text, (int(x), int(y + size)), cv2.FONT_HERSHEY_SIMPLEX,
                            size / 32, color, 2, cv2.LINE_AA)
            return img
        from PIL import Image, ImageDraw
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        d = ImageDraw.Draw(pil)
        for text, (x, y), color, size in items:
            d.text((int(x), int(y)), text, font=self._font(size), fill=color[::-1],
                   stroke_width=2, stroke_fill=(0, 0, 0))
        img[:] = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
        return img


# ----------------------------------------------------------------------------
# 얼굴 검출 + 임베딩 (모델 두 종류, 같은 인터페이스)
#   detect(img) -> [{"bbox": [x1,y1,x2,y2], "score": float, "emb": 정규화된 np.ndarray}]
# ----------------------------------------------------------------------------
class InsightFaceBackend:
    name = "insightface"

    def __init__(self, model="buffalo_l", det_size=640, cpu=False):
        try:
            from insightface.app import FaceAnalysis
        except ImportError:
            sys.exit("insightface 가 설치되어 있지 않습니다. bash install.sh 를 실행하거나 "
                     "--backend sface 로 실행하세요.")
        import onnxruntime as ort
        avail = ort.get_available_providers()
        providers = ["CPUExecutionProvider"]
        if not cpu and "CUDAExecutionProvider" in avail:
            providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        print(f"[MODEL] InsightFace {model} | 실행장치: {providers[0]}")
        # 처음 실행 때 ~/.insightface/models/ 로 자동 다운로드 (약 280MB)
        self.app = FaceAnalysis(name=model, providers=providers,
                                allowed_modules=["detection", "recognition"])
        self.app.prepare(ctx_id=0 if providers[0].startswith("CUDA") else -1,
                         det_size=(det_size, det_size))

    def detect(self, img):
        out = []
        for f in self.app.get(img):
            out.append({"bbox": f.bbox.astype(int).tolist(),
                        "score": float(f.det_score),
                        "emb": np.asarray(f.normed_embedding, dtype=np.float32)})
        return out


class SFaceBackend:
    name = "sface"

    def __init__(self, model_dir, det_thresh=0.6):
        ypath = ensure_model(YUNET_URL, model_dir)
        spath = ensure_model(SFACE_URL, model_dir)
        print("[MODEL] OpenCV YuNet + SFace")
        self.det = cv2.FaceDetectorYN.create(ypath, "", (320, 320), det_thresh, 0.3, 5000)
        self.rec = cv2.FaceRecognizerSF.create(spath, "")

    def detect(self, img):
        h, w = img.shape[:2]
        self.det.setInputSize((w, h))
        _, faces = self.det.detect(img)
        out = []
        if faces is None:
            return out
        for f in faces:
            feat = self.rec.feature(self.rec.alignCrop(img, f)).flatten().astype(np.float32)
            feat /= (np.linalg.norm(feat) + 1e-9)
            x, y, bw, bh = f[:4]
            out.append({"bbox": [int(x), int(y), int(x + bw), int(y + bh)],
                        "score": float(f[-1]), "emb": feat})
        return out


def ensure_model(url, model_dir):
    os.makedirs(model_dir, exist_ok=True)
    path = os.path.join(model_dir, os.path.basename(url))
    if not os.path.exists(path):
        print(f"[MODEL] 다운로드: {os.path.basename(url)}")
        try:
            urllib.request.urlretrieve(url, path)
        except Exception as e:
            if os.path.exists(path):
                os.remove(path)
            sys.exit(f"[MODEL] 다운로드 실패({e}). 브라우저로 받아서 {model_dir}/ 에 넣어주세요:\n  {url}")
    if os.path.getsize(path) < 100_000:  # 오류 페이지가 받아진 경우
        os.remove(path)
        sys.exit(f"[MODEL] 받은 파일이 모델이 아닙니다(네트워크 차단?). 브라우저로 받아서 {model_dir}/ 에 넣어주세요:\n  {url}")
    return path


def make_backend(args):
    if args.backend == "insightface":
        return InsightFaceBackend(args.model, args.det_size, args.cpu)
    return SFaceBackend(args.model_dir)


def detect_robust(backend, img):
    """등록/평가용: 얼굴만 꽉 차게 자른 사진(예: 112x112)은 검출이 안 되는 경우가 있어서
    테두리를 붙이고 키워서 한 번 더 시도. (bbox는 원본 좌표가 아니므로 임베딩만 쓸 것)"""
    faces = backend.detect(img)
    if faces:
        return faces
    h, w = img.shape[:2]
    pad = cv2.copyMakeBorder(img, h // 2, h // 2, w // 2, w // 2, cv2.BORDER_CONSTANT, value=(0, 0, 0))
    scale = max(1.0, 640 / max(pad.shape[:2]))
    if scale > 1.0:
        pad = cv2.resize(pad, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    faces = backend.detect(pad)
    for f in faces:  # 얼굴 폭을 원본 기준으로 되돌림
        f["bbox"] = [int(v / scale) for v in f["bbox"]]
    return faces


def largest(faces):
    return max(faces, key=lambda f: (f["bbox"][2] - f["bbox"][0]) * (f["bbox"][3] - f["bbox"][1]))


# ----------------------------------------------------------------------------
# 얼굴 DB (npz 파일 하나: 이름, 임베딩, 원본 사진 이름)
#   모델마다 임베딩이 달라서 파일도 모델별로 따로 씀: face_db_insightface.npz / face_db_sface.npz
# ----------------------------------------------------------------------------
class FaceDB:
    def __init__(self, path, load=True):
        self.path = path
        self.names, self.embs, self.srcs = [], [], []
        if load and os.path.exists(path):
            d = np.load(path, allow_pickle=False)
            self.names = [str(n) for n in d["names"]]
            self.embs = [e for e in d["embs"]]
            self.srcs = [str(s) for s in d["srcs"]]

    def add(self, name, emb, src):
        self.names.append(name)
        self.embs.append(emb.astype(np.float32))
        self.srcs.append(src)

    def remove(self, name):
        keep = [i for i, n in enumerate(self.names) if n != name]
        removed = len(self.names) - len(keep)
        self.names = [self.names[i] for i in keep]
        self.embs = [self.embs[i] for i in keep]
        self.srcs = [self.srcs[i] for i in keep]
        return removed

    def save(self):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        dim = self.embs[0].shape[0] if self.embs else 0
        np.savez(self.path,
                 names=np.array(self.names, dtype=str),
                 embs=np.stack(self.embs) if self.embs else np.zeros((0, dim), np.float32),
                 srcs=np.array(self.srcs, dtype=str))

    def people(self):
        out = {}
        for n in self.names:
            out[n] = out.get(n, 0) + 1
        return out

    def matrix(self):
        """비교 속도용: (이름 목록, N x D 행렬, 각 행의 사람 번호)."""
        people = sorted(set(self.names))
        idx = np.array([people.index(n) for n in self.names])
        return people, np.stack(self.embs), idx


class Matcher:
    """등록된 사진마다 코사인 유사도를 구한 뒤, 사람별 최댓값으로 점수를 냄."""

    def __init__(self, db, threshold, margin):
        if not db.names:
            sys.exit(f"등록된 얼굴이 없습니다 ({db.path}). 먼저 enroll 을 실행하세요.")
        self.people, self.M, self.idx = db.matrix()
        self.threshold = threshold
        self.margin = margin

    def scores(self, emb):
        sims = self.M @ emb                       # 둘 다 정규화되어 있어서 내적 = 코사인 유사도
        per = np.full(len(self.people), -1.0)
        for i, s in zip(self.idx, sims):
            per[i] = max(per[i], s)
        return per                                # 사람 순서 = self.people

    def decide(self, per):
        order = np.argsort(-per)
        best, best_s = self.people[order[0]], float(per[order[0]])
        second_s = float(per[order[1]]) if len(order) > 1 else -1.0
        ok = best_s >= self.threshold and (best_s - second_s) >= self.margin
        return (best if ok else UNKNOWN), best, best_s, second_s


# ----------------------------------------------------------------------------
# 입력 소스
# ----------------------------------------------------------------------------
class RealSenseSource:
    def __init__(self, width=1280, height=720):
        import pyrealsense2 as rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)
        self.pipe.start(cfg)
        for _ in range(15):  # 자동노출 안정화
            self.pipe.wait_for_frames()

    def read(self):
        f = self.pipe.wait_for_frames().get_color_frame()
        return (True, np.asanyarray(f.get_data()).copy()) if f else (False, None)

    def release(self):
        self.pipe.stop()


class WebcamSource:
    def __init__(self, index, width=1280, height=720):
        self.cap = cv2.VideoCapture(index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise RuntimeError(f"웹캠 {index} 을(를) 열 수 없습니다.")

    def read(self):
        return self.cap.read()

    def release(self):
        self.cap.release()


def is_camera(spec):
    return spec == "realsense" or spec.startswith("webcam")


def open_camera(spec):
    if spec == "realsense":
        try:
            return RealSenseSource()
        except Exception as e:
            sys.exit(f"RealSense 를 열 수 없습니다: {e}\n"
                     "  (ROS2 RealSense 노드가 켜져 있으면 먼저 끄세요. 웹캠은 --source webcam:0)")
    if spec.startswith("webcam"):
        idx = int(spec.split(":")[1]) if ":" in spec else 0
        return WebcamSource(idx)
    return None


def list_images(path):
    if os.path.isfile(path):
        return [path]
    files = []
    for ext in IMG_EXTS:
        files += glob.glob(os.path.join(path, f"*{ext}")) + glob.glob(os.path.join(path, f"*{ext.upper()}"))
    return sorted(set(files))


def imread(path):
    # cv2.imread 는 한글 경로를 못 읽어서 np.fromfile 로 읽음
    data = np.fromfile(path, dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None


def imwrite(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1] or ".jpg", img)
    if ok:
        buf.tofile(path)
    return ok


# ----------------------------------------------------------------------------
# 그리기
# ----------------------------------------------------------------------------
def draw_results(img, results, matcher, drawer, fps=None, show_all=True):
    texts = []
    for r in results:
        x1, y1, x2, y2 = r["bbox"]
        known = r["name"] != UNKNOWN
        color = (60, 200, 60) if known else (40, 40, 230)
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        label = f"{r['name']}  {r['best_score']:.2f}"
        if not known:
            label += f"  (가장 비슷: {r['best']})"
        size = max(18, min(32, (x2 - x1) // 6))
        tx = max(0, min(x1, img.shape[1] - int(len(label) * size * 0.62)))  # 오른쪽 끝에서 잘리지 않게
        texts.append((label, (tx, max(0, y1 - size - 8)), color, size))

    # 왼쪽 위: 기준값과 (가장 큰 얼굴의) 사람별 점수 표
    y = 10
    head = f"기준 {matcher.threshold:.2f}  여유 {matcher.margin:.2f}"
    if fps:
        head += f"  |  {fps:.1f} FPS"
    texts.append((head, (10, y), (255, 255, 255), 20))
    y += 28
    if results and show_all:
        main = max(results, key=lambda r: (r["bbox"][2] - r["bbox"][0]))
        for person, s in sorted(zip(matcher.people, main["scores"]), key=lambda t: -t[1]):
            ok = s >= matcher.threshold
            bar_w = int(max(0.0, s) * 200)
            cv2.rectangle(img, (10, y + 4), (10 + bar_w, y + 20), (60, 200, 60) if ok else (120, 120, 120), -1)
            thr_x = 10 + int(matcher.threshold * 200)
            cv2.line(img, (thr_x, y + 2), (thr_x, y + 22), (0, 220, 255), 2)
            texts.append((f"{person} {s:.3f}", (220, y), (255, 255, 255), 18))
            y += 26
    drawer.draw(img, texts)
    return img


def analyze(backend, matcher, img):
    results = []
    for f in backend.detect(img):
        per = matcher.scores(f["emb"])
        name, best, best_s, second_s = matcher.decide(per)
        results.append({**f, "scores": per, "name": name, "best": best,
                        "best_score": best_s, "second_score": second_s})
    return results


# ----------------------------------------------------------------------------
# 명령: enroll
# ----------------------------------------------------------------------------
def enroll_image(backend, db, name, img, src):
    faces = detect_robust(backend, img)
    if not faces:
        print(f"  [실패] 얼굴 없음: {src}")
        return False
    if len(faces) > 1:
        print(f"  [주의] 얼굴 {len(faces)}개 -> 가장 큰 얼굴만 등록: {src}")
    f = largest(faces)
    w = f["bbox"][2] - f["bbox"][0]
    if w < 80:
        print(f"  [주의] 얼굴이 작습니다({w}px). 가까이서 찍은 사진이 더 좋아요: {src}")
    db.add(name, f["emb"], src)
    print(f"  [등록] {name} <- {os.path.basename(src)} (검출 점수 {f['score']:.2f}, 얼굴 폭 {w}px)")
    return True


def cmd_enroll(args):
    backend = make_backend(args)
    db = FaceDB(db_path(args), load=not args.reset)
    if args.reset:
        print("[DB] 기존 등록을 모두 지우고 새로 만듭니다.")

    added = 0
    if args.dir:
        # photos/이름/*.jpg 구조
        subdirs = sorted(d for d in os.listdir(args.dir) if os.path.isdir(os.path.join(args.dir, d)))
        if not subdirs:
            sys.exit(f"{args.dir} 안에 사람별 폴더가 없습니다. 예: {args.dir}/홍길동/1.jpg")
        for person in subdirs:
            if args.name and person != args.name:
                continue
            if args.replace:
                db.remove(person)
            for p in list_images(os.path.join(args.dir, person)):
                img = imread(p)
                if img is None:
                    print(f"  [실패] 사진을 못 읽음: {p}")
                    continue
                added += enroll_image(backend, db, person, img, os.path.relpath(p, args.dir))
    elif args.name and args.source and not is_camera(args.source):
        # --name 이름 --source 사진파일/폴더
        if args.replace:
            db.remove(args.name)
        for p in list_images(args.source):
            img = imread(p)
            if img is not None:
                added += enroll_image(backend, db, args.name, img, os.path.basename(p))
    elif args.name and args.source:
        if args.replace:
            db.remove(args.name)
        added = enroll_camera(backend, db, args)
    else:
        sys.exit("--dir 폴더 또는 --name 이름 --source (카메라/사진) 을 주세요. (-h 로 도움말)")

    if added == 0:
        sys.exit("등록된 얼굴이 없습니다. DB는 바뀌지 않았습니다.")
    db.save()
    print(f"\n[DB] {added}장 추가 -> {db.path}")
    print_people(db)
    check_similarity_between_people(db)


def enroll_camera(backend, db, args):
    cam = open_camera(args.source)
    drawer = TextDrawer()
    snap_dir = os.path.join(HERE, "enrolled_photos", args.name) if args.save_photos else None
    if snap_dir:
        os.makedirs(snap_dir, exist_ok=True)
    got = 0
    print(f"[등록] {args.name}: 얼굴을 화면 가운데에 두고 스페이스바 (총 {args.count}장, "
          "정면/살짝 왼쪽/살짝 오른쪽 추천). Q = 끝내기")
    try:
        while got < args.count:
            ok, frame = cam.read()
            if not ok:
                continue
            faces = backend.detect(frame)
            disp = frame.copy()
            for f in faces:
                x1, y1, x2, y2 = f["bbox"]
                cv2.rectangle(disp, (x1, y1), (x2, y2), (0, 200, 255), 2)
            msg = f"{args.name} 등록 {got}/{args.count}  |  SPACE 촬영  Q 종료"
            if len(faces) > 1:
                msg += "  (얼굴 여러 개: 가장 큰 얼굴 사용)"
            drawer.draw(disp, [(msg, (10, 10), (255, 255, 255), 24)])
            cv2.imshow("enroll", disp)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k == ord(" "):
                if not faces:
                    print("  얼굴이 안 보입니다. 다시 시도하세요.")
                    continue
                f = largest(faces)
                src = f"camera_{dt.datetime.now():%Y%m%d_%H%M%S}_{got + 1}"
                db.add(args.name, f["emb"], src)
                got += 1
                print(f"  [등록] {args.name} {got}/{args.count} (검출 점수 {f['score']:.2f})")
                if snap_dir:
                    imwrite(os.path.join(snap_dir, src + ".jpg"), frame)
    finally:
        cam.release()
        cv2.destroyAllWindows()
    return got


def print_people(db):
    people = db.people()
    print(f"[DB] 등록된 사람 {len(people)}명:")
    for n, c in sorted(people.items()):
        print(f"   - {n}: {c}장")


def check_similarity_between_people(db):
    """서로 다른 사람끼리 너무 비슷하면 미리 알려줌 (오인식 위험)."""
    people, M, idx = db.matrix()
    if len(people) < 2:
        return
    means = np.stack([M[idx == i].mean(0) for i in range(len(people))])
    means /= np.linalg.norm(means, axis=1, keepdims=True)
    S = means @ means.T
    print("[DB] 등록된 사람끼리의 유사도 (낮을수록 구분이 쉬움):")
    for i in range(len(people)):
        for j in range(i + 1, len(people)):
            warn = "  <- 비슷함! 사진을 더 다양하게" if S[i, j] > 0.35 else ""
            print(f"   {people[i]} vs {people[j]}: {S[i, j]:.3f}{warn}")
    # 같은 사람 사진끼리
    for i, p in enumerate(people):
        E = M[idx == i]
        if len(E) > 1:
            s = E @ E.T
            vals = s[np.triu_indices(len(E), 1)]
            print(f"   {p} 본인 사진끼리: 최소 {vals.min():.3f} / 평균 {vals.mean():.3f}")


def cmd_list(args):
    db = FaceDB(db_path(args))
    if not db.names:
        print(f"등록된 얼굴이 없습니다 ({db.path}).")
        return
    print_people(db)
    for n, s in zip(db.names, db.srcs):
        print(f"     {n}: {s}")
    check_similarity_between_people(db)


def cmd_remove(args):
    db = FaceDB(db_path(args))
    n = db.remove(args.name)
    db.save()
    print(f"{args.name}: {n}장 삭제 -> {db.path}")


# ----------------------------------------------------------------------------
# 명령: recognize
# ----------------------------------------------------------------------------
def cmd_recognize(args):
    backend = make_backend(args)
    db = FaceDB(db_path(args))
    thr = args.threshold if args.threshold is not None else DEFAULT_THRESHOLD[args.backend]
    matcher = Matcher(db, thr, args.margin)
    print(f"[DB] {', '.join(matcher.people)} ({len(db.names)}장) | 기준값 {thr:.3f}, 여유 {args.margin:.3f}")
    drawer = TextDrawer()
    os.makedirs(args.out, exist_ok=True)
    log = None
    if args.log:
        path = os.path.join(args.out, f"recognize_{dt.datetime.now():%Y%m%d_%H%M%S}.csv")
        fh = open(path, "w", newline="", encoding="utf-8-sig")
        log = csv.writer(fh)
        log.writerow(["time", "source", "label", "face_idx", "result", "best", "best_score",
                      "second_score", "det_score", "face_width"] + [f"score_{p}" for p in matcher.people])
        print(f"[LOG] {path}")

    def write_log(src, results):
        if log is None:
            return
        now = dt.datetime.now().isoformat(timespec="milliseconds")
        for i, r in enumerate(results):
            log.writerow([now, src, args.label, i, r["name"], r["best"], f"{r['best_score']:.4f}",
                          f"{r['second_score']:.4f}", f"{r['score']:.3f}", r["bbox"][2] - r["bbox"][0]]
                         + [f"{s:.4f}" for s in r["scores"]])

    if not is_camera(args.source):
        run_on_images(args, backend, matcher, drawer, write_log)
    else:
        run_on_camera(args, open_camera(args.source), backend, matcher, drawer, write_log)
    if log is not None:
        fh.close()


def print_result(prefix, results):
    if not results:
        print(f"{prefix}: 얼굴 없음")
    for i, r in enumerate(results):
        print(f"{prefix} 얼굴{i + 1}: {r['name']:<10} 점수 {r['best_score']:.3f} "
              f"(가장 비슷: {r['best']}, 2등과 차이 {r['best_score'] - r['second_score']:.3f})")


def run_on_images(args, backend, matcher, drawer, write_log):
    files = list_images(args.source)
    if not files:
        sys.exit(f"사진을 찾을 수 없습니다: {args.source}")
    for p in files:
        img = imread(p)
        if img is None:
            print(f"[실패] 사진을 못 읽음: {p}")
            continue
        results = analyze(backend, matcher, img)
        print_result(os.path.basename(p), results)
        write_log(p, results)
        disp = draw_results(img.copy(), results, matcher, drawer)
        out_path = os.path.join(args.out, "result_" + os.path.basename(p))
        imwrite(out_path, disp)
        if not args.no_show:
            h, w = disp.shape[:2]
            scale = min(1.0, 1280 / w, 800 / h)
            cv2.imshow("recognize", cv2.resize(disp, None, fx=scale, fy=scale))
            print("   (아무 키 = 다음, Q = 종료)")
            if (cv2.waitKey(0) & 0xFF) in (ord("q"), 27):
                break
    cv2.destroyAllWindows()
    print(f"결과 이미지: {args.out}/result_*.jpg")


def run_on_camera(args, cam, backend, matcher, drawer, write_log):
    print("키: Q 종료 | S 화면 저장 | +/- 기준값 조절 | L 지금 결과 로그 1회 | A 로그 자동(0.5초마다) 켜기/끄기")
    fps, t_prev, auto_log, t_log = None, time.time(), False, 0.0
    try:
        while True:
            ok, frame = cam.read()
            if not ok or frame is None:
                continue
            if args.flip:
                frame = cv2.flip(frame, 1)
            results = analyze(backend, matcher, frame)
            now = time.time()
            dt_s = now - t_prev
            t_prev = now
            fps = (1 / dt_s) if fps is None else 0.9 * fps + 0.1 * (1 / max(dt_s, 1e-6))
            disp = draw_results(frame.copy(), results, matcher, drawer, fps)
            if auto_log and now - t_log >= 0.5:
                write_log("camera", results)
                t_log = now
            cv2.imshow("recognize", disp)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k == ord("s"):
                path = os.path.join(args.out, f"snap_{dt.datetime.now():%Y%m%d_%H%M%S}.jpg")
                imwrite(path, disp)
                print(f"[저장] {path}")
                print_result("  ", results)
            if k in (ord("+"), ord("=")):
                matcher.threshold = round(matcher.threshold + 0.02, 3)
                print(f"기준값 {matcher.threshold:.2f}")
            if k in (ord("-"), ord("_")):
                matcher.threshold = round(matcher.threshold - 0.02, 3)
                print(f"기준값 {matcher.threshold:.2f}")
            if k == ord("l"):
                write_log("camera", results)
                print_result("[LOG]", results)
            if k == ord("a"):
                auto_log = not auto_log
                print("자동 로그", "켬" if auto_log else "끔", "" if args.log else "(--log 를 줘야 파일에 저장됩니다)")
    finally:
        cam.release()
        cv2.destroyAllWindows()


# ----------------------------------------------------------------------------
# 명령: eval (테스트 사진으로 정확도 + 추천 기준값)
# ----------------------------------------------------------------------------
def cmd_eval(args):
    backend = make_backend(args)
    db = FaceDB(db_path(args))
    thr = args.threshold if args.threshold is not None else DEFAULT_THRESHOLD[args.backend]
    matcher = Matcher(db, thr, args.margin)
    enrolled_srcs = set(os.path.basename(s) for s in db.srcs)

    rows = []  # (정답, 사람별 점수)
    for person in sorted(os.listdir(args.dir)):
        pdir = os.path.join(args.dir, person)
        if not os.path.isdir(pdir):
            continue
        truth = UNKNOWN if person.lower() in UNKNOWN_DIR_NAMES or person not in matcher.people else person
        for p in list_images(pdir):
            if os.path.basename(p) in enrolled_srcs and truth != UNKNOWN:
                print(f"  [주의] 등록에 쓴 사진과 이름이 같음 (점수가 부풀려질 수 있음): {p}")
            img = imread(p)
            faces = detect_robust(backend, img) if img is not None else []
            if not faces:
                print(f"  [건너뜀] 얼굴 없음: {p}")
                continue
            rows.append((truth, matcher.scores(largest(faces)["emb"]), p))
    if not rows:
        sys.exit("평가할 사진이 없습니다.")

    def run(threshold, margin):
        matcher.threshold, matcher.margin = threshold, margin
        correct, wrong_person, false_unknown, false_accept = 0, 0, 0, 0
        for truth, per, _ in rows:
            pred = matcher.decide(per)[0]
            if pred == truth:
                correct += 1
            elif truth == UNKNOWN:
                false_accept += 1        # 미등록자를 팀원으로 착각 (가장 위험)
            elif pred == UNKNOWN:
                false_unknown += 1       # 팀원인데 Unknown
            else:
                wrong_person += 1        # 다른 팀원으로 착각
        return correct, wrong_person, false_unknown, false_accept

    n = len(rows)
    n_unknown = sum(1 for t, _, _ in rows if t == UNKNOWN)
    print(f"\n테스트 사진 {n}장 (팀원 {n - n_unknown}장, 미등록자 {n_unknown}장)")

    c, wp, fu, fa = run(thr, args.margin)
    print(f"\n[기준값 {thr:.3f}] 정확도 {c / n * 100:.1f}%  | 다른 팀원으로 착각 {wp}  | "
          f"팀원인데 Unknown {fu}  | 미등록자를 팀원으로 착각 {fa}")

    # 혼동표
    labels = matcher.people + [UNKNOWN]
    conf = {t: {p: 0 for p in labels} for t in labels}
    for truth, per, path in rows:
        pred = matcher.decide(per)[0]
        conf[truth][pred] += 1
        if pred != truth:
            print(f"   틀림: {path} 정답={truth} 예측={pred} 점수={per.max():.3f}")
    print("\n혼동표 (행=정답, 열=예측)")
    w = max(8, max(len(x) for x in labels) + 2)
    print(" " * w + "".join(f"{p:>{w}}" for p in labels))
    for t in labels:
        if sum(conf[t].values()):
            print(f"{t:<{w}}" + "".join(f"{conf[t][p]:>{w}}" for p in labels))

    # 점수 분포
    gen = [per[matcher.people.index(t)] for t, per, _ in rows if t != UNKNOWN]
    imp = [s for t, per, _ in rows for i, s in enumerate(per) if matcher.people[i] != t]
    if gen:
        print(f"\n본인 점수   : 최소 {min(gen):.3f} / 평균 {np.mean(gen):.3f}")
    if imp:
        print(f"남과의 점수 : 최대 {max(imp):.3f} / 평균 {np.mean(imp):.3f}")
    if gen and imp and min(gen) > max(imp):
        print(f"-> 완전히 분리됨. {max(imp):.3f} ~ {min(gen):.3f} 사이 어디든 기준값으로 쓸 수 있어요.")

    # 기준값 훑어보기: 미등록자 착각(fa)이 가장 적은 것 중에서 정확도가 가장 높은 값
    results_by_t = []
    print("\n기준값별 결과")
    print(f"{'기준값':>8} {'정확도':>8} {'착각':>6} {'Unknown':>8} {'미등록통과':>10}")
    for t in np.arange(0.20, 0.71, 0.02):
        c, wp, fu, fa = run(float(t), args.margin)
        print(f"{t:>8.2f} {c / n * 100:>7.1f}% {wp:>6} {fu:>8} {fa:>10}")
        results_by_t.append(((fa + wp, -c), float(t)))
    # 오류가 가장 적은 값들 중 가운데 값 (조명/각도가 바뀌어도 여유가 있도록)
    best_key = min(k for k, _ in results_by_t)
    ties = [t for k, t in results_by_t if k == best_key]
    rec = ties[len(ties) // 2]
    print(f"\n추천 기준값: {rec:.2f}  (남으로 착각/미등록자 통과가 가장 적고 정확도가 가장 높은 구간 "
          f"{ties[0]:.2f}~{ties[-1]:.2f} 의 가운데)")
    print(f"   -> python face_test.py recognize --source realsense --threshold {rec:.2f}")
    if n_unknown == 0:
        print("※ 미등록자 사진이 없어서 Unknown 판정은 평가되지 않았습니다. "
              f"{args.dir}/unknown/ 에 팀원이 아닌 사람 사진을 넣으면 더 정확한 추천이 나옵니다.")


# ----------------------------------------------------------------------------
def db_path(args):
    return args.db or os.path.join(HERE, f"face_db_{args.backend}.npz")


def parse_args(argv=None):
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--backend", choices=["insightface", "sface"], default="insightface",
                        help="얼굴 인식 모델 (기본 insightface)")
    common.add_argument("--model", default="buffalo_l",
                        help="InsightFace 모델 묶음: buffalo_l(정확) | buffalo_s(가벼움)")
    common.add_argument("--det-size", type=int, default=640, help="InsightFace 검출 입력 크기 (작을수록 빠름: 320)")
    common.add_argument("--cpu", action="store_true", help="GPU가 있어도 CPU로 실행")
    common.add_argument("--db", default=None, help="얼굴 DB 파일 (기본 face_db_<backend>.npz)")
    common.add_argument("--model-dir", default=os.path.join(HERE, "models"), help="SFace 모델 저장 폴더")

    p = argparse.ArgumentParser(description="팀원 얼굴 인식 테스트 (사전 학습 모델 + 임베딩 비교)",
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)

    e = sub.add_parser("enroll", parents=[common], help="얼굴 등록")
    e.add_argument("--dir", help="사람별 폴더가 든 사진 폴더 (폴더 이름 = 사람 이름)")
    e.add_argument("--name", help="등록할 사람 이름 (--dir 와 함께 쓰면 그 사람만)")
    e.add_argument("--source", help="realsense | webcam:0 | 사진파일 | 사진폴더 (--name 과 함께)")
    e.add_argument("--count", type=int, default=3, help="카메라로 찍을 장수 (기본 3)")
    e.add_argument("--replace", action="store_true", help="그 사람의 기존 등록을 지우고 새로 등록")
    e.add_argument("--reset", action="store_true", help="DB 전체를 비우고 새로 등록")
    e.add_argument("--save-photos", action="store_true", help="카메라로 찍은 원본도 enrolled_photos/ 에 저장")

    r = sub.add_parser("recognize", parents=[common], help="얼굴 인식")
    r.add_argument("--source", default="realsense", help="realsense | webcam:0 | 사진파일 | 사진폴더")
    r.add_argument("--threshold", type=float, default=None,
                   help="이 점수 이상이어야 팀원으로 인정 (기본 insightface 0.40 / sface 0.363)")
    r.add_argument("--margin", type=float, default=0.0,
                   help="1등과 2등 점수 차이가 이만큼은 나야 인정 (예: 0.05). 기본 0 = 안 씀")
    r.add_argument("--out", default=os.path.join(HERE, "results"), help="결과 저장 폴더")
    r.add_argument("--log", action="store_true", help="인식 결과를 CSV로 저장")
    r.add_argument("--label", default="", help="CSV에 적을 실험 조건 이름 (예: 형광등_1m)")
    r.add_argument("--flip", action="store_true", help="카메라 화면 좌우 반전 (거울처럼)")
    r.add_argument("--no-show", action="store_true", help="사진 입력일 때 창 안 띄우고 결과만 저장")

    v = sub.add_parser("eval", parents=[common], help="테스트 사진으로 정확도/추천 기준값 계산")
    v.add_argument("--dir", required=True, help="사람별 폴더 + unknown 폴더가 든 테스트 사진 폴더")
    v.add_argument("--threshold", type=float, default=None)
    v.add_argument("--margin", type=float, default=0.0)

    sub.add_parser("list", parents=[common], help="등록된 사람 보기")
    d = sub.add_parser("remove", parents=[common], help="등록된 사람 지우기")
    d.add_argument("--name", required=True)
    return p.parse_args(argv)


def main():
    args = parse_args()
    {"enroll": cmd_enroll, "recognize": cmd_recognize, "eval": cmd_eval,
     "list": cmd_list, "remove": cmd_remove}[args.cmd](args)


if __name__ == "__main__":
    main()
