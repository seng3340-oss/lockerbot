import argparse
import logging
import asyncio
import ssl
import os
import time
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
# Voice code lives in the ROS package; import it straight from the source tree (no colcon needed).
sys.path.insert(0, str(ROOT.parents[1] / "ws_cobot2/src/lockerbot_voice"))

from lockerbot_voice.decision import World, decide  # noqa: E402
from lockerbot_voice.laya_intent import make_interpreter  # noqa: E402
from lockerbot_voice.openai_intent import openai_interpreter  # noqa: E402
from lockerbot_voice.resources import model_dir  # noqa: E402
MAX_TEXT_LENGTH = 1000


async def run(args, interpreters):
    import json
    from http import HTTPStatus

    from websockets.asyncio.server import serve
    from websockets.datastructures import Headers
    from websockets.exceptions import ConnectionClosed
    from websockets.http11 import Response

    tls = None
    if args.cert and args.key:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(args.cert, args.key)

    model_lock = asyncio.Lock()
    assets = {
        "/": ("text.html", "text/html; charset=utf-8"),
        "/text.js": ("text.js", "text/javascript; charset=utf-8"),
        "/pcm.js": ("pcm.js", "text/javascript; charset=utf-8"),
    }

    def route(connection, request):
        host = request.headers.get("Host", "")
        if tls is None and host not in {f"localhost:{args.port}", f"127.0.0.1:{args.port}"}:
            return connection.respond(HTTPStatus.FORBIDDEN, "Use localhost or HTTPS.")
        if request.path == "/judge":
            origin = ("https://" if tls else "http://") + host
            if request.headers.get("Origin") != origin:
                return connection.respond(HTTPStatus.FORBIDDEN, "Unexpected origin.")
            return None
        if request.path not in assets:
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found.")
        name, content_type = assets[request.path]
        body = (ROOT / name).read_bytes()
        return Response(200, "OK", Headers({
            "Content-Type": content_type,
            "Content-Length": str(len(body)),
            "Cache-Control": "no-store",
        }), body)

    async def handle(socket):
        async def send(state, text, **values):
            await socket.send(json.dumps({"state": state, "text": text, **values}, ensure_ascii=False))

        world = None
        pending = {}
        voice = None
        voice_world = None
        voice_gpt = False

        async def respond(text, current_world, use_gpt):
            nonlocal world, pending
            if world != current_world:
                pending.clear()
            world = current_world
            if not use_gpt:
                pending.pop("gpt", None)
            names = ("laya", "gpt") if use_gpt else ("laya",)

            async with model_lock:
                await send("processing", text)

                async def evaluate(name):
                    start = time.perf_counter()
                    model_seconds = None

                    def timed_interpret(context):
                        nonlocal model_seconds
                        call_start = time.perf_counter()
                        try:
                            return interpreters[name](context)
                        finally:
                            model_seconds = round(time.perf_counter() - call_start, 3)

                    try:
                        plan = await asyncio.to_thread(
                            decide, text, current_world, pending.get(name), timed_interpret,
                            use_model_for_confirmation=(name == "laya")
                        )
                    except Exception as error:
                        logging.error("%s 해석 실패 (%s, HTTP %s)", name,
                                      type(error).__name__, getattr(error, "status_code", "-"))
                        plan = {"action": "ERROR", "items": [], "pending": pending.get(name),
                                "reply": "GPT 설정에 실패했어요. .env의 OPENAI_API_KEY를 확인해 주세요."
                                if name == "gpt" and isinstance(error, ValueError)
                                else "판단하지 못했어요. 다시 입력해 주세요."}
                    seconds = round(time.perf_counter() - start, 3)
                    await send("model_result", "", model=name, result={
                        "reply": plan["reply"], "action": plan["action"],
                        "items": plan["items"], "seconds": seconds, "model_seconds": model_seconds,
                    })
                    return name, plan

                results = await asyncio.gather(*(evaluate(name) for name in names))
                pending = {name: plan["pending"] for name, plan in results}
                proposals = {item for item in pending.values() if item}
                if len(proposals) == 1:
                    pending = dict.fromkeys(names, next(iter(proposals)))
                signatures = {(plan["action"], tuple(plan["items"]), plan["pending"])
                              for _, plan in results}
                await send("complete", "", disagreement=len(signatures) > 1)

        try:
            async for frame in socket:
                try:
                    if isinstance(frame, bytes):
                        if voice is None:
                            continue
                        event = voice.feed(frame)
                        if event is None:
                            continue
                        state, text = event
                        if state == "result":
                            await respond(text, voice_world, voice_gpt)
                            voice.ready(follow_up=any(pending.values()))
                            await send("voice_ready", "답변을 말씀하세요." if any(pending.values())
                                       else "헬로 로키라고 말하세요.")
                        elif state == "timeout":
                            voice.ready()
                            pending.clear()
                            await send("voice_ready", "말을 듣지 못했어요. 헬로 로키라고 다시 말하세요.")
                        else:
                            await send("voice_" + state, text)
                        continue

                    data = json.loads(frame)
                    if not isinstance(data, dict):
                        raise ValueError("올바른 요청을 보내 주세요.")
                    if data.get("type") == "voice_stop":
                        voice = voice_world = None
                        await send("voice_stopped", "마이크가 꺼졌어요.")
                        continue
                    use_gpt = data.get("gpt", False)
                    if not isinstance(use_gpt, bool):
                        raise ValueError("GPT 설정이 올바르지 않아요.")
                    current_world = World.from_message(data)
                    if data.get("type") == "voice_config":
                        if voice is not None:
                            voice_world, voice_gpt = current_world, use_gpt
                        continue
                    if data.get("type") == "voice_start":
                        from lockerbot_voice.voice_input import VoiceSession
                        voice = await asyncio.to_thread(VoiceSession)
                        voice_world, voice_gpt = current_world, use_gpt
                        await send("voice_ready", "헬로 로키라고 말하세요.")
                        continue
                    text = data.get("text")
                    if not isinstance(text, str) or not text.strip() or len(text) > MAX_TEXT_LENGTH:
                        raise ValueError(f"1~{MAX_TEXT_LENGTH}자로 입력해 주세요.")
                    await respond(text.strip(), current_world, use_gpt)
                    if voice is not None:
                        voice.ready(follow_up=any(pending.values()))
                        await send("voice_ready", "답변을 말씀하세요." if any(pending.values())
                                   else "헬로 로키라고 말하세요.")
                except (ValueError, json.JSONDecodeError) as error:
                    await send("error", str(error))
        except ConnectionClosed:
            pass

    async with serve(handle, args.host, args.port, ssl=tls, process_request=route,
                     max_size=16384, max_queue=8, compression=None):
        print(f"태블릿 주소: {'https' if tls else 'http'}://{args.host}:{args.port}", flush=True)
        await asyncio.Future()


def main():
    parser = argparse.ArgumentParser(description="ROKEY 텍스트 판단 테스트")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", default=8765, type=int)
    parser.add_argument("--cert", type=Path)
    parser.add_argument("--key", type=Path)
    args = parser.parse_args()
    if bool(args.cert) != bool(args.key):
        parser.error("--cert와 --key를 함께 지정하세요.")
    if args.cert is None and args.host not in {"localhost", "127.0.0.1"}:
        parser.error("태블릿에서 Wi-Fi로 접속하려면 HTTPS 인증서와 키가 필요합니다.")
    try:
        os.environ.setdefault("HF_HOME", str(model_dir() / "hf"))
        os.environ.setdefault("HF_HUB_DISABLE_XET", "1")
        import torch
        from laya import Router
        torch.set_num_threads(2)
        router = Router()
        print("Laya 한국어 모델을 준비 중입니다...", flush=True)
        laya = make_interpreter(router)
        laya({"transcript": "출근했어", "world": {"employee": "유지환", "attendance": "OFF_DUTY", "stored": []}})
        print("Laya 준비 완료", flush=True)
    except ValueError as error:
        parser.error(str(error))
    gpt = None

    def interpret_with_gpt(context):
        nonlocal gpt
        if gpt is None:
            gpt = openai_interpreter(ROOT / ".env")
        return gpt(context)

    try:
        asyncio.run(run(args, {"gpt": interpret_with_gpt, "laya": laya}))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
