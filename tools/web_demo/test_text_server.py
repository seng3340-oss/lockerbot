import asyncio
import json
import unittest
from contextlib import asynccontextmanager
from types import SimpleNamespace
from unittest.mock import Mock, patch

from server import run


class TextServerTest(unittest.IsolatedAsyncioTestCase):
    async def test_submission_only_calls_gpt_when_enabled(self):
        ready = asyncio.get_running_loop().create_future()

        @asynccontextmanager
        async def capture_server(handler, *args, **kwargs):
            ready.set_result(handler)
            yield

        laya = Mock(return_value={"intent": "RETURN", "include": ["earphone"]})
        gpt = Mock(return_value={"intent": "RETURN", "include": ["earphone"]})
        args = SimpleNamespace(host="localhost", port=8765, cert=None, key=None)
        async def run_model(function, *args, **kwargs):
            return function(*args, **kwargs)

        with patch("websockets.asyncio.server.serve", capture_server), patch(
            "server.asyncio.to_thread", run_model
        ):
            task = asyncio.create_task(run(args, {"laya": laya, "gpt": gpt}))
            try:
                handler = await asyncio.wait_for(ready, 2)
                request = {"text": "나 이어폰 주고 립밤은 주지 마", "attendance": "AT_WORK",
                           "stored": ["earphone", "lip"]}

                async def submit(use_gpt):
                    class Socket:
                        async def __aiter__(self):
                            yield json.dumps(dict(request, gpt=use_gpt))

                        async def send(self, message):
                            messages.append(json.loads(message))

                    messages = []
                    await handler(Socket())
                    self.assertEqual(messages[-1]["state"], "complete")
                    return {msg["model"] for msg in messages if msg["state"] == "model_result"}

                self.assertEqual(await submit(False), {"laya"})
                gpt.assert_not_called()
                self.assertEqual(laya.call_args.args[0]["transcript"], request["text"])
                self.assertEqual(await submit(True), {"laya", "gpt"})
                gpt.assert_called_once()
            finally:
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
