const form = document.querySelector("#request");
const input = document.querySelector("#utterance");
const submit = document.querySelector("#submit");
const status = document.querySelector("#status");
const transcript = document.querySelector("#transcript");
const reply = document.querySelector("#reply");
const plan = document.querySelector("#plan");
const comparison = document.querySelector("#comparison");
const attendance = document.querySelector("#attendance");
const boxes = [...document.querySelectorAll("#items input")];
const gpt = document.querySelector("#gpt");
const voiceStart = document.querySelector("#voice-start");
const voiceStop = document.querySelector("#voice-stop");
const voiceStatus = document.querySelector("#voice-status");
let audio, microphone, voiceNode;
let voiceActive = false;
let voiceSending = false;

function config(type) {
    return {type, gpt: gpt.checked, attendance: attendance.value,
            stored: boxes.filter(box => box.checked).map(box => box.value)};
}

async function stopVoice(notifyServer = true) {
    voiceActive = voiceSending = false;
    if (notifyServer && socket.readyState === WebSocket.OPEN) {
        socket.send(JSON.stringify({type: "voice_stop"}));
    }
    microphone?.getTracks().forEach(track => track.stop());
    if (audio && audio.state !== "closed") await audio.close();
    microphone = audio = voiceNode = null;
    voiceStart.disabled = false;
    voiceStop.disabled = true;
}

voiceStart.addEventListener("click", async () => {
    voiceStart.disabled = true;
    try {
        if (socket.readyState !== WebSocket.OPEN) throw new Error("서버에 연결해 주세요.");
        if (!navigator.mediaDevices?.getUserMedia) throw new Error("마이크는 HTTPS 또는 localhost에서 사용할 수 있어요.");
        audio = new AudioContext({sampleRate: 16000});
        if (audio.sampleRate !== 16000) throw new Error("16kHz 오디오를 지원하지 않아요.");
        await audio.resume();
        microphone = await navigator.mediaDevices.getUserMedia({audio: {channelCount: 1, echoCancellation: true}});
        await audio.audioWorklet.addModule("/pcm.js");
        voiceNode = new AudioWorkletNode(audio, "pcm-frames");
        voiceNode.port.onmessage = event => {
            if (voiceSending && socket.readyState === WebSocket.OPEN) socket.send(event.data);
        };
        audio.createMediaStreamSource(microphone).connect(voiceNode);
        voiceNode.connect(audio.destination);
        voiceActive = true;
        voiceStop.disabled = false;
        voiceStatus.textContent = "음성 인식을 준비하고 있어요.";
        socket.send(JSON.stringify(config("voice_start")));
    } catch (error) {
        await stopVoice();
        voiceStatus.textContent = error.message;
    }
});
voiceStop.addEventListener("click", () => void stopVoice());
for (const control of [attendance, ...boxes, gpt]) {
    control.addEventListener("change", () => {
        if (voiceActive && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(config("voice_config")));
    });
}

const endpoint = new URL("/judge", window.location.href);
endpoint.protocol = location.protocol === "https:" ? "wss:" : "ws:";
const socket = new WebSocket(endpoint);
let results = {};
let comparing = false;

socket.addEventListener("open", () => {
    status.textContent = "테스트 문장을 입력하세요.";
    submit.disabled = false;
});
socket.addEventListener("close", () => {
    status.textContent = "연결이 종료됐어요. 서버가 켜져 있는지 확인한 뒤 새로고침하세요.";
    submit.disabled = true;
    void stopVoice(false);
});

form.addEventListener("submit", event => {
    event.preventDefault();
    const text = input.value.trim();
    if (!text || submit.disabled || socket.readyState !== WebSocket.OPEN) return;
    comparing = gpt.checked;
    voiceSending = false;
    results = {};
    submit.disabled = true;
    gpt.disabled = true;
    transcript.textContent = text;
    reply.textContent = comparing ? "판단 중…" : "꺼짐";
    plan.textContent = "판단 중…";
    comparison.textContent = comparing ? "속도 비교 대기 중" : "Laya 실행 중";
    status.textContent = "문장을 판단 중이에요.";
    socket.send(JSON.stringify({
        text,
        gpt: comparing,
        attendance: attendance.value,
        stored: boxes.filter(box => box.checked).map(box => box.value),
    }));
});

function showComparison() {
    const gptResult = results.gpt;
    const localResult = results.laya;
    if (!comparing) return "GPT가 꺼져 있어요. Laya만 실행했어요.";
    if (gptResult?.action === "ERROR" || localResult?.action === "ERROR" ||
        !(gptResult?.model_seconds > 0 && localResult?.model_seconds > 0)) {
        return "속도 비교 불가 · 모델 호출이 생략되었거나 실패했어요.";
    }
    const ratio = gptResult.model_seconds / localResult.model_seconds;
    return ratio >= 1
        ? `모델 호출 시간 기준 Laya가 GPT보다 ${ratio.toFixed(2)}배 빠릅니다.`
        : `모델 호출 시간 기준 Laya가 GPT보다 ${(1 / ratio).toFixed(2)}배 느립니다.`;
}

socket.addEventListener("message", event => {
    const {state, text, model, result, disagreement} = JSON.parse(event.data);
    if (state === "voice_ready") {
        voiceSending = voiceActive;
        voiceStatus.textContent = text;
    } else if (state === "voice_wake") {
        voiceStatus.textContent = "말씀하세요.";
        transcript.textContent = "—";
    } else if (state === "voice_partial") {
        transcript.textContent = text;
    } else if (state === "voice_stopped") {
        voiceStatus.textContent = text;
    } else if (state === "processing") {
        voiceSending = false;
        comparing = gpt.checked;
        results = {};
        transcript.textContent = text;
        reply.textContent = comparing ? "판단 중…" : "꺼짐";
        plan.textContent = "판단 중…";
        comparison.textContent = comparing ? "속도 비교 대기 중" : "Laya 실행 중";
        status.textContent = "문장을 판단 중이에요.";
        submit.disabled = true;
        gpt.disabled = true;
    } else if (state === "model_result") {
        results[model] = result;
        const target = model === "gpt" ? reply : plan;
        const items = result.items.join(", ") || "없음";
        const time = result.model_seconds === null ? "모델 호출 없음" : `모델 호출 ${result.model_seconds}초`;
        target.textContent = `${result.reply} | 판단 ${result.action} | 물품 ${items} | ${time} | 전체 ${result.seconds}초`;
    } else if (state === "complete" || state === "error") {
        if (disagreement) plan.textContent += " | 두 결과가 달라요.";
        comparison.textContent = state === "complete" ? showComparison() : "—";
        if (state === "error") {
            reply.textContent = plan.textContent = "—";
            if (voiceActive) {
                void stopVoice();
                voiceStatus.textContent = text;
            }
        }
        status.textContent = state === "error" ? text : "판단이 끝났어요.";
        submit.disabled = false;
        gpt.disabled = false;
        input.focus();
        input.select();
    }
});
