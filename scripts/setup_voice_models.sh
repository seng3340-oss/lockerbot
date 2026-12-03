#!/usr/bin/env bash
# Prepare the model files used by lockerbot_voice.
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "$0")/.." && pwd)"
models_dir="${LOCKERBOT_VOICE_MODELS:-$repo_dir/models/voice}"
voice_python="${LOCKERBOT_VOICE_PYTHON:-$repo_dir/.venv/bin/python}"
asr_name="sherpa-onnx-streaming-zipformer-korean-2024-06-16"
asr_dir="$models_dir/$asr_name"
wake_dir="$models_dir/wakeword"

asr_files=(
  encoder-epoch-99-avg-1.int8.onnx
  decoder-epoch-99-avg-1.onnx
  joiner-epoch-99-avg-1.int8.onnx
  tokens.txt
)

download_checked() {
  local url="$1" destination="$2" checksum="$3"
  curl --fail --location --retry 3 --output "$destination" "$url"
  if ! printf '%s  %s\n' "$checksum" "$destination" | sha256sum --check --status; then
    printf 'SHA-256 mismatch: %s\n' "$url" >&2
    return 1
  fi
}

mkdir -p -- "$asr_dir" "$wake_dir"
tmp_dir="$(mktemp -d -- "$models_dir/.voice-setup.XXXXXX")"
trap 'rm -rf -- "$tmp_dir"' EXIT

missing_asr=()
for name in "${asr_files[@]}"; do
  if [[ ! -s "$asr_dir/$name" ]]; then
    missing_asr+=("$asr_name/$name")
  fi
done

if (( ${#missing_asr[@]} > 0 )); then
  archive="$tmp_dir/asr.tar.bz2"
  download_checked \
    "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/$asr_name.tar.bz2" \
    "$archive" e346a5882a409650472be17326237e24df7bf409db6b4a8a52e1a61422bf2500
  tar -xjf "$archive" -C "$tmp_dir" -- "${missing_asr[@]}"
  for member in "${missing_asr[@]}"; do
    mv -- "$tmp_dir/$member" "$asr_dir/${member##*/}"
  done
fi

prepare_wake_asset() {
  local name="$1" checksum="$2"
  if [[ ! -s "$wake_dir/$name" ]]; then
    download_checked \
      "https://github.com/dscripka/openWakeWord/releases/download/v0.5.1/$name" \
      "$tmp_dir/$name" "$checksum"
    mv -- "$tmp_dir/$name" "$wake_dir/$name"
  fi
}

prepare_wake_asset embedding_model.onnx 70d164290c1d095d1d4ee149bc5e00543250a7316b59f31d056cff7bd3075c1f
prepare_wake_asset melspectrogram.onnx ba2b0e0f8b7b875369a2c89cb13360ff53bac436f2895cced9f479fa65eb176f

wake_name="hello_rokey_8332_32.onnx"
if [[ ! -s "$wake_dir/$wake_name" ]]; then
  if ! "$voice_python" -c 'import ai_edge_litert, onnx, onnxruntime'; then
    printf 'Install model conversion dependencies with: %s -m pip install onnx ai-edge-litert\n' "$voice_python" >&2
    exit 1
  fi
  "$voice_python" "$repo_dir/tools/convert_wakeword_tflite_to_onnx.py" \
    "$repo_dir/scripts/voice/hello_rokey_8332_32.tflite" "$tmp_dir/$wake_name"
  mv -- "$tmp_dir/$wake_name" "$wake_dir/$wake_name"
fi

printf 'Voice models ready: %s\n' "$(cd -- "$models_dir" && pwd)"
