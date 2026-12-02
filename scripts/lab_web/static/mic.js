class LockerMic extends AudioWorkletProcessor {
  constructor() {
    super();
    this.frame = new Int16Array(2560);
    this.offset = 0;
  }

  process(inputs) {
    const samples = inputs[0]?.[0];
    if (!samples) return true;
    for (const sample of samples) {
      this.frame[this.offset++] = Math.max(-32768, Math.min(32767, Math.round(sample * 32768)));
      if (this.offset === this.frame.length) {
        this.port.postMessage(this.frame.buffer, [this.frame.buffer]);
        this.frame = new Int16Array(2560);
        this.offset = 0;
      }
    }
    return true;
  }
}
registerProcessor("locker-mic", LockerMic);
