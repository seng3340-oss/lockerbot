class PCMFrames extends AudioWorkletProcessor {
    constructor() {
        super();
        this.frame = new ArrayBuffer(2560);
        this.view = new DataView(this.frame);
        this.used = 0;
    }

    process(inputs) {
        for (const sample of inputs[0]?.[0] ?? []) {
            const amplitude = Math.max(-1, Math.min(1, sample));
            this.view.setInt16(this.used, amplitude * (amplitude < 0 ? 32768 : 32767), true);
            this.used += 2;
            if (this.used === this.frame.byteLength) {
                this.port.postMessage(this.frame, [this.frame]);
                this.frame = new ArrayBuffer(2560);
                this.view = new DataView(this.frame);
                this.used = 0;
            }
        }
        return true;
    }
}

registerProcessor("pcm-frames", PCMFrames);
