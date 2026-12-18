/* Preview images and scoring observations have different lifetimes.
   All browser times use performance.now(), device observations use server milliseconds. */
(() => {
  "use strict";
  const freshMs = 250, holdMs = 2000;
  function smooth(last, raw, dt) {
    if (!last || !raw.palm || !last.palm || dt<=0 || dt>140) return raw;
    // Stabilize small landmark jitter, but follow a deliberate movement immediately.
    const delta = Math.hypot(last.palm[0]-raw.palm[0],last.palm[1]-raw.palm[1]);
    const weight = Math.min(1,1-Math.exp(-dt/60)+delta*9);
    const blend = (p,q) => p && q ? q.map((v,i)=>i<2 ? p[i]+(v-p[i])*weight : v) : q;
    return {
      palm:blend(last.palm,raw.palm), wrist:blend(last.wrist,raw.wrist),
      points:raw.points?.map((q,i)=>blend(last.points?.[i],q))
    };
  }

  class Preview {
    constructor() {
      this.lastId = 0;
      this.videoMs = this.handMs = -Infinity;
      this.reset();
    }
    reset() {
      this.frame = null;
      this.failed = false;
      this.handMs = this.videoMs;
      this.display = null;
      this.frames = this.detections = 0;
      this.start = null;
      this.rate = "";
    }
    error() {
      // Keep only the pixels. A failed transfer must never complete a hit.
      this.failed = true;
      this.handMs = this.videoMs;
      this.display = null;
    }
    push(packet, image, started, received, serverMs) {
      const queued = Number.isFinite(serverMs) ? serverMs-packet.ms : 0;
      const at = started-Math.max(0,queued,packet.delay);
      if (!(packet.id>this.lastId && packet.ms>this.videoMs && received-at>=0 && received-at<400)) {
        return;
      }
      this.failed = false;
      this.lastId = packet.id;
      this.videoMs = packet.ms;
      this.frame = {packet,image,at};
    }
    read(now) {
      const frame = this.frame;
      if (!frame) return {state:this.failed?"lost":"starting"};
      const {packet,image,at} = frame;
      const age = now-at;
      if (age>=holdMs) {
        this.reset();
        this.failed = true;
        return {state:"lost"};
      }
      if (this.failed || age>freshMs) {
        this.display = null;
        return {state:"hold",image,opacity:Math.min(1,(holdMs-age)/300)};
      }
      if (this.start===null) this.start = now;
      if (!frame.drawn) {this.frames++;frame.drawn=true;}
      const stamp = packet.hand_ms;
      const valid = Number.isFinite(stamp) && stamp<=packet.ms && stamp>=this.handMs &&
                    packet.ms-stamp+age<=freshMs;
      const fresh = valid && stamp>this.handMs;
      if (fresh) {
        const {points,palm,wrist} = packet;
        this.display = smooth(this.display,{points,palm,wrist},stamp-this.handMs);
        this.handMs = stamp;
        this.detections++;
      }
      if (!valid) this.display = null;
      if (now-this.start>=1000) {
        const fps = count=>Math.round(count*1000/(now-this.start));
        this.rate = "画面 "+fps(this.frames)+" · 识别 "+fps(this.detections)+" FPS";
        this.frames = this.detections = 0;
        this.start = now;
      }
      return {state:"live", image, overlay:this.display, raw:fresh?packet:null,rate:this.rate,
              desk:packet.desk, measured:valid};
    }
  }
  window.StagePreview=Preview;
})();
