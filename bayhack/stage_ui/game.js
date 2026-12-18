/* Virtual interaction only. No robot coordinates are inferred from the hand. */
(() => {
  "use strict";
  const radius = .098;
  const hold = 260;
  function targets(count, random = Math.random) {
    const points = [[.65, .42]];
    while (points.length < count) {
      // Keep consecutive circles separate and leave room for the whole hand.
      const last = points[points.length - 1];
      let p = [last[0]<.5 ? .76 : .24, last[1]<.515 ? .71 : .32];
      for (let i=0; i<32; ++i) {
        const candidate = [.24+.52*random(), .32+.39*random()];
        if (Math.hypot(candidate[0]-last[0], candidate[1]-last[1]) > .235) {
          p = candidate;
          break;
        }
      }
      points.push(p);
    }
    return points;
  }

  class Round {
    constructor(count, depth=false) {
      this.goals = targets(count);
      this.depth = depth;
      this.reference = null;
      this.samples = [];
      this.last = -Infinity;
      this.clear();
    }
    clear() {
      this.start = null;
      this.progress = 0;
      this.hit = false;
    }
    get completed() { return this.samples.length === this.goals.length; }
    get target() { return this.goals[Math.min(this.samples.length, this.goals.length-1)]; }
    observe(ms, palm, wrist, aspect) {
      if (this.completed || !Number.isFinite(ms) || ms <= this.last) return false;
      if (ms-this.last > 250) this.clear();
      this.last = ms;
      if (!palm || !palm.slice(0,2).every(v=>v>=0 && v<=1)) {
        this.clear();
        return false;
      }
      const z = palm[2];
      if (this.depth && Number.isFinite(z) && z>0 && this.reference === null) this.reference = z;
      const [x,y] = this.target;
      const distance = Math.hypot((palm[0]-x)*aspect, palm[1]-y)/Math.min(aspect,1);
      const depthOK = !this.depth || (this.reference !== null && Number.isFinite(z) &&
        z>0 && Math.abs(z-this.reference)<=40);
      if (!(distance<=radius) || !depthOK) {
        this.clear();
        return false;
      }
      this.hit = true;
      if (this.start === null) this.start = ms;
      this.progress = Math.min(1, (ms-this.start)/hold);
      if (this.progress<1) return false;
      this.samples.push({target:this.target, palm, wrist, ms});
      this.clear();
      return true;
    }
  }
  window.StageGame = {Round, radius};
})();
