/** Offline input candidate. No WebSocket, no control side effects. */
type Direction = -1 | 0 | 1;
type Buttons = {
  left: number;
  right: number;
  tracked: boolean;
  ready: boolean;
  grip: boolean;
  claw: boolean;
  stop: boolean;
};

export class RollTriggers {
  private neutralSeen = false;
  private direction: Direction = 0;
  private started = 0;
  private last: number | null = null;
  private active = false;

  reset(): Direction {
    this.neutralSeen = false;
    this.direction = 0;
    this.last = null;
    this.active = false;
    return 0;
  }

  sample(input: Buttons, nowMs: number): Direction {
    const {left, right, tracked, ready, grip, claw, stop} = input;
    if (!tracked || grip || claw || stop || !Number.isFinite(nowMs)
        || ![left,right].every(x => Number.isFinite(x) && x >= 0 && x <= 1)
        || (this.last !== null && (nowMs < this.last || nowMs-this.last >= 100))) {
      return this.reset();
    }
    this.last = nowMs;
    if (left < .2 && right < .2) {
      this.reset();
      this.neutralSeen = true;
      this.last = nowMs;
      return 0;
    }
    if (!this.neutralSeen || (left >= .2 && right >= .2)) return this.reset();
    const dir = left >= .65 ? -1 : right >= .65 ? 1 : 0;
    if (dir === 0) {
      if (this.direction !== 0) return this.reset();
      return 0;
    }
    if (this.direction !== 0 && this.direction !== dir) return this.reset();
    if (!this.active && !ready) return this.reset();
    if (!this.direction) {
      this.direction = dir;
      this.started = nowMs;
    }
    this.active = nowMs-this.started >= 150;
    return this.active ? this.direction : 0;
  }
}
