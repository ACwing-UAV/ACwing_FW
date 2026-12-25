/**
 * Quality of the link to the drone (HANDOVER_INDOOR.md, A8): the longest gap between two FLIGHT frames (10 Hz) in the
 * last 5 s, the running one included. RSSI is not used: it says nothing about interference.
 *
 *  good ≤ 0.25 s < weak ≤ 0.5 s < bad. A worse state is entered at once and left after LEAVE_MS below its limit.
 *
 * Pure module: the frames and the clock come from outside (linkMonitor.ts).
 */
export const WINDOW_MS = 5000;
export const WEAK_MS = 250;
export const BAD_MS = 500;
export const LEAVE_MS = 2000;

export type LinkGrade = "good" | "weak" | "bad";
export interface LinkReading {
  grade: LinkGrade;
  /** longest gap of the window */
  gapMs: number;
  /** the gap that explains the grade: a grade kept for LEAVE_MS keeps its number too */
  gradeGapMs: number;
  /** how much of the window has been measured, up to WINDOW_MS */
  measuredMs: number;
  /** the gaps, oldest first: when each one ended, ms before now, and how long it was */
  gaps: { ago: number; ms: number }[];
}

const RANK: LinkGrade[] = ["good", "weak", "bad"];
const gradeOf = (gap: number): LinkGrade => (gap > BAD_MS ? "bad" : gap > WEAK_MS ? "weak" : "good");

export class LinkQuality {
  private firstAt: number | null = null;
  private lastAt = 0;
  private gaps: { at: number; ms: number }[] = [];
  private grade: LinkGrade = "good";
  private gradeGapMs = 0;
  private belowSince: number | null = null;

  constructor(private now: () => number = () => Date.now()) {}

  reset() {
    this.firstAt = null;
    this.gaps = [];
    this.grade = "good";
    this.belowSince = null;
  }

  frame() {
    const t = this.now();
    if (this.firstAt === null) this.firstAt = t;
    else this.gaps.push({ at: t, ms: Math.max(0, t - this.lastAt) });
    this.lastAt = t;
    this.gaps = this.gaps.filter((g) => t - g.at < WINDOW_MS);
  }

  /** null: no frame yet */
  read(): LinkReading | null {
    if (this.firstAt === null) return null;
    const t = this.now();
    const gaps = this.gaps.filter((g) => t - g.at < WINDOW_MS);
    const gapMs = Math.max(t - this.lastAt, ...gaps.map((g) => g.ms));
    this.settle(gapMs, t);
    return {
      grade: this.grade, gapMs, gradeGapMs: this.gradeGapMs, measuredMs: Math.min(WINDOW_MS, t - this.firstAt),
      gaps: gaps.map((g) => ({ ago: t - g.at, ms: g.ms })),
    };
  }

  private settle(gapMs: number, t: number) {
    const next = gradeOf(gapMs);
    if (RANK.indexOf(next) < RANK.indexOf(this.grade)) {
      this.belowSince ??= t;
      if (t - this.belowSince < LEAVE_MS) return;
    }
    this.grade = next;
    this.gradeGapMs = gapMs;
    this.belowSince = null;
  }
}
