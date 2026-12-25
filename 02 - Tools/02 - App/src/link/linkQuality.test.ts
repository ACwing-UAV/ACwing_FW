import { beforeEach, describe, expect, it } from "vitest";
import { LinkQuality } from "./linkQuality";

let t = 0, q: LinkQuality;
/** frames every 100 ms */
const good = (ms: number) => { for (const end = t + ms; t < end;) { t += 100; q.frame(); q.read(); } };
const gap = (ms: number) => { t += ms; q.frame(); };
beforeEach(() => { t = 1000; q = new LinkQuality(() => t); });

describe("LinkQuality", () => {
  it("says nothing before the first frame", () => expect(q.read()).toBeNull());

  it("measures 5 s, then stays there", () => {
    good(3000);
    expect(q.read()).toMatchObject({ grade: "good", gapMs: 100, measuredMs: 2900 });
    good(4000);
    expect(q.read()!.measuredMs).toBe(5000);
  });

  it.each([[250, "good"], [260, "weak"], [500, "weak"], [510, "bad"]])("a gap of %i ms is %s", (ms, grade) => {
    good(1000);
    gap(ms);
    expect(q.read()).toMatchObject({ grade, gapMs: ms });
  });

  it("counts the gap that is still open", () => {
    good(1000);
    t += 300;
    expect(q.read()!.grade).toBe("weak");
    t += 300;
    expect(q.read()!.grade).toBe("bad");
  });

  it("leaves a state 2 s after the gap is out of the window, and keeps its number until then", () => {
    good(1000);
    gap(700);
    good(6900);
    expect(q.read()).toMatchObject({ grade: "bad", gapMs: 100, gradeGapMs: 700 });
    good(200);
    expect(q.read()).toMatchObject({ grade: "good", gradeGapMs: 100 });
  });

  it("starts again after a reset", () => {
    good(1000);
    gap(900);
    q.read();
    q.reset();
    expect(q.read()).toBeNull();
    q.frame();
    expect(q.read()).toMatchObject({ grade: "good", measuredMs: 0, gapMs: 0 });
  });
});
