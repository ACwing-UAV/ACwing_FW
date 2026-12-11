/**
 * Vertical value tape (altitude, climb rate): a scale that scrolls past a fixed read-out window, as on an aircraft
 * display (design canvas "ACwing Pilot – visual directions", day and night themes). The scale logic is a pure function
 * (tapeTicks, tested); the drawing only uses the theme tokens.
 */
import { fmt } from "./format";

export interface TapeTick {
  value: number;
  /** px from the centre of the tape, positive downwards (higher values are drawn above) */
  y: number;
  /** a labelled (major) tick */
  major: boolean;
}

/**
 * Ticks of a tape centred on `value`: one every `step`, a labelled one every `majorEvery` steps, within ±`halfPx` of
 * the centre at `pxPerUnit`. Values below `min` (e.g. 0 m for a height above the ground) are left out.
 */
export function tapeTicks(value: number, step: number, majorEvery: number, pxPerUnit: number, halfPx: number, min = -Infinity): TapeTick[] {
  if (!(step > 0) || !(pxPerUnit > 0) || !Number.isFinite(value)) return [];
  const span = halfPx / pxPerUnit;
  const first = Math.ceil((value - span) / step);
  const last = Math.floor((value + span) / step);
  const out: TapeTick[] = [];
  for (let i = first; i <= last; i++) {
    const v = round(i * step);
    if (v < min) continue;
    out.push({ value: v, y: (value - v) * pxPerUnit, major: i % majorEvery === 0 });
  }
  return out;
}

const round = (v: number) => Math.round(v * 1e6) / 1e6;

export function ValueTape({ value, step, majorEvery, pxPerUnit, label, unit, signed, min, height = 280, width = 96 }: {
  value: number | null;
  step: number;
  majorEvery: number;
  pxPerUnit: number;
  label: string;
  unit: string;
  signed?: boolean;
  min?: number;
  height?: number;
  width?: number;
}) {
  const h2 = height / 2 - 28;            // the scale stops short of the label at the bottom
  const v = value ?? 0;
  const ticks = value === null ? [] : tapeTicks(v, step, majorEvery, pxPerUnit, h2, min);
  const cy = height / 2 - 10;
  const text = value === null ? "–" : signed ? fmt.signed(v) : v.toFixed(1);
  const txt = (n: number) => (signed && n > 0 ? `+${trim(n)}` : trim(n));
  return (
    <div className="vtape" role="img" aria-label={`${label}: ${text} ${unit}`} style={{ width, height }}>
      <svg width={width} height={height} viewBox={`0 0 ${width} ${height}`} aria-hidden="true">
        {ticks.map((k) => (
          <g key={k.value} transform={`translate(0 ${cy + k.y})`}>
            <line x1={width - (k.major ? 16 : 9)} x2={width - 2} y1={0} y2={0} stroke="var(--line-3)" strokeWidth={k.major ? 1.5 : 1} />
            {k.major && Math.abs(k.y) > 20 && (
              <text x={width - 22} y={4} textAnchor="end" fontSize="14" fill="var(--muted)" style={{ fontFamily: "var(--display)" }}>{txt(k.value)}</text>
            )}
          </g>
        ))}
      </svg>
      <span className="vtape-now num" style={{ top: cy - 20 }}>{text}</span>
      <span className="vtape-label">{label} <span className="muted">{unit}</span></span>
    </div>
  );
}

const trim = (n: number) => String(Math.round(n * 100) / 100);
