/** The flight seen from above: the circle that the pilot allows, the way planned, the way flown. Metres, the heading at
 *  the start points up. */
import { useT } from "../i18n";
import type { Spot } from "./track";

type At = { fwd: number; right: number };
const line = (l: readonly At[]) => l.map((p) => `${p.right.toFixed(2)},${(-p.fwd).toFixed(2)}`).join(" ");

export function ProgramMap({ radius, path, trail, drone }: { radius: number; path: readonly At[]; trail?: readonly At[]; drone: Spot }) {
  const { t } = useT();
  const E = radius * 1.16, z = Math.max(0.16, radius * 0.1), far = Math.ceil(radius * 4);
  const lines = Array.from({ length: 2 * far + 1 }, (_, i) => i - far);
  const fixed = { vectorEffect: "non-scaling-stroke" as const };
  return (
    <>
    <svg className="prog-map" viewBox={`${-E} ${-E} ${2 * E} ${2 * E}`} role="img" aria-label={t("programs.map", { r: radius })}>
      <path d={lines.map((i) => `M${i} ${-far}V${far}M${-far} ${i}H${far}`).join("")} stroke="var(--line-2)" strokeWidth="1" opacity="0.7" {...fixed} />
      <circle r={radius} fill="var(--accent)" fillOpacity="0.07" stroke="var(--accent)" strokeWidth="2" {...fixed} />
      <polyline points={line(path)} fill="none" stroke="var(--muted)" strokeWidth="2" strokeDasharray="3 6" {...fixed} />
      {trail && <polyline points={line(trail)} fill="none" stroke="var(--chart-2)" strokeWidth="4" strokeLinejoin="round" strokeLinecap="round" {...fixed} />}
      <path d={`M${-E * 0.03} 0h${E * 0.06}M0 ${-E * 0.03}v${E * 0.06}`} stroke="var(--text)" strokeWidth="2" {...fixed} />
      <g transform={`translate(${drone.right} ${-drone.fwd}) rotate(${drone.deg}) scale(${z})`} stroke="var(--text)" strokeWidth="2.5">
        {[[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([x, y]) => (
          <g key={`${x}${y}`}><path d={`M0 0L${x * 0.72} ${y * 0.72}`} {...fixed} /><circle cx={x * 0.72} cy={y * 0.72} r="0.42" fill="var(--surface)" {...fixed} /></g>
        ))}
        <path d="M0 -0.55l0.34 0.8h-0.68z" fill="var(--accent)" stroke="none" />
      </g>
    </svg>
    <span className="prog-radius" aria-hidden="true">{t("programs.radiusOf", { r: radius })}</span>
    </>
  );
}
