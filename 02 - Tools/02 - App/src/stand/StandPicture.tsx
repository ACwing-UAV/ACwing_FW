/** The drone on the stand, from above: how to mount it for this axis. */
import type { Axis } from "./standTest";

export function StandPicture({ axis, label }: { axis: Axis; label: string }) {
  const post = (y: number) => <rect key={y} x="112" y={y} width="56" height="16" rx="3" fill="var(--line-3)" />;
  return (
    <svg viewBox="0 0 280 250" role="img" aria-label={label} style={{ width: "100%", maxWidth: 300 }}>
      <line x1="140" y1="14" x2="140" y2="236" stroke="var(--accent)" strokeWidth="2" strokeDasharray="7 5" />
      {post(8)}{post(226)}
      <g transform={`rotate(${axis === "roll" ? 0 : 90} 140 125)`}>
        {[[90, 75], [190, 75], [90, 175], [190, 175]].map(([x, y]) => (
          <g key={`${x}${y}`}>
            <line x1="140" y1="125" x2={x} y2={y} stroke="var(--line-3)" strokeWidth="8" strokeLinecap="round" />
            <circle cx={x} cy={y} r="31" fill="none" stroke="var(--muted)" strokeWidth="1.5" />
          </g>
        ))}
        <rect x="120" y="97" width="40" height="56" rx="8" fill="var(--surface-2)" stroke="var(--text-2)" strokeWidth="1.5" />
        <path d="M140 103 l9 13 h-18 z" fill="var(--text)" />
      </g>
    </svg>
  );
}
