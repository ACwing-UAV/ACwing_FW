/** Stroke icons, 24×24, currentColor. Decorative unless a label is given. */
const P: Record<string, string> = {
  back: "M15 6l-6 6 6 6",
  chevron: "M9 6l6 6-6 6",
  down: "M6 9l6 6 6-6",
  close: "M6 6l12 12M18 6L6 18",
  up: "M12 19V5M5 12l7-7 7 7",
  lock: "M6 11h12v9H6zM8.5 11V8a3.5 3.5 0 0 1 7 0v3",
  land: "M12 5v14M5 12l7 7 7-7",
  map: "M9 4L3 6.5V20l6-2.5 6 2.5 6-2.5V4l-6 2.5zM9 4v13.5M15 6.5V20",
  home: "M3 11l9-7 9 7M5 10v10h14V10",
  pause: "M7 5h3v14H7zM14 5h3v14h-3z",
  power: "M12 3v9M6.3 7.3a8 8 0 1 0 11.4 0",
  pulse: "M3 12h4l3-8 4 16 3-8h4",
  // cog with teeth (Feather Icons "settings", MIT): the old hub + 8 spokes read as a sun
  gear: "M12 15a3 3 0 1 0 0-6 3 3 0 0 0 0 6zM19.4 15a1.65 1.65 0 0 0 .33 1.82l.06.06a2 2 0 1 1-2.83 2.83l-.06-.06a1.65 1.65 0 0 0-1.82-.33 1.65 1.65 0 0 0-1 1.51V21a2 2 0 1 1-4 0v-.09A1.65 1.65 0 0 0 9 19.4a1.65 1.65 0 0 0-1.82.33l-.06.06a2 2 0 1 1-2.83-2.83l.06-.06a1.65 1.65 0 0 0 .33-1.82 1.65 1.65 0 0 0-1.51-1H3a2 2 0 1 1 0-4h.09A1.65 1.65 0 0 0 4.6 9a1.65 1.65 0 0 0-.33-1.82l-.06-.06a2 2 0 1 1 2.83-2.83l.06.06a1.65 1.65 0 0 0 1.82.33H9a1.65 1.65 0 0 0 1-1.51V3a2 2 0 1 1 4 0v.09a1.65 1.65 0 0 0 1 1.51 1.65 1.65 0 0 0 1.82-.33l.06-.06a2 2 0 1 1 2.83 2.83l-.06.06a1.65 1.65 0 0 0-.33 1.82V9a1.65 1.65 0 0 0 1.51 1H21a2 2 0 1 1 0 4h-.09a1.65 1.65 0 0 0-1.51 1z",
  globe: "M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18zM3 12h18M12 3a14 14 0 0 1 0 18M12 3a14 14 0 0 0 0 18",
  sticks: "M7 10a4 4 0 1 0 0 8 4 4 0 0 0 0-8zM17 10a4 4 0 1 0 0 8 4 4 0 0 0 0-8z",
  shield: "M12 3l8 3v6c0 5-3.5 8-8 9-4.5-1-8-4-8-9V6z",
  target: "M12 4a8 8 0 1 0 0 16 8 8 0 0 0 0-16zM12 4v3M12 17v3M4 12h3M17 12h3M12 10a2 2 0 1 0 0 4 2 2 0 0 0 0-4z",
  bt: "M7 7l10 10-5 5V2l5 5L7 17",
  bell: "M6 16v-5a6 6 0 0 1 12 0v5l2 2H4zM10 20a2 2 0 0 0 4 0",
  chip: "M5 5h14v14H5zM9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3",
  check: "M12 2a10 10 0 1 0 0 20 10 10 0 0 0 0-20zM7 12l3 3 7-7",
  arrowR: "M9 6l6 6-6 6",
  arrowL: "M15 6l-6 6 6 6",
  sim: "M4 5h16v11H4zM8 20h8M12 16v4",
  laptop: "M5 5h14v10H5zM2 19h20M9 19l1-2h4l1 2",
  usb: "M12 2v14M8 6l4-4 4 4M7 12h10v4a5 5 0 0 1-10 0z",
  wifi: "M2 8.8a15 15 0 0 1 20 0M5 12.6a10 10 0 0 1 14 0M8.5 16.4a5 5 0 0 1 7 0M12 20h.01",
  download: "M12 3v12M6 11l6 6 6-6M4 21h16",
  rec: "M12 7a5 5 0 1 0 0 10 5 5 0 0 0 0-10z",
  trash: "M4 7h16M10 11v6M14 11v6M6 7l1 13h10l1-13M9 7V4h6v3",
  share: "M12 3v12M7 8l5-5 5 5M5 13v7h14v-7",
  undo: "M9 7L4 12l5 5M4 12h10a6 6 0 0 1 6 6",
  redo: "M15 7l5 5-5 5M20 12H10a6 6 0 0 0-6 6",
  blocks: "M4 4h7v5H4zM4 9h12v5H4zM4 14h9v6H4z",
  log: "M6 3h9l4 4v14H6zM14 3v5h5M9 13h7M9 17h7",
};

export function Icon({ name, size = 20, label, stroke = 1.8 }: { name: keyof typeof P | string; size?: number; label?: string; stroke?: number }) {
  return (
    <svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth={stroke} strokeLinecap="round" strokeLinejoin="round"
      role={label ? "img" : undefined} aria-label={label} aria-hidden={label ? undefined : true}>
      <path d={P[name] ?? ""} />
    </svg>
  );
}

export function Mark({ className = "brand-mark", alt = "ACwing" }: { className?: string; alt?: string }) {
  return (
    <>
      <img className={`${className} on-dark`} src="./icons/mark_white.png" alt={alt} />
      <img className={`${className} on-day`} src="./icons/mark_black.png" alt={alt} />
    </>
  );
}

export function Logo({ className = "brand-logo" }: { className?: string }) {
  return (
    <>
      <img className={`${className} on-dark`} src="./icons/logo_white.png" alt="ACwing" />
      <img className={`${className} on-day`} src="./icons/logo_black.png" alt="ACwing" />
    </>
  );
}
