/** Two short tones, for a warning that must be heard without the voice. The volume is that of the alerts. */
import { appSettings } from "../settings/appSettings";

let ctx: AudioContext | null = null;

export function beep() {
  const gain = Math.max(0, Math.min(1, appSettings.get().volume / 100));
  if (!gain || typeof AudioContext === "undefined") return;
  try {
    ctx ??= new AudioContext();
    void ctx.resume();
    for (const at of [0, 0.22]) {
      const osc = ctx.createOscillator(), vol = ctx.createGain();
      osc.type = "square";
      osc.frequency.value = 880;
      vol.gain.value = gain * 0.3;
      osc.connect(vol).connect(ctx.destination);
      osc.start(ctx.currentTime + at);
      osc.stop(ctx.currentTime + at + 0.14);
    }
  } catch {
    /* no sound in this web view: the vibration and the screen say it too */
  }
}
