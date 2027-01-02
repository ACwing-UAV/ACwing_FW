/** The camera, until it reads the code of the PC. The pictures stay here: nothing is saved or sent. */
import { useEffect, useRef, useState } from "react";
import { useT } from "../i18n";
import { fromQr, type Invitation } from "./channel";

const LOOK_MS = 200, WIDTH = 640;

export function Scanner({ onFound }: { onFound: (pc: Invitation) => void }) {
  const { t } = useT();
  const video = useRef<HTMLVideoElement>(null);
  const [state, setState] = useState<"asking" | "on" | "none">("asking");
  const [other, setOther] = useState(false);
  const found = useRef(onFound);
  found.current = onFound;

  useEffect(() => {
    let open = true, stream: MediaStream | null = null, timer: ReturnType<typeof setTimeout> | undefined;
    const canvas = document.createElement("canvas"), stop = () => stream?.getTracks().forEach((x) => x.stop());
    void (async () => {
      try {
        const [{ default: read }, s] = await Promise.all([import("jsqr"), navigator.mediaDevices.getUserMedia({ video: { facingMode: "environment", width: { ideal: 1280 } } })]);
        stream = s;
        if (!open) { stop(); return; }
        const v = video.current!;
        v.srcObject = s;
        await v.play();
        setState("on");
        const look = () => {
          if (!open) return;
          if (v.videoWidth) {
            canvas.width = WIDTH;
            canvas.height = Math.round((WIDTH * v.videoHeight) / v.videoWidth);
            const c = canvas.getContext("2d", { willReadFrequently: true })!;
            c.drawImage(v, 0, 0, canvas.width, canvas.height);
            const text = read(c.getImageData(0, 0, canvas.width, canvas.height).data, canvas.width, canvas.height)?.data;
            const pc = text ? fromQr(text) : null;
            if (pc) { found.current(pc); return; }
            if (text) setOther(true);
          }
          timer = setTimeout(look, LOOK_MS);
        };
        look();
      } catch { if (open) setState("none"); }      // refused, or no camera: the address by hand
    })();
    return () => { open = false; clearTimeout(timer); stop(); };
  }, []);

  return (
    <div className="pc-camera">
      <video ref={video} playsInline muted hidden={state !== "on"} />
      {state !== "on" && <p>{t(state === "asking" ? "pc.cameraWait" : "pc.cameraNone")}</p>}
      {other && <p className="over" role="status">{t("pc.otherCode")}</p>}
    </div>
  );
}
