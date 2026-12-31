/** Opens the session over the cable. The port opens once only: the Flight logs screen gives it back first, and then
 *  reads the logs through this session (log/session.ts). */
import { logsSession } from "../log/session";
import { SimUsbTransport } from "../sim/simUsbTransport";
import { drone } from "./drone";
import { GroundTransport } from "./groundLink";
import { grantedFcPort, pickFcPort } from "./serialTransport";

/** throws LinkError if the port is not chosen or does not open */
export async function connectUsb(sim = false) {
  await logsSession.disconnectUsb();
  if (drone.getSnapshot().transport === "usb") await drone.disconnect();
  const port = sim ? new SimUsbTransport() : (await grantedFcPort()) ?? (await pickFcPort());
  await drone.connect(new GroundTransport(port));
}
