/** The one PC of the app. */
import { drone } from "../link/drone";
import { PcLink } from "./pcLink";
import { openSocket } from "./socket";

export const pcLink = new PcLink(drone, openSocket);
