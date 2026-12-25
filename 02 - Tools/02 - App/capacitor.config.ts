import type { CapacitorConfig } from "@capacitor/cli";

// Native shells for iOS and Android. The projects in ios/ and android/ are versioned, because they carry settings of
// ours (permissions, orientation, screen edges). `npx cap sync` copies the web build and this file into them; what it
// writes is ignored by their .gitignore, except the lists of the plugins.
const config: CapacitorConfig = {
  appId: "com.acwing.pilot",
  appName: "ACwing Pilot",
  webDir: "dist",
  backgroundColor: "#0A0B0D",
  plugins: {
    BluetoothLe: {
      displayStrings: {
        scanning: "Searching for ACwing drones…",
        cancel: "Cancel",
        availableDevices: "ACwing drones nearby",
        noDeviceFound: "No ACwing drone found",
      },
    },
  },
};

export default config;
