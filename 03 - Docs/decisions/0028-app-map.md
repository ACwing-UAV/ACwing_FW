# 0028. Map in the app

- **Status:** Accepted; tested with the simulated drone in a desktop browser, not on a phone and not in flight
- **Date:** 2026-12-27
- **Extends:** [ADR 0014](0014-gnss-input.md) (MapLibre, OpenFreeMap), [ADR 0027](0027-return-to-home.md)

## Context

Since firmware 0.49 the drone holds a position, a home and a largest distance. The pilot saw them only as numbers. Three facts
decide how a map can be made:

- the app sends RC only while the page draws (200 ms at most, `link/rcGate.ts`), and a map library is 1 MB of code and builds WebGL
  programs at the start;
- there is often no network where one flies;
- the fingers are on the sticks.

## Decision

1. **The map of the cockpit is built on the ground or not at all.** As soon as the drone has a position, on any page, because outdoors
   it is armed from the connect page. In flight the map is only shown and hidden; hidden, it does no work. An app opened with the
   drone in the air has no map until the disarm. The map page follows the same rule.
2. **It takes the place of the horizon**, with a button; the cockpit opens with the horizon. The sticks, the orders and KILL do not
   move. No gestures: north up, the drone in the middle of the free space, the zoom chosen so that home stays in view.
3. **What it shows:** drone and heading, track of the flight, home, the circle of `gfMaxDist` (only with a drone that keeps it). They
   need no network: without tiles they are drawn on a plain ground, with the scale. An old position is grey.
4. **Home is calculated.** No message has its coordinates: FLIGHT gives distance (whole metres) and direction, NAV the position, and
   the two are not of the same instant. The app holds the sample taken at the lowest speed. Enough for a drawing; the drone flies
   home with its own numbers.
5. **Areas are saved as single tiles**, zoom 10 to 14, in IndexedDB, with 500 m around the view. **PMTiles is not used**, unlike ADR
   0014 planned: a flight area is 10 to 80 tiles, 2.4 MB for a small one in a city, and one file with an extract would need a server of
   ours to cut it. All or nothing: an area in the list is complete.
6. **The source is behind `MapProvider`** (`map/provider.ts`): address and credits. Another one must use the OpenMapTiles schema.
7. **A style of our own**, two themes, no sprites and no glyph files: the names use the font of the app. Only tiles come from the network.

## Consequences

- OpenFreeMap sees which tiles are asked, so roughly where the pilot flies, already at the connection. Settings › General › "Map in the
  cockpit" switches that off; a saved area asks nothing. Position and track stay on the device.
- OpenFreeMap is free and gives no guarantee. If it stops, the saved areas still work.
- The last position of a real drone is kept on the device and shown on the map page: it helps to find a drone that was lost.
- The app grows by 1.6 MB, loaded only with a GPS drone or on the map page.
- To be checked on real phones ([#198](https://github.com/ACwing-UAV/ACwing_FW/issues/198)): pauses of the page, heat and battery.

## Not done

Satellite pictures (no free source allows saving them), position of the phone, missions, no-fly zones. **The map does not say where
flying is allowed.**
