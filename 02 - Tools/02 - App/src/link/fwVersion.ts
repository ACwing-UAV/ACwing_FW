/** fw = major, minor, patch of CAPS. Not known yet: false, as an older firmware. */
export function fwAtLeast(fw: readonly number[] | null | undefined, since: readonly number[]): boolean {
  if (!fw) return false;
  const i = since.findIndex((n, k) => (fw[k] ?? 0) !== n);
  return i < 0 || (fw[i] ?? 0) > since[i];
}
