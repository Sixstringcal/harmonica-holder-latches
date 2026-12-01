// Tiny TypeScript interop helper for binary STL encoding & browser download
// (needed because Jalvin doesn't currently expose ArrayBuffer/DataView/Uint8Array
// globals or emit `new` for built-in JS constructors like Blob/ArrayBuffer).

export function encodeBinaryStl(triangles: any[], headerText: string): ArrayBuffer {
  const n = triangles.length;
  const buf = new ArrayBuffer(84 + n * 50);
  const view = new DataView(buf);
  const bytes = new Uint8Array(buf);

  for (let i = 0; i < 80 && i < headerText.length; i++) {
    bytes[i] = headerText.charCodeAt(i) & 0x7f;
  }
  view.setUint32(80, n, true);

  let off = 84;
  for (let i = 0; i < n; i++) {
    const [p0, p1, p2, norm] = triangles[i];
    view.setFloat32(off + 0, norm[0], true);
    view.setFloat32(off + 4, norm[1], true);
    view.setFloat32(off + 8, norm[2], true);
    view.setFloat32(off + 12, p0[0], true);
    view.setFloat32(off + 16, p0[1], true);
    view.setFloat32(off + 20, p0[2], true);
    view.setFloat32(off + 24, p1[0], true);
    view.setFloat32(off + 28, p1[1], true);
    view.setFloat32(off + 32, p1[2], true);
    view.setFloat32(off + 36, p2[0], true);
    view.setFloat32(off + 40, p2[1], true);
    view.setFloat32(off + 44, p2[2], true);
    view.setUint16(off + 48, 0, true);
    off += 50;
  }
  return buf;
}

export function downloadBinaryStl(triangles: any[], filename: string): void {
  const buf = encodeBinaryStl(triangles, `Harmonica Latch Studio (Jalvin) - ${filename}`);
  const blob = new Blob([buf], { type: "application/octet-stream" });
  const href = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = href;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(href);
}
