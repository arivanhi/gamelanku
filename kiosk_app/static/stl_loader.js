/* Compact offline Binary + ASCII STL loader for Three.js (UMD) */
(function (global) {
  "use strict";

  function parseBinarySTL(buffer) {
    const view = new DataView(buffer);
    const faces = view.getUint32(80, true);
    const positions = new Float32Array(faces * 9);
    const normals = new Float32Array(faces * 9);
    let offset = 84;

    for (let f = 0; f < faces; f++) {
      const nx = view.getFloat32(offset, true);
      const ny = view.getFloat32(offset + 4, true);
      const nz = view.getFloat32(offset + 8, true);
      offset += 12;
      const base = f * 9;
      for (let v = 0; v < 3; v++) {
        const vi = base + v * 3;
        positions[vi] = view.getFloat32(offset, true);
        positions[vi + 1] = view.getFloat32(offset + 4, true);
        positions[vi + 2] = view.getFloat32(offset + 8, true);
        normals[vi] = nx;
        normals[vi + 1] = ny;
        normals[vi + 2] = nz;
        offset += 12;
      }
      offset += 2; // attribute byte count
    }

    const geom = new global.THREE.BufferGeometry();
    geom.setAttribute("position", new global.THREE.BufferAttribute(positions, 3));
    geom.setAttribute("normal", new global.THREE.BufferAttribute(normals, 3));
    return geom;
  }

  function parseAsciiSTL(text) {
    const pos = [];
    const norm = [];
    const normalRe = /facet\s+normal\s+([^\s]+)\s+([^\s]+)\s+([^\s]+)/g;
    const vertRe = /vertex\s+([^\s]+)\s+([^\s]+)\s+([^\s]+)/g;
    const blocks = text.split("endfacet");

    for (const block of blocks) {
      normalRe.lastIndex = 0;
      const nm = normalRe.exec(block);
      if (!nm) continue;
      const nx = parseFloat(nm[1]), ny = parseFloat(nm[2]), nz = parseFloat(nm[3]);
      vertRe.lastIndex = 0;
      let vm;
      while ((vm = vertRe.exec(block)) !== null) {
        pos.push(parseFloat(vm[1]), parseFloat(vm[2]), parseFloat(vm[3]));
        norm.push(nx, ny, nz);
      }
    }

    const geom = new global.THREE.BufferGeometry();
    geom.setAttribute("position", new global.THREE.Float32BufferAttribute(pos, 3));
    geom.setAttribute("normal", new global.THREE.Float32BufferAttribute(norm, 3));
    return geom;
  }

  function isBinarySTL(buffer) {
    if (buffer.byteLength < 84) return false;
    const view = new DataView(buffer);
    const faces = view.getUint32(80, true);
    if (84 + faces * 50 === buffer.byteLength) return true;
    const header = new Uint8Array(buffer, 0, Math.min(80, buffer.byteLength));
    let str = "";
    for (let i = 0; i < header.length; i++) str += String.fromCharCode(header[i]);
    return !str.trim().startsWith("solid");
  }

  async function loadSTL(url) {
    const res = await fetch(url);
    if (!res.ok) throw new Error(`STL load failed (${res.status}): ${url}`);
    const buf = await res.arrayBuffer();
    if (isBinarySTL(buf)) return parseBinarySTL(buf);
    const text = new TextDecoder("utf-8").decode(buf);
    return parseAsciiSTL(text);
  }

  global.GamelankuSTLLoader = { loadSTL };
})(window);
