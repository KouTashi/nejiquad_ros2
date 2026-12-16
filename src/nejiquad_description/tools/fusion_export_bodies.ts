// Fusion MCP (TypeScript, readOnly: true) on Quadruped_v1_assembly_C2.
// Exports volume, centre of mass, inertia and the display mesh (world coordinates) of every
// visible body of the occurrences in NAMES. Save the tool result as <export_dir>/<GROUP>.json:
//   FL.json   NAMES = Tibia_FL_h12:1, Femur_FL_h12:1, HipStage_FL_h12_ext20:1, Roll_Holder_FL:1
//   RL.json   the same for RL
//   BODY.json NAMES = Body_Shell_C2:1 with SKIP = ['Body_Platform'] (keeps one result < 1 MiB)
//   PLAT.json NAMES = Body_Shell_C2:1 with ONLY = ['Body_Platform']
// Mesh vertices: int16, 0.01 cm units; indices uint16; both base64.
import { adsk } from '@adsk/fusion';
const app = adsk.core.Application.get();
const des: any = app.activeProduct;
const root = des.rootComponent;
const NAMES: string[] = ['Tibia_FL_h12:1', 'Femur_FL_h12:1', 'HipStage_FL_h12_ext20:1', 'Roll_Holder_FL:1'];
const SKIP: string[] = [];
const ONLY: string[] = [];
const out: any = {};
function b64(u8: Uint8Array) {
  let s = '';
  for (let i = 0; i < u8.length; i += 8192) s += String.fromCharCode.apply(null, Array.from(u8.subarray(i, i + 8192)));
  return btoa(s);
}
const occs = root.occurrences;
for (let i = 0; i < occs.count; i++) {
  const oc = occs.item(i);
  if (!NAMES.includes(oc.name)) continue;
  const bodies = oc.bRepBodies;
  for (let k = 0; k < bodies.count; k++) {
    const b = bodies.item(k);
    if (!b.isVisible || SKIP.includes(b.name) || (ONLY.length > 0 && !ONLY.includes(b.name))) continue;
    const p = b.physicalProperties; const c = p.centerOfMass; const bb = b.boundingBox;
    // xyz: [ok, xx, yy, zz, xy, yz, xz] about the world origin, kg cm^2 (Fusion material)
    const r: any = { vol: p.volume, mass: p.mass, com: [c.x, c.y, c.z],
      xyz: p.getXYZMomentsOfInertia(), pr: p.getPrincipalMomentsOfInertia(),
      bb: [bb.minPoint.x, bb.minPoint.y, bb.minPoint.z, bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z] };
    const m = b.meshManager.displayMeshes.bestMesh; const cc = m.nodeCoordinatesAsDouble;
    const v = new Int16Array(cc.length); for (let q = 0; q < cc.length; q++) v[q] = Math.round(cc[q] * 100);
    r.v = b64(new Uint8Array(v.buffer)); r.nv = m.nodeCount; r.nt = m.triangleCount;
    const idx = m.nodeIndices;
    if (idx && idx.length > 0) { const ii = new Uint16Array(idx.length); for (let q = 0; q < idx.length; q++) ii[q] = idx[q]; r.i = b64(new Uint8Array(ii.buffer)); }
    out[oc.name + '/' + b.name] = r;
  }
}
adsk.result = JSON.stringify(out);
