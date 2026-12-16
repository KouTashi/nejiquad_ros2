// Fusion MCP (TypeScript, readOnly: true): occurrence transforms (row-major 4x4, cm) of the 12
// DS3218 and 12 Servo_Horn occurrences. Save the "result" object as <export_dir>/tr.json.
// Only the poses are used; the servo / horn shapes are our own simple models (build_description.py).
import { adsk } from '@adsk/fusion';
const app = adsk.core.Application.get();
const des: any = app.activeProduct;
const occs = des.rootComponent.occurrences;
const tr: any = {};
for (let i = 0; i < occs.count; i++) {
  const oc = occs.item(i);
  if (oc.name.startsWith('DS3218') || oc.name.startsWith('Servo_Horn'))
    tr[oc.name] = oc.transform2.asArray().map((x: number) => Math.round(x * 1e7) / 1e7);
}
adsk.result = JSON.stringify(tr);
