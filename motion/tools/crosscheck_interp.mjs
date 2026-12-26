/* crosscheck_interp.mjs —— 校验演示侧（demo/js/interp.js）与 Python 参考实现逐点一致。
 * 用法：node tools/crosscheck_interp.mjs
 * 退出码非 0 表示两侧不一致，说明演示不能代表固件行为。 */
import { createRequire } from 'node:module';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
const here = path.dirname(path.dirname(fileURLToPath(import.meta.url)));
const IP = require(path.join(here, 'demo/js/interp.js'));

const data = JSON.parse(fs.readFileSync(path.join(here, 'build/motions_compiled.json'), 'utf8'));
const ref = JSON.parse(fs.readFileSync(path.join(here, 'build/interp_reference.json'), 'utf8'));

let maxErr = 0, worst = '';
for (const m of data.motions) {
  const pts = ref[m.key];
  if (!pts) { console.error(`缺少参考点: ${m.key}`); process.exit(2); }
  for (const [b, y, p] of pts) {
    const s = IP.sampleMotion(m, b);
    const e = Math.max(Math.abs(s.yaw - y), Math.abs(s.pitch - p));
    if (e > maxErr) { maxErr = e; worst = `${m.key} @${b} beat -> js(${s.yaw.toFixed(4)},${s.pitch.toFixed(4)}) py(${y},${p})`; }
  }
}

const n = Object.values(ref).reduce((a, v) => a + v.length, 0);
console.log(`比对 ${Object.keys(ref).length} 条动作 / ${n} 个采样点`);
console.log(`最大偏差 ${maxErr.toExponential(3)}°  ${maxErr > 1e-6 ? 'FAIL\n  ' + worst : 'PASS'}`);
process.exit(maxErr > 1e-6 ? 1 : 0);
