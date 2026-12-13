// Batch evaluation: node tools/evaluate.mjs <shapes> <seeds> <seconds> [optionsJSON]
// e.g. node tools/evaluate.mjs bidang,silinder,torus,mobius,klein 10,11,12 300
const B=new URL('../js/', import.meta.url).href;
const { Sim, DT } = await import(B+'sim.js');
const shapes = (process.argv[2]||'bidang,silinder,torus,mobius,klein').split(','), seeds=(process.argv[3]||'1,2,3').split(',').map(Number), T=+(process.argv[4]||300);
const opt = JSON.parse(process.argv[5]||'{}');
const rows=[];
for (const shape of shapes) for (const seed of seeds) {
  const sim = new Sim({shape, seed, ...opt});
  let firstOk=null, wrongSure=0, lastWrong=null;
  for (let k=0;k<30*T;k++){ sim.step(DT);
    if (k%60===0 || (sim.status==='peta lengkap')) { sim.detect();
      if (sim.sure && sim.guess.shape===shape && firstOk===null) firstOk=sim.t;
      if (sim.sure && sim.guess.shape!==shape) { wrongSure++; lastWrong=sim.guess.shape; }
    }
    if (sim.status==='peta lengkap' && sim.t>10) break;
  }
  const r={shape, seed, final: sim.guess.shape, firstOk: firstOk&&+firstOk.toFixed(0), wrongSure, lastWrong, t:+sim.t.toFixed(0), err:+sim.history.at(-1).slam.toFixed(1), odom:+sim.history.at(-1).odom.toFixed(1)};
  rows.push(r); console.log(JSON.stringify(r));
}
const ok = rows.filter(r=>r.final===r.shape).length;
console.log('final correct', ok, '/', rows.length, 'wrong-sure runs', rows.filter(r=>r.wrongSure).length);
