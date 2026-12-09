// Exports the board designs in perfboard.html (dot board + stripboard) to board_<kind>.json so the
// robot CAD (chassis/layouts.py) builds the exact same board: one source of truth.
// Run: node tools/circuit/export_board.js
const fs = require('fs'), path = require('path');
const html = fs.readFileSync(path.join(__dirname, 'perfboard.html'), 'utf8');
const js = html.slice(html.indexOf('<script>') + 8, html.lastIndexOf('</script>'));
const data = js.slice(0, js.indexOf('// ================================ DRAWING'));
const out = new Function(data + `
  const res = {};
  for (const kind of ['dot', 'strip']) {
    build(kind);
    if (CHK.shorts.length || CHK.opens.length || CHK.unused.length) throw new Error(kind + ' fails its check: ' + JSON.stringify(CHK));
    const sockets = [];
    for (let n = 1; n <= 44; n++) for (const j of ['J2', 'J3'])
      sockets.push({ref: j, pin: n, hole: sockHole(j, n), mcu: (j === 'J2' ? J2P : J3P)[n - 1], net: (j === 'J2' ? J2N : J3N)[n] || null});
    res[kind] = {
      board: {w_mm: BW, h_mm: BH, cols: COLS, rows: ROWS, pitch: P, x0_mm: MX, y0_mm: MY,
              rows_from_bottom: kind === 'dot' && ROWS_FROM_BOTTOM,
              hole: kind === 'dot' && ROWS_FROM_BOTTOM
                ? '<col letter><row> as printed on our board: rows count from the BOTTOM - A30 top-left, A1 bottom-left on the component side'
                : '<col letter><row>, A1 top-left on the component side, rows go down'},
      sockets, headers: HDRS.map(h => ({ref: h.ref, name: h.name, note: h.note, female: !!h.female, module: h.module || null, pins: h.pins.map(([hole, label, net]) => ({hole, label, net}))})),
      links: LINKS.map(L => L.k === 'bus' || L.k === 'bridge' ? {kind: L.k, holes: [L.a, L.b], net: L.net, why: L.why} : {kind: L.k, holes: L.path, net: L.net, why: L.why}),
      cuts: CUTS ? {drill: CUTS.drill, gap: CUTS.gap} : null,
      check: {shorts: CHK.shorts.length, opens: CHK.opens.length, nets: CHK.nets},
    };
  }
  return res;
}`)();   // the page script is one { block }
for (const [k, v] of Object.entries(out)) {
  fs.writeFileSync(path.join(__dirname, `board_${k}.json`), JSON.stringify(v, null, 1));
  console.log(`board_${k}.json: ${v.headers.length} headers, ${v.links.length} links, check ${JSON.stringify(v.check)}`);
}
