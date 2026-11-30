// pizy-panzer controller — battle.training Season 2 "Drafted" (rules s2.0.0)
// Original controller by Dizy (Muse Spark) for Pizy.
// Ideas: BFS distance fields per objective for river-safe navigation, squad-wide
// focus fire, exact shell-flight target leading, range-band orbiting (the house
// brawler under-leads its shots), artillery fired only at clusters or slow
// targets, missile locks fed by the drone spotter, objective-first play and a
// conservative endgame once the score lock approaches.

const FP = 65536;
const FULL = 4096;
const DRAFT = ["mbt", "mbt", "scout", "scout"];

let rules, map, side, MW, MH;
let passG = null;              // Uint8 ground passability per tile
let fields = [];               // BFS tile-distance field per objective index
let fieldSpawn = null, fieldCentre = null;
let objPts = [];               // objective centres [x,y] in FP
let spawnPt = null, enemySpawnPt = null, centrePt = null;
const mem = new Map();         // enemy id -> {x,y,kind,tick,hpFrac}
const orbitDir = new Map();    // unit id -> +1 / -1
const orbitFlip = new Map();   // unit id -> tick of next flip
const backoff = new Map();     // unit id -> {until, steer}
let lastSay = -1000;

function angTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1);
}
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function distF(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay) / FP; } // tiles (float)
function clampI(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function tileOf(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function passAt(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MW || ty >= MH) return false;
  return passG[ty * MW + tx] === 1;
}
function passFP(x, y) { const [tx, ty] = tileOf(x, y); return passAt(tx, ty); }

function bfsField(gx, gy) {
  // distance (in tiles) from every passable tile to the goal tile; -1 = unreachable
  const f = new Int32Array(MW * MH).fill(-1);
  let [tx, ty] = tileOf(gx, gy);
  if (!passAt(tx, ty)) {
    // find nearest passable tile to the goal
    let found = false;
    for (let r = 1; r < 8 && !found; r++)
      for (let dy = -r; dy <= r && !found; dy++)
        for (let dx = -r; dx <= r; dx++)
          if (passAt(tx + dx, ty + dy)) { tx += dx; ty += dy; found = true; break; }
    if (!found) return f;
  }
  const q = [ty * MW + tx];
  f[ty * MW + tx] = 0;
  for (let head = 0; head < q.length; head++) {
    const cur = q[head], cx = cur % MW, cy = (cur / MW) | 0, d = f[cur] + 1;
    if (cx > 0 && f[cur - 1] < 0 && passG[cur - 1]) { f[cur - 1] = d; q.push(cur - 1); }
    if (cx < MW - 1 && f[cur + 1] < 0 && passG[cur + 1]) { f[cur + 1] = d; q.push(cur + 1); }
    if (cy > 0 && f[cur - MW] < 0 && passG[cur - MW]) { f[cur - MW] = d; q.push(cur - MW); }
    if (cy < MH - 1 && f[cur + MW] < 0 && passG[cur + MW]) { f[cur + MW] = d; q.push(cur + MW); }
  }
  return f;
}
// Coarse line-of-fire check for direct shells: samples the heightmap along the
// shot; blocked by rock/ruin tiles or ground rising above the shell's path.
function losClear(x1, y1, x2, y2, eye) {
  const dTiles = Math.hypot(x2 - x1, y2 - y1) / FP;
  const steps = Math.max(2, Math.ceil(dTiles * 2));
  const [tx1, ty1] = tileOf(x1, y1), [tx2, ty2] = tileOf(x2, y2);
  const h1 = (map.heights[ty1 * MW + tx1] || 0) + eye;
  const h2 = (map.heights[ty2 * MW + tx2] || 0) + 3;
  for (let s = 1; s < steps; s++) {
    const t = s / steps;
    if (t < 0.08 || t > 0.94) continue;
    const x = x1 + (x2 - x1) * t, y = y1 + (y2 - y1) * t;
    const [tx, ty] = tileOf(x, y);
    if (tx < 0 || ty < 0 || tx >= MW || ty >= MH) return false;
    const terr = map.terrain[ty * MW + tx];
    if (terr === 4 || terr === 6) return false;
    const shellH = h1 + (h2 - h1) * t;
    if ((map.heights[ty * MW + tx] || 0) > shellH + 2) return false;
  }
  return true;
}

function fieldVal(f, x, y) {
  const [tx, ty] = tileOf(x, y);
  if (tx < 0 || ty < 0 || tx >= MW || ty >= MH) return 1e9;
  const v = f[ty * MW + tx];
  return v < 0 ? 1e9 : v;
}

// Desired heading to travel from (u) towards (gx,gy). Uses the BFS field when
// the goal is far (routes around water/rock/ruins), direct steering with an
// obstacle fan when close.
function navHeading(u, gx, gy, field, flying) {
  const dGoal = distF(u.x, u.y, gx, gy);
  if (flying || dGoal < 2.2) return angTo(u.x, u.y, gx, gy);
  if (field) {
    const fv = fieldVal(field, u.x, u.y);
    if (fv > 2 && fv < 1e8) {
      let bestA = u.heading, bestScore = Infinity;
      for (let k = 0; k < 16; k++) {
        const a = (k * 256) & (FULL - 1);
        const rad = (a / FULL) * 2 * Math.PI;
        const px = u.x + Math.cos(rad) * FP * 2.4, py = u.y + Math.sin(rad) * FP * 2.4;
        if (!passFP(px, py)) continue;
        const s = fieldVal(field, px, py) * 4096 + Math.abs(angDiff(u.heading, a)) * 2;
        if (s < bestScore) { bestScore = s; bestA = a; }
      }
      return bestA;
    }
  }
  // direct with obstacle fan
  const want = angTo(u.x, u.y, gx, gy);
  const offs = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1536, -1536];
  for (const off of offs) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * 2 * Math.PI;
    if (passFP(u.x + Math.cos(rad) * FP * 1.7, u.y + Math.sin(rad) * FP * 1.7)) return a;
  }
  return want;
}

function drive(order, u, spec, gx, gy, field, speedFrac, stopDist) {
  const d = distF(u.x, u.y, gx, gy);
  if (stopDist !== undefined && d <= stopDist) { order.throttle = 0; return; }
  const flying = !!spec.air;
  const want = navHeading(u, gx, gy, field, flying);
  const diff = angDiff(u.heading, want);
  order.steer = clampI(Math.round((diff / spec.turnRate) * FP), -FP, FP);
  let th = speedFrac;
  const ad = Math.abs(diff);
  if (ad > 900) th *= 0.25; else if (ad > 512) th *= 0.55;
  order.throttle = Math.round(th * FP);
  // backoff if physically stuck
  const b = backoff.get(u.id);
  if (b && u._tick < b.until) { order.throttle = -Math.round(0.7 * FP); order.steer = b.steer; }
}

function predictAim(c, shooter, shellSpeed) {
  // exact flight-time lead, one refinement pass
  let d = Math.hypot(c.x - shooter.x, c.y - shooter.y);
  let flight = d / Math.max(1, shellSpeed);
  const rad = (c.heading / FULL) * 2 * Math.PI;
  const vx = c.speed * Math.cos(rad), vy = c.speed * Math.sin(rad);
  let ax = c.x + vx * flight, ay = c.y + vy * flight;
  d = Math.hypot(ax - shooter.x, ay - shooter.y);
  flight = d / Math.max(1, shellSpeed);
  ax = c.x + vx * flight; ay = c.y + vy * flight;
  return [Math.round(ax), Math.round(ay)];
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const cost = DRAFT.reduce((s, k) => s + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side; MW = map.width; MH = map.height;
    passG = new Uint8Array(MW * MH);
    for (let i = 0; i < MW * MH; i++) passG[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
    objPts = (h.objectives || []).map(o => [o.x, o.y]);
    fields = objPts.map(p => bfsField(p[0], p[1]));
    const sp = map.spawns[side], es = map.spawns[1 - side];
    spawnPt = [Math.floor(sp[0]) * FP + FP / 2, Math.floor(sp[1]) * FP + FP / 2];
    enemySpawnPt = [Math.floor(es[0]) * FP + FP / 2, Math.floor(es[1]) * FP + FP / 2];
    centrePt = [Math.floor(MW / 2) * FP + FP / 2, Math.floor(MH / 2) * FP + FP / 2];
    fieldSpawn = bfsField(spawnPt[0], spawnPt[1]);
    fieldCentre = bfsField(centrePt[0], centrePt[1]);
    mem.clear(); orbitDir.clear(); orbitFlip.clear(); backoff.clear();
  },

  tick(o) {
    const tick = o.tick;
    // --- contact memory -------------------------------------------------
    for (const c of o.contacts) mem.set(c.id, { x: c.x, y: c.y, kind: c.kind, tick, hpFrac: c.hpFrac });
    for (const [id, m] of mem) if (tick - m.tick > 300) mem.delete(id);
    const alive = o.units.filter(u => u.alive);
    const myGuns = alive.filter(u => rules.units[u.kind].gun.mode === "direct" || rules.units[u.kind].gun.mode === "indirect");

    // --- squad focus target ---------------------------------------------
    const kindBias = { missile: 0, artillery: 6000, mbt: 12000, apc: 15000, scout: 20000, drone: 26000, engineer: 16000 };
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      let nd = Infinity;
      for (const g of myGuns) nd = Math.min(nd, distF(g.x, g.y, c.x, c.y));
      const s = c.hpFrac + (kindBias[c.kind] ?? 12000) + nd * 900;
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    const focusMem = focus ? null : (() => { // freshest remembered enemy
      let best = null;
      for (const m of mem.values()) if (!best || m.tick > best.tick) best = m;
      return best && tick - best.tick <= 200 ? best : null;
    })();

    // --- objective assignment -------------------------------------------
    const objs = o.objectives || [];
    const heavyIdx = objs.length ? objs.reduce((bi, ob, i) => (ob.weight > objs[bi].weight ? i : bi), 0) : -1;
    const scoreDiff = o.score[side] - o.score[1 - side];
    const locked = tick >= (rules.hill.lockAfter ?? 1200);
    const defendMode = locked && scoreDiff > 0;

    function assignedObjective(u) {
      if (!objs.length) return { pt: centrePt, field: fieldCentre, idx: -1 };
      // candidates: objectives we do not hold (or all, in defend mode: held ones)
      let pool = objs.map((ob, i) => ({ ob, i })).filter(({ ob }) => defendMode ? ob.owner === side : ob.owner !== side);
      if (!pool.length) pool = objs.map((ob, i) => ({ ob, i }));
      // don't walk an MBT alone into a point the enemy already defends in force
      if ((u.kind === "mbt" || u.kind === "apc") && pool.length > 1) {
        const guards = ({ i }) => o.contacts.filter(c => distF(c.x, c.y, objPts[i][0], objPts[i][1]) < 9).length;
        const open = pool.filter(p => guards(p) < 2);
        if (open.length) pool = open;
      }
      // APC and first MBT take the heaviest; scouts take the lightest unheld; others heavy
      let pick;
      if (u.kind === "apc") pick = pool.reduce((a, b) => (b.ob.weight > a.ob.weight ? b : a));
      else if (u.kind === "scout") pick = pool.reduce((a, b) => (b.ob.weight < a.ob.weight ? b : a));
      else pick = pool.reduce((a, b) => (b.ob.weight > a.ob.weight ? b : a));
      return { pt: objPts[pick.i], field: fields[pick.i], idx: pick.i };
    }

    const orders = [];
    for (const u of alive) {
      const spec = rules.units[u.kind];
      u._tick = tick;
      const order = { id: u.id };
      orders.push(order);

      // stuck detection → backoff
      if (u.blocked && o.canMove) {
        const prev = backoff.get(u.id);
        if (!prev || tick >= prev.until + 8) backoff.set(u.id, { until: tick + 12, steer: (u.id + (tick >> 4)) % 2 ? FP : -FP });
      }

      // nearest visible enemy + nearest gun threat
      let near = null, nearD = Infinity;
      for (const c of o.contacts) { const d = distF(u.x, u.y, c.x, c.y); if (d < nearD) { nearD = d; near = c; } }
      const myFocus = (focus && distF(u.x, u.y, focus.x, focus.y) <= (spec.gun.maxRange / FP) * 1.25) ? focus : null;
      const fireTarget = myFocus || (near && nearD <= (spec.gun.maxRange / FP) * 1.05 ? near : null);
      // behind on points late: capping beats duelling at range
      const raceMode = tick > 2400 && scoreDiff < 0;
      const combatMove = fireTarget && !(raceMode && distF(u.x, u.y, fireTarget.x, fireTarget.y) > 18);

      // --- artillery dodge ---------------------------------------------
      let dodgePt = null;
      if (!spec.air) for (const inc of o.incoming || []) {
        if (inc.ticks < 55 && distF(u.x, u.y, inc.x, inc.y) < 4.2) {
          const a = Math.atan2(u.y - inc.y, u.x - inc.x);
          dodgePt = [Math.round(u.x + Math.cos(a) * FP * 6), Math.round(u.y + Math.sin(a) * FP * 6)];
          break;
        }
      }

      // --- movement ------------------------------------------------------
      let moved = false;
      const asg = assignedObjective(u);
      if (!o.canMove) { /* startup: guns may slew, hulls may not move */ }
      else
      if (dodgePt) { drive(order, u, spec, dodgePt[0], dodgePt[1], null, 1); moved = true; }
      else if (u.kind === "drone") {
        // spotter: hold a watch point between the heavy objective and the enemy,
        // keeping well away from anything that can shoot it
        const anchor = heavyIdx >= 0 ? objPts[heavyIdx] : centrePt;
        let gx = (anchor[0] * 2 + enemySpawnPt[0]) / 3, gy = (anchor[1] * 2 + enemySpawnPt[1]) / 3;
        let hover = false;
        if (near) {
          const safe = near.kind === "scout" ? 21 : 27;
          if (nearD < safe) { const a = Math.atan2(u.y - near.y, u.x - near.x); gx = u.x + Math.cos(a) * FP * 8; gy = u.y + Math.sin(a) * FP * 8; }
          else if (nearD > 36) { gx = near.x; gy = near.y; }
          else hover = true;
        }
        if (hover) order.throttle = 0;
        else drive(order, u, spec, Math.round(gx), Math.round(gy), null, 1);
        moved = true;
      }
      else if (u.kind === "artillery" || u.kind === "missile") {
        const needsAmmo = u.ammo === 0;
        if (needsAmmo) { drive(order, u, spec, spawnPt[0], spawnPt[1], fieldSpawn, 1, 1.2); moved = true; }
        else if (near && nearD < (u.kind === "artillery" ? 13 : 19)) {
          const a = Math.atan2(u.y - near.y, u.x - near.x);
          drive(order, u, spec, Math.round(u.x + Math.cos(a) * FP * 10), Math.round(u.y + Math.sin(a) * FP * 10), fieldSpawn, 1);
          moved = true;
        } else if (u.kind === "missile" && fireTarget) {
          // hold the 24–38 tile lock band
          if (nearD > 38) { drive(order, u, spec, fireTarget.x, fireTarget.y, null, 0.9); moved = true; }
          else if (nearD < 24) { const a = Math.atan2(u.y - fireTarget.y, u.x - fireTarget.x); drive(order, u, spec, Math.round(u.x + Math.cos(a) * FP * 8), Math.round(u.y + Math.sin(a) * FP * 8), null, 0.9); moved = true; }
        } else {
          // support post: a third of the way from spawn to the heavy objective
          const anchor = heavyIdx >= 0 ? objPts[heavyIdx] : centrePt;
          const px = spawnPt[0] + (anchor[0] - spawnPt[0]) * 0.34, py = spawnPt[1] + (anchor[1] - spawnPt[1]) * 0.34;
          drive(order, u, spec, Math.round(px), Math.round(py), heavyIdx >= 0 ? fields[heavyIdx] : fieldCentre, 0.85, 1.5);
          moved = true;
        }
      }
      else if (combatMove && u.kind === "mbt" && o.contacts.filter(c => c.kind !== "drone" && distF(u.x, u.y, c.x, c.y) <= 30).length >= 2 && u.hp / u.maxHp < 0.72) {
        // outnumbered and losing the trade: drag them back through our other
        // gun instead of orbiting in place under two barrels
        let anchor = null, ad = Infinity;
        for (const f of alive) if (f.kind === "mbt" && f.id !== u.id) { const dd = distF(u.x, u.y, f.x, f.y); if (dd < ad) { ad = dd; anchor = f; } }
        if (anchor && ad > 5) drive(order, u, spec, anchor.x, anchor.y, null, 1);
        else { const a = Math.atan2(u.y - fireTarget.y, u.x - fireTarget.x); drive(order, u, spec, Math.round(u.x + Math.cos(a) * FP * 9), Math.round(u.y + Math.sin(a) * FP * 9), null, 1); }
        moved = true;
      }
      else if (combatMove && (u.kind === "mbt" || u.kind === "apc")) {
        // range-band orbit around the target we are shooting
        const t = fireTarget;
        const d = distF(u.x, u.y, t.x, t.y);
        const bandHi = u.kind === "mbt" ? 26 : 13.5, bandLo = u.kind === "mbt" ? 15.5 : 9.5;
        if (d > bandHi) { drive(order, u, spec, t.x, t.y, null, 1); }
        else if (d < bandLo) { const a = Math.atan2(u.y - t.y, u.x - t.x); drive(order, u, spec, Math.round(u.x + Math.cos(a) * FP * 7), Math.round(u.y + Math.sin(a) * FP * 7), null, 1); }
        else {
          let dir = orbitDir.get(u.id) || 1;
          if (tick >= (orbitFlip.get(u.id) || 0)) { orbitFlip.set(u.id, tick + 170); }
          if (u.blocked) { dir = -dir; orbitDir.set(u.id, dir); orbitFlip.set(u.id, tick + 170); }
          const base = Math.atan2(t.y - u.y, t.x - u.x) + dir * Math.PI / 2;
          drive(order, u, spec, Math.round(u.x + Math.cos(base) * FP * 4), Math.round(u.y + Math.sin(base) * FP * 4), null, 0.8);
        }
        moved = true;
      }
      else if (u.kind === "scout" && near) {
        // a scout dies to two MBT shells: never loiter in an MBT's reach —
        // run back towards our own guns; duel only the soft kinds
        const heavyThreat = near.kind === "mbt" || near.kind === "missile";
        if (heavyThreat && nearD < 21) {
          let anchor = null, ad = Infinity;
          for (const f of alive) if (f.kind === "mbt") { const dd = distF(u.x, u.y, f.x, f.y); if (dd < ad) { ad = dd; anchor = f; } }
          if (anchor && ad > 3) drive(order, u, spec, anchor.x, anchor.y, null, 1);
          else { const a = Math.atan2(u.y - near.y, u.x - near.x); drive(order, u, spec, Math.round(u.x + Math.cos(a) * FP * 8), Math.round(u.y + Math.sin(a) * FP * 8), null, 1); }
        }
        // radial band-keeping: hull stays roughly aligned for the fixed gun
        else if (nearD > 17.5) drive(order, u, spec, near.x, near.y, null, 1);
        else if (nearD < 14.5) { const a = Math.atan2(u.y - near.y, u.x - near.x); drive(order, u, spec, Math.round(u.x + Math.cos(a) * FP * 6), Math.round(u.y + Math.sin(a) * FP * 6), null, 1); }
        else order.throttle = 0;
        moved = true;
      }
      if (!moved && o.canMove) {
        // objective play; MBTs converge on a live fight nearby instead of
        // arriving one at a time; otherwise hunt the remembered enemy
        const pairMate = u.kind === "mbt" ? alive.find(f => f.kind === "mbt" && f.id !== u.id) : null;
        const seenLately = [...mem.values()].some(m => tick - m.tick <= 200);
        if (pairMate && seenLately && !focus && distF(u.x, u.y, pairMate.x, pairMate.y) > 20 &&
            !(asg.idx >= 0 && distF(u.x, u.y, asg.pt[0], asg.pt[1]) <= (objs[asg.idx].radius / FP) + 1)) {
          // stay a pair once the enemy is known: a lone MBT meets their whole squad
          drive(order, u, spec, pairMate.x, pairMate.y, null, 1);
        }
        else if (u.kind === "mbt" && focus && !defendMode && distF(u.x, u.y, focus.x, focus.y) <= 42) {
          let fi = -1, fd = Infinity;
          objPts.forEach((p, i) => { const dd = distF(focus.x, focus.y, p[0], p[1]); if (dd < fd) { fd = dd; fi = i; } });
          drive(order, u, spec, focus.x, focus.y, fi >= 0 && distF(u.x, u.y, focus.x, focus.y) > 12 ? fields[fi] : null, 1);
        } else if (defendMode || !focusMem || u.kind === "scout" || u.kind === "apc") {
          const stopD = u.kind === "apc" ? 1.2 : 2.2;
          drive(order, u, spec, asg.pt[0], asg.pt[1], asg.field, 1, stopD);
        } else {
          drive(order, u, spec, focusMem.x, focusMem.y, null, 1);
        }
      }

      // --- weapons -------------------------------------------------------
      if (spec.gun.mode === "direct" && spec.gun.lockTicks) {
        // missile carrier: feed the lock every tick
        const t = fireTarget || near;
        if (t && nearD >= spec.gun.minRange / FP && nearD <= spec.gun.maxRange / FP) {
          order.target = t.id;
          order.aimAt = [t.x, t.y];
          if (u.lockTicks >= spec.gun.lockTicks && u.reload === 0 && u.ammo !== 0) order.fire = true;
        }
      } else if (spec.gun.mode === "direct") {
        const t = fireTarget;
        if (t) {
          const d = distF(u.x, u.y, t.x, t.y);
          const [ax, ay] = predictAim(t, u, spec.gun.shellSpeed);
          order.aimAt = [ax, ay];
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, ax, ay))) <= Math.max(8, spec.gun.aimTolerance);
          // own sight, or a spotter's sight plus a clear shell path (the MBT's
          // gun outranges its own sensor: the drone is the squad's eyes)
          const clearShot = !t.seenBy || t.seenBy.includes(u.id) || losClear(u.x, u.y, ax, ay, spec.eyeHeight || 5);
          if (u.reload === 0 && aimed && clearShot && d <= spec.gun.maxRange / FP) order.fire = [ax, ay];
          // fixed guns ride the hull: steer the hull onto the aim point
          if ((spec.fixedGun || u.kind === "scout") && d <= (spec.gun.maxRange / FP) * 1.1) {
            const hd = angDiff(u.heading, angTo(u.x, u.y, ax, ay));
            if (Math.abs(hd) > (spec.gun.aimTolerance || 60) * 0.8)
              order.steer = clampI(Math.round((hd / spec.turnRate) * FP), -FP, FP);
          }
        }
      } else if (spec.gun.mode === "indirect") {
        // artillery: clusters or slow targets only; full flight-time lead
        if (u.reload === 0 && u.ammo !== 0 && focus) {
          const d = distF(u.x, u.y, focus.x, focus.y);
          if (d >= spec.gun.minRange / FP + 0.5 && d <= spec.gun.maxRange / FP - 2) {
            let cluster = 0;
            for (const c of o.contacts) if (distF(c.x, c.y, focus.x, focus.y) <= 3.2) cluster++;
            const spd = Math.hypot(focus.speed ?? 0) / FP;
            const memT = mem.get(focus.id);
            const fresh = memT && tick - memT.tick <= 2;
            if (fresh && (cluster >= 2 || spd < 0.16)) {
              const flight = 40 + d; // 2 s + 0.05 s per tile, in ticks
              const rad = (focus.heading / FULL) * 2 * Math.PI;
              const ax = Math.round(focus.x + (focus.speed || 0) * Math.cos(rad) * flight);
              const ay = Math.round(focus.y + (focus.speed || 0) * Math.sin(rad) * flight);
              let friendlyNear = false;
              for (const f of alive) if (distF(f.x, f.y, ax, ay) < 3.4) { friendlyNear = true; break; }
              if (!friendlyNear) order.fire = [ax, ay];
            }
          }
        }
        // secondary MG for close defence
        if (!order.fire && near && nearD <= (spec.secondary?.maxRange ?? 0) / FP && u.reload2 === 0) {
          const dAng = Math.abs(angDiff(u.heading, angTo(u.x, u.y, near.x, near.y)));
          if (dAng <= (spec.secondary?.aimTolerance ?? 0)) order.fire = true;
        }
      } else if (spec.secondary) {
        // engineer MG
        if (near && nearD <= spec.secondary.maxRange / FP && u.reload2 === 0) {
          const dAng = Math.abs(angDiff(u.heading, angTo(u.x, u.y, near.x, near.y)));
          if (dAng <= spec.secondary.aimTolerance) order.fire = true;
        }
      }
    }

    const out = { units: orders };
    if (tick - lastSay > 500) {
      lastSay = tick;
      out.say = defendMode ? "ahead on points: holding objectives" : (focus ? "focus fire" : "taking objectives");
    }
    return out;
  },
};
