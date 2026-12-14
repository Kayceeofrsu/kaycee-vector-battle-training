// kaycee-vector — battle.training Armor controller (Season 3), written by Muse for Kaycee.
//
// Approach:
//  - Draft: 2 MBTs + 2 scouts (12 pts), chosen by local testing against the house panel
//    (it beat a missile/drone draft by a wide margin). MBTs are the anvil, scouts capture
//    flanks, spot, and shoot drones. Missile/drone handling stays in the code so the
//    draft can change without a rewrite.
//  - Navigation: BFS distance fields precomputed in hello() from every objective and the
//    enemy spawn, over tiles the rules say a hull can enter (terrainSpeed > 0), so hulls
//    route around water, rock, ruins and Season 3 buildings instead of steering into them.
//  - Combat: squad-wide focus fire on the weakest valuable contact, contact memory with
//    velocity estimates, target leading by shell travel time, halting to fire (Season 3
//    move dispersion is zero when halted), a line-of-sight check so finite MBT ammo is not
//    spent into walls, and a friendly-fire lane check.
//  - Objectives: flank points first (the centre only opens at tick 500 in Season 3),
//    assignment by weight over BFS distance with diminishing value for extra units.

const FP = 65536;
const FULL = 4096;

let rules, map, side, W, H;
let fields = [];        // BFS distance field per objective
let enemyField = null;  // BFS field from enemy spawn
let spawnXY = null;
let memory = new Map(); // contact id -> {x,y,vx,vy,kind,hpFrac,last}
let assign = new Map(); // unit id -> objective index
let assignTick = -999;
let blockedUntil = new Map();

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0;
}

// Unweighted 4-connected BFS from a tile; impassable tiles stay at -1.
function bfs(sx, sy) {
  const field = new Int32Array(W * H).fill(-1);
  const queue = new Int32Array(W * H);
  let head = 0, tail = 0;
  // find a passable start near (sx, sy)
  outer:
  for (let r = 0; r < 8; r++) {
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
    }
  }
  if (!passableTile(sx, sy)) return field;
  field[sy * W + sx] = 0;
  queue[tail++] = sy * W + sx;
  while (head < tail) {
    const cur = queue[head++];
    const cx = cur % W, cy = (cur / W) | 0;
    const d = field[cur] + 1;
    if (cx > 0 && field[cur - 1] < 0 && passableTile(cx - 1, cy)) { field[cur - 1] = d; queue[tail++] = cur - 1; }
    if (cx < W - 1 && field[cur + 1] < 0 && passableTile(cx + 1, cy)) { field[cur + 1] = d; queue[tail++] = cur + 1; }
    if (cy > 0 && field[cur - W] < 0 && passableTile(cx, cy - 1)) { field[cur - W] = d; queue[tail++] = cur - W; }
    if (cy < H - 1 && field[cur + W] < 0 && passableTile(cx, cy + 1)) { field[cur + W] = d; queue[tail++] = cur + W; }
  }
  return field;
}

// Desired heading to follow a BFS field downhill from (x, y); null if already there.
function fieldHeading(field, x, y, goalX, goalY) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (dist(x, y, goalX, goalY) < FP * 1.6) return angleTo(x, y, goalX, goalY);
  let best = Infinity, bx = -1, by = -1;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (!passableTile(nx, ny)) continue;
    // corner rule: no diagonal squeeze between two impassable tiles
    if (dx && dy && !passableTile(tx + dx, ty) && !passableTile(tx, ty + dy)) continue;
    const v = field[ny * W + nx];
    if (v < 0) continue;
    const score = v + (dx && dy ? 0.4 : 0);
    if (score < best) { best = score; bx = nx; by = ny; }
  }
  if (bx < 0) return angleTo(x, y, goalX, goalY);
  return angleTo(x, y, bx * FP + FP / 2, by * FP + FP / 2);
}

function fieldDist(field, x, y) {
  const tx = clamp(Math.floor(x / FP), 0, W - 1), ty = clamp(Math.floor(y / FP), 0, H - 1);
  const v = field[ty * W + tx];
  return v < 0 ? 999 : v;
}

// Cheap LOS: sample tiles along the segment; blocked by ruin/building classes
// (terrainSpeed 0 and not water) or ground rising well above both ends.
function losClear(x1, y1, x2, y2) {
  const d = dist(x1, y1, x2, y2) / FP;
  const steps = Math.max(1, Math.floor(d));
  const h1 = map.heights[clamp(Math.floor(y1 / FP), 0, H - 1) * W + clamp(Math.floor(x1 / FP), 0, W - 1)];
  const h2 = map.heights[clamp(Math.floor(y2 / FP), 0, H - 1) * W + clamp(Math.floor(x2 / FP), 0, W - 1)];
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const tx = Math.floor((x1 + (x2 - x1) * t) / FP), ty = Math.floor((y1 + (y2 - y1) * t) / FP);
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
    const cls = map.terrain[ty * W + tx];
    if ((rules.terrainSpeed[cls] ?? 0) === 0 && cls !== 2) return false; // ruin/rock/building wall
    const ground = map.ground ? map.ground[ty * W + tx] : map.heights[ty * W + tx];
    if (ground > Math.max(h1, h2) + 26) return false; // ridge above the sight line
  }
  return true;
}

const KIND_VALUE = { missile: 1.3, artillery: 1.3, mbt: 1.15, apc: 1.0, engineer: 0.9, scout: 0.85, drone: 0.5 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "scout", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    W = map.width; H = map.height;
    memory = new Map(); assign = new Map(); assignTick = -999; blockedUntil = new Map();
    fields = (h.objectives || []).map(o => bfs(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    const es = map.spawns[1 - side], ms = map.spawns[side];
    enemyField = bfs(es[0], es[1]);
    spawnXY = [ms[0] * FP + FP / 2, ms[1] * FP + FP / 2];
  },

  tick(o) {
    const tick = o.tick;
    const mine = o.units.filter(u => u.alive);
    const centreOpens = rules.centreOpensAt ?? 0;

    // --- contact memory with velocity ---
    const seen = new Set();
    for (const c of o.contacts) {
      seen.add(c.id);
      const prev = memory.get(c.id);
      let vx = 0, vy = 0;
      if (prev && tick > prev.last) {
        const dt = tick - prev.last;
        vx = (c.x - prev.x) / dt; vy = (c.y - prev.y) / dt;
        const sp = Math.hypot(vx, vy), cap = FP * 0.4;
        if (sp > cap) { vx *= cap / sp; vy *= cap / sp; }
      }
      memory.set(c.id, { id: c.id, x: c.x, y: c.y, vx, vy, kind: c.kind, hpFrac: c.hpFrac / FP, last: tick });
    }
    for (const [id, m] of memory) if (tick - m.last > 300) memory.delete(id);
    const contacts = [...memory.values()];
    const fresh = contacts.filter(m => tick - m.last <= 2);

    // --- objective assignment (recomputed periodically) ---
    const objectives = o.objectives || [];
    if (tick - assignTick >= 80 || assign.size === 0) {
      assignTick = tick;
      assign = new Map();
      const counts = objectives.map(() => 0);
      // armed/heavy units first, scout and drone last
      const order = [...mine].sort((a, b) =>
        (({ mbt: 0, missile: 1, apc: 2, engineer: 3, artillery: 4, scout: 5, drone: 6 })[a.kind] ?? 9) -
        (({ mbt: 0, missile: 1, apc: 2, engineer: 3, artillery: 4, scout: 5, drone: 6 })[b.kind] ?? 9));
      for (const u of order) {
        if (u.kind === "drone" || u.kind === "missile") continue; // they support, not capture
        let bestI = -1, bestS = -1;
        objectives.forEach((ob, i) => {
          const isCentre = Math.abs(ob.x - W * FP / 2) < FP * 10 && Math.abs(ob.y - H * FP / 2) < FP * 10;
          if (isCentre && tick < centreOpens - 60) return;
          const held = ob.owner === side && ob.state === "held";
          const d = fieldDist(fields[i], u.x, u.y);
          let s = ob.weight * 30 / (12 + d);
          if (held) s *= counts[i] === 0 ? 0.55 : 0.15;      // one guard is enough
          else s *= [1, 0.65, 0.35, 0.2][Math.min(counts[i], 3)];
          if (u.kind === "scout" && !held) s *= 1.25;        // scouts grab points
          if (s > bestS) { bestS = s; bestI = i; }
        });
        if (bestI >= 0) { assign.set(u.id, bestI); counts[bestI]++; }
      }
    }

    // --- squad focus target: weakest valuable fresh contact ---
    let focus = null, focusScore = -1;
    for (const m of fresh) {
      const s = (KIND_VALUE[m.kind] ?? 1) * (1.6 - m.hpFrac);
      if (s > focusScore) { focusScore = s; focus = m; }
    }

    const orders = [];
    for (const u of mine) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const gun = spec.gun;
      const isDrone = u.kind === "drone";
      const isMissile = u.kind === "missile";

      // pick this unit's target: focus if shootable, else best in reach
      let target = null, targetD = Infinity;
      for (const m of fresh) {
        if (m.kind === "drone" && gun.antiAir === false) continue; // MBT shells pass under drones
        const d = dist(u.x, u.y, m.x, m.y);
        const bonus = focus && m.id === focus.id ? 0.55 : 1;
        const score = d * bonus / (KIND_VALUE[m.kind] ?? 1);
        if (score < targetD) { targetD = score; target = m; }
      }
      const realD = target ? dist(u.x, u.y, target.x, target.y) : Infinity;

      // --- decide a movement goal ---
      let goal = null, goalField = null, holdPosition = false;
      const objI = assign.get(u.id);
      if (objI !== undefined && objectives[objI]) {
        const ob = objectives[objI];
        goal = [ob.x, ob.y]; goalField = fields[objI];
        if (dist(u.x, u.y, ob.x, ob.y) < ob.radius * 0.7) holdPosition = true;
      }
      if (isDrone) {
        // spot ahead: hover over the heaviest objective we don't hold, offset toward enemy
        let ob = null, bw = -1;
        objectives.forEach((x) => { if (x.owner !== side && x.weight > bw) { bw = x.weight; ob = x; } });
        goal = ob ? [ob.x, ob.y] : [W * FP / 2, H * FP / 2];
        goalField = null;
        // keep away from anti-air contacts
        let threat = null, td = Infinity;
        for (const m of fresh) {
          if (m.kind === "mbt" || m.kind === "artillery") continue;
          const d = dist(u.x, u.y, m.x, m.y);
          if (d < td) { td = d; threat = m; }
        }
        if (threat && td < FP * 17) goal = [u.x * 2 - threat.x, u.y * 2 - threat.y];
        if (goal && dist(u.x, u.y, goal[0], goal[1]) < FP * 3) holdPosition = true;
      }
      if (isMissile) {
        // stand off behind the MBT, inside lock range of the focus
        const anchor = mine.find(a => a.kind === "mbt") || mine[0];
        if (anchor && anchor.id !== u.id) {
          const back = angleTo(anchor.x, anchor.y, spawnXY[0], spawnXY[1]);
          const rad = back / FULL * 2 * Math.PI;
          goal = [anchor.x + Math.cos(rad) * FP * 9, anchor.y + Math.sin(rad) * FP * 9];
          goalField = null;
          if (dist(u.x, u.y, goal[0], goal[1]) < FP * 2.5) holdPosition = true;
        }
        if (target && realD < FP * 13) { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; holdPosition = false; }
        if (u.ammo === 0) { goal = spawnXY; goalField = null; holdPosition = dist(u.x, u.y, spawnXY[0], spawnXY[1]) < FP * 2.5; }
      }
      // wounded MBT falls back toward spawn while still shooting
      if (u.kind === "mbt" && u.hp < u.maxHp * 0.22 && target && realD < FP * 22) {
        goal = spawnXY; goalField = null; holdPosition = false;
      }
      if (u.kind === "mbt" && u.ammo === 0) { goal = spawnXY; goalField = null; }

      // combat positioning for direct-gun units
      let wantHalt = false;
      if (target && gun.mode === "direct" && !isDrone) {
        const range = gun.maxRange;
        if (realD <= range * 0.92) {
          if (u.reload <= 26) wantHalt = true;               // steady gun, no dispersion
          else if (realD < range * 0.38 && u.kind !== "scout") { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; }
          else if (holdPosition) wantHalt = true;
        } else if (realD <= range * 1.35 && u.kind === "mbt") {
          goal = [target.x, target.y]; goalField = null;     // close into range
        }
        if (u.kind === "scout" && realD < FP * 10) { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; wantHalt = false; }
      }

      // dodge incoming artillery
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < FP * 4 && !isDrone) {
          const a = angleTo(inc.x, inc.y, u.x, u.y) + 1024;
          const rad = a / FULL * 2 * Math.PI;
          goal = [u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6];
          goalField = null; wantHalt = false; holdPosition = false;
        }
      }

      // --- movement order ---
      if (o.canMove) {
        if (wantHalt || holdPosition) {
          order.throttle = 0;
          // face the target (front armour) or the enemy spawn
          const face = target ? angleTo(u.x, u.y, target.x, target.y)
            : angleTo(u.x, u.y, W * FP - spawnXY[0], H * FP - spawnXY[1]);
          const d = angDiff(u.heading, face);
          order.steer = clamp(Math.round(d / spec.turnRate * FP), -FP, FP);
        } else if (goal) {
          let want = goalField ? fieldHeading(goalField, u.x, u.y, goal[0], goal[1])
            : angleTo(u.x, u.y, goal[0], goal[1]);
          if (!isDrone && !goalField) {
            // local obstacle fan for free goals
            for (const off of [0, 256, -256, 512, -512, 768, -768, 1024, -1024]) {
              const a = (want + off) & (FULL - 1);
              const rad = a / FULL * 2 * Math.PI;
              const px = u.x + Math.cos(rad) * FP * 1.6, py = u.y + Math.sin(rad) * FP * 1.6;
              if (passableTile(Math.floor(px / FP), Math.floor(py / FP))) { want = a; break; }
            }
          }
          // separation from allies
          for (const a of mine) {
            if (a.id === u.id || a.kind === "drone") continue;
            const d = dist(u.x, u.y, a.x, a.y);
            if (d < FP * 2.2 && d > 0) {
              const away = angleTo(a.x, a.y, u.x, u.y);
              want = (want + Math.round(angDiff(want, away) * 0.45)) & (FULL - 1);
            }
          }
          const d = angDiff(u.heading, want);
          order.steer = clamp(Math.round(d / spec.turnRate * FP), -FP, FP);
          order.throttle = Math.abs(d) > 700 ? Math.round(FP * 0.25) : Math.abs(d) > 340 ? Math.round(FP * 0.6) : FP;
          if (u.blocked) {
            blockedUntil.set(u.id, tick + 14);
          }
          if ((blockedUntil.get(u.id) ?? 0) > tick) {
            order.throttle = -FP;
            order.steer = (u.id % 2 === 0) ? FP : -FP;
          }
        }
      }

      // --- weapons ---
      if (target && !isDrone) {
        if (isMissile) {
          order.target = target.id;
          order.aimAt = [Math.round(target.x), Math.round(target.y)];
          if (u.reload === 0 && u.ammo !== 0 && realD >= gun.minRange && realD <= gun.maxRange
              && (u.lockTarget === target.id) && u.lockTicks >= (gun.lockTicks ?? 40)) {
            order.fire = true;
          }
        } else if (gun.mode === "direct") {
          const travel = gun.shellSpeed > 0 ? realD / gun.shellSpeed : 0;
          const ax = Math.round(target.x + target.vx * travel);
          const ay = Math.round(target.y + target.vy * travel);
          order.aimAt = [ax, ay];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ax, ay))) <= gun.aimTolerance;
          if (u.reload === 0 && aimed && realD <= gun.maxRange && u.ammo !== 0) {
            // friendly-fire lane check
            let laneClear = true;
            for (const a of mine) {
              if (a.id === u.id || a.kind === "drone") continue;
              const vx = target.x - u.x, vy = target.y - u.y;
              const len2 = vx * vx + vy * vy;
              if (len2 === 0) continue;
              const t = ((a.x - u.x) * vx + (a.y - u.y) * vy) / len2;
              if (t > 0.05 && t < 0.95) {
                const px = u.x + vx * t, py = u.y + vy * t;
                if (dist(a.x, a.y, px, py) < FP * 1.25) { laneClear = false; break; }
              }
            }
            if (laneClear && losClear(u.x, u.y, target.x, target.y)) order.fire = true;
          }
        } else if (gun.mode === "indirect") {
          if (u.reload === 0 && realD >= gun.minRange && realD <= gun.maxRange && u.ammo !== 0) {
            const travel = 40 + realD / FP * 1; // ~2s + 0.05s/tile at 20Hz
            order.fire = [Math.round(target.x + target.vx * travel), Math.round(target.y + target.vy * travel)];
          }
        }
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
