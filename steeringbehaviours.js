// 2D Boids with Wander, Seek, Evade, and configurable neighbourhood radius
// Normalized-blend arbitration plus distance-gated Evade to avoid far-field nudges.

(() => {
  const canvas = document.getElementById("canvas");
  const ctx = canvas.getContext("2d");

  const ui = {
    wander: el("wander"),
    seek: el("seek"),
    evade: el("evade"),
    sep: el("sep"),
    ali: el("ali"),
    coh: el("coh"),
    neigh: el("neigh"),
    count: el("count"),
    speed: el("speed"),
    wrap: el("wrap"),
    debug: el("debug"),
    reset: el("reset"),
  };
  function el(id) { return document.getElementById(id); }

  // Fit canvas to pane
  function fit() {
    const dpr = Math.max(1, window.devicePixelRatio || 1);
    const rect = canvas.getBoundingClientRect();
    canvas.width = Math.floor(rect.width * dpr);
    canvas.height = Math.floor(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
  window.addEventListener("resize", fit);
  fit();

  // 2D vector
  class Vec {
    constructor(x=0, y=0) { this.x = x; this.y = y; }
    clone(){ return new Vec(this.x, this.y); }
    add(v){ this.x+=v.x; this.y+=v.y; return this; }
    sub(v){ this.x-=v.x; this.y-=v.y; return this; }
    scale(s){ this.x*=s; this.y*=s; return this; }
    len(){ return Math.hypot(this.x, this.y); }
    setLen(n){ const l=this.len(); if(l>1e-6){ this.scale(n/l);} return this; }
    limit(n){ const l=this.len(); if(l>n){ this.scale(n/l);} return this; }
    static add(a,b){ return new Vec(a.x+b.x, a.y+b.y); }
    static sub(a,b){ return new Vec(a.x-b.x, a.y-b.y); }
    static fromAngle(a, m=1){ return new Vec(Math.cos(a)*m, Math.sin(a)*m); }
  }

  // Interactive handles
  const handles = [
    { pos: new Vec(420, 260), r: 10, color: "#3aa3ff", label: "Target" },
    { pos: new Vec(720, 420), r: 10, color: "#ff4d4d", label: "Threat" },
  ];
  let dragging = null, dragOffset = new Vec();

  canvas.addEventListener("pointerdown", (e) => {
    const p = pointerPos(e);
    for (const h of handles) {
      if (Vec.sub(h.pos, p).len() <= h.r + 6) {
        dragging = h;
        dragOffset = Vec.sub(h.pos, p);
        break;
      }
    }
  });
  canvas.addEventListener("pointermove", (e) => {
    if (dragging) {
      const p = pointerPos(e);
      dragging.pos = Vec.add(p, dragOffset);
    }
  });
  window.addEventListener("pointerup", () => dragging = null);

  function pointerPos(e){
    const rect = canvas.getBoundingClientRect();
    return new Vec(e.clientX - rect.left, e.clientY - rect.top);
  }

  // Boid
  class Boid {
    constructor(x, y) {
      this.pos = new Vec(x, y);
      const a = Math.random() * Math.PI * 2;
      this.vel = Vec.fromAngle(a, rand(1.0, 2.0));
      this.acc = new Vec();
      this.wanderTheta = Math.random() * Math.PI * 2;
      this.bEvading = false;
    }

    update(dt, params, neighbors, target, threat) {
      const desiredSpeed = params.maxSpeed;

      // Steering samples
      const steerWander = this.wander(params);
      const steerSeek   = target ? this.seek(target, desiredSpeed) : new Vec();
      const steerEvadeV = threat ? this.evade(threat, params) : new Vec();

      // Distance-gated Evade weight
      let evadeWeight = params.wEvade;
      if (threat) {
        const dist = Vec.sub(threat.pos, this.pos).len();
        const hysteresis = this.bEvading ? 1.1 : 1.0;
        const falloffH = smoothstep(params.evadeOuter, params.evadeInner * hysteresis, dist);
        evadeWeight *= falloffH;
        this.bEvading = falloffH > 0.01;
      }

      // Optional distance falloff for Seek
      let seekWeight = params.wSeek;
      if (target) {
        const d = Vec.sub(target, this.pos).len();
        const falloff = clamp(1 - d / params.seekRadius, 0, 1);
        seekWeight *= falloff;
      }

      // Flocking
      const steerSep = this.separation(neighbors, params.perception, desiredSpeed);
      const steerAli = this.alignment(neighbors, params.perception, desiredSpeed);
      const steerCoh = this.cohesion(neighbors, params.perception, desiredSpeed);

      // Normalized-direction blend
      const sum = normalizedBlend([
        [steerWander, params.wWander],
        [steerSeek,   seekWeight],
        [steerEvadeV, evadeWeight],
        [steerSep,    params.wSep],
        [steerAli,    params.wAli],
        [steerCoh,    params.wCoh],
      ], params.maxForce);

      this.acc.add(sum);

      // Integrate
      this.vel.add(this.acc).limit(desiredSpeed);
      this.pos.add(this.vel.clone().scale(dt));
      this.acc.scale(0);

      // Edges
      if (params.wrap) {
        const w = canvas.width, h = canvas.height;
        if (this.pos.x < -M) this.pos.x = w + M;
        if (this.pos.y < -M) this.pos.y = h + M;
        if (this.pos.x > w + M) this.pos.x = -M;
        if (this.pos.y > h + M) this.pos.y = -M;
      } else {
        const margin = 16;
        if (this.pos.x < margin && this.vel.x < 0) this.vel.x *= -1;
        if (this.pos.x > canvas.width - margin && this.vel.x > 0) this.vel.x *= -1;
        if (this.pos.y < margin && this.vel.y < 0) this.vel.y *= -1;
        if (this.pos.y > canvas.height - margin && this.vel.y > 0) this.vel.y *= -1;
      }
    }

    // Steering primitives
    steerTowards(desired, maxSpeed) {
      const steer = desired.clone().setLen(maxSpeed).sub(this.vel);
      return steer;
    }
    seek(target, maxSpeed) {
      const desired = Vec.sub(target, this.pos);
      return this.steerTowards(desired, maxSpeed);
    }
    flee(target, maxSpeed) {
      const desired = Vec.sub(this.pos, target);
      return this.steerTowards(desired, maxSpeed);
    }
    evade(threat, params) {
      const offset = Vec.sub(threat.pos, this.pos);
      const dist = offset.len();
      const T = Math.min(params.evadeLookAhead, dist / (params.maxSpeed + 1e-3));
      const future = Vec.add(threat.pos, threat.vel.clone().scale(T));
      const steer = this.flee(future, params.maxSpeed);
      const falloff = clamp(1 - dist / params.evadeOuter, 0, 1);
      return steer.scale(0.5 + 0.5 * falloff).limit(params.maxForce);
    }
    wander(params) {
      const circleDist = params.wanderCircleDist;
      const circleRadius = params.wanderCircleRadius;
      const jitter = params.wanderJitter;

      const dir = this.vel.len() > 0.01 ? this.vel.clone().setLen(1) : Vec.fromAngle(Math.random()*Math.PI*2);
      const circleCenter = this.pos.clone().add(dir.clone().scale(circleDist));

      this.wanderTheta += rand(-jitter, jitter);
      const pointOnCircle = Vec.fromAngle(this.wanderTheta, circleRadius);
      const target = Vec.add(circleCenter, pointOnCircle);

      return this.seek(target, params.maxSpeed).limit(params.maxForce);
    }
    separation(neighbors, perception, maxSpeed) {
      const steer = new Vec(); let count = 0;
      for (const other of neighbors) {
        const d = Vec.sub(this.pos, other.pos); const dist = d.len();
        if (other !== this && dist < perception * 0.6 && dist > 1e-6) {
          steer.add(d.scale(1/(dist*dist)));
          count++;
        }
      }
      if (count > 0) steer.scale(1 / count);
      if (steer.len() > 0) return this.steerTowards(steer, maxSpeed);
      return steer;
    }
    alignment(neighbors, perception, maxSpeed) {
      const avg = new Vec(); let count = 0;
      for (const other of neighbors) {
        const dist = Vec.sub(this.pos, other.pos).len();
        if (other !== this && dist < perception) { avg.add(other.vel); count++; }
      }
      if (count > 0) {
        avg.scale(1 / count);
        return this.steerTowards(avg, maxSpeed);
      }
      return avg;
    }
    cohesion(neighbors, perception, maxSpeed) {
      const center = new Vec(); let count = 0;
      for (const other of neighbors) {
        const dist = Vec.sub(this.pos, other.pos).len();
        if (other !== this && dist < perception) { center.add(other.pos); count++; }
      }
      if (count > 0) {
        center.scale(1 / count);
        return this.seek(center, maxSpeed);
      }
      return center;
    }
    draw(debug=false) {
      const a = Math.atan2(this.vel.y, this.vel.x);
      const p = this.pos;

      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.rotate(a);
      ctx.beginPath();
      ctx.moveTo(10, 0);
      ctx.lineTo(-8, 5);
      ctx.lineTo(-8, -5);
      ctx.closePath();
      ctx.fillStyle = "#cfe6ff";
      ctx.strokeStyle = "#89bfff";
      ctx.lineWidth = 1;
      ctx.fill();
      ctx.stroke();

      if (debug) {
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.min(this.vel.len()*6, 40), 0);
        ctx.strokeStyle = "#5fd2a6";
        ctx.stroke();
      }
      ctx.restore();
    }
  }

  // Moving threat for Evade prediction
  class Threat {
    constructor(pos) {
      this.pos = pos.clone();
      this.vel = new Vec(0,0);
    }
    updateToward(targetPos) {
      const desired = Vec.sub(targetPos, this.pos).setLen(2.2);
      this.vel = desired.clone();
      this.pos.add(this.vel);
    }
  }

  // Params
  const M = 24; // wrap margin
  const params = {
    // weights
    wWander: 0.9,
    wSeek: 0.6,
    wEvade: 0.9,
    wSep: 1.0,
    wAli: 0.6,
    wCoh: 0.7,

    // dynamics
    maxSpeed: 3.2,
    maxForce: 0.12,
    perception: 48,   // neighbourhood radius

    // wander
    wanderCircleDist: 24,
    wanderCircleRadius: 18,
    wanderJitter: 0.3,

    // evade
    evadeInner: 100,
    evadeOuter: 140,  // debug circle uses this
    evadeLookAhead: 18,

    // seek
    seekRadius: 220,

    wrap: true,
  };

  // State
  let boids = [];
  let targetHandle = handles[0];
  let threatHandle = handles[1];
  const threat = new Threat(threatHandle.pos);

  // Spawn
  function spawn(n) {
    boids = [];
    for (let i=0;i<n;i++){
      boids.push(new Boid(
        rand(M, canvas.width - M),
        rand(M, canvas.height - M)
      ));
    }
  }
  spawn(parseInt(ui.count.value,10));

  // UI
  ui.reset.addEventListener("click", () => {
    jitterHandles();
    spawn(parseInt(ui.count.value,10));
  });
  ui.count.addEventListener("input", () => {
    const want = parseInt(ui.count.value,10);
    const have = boids.length;
    if (want > have) {
      for (let i=0;i<want-have;i++)
        boids.push(new Boid(rand(M, canvas.width-M), rand(M, canvas.height-M)));
    } else if (want < have) {
      boids.length = want;
    }
  });
  ui.wrap.addEventListener("change", () => params.wrap = ui.wrap.checked);

  function readParams() {
    params.wWander = +ui.wander.value;
    params.wSeek   = +ui.seek.value;
    params.wEvade  = +ui.evade.value;
    params.wSep    = +ui.sep.value;
    params.wAli    = +ui.ali.value;
    params.wCoh    = +ui.coh.value;
    params.maxSpeed= +ui.speed.value;
    params.perception = +ui.neigh.value;   // neighbourhood slider
  }

  function jitterHandles() {
    targetHandle.pos = new Vec(rand(200, canvas.width-200), rand(120, canvas.height-120));
    threatHandle.pos = new Vec(rand(200, canvas.width-200), rand(120, canvas.height-120));
  }

  // Main loop
  let last = performance.now();
  function frame(t){
    const dtMs = t - last;
    const dt = Math.min(1/30, dtMs / 16.6667); // clamp
    last = t;
    readParams();

    ctx.fillStyle = "#0b1020";
    ctx.fillRect(0,0,canvas.width,canvas.height);

    threat.updateToward(threatHandle.pos);

    const debug = ui.debug.checked;
    const bcount = boids.length;

    for (let i=0;i<bcount;i++) {
      const b = boids[i];
      // naive neighbourhood
      const neighbors = [];
      for (let j=0;j<bcount;j++) {
        if (i===j) continue;
        const o = boids[j];
        const d2 = (b.pos.x-o.pos.x)**2 + (b.pos.y-o.pos.y)**2;
        if (d2 < (params.perception*params.perception)) neighbors.push(o);
      }
      b.update(dt, params, neighbors, targetHandle.pos, threat);
    }

    // Draw boids
    for (const b of boids) b.draw(debug);

    // Draw handles
    drawHandle(targetHandle);
    drawHandle(threatHandle);

    // Debug Evade radius
    if (debug) {
      ctx.beginPath();
      ctx.arc(threat.pos.x, threat.pos.y, params.evadeOuter, 0, Math.PI*2);
      ctx.strokeStyle = "#ff4d4d88";
      ctx.setLineDash([6,6]);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  // Rendering helpers
  function drawHandle(h) {
    ctx.beginPath();
    ctx.arc(h.pos.x, h.pos.y, h.r, 0, Math.PI*2);
    ctx.fillStyle = h.color;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#ffffffaa";
    ctx.stroke();

    ctx.font = "12px system-ui, sans-serif";
    ctx.fillStyle = "#fff";
    ctx.fillText(h.label, h.pos.x + 14, h.pos.y - 12);
  }

  // Blending and utils
  function normalizedBlend(pairs, maxForce){
    const out = new Vec();
    let totalW = 0;
    for (const [v, w] of pairs){
      if (!v || w <= 0) continue;
      const L = v.len();
      if (L < 1e-6) continue;
      out.add(v.clone().scale(1 / L).scale(w));
      totalW += w;
    }
    if (totalW > 0){
      out.scale(1 / totalW);
      if (out.len() > 0) out.setLen(Math.min(out.len(), maxForce));
    }
    return out;
  }

  function smoothstep(edge0, edge1, x){
    if (edge0 === edge1) return x >= edge1 ? 1 : 0;
    let t = (x - edge0) / (edge1 - edge0);
    t = Math.max(0, Math.min(1, t));
    return t * t * (3 - 2 * t);
  }

  function rand(a,b){ return a + Math.random()*(b-a); }
  function clamp(x, a, b){ return Math.max(a, Math.min(b, x)); }
})();
