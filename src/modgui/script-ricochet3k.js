function (event, funcs) {
  var root = event && event.icon ? (event.icon[0] || event.icon) : null;
  if (!root) return;
  var state = root.__r3k || (root.__r3k = {
    st: { step: 1, glide: 0, glide_up: 0, glide_down: 0, remote: 0, classic: 0 },
    lt: 0,
    held: null,
    bound: false,
    out: {},
    setPort: null
  });
  if (funcs && typeof funcs.set_port_value === 'function') {
    state.setPort = funcs.set_port_value;
  }
  var st = state.st;
  var cv = state.cv || (state.cv = { pitch: 0, pitch2: 0, mix: 0, step: 1, rise: 150, fall: 150, curve: 0, glide: 0 });

  // mod-ui's performance view shows its own copy of the face (.mod-pedal-performance) and
  // only wires the standard controls on it, so everything this script draws or listens to
  // is done on every copy of the face: q() / qa() look in all of them.
  function faces() {
    var list = [root], inst = root.getAttribute && root.getAttribute('mod-instance');
    if (inst) {
      var perf = document.querySelectorAll('.mod-pedal-performance[mod-instance="' + inst + '"]');
      for (var i = 0; i < perf.length; i++) if (perf[i] !== root) list.push(perf[i]);
    }
    return list;
  }
  function qa(sel) {
    var out = [], fs = faces();
    for (var i = 0; i < fs.length; i++) {
      var m = fs[i].querySelectorAll(sel);
      for (var j = 0; j < m.length; j++) out.push(m[j]);
    }
    return out;
  }
  function setClass(el, cls, on) {
    if (!el) return;
    if (el.length !== undefined && !el.classList) { for (var i = 0; i < el.length; i++) setClass(el[i], cls, on); return; }
    if (on) el.classList.add(cls);
    else el.classList.remove(cls);
  }

  function sync() {
    var togStep = qa('[mod-port-symbol="step"]');
    var togGlide = qa('[mod-port-symbol="glide"]');
    setClass(togStep, 'on', !!st.step);
    setClass(togStep, 'off', !st.step);
    setClass(togGlide, 'on', !!st.glide);
    setClass(togGlide, 'off', !st.glide);
    var togRemote = qa('[mod-port-symbol="remote"]');
    setClass(togRemote, 'on', !!st.remote);
    setClass(togRemote, 'off', !st.remote);
    var togClassic = qa('[mod-port-symbol="classic"]');
    setClass(togClassic, 'on', !!st.classic);
    setClass(togClassic, 'off', !st.classic);
    var ui = qa('.r3k-ui');
    setClass(ui, 'r3k-new', !st.classic);  // the new engine doesn't use Buffer: dim it
    setClass(ui, 'r3k-gl-off', !st.glide);
    setClass(ui, 'r3k-gl-on', !!st.glide);
    togStep.concat(togGlide).forEach(function (t) {
      if (!t || !t.parentNode) return;
      setClass(t.parentNode, 'is-on', t.classList.contains('on'));
      setClass(t.parentNode, 'is-off', !t.classList.contains('on'));
    });
    ['glide_up', 'glide_down'].forEach(function (s) {
      var a = !!st[s];
      setClass(qa('[r-mom="' + s + '"]'), 'on', a);
      setClass(qa('[r-led="' + s + '"]'), 'on', a && !!st.glide);
    });
  }

  // Readouts (monitored output ports): splices per second and their average match.
  function applyOut(sym, val) {
    var n = Number(val);
    if (isNaN(n)) return;
    state.out[sym] = n;
    var txt = sym === 'match' ? (n > 0 ? Math.round(n) + '%' : '\u2013') : Math.round(n) + '/s';
    qa('[r-out="' + sym + '"]').forEach(function (el) { el.textContent = txt; });
  }

  function applyPort(sym, val) {
    if (sym === 'splice_rate' || sym === 'match') { applyOut(sym, val); return; }
    if (!st.hasOwnProperty(sym)) return;
    var num = Number(val);
    if (!isNaN(num)) st[sym] = num >= 0.5 ? 1 : 0;
  }

  // Glide-curve window: same shape maths as the DSP (k = 1..4). Redrawn only when
  // a control it depends on changes, at most once per animation frame.
  function applyCv(sym, val) {
    if (!cv.hasOwnProperty(sym)) return false;
    var n = Number(val);
    if (isNaN(n)) return false;
    cv[sym] = n;
    return true;
  }
  function crvK(c) { return 1 + 3 * Math.min(1, Math.abs(c)); }
  function crvF(t, c) {
    if (c > 0) return 1 - Math.pow(1 - t, crvK(c));
    if (c < 0) return Math.pow(t, crvK(c));
    return t;
  }
  function attr(sel, name, v) {
    qa(sel).forEach(function (el) { el.setAttribute(name, v); });
  }
  function fmtSt(x) {
    var s = cv.step >= 0.5 ? String(Math.abs(x)) : Math.abs(x).toFixed(1);
    return (x < 0 ? '\u2212' : x > 0 ? '+' : '') + s;
  }
  function drawScope() {
    state.raf = 0;
    var box = qa('[r-scope]');
    if (!box.length) return;
    var c = Math.max(-1, Math.min(1, Math.round(cv.curve / 5) * 0.05));
    var step = cv.step >= 0.5, mag = Math.abs(Math.round(cv.pitch2 * 10) / 10);
    if (step) mag = Math.round(mag);
    var base = Math.round(cv.pitch * 10) / 10;
    if (step) base = (base < 0 ? -1 : 1) * Math.round(Math.abs(base));
    if (base === 0) base = 0;
    // Glide goes from Pitch 1 to +|Pitch 2| (Up) or -|Pitch 2| (Down), measured from the original pitch.
    var span = Math.max(Math.abs(mag - base), Math.abs(-mag - base));
    var rise = Math.max(0, cv.rise), fall = Math.max(0, cv.fall);
    var X0 = 4, W = 268, TOP = 6, BOT = 60, wh = W * 0.1, wr = 0, wf = 0;
    if (rise + fall > 0) { wr = (W - wh) * rise / (rise + fall); wf = (W - wh) * fall / (rise + fall); }
    else wh = W;
    function yOf(f) {
      if (step && span > 0) f = Math.round(f * span) / span;
      return (BOT - f * (BOT - TOP)).toFixed(1);
    }
    function seg(x, w, up) {
      var pts = [], N = 48, py = null;
      for (var i = 0; i <= N; i++) {
        var f = crvF(i / N, c), px = (x + w * i / N).toFixed(1), yy = yOf(up ? f : 1 - f);
        if (step && py !== null && yy !== py) pts.push(px + ',' + py);
        pts.push(px + ',' + yy);
        py = yy;
      }
      return pts;
    }
    var xr = X0 + wr, xf = xr + wh;
    var risePts = seg(X0, wr, true);
    risePts.push(xf.toFixed(1) + ',' + TOP);
    attr('[r-rise]', 'points', risePts.join(' '));
    attr('[r-fall]', 'points', seg(xf, wf, false).join(' '));
    attr('[r-lin]', 'points', c === 0 ? '' : X0 + ',' + BOT + ' ' + xr.toFixed(1) + ',' + TOP + ' ' + xf.toFixed(1) + ',' + TOP + ' ' + (X0 + W) + ',' + BOT);
    attr('[r-rel]', 'x1', xf.toFixed(1));
    attr('[r-rel]', 'x2', xf.toFixed(1));
    var pc = Math.round(c * 100), txt;
    if (!cv.glide) txt = 'GLIDE SWITCH OFF';
    else if (span <= 0) txt = 'SET PITCH 1 OR 2';
    else if (cv.mix <= 0) txt = 'MIX 0%: GLIDE MUTED';
    else txt = (pc > 0 ? '+' : pc < 0 ? '\u2212' : '') + Math.abs(pc) + '% \u00b7 ' + fmtSt(base) + ' \u2192 \u00b1' + (step ? mag : mag.toFixed(1)) + ' st';
    ['pitch', 'pitch2'].forEach(function (k) {
      var pr = Math.round(cv[k] * 10) / 10;
      if (step) pr = (pr < 0 ? -1 : 1) * Math.round(Math.abs(pr));
      if (pr === 0) pr = 0;
      qa('[r-pv="' + k + '"]').forEach(function (pv) { pv.textContent = fmtSt(pr) + ' st'; });
    });
    qa('[r-scope-txt]').forEach(function (t) { t.textContent = txt; });
    setClass(box, 'dim', !cv.glide || span <= 0 || cv.mix <= 0);
  }
  function queueScope() {
    if (state.raf) return;
    state.raf = window.requestAnimationFrame ? window.requestAnimationFrame(drawScope) : setTimeout(drawScope, 30);
  }

  function setMomentary(sym, val) {
    if (!sym || !st.hasOwnProperty(sym) || st[sym] === val) return;
    st[sym] = val;
    if (val) state.held = sym;
    else if (state.held === sym) state.held = null;
    sync();
    if (state.setPort) state.setPort(sym, val);
  }

  // Footswitch handlers, bound once per element, so a face copy that appears later
  // (the performance view builds its copy when first shown) gets them too.
  function bindMom(el) {
    if (el.__r3kMom) return;
    el.__r3kMom = true;
    var sym = el.getAttribute('r-mom');
    el.addEventListener('touchstart', function (e) {
      e.preventDefault();
      e.stopPropagation();
      state.lt = Date.now();
      setMomentary(sym, 1);
    }, false);
    el.addEventListener('mousedown', function (e) {
      var leftBtn = (typeof e.button === 'number') ? (e.button === 0) : (e.which === 1);
      if (!leftBtn || Date.now() - state.lt < 1000) return;
      e.preventDefault();
      e.stopPropagation();
      setMomentary(sym, 1);
    }, false);
    var onRel = function (e) {
      e.preventDefault();
      e.stopPropagation();
      setMomentary(sym, 0);
    };
    el.addEventListener('mouseup', onRel, false);
    el.addEventListener('touchend', onRel, false);
    el.addEventListener('touchcancel', onRel, false);
    el.addEventListener('click', function (e) {
      e.preventDefault();
      e.stopPropagation();
    }, false);
  }
  function bindAll() {
    var fresh = false;
    qa('[r-mom]').forEach(function (el) { if (!el.__r3kMom) { fresh = true; bindMom(el); } });
    return fresh;
  }
  // Watch (twice a second, while this face is on the page) for a new performance-view copy,
  // and bring it up to date as soon as it shows up.
  function watchCopies() {
    if (state.watch) return;
    state.watch = setInterval(function () {
      if (!document.body.contains(root)) { clearInterval(state.watch); state.watch = 0; return; }
      if (bindAll()) {
        for (var k in state.out) if (state.out.hasOwnProperty(k)) applyOut(k, state.out[k]);
        sync();
        drawScope();
      }
    }, 500);
  }

  if (event.type === 'start') {
    if (event.ports) {
      if (Array.isArray(event.ports)) {
        for (var i = 0; i < event.ports.length; i++) {
          var p = event.ports[i];
          if (p && p.symbol) { applyPort(p.symbol, p.value); applyCv(p.symbol, p.value); }
        }
      } else {
        for (var k in event.ports) {
          if (event.ports.hasOwnProperty(k)) {
            var pv = event.ports[k];
            applyPort(k, (pv && typeof pv === 'object') ? pv.value : pv);
            applyCv(k, (pv && typeof pv === 'object') ? pv.value : pv);
          }
        }
      }
    }
    bindAll();
    if (!state.bound) {
      state.bound = true;
      var onWinRel = function () {
        if (!document.body.contains(root)) return;
        if (state.held) setMomentary(state.held, 0);
      };
      window.addEventListener('mouseup', onWinRel, false);
      window.addEventListener('touchend', onWinRel, false);
      window.addEventListener('touchcancel', onWinRel, false);
      window.addEventListener('blur', onWinRel, false);
    }
    watchCopies();
    sync();
    drawScope();
  } else if (event.type === 'change') {
    applyPort(event.symbol, event.value);
    if (applyCv(event.symbol, event.value)) queueScope();
    sync();
  }
}
