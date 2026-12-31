// Laptop camera -> hand values. The camera starts only when the button is pressed. At localhost the program on your own computer
// (gestures.py) reads the pictures. Online the visitor's browser reads them (hands.js), so nothing travels; only if that cannot
// start do they go to the server. Pictures are never saved. ?track=browser tries the online way at localhost. load() is the chosen load: then the hand picks and drops it.
export function cameraControl({button, modes, box, arm, onStart, onStop, onTarget, load = () => null}) {
  let stream = null, run = 0, own = null;                    // own: the tracker in this browser, or null for the server's
  const online = !/^(localhost|127\.0\.0\.1|\[::1\])$/.test(location.hostname), here = online || /[?&]track=browser\b/.test(location.search);
  const post = (path, body) => fetch(path, {method: 'POST', body}).then(r => r.json());
  // the team's simulation runs on the server: send it the newest target, one at a time. 1 cm of palm is 20 mm, as in sim_browser.py
  let target = null, sending = false;
  async function sendTarget(h) {
    if (!h.move) return;
    const x = Math.min(Math.max(.02 * h.move[0], -.45), .45), y = Math.min(Math.max(.28 + .02 * h.move[2], .05), .48);
    target = {x: 400 + 700 * x, y: 560 - 700 * y, down: h.pinch || (h.bends[1] + h.bends[2] + h.bends[3] + h.bends[4]) / 4 > .6};
    if (sending) return;
    sending = true;
    while (target) { const n = target; target = null; await fetch('/mouse', {method: 'POST', body: JSON.stringify(n)}).catch(() => {}); }
    sending = false;
  }
  const again = document.createElement('button');
  again.textContent = 'Set start position'; again.onclick = () => { again.blur(); if (own) own.reset(); else fetch('/camera/start', {method: 'POST', body: ''}); }; modes.append(again);
  const FINGERS = [['Thumb', '#f59e0b', [0, 1, 2, 3, 4]], ['Index', '#22c55e', [0, 5, 6, 7, 8]], ['Middle', '#38bdf8', [9, 10, 11, 12]], ['Ring', '#a78bfa', [13, 14, 15, 16]], ['Little', '#f472b6', [0, 17, 18, 19, 20]]];
  const line = (pts, colour, width) => { c.strokeStyle = c.fillStyle = colour; c.lineWidth = width; c.beginPath(); pts.forEach(([x, y], i) => c[i ? 'lineTo' : 'moveTo'](x * view.width, y * 480)); c.stroke(); for (const [x, y] of pts) { c.beginPath(); c.arc(x * view.width, y * 480, width + 1, 0, 7); c.fill(); } };
  box.innerHTML = '<canvas width=640 height=480 style="width:100%;max-width:480px;height:auto;border:1px solid #cbd5e1;border-radius:8px;background:#111;display:block"></canvas><div role=status style="margin:6px 0 10px"></div>';
  box.hidden = true;
  const note = document.createElement('p'); note.hidden = !here;
  box.insertBefore(note, box.lastChild);
  const view = box.firstChild, text = box.lastChild, c = view.getContext('2d'), video = document.createElement('video');
  const shot = document.createElement('canvas'); shot.width = 960; shot.height = 720;
  video.muted = true; video.playsInline = true;
  const label = on => { button.textContent = on ? 'Stop camera' : 'Use my camera'; button.setAttribute('aria-pressed', on); again.style.display = on ? '' : 'none'; };
  label(false);
  function stop(why) {
    run++; stream?.getTracks().forEach(t => t.stop()); stream = null; label(false); onStop?.();
    if (why) { text.textContent = why; view.hidden = true; box.hidden = false; } else box.hidden = true;
  }
  async function start() {
    const me = ++run; label(true); box.hidden = false; view.hidden = false; text.textContent = 'Waiting for camera permission…';
    try {
      if (!navigator.mediaDevices) throw Error('no camera support');
      const s = await navigator.mediaDevices.getUserMedia({video: {width: {ideal: 1280}, height: {ideal: 720}, frameRate: {ideal: 30}, facingMode: 'user'}, audio: false});
      if (me != run) { s.getTracks().forEach(t => t.stop()); return; }
      stream = s; video.srcObject = s; await video.play();
    } catch (e) {
      if (me == run) stop(`The camera did not start (${e.name || e.message}). Allow the camera for this page, or open ${location.href} in Chrome.`);
      return;
    }
    s0: {
      own = null;
      if (here) {
        note.textContent = 'Your browser finds your hand itself. The camera pictures stay on this computer.';
        text.textContent = 'Loading hand tracking. The first time takes a few seconds…';
        const slow = new Promise((_, no) => setTimeout(no, 40000, Error('too slow')));
        try { own = await Promise.race([import('/web/hands.js').then(m => m.browserTracker()), slow]); } catch (e) {
          console.warn('Hand tracking in the browser did not start:', e);
          note.textContent = 'Your browser cannot find your hand itself, so the camera pictures are sent to this website\u2019s server. They are not saved.';
        }
        if (me != run) return;
      }
      const first = own ? {} : await post('/camera/start', '').catch(() => ({error: 'the server is not answering'}));
      if (me != run) return;
      if (first.error) { stop('Hand tracking did not start: ' + first.error); break s0; }
      onStart?.();
      stream.getVideoTracks()[0].onended = () => { if (me == run) stop('The camera was disconnected.'); };
      const g = shot.getContext('2d');                     // drawn as a mirror: hand right -> arm right
      let seen = -1;
      while (me == run) {
        if (own && video.currentTime == seen) { await new Promise(r => setTimeout(r, 4)); continue; }     // wait for a new picture
        seen = video.currentTime;
        // the whole width is read, so the hand has room to the sides; about 0.73 million pixels, whatever the shape
        const w = video.videoWidth, h = video.videoHeight, A = Math.min(w / h, 16 / 9), H = Math.min(720, Math.max(480, Math.min(h, Math.round(Math.sqrt(73e4 / A))))), W = Math.round(H * A), k = Math.min(w / W, h / H);
        if (shot.width != W || shot.height != H) { shot.width = W; shot.height = H; view.width = Math.round(480 * W / H); }
        g.setTransform(-1, 0, 0, 1, W, 0); g.drawImage(video, (w - W * k) / 2, (h - H * k) / 2, W * k, H * k, 0, 0, W, H);
        let d;
        if (own) {
          try { d = own.update(shot); if (arm == 'scara' && !load() && d.hand) sendTarget(d.hand); } catch (e) { d = {error: e.message}; }
        } else {
          // toBlob would wait for a quiet moment, up to 0.4 s while the 3D arm is drawn; this packs the picture at once
          const jpg = Uint8Array.from(atob(shot.toDataURL('image/jpeg', .9).slice(23)), ch => ch.charCodeAt(0));
          d = await post(`/camera/frame?arm=${arm}&load=${load() ? 1 : ''}`, jpg).catch(() => ({error: 'the server stopped answering'}));
        }
        if (me != run) return;
        if (d.error) { stop('Hand tracking stopped: ' + d.error); return; }
        c.drawImage(shot, 0, 0, view.width, 480);
        if (d.hand) {
          line([5, 9, 13, 17].map(i => d.hand.points[i]), '#e2e8f0', 3);
          for (const [, colour, ids] of FINGERS) line(ids.map(i => d.hand.points[i]), colour, 4);
        }
        const said = d.hand ? arm == 'new' && Math.min(...d.hand.bends.slice(1)) > .97 ? 'Fist' : FINGERS.map(([n], i) => `${n} ${Math.round(100 * (i ? d.hand.bends[i] : (d.hand.bends[0] - .15) / .45))}%`).join(', ') + (d.hand.pinch ? '. Pinch' : '') : '';
        const way = (v, a, b) => `${Math.abs(Math.round(v))} cm ${v < 0 ? b : a}`, m = d.hand?.move;
        if (!d.ok) text.textContent = d.hint + '. The arm holds still.';
        else if (!m) text.textContent = 'Hold your open palm still for a second, about 50 cm from the camera.';
        else text.textContent = `Palm ${way(m[0], 'right', 'left')}, ${way(m[1], 'up', 'down')}, ${way(m[2], 'forward', 'back')}. ` + (said || d.hint);
        if (d.ok) { const say = onTarget?.(d); if (say) text.textContent = say; }
        await new Promise(r => setTimeout(r, 5));
      }
    }
  }
  button.onclick = () => { if (button.getAttribute('aria-pressed') == 'true') stop(); else start(); };
  return {stop, on: () => button.getAttribute('aria-pressed') == 'true'};
}
