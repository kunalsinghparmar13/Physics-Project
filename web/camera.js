// Laptop camera -> gestures.py. The camera starts only when the button is pressed. Pictures go to the
// local server at localhost, are read there and are not saved.
export function cameraControl({button, modes, box, arm, onStart, onStop, onTarget}) {
  let stream = null, run = 0, mode = 'palm';
  const pick = [['palm', '1. Palm mode'], ['arm', '2. Full-arm mode']].map(([m, n]) => {
    const b = document.createElement('button'); b.textContent = n; b.onclick = () => { mode = m; show(); }; modes.append(b); return [m, b]; });
  const show = () => pick.forEach(([m, b]) => b.setAttribute('aria-pressed', m == mode)); show();
  const FINGERS = [['Thumb', '#f59e0b', [0, 1, 2, 3, 4]], ['Index', '#22c55e', [0, 5, 6, 7, 8]], ['Middle', '#38bdf8', [9, 10, 11, 12]], ['Ring', '#a78bfa', [13, 14, 15, 16]], ['Little', '#f472b6', [0, 17, 18, 19, 20]]];
  const line = (pts, colour, width) => { c.strokeStyle = c.fillStyle = colour; c.lineWidth = width; c.beginPath(); pts.forEach(([x, y], i) => c[i ? 'lineTo' : 'moveTo'](x * 640, y * 480)); c.stroke(); for (const [x, y] of pts) { c.beginPath(); c.arc(x * 640, y * 480, width + 1, 0, 7); c.fill(); } };
  box.innerHTML = '<canvas width=640 height=480 style="width:100%;max-width:400px;height:auto;border:1px solid #cbd5e1;border-radius:8px;background:#111;display:block"></canvas><div role=status style="margin:6px 0 10px"></div>';
  box.hidden = true;
  const view = box.firstChild, text = box.lastChild, c = view.getContext('2d'), video = document.createElement('video');
  const shot = document.createElement('canvas'); shot.width = 640; shot.height = 480;
  video.muted = true; video.playsInline = true;
  const label = on => { button.textContent = on ? 'Stop camera' : 'Use my camera'; button.setAttribute('aria-pressed', on); };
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
      const first = await fetch('/camera/start', {method: 'POST', body: ''}).then(r => r.json()).catch(() => ({error: 'the local server is not answering'}));
      if (me != run) return;
      if (first.error) { stop('Hand tracking did not start: ' + first.error); break s0; }
      onStart?.();
      stream.getVideoTracks()[0].onended = () => { if (me == run) stop('The camera was disconnected.'); };
      const g = shot.getContext('2d'); g.setTransform(-1, 0, 0, 1, 640, 0);                     // mirror view: hand right -> arm right
      while (me == run) {
        const w = video.videoWidth, h = video.videoHeight, k = Math.min(w / 4, h / 3);       // centre 4:3 part of the picture
        g.drawImage(video, (w - 4 * k) / 2, (h - 3 * k) / 2, 4 * k, 3 * k, 0, 0, 640, 480);
        const jpg = await new Promise(r => shot.toBlob(r, 'image/jpeg', .9));
        let d, sent; try { d = await fetch(`/camera/frame?arm=${arm}&mode=${sent = mode}`, {method: 'POST', body: jpg}).then(r => r.json()); } catch { d = {error: 'the local server stopped'}; }
        if (me != run) return;
        if (sent != mode) continue;
        if (d.error) { stop('Hand tracking stopped: ' + d.error); return; }
        c.drawImage(shot, 0, 0);
        if (d.armPoints) line(d.armPoints, '#fff', 7);
        if (d.hand) {
          line([5, 9, 13, 17].map(i => d.hand.points[i]), '#e2e8f0', 3);
          for (const [, colour, ids] of FINGERS) line(ids.map(i => d.hand.points[i]), colour, 4);
        }
        const said = d.hand ? FINGERS.map(([n], i) => `${n} ${Math.round(100 * (i ? d.hand.bends[i] : (d.hand.bends[0] - .15) / .45))}%`).join(', ') + (d.hand.pinch ? '. Pinch' : '') : '';
        const body = d.arm ? `Shoulder lift ${Math.round(d.arm.lift)}°, elbow ${Math.round(d.arm.elbow)}°. ` : '';
        text.textContent = d.ok ? body + (said || d.hint) : d.hint + '. The arm holds still.';
        if (d.ok) onTarget?.(d);
        await new Promise(r => setTimeout(r, 5));
      }
    }
  }
  button.onclick = () => { if (button.getAttribute('aria-pressed') == 'true') stop(); else start(); };
  return {stop, on: () => button.getAttribute('aria-pressed') == 'true'};
}
