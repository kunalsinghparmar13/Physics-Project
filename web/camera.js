// Laptop camera -> gestures.py. The camera starts only when the button is pressed. Pictures go to the
// local server at localhost, are read there and are not saved. load() is the chosen load: then the hand picks and drops it.
export function cameraControl({button, modes, box, arm, onStart, onStop, onTarget, load = () => null}) {
  let stream = null, run = 0, mode = 'palm';
  const pick = [['palm', '1. Palm mode'], ['arm', '2. Full-arm mode']].map(([m, n]) => {
    const b = document.createElement('button'); b.textContent = n; b.onclick = () => { mode = m; show(); }; modes.append(b); return [m, b]; });
  const HELP = {
    palm: arm == 'new' ? [['Palm left or right', 'hand moves left or right'], ['Palm up or down', 'hand moves up or down'], ['Palm forward (to the camera)', 'arm reaches forward'], ['Palm back (to you)', 'arm pulls back'], ['Tilt your palm', 'hand rolls']]
      : [['Palm left or right', 'arm moves left or right'], ['Palm forward (to the camera)', 'arm moves forward'], ['Palm back (to you)', 'arm moves back'], ['Palm up or down', 'gripper moves up or down, 40 mm']],
    arm: arm == 'new' ? [['Shoulder: swing your arm left or right', 'base turns left or right'], ['Shoulder: raise or lower your elbow', 'shoulder link leans forward or back'], ['Elbow: point your forearm up, forward or down', 'forearm points the same way'], ['Forearm: tilt your hand sideways', 'forearm rolls'], ['Wrist: bend your hand forward or back', 'wrist bends the same way']]
      : [['Swing your arm left or right', 'arm moves left or right'], ['Raise or lower your arm', 'gripper moves up or down, 40 mm'], ['Stretch your arm forward', 'arm moves forward'], ['Pull your arm back', 'arm moves back']]};
  const again = document.createElement('button'), help = document.createElement('table');
  again.textContent = 'Set start position'; again.onclick = () => { again.blur(); fetch('/camera/start', {method: 'POST', body: ''}); }; modes.append(again);
  help.style.cssText = 'border-collapse:collapse;margin:4px 0 10px;font-size:14px'; modes.after(help);
  const show = () => { list(); marks(); };
  const LOAD = l => { const down = mode == 'palm' ? 'Lower your palm' : arm == 'new' ? 'Point your forearm down' : 'Lower your arm', up = mode == 'palm' ? 'Raise your palm' : arm == 'new' ? 'Point your forearm up' : 'Raise your arm';
    return [[down + ' over the load', 'hand goes down to the load'], [l.kind == 'bucket' ? 'Make a fist' : 'Pinch or make a fist', 'grips the load'], [up + ', keep your hand closed', 'lifts the load'], [down + ' and open your hand', 'puts the load down'], ['Open your hand while it is up', 'the load falls']]; };
  const list = () => { help.innerHTML = '<tr><th style="text-align:left;padding:2px 18px 2px 0">You do</th><th style="text-align:left">Robot does</th></tr>' + [...(load() ? LOAD(load()) : []), ...HELP[mode], ...(arm == 'new' ? [['Bend a finger', 'the same finger bends'], ['Close your hand to a fist', 'the whole hand closes to a fist']] : []), ['Pinch' + (arm == 'new' ? '' : ' or fist'), arm == 'new' ? 'thumb and index pinch' : 'gripper closes']].map(r => `<tr><td style="padding:2px 18px 2px 0">${r[0]}</td><td>${r[1]}</td></tr>`).join(''); };
  const marks = () => pick.forEach(([m, b]) => b.setAttribute('aria-pressed', m == mode)); show();
  const FINGERS = [['Thumb', '#f59e0b', [0, 1, 2, 3, 4]], ['Index', '#22c55e', [0, 5, 6, 7, 8]], ['Middle', '#38bdf8', [9, 10, 11, 12]], ['Ring', '#a78bfa', [13, 14, 15, 16]], ['Little', '#f472b6', [0, 17, 18, 19, 20]]];
  const line = (pts, colour, width) => { c.strokeStyle = c.fillStyle = colour; c.lineWidth = width; c.beginPath(); pts.forEach(([x, y], i) => c[i ? 'lineTo' : 'moveTo'](x * view.width, y * 480)); c.stroke(); for (const [x, y] of pts) { c.beginPath(); c.arc(x * view.width, y * 480, width + 1, 0, 7); c.fill(); } };
  box.innerHTML = '<canvas width=640 height=480 style="width:100%;max-width:400px;height:auto;border:1px solid #cbd5e1;border-radius:8px;background:#111;display:block"></canvas><div role=status style="margin:6px 0 10px"></div>';
  box.hidden = true;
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
      const first = await fetch('/camera/start', {method: 'POST', body: ''}).then(r => r.json()).catch(() => ({error: 'the local server is not answering'}));
      if (me != run) return;
      if (first.error) { stop('Hand tracking did not start: ' + first.error); break s0; }
      onStart?.();
      stream.getVideoTracks()[0].onended = () => { if (me == run) stop('The camera was disconnected.'); };
      const g = shot.getContext('2d');                     // drawn as a mirror: hand right -> arm right
      while (me == run) {
        // palm mode reads the middle 4:3 part of the picture; the whole arm needs the full width
        const w = video.videoWidth, h = video.videoHeight, H = Math.min(720, Math.max(480, h)), W = Math.round(H * (mode == 'arm' ? Math.min(16 / 9, Math.max(4 / 3, w / h)) : 4 / 3)), k = Math.min(w / W, h / H);
        if (shot.width != W || shot.height != H) { shot.width = W; shot.height = H; view.width = Math.round(480 * W / H); }
        g.setTransform(-1, 0, 0, 1, W, 0); g.drawImage(video, (w - W * k) / 2, (h - H * k) / 2, W * k, H * k, 0, 0, W, H);
        // toBlob would wait for a quiet moment, up to 0.4 s while the 3D arm is drawn; this packs the picture at once
        const jpg = Uint8Array.from(atob(shot.toDataURL('image/jpeg', .9).slice(23)), ch => ch.charCodeAt(0));
        let d, sent; try { d = await fetch(`/camera/frame?arm=${arm}&mode=${sent = mode}&load=${load() ? 1 : ''}`, {method: 'POST', body: jpg}).then(r => r.json()); } catch { d = {error: 'the local server stopped'}; }
        if (me != run) return;
        if (sent != mode) continue;
        if (d.error) { stop('Hand tracking stopped: ' + d.error); return; }
        c.drawImage(shot, 0, 0, view.width, 480);
        if (d.armPoints) {
          line(d.armPoints, '#fff', 7); c.font = 'bold 22px sans-serif'; c.lineWidth = 5; c.strokeStyle = '#111'; c.fillStyle = '#fff';
          ['Shoulder', 'Elbow', 'Wrist'].forEach((n, i) => { const x = Math.min(d.armPoints[i][0] * view.width + 14, view.width - 100), y = Math.min(Math.max(d.armPoints[i][1] * 480, 24), 470); c.strokeText(n, x, y); c.fillText(n, x, y); });
        }
        if (d.hand) {
          line([5, 9, 13, 17].map(i => d.hand.points[i]), '#e2e8f0', 3);
          for (const [, colour, ids] of FINGERS) line(ids.map(i => d.hand.points[i]), colour, 4);
        }
        const said = d.hand ? arm == 'new' && Math.min(...d.hand.bends.slice(1)) > .97 ? 'Fist' : FINGERS.map(([n], i) => `${n} ${Math.round(100 * (i ? d.hand.bends[i] : (d.hand.bends[0] - .15) / .45))}%`).join(', ') + (d.hand.pinch ? '. Pinch' : '') : '';
        const way = (v, a, b) => `${Math.abs(Math.round(v))} cm ${v < 0 ? b : a}`, m = mode == 'palm' ? d.hand?.move : d.arm?.move;
        if (!d.ok) text.textContent = d.hint + '. The arm holds still.';
        else if (mode == 'arm' && arm == 'new' ? !d.arm.parts : !m) text.textContent = mode == 'palm' ? 'Hold your open palm still for a second, about 50 cm from the camera.' : 'Hold your open palm to the camera for a second, with your shoulder, elbow and fingers in the picture.';
        else if (mode == 'arm' && arm == 'new' && d.arm.parts) { const p = d.arm.parts, g = v => Math.abs(Math.round(v)) + '°'; text.textContent = `Shoulder: swing ${g(p.swing)} ${p.swing < 0 ? 'left' : 'right'}, raised ${g(p.lift)}. Elbow: forearm ${g(p.slope)} ${p.slope < 0 ? 'below' : 'above'} level. Wrist: ${g(p.lean)} ${p.lean < 0 ? 'back' : 'forward'}. ` + (said || d.hint); }
        else text.textContent = `${mode == 'palm' ? 'Palm' : 'Arm'} ${way(m[0], 'right', 'left')}, ${way(m[1], 'up', 'down')}, ${way(m[2], 'forward', 'back')}. ` + (said || d.hint);
        if (d.ok) { const say = onTarget?.(d); if (say) text.textContent = say; }
        await new Promise(r => setTimeout(r, 5));
      }
    }
  }
  button.onclick = () => { if (button.getAttribute('aria-pressed') == 'true') stop(); else start(); };
  return {stop, refresh: list, on: () => button.getAttribute('aria-pressed') == 'true'};
}
