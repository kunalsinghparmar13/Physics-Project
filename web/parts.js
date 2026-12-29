// The small "See parts" button on both 3D pages. It opens web/parts.html over the simulation, on the same arm.
export function partsButton(stage, arm) {
  const b = document.createElement('button'), box = document.createElement('dialog');
  b.id = 'seeparts';
  b.textContent = 'See parts';
  b.style.cssText = 'position:absolute;right:10px;bottom:10px;margin:0;padding:5px 10px;font-size:13px';
  box.setAttribute('aria-label', 'The parts of the arm');
  box.style.cssText = 'position:fixed;inset:0;width:100vw;height:100dvh;max-width:none;max-height:none;margin:0;padding:0;border:0;overflow:hidden;background:#dfe6ec';
  stage.append(b);
  document.body.append(box);
  let view = null;
  b.onclick = () => {
    if (!view) {
      view = document.createElement('iframe');
      view.title = 'The parts of the arm';
      view.src = '/parts#' + arm;
      view.style.cssText = 'display:block;width:100%;height:100%;border:0';
      view.onload = () => view.contentWindow.focus();
      box.append(view);
    }
    box.showModal();
    view.contentWindow.focus();
  };
  addEventListener('message', (e) => { if (e.source === view?.contentWindow && e.data === 'close-parts') box.close(); });
  box.onclose = () => b.focus();
}
