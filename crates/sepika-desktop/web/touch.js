// 図面で始まる指の操作だけを引き受ける。ボタンとスクロールは GPUI に任せる。
const coarse = matchMedia("(pointer: coarse)");
globalThis.sepikaCoarse = () => coarse.matches;
let panes = [], signature, rectangle;
let pending;
const queue = [];
globalThis.nextDiagramGesture = () =>
  new Promise((resolve) => {
    if (queue.length) resolve(queue.shift());
    else pending = resolve;
  });
function send(kind, point, delta = [0, 0], zoom = 0, anchor = point) {
  const data = JSON.stringify({ kind, point, delta, zoom, anchor });
  if (!pending) return queue.push(data);
  pending(data);
  pending = undefined;
}

const fingers = new Map();
let origin, downAt, waitingTap, doubleTap, dragging, multi, pane, interrupted;
let aimEnabled, aimTimer, aiming;
function stopAim() {
  clearTimeout(aimTimer);
  aiming = false;
}
const doubleTapMs = 280;
function clearTap() {
  if (waitingTap) clearTimeout(waitingTap.timer);
  waitingTap = undefined;
}
function finishTap() {
  if (!waitingTap) return;
  const { point } = waitingTap;
  clearTap();
  send("tap", point);
}
const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const middle = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
const delta = (a, b) => [a[0] - b[0], a[1] - b[1]];
const contains = ([x, y, w, h], [a, b]) => x <= a && a < x + w && y <= b && b < y + h;

function cancel() {
  stopAim();
  if (fingers.size) send("cancel", origin);
  fingers.clear();
  clearTap();
}
globalThis.sepikaTouchBounds = (bounds, select, aim) => {
  if (signature === bounds && rectangle === select && aimEnabled === aim) return;
  cancel();
  signature = bounds;
  panes = JSON.parse(bounds);
  rectangle = select;
  aimEnabled = aim;
};
window.addEventListener("blur", cancel);
window.addEventListener("resize", cancel);

function gesture(e) {
  if (e.pointerType !== "touch") return;
  const point = [e.clientX, e.clientY];
  const id = e.pointerId;
  if (e.type === "pointerdown") {
    if (!(e.target instanceof HTMLCanvasElement)) {
      clearTap();
      return;
    }
    if (!fingers.size) {
      pane = panes.find((p) => contains(p, point));
      if (!pane) {
        clearTap();
        return;
      }
      doubleTap = waitingTap && waitingTap.pane === pane &&
        e.timeStamp - waitingTap.time < doubleTapMs && distance(waitingTap.point, point) < 24;
      if (doubleTap) clearTap();
      else finishTap();
      interrupted = false;
      origin = point;
      downAt = e.timeStamp;
      dragging = multi = false;
      if (aimEnabled) {
        aimTimer = setTimeout(() => {
          aiming = true;
          send("aim", fingers.get(id));
        }, 450);
      }
    } else {
      stopAim();
      // 2本目以降の指を離しても選択や回転には戻さない。
      if (!multi) send("cancel", origin);
      multi = true;
      if (!contains(pane, point) || fingers.size >= 2) interrupted = true;
      clearTap();
    }
    e.target.setPointerCapture(id);
    fingers.set(id, point);
  } else if (!fingers.has(id)) return;
  e.stopImmediatePropagation();
  if (e.cancelable) e.preventDefault();
  if (e.type === "pointerdown") return;
  if (e.type === "pointercancel" || e.type === "lostpointercapture") return cancel();
  const before = fingers.get(id);
  fingers.set(id, point);
  if (multi) {
    if (!interrupted && fingers.size === 2) {
      const [, other] = [...fingers].find(([key]) => key !== id);
      const center = middle(before, other);
      const factor = Math.max(8, distance(point, other)) / Math.max(8, distance(before, other));
      send("pinch", origin, delta(middle(point, other), center), Math.log(factor), center);
    }
  } else if (aiming) {
    if (!contains(pane, point)) send("cancel", origin);
    else send(e.type === "pointerup" ? "tap" : "aim", point);
  } else if (dragging || distance(origin, point) > 6) {
    stopAim();
    clearTap();
    if (rectangle) {
      if (!dragging) send("begin", origin);
      send(e.type === "pointerup" ? "end" : "move", point);
    } else send("drag", origin, delta(point, dragging ? before : origin));
    dragging = true;
  } else if (e.type === "pointerup") {
    if (e.timeStamp - downAt >= 520) {
      send("hold", origin);
      clearTap();
    } else if (doubleTap) {
      send("zoom", origin, [0, 0], Math.log(1.6));
      clearTap();
    } else {
      // 先に選択するとダブルタップだけで選択や作図点が変わる。
      waitingTap = {
        point: origin,
        pane,
        time: e.timeStamp,
        timer: setTimeout(finishTap, doubleTapMs),
      };
    }
  }
  if (e.type === "pointerup") {
    stopAim();
    fingers.delete(id);
  }
}
for (
  const type of ["pointerdown", "pointermove", "pointerup", "pointercancel", "lostpointercapture"]
) {
  window.addEventListener(type, gesture, { capture: true, passive: false });
}
