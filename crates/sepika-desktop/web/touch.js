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
let origin, downAt, previousTap, dragging, multi, pane;
const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const middle = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
const delta = (a, b) => [a[0] - b[0], a[1] - b[1]];
const contains = ([x, y, w, h], [a, b]) => x <= a && a < x + w && y <= b && b < y + h;

function cancel() {
  if (fingers.size) send("cancel", origin);
  fingers.clear();
  previousTap = undefined;
}
globalThis.sepikaTouchBounds = (bounds, select) => {
  if (signature === bounds && rectangle === select) return;
  cancel();
  signature = bounds;
  panes = JSON.parse(bounds);
  rectangle = select;
};
window.addEventListener("blur", cancel);
window.addEventListener("resize", cancel);

function gesture(e) {
  if (e.pointerType !== "touch") return;
  const point = [e.clientX, e.clientY];
  const id = e.pointerId;
  if (e.type === "pointerdown") {
    if (!(e.target instanceof HTMLCanvasElement)) return;
    if (!fingers.size) {
      pane = panes.find((p) => contains(p, point));
      if (!pane) return;
      origin = point;
      downAt = e.timeStamp;
      dragging = multi = false;
    } else {
      // 2本目以降の指を離しても選択や回転には戻さない。
      if (!multi) send("cancel", origin);
      multi = true;
      previousTap = undefined;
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
    if (fingers.size === 2) {
      const [, other] = [...fingers].find(([key]) => key !== id);
      const center = middle(before, other);
      const factor = Math.max(8, distance(point, other)) / Math.max(8, distance(before, other));
      send("pinch", origin, delta(middle(point, other), center), Math.log(factor), center);
    }
  } else if (dragging || distance(origin, point) > 6) {
    previousTap = undefined;
    if (rectangle) {
      if (!dragging) send("begin", origin);
      send(e.type === "pointerup" ? "end" : "move", point);
    } else send("drag", origin, delta(point, dragging ? before : origin));
    dragging = true;
  } else if (e.type === "pointerup") {
    if (e.timeStamp - downAt >= 520) {
      send("hold", origin);
      previousTap = undefined;
    } else if (
      previousTap && downAt - previousTap.time < 300 && distance(previousTap.point, origin) < 24
    ) {
      send("zoom", origin, [0, 0], Math.log(1.6));
      previousTap = undefined;
    } else {
      send("tap", origin);
      previousTap = { time: e.timeStamp, point: origin };
    }
  }
  if (e.type === "pointerup") fingers.delete(id);
}
for (
  const type of ["pointerdown", "pointermove", "pointerup", "pointercancel", "lostpointercapture"]
) {
  window.addEventListener(type, gesture, { capture: true, passive: false });
}
