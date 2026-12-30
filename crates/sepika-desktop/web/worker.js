import init, { execute } from "./sepika.js";
let job = 0;
globalThis.calculationProgress = (text) => postMessage({ job, progress: text });
const ready = init();
self.onmessage = async ({ data }) => {
  job = data.job;
  try {
    await ready;
    const bytes = execute(data.bytes);
    postMessage({ job, bytes }, [bytes.buffer]);
  } catch (e) {
    postMessage({ job, error: String(e) });
  }
};
