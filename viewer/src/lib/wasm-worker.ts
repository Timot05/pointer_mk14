import init, { eval_code, resolve_model } from '../../wasm-pkg/pointer_mk14.js';

let ready: Promise<void> | null = null;

function ensureInit(): Promise<void> {
    if (!ready) {
        ready = init().then(() => {});
    }
    return ready;
}

self.onmessage = async (e: MessageEvent) => {
    const { id, type, payload } = e.data;
    try {
        await ensureInit();
        let result: any;
        if (type === 'eval') {
            result = eval_code(payload.source);
        } else if (type === 'resolve') {
            result = resolve_model(payload.modelId, JSON.stringify(payload.config));
        } else {
            throw new Error(`unknown message type: ${type}`);
        }
        self.postMessage({ id, result });
    } catch (err: any) {
        self.postMessage({ id, error: typeof err === 'string' ? err : err.message || String(err) });
    }
};

// Signal that the worker is ready to receive messages
self.postMessage({ type: 'ready' });
