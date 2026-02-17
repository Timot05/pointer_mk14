let worker: Worker | null = null;
let nextId = 0;
const pending = new Map<number, { resolve: (v: any) => void; reject: (e: any) => void }>();

function spawnWorker(): Promise<void> {
    return new Promise((resolve, reject) => {
        const w = new Worker(new URL('./wasm-worker.ts', import.meta.url), { type: 'module' });
        const onFirstMessage = (e: MessageEvent) => {
            if (e.data.type === 'ready') {
                w.removeEventListener('message', onFirstMessage);
                w.addEventListener('message', onMessage);
                worker = w;
                resolve();
            }
        };
        w.addEventListener('message', onFirstMessage);
        w.addEventListener('error', (e) => reject(e));
    });
}

export function initWasm(): Promise<void> {
    if (worker) return Promise.resolve();
    return spawnWorker();
}

export async function cancelPending(): Promise<void> {
    if (worker) {
        worker.terminate();
        worker = null;
    }
    for (const [id, p] of pending) {
        p.reject(new Error('cancelled'));
    }
    pending.clear();
    await spawnWorker();
}

function onMessage(e: MessageEvent) {
    const { id, result, error } = e.data;
    const p = pending.get(id);
    if (!p) return;
    pending.delete(id);
    if (error !== undefined) {
        p.reject(new Error(error));
    } else {
        p.resolve(result);
    }
}

function call(type: string, payload: any): Promise<any> {
    return new Promise((resolve, reject) => {
        if (!worker) return reject(new Error('WASM worker not initialized'));
        const id = nextId++;
        pending.set(id, { resolve, reject });
        worker.postMessage({ id, type, payload });
    });
}

export function wasmEvalCode(source: string): Promise<any[]> {
    return call('eval', { source });
}

export function wasmResolveModel(modelId: number, config: object): Promise<any> {
    return call('resolve', { modelId, config });
}
