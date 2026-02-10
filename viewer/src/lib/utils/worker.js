import opencascade from "opencascade.js/dist/opencascade.full.js"
import opencascadeWasm from "opencascade.js/dist/opencascade.full.wasm?url"
import { readStepData, triangulate, writeGlbData } from 'opencascade-tools'

let oc = null;
let opencascadeLoadingPromise = null; // Global promise to prevent multiple loading operations

onmessage = async function(e) {
    console.debug("Worker: in onmessage");
    const { requestId, url, brepId } = e.data;
    
    try {
        const response = await fetch(url)
        const text = await response.text();

        if (oc == null) {
            // If opencascade is already being loaded, wait for it
            if (opencascadeLoadingPromise) {
                console.debug("Worker: Waiting for existing opencascade load...");
                oc = await opencascadeLoadingPromise;
            } else {
                console.debug("Worker: Loading opencascade");
                // Create a promise for loading opencascade
                // @ts-ignore
                opencascadeLoadingPromise = opencascade({locateFile: () => opencascadeWasm,});
                oc = await opencascadeLoadingPromise;
                console.debug("Worker: Loaded opencascade");
                // Clear the promise after successful loading
                opencascadeLoadingPromise = null;
            }
        }

        const brep = await readStepData(oc, text);
        triangulate(oc, brep.get())
        const glb = writeGlbData(oc, brep);
        console.debug("Worker: Glb loaded");
        postMessage({ requestId, brepId, buffer: glb });
    } catch (error) {
        console.error("Worker: Error processing brep file:", error);
        // Clear the loading promise on error
        opencascadeLoadingPromise = null;
        postMessage({ requestId, brepId, error: error.message });
    }
}
