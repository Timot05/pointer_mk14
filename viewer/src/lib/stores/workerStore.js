import { writable } from 'svelte/store'

let worker = null
let isInitialized = false
let initializationPromise = null
let requestQueue = new Map() // Map of requestId -> { resolve, reject, url, brepId }

// Create a writable store to track worker status
export const workerStatus = writable('idle') // 'idle', 'loading', 'error'

async function initializeWorker() {
    // If already initialized, return immediately
    if (isInitialized && worker) {
        return
    }
    
    // If initialization is in progress, wait for it
    if (initializationPromise) {
        console.debug('Worker initialization already in progress, waiting...')
        return initializationPromise
    }
    
    // Start initialization
    initializationPromise = (async () => {
        try {
            console.debug('Initializing shared worker...')
            worker = new Worker(new URL("../utils/worker.js", import.meta.url), { type: 'module' })
            
            worker.onmessage = function(e) {
                const { requestId, brepId, buffer, error } = e.data
                
                const request = requestQueue.get(requestId)
                if (request) {
                    requestQueue.delete(requestId)
                    
                    if (error) {
                        request.reject(new Error(error))
                    } else {
                        request.resolve({ brepId, buffer })
                    }
                }
                
                // Update status
                if (requestQueue.size === 0) {
                    workerStatus.set('idle')
                }
            }
            
            worker.onerror = function(error) {
                console.error('Worker error:', error)
                workerStatus.set('error')
                
                // Reject all pending requests
                requestQueue.forEach((request) => {
                    request.reject(error)
                })
                requestQueue.clear()
            }
            
            isInitialized = true
            workerStatus.set('idle')
            console.debug('Shared worker initialized successfully')
        } catch (error) {
            console.error('Failed to initialize worker:', error)
            workerStatus.set('error')
            throw error
        }
    })()
    
    return initializationPromise
}

export async function processBrepFile(url, brepId) {
    // Initialize worker if not already done
    await initializeWorker()
    
    if (!worker) {
        throw new Error('Worker not available')
    }
    
    const requestId = `${brepId}-${Date.now()}-${Math.random()}`
    
    return new Promise((resolve, reject) => {
        requestQueue.set(requestId, { resolve, reject, url, brepId })
        workerStatus.set('loading')
        
        worker.postMessage({ 
            requestId,
            url, 
            brepId 
        })
    })
}

export function cancelBrepRequests(brepId) {
    // Cancel all requests for the specified brepId
    const requestsToCancel = []
    requestQueue.forEach((request, requestId) => {
        if (request.brepId === brepId) {
            requestsToCancel.push(requestId)
        }
    })
    
            requestsToCancel.forEach(requestId => {
            const request = requestQueue.get(requestId)
            if (request) {
                // Use a custom error that won't show as a red error in console
                const cancelledError = new Error('Request cancelled')
                cancelledError.name = 'RequestCancelled' // Custom error name
                request.reject(cancelledError)
                requestQueue.delete(requestId)
            }
        })
    
    // Update status if no more requests
    if (requestQueue.size === 0) {
        workerStatus.set('idle')
    }
}

export function cleanupWorker() {
    if (worker) {
        console.debug('Cleaning up shared worker...')
        worker.terminate()
        worker = null
        isInitialized = false
        initializationPromise = null
        requestQueue.clear()
        workerStatus.set('idle')
    }
}

// Add a small delay to prevent rapid worker recreation during hot reload
let cleanupTimeout = null;
export function cleanupWorkerWithDelay() {
    if (cleanupTimeout) {
        clearTimeout(cleanupTimeout);
    }
    cleanupTimeout = setTimeout(() => {
        cleanupWorker();
        cleanupTimeout = null;
    }, 100);
}

