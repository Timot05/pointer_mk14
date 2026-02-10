import { writable } from 'svelte/store'
import { processBrepFile } from './workerStore.js'

// Centralized cache for brep data
// This store manages both the raw GLB data and processed Three.js meshes
// to avoid duplicate processing when switching between Mesh and Assembly views

const createBrepCacheStore = () => {
    const { subscribe, set, update } = writable({
        // Raw GLB data cache: brepId -> { buffer, timestamp }
        glbData: {},
        // Processed mesh cache: brepId -> { mesh, timestamp }
        processedMeshes: {},
        // Loading state: brepId -> boolean
        loadingStates: {},
        // Error state: brepId -> error message
        errors: {}
    })

    // In-memory cache for active promises to prevent duplicate requests
    const activeRequests = new Map()

    return {
        subscribe,
        
        // Get or load GLB data for a brep
        async getGlbData(brepId) {
            // Check if we already have a request in progress
            if (activeRequests.has(brepId)) {
                return activeRequests.get(brepId)
            }

            // Check if we have cached data
            let cachedData = null
            subscribe(state => {
                cachedData = state.glbData[brepId]
            })()
            
            // If already cached and not stale (less than 5 minutes old), return it
            if (cachedData && cachedData.timestamp && (Date.now() - cachedData.timestamp) < 300000) {
                console.debug(`Cache hit for brep ${brepId}`)
                return cachedData.buffer
            }

            // Create a new request promise
            const requestPromise = (async () => {
                try {
                    console.debug(`Loading brep ${brepId} from server`)
                    
                    // Update loading state
                    update(state => {
                        state.loadingStates[brepId] = true
                        delete state.errors[brepId] // Remove any previous error instead of setting to null
                        return state
                    })

                    // Load the brep file
                    const brepUrl = `http://localhost:2011/brep?id=${brepId}`
                    const { buffer } = await processBrepFile(brepUrl, brepId)
                    
                    // Cache the result
                    update(state => {
                        state.glbData[brepId] = { buffer, timestamp: Date.now() }
                        state.loadingStates[brepId] = false
                        return state
                    })

                    console.debug(`Successfully loaded and cached brep ${brepId}`)
                    return buffer
                } catch (error) {
                    // Update error state
                    update(state => {
                        state.loadingStates[brepId] = false
                        state.errors[brepId] = error.message
                        return state
                    })
                    throw error
                } finally {
                    // Remove from active requests
                    activeRequests.delete(brepId)
                }
            })()

            // Store the promise in active requests
            activeRequests.set(brepId, requestPromise)
            return requestPromise
        },
        
        // Get or create a processed mesh for a brep
        async getProcessedMesh(brepId, processFunction) {
            // Check if we have cached processed mesh
            let cachedMesh = null
            subscribe(state => {
                cachedMesh = state.processedMeshes[brepId]
            })()
            
            // If already cached and not stale, return it
            if (cachedMesh && cachedMesh.timestamp && (Date.now() - cachedMesh.timestamp) < 300000) {
                return cachedMesh.mesh
            }

            try {
                // Get the GLB data first
                const buffer = await this.getGlbData(brepId)
                
                // Process the mesh using the provided function
                const mesh = await processFunction(buffer)
                
                // Cache the processed mesh
                update(state => {
                    state.processedMeshes[brepId] = { mesh, timestamp: Date.now() }
                    return state
                })
                
                return mesh
            } catch (error) {
                throw error
            }
        },
        
        // Check if a brep is currently loading
        isLoading(brepId) {
            let result = false
            subscribe(state => {
                result = state.loadingStates[brepId] || false
            })()
            return result
        },
        
        // Check if a brep has an error
        getError(brepId) {
            let result = null
            subscribe(state => {
                result = state.errors[brepId] || null
            })()
            return result
        },
        
        // Clear cache for a specific brep
        clearBrep(brepId) {
            update(state => {
                delete state.glbData[brepId]
                delete state.processedMeshes[brepId]
                delete state.loadingStates[brepId]
                delete state.errors[brepId]
                return state
            })
            // Also remove from active requests
            activeRequests.delete(brepId)
        },
        
        // Clear all cache
        clearAll() {
            update(state => ({
                glbData: {},
                processedMeshes: {},
                loadingStates: {},
                errors: {}
            }))
            // Clear active requests
            activeRequests.clear()
        },
        
        // Get cache statistics
        getStats() {
            let stats = { glbCount: 0, meshCount: 0, loadingCount: 0, errorCount: 0, errors: {} }
            subscribe(state => {
                stats = {
                    glbCount: Object.keys(state.glbData).length,
                    meshCount: Object.keys(state.processedMeshes).length,
                    loadingCount: Object.values(state.loadingStates).filter(Boolean).length,
                    errorCount: Object.keys(state.errors).length,
                    errors: { ...state.errors }
                }
            })()
            return stats
        }
    }
}

export const brepCache = createBrepCacheStore()
