import { writable } from 'svelte/store'

const createStepMeshCacheStore = () => {
    const { subscribe, set, update } = writable({
        glbData: {},
        processedMeshes: {},
        loadingStates: {},
        errors: {}
    })

    const activeRequests = new Map()

    return {
        subscribe,

        async getGlbData(path) {
            if (activeRequests.has(path)) {
                return activeRequests.get(path)
            }

            let cachedData = null
            subscribe(state => {
                cachedData = state.glbData[path]
            })()

            if (cachedData && cachedData.timestamp && (Date.now() - cachedData.timestamp) < 300000) {
                return cachedData.buffer
            }

            const requestPromise = (async () => {
                try {
                    update(state => {
                        state.loadingStates[path] = true
                        delete state.errors[path]
                        return state
                    })

                    const brepUrl = `http://localhost:2011/step-mesh?path=${encodeURIComponent(path)}`
                    const response = await fetch(brepUrl)
                    if (!response.ok) {
                        throw new Error(`Failed to load GLB for path ${path}: ${response.status} ${response.statusText}`)
                    }
                    const arrayBuffer = await response.arrayBuffer()
                    const buffer = { buffer: arrayBuffer }

                    update(state => {
                        state.glbData[path] = { buffer, timestamp: Date.now() }
                        state.loadingStates[path] = false
                        return state
                    })

                    return buffer
                } catch (error) {
                    update(state => {
                        state.loadingStates[path] = false
                        state.errors[path] = error.message
                        return state
                    })
                    throw error
                } finally {
                    activeRequests.delete(path)
                }
            })()

            activeRequests.set(path, requestPromise)
            return requestPromise
        },

        async getProcessedMesh(path, processFunction) {
            let cachedMesh = null
            subscribe(state => {
                cachedMesh = state.processedMeshes[path]
            })()

            if (cachedMesh && cachedMesh.timestamp && (Date.now() - cachedMesh.timestamp) < 300000) {
                return cachedMesh.mesh
            }

            const buffer = await this.getGlbData(path)
            const mesh = await processFunction(buffer)
            update(state => {
                state.processedMeshes[path] = { mesh, timestamp: Date.now() }
                return state
            })
            return mesh
        },

        isLoading(path) {
            let result = false
            subscribe(state => {
                result = state.loadingStates[path] || false
            })()
            return result
        },

        getError(path) {
            let result = null
            subscribe(state => {
                result = state.errors[path] || null
            })()
            return result
        },

        clearBrep(path) {
            update(state => {
                delete state.glbData[path]
                delete state.processedMeshes[path]
                delete state.loadingStates[path]
                delete state.errors[path]
                return state
            })
            activeRequests.delete(path)
        },

        clearAll() {
            set({ glbData: {}, processedMeshes: {}, loadingStates: {}, errors: {} })
            activeRequests.clear()
        }
    }
}

export const stepMeshCache = createStepMeshCacheStore()


