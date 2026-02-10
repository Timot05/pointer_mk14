<script>
    import { T, useThrelte } from '@threlte/core'
    import { DoubleSide, FrontSide, BackSide, Vector3, Quaternion, Matrix4, InstancedMesh, MeshNormalMaterial, MeshBasicMaterial } from 'three'
    import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
    import { useLoader } from '@threlte/core'
    import { onMount, onDestroy } from 'svelte'
    import { cadToThreePos, cadToThreeQuat, getThreeQuatFromCadQuat, getLocationFromCadOriginAndTfm, toScalarLast } from '../utils/coordinateUtils.js'
    import { stepMeshCache } from '../stores/stepMeshCacheStore.js'

    export let assemblies = []
    export let meshId = ''
    export let stepMeshPath = ''
    export let origin = null
    
    const { scene, invalidate } = useThrelte();

    async function loadGltfFromData(gltfData) {
        const loader = new GLTFLoader();
        // Wrap the callback-based parse method in a Promise
        const result = await new Promise((resolve, reject) => {
            loader.parse(gltfData, '', (gltf) => {
            resolve(gltf);
            }, (error) => {
            reject(error);
            });
        });
        return result;
    }

    let currentMeshes = []; // Track created meshes for cleanup
    let isMounted = true; // Track if component is still mounted
    let currentBrepPath = null; // Track the current brep path being processed
    
    function createInstancedMeshesFromGltf(gltf) {
        const root = gltf?.scene || (gltf?.scenes && gltf.scenes[0]);
        if (!root) {
            console.error('AssemblyInstances: GLTF has no scene root');
            return;
        }

        // Safety check in case inputs changed while awaiting the GLTF
        if (!assemblies || assemblies.length === 0 || !origin || !origin.pos || !origin.quat || !isMounted) {
            console.debug('AssemblyInstances: Assemblies or origin invalid during GLTF processing, aborting');
            return;
        }

        root.updateMatrixWorld(true);
        root.traverse((node) => {
            if (!node || !node.isMesh || !node.geometry) return;

            // Normalize materials (e.g., metalness) for each mesh
            if (node.material) {
                const materials = Array.isArray(node.material) ? node.material : [node.material];
                for (const mat of materials) {
                    if (mat && typeof mat === 'object' && 'metalness' in mat) {
                        mat.metalness = 0.0;
                    }
                }
            }

            const mesh = new InstancedMesh(node.geometry, node.material, assemblies.length);
            const nodeMatrix = node.matrixWorld.clone();

            assemblies.forEach((assembly, index) => {
                const location = getLocationFromCadOriginAndTfm(
                    cadToThreePos(origin.pos),
                    cadToThreeQuat(toScalarLast(origin.quat)),
                    cadToThreePos(assembly.transform.pos),
                    cadToThreeQuat(toScalarLast(assembly.transform.quat))
                );
                const position = new Vector3(location.position[0], location.position[1], location.position[2]);

                const baseMatrix = new Matrix4().compose(
                    position,
                    location.quaternion,
                    new Vector3(1, 1, 1)
                );

                const instanceMatrix = baseMatrix.clone().multiply(nodeMatrix);
                mesh.setMatrixAt(index, instanceMatrix);
            });

            scene.add(mesh);
            currentMeshes.push(mesh);
        });
        invalidate();
    }

    async function createInstancedMeshes() {
        console.debug('AssemblyInstances: createInstancedMeshes called', { assemblies: assemblies?.length, meshId, stepMeshPath, isMounted });
        
        // Clean up existing meshes first
        cleanupMeshes();

        // Don't create meshes if no assemblies or if component is unmounted
        if (!assemblies || assemblies.length === 0 || !isMounted) {
            console.debug('AssemblyInstances: Skipping - no assemblies or not mounted');
            return;
        }

        // Additional safety check: ensure origin is valid
        if (!origin || !origin.pos || !origin.quat) {
            console.debug('AssemblyInstances: Invalid origin data, skipping mesh creation');
            return;
        }

        if (stepMeshPath) {
            
            currentBrepPath = stepMeshPath; // Track that we're processing this brep path
            try {
                // Use centralized cache to get GLB data
                const buffer = await stepMeshCache.getGlbData(stepMeshPath);
                
                // Check again after async operation - assemblies might have changed
                if (!assemblies || assemblies.length === 0 || !origin || !origin.pos || !origin.quat || !isMounted) {
                    console.log('AssemblyInstances: Assemblies or origin changed during processing, aborting');
                    return;
                }
                
                const gltf = await loadGltfFromData(buffer.buffer);
                createInstancedMeshesFromGltf(gltf);
            } catch (error) {
                // Only log as error if it's not a cancellation
                if (error.name === 'RequestCancelled') {
                    console.debug('Brep request was cancelled (expected when toggling assemblies)');
                } else {
                    console.error('Error creating instanced meshes from brep:', error);
                }
            }
        } else if (meshId) {
            console.debug("Processing mesh file for assemblies", { meshId, assembliesCount: assemblies.length });
            currentBrepPath = null; // Clear brep tracking when processing mesh
            try {
                const meshUrl = `http://localhost:2011/mesh?id=${meshId}`
                const gltf = await useLoader(GLTFLoader).load(meshUrl);
                
                // Check again after async operation - assemblies might have changed
                if (!assemblies || assemblies.length === 0 || !origin || !origin.pos || !origin.quat || !isMounted) {
                    console.debug('AssemblyInstances: Assemblies or origin changed during processing, aborting');
                    return;
                }
                
                createInstancedMeshesFromGltf(gltf);
            } catch (error) {
                console.error('Error creating instanced meshes:', error);
            }
            invalidate();
        }
    }

    function cleanupMeshes() {
        // Remove all tracked meshes from scene
        currentMeshes.forEach(mesh => {
            if (scene.children.includes(mesh)) {
                scene.remove(mesh);
                mesh.dispose();
            }
        });
        currentMeshes = [];
        invalidate();
    }

    // Reactive statement to recreate meshes when assemblies change
    $: if (isMounted) {
        assemblies = assemblies;
        meshId = meshId;
        stepMeshPath = stepMeshPath;
        
        // Note: Cancellation is now handled by the centralized cache
        // No need to manually cancel requests here
        
        // Process if we have assemblies and either a stepMeshPath or meshId
        if (assemblies && assemblies.length > 0 && (stepMeshPath || meshId)) {
            console.debug('AssemblyInstances: Calling createInstancedMeshes');
            createInstancedMeshes();
        } else {
            // If assemblies are empty or no brepId/meshId, clean up
            console.debug('AssemblyInstances: Cleaning up - no assemblies or no meshId/brepId');
            currentBrepPath = null;
            cleanupMeshes();
        }
    }

    onMount(() => {
        isMounted = true;
    });

    onDestroy(() => {
        isMounted = false;
        // Note: Cancellation is now handled by the centralized cache
        cleanupMeshes();
    });

</script>
