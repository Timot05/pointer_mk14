<script>
    import { useThrelte } from '@threlte/core'
    import { Vector3, Quaternion, Matrix4, InstancedMesh } from 'three'
    import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
    import { onDestroy } from 'svelte'
    import { cadToThreePos, cadToThreeQuat, toScalarLast } from '../utils/coordinateUtils.js'

    export let url = ''
    export let transforms = [] // Array of { pos, quat } in CAD coords

    const { scene, invalidate } = useThrelte();

    let currentMeshes = [];  // { instancedMesh, nodeMatrix }
    let isMounted = true;
    let loadedUrl = null;
    let cachedGltfNodes = null; // cached geometry/material from loaded GLTF
    let instanceCount = 0;

    async function loadGltfFromUrl(url) {
        const loader = new GLTFLoader();
        return new Promise((resolve, reject) => {
            loader.load(url, resolve, undefined, reject);
        });
    }

    function cleanupMeshes() {
        for (const entry of currentMeshes) {
            if (scene.children.includes(entry.instancedMesh)) {
                scene.remove(entry.instancedMesh);
            }
            entry.instancedMesh.dispose();
        }
        currentMeshes = [];
        invalidate();
    }

    function updateTransforms(transforms) {
        for (const entry of currentMeshes) {
            transforms.forEach((tfm, index) => {
                const pos = cadToThreePos(tfm.pos);
                const quat = cadToThreeQuat(toScalarLast(tfm.quat));
                const position = new Vector3(pos[0], pos[1], pos[2]);
                const quaternion = new Quaternion(quat[0], quat[1], quat[2], quat[3]);

                const baseMatrix = new Matrix4().compose(
                    position,
                    quaternion,
                    new Vector3(1, 1, 1)
                );

                const instanceMatrix = baseMatrix.clone().multiply(entry.nodeMatrix);
                entry.instancedMesh.setMatrixAt(index, instanceMatrix);
            });
            entry.instancedMesh.instanceMatrix.needsUpdate = true;
        }
        invalidate();
    }

    function buildMeshes(gltfNodes, count) {
        cleanupMeshes();
        for (const node of gltfNodes) {
            const mesh = new InstancedMesh(node.geometry, node.material, count);
            scene.add(mesh);
            currentMeshes.push({ instancedMesh: mesh, nodeMatrix: node.nodeMatrix });
        }
        instanceCount = count;
    }

    async function loadGltf(url) {
        try {
            const gltf = await loadGltfFromUrl(url);
            if (!isMounted) return;

            const root = gltf.scene || (gltf.scenes && gltf.scenes[0]);
            if (!root) return;

            root.updateMatrixWorld(true);
            const nodes = [];
            root.traverse((node) => {
                if (!node || !node.isMesh || !node.geometry) return;

                if (node.material) {
                    const materials = Array.isArray(node.material) ? node.material : [node.material];
                    for (const mat of materials) {
                        if (mat && typeof mat === 'object' && 'metalness' in mat) {
                            mat.metalness = 0.0;
                        }
                    }
                }

                nodes.push({
                    geometry: node.geometry,
                    material: node.material,
                    nodeMatrix: node.matrixWorld.clone(),
                });
            });

            cachedGltfNodes = nodes;
            loadedUrl = url;
        } catch (error) {
            console.error('DslMeshInstances: Error loading GLTF:', error);
        }
    }

    $: if (isMounted && url && transforms && transforms.length > 0) {
        if (url !== loadedUrl) {
            // URL changed — load new GLTF, then build meshes and set transforms
            loadGltf(url).then(() => {
                if (!isMounted || !cachedGltfNodes) return;
                buildMeshes(cachedGltfNodes, transforms.length);
                updateTransforms(transforms);
            });
        } else if (cachedGltfNodes) {
            if (transforms.length !== instanceCount) {
                // Instance count changed — need to rebuild InstancedMesh objects
                buildMeshes(cachedGltfNodes, transforms.length);
            }
            updateTransforms(transforms);
        }
    } else if (currentMeshes.length > 0) {
        cleanupMeshes();
        cachedGltfNodes = null;
        loadedUrl = null;
    }

    onDestroy(() => {
        isMounted = false;
        cleanupMeshes();
    });
</script>
