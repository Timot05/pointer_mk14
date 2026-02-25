<script>
    import { T, useThrelte } from '@threlte/core'
    import { OrbitControls, Gizmo, Text, Suspense, useGltf, InstancedMeshes, TransformControls, interactivity, useCursor } from '@threlte/extras'
    import { GLTF } from '@threlte/extras'
    import { cameraPosition as sharedCameraPosition, cameraTarget as sharedCameraTarget } from '../stores/cameraStore.js'
    import { Vector3, Quaternion, Raycaster, Vector2, Matrix4, CylinderGeometry, TorusGeometry, BoxGeometry, MeshBasicMaterial, MeshStandardMaterial } from 'three'
    import { onMount, onDestroy, createEventDispatcher, tick } from 'svelte'
    import Selectable from './Selectable.svelte'
    import AssemblyInstances from './AssemblyInstances.svelte'
    import DslMeshInstances from './DslMeshInstances.svelte'
    import InlineGeometry from './InlineGeometry.svelte'
    import { selectedElement } from '../stores/selectedElementStore';
    import { selectedPointId } from '../stores/selectedPointStore';
    import { threeToCadPos, threeToCadQuat, cadToThreePos, toScalarLast, cadToThreeQuat, getLocationFromCadOrigin } from '../utils/coordinateUtils.js'
    import { transformMode } from '../stores/transformModeStore';
    import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
    import { stepMeshCache } from '../stores/stepMeshCacheStore.js'

    export let points = []
    export let brep = []
    export let assemblies = []
    export let meshes = []
    export let shapes = []
    export let transforms = []
    export let referenceElements = []
    export let positionNodes = []  // From compiled model
    export let operationNodes = []  // From compiled model
    export let nodeMap = new Map()  // For looking up previous nodes
    export let onNodeHover = (node) => {}
    export let onNodeHoverEnd = () => {}
    export let onNodeClick = (node) => {}
    export let selectedNodeIds = new Set()
    export let dslMeshes = []
    export let dslGeometries = []
    export let dark = false
    export let cameraPosition = sharedCameraPosition
    export let cameraTarget = sharedCameraTarget
    export let showNames = false
    export let show3DNames = false

    const dispatch = createEventDispatcher();
	const { scene, invalidate, renderer, camera } = useThrelte();
    
    const IDENTITY = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };

    // Re-render when compiled model nodes change
    $: {
        const _pn = positionNodes;
        const _on = operationNodes;
        invalidate();
    }

    // Terminal operation nodes: not referenced as `previous` by any other node
    $: parentIds = new Set([...positionNodes, ...operationNodes].map(n => n.previous).filter(id => id !== null));
    $: terminalOpNodes = operationNodes.filter(n => !parentIds.has(n.id));
    
    // Enable interactivity
    interactivity();
    const { onPointerEnter, onPointerLeave } = useCursor();
    

    // Shared geometries (created once, reused across all nodes/frames)
    const sharedLinkCylGeo = new CylinderGeometry(0.003, 0.003, 1, 6);
    const sharedHitCylGeo = new CylinderGeometry(0.01, 0.01, 1, 4);
    const sharedTorusGeo = new TorusGeometry(0.020, 0.003, 8, 32);
    const sharedAxisBoxX = new BoxGeometry(...cadToThreePos([0.02, 0.001, 0.001]));
    const sharedAxisBoxY = new BoxGeometry(...cadToThreePos([0.0015, 0.02, 0.001]));
    const sharedAxisBoxZ = new BoxGeometry(...cadToThreePos([0.001, 0.001, 0.02]));

    // Shared materials
    const sharedHitMat = new MeshBasicMaterial({ visible: false });
    const sharedAxisMatR = new MeshStandardMaterial({ color: '#ff0000', emissive: '#ff0000', emissiveIntensity: 0.3 });
    const sharedAxisMatG = new MeshStandardMaterial({ color: '#00ff00', emissive: '#00ff00', emissiveIntensity: 0.3 });
    const sharedAxisMatB = new MeshStandardMaterial({ color: '#0088ff', emissive: '#0088ff', emissiveIntensity: 0.3 });

    // Occlusion epsilon tuning
    const BASE_PICK_OCCLUSION_EPS = 1e-3;
    const MIN_PICK_EPS = 5e-4;
    const MAX_PICK_EPS = 5e-3;

    let center = [0, 0, 0];
    let orbitControls;
    let orbitUserInteracting = false;

    // Sync OrbitControls when camera stores change externally (not from user orbit)
    $: if (orbitControls && $cameraPosition && !orbitUserInteracting) {
        orbitControls.object.position.set(...$cameraPosition);
        orbitControls.target.set(...$cameraTarget);
        orbitControls.update();
        invalidate();
    }

    // Global raw three.js picking: nearest-only across all registered pick targets
    /** @type {Set<{ object: any, onEnter: () => void, onLeave: () => void, onClick: () => void }>} */
    let pickTargets = new Set();
    function handleRegister(e) { pickTargets.add(e.detail); }
    function handleUnregister(e) { pickTargets.delete(e.detail); }

    const raycaster = new Raycaster();
    // Reduce false positives from distant lines/points acting as occluders
    raycaster.params.Line = { ...(raycaster.params.Line || {}), threshold: 0.0005 };
    raycaster.params.Points = { ...(raycaster.params.Points || {}), threshold: 0.0005 };
    /** @type {Set<any>} */
    const occluderRoots = new Set();
    const mouseNdc = new Vector2();
    let currentHover = null;

    function computeOcclusionEpsilon() {
        /** @type {import('three').PerspectiveCamera | undefined} */
        const camObj = /** @type {any} */ (camera?.current);
        if (!camObj) return BASE_PICK_OCCLUSION_EPS;
        // Scale by FOV and distance to the current orbit target (center)
        const fovFactor = (typeof camObj.fov === 'number' ? camObj.fov : 60) / 60;
        const camPos = new Vector3();
        camObj.getWorldPosition(camPos);
        const target = new Vector3(center[0] || 0, center[1] || 0, center[2] || 0);
        const distToCenter = camPos.distanceTo(target) || 1;
        const distFactor = Math.min(Math.max(distToCenter, 0.5), 3);
        const eps = BASE_PICK_OCCLUSION_EPS * fovFactor * distFactor;
        return Math.min(Math.max(eps, MIN_PICK_EPS), MAX_PICK_EPS);
    }

    // Occluder roots are managed directly in this component (no events)

    function updateMouseFromEvent(evt) {
        const el = renderer?.domElement;
        if (!el) return false;
        const rect = el.getBoundingClientRect();
        const x = (evt.clientX - rect.left) / rect.width;
        const y = (evt.clientY - rect.top) / rect.height;
        mouseNdc.set(x * 2 - 1, -(y * 2 - 1));
        return true;
    }

    function mapObjectToPickTarget(obj) {
        if (!obj) return null;
        // Exact match
        const direct = Array.from(pickTargets).find(t => t.object === obj) || null;
        if (direct) return direct;
        // Walk up to find a registered pickTarget ancestor
        let o = obj.parent;
        while (o) {
            if (o.userData?.__pickTarget) {
                const t = Array.from(pickTargets).find(pt => pt.object === o) || null;
                if (t) return t;
            }
            o = o.parent;
        }
        return null;
    }

    function nearestOccluderDistance() {
        if (occluderRoots.size === 0) return Infinity;
        const roots = Array.from(occluderRoots);
        const hits = raycaster.intersectObjects(roots, true);
        return hits[0]?.distance ?? Infinity;
    }

    function resolvePickAtMouse() {
        const pickObjects = Array.from(pickTargets).map(t => t.object).filter(Boolean);
        if (pickObjects.length === 0) return null;
        raycaster.setFromCamera(mouseNdc, camera.current);
        const pickHits = raycaster.intersectObjects(pickObjects, false);
        if (!pickHits || pickHits.length === 0) return null;
        const occluderDist = nearestOccluderDistance();
        const EPS = computeOcclusionEpsilon();
        for (const h of pickHits) {
            const target = mapObjectToPickTarget(h.object);
            if (!target) continue;
            if (h.distance <= occluderDist + EPS) {
                return target;
            }
        }
        return null;
    }

    function pick(evt) {
        if (!updateMouseFromEvent(evt) || !camera?.current) return;
        const next = resolvePickAtMouse();
        if (currentHover !== next) {
            if (currentHover) currentHover.onLeave?.();
            currentHover = next;
            if (currentHover) currentHover.onEnter?.();
        }
    }

	function click(evt) {
        if (!updateMouseFromEvent(evt) || !camera?.current) return;
        const target = resolvePickAtMouse() || currentHover;
        if (target) target.onClick?.();
    }

	// Utility: project a world position to screen (CSS pixels) relative to the canvas
	function projectWorldToScreenPx(world) {
		const camObj = /** @type {import('three').PerspectiveCamera | undefined} */ (camera?.current);
		const el = renderer?.domElement;
		if (!camObj || !el) return null;
		camObj.updateMatrixWorld();
		const rect = el.getBoundingClientRect();
		const v = new Vector3(world[0] || 0, world[1] || 0, world[2] || 0);
		v.project(camObj);
		const x = (v.x * 0.5 + 0.5) * rect.width;
		const y = (-v.y * 0.5 + 0.5) * rect.height;
		return { x, y };
	}

	let hoveredPointRef = null;
	let hoveredPointId = null;
	let hoveredPointTag = null;
	function updateHoveredTooltipPosition() {
		if (!hoveredPointRef) return;
		const world = new Vector3();
		hoveredPointRef.getWorldPosition(world);
		const sp = projectWorldToScreenPx([world.x, world.y, world.z]);
		if (sp) {
			dispatch('pointHoverMove', { id: hoveredPointId, tag: hoveredPointTag, x: sp.x, y: sp.y });
		}
	}

	function updateAllPointLabels() {
		if (!showNames) return;
		const labels = [];
		for (const p of points || []) {
			if (!p?.tag) continue;
			const ref = pointRefs[p.id];
			if (!ref || !ref.getWorldPosition) continue;
			const world = new Vector3();
			ref.getWorldPosition(world);
			const sp = projectWorldToScreenPx([world.x, world.y, world.z]);
			if (sp) labels.push({ id: p.id, tag: p.tag, x: sp.x, y: sp.y });
		}
		dispatch('pointLabels', { labels });
	}

    onMount(() => {
        const el = renderer?.domElement;
        if (!el) return;
        el.addEventListener('pointermove', pick, { passive: true });
        // Click only; listen on window capture to ensure we always receive it
        window.addEventListener('click', click, { capture: true, passive: true });
        window.addEventListener('register-pick-target', handleRegister);
        window.addEventListener('unregister-pick-target', handleUnregister);
        // Keep tooltip in sync on resize and raf
        const onResize = () => { updateHoveredTooltipPosition(); updateAllPointLabels(); };
        window.addEventListener('resize', onResize);
        let rafId;
        const loop = () => { updateHoveredTooltipPosition(); updateAllPointLabels(); billboardRotationRings(); rafId = requestAnimationFrame(loop); };
        rafId = requestAnimationFrame(loop);
        return () => {
            window.removeEventListener('resize', onResize);
            if (rafId) cancelAnimationFrame(rafId);
        };
    });

    onDestroy(() => {
        const el = renderer?.domElement;
        if (!el) return;
        el.removeEventListener('pointermove', pick);
        window.removeEventListener('click', click, { capture: true });
        window.removeEventListener('register-pick-target', handleRegister);
        window.removeEventListener('unregister-pick-target', handleUnregister);
    });

    // Store loaded meshes for each brep by cache key (now always stepMeshPath when loaded)
    let brepMeshes = {}; // key: brep.stepMeshPath

    // Helper function to properly dispose of a brep mesh and its children
    function disposeBrepMesh(mesh) {
        if (scene.children.includes(mesh)) {
            scene.remove(mesh);
        }
        // Properly dispose of materials and geometries
        if (mesh.traverse) {
            mesh.traverse((child) => {
                if (child.geometry) {
                    child.geometry.dispose();
                }
                if (child.material) {
                    if (Array.isArray(child.material)) {
                        child.material.forEach(material => material.dispose());
                    } else {
                        child.material.dispose();
                    }
                }
            });
        }
        // Unmark occluder root if present (local and via event for external listeners)
        if (mesh?.userData?.__occluder) {
            occluderRoots.delete(mesh);
            //window.dispatchEvent(new CustomEvent('unregister-occluder-root', { detail: { object: mesh } }));
        }
    }

    // Deduplicate meshes by path
    $: uniqueMeshes = meshes ? Array.from(new Map(meshes.map(mesh => [mesh.path, mesh])).values()) : []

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

    function getBrepCacheKey(brepItem) {
        // Use stepMeshPath when available and loaded; otherwise undefined to skip
        if (brepItem && brepItem.loaded === true && typeof brepItem.stepMeshPath === 'string' && brepItem.stepMeshPath.length > 0) {
            return brepItem.stepMeshPath;
        }
        return undefined;
    }

    async function loadBrepMesh(cacheKey, buffer) {
        try {
            const gltf = await loadGltfFromData(buffer.buffer);
            const root = gltf.scene || (gltf.scenes && gltf.scenes[0]);
            if (!root) {
                throw new Error('Parsed GLTF has no scene root');
            }
            
            // Clean up existing mesh for this brep
            const key = String(cacheKey);
            if (brepMeshes[key]) {
                disposeBrepMesh(brepMeshes[key]);
            }
            
            // Set material properties on all mesh nodes recursively
            root.traverse((node) => {
                if (node && node.isMesh && node.material) {
                    const materials = Array.isArray(node.material) ? node.material : [node.material];
                    for (const mat of materials) {
                        if (mat && typeof mat === 'object' && 'metalness' in mat) {
                            mat.metalness = 0.0;
                        }
                    }
                }
            });
            
            // Add the new mesh to scene with proper transform
            root.rotation.x = -Math.PI / 2; // Rotate the model around Y-axis
            scene.add(root);
            // Register as occluder root directly
            root.userData = root.userData || {};
            root.userData.__occluder = true;
            occluderRoots.add(root);
            brepMeshes[key] = root;
            invalidate();
            
            console.debug(`Loaded brep mesh for key ${key}`);
        } catch (error) {
            console.error(`Error loading brep mesh for key ${cacheKey}:`, error);
        }
    }

    async function processBrepFileForScene(brepItem) {
        try {
            const cacheKey = getBrepCacheKey(brepItem);
            if (!cacheKey) return;
            console.debug(`Scene: Loading brep by path (key: ${cacheKey}) via centralized cache`);
            // Use centralized cache to get GLB data by path
            const buffer = await stepMeshCache.getGlbData(cacheKey);
            await loadBrepMesh(cacheKey, buffer);
        } catch (error) {
            console.error(`Error processing brep file for stepMeshPath:`, error);
        }
    }

    // Process brep files when they change
    function reconcileBreps(uniqueBreps) {
        const presentKeys = new Set(uniqueBreps.map(b => String(getBrepCacheKey(b))));
        // Load missing
        for (const brepItem of uniqueBreps) {
            const key = String(getBrepCacheKey(brepItem));
            if (!brepMeshes[key]) {
                processBrepFileForScene(brepItem);
            }
        }
        // Remove stale
        for (const existingId of Object.keys(brepMeshes)) {
            if (!presentKeys.has(existingId)) {
                const mesh = brepMeshes[existingId];
                if (mesh) {
                    disposeBrepMesh(mesh);
                }
                delete brepMeshes[existingId];
            }
        }
        invalidate();
    }

    $: if (brep && brep.length > 0) {
        // Only consider loaded breps that have a stepMeshPath
        const readyBreps = brep.filter(b => b && b.loaded === true && typeof b.stepMeshPath === 'string' && b.stepMeshPath.length > 0);
        // Deduplicate by stepMeshPath
        const uniqueBreps = Array.from(new Map(readyBreps.map(b => [getBrepCacheKey(b), b])).values());
        reconcileBreps(uniqueBreps);
    }

    function clearBreps() {
        Object.values(brepMeshes).forEach(mesh => {
            disposeBrepMesh(mesh);
        });
        brepMeshes = {};
        invalidate();
    }

    // Remove brep meshes when brep array becomes empty
    $: if (!brep || brep.length === 0) {
        clearBreps();
    }

    function handleSelectableClick(event) {
        dispatch('selectableClick', event.detail);
    }

    // Create a stable string from objects by sorting keys recursively
    function stableStringify(value) {
        if (value === null || typeof value !== 'object') {
            return JSON.stringify(value);
        }
        if (Array.isArray(value)) {
            return '[' + value.map((item) => stableStringify(item)).join(',') + ']';
        }
        const keys = Object.keys(value).sort();
        const parts = keys.map((key) => JSON.stringify(key) + ':' + stableStringify(value[key]));
        return '{' + parts.join(',') + '}';
    }

    // Dedupe selectables within a single brep entry by transform + parameters (ignore name/tag)
    function dedupeSelectables(selectables) {
        if (!Array.isArray(selectables) || selectables.length === 0) return [];
        const seen = new Set();
        const unique = [];
        for (const s of selectables) {
            const key = stableStringify({
                transform: {
                    pos: s?.transform?.pos,
                    quat: s?.transform?.quat
                },
                parameters: s?.parameters ?? null
            });
            if (!seen.has(key)) {
                seen.add(key);
                unique.push(s);
            }
        }
        return unique;
    }

    let hoveredNodeId = null;

    // Billboard rotation rings: store refs, update orientation in RAF loop
    let rotationRingRefs = {};

    function billboardRotationRings() {
        const cam = camera?.current;
        if (!cam) return;
        for (const ref of Object.values(rotationRingRefs)) {
            if (ref) ref.quaternion.copy(cam.quaternion);
        }
    }

    /**
     * Compute midpoint, height, and quaternion for a cylinder connecting two points.
     * Three.js CylinderGeometry is Y-axis aligned, so we rotate Y-up to the direction.
     */
    /**
     * @param {number[]} a
     * @param {number[]} b
     * @returns {{ position: [number,number,number], height: number, quaternion: [number,number,number,number] } | null}
     */
    function cylinderBetween(a, b) {
        const va = new Vector3(a[0], a[1], a[2]);
        const vb = new Vector3(b[0], b[1], b[2]);
        const mid = new Vector3().addVectors(va, vb).multiplyScalar(0.5);
        const dir = new Vector3().subVectors(vb, va);
        const height = dir.length();
        if (height < 1e-9) return null;
        dir.normalize();
        const quat = new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), dir);
        return {
            position: /** @type {[number,number,number]} */ (mid.toArray()),
            height,
            quaternion: /** @type {[number,number,number,number]} */ ([quat.x, quat.y, quat.z, quat.w]),
        };
    }

    $: dist = Math.sqrt(
        Math.pow($cameraPosition[0] - $cameraTarget[0], 2) +
        Math.pow($cameraPosition[1] - $cameraTarget[1], 2) +
        Math.pow($cameraPosition[2] - $cameraTarget[2], 2)
    )

    $: uniformScale = Math.min(1, dist * 4)
    $: inverseUniformScale = 1 / Math.max(uniformScale || 0, 1e-4)

    // Keep refs to point groups by id for screen-projection tooltip
    let pointRefs = {};

    let meshRefs = {}; // dict of element id -> mesh ref

    // Poll selected element position every 500ms
    let positionInterval;

    // check if the mode is defined ortherwise default to translate
    // check if string and if one of the three options
    $: controlMode = $transformMode || "translate";
    
    // definitely a hack but couldn't get the onChange event to work
    $: if ($selectedElement && meshRefs[$selectedElement.data?.id] && $selectedElement.data._type === "transform") {
        // Clear existing interval
        if (positionInterval) {
            clearInterval(positionInterval);
        }
        
        // Start polling position
        positionInterval = setInterval(async () => {
            const mesh = meshRefs[$selectedElement.data.id];
            if (mesh) {
                const pos = new Vector3();
                const quat = new Quaternion();
                mesh.getWorldPosition(pos);
                mesh.getWorldQuaternion(quat);
                
                const currentPos = threeToCadPos(pos.toArray());
                const currentQuat = threeToCadQuat([quat.x, quat.y, quat.z, quat.w]);
                
                // Send update to backend
                try {
                    const response = await fetch('http://localhost:2011/edit', {
                        method: 'POST',
                        headers: {
                            'Content-Type': 'application/json'
                        },
                        body: JSON.stringify({
                            elementId: $selectedElement.data.id,
                            transform: {
                                pos: currentPos,
                                quat: currentQuat
                            }
                        })
                    });
                    
                    if (response.ok) {
                        // console.log('Transform updated successfully for element:', $selectedElement.data.id);
                    } else {
                        console.error('Failed to update transform:', response.status, response.statusText);
                    }
                } catch (error) {
                    console.error('Error sending transform update:', error);
                }
            }
        }, 100);
    } else if (positionInterval) {
        // Clear interval if no element is selected
        clearInterval(positionInterval);
        positionInterval = null;
    }

    // Cleanup on component destroy
    onDestroy(() => {
        if (positionInterval) {
            clearInterval(positionInterval);
        }
        // Clean up brep meshes
        Object.values(brepMeshes).forEach(mesh => {
            disposeBrepMesh(mesh);
        });
    });

    // Removed reactive tick that could cause update loops


</script>

<!-- Camera -->
<T.PerspectiveCamera
    makeDefault 
    position={$cameraPosition}
    fov={60}
    near={0.0001}
    far={1000}
>
    <OrbitControls
        bind:ref={orbitControls}
        maxDistance={100}
        minDistance={0.01}
        target={$cameraTarget}
        onchange={(event) => {
            center = event.target.target.toArray();
            orbitUserInteracting = true;
            cameraPosition.set(event.target.object.position.toArray());
            cameraTarget.set(event.target.target.toArray());
            orbitUserInteracting = false;
            // Update tooltip pos when orbiting while hovering a point
            updateHoveredTooltipPosition();
        }}
    >
        <Gizmo 
            type="cube"
            placement="bottom-right"
            size={100}
            offset={{
                bottom: 25,
                right: 25
            }}
            
        />
    </OrbitControls>
</T.PerspectiveCamera>

<!-- Background -->
<T.Color attach="background" args={[dark ? "#1a1b23" : "#E8E4D8"]} />

<!-- Lights -->
<T.AmbientLight intensity={0.45} />
<T.DirectionalLight intensity={0.7} position={[2, 2, 2]} />


<!-- New Selectables Structure with Categories and Holes -->
{#if brep}
    {#each brep as b}
        {@const dedupedSelectables = dedupeSelectables(b.selectables)}
        {#each dedupedSelectables as s}
            {@const holeName = `${s.tag}`}
            {@const transformed = {
                position: cadToThreePos(s.transform.pos),
                quaternion: cadToThreeQuat(toScalarLast(s.transform.quat))
            }}
            {@const parameters= s.parameters}
            <Selectable 
                transform={transformed}
                name={holeName}
                parameters={parameters}
                on:selectableClick={handleSelectableClick}
            />
        {/each}
    {/each}
{/if}


<!-- Meshes -->
<!-- notice that we request the standard origin here, not the user defined one -->
{#each uniqueMeshes as mesh}
    {@const meshUrl = `http://localhost:2011/mesh?id=${mesh.id}`}
    {@const location = getLocationFromCadOrigin(cadToThreePos(mesh.origin.pos), cadToThreeQuat(toScalarLast(mesh.origin.quat)))}
    <Suspense>
        <GLTF 
            url={meshUrl}
            position={location.position}
            quaternion={location.quaternion.toArray()}
            scale={[1, 1, 1]}
        />
    </Suspense>
{/each}

<!-- DSL Mesh Attachments (grouped by URL, instanced) -->
{#each Array.from(new Set(dslMeshes.map(m => m.url))) as url}
    {@const meshesForUrl = dslMeshes.filter(m => m.url === url)}
    {@const tfms = meshesForUrl
        .map(m => nodeMap.get(m.node_id))
        .filter(Boolean)
        .map(node => node.transform)}
    {#if tfms.length > 0}
        <DslMeshInstances {url} transforms={tfms} />
    {/if}
{/each}

<!-- DSL Inline Geometries (SDF shapes meshed server-side) -->
{#each dslGeometries as geom}
    {@const node = nodeMap.get(geom.node_id)}
    {#if node}
        <InlineGeometry vertices={geom.vertices} triangles={geom.triangles} transform={node.transform} />
    {/if}
{/each}

<!-- Assemblies using InstancedMeshes -->
{#if assemblies && Array.isArray(assemblies) && assemblies.length > 0}
    {@const meshAssemblies = assemblies.filter(a => a.meshId)}
    {@const brepAssemblies = assemblies.filter(a => a.brepId && a.brepPath)}
    
    <!-- Group mesh assemblies by path and origin -->
    {#each Array.from(new Set(meshAssemblies.map(a => JSON.stringify({meshPath: a.meshPath, origin: a.meshOrigin || IDENTITY})).filter(Boolean))) as groupKey}
        {@const groupData = JSON.parse(groupKey)}
        {@const assembliesWithSamePathAndOrigin = meshAssemblies.filter(a => 
            a.meshPath === groupData.meshPath && 
            JSON.stringify(a.meshOrigin || IDENTITY) === JSON.stringify(groupData.origin)
        )}
        {@const firstAssembly = assembliesWithSamePathAndOrigin[0]}
        {#if firstAssembly && firstAssembly.meshId && typeof firstAssembly.meshId === 'string' && firstAssembly.meshId.trim() !== ''}
            <AssemblyInstances 
                assemblies={assembliesWithSamePathAndOrigin}
                meshId={firstAssembly.meshId}
                stepMeshPath=''
                origin={firstAssembly.meshOrigin || IDENTITY}
            />
        {/if}
    {/each}

    <!-- Group brep assemblies by brepPath and origin (for instancing). Lookup stepMeshPath from matching brep by id. -->
    {#each Array.from(new Set(brepAssemblies.map(a => JSON.stringify({brepPath: a.brepPath, origin: a.brepOrigin || IDENTITY})).filter(Boolean))) as groupKey}
        {@const groupData = JSON.parse(groupKey)}
        {@const assembliesWithSamePathAndOrigin = brepAssemblies.filter(a => 
            a.brepPath === groupData.brepPath && 
            JSON.stringify(a.brepOrigin || IDENTITY) === JSON.stringify(groupData.origin)
        )}
        {@const firstAssembly = assembliesWithSamePathAndOrigin[0]}
        {#if firstAssembly && firstAssembly.loaded === true && typeof firstAssembly.stepMeshPath === 'string' && firstAssembly.stepMeshPath.trim() !== ''}
            <AssemblyInstances 
                assemblies={assembliesWithSamePathAndOrigin}
                meshId=''
                stepMeshPath={firstAssembly.stepMeshPath}
                origin={firstAssembly.brepOrigin || IDENTITY}
            />
        {/if}
    {/each}
{/if}

<!-- Shapes -->
{#each shapes as shape}
    {#if shape.shapeType === 'box'}
        <T.Mesh 
            position={cadToThreePos(shape.transform.pos)}
            quaternion={cadToThreeQuat(toScalarLast(shape.transform.quat))}
            bind:ref={meshRefs[shape.id]}
        >
            <T.BoxGeometry 
                args={[
                    shape.dimension[0], 
                    shape.dimension[2], // inverted because of cad to three rotation
                    shape.dimension[1]
                ]} 
            />
            <T.MeshStandardMaterial color={shape.color} transparent opacity={1} />
        </T.Mesh>
    {:else if shape.shapeType === 'sphere'}
        <T.Mesh 
            position={cadToThreePos(shape.transform.pos)}
            quaternion={cadToThreeQuat(toScalarLast(shape.transform.quat))}
            bind:ref={meshRefs[shape.id]}
        >
            <T.SphereGeometry 
                args={[
                    shape.dimension[0] || 0.01, 
                    16, 
                    16
                ]} 
            />
            <T.MeshStandardMaterial color={shape.color} transparent opacity={1} />
        </T.Mesh>
    {:else if shape.shapeType === 'cylinder'}
        <T.Mesh 
            position={cadToThreePos(shape.transform.pos)}
            quaternion={cadToThreeQuat(toScalarLast(shape.transform.quat))}
            bind:ref={meshRefs[shape.id]}
        >
            <T.CylinderGeometry 
                args={[
                    shape.dimension[0] || 0.01, 
                    shape.dimension[0] || 0.01, 
                    shape.dimension[2] || 0.02, 
                    16
                ]} 
            />
            <T.MeshStandardMaterial color={shape.color} transparent opacity={1} />
        </T.Mesh>
    {:else if shape.shapeType === 'cone'}
        <T.Mesh 
            position={cadToThreePos(shape.transform.pos)}
            quaternion={cadToThreeQuat(toScalarLast(shape.transform.quat))}
            bind:ref={meshRefs[shape.id]}
        >
            <T.ConeGeometry 
                args={[
                    shape.dimension[0] || 0.01, 
                    shape.dimension[1] || 0.02, 
                    16
                ]} 
            />
            <T.MeshStandardMaterial color={shape.color} transparent opacity={1} />
        </T.Mesh>
    {:else}
        <T.Mesh 
            position={cadToThreePos(shape.transform.pos)}
            quaternion={cadToThreeQuat(toScalarLast(shape.transform.quat))}
            bind:ref={meshRefs[shape.id]}
        >
            <T.BoxGeometry args={[0.01, 0.01, 0.01]} />
            <T.MeshStandardMaterial color={shape.color} transparent opacity={1} />
        </T.Mesh>
    {/if}
{/each}

<!-- Planes -->
<!-- {#each referenceElements as referenceElement}
    <T.Mesh 
        position={cadToThreePos(referenceElement.transform.pos)}
        quaternion={cadToThreeQuat(toScalarLast(referenceElement.transform.quat))}
        bind:ref={meshRefs[referenceElement.id]}
    >
        <T.PlaneGeometry 
            args={[
                0.05, 
                0.05
            ]} 
        />
        <T.MeshStandardMaterial 
            color={referenceElement.color || "#4444ff"} 
            transparent 
            opacity={referenceElement.opacity || 0.9}
            side={DoubleSide}
        />
    </T.Mesh>
{/each} -->

<!-- Points -->
 <!-- TODO: there might or might not be a rotation to apply here -->
{#each points as point}
    <T.Group 
        position={/** @type {[number, number, number]} */ (cadToThreePos(point.transform.pos))}
        quaternion={/** @type {[number, number, number, number]} */ (cadToThreeQuat(toScalarLast(point.transform.quat)))}
        scale={[uniformScale, uniformScale, uniformScale]}
        bind:ref={pointRefs[point.id]}
        onclick={() => {
            console.log('Point clicked:', point);
            // Store the selected point ID
            selectedPointId.set(point.id);
            // Also notify parent for opening details pane
            dispatch('pointClick', { id: point.id, tag: point.tag });
        }}
        onpointerenter={() => {
            onPointerEnter();
            console.log('Point hovered:', point);
            // Track hovered point and dispatch hover with screen coords
            hoveredPointRef = pointRefs[point.id];
            hoveredPointId = point.id;
            hoveredPointTag = point.tag;
            updateHoveredTooltipPosition();
            const pos = new Vector3();
            hoveredPointRef?.getWorldPosition(pos);
            const sp = projectWorldToScreenPx([pos.x, pos.y, pos.z]);
            if (sp) dispatch('pointHover', { id: point.id, tag: point.tag, x: sp.x, y: sp.y });
        }}
        onpointerleave={() => {
            onPointerLeave();
            console.log('Point unhovered:', point);
            hoveredPointRef = null;
            hoveredPointId = null;
            hoveredPointTag = null;
            dispatch('pointHoverEnd');
        }}
    >
        {@const isHovered = hoveredPointId === point.id}
        <T.Mesh position={cadToThreePos([0.01, 0, 0])}>
            <T.BoxGeometry args={cadToThreePos([0.02, 0.001, 0.001])} />
            <T.MeshStandardMaterial color={isHovered ? '#ff8c00' : '#ff0000'} emissive="#ff0000" emissiveIntensity={0.3} />
        </T.Mesh>
        
        <T.Mesh position={cadToThreePos([0, 0.01, 0])}>
            <T.BoxGeometry args={cadToThreePos([0.0015, 0.02, 0.001])} />
            <T.MeshStandardMaterial color={isHovered ? '#ff8c00' : '#00ff00'} emissive="#00ff00" emissiveIntensity={0.3} />
        </T.Mesh>
        
        <T.Mesh position={cadToThreePos([0, 0, 0.01])}>
            <T.BoxGeometry args={cadToThreePos([0.001, 0.001, 0.02])} />
            <T.MeshStandardMaterial color={isHovered ? '#ff8c00' : '#0088ff'} emissive="#0088ff" emissiveIntensity={0.3} />
        </T.Mesh>

        {#if show3DNames && showNames && point?.tag}
            <Text 
                position={cadToThreePos([0.013, 0.011, 0])}
                scale={[inverseUniformScale * 0.32, inverseUniformScale * 0.32, inverseUniformScale * 0.32]}
                fontSize={0.012}
                color="#111111"
                outlineWidth={0}
                anchorX="left"
                anchorY="bottom"
                billboard={true}
                depthTest={false}
                renderOrder={9999}
                text={String(point.tag)}
            />
        {/if}
    </T.Group>
    
    {#if point.prevTransform}
        {@const prevPos = cadToThreePos(point.prevTransform.pos)}
        {@const currentPos = cadToThreePos(point.transform.pos)}
        <T.Line key={`line-${point.id || Math.random()}`}>
            <T.BufferGeometry dispose={false}>
                <T.Float32BufferAttribute 
                    attach="attributes.position"
                    detach="attributes.position"
                    args={[
                        [
                            prevPos[0], prevPos[1], prevPos[2],
                            currentPos[0], currentPos[1], currentPos[2]
                        ], 
                        3
                    ]} 
                />
            </T.BufferGeometry>
            <T.LineBasicMaterial color={dark ? "#80BE8C" : "#aaaaaa"} linewidth={10}  />
        </T.Line>
    {/if}
{/each}

{#each transforms as tfm}
    <T.Group
        position={cadToThreePos(tfm.transform.pos)}
        quaternion={cadToThreeQuat(toScalarLast(tfm.transform.quat))}
        scale={[uniformScale, uniformScale, uniformScale]}
        bind:ref={meshRefs[tfm.id]}
    >
        <T.Mesh position={cadToThreePos([0.005, 0, 0])}>
            <T.BoxGeometry args={cadToThreePos([0.01, 0.0003, 0.0003])} />
            <T.MeshStandardMaterial color="blue" />
        </T.Mesh>

        <T.Mesh position={cadToThreePos([0, 0.005, 0])}>
            <T.BoxGeometry args={cadToThreePos([0.0003, 0.01, 0.0003])} />
            <T.MeshStandardMaterial color="blue" />
        </T.Mesh>

        <T.Mesh position={cadToThreePos([0, 0, 0.005])}>
            <T.BoxGeometry args={cadToThreePos([0.0003, 0.0003, 0.01])} />
            <T.MeshStandardMaterial color="blue" />
        </T.Mesh>
    </T.Group>
{/each}

<!-- Compiled Model: Position Nodes (axis systems) -->
{#each positionNodes as node (node.id)}
    {@const pos = cadToThreePos(node.transform.pos)}
    {@const quat = cadToThreeQuat(toScalarLast(node.transform.quat))}
    <T.Group
        position={pos}
        quaternion={quat}
        scale={[uniformScale, uniformScale, uniformScale]}
        onpointerenter={() => onNodeHover(node)}
        onpointerleave={() => onNodeHoverEnd()}
    >
        <T.Mesh position={cadToThreePos([0.01, 0, 0])} geometry={sharedAxisBoxX} material={sharedAxisMatR} />
        <T.Mesh position={cadToThreePos([0, 0.01, 0])} geometry={sharedAxisBoxY} material={sharedAxisMatG} />
        <T.Mesh position={cadToThreePos([0, 0, 0.01])} geometry={sharedAxisBoxZ} material={sharedAxisMatB} />
        {#if show3DNames && showNames && node.name}
            <Text
                position={cadToThreePos([0.013, 0.011, 0])}
                scale={[inverseUniformScale * 0.32, inverseUniformScale * 0.32, inverseUniformScale * 0.32]}
                fontSize={0.012}
                color="#ffffff"
                outlineWidth={0}
                anchorX="left"
                anchorY="bottom"
                billboard={true}
                depthTest={false}
                renderOrder={9999}
                text={String(node.name)}
            />
        {/if}
    </T.Group>
{/each}

<!-- Compiled Model: Operation Nodes -->
{#each operationNodes as node (node.id)}
    {@const currentPos = cadToThreePos(node.transform.pos)}
    {@const prevNode = node.previous !== null ? nodeMap.get(node.previous) : null}
    {@const isHovered = hoveredNodeId === node.id}
    {@const isSelected = selectedNodeIds.has(node.id)}
    {@const baseColor = isSelected ? '#9ACD32' : isHovered ? (dark ? '#b8e6b8' : '#ffd54f') : (dark ? '#80BE8C' : '#ffaa00')}
    {@const emissiveIntensity = isSelected ? 0.5 : isHovered ? 0.5 : 0.2}
    {@const isRotation = node.node_type.includes('rot')}

    {#if node.arc_points && node.arc_points.length > 1}
        {#each node.arc_points as pt, i}
            {#if i > 0}
                {@const seg = cylinderBetween(cadToThreePos(node.arc_points[i-1]), cadToThreePos(pt))}
                {#if seg}
                    <T.Mesh
                        position={seg.position}
                        quaternion={seg.quaternion}
                        scale={[dist, seg.height, dist]}
                        geometry={sharedLinkCylGeo}
                    >
                        <T.MeshBasicMaterial color={baseColor} />
                    </T.Mesh>
                {/if}
            {/if}
        {/each}
    {:else if prevNode}
        {@const prevPos = cadToThreePos(prevNode.transform.pos)}
        {@const cyl = cylinderBetween(prevPos, currentPos)}
        {#if cyl}
            <!-- Thin cylinder as visible "line" (unit geo scaled by height) -->
            <T.Mesh
                position={cyl.position}
                quaternion={cyl.quaternion}
                scale={[dist, cyl.height, dist]}
                geometry={sharedLinkCylGeo}
            >
                <T.MeshBasicMaterial color={baseColor} />
            </T.Mesh>
            <!-- Invisible wider cylinder for hit detection -->
            <T.Mesh
                position={cyl.position}
                quaternion={cyl.quaternion}
                scale={[dist, cyl.height, dist]}
                geometry={sharedHitCylGeo}
                material={sharedHitMat}
                onpointerenter={() => { hoveredNodeId = node.id; onNodeHover(node); }}
                onpointerleave={() => { hoveredNodeId = null; onNodeHoverEnd(); }}
                onclick={(e) => { e.stopPropagation(); onNodeClick(node); }}
            />
        {/if}
    {/if}

    <!-- Ring for rotation nodes (billboarded via RAF loop) -->
    {#if isRotation}
        <T.Mesh
            position={currentPos}
            scale={[dist, dist, dist]}
            geometry={sharedTorusGeo}
            bind:ref={rotationRingRefs[node.id]}
            onpointerenter={() => { hoveredNodeId = node.id; onNodeHover(node); }}
            onpointerleave={() => { hoveredNodeId = null; onNodeHoverEnd(); }}
            onclick={(e) => { e.stopPropagation(); onNodeClick(node); }}
        >
            <T.MeshBasicMaterial color={baseColor} />
        </T.Mesh>
    {/if}

    <!-- Label if node has a name -->
    {#if show3DNames && showNames && node.name}
        <T.Group position={currentPos} scale={[uniformScale, uniformScale, uniformScale]}>
            <Text
                position={cadToThreePos([0.008, 0.008, 0])}
                scale={[inverseUniformScale * 0.28, inverseUniformScale * 0.28, inverseUniformScale * 0.28]}
                fontSize={0.01}
                color="#ffcc00"
                outlineWidth={0}
                anchorX="left"
                anchorY="bottom"
                billboard={true}
                depthTest={false}
                renderOrder={9999}
                text={String(node.name)}
            />
        </T.Group>
    {/if}
{/each}

<!-- Axis gizmos at terminal operation nodes -->
{#each terminalOpNodes as node (node.id)}
    {@const pos = cadToThreePos(node.transform.pos)}
    {@const quat = cadToThreeQuat(toScalarLast(node.transform.quat))}
    <T.Group position={pos} quaternion={quat} scale={[uniformScale, uniformScale, uniformScale]}>
        <T.Mesh position={cadToThreePos([0.01, 0, 0])} geometry={sharedAxisBoxX} material={sharedAxisMatR} />
        <T.Mesh position={cadToThreePos([0, 0.01, 0])} geometry={sharedAxisBoxY} material={sharedAxisMatG} />
        <T.Mesh position={cadToThreePos([0, 0, 0.01])} geometry={sharedAxisBoxZ} material={sharedAxisMatB} />
    </T.Group>
{/each}

<!-- Origin Axes -->
<T.Group
    scale={[uniformScale, uniformScale, uniformScale]}
>
    <!-- X axis (CAD) = Y axis (THREE.js) - Red -->
    <T.Mesh position={cadToThreePos([0.02, 0, 0])}>
        <T.BoxGeometry args={cadToThreePos([0.04, 0.001, 0.001])} />
        <T.MeshStandardMaterial color="red" />
    </T.Mesh>

    <!-- Y axis (CAD) = Z axis (THREE.js) - Green -->
    <T.Mesh position={cadToThreePos([0, 0.02, 0])}>
        <T.BoxGeometry args={cadToThreePos([0.001, 0.04, 0.001])} />
        <T.MeshStandardMaterial color="green" />
    </T.Mesh>

    <!-- Z axis (CAD) = X axis (THREE.js) - Blue -->
    <T.Mesh position={cadToThreePos([0, 0, 0.02])}>
        <T.BoxGeometry args={cadToThreePos([0.001, 0.001, 0.04])} />
        <T.MeshStandardMaterial color="blue" />
    </T.Mesh>
</T.Group>


{#if $selectedElement && meshRefs[$selectedElement.data?.id]}
    <TransformControls 
        object={meshRefs[$selectedElement.data.id]}
        mode={controlMode}
    />
{/if}
