<script>
    import { T, useThrelte } from '@threlte/core'
    import * as THREE from 'three'
    import { Line2 } from 'three/examples/jsm/lines/Line2.js'
    import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js'
    import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js'
    import { Vector2 } from 'three'
    import { onMount, onDestroy } from 'svelte'
    import Scene from './Scene.svelte'
    import { createEventDispatcher } from 'svelte'
    import { threeToCadPos, threeToCadQuat } from '../utils/coordinateUtils.js'

    const dispatch = createEventDispatcher()
    const { camera, renderer } = useThrelte()

    export let transform = { position: [0, 0, 0], quaternion: [1, 0, 0, 0] }
    export let name = ""
    export let parameters = { radius: 0, isClosed: false, uFirst: 0, uLast: 0 }

    // Local toggle for closed-circle picking: 'edge' (default) or 'disc'.
    // Change this value to 'disc' to restore previous behavior.
    /** @type {string} */
    let CLOSED_CIRCLE_PICK_MODE = 'edge'

    const POINT_SIZE = 0.0005;

    let isHovered = false;

    $: color = isHovered ? '#fe3d00' : '#ffffff';
    $: opacity = 1.0;
    // Keep a constant scale to avoid hover flicker due to geometry changes
    $: scale = 1;

    const SEGMENTS = 64;

    // Geometry used only for hit-testing when parameters.isClosed === true
    /** @type {THREE.CircleGeometry | undefined} */
    let hoverProxyGeometry;
    /** @type {Line2 | undefined} */
    let fatLine;
    /** @type {LineMaterial | undefined} */
    let fatMaterial;
    /** @type {LineGeometry | undefined} */
    let fatGeometry;

    // Build perimeter positions using THREE.CircleGeometry with thetaStart/thetaLength,
    // then drop the center vertex to get a ring/arc polyline
    function buildCircleLinePositions(radius, segments, thetaStart, thetaLength) {
        const geom = new THREE.CircleGeometry(radius, segments, thetaStart, thetaLength);
        const posAttr = geom.getAttribute('position');
        const arr = /** @type {Float32Array} */ (posAttr.array);
        // Remove first vertex (center) → perimeter only
        const linePositions = Array.from(arr.slice(3));
        geom.dispose();
        return linePositions;
    }

    /** @type {number[]} */
    let pickLinePositions = [];

    onMount(() => {
        const radius = parameters.radius === 0 ? POINT_SIZE : parameters.radius;
        const thetaStart = parameters.isClosed ? 0 : (parameters.uFirst || 0);
        const thetaLength = parameters.isClosed ? Math.PI * 2 : ((parameters.uLast ?? (parameters.uFirst || 0)) - (parameters.uFirst || 0));

        // Build fat line geometry/material using CircleGeometry to generate the perimeter
        pickLinePositions = buildCircleLinePositions(radius, SEGMENTS, thetaStart, thetaLength);
        fatGeometry = new LineGeometry();
        const closedPositions = parameters.isClosed && pickLinePositions.length >= 3
            ? [...pickLinePositions, pickLinePositions[0], pickLinePositions[1], pickLinePositions[2]]
            : [...pickLinePositions];
        fatGeometry.setPositions(closedPositions);

        fatMaterial = new LineMaterial({
            color: 0xffffff,
            linewidth: 3.0,
            transparent: true,
            opacity: 1.0,
            depthTest: true,
            depthWrite: false,
            worldUnits: false,
            polygonOffset: true,
            polygonOffsetFactor: -8,
            polygonOffsetUnits: -8
        });
        // Set resolution in CSS pixels (matches our width/height projections)
        {
            const size = new THREE.Vector2();
            let width = window.innerWidth;
            let height = window.innerHeight;
            if (renderer && 'getSize' in renderer) {
                renderer.getSize(size);
                width = size.x;
                height = size.y;
            }
            fatMaterial.resolution = new Vector2(width, height);
        }

        fatLine = new Line2(fatGeometry, fatMaterial);
        // Render after most scene geometry
        fatLine.renderOrder = 10;

        if (groupRef) {
            groupRef.add(fatLine);
        }

        // Filled circle used as an invisible hover/click proxy for closed circles only (disc mode)
        if (parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'disc') {
            hoverProxyGeometry = new THREE.CircleGeometry(radius, SEGMENTS);
        }

        const onResize = () => {
            if (fatMaterial) {
                const size = new THREE.Vector2();
                let width = window.innerWidth;
                let height = window.innerHeight;
                if (renderer && 'getSize' in renderer) {
                    renderer.getSize(size);
                    width = size.x;
                    height = size.y;
                }
                fatMaterial.resolution.set(width, height);
            }
            updateLineWidth();
        };
        window.addEventListener('resize', onResize);
        cleanupResize = () => window.removeEventListener('resize', onResize);
    });

    $: if (fatMaterial) {
        fatMaterial.color.set(color);
        fatMaterial.transparent = true;
        fatMaterial.opacity = opacity;
        // Keep depth biasing stable across updates
        fatMaterial.depthTest = true;
        fatMaterial.depthWrite = false;
        fatMaterial.polygonOffset = true;
        fatMaterial.polygonOffsetFactor = -8;
        fatMaterial.polygonOffsetUnits = -8;
        fatMaterial.needsUpdate = true;
    }

    let cleanupResize;
    onDestroy(() => {
        if (cleanupResize) cleanupResize();
        if (hoverProxyGeometry) hoverProxyGeometry.dispose();
        if (fatGeometry) fatGeometry.dispose();
        if (fatMaterial) fatMaterial.dispose();
        if (groupRef && fatLine) groupRef.remove(fatLine);
    });

    // Track mouse position in screen pixels for screen-space picking on open arcs
    /** @type {[number, number]} */
    let mousePx = [0, 0];
    function getCanvasRect() {
        const r = renderer;
        const el = r && 'domElement' in r ? r.domElement : undefined;
        return el ? el.getBoundingClientRect() : { left: 0, top: 0, width: window.innerWidth, height: window.innerHeight };
    }
    function handlePointerMove(/** @type {PointerEvent} */ e) {
        const r = renderer;
        const el = r && 'domElement' in r ? r.domElement : undefined;
        if (el && e.target === el && typeof e.offsetX === 'number' && typeof e.offsetY === 'number') {
            // Use offsetX/Y when available from the canvas element for exact CSS pixels
            mousePx = [e.offsetX, e.offsetY];
        } else {
            const rect = getCanvasRect();
            mousePx = [e.clientX - rect.left, e.clientY - rect.top];
        }
    }
    onMount(() => {
        const r = renderer;
        const el = r && 'domElement' in r ? r.domElement : window;
        el.addEventListener('pointermove', handlePointerMove, { passive: true });
        cleanupPointer = () => el.removeEventListener('pointermove', handlePointerMove);
    });
    let cleanupPointer;
    onDestroy(() => {
        if (cleanupPointer) cleanupPointer();
    });

    // Robustly compute how many pixels a small world-space segment corresponds to at the group's depth
    function computePixelsFromWorldLength(worldLength) {
        const cam = /** @type {THREE.PerspectiveCamera | undefined} */ (camera?.current);
        if (!cam || !groupRef || !isFinite(worldLength) || worldLength <= 0) return null;
        // Ensure matrices are current
        cam.updateMatrixWorld(true);
        groupRef.updateWorldMatrix(true, false);

        const size = new THREE.Vector2();
        let width = getCanvasRect().width;
        let height = getCanvasRect().height;
        if (renderer && 'getSize' in renderer) {
            renderer.getSize(size);
            width = size.x || width;
            height = size.y || height;
        }

        const centerWorld = new THREE.Vector3();
        groupRef.getWorldPosition(centerWorld);
        const worldQuat = new THREE.Quaternion();
        groupRef.getWorldQuaternion(worldQuat);
        const dir = new THREE.Vector3(1, 0, 0).applyQuaternion(worldQuat).normalize().multiplyScalar(worldLength);
        const pWorld = centerWorld.clone().add(dir);

        const c = centerWorld.clone().project(cam);
        const p = pWorld.clone().project(cam);
        if (!isFinite(c.x) || !isFinite(c.y) || !isFinite(p.x) || !isFinite(p.y)) return null;
        const cx = (c.x * 0.5 + 0.5) * width;
        const cy = (-c.y * 0.5 + 0.5) * height;
        const px = (p.x * 0.5 + 0.5) * width;
        const py = (-p.y * 0.5 + 0.5) * height;
        return Math.hypot(px - cx, py - cy);
    }

    const WORLD_THICKNESS = 0.0001; // keep far-zoom thickness unchanged

    function updateLineWidth() {
        if (!fatMaterial) return;
        const pxFromWorld = computePixelsFromWorldLength(WORLD_THICKNESS);
        if (pxFromWorld == null || !isFinite(pxFromWorld) || pxFromWorld <= 0) {
            // Fallback to a sane pixel width (unchanged far-zoom behavior)
            fatMaterial.linewidth = isHovered ? 5.0 : 4.0;
            fatMaterial.needsUpdate = true;
            return;
        }
        const hoverScale = isHovered ? 1.2 : 1.0; // modest hover bump
        const minPx = 1.0; // keep far-zoom minimum the same
        const maxPx = isHovered ? 5.0 : 4.0; // only raise the close-up cap
        const desiredPx = Math.min(Math.max(pxFromWorld * hoverScale, minPx), maxPx);
        fatMaterial.linewidth = desiredPx;
        fatMaterial.needsUpdate = true;
    }

    // Drive updates every frame to follow camera changes/zoom smoothly
    let rafId;
    function frameLoop() {
        updateLineWidth();
        rafId = requestAnimationFrame(frameLoop);
    }

    onMount(() => {
        updateLineWidth();
        rafId = requestAnimationFrame(frameLoop);
    });
    onDestroy(() => {
        if (rafId) cancelAnimationFrame(rafId);
    });

    /** @type {[number, number, number]} */
    let groupPosition;
    $: groupPosition = [
        /** @type {number} */ (transform.position[0] ?? 0),
        /** @type {number} */ (transform.position[1] ?? 0),
        /** @type {number} */ (transform.position[2] ?? 0)
    ];

    // Three.js CircleGeometry is in the XY plane, so we need to rotate it to the Z axis to match the CAD origin
    /** @type {[number, number, number, number]} */
    const zUp = [0.707, 0, 0, 0.707]; 
    // 180° around X to mirror across X axis
    /** @type {[number, number, number, number]} */
    const mirrorX= [1, 0, 0, 0];
    let q = transform.quaternion;

    // TODO: Move this to coordinateUtils.js
    /**
     * @param {[number, number, number, number]} a
     * @param {[number, number, number, number]} b
     * @returns {[number, number, number, number]}
     */
    function multiplyQuats(a, b) {
        const qa = new THREE.Quaternion(a[0], a[1], a[2], a[3]);
        const qb = new THREE.Quaternion(b[0], b[1], b[2], b[3]);
        const res = qa.multiply(qb); // apply b after a
        return [res.x, res.y, res.z, res.w];
    }

    /** @type {[number, number, number, number]} */
    let tq;
    $: tq = [
        /** @type {number} */ (transform.quaternion[0] ?? 0),
        /** @type {number} */ (transform.quaternion[1] ?? 0),
        /** @type {number} */ (transform.quaternion[2] ?? 0),
        /** @type {number} */ (transform.quaternion[3] ?? 1)
    ];

    // Apply Z-up -> Y-up, then mirror across Y
    $: q = multiplyQuats(multiplyQuats(tq, zUp), mirrorX);

    /** @type {THREE.Group | undefined} */
    let groupRef;
    // Update line positions and dependent geometries when parameters change
    $: {
        const radius = parameters.radius === 0 ? POINT_SIZE : parameters.radius;
        const thetaStart = parameters.isClosed ? 0 : (parameters.uFirst || 0);
        const thetaLength = parameters.isClosed ? Math.PI * 2 : ((parameters.uLast ?? (parameters.uFirst || 0)) - (parameters.uFirst || 0));

        pickLinePositions = buildCircleLinePositions(radius, SEGMENTS, thetaStart, thetaLength);
        if (fatGeometry) {
            const closedPositions = parameters.isClosed && pickLinePositions.length >= 3
                ? [...pickLinePositions, pickLinePositions[0], pickLinePositions[1], pickLinePositions[2]]
                : [...pickLinePositions];
            fatGeometry.setPositions(closedPositions);
        }

        if (parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'disc') {
            if (hoverProxyGeometry) {
                hoverProxyGeometry.dispose();
                hoverProxyGeometry = new THREE.CircleGeometry(radius, SEGMENTS);
            }
        } else {
            if (hoverProxyGeometry) {
                hoverProxyGeometry.dispose();
                hoverProxyGeometry = undefined;
            }
        }
    }

    // Reintroduce line ref for open arcs to use distance-based picking near the line
    /** @type {THREE.Line | undefined} */
    let pickLineRef;
    /** @type {THREE.Mesh | undefined} */
    let proxyRef;
    
    // Register with Scene global picker on mount/unmount
    function registerPickTarget(object, onEnter, onLeave, onClick) {
        const token = { object, onEnter, onLeave, onClick };
        window.dispatchEvent(new CustomEvent('register-pick-target', { detail: token }));
        return () => window.dispatchEvent(new CustomEvent('unregister-pick-target', { detail: token }));
    }
    let unregisterDisc;
    let unregisterLine;
    $: if (parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'disc' && proxyRef) {
        // Mark as a pick target to exclude from occluder raycasts
        // @ts-ignore
        proxyRef.userData.__pickTarget = true;
        // Ensure proxy is never culled
        proxyRef.frustumCulled = false;
        if (unregisterDisc) unregisterDisc();
        unregisterDisc = registerPickTarget(proxyRef, () => { isHovered = true; }, () => { isHovered = false; }, () => { dispatch('selectableClick', { name, showPopup: true }); });
        // Custom raycast: intersect the disc plane and test radius in world space
        // @ts-ignore
        proxyRef.raycast = function (_raycaster, intersects) {
            if (!groupRef) return;
            // Ensure matrices are current
            const camObj = camera?.current;
            if (camObj && camObj.updateMatrixWorld) camObj.updateMatrixWorld(true);
            if (groupRef.updateWorldMatrix) groupRef.updateWorldMatrix(true, false);
            const ray = _raycaster.ray;
            // Plane center in world
            const centerWorld = new THREE.Vector3();
            groupRef.getWorldPosition(centerWorld);
            // Plane normal (disc is local XY, so normal is local +Z)
            const qWorld = new THREE.Quaternion();
            groupRef.getWorldQuaternion(qWorld);
            const normal = new THREE.Vector3(0, 0, 1).applyQuaternion(qWorld).normalize();
            const denom = normal.dot(ray.direction);
            if (Math.abs(denom) < 1e-8) return; // parallel
            const t = normal.dot(centerWorld.clone().sub(ray.origin)) / denom;
            if (t < 0) return; // behind camera
            const hitPoint = ray.origin.clone().add(ray.direction.clone().multiplyScalar(t));
            // Radius in world equals local radius because group scaling is 1
            const radius = parameters.radius === 0 ? POINT_SIZE : parameters.radius;
            const distToCenter = hitPoint.distanceTo(centerWorld);
            if (distToCenter <= radius * 1.001) {
                intersects.push({ distance: t, point: hitPoint, object: this });
            }
        };
    }
    $: if (pickLineRef) {
        // Mark as a pick target to exclude from occluder raycasts
        // @ts-ignore
        pickLineRef.userData.__pickTarget = true;
        if (unregisterLine) unregisterLine();
        unregisterLine = registerPickTarget(pickLineRef, () => { isHovered = true; }, () => { isHovered = false; }, () => { dispatch('selectableClick', { name, showPopup: true }); });
    }
    onDestroy(() => {
        if (unregisterDisc) unregisterDisc();
        if (unregisterLine) unregisterLine();
    });

    // Cleanup registrations when mode toggles
    // TODO: is this still needed now that this is a constant?
    $: {
        const lineEnabled = (!parameters.isClosed) || (parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'edge');
        if (!lineEnabled) {
            if (unregisterLine) unregisterLine();
        }
        const discEnabled = parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'disc';
        if (!discEnabled) {
            if (unregisterDisc) unregisterDisc();
        }
    }
    $: if (pickLineRef) {
        // Screen-space picking: project the arc to pixels and test mouse distance in pixels
        // @ts-ignore
        pickLineRef.raycast = function (_raycaster, intersects) {
            const camObj = camera?.current;
            if (!camObj || pickLinePositions.length < 6 || !groupRef) return;

            const size = new THREE.Vector2();
            const r = renderer;
            if (r && 'getSize' in r) r.getSize(size);
            const width = size.x || getCanvasRect().width;
            const height = size.y || getCanvasRect().height;
            let minDist = Infinity;
            let bestIdx = -1;
            let bestT = 0;
            const a = new THREE.Vector3();
            const b = new THREE.Vector3();
            const mw = groupRef.matrixWorld;
            camObj.updateMatrixWorld();
            groupRef.updateWorldMatrix(true, false);
            const mouse = new THREE.Vector2(mousePx[0], mousePx[1]);

            for (let i = 0; i < pickLinePositions.length - 3; i += 3) {
                a.set(pickLinePositions[i], pickLinePositions[i + 1], pickLinePositions[i + 2]).applyMatrix4(mw);
                b.set(pickLinePositions[i + 3], pickLinePositions[i + 4], pickLinePositions[i + 5]).applyMatrix4(mw);
                const aNdc = a.clone().project(camObj);
                const bNdc = b.clone().project(camObj);
                // skip degenerate or off-camera segments to avoid spurious picks
                if (!isFinite(aNdc.x) || !isFinite(aNdc.y) || !isFinite(bNdc.x) || !isFinite(bNdc.y)) continue;
                const ap = new THREE.Vector2((aNdc.x * 0.5 + 0.5) * width, (-aNdc.y * 0.5 + 0.5) * height);
                const bp = new THREE.Vector2((bNdc.x * 0.5 + 0.5) * width, (-bNdc.y * 0.5 + 0.5) * height);

                const ab = bp.clone().sub(ap);
                const am = mouse.clone().sub(ap);
                const abLen2 = Math.max(ab.lengthSq(), 1e-12);
                const t = Math.min(Math.max(am.dot(ab) / abLen2, 0), 1);
                const closest = ap.clone().add(ab.multiplyScalar(t));
                const d = closest.distanceTo(mouse);
                if (d < minDist) {
                    minDist = d;
                    bestIdx = i;
                    bestT = t;
                }
            }

            // Hysteresis thresholds in pixels
            const enterPx = 5.0;
            const stayPx = 10.0;
            const threshPx = isHovered ? stayPx : enterPx;
            if (minDist <= threshPx && bestIdx >= 0) {
                // Approximate world point along the best segment using the same t
                const p0 = new THREE.Vector3(
                    pickLinePositions[bestIdx],
                    pickLinePositions[bestIdx + 1],
                    pickLinePositions[bestIdx + 2]
                ).applyMatrix4(mw);
                const p1 = new THREE.Vector3(
                    pickLinePositions[bestIdx + 3],
                    pickLinePositions[bestIdx + 4],
                    pickLinePositions[bestIdx + 5]
                ).applyMatrix4(mw);
                const worldPoint = p0.clone().lerp(p1, bestT);

                // Compute distance along the ray so sorting vs occluders works
                const ray = _raycaster.ray;
                const toPoint = worldPoint.clone().sub(ray.origin);
                const t = toPoint.dot(ray.direction); // assumes normalized direction
                if (t >= 0) {
                    const pointOnRay = ray.origin.clone().add(ray.direction.clone().multiplyScalar(t));
                    intersects.push({
                        distance: t,
                        point: pointOnRay,
                        object: this
                    });
                }
            }
        };
    }
</script>

<T.Group position={groupPosition} quaternion={[q[0], q[1], q[2], q[3]]} bind:ref={groupRef} scale={scale}>
    {#if parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'disc' && hoverProxyGeometry}
        <!-- Filled, invisible proxy mesh for robust hit-testing over the entire disc -->
        <T.Mesh geometry={hoverProxyGeometry} bind:ref={proxyRef}>
            <T.MeshBasicMaterial transparent opacity={0} depthWrite={false} depthTest={true} side={THREE.DoubleSide} />
        </T.Mesh>
    {/if}

    {#if ( (!parameters.isClosed) || (parameters.isClosed && CLOSED_CIRCLE_PICK_MODE === 'edge') ) && pickLinePositions.length >= 6}
        <!-- Invisible thin line for hit-testing near an open arc -->
        <T.Line bind:ref={pickLineRef}>
            <T.BufferGeometry dispose={false}>
                <T.Float32BufferAttribute 
                    attach="attributes.position"
                    detach="attributes.position"
                    args={[pickLinePositions, 3]}
                />
            </T.BufferGeometry>
            <T.LineBasicMaterial transparent opacity={0} depthWrite={false} />
        </T.Line>
    {/if}

    {#if isHovered}
        <!-- Small 3-axis gizmo at the circle center -->
        <T.Group>
            {@const effectiveRadius = parameters.radius === 0 ? POINT_SIZE : parameters.radius}
            {@const gizmoLen = effectiveRadius * 0.4}  <!-- CHANGE THIS ONE VALUE (PERCENTAGE OF RADIUS) TO CHANGE THE SIZE OF THE GIZMO -->
            {@const gizmoThin = gizmoLen / 15}
            <T.Mesh position={[gizmoLen / 2, 0, 0]}>
                <T.BoxGeometry args={[gizmoLen, gizmoThin, gizmoThin]} />
                <T.MeshStandardMaterial color="red" />
            </T.Mesh>
            <T.Mesh position={[0, gizmoLen / 2, 0]}>
                <T.BoxGeometry args={[gizmoThin, gizmoLen, gizmoThin]} />
                <T.MeshStandardMaterial color="green" />
            </T.Mesh>
            <T.Mesh position={[0, 0, gizmoLen / 2]}>
                <T.BoxGeometry args={[gizmoThin, gizmoThin, gizmoLen]} />
                <T.MeshStandardMaterial color="blue" />
            </T.Mesh>
        </T.Group>
    {/if}
</T.Group>          