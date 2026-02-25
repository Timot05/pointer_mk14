<script lang="ts">
    import { Canvas } from '@threlte/core'
    import Scene from './Scene.svelte'
    import { writable } from 'svelte/store'
    import { cadToThreePos } from '../utils/coordinateUtils.js'

    export let compiledModel: { nodes: any[]; variables: any[]; meshes?: any[]; geometries?: any[] } = { nodes: [], variables: [], meshes: [], geometries: [] }
    export let camera: { pos: number[]; quat: number[] } | undefined = undefined
    export let onNodeHover: (node: any) => void = () => {}
    export let onNodeHoverEnd: () => void = () => {}
    export let onNodeClick: (node: any) => void = () => {}
    export let selectedNodeIds: Set<number> = new Set()
    export let dark: boolean = false

    // Per-viewer camera state
    const defaultPos = [0.1, 0.1, 0.1];
    const cameraPosition = writable(camera ? cadToThreePos(camera.pos) : defaultPos);
    const cameraTarget = writable([0, 0, 0]);

    // Update camera store only when the camera prop actually changes
    let prevCameraJson = camera ? JSON.stringify(camera.pos) : '';
    $: {
        const newJson = camera ? JSON.stringify(camera.pos) : '';
        if (newJson && newJson !== prevCameraJson) {
            prevCameraJson = newJson;
            cameraPosition.set(cadToThreePos(camera.pos));
        }
    }

    // Extract position nodes and operation nodes from compiled model
    $: positionNodes = (compiledModel?.nodes || []).filter((n: any) => n.node_type === 'position')
    $: operationNodes = (compiledModel?.nodes || []).filter((n: any) => n.node_type !== 'position')
    $: nodeMap = new Map((compiledModel?.nodes || []).map((n: any) => [n.id, n]))
    $: { const _ = operationNodes; } // trigger reactivity
</script>

<div class="h-full w-full">
    <Canvas>
        <Scene
            points={[]}
            assemblies={[]}
            meshes={[]}
            shapes={[]}
            transforms={[]}
            brep={[]}
            referenceElements={[]}
            positionNodes={positionNodes}
            operationNodes={operationNodes}
            nodeMap={nodeMap}
            {cameraPosition}
            {cameraTarget}
            showNames={false}
            show3DNames={false}
            {onNodeHover}
            {onNodeHoverEnd}
            {onNodeClick}
            {selectedNodeIds}
            dslMeshes={compiledModel.meshes || []}
            dslGeometries={compiledModel.geometries || []}
            {dark}
        />
    </Canvas>
</div>
