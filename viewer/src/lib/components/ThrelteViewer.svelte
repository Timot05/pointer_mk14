<script lang="ts">
    import { Canvas } from '@threlte/core'
    import Scene from './Scene.svelte'
    import { writable } from 'svelte/store'

    export let compiledModel: { nodes: any[]; variables: any[]; meshes?: any[] } = { nodes: [], variables: [], meshes: [] }
    export let onNodeHover: (node: any) => void = () => {}
    export let onNodeHoverEnd: () => void = () => {}
    export let onNodeClick: (node: any) => void = () => {}
    export let selectedNodeIds: Set<number> = new Set()

    // Per-viewer camera state
    const cameraPosition = writable([0.1, 0.1, 0.1]);
    const cameraTarget = writable([0, 0, 0]);

    // Extract position nodes and operation nodes from compiled model
    $: positionNodes = (compiledModel?.nodes || []).filter((n: any) => n.node_type === 'position')
    $: operationNodes = (compiledModel?.nodes || []).filter((n: any) => n.node_type !== 'position')
    $: nodeMap = new Map((compiledModel?.nodes || []).map((n: any) => [n.id, n]))
    $: console.log('[ThrelteViewer] nodes updated:', operationNodes.length, 'ops, first transform:', operationNodes[0]?.transform?.pos)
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
        />
    </Canvas>
</div>
