<script lang="ts">
    import ThrelteViewer from './lib/components/ThrelteViewer.svelte';
    import Editor from './lib/components/Editor.svelte';
    import { onMount, onDestroy } from 'svelte';

    type NodeTransform = {
        pos: [number, number, number];
        quat: [number, number, number, number];
    };

    type ModelNode = {
        id: number;
        name: string | null;
        node_type: string;
        previous: number | null;
        transform: NodeTransform;
        spans?: [number, number][];
        variables?: NodeVariable[];
    };

    type NodeVariable = {
        var_id: number;
        label: string;
        name: string;
        status: 'const' | 'solved' | 'free';
        value: number;
    };

    type ModelVariable = {
        id: number;
        name: string;
        status: 'const' | 'solved' | 'free';
        value: number;
    };

    type OutputSection =
        | { type: 'text'; content: string }
        | { type: '3d'; id: number; nodes: ModelNode[]; variables: ModelVariable[] };

    type ModelConfig = {
        free_vars: number[];
        var_values: Record<number, number>;
    };

    let sections: OutputSection[] = [];
    let eventSource: EventSource | null = null;
    let mainEl: HTMLElement;
    let initialCode = '';
    let highlightSpans: [number, number][] | null = null;

    let page: 'main' | 'help' = 'main';
    let loadDropdownOpen = false;
    let editorRef: Editor;

    const examples: { name: string; code: string }[] = [
        {
            name: 'Simple translation',
            code: `tx 0.1 origin
show ()`,
        },
        {
            name: 'Rotation chain',
            code: `let angle = 0.5
rx angle origin
tz 0.2 pop
ry angle pop
tz 0.2 pop
show ()`,
        },
        {
            name: 'Robot leg',
            code: `// Define free variables
let footRoll = 0.0
let footPitch = 0
let kneePitch = 0

// Pitch roll origin
tz 0.08 origin; dup

// Calf piston arrival
ry 0.349 pop
tx -0.1 pop; dup

let calfPistonArrivalLeft = ty 0.02 pop
let calfPistonArrivalRight = ty -0.02 pop

// calf origin
let roll_op = rx footRoll pop
tz 0.02 roll_op
let pitch_op = ry footPitch pop

// Knee origin
ry 0.1745329252 pitch_op
let knee = tz 0.5 pop

// Calf piston start
ry 0.1745329252 knee
tz -0.1 pop; dup
let pistonRefRight = ty -0.02 pop
let pistonRefLeft = ty 0.02 pop

three_dof_rotation pistonRefRight
let pistonRightOp = tzfree pop
two_dof_rotation pistonRightOp
collapse calfPistonArrivalRight pop

three_dof_rotation pistonRefLeft
let pistonleftOp = tzfree pop
two_dof_rotation pistonleftOp
collapse calfPistonArrivalLeft pop

// patella tibia attach point
ry 0.6981317008 knee
let patellaAttachPoint = tx 0.08 pop

// patella transfer origin
ry kneePitch knee
ry -0.1745329252 pop
tz 0.05 pop
let transferOrigin = ryfree pop

// patella origin
tx 0.1 transferOrigin
let patellaOrigin = ryfree pop
ryfree (tz -0.12 patellaOrigin)
let patellaEnd = collapse patellaAttachPoint pop

// thigh origin
ry kneePitch knee
ry -0.3490658504 pop
let thighOrigin = tz 0.5 pop

// Thigh piston
ry -0.3 thighOrigin
tz -0.08 pop
ryfree pop
let thighPistonRod = tzfree pop
ryfree thighPistonRod
let thighPiston = collapse patellaOrigin pop

let kneePitch = 0.000000
solve ()
show ()

let kneePitch = -0.4
solve ()
show ()`,
        },
    ];

    function loadExample(code: string) {
        loadDropdownOpen = false;
        page = 'main';
        if (editorRef) {
            editorRef.setCode(code);
        }
    }

    type SelectedEntry = { node: ModelNode; modelId: number };
    let selectedNodes: SelectedEntry[] = [];

    // Tooltip state
    let tooltipNodes: { node: ModelNode; modelId: number }[] = [];
    let tooltipPos = { x: 0, y: 0 };
    let tooltipVisible = false;
    let tooltipPinned = false;
    let tooltipHideTimer: ReturnType<typeof setTimeout> | null = null;
    let tooltipEl: HTMLDivElement;
    let mouseX = 0;
    let mouseY = 0;

    function trackMouse(e: MouseEvent) {
        mouseX = e.clientX;
        mouseY = e.clientY;
    }

    function clearTooltipHideTimer() {
        if (tooltipHideTimer !== null) {
            clearTimeout(tooltipHideTimer);
            tooltipHideTimer = null;
        }
    }

    function showTooltip(node: ModelNode, modelId: number) {
        if (tooltipPinned) return;
        clearTooltipHideTimer();
        tooltipNodes = [{ node, modelId }];
        tooltipPos = { x: mouseX + 12, y: mouseY + 12 };
        tooltipVisible = true;
    }

    function startTooltipHide() {
        if (tooltipPinned) return;
        clearTooltipHideTimer();
        tooltipHideTimer = setTimeout(() => {
            tooltipVisible = false;
            tooltipNodes = [];
        }, 200);
    }

    function pinTooltip(node: ModelNode, modelId: number) {
        clearTooltipHideTimer();
        tooltipNodes = [{ node, modelId }];
        tooltipPos = { x: mouseX + 12, y: mouseY + 12 };
        tooltipVisible = true;
        tooltipPinned = true;
    }

    function closeTooltip() {
        clearTooltipHideTimer();
        tooltipVisible = false;
        tooltipPinned = false;
        tooltipNodes = [];
    }

    function isNodeSelected(nodeId: number, modelId: number): boolean {
        return selectedNodes.some(e => e.node.id === nodeId && e.modelId === modelId);
    }

    function toggleNodeFromTooltip(node: ModelNode, modelId: number) {
        handleNodeClick(node, modelId);
        // Update tooltip nodes with fresh data
        tooltipNodes = tooltipNodes.map(entry => {
            if (entry.node.id === node.id && entry.modelId === modelId) {
                return { ...entry, node };
            }
            return entry;
        });
    }

    let modelConfigs: Record<number, ModelConfig> = {};
    let configVersion = 0;

    let dragVar: { modelId: number; varId: number; startX: number; startValue: number } | null = null;
    let pendingUpdate: number | null = null;

    function getConfig(modelId: number): ModelConfig {
        if (!modelConfigs[modelId]) {
            modelConfigs[modelId] = { free_vars: [], var_values: {} };
        }
        return modelConfigs[modelId];
    }

    function handleNodeClick(node: ModelNode, modelId: number) {
        const idx = selectedNodes.findIndex(e => e.node.id === node.id && e.modelId === modelId);
        if (idx >= 0) {
            selectedNodes = selectedNodes.filter((_, i) => i !== idx);
        } else {
            selectedNodes = [...selectedNodes, { node, modelId }];
        }
    }

    function deselectNode(nodeId: number, modelId: number) {
        selectedNodes = selectedNodes.filter(e => !(e.node.id === nodeId && e.modelId === modelId));
    }

    function formatNodeType(t: string): string {
        return t.replace(/_/g, ' ').replace(/\b\w/g, c => c.toUpperCase());
    }

    async function updateModel(modelId: number) {
        const config = getConfig(modelId);
        const body = JSON.stringify(config);
        console.log('updateModel POST /model/' + modelId, body);
        try {
            const res = await fetch(`http://localhost:2014/model/${modelId}`, {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body,
            });
            if (!res.ok) {
                const text = await res.text().catch(() => '');
                console.error('updateModel failed:', res.status, text);
                return;
            }
            const data: { nodes: ModelNode[]; variables: ModelVariable[] } = await res.json();
            console.log('updateModel response:', data.nodes.length, 'nodes, first transform:', data.nodes[0]?.transform);
            sections = sections.map(s => {
                if (s.type === '3d' && s.id === modelId) {
                    return { ...s, nodes: data.nodes, variables: data.variables };
                }
                return s;
            });
            selectedNodes = selectedNodes.map(entry => {
                if (entry.modelId === modelId) {
                    const updated = data.nodes.find(n => n.id === entry.node.id);
                    if (updated) return { ...entry, node: updated };
                }
                return entry;
            });
        } catch (error) {
            console.error('Error updating model:', error);
        }
    }

    function toggleFreeVar(modelId: number, varId: number, currentlyToggledFree: boolean) {
        const config = getConfig(modelId);
        if (currentlyToggledFree) {
            config.free_vars = config.free_vars.filter(id => id !== varId);
        } else {
            config.free_vars = [...config.free_vars, varId];
        }
        if (!currentlyToggledFree) {
            delete config.var_values[varId];
        }
        configVersion++;
        updateModel(modelId);
    }

    function setVarValue(modelId: number, varId: number, value: number) {
        const config = getConfig(modelId);
        config.var_values[varId] = value;
        configVersion++;
        if (pendingUpdate === null) {
            pendingUpdate = window.setTimeout(() => {
                pendingUpdate = null;
                updateModel(modelId);
            }, 50);
        }
    }

    function startDrag(e: MouseEvent, modelId: number, varId: number, currentValue: number) {
        e.preventDefault();
        dragVar = { modelId, varId, startX: e.clientX, startValue: currentValue };
        document.body.style.cursor = 'ew-resize';

        const onMove = (ev: MouseEvent) => {
            if (!dragVar) return;
            const dx = ev.clientX - dragVar.startX;
            const newValue = dragVar.startValue + dx * 0.01;
            setVarValue(dragVar.modelId, dragVar.varId, newValue);
        };

        const onUp = () => {
            dragVar = null;
            document.body.style.cursor = '';
            if (pendingUpdate !== null) {
                clearTimeout(pendingUpdate);
                pendingUpdate = null;
                updateModel(modelId);
            }
            window.removeEventListener('mousemove', onMove);
            window.removeEventListener('mouseup', onUp);
        };

        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
    }

    function getDisplayValue(_v: number, modelId: number, varId: number, originalValue: number): number {
        const config = modelConfigs[modelId];
        if (config && varId in config.var_values) {
            return config.var_values[varId];
        }
        return originalValue;
    }

    function isToggledFree(_v: number, modelId: number, varId: number): boolean {
        const config = modelConfigs[modelId];
        return config ? config.free_vars.includes(varId) : false;
    }

    async function fetchOutput() {
        try {
            const response = await fetch('http://localhost:2014/output');
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            sections = data;
            modelConfigs = {};
            selectedNodes = [];
            configVersion++;
            requestAnimationFrame(() => {
                if (mainEl) mainEl.scrollTop = mainEl.scrollHeight;
            });
        } catch (error) {
            console.error('Error fetching output:', error);
        }
    }

    async function evalCode(code: string) {
        try {
            const response = await fetch('http://localhost:2014/eval', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ code }),
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            sections = data;
            modelConfigs = {};
            selectedNodes = [];
            configVersion++;
            requestAnimationFrame(() => {
                if (mainEl) mainEl.scrollTop = mainEl.scrollHeight;
            });
        } catch (error) {
            console.error('Error evaluating code:', error);
        }
    }

    function setupSSE() {
        eventSource = new EventSource('http://localhost:2014/updates');

        eventSource.onmessage = (event) => {
            const data: string = event.data || '';
            if (data.startsWith('update') || data.startsWith('initial:') || data.startsWith('ping:')) {
                fetchOutput();
            }
        };

        eventSource.onerror = () => {
            console.error('SSE connection error, reconnecting...');
            if (eventSource) eventSource.close();
            setTimeout(setupSSE, 5000);
        };
    }

    async function fetchInitialCode() {
        try {
            const response = await fetch('http://localhost:2014/source');
            if (response.ok) {
                initialCode = await response.text();
            }
        } catch {
            // Source endpoint not available, start with empty editor
        }
    }

    function handleWindowClick(e: MouseEvent) {
        if (loadDropdownOpen) {
            const target = e.target as HTMLElement;
            if (!target.closest('.nav-item')) {
                loadDropdownOpen = false;
            }
        }
        if (tooltipPinned) {
            const target = e.target as HTMLElement;
            if (!target.closest('.operation-tooltip')) {
                closeTooltip();
            }
        }
    }

    onMount(async () => {
        window.addEventListener('click', handleWindowClick);
        window.addEventListener('mousemove', trackMouse);
        await fetchInitialCode();
        await evalCode(initialCode);
        setupSSE();
    });

    onDestroy(() => {
        window.removeEventListener('click', handleWindowClick);
        window.removeEventListener('mousemove', trackMouse);
        clearTooltipHideTimer();
        if (eventSource) {
            eventSource.close();
        }
    });
</script>

<!-- svelte-ignore a11y-click-events-have-key-events -->
<!-- svelte-ignore a11y-no-static-element-interactions -->
<div class="page">
    <header>
        <span class="logo" on:click={() => { page = 'main'; loadDropdownOpen = false; }}>Dekal</span>
        <nav>
            <div class="nav-item">
                <span class="nav-link" on:click={() => { loadDropdownOpen = !loadDropdownOpen; }}>Load</span>
                {#if loadDropdownOpen}
                    <div class="dropdown">
                        {#each examples as ex}
                            <div class="dropdown-item" on:click={() => loadExample(ex.code)}>{ex.name}</div>
                        {/each}
                    </div>
                {/if}
            </div>
            <span class="nav-link" on:click={() => { page = 'help'; loadDropdownOpen = false; }}>Help</span>
        </nav>
    </header>
    {#if page === 'help'}
        <div class="help-page">
            <h2>Help</h2>
            <p>Documentation coming soon.</p>
        </div>
    {:else}
    <div class="content">
        <aside class="editor-pane">
            {#if initialCode !== undefined}
                <Editor bind:this={editorRef} {initialCode} onEval={evalCode} {highlightSpans} />
            {/if}
        </aside>
        <main bind:this={mainEl}>
            {#if sections.length === 0}
                <pre class="empty">waiting for compiler output...</pre>
            {/if}
            {#each sections as section, i}
                {#if i > 0}
                    <hr class="section-divider" />
                {/if}
                {#if section.type === 'text'}
                    <pre>{section.content}</pre>
                {:else if section.type === '3d'}
                    {@const modelSelections = selectedNodes.filter(e => e.modelId === section.id)}
                    {#if modelSelections.length > 0}
                        <div class="selection-strip">
                            {#each modelSelections as entry (entry.node.id)}
                                {@const sNode = entry.node}
                                <div class="info-card">
                                    <div class="card-header">
                                        <div class="card-title">
                                            <span class="panel-type">{formatNodeType(sNode.node_type)}</span>
                                            {#if sNode.name}
                                                <span class="panel-name">{sNode.name}</span>
                                            {/if}
                                        </div>
                                        <!-- svelte-ignore a11y-click-events-have-key-events -->
                                        <!-- svelte-ignore a11y-no-static-element-interactions -->
                                        <span class="card-close" on:click={() => deselectNode(sNode.id, section.id)}>&times;</span>
                                    </div>
                                    {#if sNode.variables && sNode.variables.length > 0}
                                        <div class="panel-vars">
                                            {#each sNode.variables as v}
                                                {@const dslFree = v.status === 'free' || v.status === 'solved'}
                                                {@const toggledFree = !dslFree && isToggledFree(configVersion, section.id, v.var_id)}
                                                {@const effectiveFree = dslFree || toggledFree}
                                                {@const displayVal = getDisplayValue(configVersion, section.id, v.var_id, v.value)}
                                                <div class="panel-var-row">
                                                    <input
                                                        type="checkbox"
                                                        disabled={dslFree}
                                                        checked={effectiveFree}
                                                        class="var-toggle"
                                                        class:greyed={dslFree}
                                                        on:click|preventDefault={() => {
                                                            if (!dslFree) {
                                                                toggleFreeVar(section.id, v.var_id, toggledFree);
                                                            }
                                                        }}
                                                    />
                                                    <span class="var-label">{v.name || v.label}</span>
                                                    <!-- svelte-ignore a11y-no-static-element-interactions -->
                                                    <span
                                                        class="var-value"
                                                        class:draggable={!effectiveFree}
                                                        on:mousedown={(e) => {
                                                            if (!effectiveFree) {
                                                                startDrag(e, section.id, v.var_id, displayVal);
                                                            }
                                                        }}
                                                    >{displayVal.toFixed(4)}</span>
                                                </div>
                                            {/each}
                                        </div>
                                    {/if}
                                </div>
                            {/each}
                        </div>
                    {/if}
                    {@const modelSelectedIds = new Set(selectedNodes.filter(e => e.modelId === section.id).map(e => e.node.id))}
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{ nodes: section.nodes, variables: section.variables }}
                            onNodeHover={(node) => {
                                highlightSpans = node.spans?.length ? node.spans : null;
                                showTooltip(node, section.id);
                            }}
                            onNodeHoverEnd={() => {
                                highlightSpans = null;
                                startTooltipHide();
                            }}
                            onNodeClick={(node) => pinTooltip(node, section.id)}
                            selectedNodeIds={modelSelectedIds}
                        />
                    </div>
                {/if}
            {/each}
        </main>
    </div>
    {/if}

    {#if tooltipVisible && tooltipNodes.length > 0}
        <!-- svelte-ignore a11y-no-static-element-interactions -->
        <div
            class="operation-tooltip"
            bind:this={tooltipEl}
            style="left: {tooltipPos.x}px; top: {tooltipPos.y}px;"
            on:mouseenter={() => clearTooltipHideTimer()}
            on:mouseleave={() => { if (!tooltipPinned) startTooltipHide(); }}
        >
            {#if tooltipPinned}
                <div class="tooltip-header">
                    <span class="tooltip-title">Operations</span>
                    <span class="tooltip-close" on:click={closeTooltip}>&times;</span>
                </div>
            {/if}
            {#each tooltipNodes as entry (entry.node.id)}
                {@const selected = isNodeSelected(entry.node.id, entry.modelId)}
                <div class="tooltip-item" class:tooltip-item-selected={selected}>
                    <div class="tooltip-item-info">
                        <span class="tooltip-type">{formatNodeType(entry.node.node_type)}</span>
                        {#if entry.node.name}
                            <span class="tooltip-name">{entry.node.name}</span>
                        {/if}
                    </div>
                    <button
                        class="tooltip-btn"
                        class:tooltip-btn-remove={selected}
                        on:click={() => toggleNodeFromTooltip(entry.node, entry.modelId)}
                    >
                        {selected ? '−' : '+'}
                    </button>
                </div>
            {/each}
        </div>
    {/if}
</div>

<style>
    .page {
        display: flex;
        flex-direction: column;
        height: 100vh;
        font-family: monospace;
        background: #FEFCF3;
        color: #333;
    }

    header {
        display: flex;
        align-items: center;
        gap: 24px;
        padding: 8px 16px;
        font-size: 14px;
        border-bottom: 1px solid #D5D0C4;
        background: #F5F0E4;
        letter-spacing: 0.05em;
    }

    .logo {
        font-weight: bold;
        cursor: pointer;
        user-select: none;
    }

    .logo:hover {
        color: #000;
    }

    nav {
        display: flex;
        align-items: center;
        gap: 16px;
    }

    .nav-item {
        position: relative;
    }

    .nav-link {
        cursor: pointer;
        font-weight: normal;
        color: #666;
    }

    .nav-link:hover {
        color: #333;
    }

    .dropdown {
        position: absolute;
        top: 100%;
        left: 0;
        margin-top: 6px;
        background: #FEFCF3;
        border: 1px solid #D5D0C4;
        border-radius: 3px;
        min-width: 180px;
        z-index: 100;
        box-shadow: 0 2px 8px rgba(0,0,0,0.08);
    }

    .dropdown-item {
        padding: 6px 12px;
        cursor: pointer;
        white-space: nowrap;
    }

    .dropdown-item:hover {
        background: #F5F0E4;
    }

    .help-page {
        flex: 1;
        padding: 32px;
        overflow-y: auto;
    }

    .help-page h2 {
        margin: 0 0 16px 0;
        font-size: 18px;
    }

    .help-page p {
        color: #666;
        line-height: 1.6;
    }

    .content {
        display: flex;
        flex: 1;
        overflow: hidden;
    }

    .editor-pane {
        width: 40%;
        min-width: 300px;
        border-right: 1px solid #D5D0C4;
        overflow: hidden;
    }

    main {
        flex: 1;
        overflow-y: auto;
        padding: 16px;
    }

    pre {
        margin: 0 0 12px 0;
        white-space: pre-wrap;
        word-wrap: break-word;
        font-family: monospace;
        font-size: 13px;
        line-height: 1.5;
    }

    pre.empty {
        color: #999;
    }

    .section-divider {
        border: none;
        border-top: 1px solid #D5D0C4;
        margin: 12px 0;
    }

    .viewer-block {
        position: relative;
        width: 100%;
        height: 500px;
        margin: 12px 0;
        border: 1px solid #D5D0C4;
        border-radius: 2px;
    }

    .selection-strip {
        display: flex;
        flex-wrap: wrap;
        gap: 6px;
        margin: 12px 0 0 0;
    }

    .info-card {
        background: #F5F0E4;
        border: 1px solid #D5D0C4;
        border-radius: 3px;
        padding: 8px 10px;
        font-family: monospace;
        font-size: 12px;
        color: #333;
    }

    .card-header {
        display: flex;
        align-items: baseline;
        justify-content: space-between;
        margin-bottom: 6px;
        border-bottom: 1px solid #D5D0C4;
        padding-bottom: 5px;
    }

    .card-title {
        display: flex;
        gap: 6px;
        align-items: baseline;
        min-width: 0;
    }

    .card-close {
        cursor: pointer;
        font-size: 16px;
        line-height: 1;
        color: #999;
        padding: 0 2px;
        flex-shrink: 0;
    }

    .card-close:hover {
        color: #333;
    }

    .panel-type {
        font-weight: bold;
        font-size: 13px;
    }

    .panel-name {
        color: #888;
    }

    .panel-vars {
        display: flex;
        flex-direction: column;
        gap: 4px;
    }

    .panel-var-row {
        display: flex;
        align-items: center;
        gap: 8px;
    }

    .var-toggle {
        margin: 0;
        cursor: pointer;
    }

    .var-toggle:disabled {
        cursor: default;
    }

    .var-toggle.greyed {
        opacity: 0.35;
    }

    .var-label {
        flex: 1;
    }

    .var-value {
        color: #666;
        text-align: right;
        user-select: none;
        min-width: 60px;
    }

    .var-value.draggable {
        cursor: ew-resize;
        color: #333;
        border-bottom: 1px dashed #999;
    }

    .var-value.draggable:hover {
        color: #0066cc;
        border-bottom-color: #0066cc;
    }

    .operation-tooltip {
        position: fixed;
        z-index: 200;
        background: #FEFCF3;
        border: 1px solid #D5D0C4;
        border-radius: 4px;
        box-shadow: 0 3px 12px rgba(0,0,0,0.12);
        font-family: monospace;
        font-size: 12px;
        min-width: 160px;
        max-width: 280px;
        padding: 4px 0;
    }

    .tooltip-header {
        display: flex;
        align-items: center;
        justify-content: space-between;
        padding: 4px 10px 6px;
        border-bottom: 1px solid #D5D0C4;
        margin-bottom: 2px;
    }

    .tooltip-title {
        font-weight: bold;
        font-size: 11px;
        color: #888;
        text-transform: uppercase;
        letter-spacing: 0.05em;
    }

    .tooltip-close {
        cursor: pointer;
        font-size: 16px;
        line-height: 1;
        color: #999;
    }

    .tooltip-close:hover {
        color: #333;
    }

    .tooltip-item {
        display: flex;
        align-items: center;
        justify-content: space-between;
        gap: 8px;
        padding: 4px 10px;
    }

    .tooltip-item:hover {
        background: #F5F0E4;
    }

    .tooltip-item-selected {
        background: #f0f5e0;
    }

    .tooltip-item-info {
        display: flex;
        gap: 6px;
        align-items: baseline;
        min-width: 0;
        overflow: hidden;
    }

    .tooltip-type {
        font-weight: bold;
        white-space: nowrap;
    }

    .tooltip-name {
        color: #888;
        white-space: nowrap;
        overflow: hidden;
        text-overflow: ellipsis;
    }

    .tooltip-btn {
        flex-shrink: 0;
        width: 22px;
        height: 22px;
        border: 1px solid #D5D0C4;
        border-radius: 3px;
        background: #FEFCF3;
        color: #333;
        font-size: 14px;
        font-weight: bold;
        line-height: 1;
        cursor: pointer;
        display: flex;
        align-items: center;
        justify-content: center;
        padding: 0;
    }

    .tooltip-btn:hover {
        background: #9ACD32;
        border-color: #8BBF28;
        color: #fff;
    }

    .tooltip-btn-remove {
        background: #f0f5e0;
        border-color: #9ACD32;
    }

    .tooltip-btn-remove:hover {
        background: #e06060;
        border-color: #d05050;
        color: #fff;
    }
</style>
