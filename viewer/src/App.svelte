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
        | { type: '3d'; id: number; nodes: ModelNode[]; variables: ModelVariable[]; controls: ModelVariable[] };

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

    // Per-model configs for runtime re-solving
    let modelConfigs: Record<number, ModelConfig> = {};
    let configVersion = 0;
    let updateInFlight: Record<number, boolean> = {};
    let updateDirty: Record<number, boolean> = {};

    function getConfig(modelId: number): ModelConfig {
        if (!modelConfigs[modelId]) {
            modelConfigs[modelId] = { free_vars: [], var_values: {} };
        }
        return modelConfigs[modelId];
    }

    async function updateModel(modelId: number) {
        if (updateInFlight[modelId]) {
            updateDirty[modelId] = true;
            return;
        }
        updateInFlight[modelId] = true;
        try {
            const config = getConfig(modelId);
            const response = await fetch(`http://localhost:2014/model/${modelId}`, {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(config),
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data = await response.json();
            // Patch the section in-place
            for (const section of sections) {
                if (section.type === '3d' && section.id === modelId) {
                    section.nodes = data.nodes;
                    section.variables = data.variables;
                    if (data.controls) section.controls = data.controls;
                }
            }
            sections = sections; // trigger reactivity
        } catch (error) {
            console.error('Error updating model:', error);
        }
        updateInFlight[modelId] = false;
        if (updateDirty[modelId]) {
            updateDirty[modelId] = false;
            updateModel(modelId);
        }
    }

    function setVarValue(modelId: number, varId: number, value: number) {
        const config = getConfig(modelId);
        config.var_values[varId] = value;
        configVersion++;
        updateModel(modelId);
    }

    function toggleFreeVar(modelId: number, varId: number) {
        const config = getConfig(modelId);
        const idx = config.free_vars.indexOf(varId);
        if (idx >= 0) {
            config.free_vars.splice(idx, 1);
        } else {
            config.free_vars.push(varId);
        }
        configVersion++;
        updateModel(modelId);
    }

    function isToggledFree(modelId: number, varId: number): boolean {
        const config = getConfig(modelId);
        return config.free_vars.includes(varId);
    }

    function getDisplayValue(modelId: number, v: ModelVariable): number {
        const config = getConfig(modelId);
        if (varId(v) in config.var_values) {
            return config.var_values[varId(v)];
        }
        return v.value;
    }

    function varId(v: ModelVariable): number {
        return v.id;
    }

    function startDrag(modelId: number, v: ModelVariable, startX: number) {
        const startVal = getDisplayValue(modelId, v);
        const sensitivity = 0.005;

        function onMove(e: MouseEvent) {
            const dx = e.clientX - startX;
            setVarValue(modelId, varId(v), startVal + dx * sensitivity);
        }

        function onUp() {
            window.removeEventListener('mousemove', onMove);
            window.removeEventListener('mouseup', onUp);
        }

        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
    }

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
show [kneePitch]

let kneePitch = -0.4
solve ()
show [kneePitch]`,
        },
    ];

    function loadExample(code: string) {
        loadDropdownOpen = false;
        page = 'main';
        modelConfigs = {};
        configVersion = 0;
        if (editorRef) {
            editorRef.setCode(code);
        }
    }

    async function fetchOutput() {
        try {
            const response = await fetch('http://localhost:2014/output');
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            sections = data;
            requestAnimationFrame(() => {
                if (mainEl) mainEl.scrollTop = mainEl.scrollHeight;
            });
        } catch (error) {
            console.error('Error fetching output:', error);
        }
    }

    async function evalCode(code: string) {
        modelConfigs = {};
        configVersion = 0;
        try {
            const response = await fetch('http://localhost:2014/eval', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ code }),
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            sections = data;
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
    }

    onMount(async () => {
        window.addEventListener('click', handleWindowClick);
        await fetchInitialCode();
        await evalCode(initialCode);
        setupSSE();
    });

    onDestroy(() => {
        window.removeEventListener('click', handleWindowClick);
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
                    {#if section.controls.length > 0}
                        <div class="controls-strip">
                            {#each section.controls as v (v.id)}
                                <div class="control-row">
                                    <button
                                        class="free-toggle"
                                        class:active={v.status === 'free' || v.status === 'solved' || isToggledFree(section.id, v.id)}
                                        on:click={() => toggleFreeVar(section.id, v.id)}
                                        title="Toggle free variable"
                                    >?</button>
                                    <span class="control-name">{v.name}</span>
                                    <span
                                        class="control-value"
                                        on:mousedown={(e) => startDrag(section.id, v, e.clientX)}
                                    >{v.value.toFixed(4)}</span>
                                </div>
                            {/each}
                        </div>
                    {/if}
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{ nodes: section.nodes, variables: section.variables }}
                            onNodeHover={(node) => {
                                highlightSpans = node.spans?.length ? node.spans : null;
                            }}
                            onNodeHoverEnd={() => {
                                highlightSpans = null;
                            }}
                        />
                    </div>
                {/if}
            {/each}
        </main>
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

    .controls-strip {
        display: flex;
        flex-wrap: wrap;
        gap: 4px 16px;
        padding: 6px 8px;
        background: #F5F0E4;
        border: 1px solid #D5D0C4;
        border-bottom: none;
        border-radius: 2px 2px 0 0;
        margin-top: 12px;
        font-size: 13px;
    }

    .control-row {
        display: flex;
        align-items: center;
        gap: 6px;
    }

    .free-toggle {
        width: 18px;
        height: 18px;
        padding: 0;
        border: 1px solid #999;
        border-radius: 3px;
        background: #FEFCF3;
        color: #999;
        font-size: 11px;
        font-weight: bold;
        cursor: pointer;
        line-height: 1;
        display: flex;
        align-items: center;
        justify-content: center;
    }

    .free-toggle.active {
        background: #333;
        color: #FEFCF3;
        border-color: #333;
    }

    .control-name {
        color: #555;
        font-weight: bold;
    }

    .control-value {
        color: #333;
        cursor: ew-resize;
        user-select: none;
        padding: 1px 4px;
        border-radius: 2px;
    }

    .control-value:hover {
        background: #E8E3D6;
    }
</style>
