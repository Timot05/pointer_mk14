<script lang="ts">
    import ThrelteViewer from './lib/components/ThrelteViewer.svelte';
    import Editor from './lib/components/Editor.svelte';
    import HelpPage from './lib/components/HelpPage.svelte';
    import PlotChart from './lib/components/PlotChart.svelte';
    import PlotChart3D from './lib/components/PlotChart3D.svelte';
    import SurfacePlot3D from './lib/components/SurfacePlot3D.svelte';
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
        | { type: 'text'; content: string; verbose?: boolean }
        | { type: '3d'; id: number; nodes: ModelNode[]; variables: ModelVariable[]; controls: ModelVariable[]; meshes?: { url: string; node_id: number }[] }
        | { type: 'plot'; points: [number, number][] }
        | { type: 'plot3d'; points: [number, number, number][] }
        | { type: 'surface3d'; rows: [number, number, number][][] }
        | { type: 'animation'; frames: { nodes: ModelNode[]; meshes: { url: string; node_id: number }[] }[] };

    type ModelConfig = {
        free_vars: number[];
        var_values: Record<number, number>;
    };

    let sections: OutputSection[] = [];
    let mainEl: HTMLElement;
    let initialCode = '';
    let highlightSpans: [number, number][] | null = null;

    let page: 'main' | 'help' = 'main';
    let loadDropdownOpen = false;
    let editorRef: Editor;
    let showVerbose = false;
    let evaluating = false;
    let spinnerFrame = 0;
    let spinnerInterval: ReturnType<typeof setInterval> | null = null;
    const spinnerChars = ['⠋','⠙','⠹','⠸','⠼','⠴','⠦','⠧','⠇','⠏'];

    // Per-model configs for runtime re-solving
    let modelConfigs: Record<number, ModelConfig> = {};
    let configVersion = 0;
    let updateInFlight: Record<number, boolean> = {};
    let updateDirty: Record<number, boolean> = {};

    // Animation playback state (keyed by section index)
    let animationPlaying: Record<number, boolean> = {};
    let animationFrame: Record<number, number> = {};
    let animationRafId: Record<number, number | null> = {};
    let animationLastTime: Record<number, number> = {};
    const ANIMATION_FPS = 30;

    function toggleAnimation(idx: number, frameCount: number) {
        if (animationPlaying[idx]) {
            // Pause
            animationPlaying[idx] = false;
            if (animationRafId[idx] != null) {
                cancelAnimationFrame(animationRafId[idx]!);
                animationRafId[idx] = null;
            }
        } else {
            // Play
            animationPlaying[idx] = true;
            animationLastTime[idx] = performance.now();
            const step = (now: number) => {
                if (!animationPlaying[idx]) return;
                const elapsed = now - animationLastTime[idx];
                if (elapsed >= 1000 / ANIMATION_FPS) {
                    animationLastTime[idx] = now;
                    const cur = animationFrame[idx] || 0;
                    animationFrame[idx] = (cur + 1) % frameCount;
                }
                animationRafId[idx] = requestAnimationFrame(step);
            };
            animationRafId[idx] = requestAnimationFrame(step);
        }
    }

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
            const response = await fetch(`/model/${modelId}`, {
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
                    if (data.meshes) section.meshes = data.meshes;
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
show []`,
        },
        {
            name: 'Rotation chain',
            code: `let angle = 0.5
rx angle origin
tz 0.2 pop
ry angle pop
tz 0.2 pop
show []`,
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

rxyz pistonRefRight
let pistonRightOp = tzfree pop
rxy pistonRightOp
collapse calfPistonArrivalRight pop

rxyz pistonRefLeft
let pistonleftOp = tzfree pop
rxy pistonleftOp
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

solve ()
show [kneePitch; footPitch; footRoll]`,
        },
        {
            name: 'Hand',
            code: `let BodyLast = fun oneFn twoFn someList ->
    rev someList
    drop 1 pop
    rev pop
    oneFn pop
    last someList
    twoFn pop
end

let phalange_angle = 0

let fingerLocs = [tx 0.098 >> ty 0.028; tx 0.1; tx 0.095 >> ty -0.025; tx 0.085 >> ty -0.05; tx 0.05 >> ty 0.04 >> rz 0.849]
let sectionLength = ry phalange_angle >> tx 0.03
let trapLength = rz -0.319 >> tx 0.02
let yawLength = tx 0.004

let makeFinger = fun atPos ->
    cons yawLength (repeat 3 sectionLength)
    scan app pop atPos
end

let makeThumb = fun atPos ->
    [trapLength; sectionLength]
    scan app pop atPos
end

let makeHand = fun atPos ->
    map (app atPos) fingerLocs
    BodyLast (map makeFinger) makeThumb pop
end

makeHand origin

show [phalange_angle]`,
        },
    ];

    function loadExample(code: string) {
        loadDropdownOpen = false;
        modelConfigs = {};
        configVersion = 0;
        if (page !== 'main') {
            initialCode = code;
            page = 'main';
        } else if (editorRef) {
            editorRef.setCode(code);
        }
    }

    async function evalCode(code: string) {
        modelConfigs = {};
        configVersion = 0;
        // Stop any running animations
        for (const id of Object.keys(animationRafId)) {
            const rafId = animationRafId[Number(id)];
            if (rafId != null) cancelAnimationFrame(rafId);
        }
        animationPlaying = {};
        animationFrame = {};
        animationRafId = {};
        animationLastTime = {};
        evaluating = true;
        spinnerFrame = 0;
        spinnerInterval = setInterval(() => { spinnerFrame = (spinnerFrame + 1) % spinnerChars.length; }, 80);
        try {
            const response = await fetch('/eval', {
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
        if (spinnerInterval) { clearInterval(spinnerInterval); spinnerInterval = null; }
        evaluating = false;
    }

    function handleWindowClick(e: MouseEvent) {
        if (loadDropdownOpen) {
            const target = e.target as HTMLElement;
            if (!target.closest('.nav-item')) {
                loadDropdownOpen = false;
            }
        }
    }

    onMount(() => {
        window.addEventListener('click', handleWindowClick);
    });

    onDestroy(() => {
        window.removeEventListener('click', handleWindowClick);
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
            <span class="nav-link" on:click={() => { if (editorRef) initialCode = editorRef.getCode(); page = 'help'; loadDropdownOpen = false; }}>Help</span>
        </nav>
    </header>
    {#if page === 'help'}
        <HelpPage />
    {:else}
    <div class="content">
        <aside class="editor-pane">
            {#if initialCode !== undefined}
                <Editor bind:this={editorRef} {initialCode} onEval={evalCode} {highlightSpans} />
            {/if}
        </aside>
        <div class="output-pane">
            <label class="verbose-toggle">
                <input type="checkbox" bind:checked={showVerbose} />
                <span>verbose</span>
            </label>
        <main bind:this={mainEl}>
            {#if sections.length === 0}
                <pre class="empty">waiting for compiler output...</pre>
            {/if}
            {#each sections as section, i}
                {#if section.type === 'text' && section.verbose === true && !showVerbose}
                    <!-- hidden -->
                {:else}
                {#if i > 0}
                    <hr class="section-divider" />
                {/if}
                {#if section.type === 'text'}
                    <pre>{section.content}</pre>
                {:else if section.type === 'plot'}
                    <PlotChart points={section.points} />
                {:else if section.type === 'plot3d'}
                    <PlotChart3D points={section.points} />
                {:else if section.type === 'surface3d'}
                    <SurfacePlot3D rows={section.rows} />
                {:else if section.type === 'animation'}
                    <div class="animation-controls">
                        <button on:click={() => toggleAnimation(i, section.frames.length)}>
                            {animationPlaying[i] ? '⏸' : '▶'}
                        </button>
                        <input type="range" min={0} max={section.frames.length - 1}
                            bind:value={animationFrame[i]}
                            on:input={() => { animationPlaying[i] = false; if (animationRafId[i] != null) { cancelAnimationFrame(animationRafId[i]); animationRafId[i] = null; } }}
                        />
                        <span>{(animationFrame[i] || 0) + 1} / {section.frames.length}</span>
                    </div>
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{
                                nodes: section.frames[animationFrame[i] || 0]?.nodes || [],
                                variables: [],
                                meshes: section.frames[animationFrame[i] || 0]?.meshes || []
                            }}
                        />
                    </div>
                {:else if section.type === '3d'}
                    {#if section.controls.length > 0}
                        <div class="controls-strip">
                            {#each section.controls as v (v.id)}
                                {@const isFree = v.status === 'free' || v.status === 'solved' || isToggledFree(section.id, v.id)}
                                <div class="control-row">
                                    <span class="control-name">{v.name}</span>
                                    <span
                                        class="control-value"
                                        class:disabled={isFree}
                                        on:mousedown={(e) => { if (!isFree) startDrag(section.id, v, e.clientX); }}
                                    >{v.value.toFixed(4)}</span>
                                    <label class="free-toggle" title="Unknown (let the solver decide)">
                                        <input
                                            type="checkbox"
                                            checked={isFree}
                                            on:change={() => toggleFreeVar(section.id, v.id)}
                                        />
                                        <span>?</span>
                                    </label>
                                </div>
                            {/each}
                        </div>
                    {/if}
                    <div class="viewer-block">
                        <ThrelteViewer
                            compiledModel={{ nodes: section.nodes, variables: section.variables, meshes: section.meshes || [] }}
                            onNodeHover={(node) => {
                                highlightSpans = node.spans?.length ? node.spans : null;
                            }}
                            onNodeHoverEnd={() => {
                                highlightSpans = null;
                            }}
                        />
                    </div>
                {/if}
                {/if}
            {/each}
        </main>
            {#if evaluating}
                <div class="eval-toast">{spinnerChars[spinnerFrame]} Evaluating</div>
            {/if}
        </div>
    </div>
    {/if}
</div>

<style>
    .page {
        display: flex;
        flex-direction: column;
        height: 100vh;
        font-family: 'IBM Plex Sans', sans-serif;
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
        color: #55775C;
    }

    .logo:hover {
        color: #3d5a43;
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
        height: 100%;
        overflow-y: auto;
        padding: 16px;
    }

    pre {
        margin: 0 0 12px 0;
        white-space: pre-wrap;
        word-wrap: break-word;
        font-family: 'IBM Plex Mono', monospace;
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

    .animation-controls {
        display: flex;
        align-items: center;
        gap: 8px;
        padding: 6px 8px;
        background: #F5F0E4;
        border: 1px solid #D5D0C4;
        border-bottom: none;
        border-radius: 2px 2px 0 0;
        margin-top: 12px;
        font-size: 13px;
        font-family: 'IBM Plex Mono', monospace;
    }

    .animation-controls button {
        background: none;
        border: 1px solid #D5D0C4;
        border-radius: 3px;
        cursor: pointer;
        padding: 2px 8px;
        font-size: 14px;
        line-height: 1;
    }

    .animation-controls button:hover {
        background: #E8E3D6;
    }

    .animation-controls input[type="range"] {
        flex: 1;
        accent-color: #80BE8C;
        height: 4px;
        -webkit-appearance: none;
        appearance: none;
        background: #D5D0C4;
        border-radius: 2px;
        outline: none;
    }

    .animation-controls input[type="range"]::-webkit-slider-thumb {
        -webkit-appearance: none;
        appearance: none;
        width: 6px;
        height: 14px;
        border-radius: 2px;
        background: #80BE8C;
        cursor: pointer;
    }

    .animation-controls input[type="range"]::-moz-range-thumb {
        width: 6px;
        height: 14px;
        border-radius: 2px;
        background: #80BE8C;
        border: none;
        cursor: pointer;
    }

    .animation-controls input[type="range"]::-moz-range-track {
        height: 4px;
        background: #D5D0C4;
        border-radius: 2px;
    }

    .animation-controls span {
        color: #666;
        white-space: nowrap;
    }

    .control-row {
        display: flex;
        align-items: center;
        gap: 6px;
    }

    .free-toggle {
        display: flex;
        align-items: center;
        gap: 3px;
        cursor: pointer;
        font-size: 11px;
        color: #999;
        user-select: none;
    }

    .free-toggle input {
        margin: 0;
        cursor: pointer;
        accent-color: #80BE8C;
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

    .control-value.disabled {
        color: #bbb;
        cursor: default;
    }

    .control-value.disabled:hover {
        background: transparent;
    }

    .output-pane {
        position: relative;
        flex: 1;
        overflow: hidden;
    }

    .verbose-toggle {
        position: absolute;
        top: 8px;
        right: 8px;
        z-index: 10;
        display: flex;
        align-items: center;
        gap: 4px;
        font-size: 12px;
        color: #999;
        cursor: pointer;
        user-select: none;
        background: #F5F0E4;
        border: 1px solid #D5D0C4;
        border-radius: 3px;
        padding: 3px 8px;
    }

    .verbose-toggle:hover {
        color: #666;
    }

    .verbose-toggle input {
        margin: 0;
        cursor: pointer;
        accent-color: #80BE8C;
    }

    .eval-toast {
        position: absolute;
        bottom: 12px;
        left: 50%;
        transform: translateX(-50%);
        background: #333;
        color: #fff;
        font-family: 'IBM Plex Mono', monospace;
        font-size: 12px;
        padding: 6px 16px;
        border-radius: 4px;
        opacity: 0.85;
        pointer-events: none;
    }
</style>
