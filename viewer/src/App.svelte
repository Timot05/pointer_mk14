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
        | { type: '3d'; id: number; nodes: ModelNode[]; variables: ModelVariable[] }
        | { type: 'slider'; name: string; value: number; min: number; max: number };

    let sections: OutputSection[] = [];
    let eventSource: EventSource | null = null;
    let mainEl: HTMLElement;
    let initialCode = '';
    let highlightSpans: [number, number][] | null = null;

    let sliderValues: Record<string, number> = {};
    let currentCode: string = '';
    let sliderRequestInFlight = false;
    let sliderDirty = false;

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
        {
            name: 'Slider demo',
            code: `let angle = slider "angle"
rx angle origin
tz 0.3 pop
ry angle pop
tz 0.3 pop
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

    async function evalCode(code: string, sliderUpdate = false) {
        // Reset slider values when editor code changes
        if (code !== currentCode) {
            sliderValues = {};
            currentCode = code;
        }
        try {
            const response = await fetch('http://localhost:2014/eval', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ code, sliders: sliderValues }),
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data: OutputSection[] = await response.json();
            // Initialize new slider values from response, preserve existing ones
            for (const section of data) {
                if (section.type === 'slider' && !(section.name in sliderValues)) {
                    sliderValues[section.name] = section.value;
                }
            }
            if (sliderUpdate && sections.length === data.length) {
                // Patch in-place: update 3D section data without replacing the array,
                // so ThrelteViewer components stay mounted
                for (let i = 0; i < data.length; i++) {
                    const old = sections[i];
                    const next = data[i];
                    if (next.type === '3d' && old.type === '3d') {
                        old.nodes = next.nodes;
                        old.variables = next.variables;
                    }
                }
                sections = sections; // trigger Svelte reactivity
            } else {
                sections = data;
                requestAnimationFrame(() => {
                    if (mainEl) mainEl.scrollTop = mainEl.scrollHeight;
                });
            }
        } catch (error) {
            console.error('Error evaluating code:', error);
        }
    }

    async function flushSliderUpdate() {
        if (sliderRequestInFlight) {
            sliderDirty = true;
            return;
        }
        sliderRequestInFlight = true;
        await evalCode(currentCode, true);
        sliderRequestInFlight = false;
        if (sliderDirty) {
            sliderDirty = false;
            flushSliderUpdate();
        }
    }

    function handleSliderChange(name: string, value: number) {
        sliderValues[name] = value;
        sliderValues = sliderValues; // trigger reactivity
        flushSliderUpdate();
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
                {:else if section.type === 'slider'}
                    <div class="slider-section">
                        <label class="slider-label">{section.name}</label>
                        <input
                            type="range"
                            min={section.min}
                            max={section.max}
                            step="0.01"
                            value={sliderValues[section.name] ?? section.value}
                            on:input={(e) => handleSliderChange(section.name, parseFloat(e.currentTarget.value))}
                            class="slider-input"
                        />
                        <span class="slider-value">{(sliderValues[section.name] ?? section.value).toFixed(3)}</span>
                    </div>
                {:else if section.type === '3d'}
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

    .slider-section {
        display: flex;
        align-items: center;
        gap: 10px;
        padding: 6px 0;
        font-family: monospace;
        font-size: 13px;
    }

    .slider-label {
        min-width: 80px;
        color: #555;
        font-weight: bold;
    }

    .slider-input {
        flex: 1;
        height: 4px;
        appearance: none;
        background: #D5D0C4;
        border-radius: 2px;
        outline: none;
        cursor: pointer;
    }

    .slider-input::-webkit-slider-thumb {
        appearance: none;
        width: 14px;
        height: 14px;
        border-radius: 50%;
        background: #333;
        cursor: pointer;
    }

    .slider-input::-moz-range-thumb {
        width: 14px;
        height: 14px;
        border-radius: 50%;
        background: #333;
        border: none;
        cursor: pointer;
    }

    .slider-value {
        min-width: 50px;
        text-align: right;
        color: #666;
    }
</style>
