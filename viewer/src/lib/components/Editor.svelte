<script lang="ts">
    import { onMount, onDestroy } from 'svelte';
    import { EditorView, keymap, lineNumbers, highlightActiveLine, highlightActiveLineGutter, Decoration } from '@codemirror/view';
    import { EditorState, StateEffect, StateField } from '@codemirror/state';
    import { defaultKeymap, history, historyKeymap, toggleComment, indentWithTab } from '@codemirror/commands';
    import { syntaxHighlighting, defaultHighlightStyle, bracketMatching, indentUnit } from '@codemirror/language';
    import { Prec } from '@codemirror/state';

    export let initialCode: string = '';
    export let onEval: (code: string) => void = () => {};
    export let highlightSpans: [number, number][] | null = null;

    export function setCode(code: string) {
        if (!view) return;
        view.dispatch({
            changes: { from: 0, to: view.state.doc.length, insert: code },
        });
    }

    export function getCode(): string {
        return view?.state.doc.toString() ?? '';
    }

    const setHighlight = StateEffect.define<{ from: number; to: number }[] | null>();

    const highlightField = StateField.define({
        create() {
            return Decoration.none;
        },
        update(decorations, tr) {
            for (const e of tr.effects) {
                if (e.is(setHighlight)) {
                    if (e.value && e.value.length > 0) {
                        const ranges = e.value
                            .map(({ from, to }) => Decoration.mark({ class: 'cm-highlight' }).range(from, to));
                        return Decoration.set(ranges, true);
                    }
                    return Decoration.none;
                }
            }
            return decorations;
        },
        provide: (f) => EditorView.decorations.from(f),
    });

    let container: HTMLDivElement;
    let view: EditorView;
    let debounceTimer: ReturnType<typeof setTimeout>;

    const theme = EditorView.theme({
        '&': {
            height: '100%',
            fontSize: '13px',
        },
        '.cm-content': {
            fontFamily: 'monospace',
            padding: '8px 0',
        },
        '.cm-gutters': {
            background: '#F5F0E4',
            borderRight: '1px solid #D5D0C4',
            color: '#999',
        },
        '.cm-activeLineGutter': {
            background: '#EDE8D8',
        },
        '.cm-activeLine': {
            background: '#F5F0E410',
        },
        '&.cm-focused .cm-cursor': {
            borderLeftColor: '#333',
        },
        '&.cm-focused .cm-selectionBackground, .cm-selectionBackground': {
            background: '#D5D0C480',
        },
    });

    function handleChange(code: string) {
        clearTimeout(debounceTimer);
        debounceTimer = setTimeout(() => {
            onEval(code);
        }, 500);
    }

    onMount(() => {
        const state = EditorState.create({
            doc: initialCode,
            extensions: [
                lineNumbers(),
                highlightActiveLine(),
                highlightActiveLineGutter(),
                history(),
                bracketMatching(),
                syntaxHighlighting(defaultHighlightStyle),
                EditorState.languageData.of(() => [{ commentTokens: { line: "//" } }]),
                indentUnit.of("    "),
                EditorState.tabSize.of(4),
                keymap.of([indentWithTab, ...defaultKeymap, ...historyKeymap]),
                Prec.high(keymap.of([{ key: "Mod-/", run: toggleComment }])),
                highlightField,
                theme,
                EditorView.updateListener.of((update) => {
                    if (update.docChanged) {
                        handleChange(update.state.doc.toString());
                    }
                }),
            ],
        });

        view = new EditorView({
            state,
            parent: container,
        });

        if (initialCode) {
            onEval(initialCode);
        }
    });

    $: if (view) {
        if (highlightSpans && highlightSpans.length > 0) {
            const docLen = view.state.doc.length;
            const ranges = highlightSpans.map(([from, to]) => ({
                from: Math.min(from, docLen),
                to: Math.min(to, docLen),
            }));
            view.dispatch({
                effects: setHighlight.of(ranges),
                selection: { anchor: ranges[0].from },
                scrollIntoView: true,
            });
        } else {
            view.dispatch({ effects: setHighlight.of(null) });
        }
    }

    onDestroy(() => {
        clearTimeout(debounceTimer);
        if (view) view.destroy();
    });
</script>

<div class="editor-container" bind:this={container}></div>

<style>
    .editor-container {
        height: 100%;
        overflow: auto;
    }

    .editor-container :global(.cm-editor) {
        height: 100%;
    }

    .editor-container :global(.cm-highlight) {
        background: #FFE08C;
    }
</style>
