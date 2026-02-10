import { writable } from 'svelte/store';

export type TransformMode = 'translate' | 'rotate' | 'scale' | null;

export const transformMode = writable<TransformMode>(null);

export function setTransformMode(mode: TransformMode) {
    transformMode.set(mode);
}

export function clearTransformMode() {
    transformMode.set(null);
} 