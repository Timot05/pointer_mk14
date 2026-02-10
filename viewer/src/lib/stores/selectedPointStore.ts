import { writable } from 'svelte/store';

export const selectedPointId = writable<string | null>(null);
