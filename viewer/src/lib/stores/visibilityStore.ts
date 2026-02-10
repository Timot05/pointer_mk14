import { writable } from 'svelte/store';

// Create stores for visibility settings
export const showModel = writable(true);
export const showPoints = writable(true); 