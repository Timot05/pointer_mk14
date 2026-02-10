import { writable } from 'svelte/store';

export const cameraPosition = writable([0.1, 0.1, 0.1]);
export const cameraTarget = writable([0, 0, 0]); 