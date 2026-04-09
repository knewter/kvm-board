/* tslint:disable */
/* eslint-disable */

/**
 * The WASM-exposed router instance.
 * Holds obstacles and provides routing.
 */
export class WasmRouter {
    free(): void;
    [Symbol.dispose](): void;
    /**
     * Add an axis-aligned rectangle obstacle.
     * `net` is the net name that owns this obstacle (will not block routes for the same net).
     */
    add_obstacle(x_min: number, y_min: number, x_max: number, y_max: number, net: string): void;
    /**
     * Clear all obstacles.
     */
    clear(): void;
    /**
     * Create a new empty router.
     */
    constructor();
    /**
     * Number of obstacles currently stored.
     */
    obstacle_count(): number;
    /**
     * Get all obstacles as a JSON array for visualization.
     */
    obstacles_json(): string;
    /**
     * Route between two points, returning the path as a JSON string.
     *
     * Input: `{"src": [x1, y1], "tgt": [x2, y2], "net": "NET_NAME"}`
     * Output: `{"path": [[x1,y1], [x2,y2], ...], "nodes_explored": N}`
     *
     * If no path exists, `path` will be `null`.
     */
    route(request_json: string): string;
}

export type InitInput = RequestInfo | URL | Response | BufferSource | WebAssembly.Module;

export interface InitOutput {
    readonly memory: WebAssembly.Memory;
    readonly __wbg_wasmrouter_free: (a: number, b: number) => void;
    readonly wasmrouter_add_obstacle: (a: number, b: number, c: number, d: number, e: number, f: number, g: number) => void;
    readonly wasmrouter_clear: (a: number) => void;
    readonly wasmrouter_new: () => number;
    readonly wasmrouter_obstacle_count: (a: number) => number;
    readonly wasmrouter_obstacles_json: (a: number) => [number, number];
    readonly wasmrouter_route: (a: number, b: number, c: number) => [number, number];
    readonly __wbindgen_externrefs: WebAssembly.Table;
    readonly __wbindgen_malloc: (a: number, b: number) => number;
    readonly __wbindgen_realloc: (a: number, b: number, c: number, d: number) => number;
    readonly __wbindgen_free: (a: number, b: number, c: number) => void;
    readonly __wbindgen_start: () => void;
}

export type SyncInitInput = BufferSource | WebAssembly.Module;

/**
 * Instantiates the given `module`, which can either be bytes or
 * a precompiled `WebAssembly.Module`.
 *
 * @param {{ module: SyncInitInput }} module - Passing `SyncInitInput` directly is deprecated.
 *
 * @returns {InitOutput}
 */
export function initSync(module: { module: SyncInitInput } | SyncInitInput): InitOutput;

/**
 * If `module_or_path` is {RequestInfo} or {URL}, makes a request and
 * for everything else, calls `WebAssembly.instantiate` directly.
 *
 * @param {{ module_or_path: InitInput | Promise<InitInput> }} module_or_path - Passing `InitInput` directly is deprecated.
 *
 * @returns {Promise<InitOutput>}
 */
export default function __wbg_init (module_or_path?: { module_or_path: InitInput | Promise<InitInput> } | InitInput | Promise<InitInput>): Promise<InitOutput>;
