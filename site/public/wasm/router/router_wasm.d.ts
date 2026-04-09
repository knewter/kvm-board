/* tslint:disable */
/* eslint-disable */

/**
 * WASM-exposed SA placer using the real engine.
 */
export class WasmPlacer {
    free(): void;
    [Symbol.dispose](): void;
    constructor();
    /**
     * Run SA placement.
     *
     * `components_json`: JSON array of components (see JsComponent).
     * `board_w`, `board_h`: board dimensions.
     * `max_iters`: SA iteration count.
     *
     * Returns JSON: {"placements": [...], "wirelength": f64}
     */
    place(components_json: string, board_w: number, board_h: number, max_iters: number): string;
}

/**
 * WASM-exposed router using the real VG engine.
 */
export class WasmRouter {
    free(): void;
    [Symbol.dispose](): void;
    /**
     * Add an axis-aligned rectangle obstacle.
     */
    add_obstacle(x_min: number, y_min: number, x_max: number, y_max: number, net: string, layer: number): void;
    clear(): void;
    constructor();
    obstacle_count(): number;
    /**
     * Get obstacles as JSON for visualization.
     */
    obstacles_json(): string;
    /**
     * Route between two points using the real VG A* engine.
     * Returns JSON: {"path": [[x1,y1], [x2,y2], ...], "segments": N}
     */
    route(src_x: number, src_y: number, tgt_x: number, tgt_y: number, net: string, layer: number): string;
}

export type InitInput = RequestInfo | URL | Response | BufferSource | WebAssembly.Module;

export interface InitOutput {
    readonly memory: WebAssembly.Memory;
    readonly __wbg_wasmplacer_free: (a: number, b: number) => void;
    readonly __wbg_wasmrouter_free: (a: number, b: number) => void;
    readonly wasmplacer_place: (a: number, b: number, c: number, d: number, e: number, f: number) => [number, number];
    readonly wasmrouter_add_obstacle: (a: number, b: number, c: number, d: number, e: number, f: number, g: number, h: number) => void;
    readonly wasmrouter_clear: (a: number) => void;
    readonly wasmrouter_new: () => number;
    readonly wasmrouter_obstacle_count: (a: number) => number;
    readonly wasmrouter_obstacles_json: (a: number) => [number, number];
    readonly wasmrouter_route: (a: number, b: number, c: number, d: number, e: number, f: number, g: number, h: number) => [number, number];
    readonly wasmplacer_new: () => number;
    readonly __wbindgen_exn_store: (a: number) => void;
    readonly __externref_table_alloc: () => number;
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
