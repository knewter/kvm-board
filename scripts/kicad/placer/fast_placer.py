"""Fast analytical placer — no autograd, pure tensor math on GPU or CPU.

Replaces AnalyticalPlacer.place() with a loop that computes gradients
analytically. Zero autograd overhead means:
- No computation graph building
- No retain_graph / backward calls
- Everything is torch.no_grad() tensor ops
- GPU stays saturated (no Python↔C++ graph round trips)

For 70 components on RTX 4090: target <5s (vs 100s with autograd).
"""
from __future__ import annotations

import math
import os
import time

import torch
from torch import Tensor

from placer.fast_grad import wl_lse_grad, near_constraint_grad, density_bell_grad
from placer.netlist import Netlist

MM_TO_UM = 1_000.0

if os.environ.get("KVM_PLACER_DETERMINISTIC", "1").lower() not in {"0", "false", "no"}:
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")


def pair_bundle_normalization(pin_comp_idx: Tensor, net_mask: Tensor) -> list[float]:
    """Return WL scaling factors for repeated two-terminal component pairs.

    PCB buses often appear as many two-pin nets between the same two
    components. Treating each lane as a full-strength placement spring
    over-pulls dense buses; the router/congestion terms should model demand.
    For placement topology, normalize each repeated component pair so the
    bundle contributes roughly one full spring.
    """
    comp_idx_cpu = pin_comp_idx.detach().cpu()
    mask_cpu = net_mask.detach().cpu()
    keys: list[tuple[int, int] | None] = []
    counts: dict[tuple[int, int], int] = {}

    for row in range(comp_idx_cpu.shape[0]):
        valid = comp_idx_cpu[row][mask_cpu[row]].tolist()
        unique = sorted(set(int(idx) for idx in valid))
        if len(unique) != 2:
            keys.append(None)
            continue
        key = (unique[0], unique[1])
        keys.append(key)
        counts[key] = counts.get(key, 0) + 1

    return [
        1.0 / counts[key] if key is not None and counts.get(key, 1) > 1 else 1.0
        for key in keys
    ]


def place_fast(
    board_w_mm: float,
    board_h_mm: float,
    comp_refs: list[str],
    comp_widths_mm: list[float],
    comp_heights_mm: list[float],
    fixed_mask: list[bool],
    netlist: Netlist,
    near_pairs: list[tuple[int, int]],
    near_max_dists: list[float],
    bga_indices: list[int] | None = None,
    bga_radii_mm: list[float] | None = None,
    max_iterations: int = 2000,
    device: str = "auto",
    gamma_step: int = 400,
    target_density: float = 0.5,
    density_bin_size_mm: float = 1.0,
    w_dn: float = 2.0,
    w_nr: float = 1.0,
    lr_scale: float = 1.0,
    momentum: float = 0.9,
    initial_positions: dict[int, tuple[float, float]] | None = None,
    net_weights: dict[str, float] | None = None,
    exclusion_zones_mm: list[tuple[float, float, float, float]] | None = None,
    module_pairs: list[tuple[int, int, float]] | None = None,
    seed: int = 42,
) -> Tensor:
    """Run Nesterov gradient descent with analytical gradients.

    Returns (N, 2) positions in mm.
    """
    if device == "auto":
        device = "cuda" if torch.cuda.is_available() else "cpu"
    dev = torch.device(device)
    deterministic = os.environ.get("KVM_PLACER_DETERMINISTIC", "1").lower() not in {"0", "false", "no"}
    if deterministic:
        try:
            torch.use_deterministic_algorithms(True, warn_only=True)
        except TypeError:
            torch.use_deterministic_algorithms(True)
        torch.backends.cuda.matmul.allow_tf32 = False
        torch.backends.cudnn.benchmark = False
    torch.manual_seed(seed)
    if dev.type == "cuda":
        torch.cuda.manual_seed_all(seed)
    print(f"  fast_placer: device={dev}, components={len(comp_refs)}")

    N = len(comp_refs)
    board_w = board_w_mm * MM_TO_UM
    board_h = board_h_mm * MM_TO_UM

    widths = torch.tensor([w * MM_TO_UM for w in comp_widths_mm], dtype=torch.float32, device=dev)
    heights = torch.tensor([h * MM_TO_UM for h in comp_heights_mm], dtype=torch.float32, device=dev)
    fixed = torch.tensor(fixed_mask, dtype=torch.bool, device=dev)
    fixed_2d = fixed.unsqueeze(1).expand(N, 2)

    # Initial positions: uniform grid
    margin = max(board_w_mm, board_h_mm) * 0.05
    usable_w = board_w_mm - 2 * margin
    usable_h = board_h_mm - 2 * margin
    cols = max(1, int(math.ceil(math.sqrt(N * usable_w / usable_h))))
    rows = max(1, int(math.ceil(N / cols)))
    step_x = usable_w / max(cols, 1)
    step_y = usable_h / max(rows, 1)

    init_mm = torch.empty((N, 2), dtype=torch.float32, device=dev)
    for i in range(N):
        init_mm[i, 0] = margin + step_x * (i % cols + 0.5)
        init_mm[i, 1] = margin + step_y * (i // cols + 0.5)

    # Override with explicit initial positions (e.g., edge connectors)
    if initial_positions:
        for idx, (px, py) in initial_positions.items():
            init_mm[idx, 0] = px
            init_mm[idx, 1] = py

    pos = init_mm * MM_TO_UM  # work in µm
    velocity = torch.zeros_like(pos)
    beta = momentum

    # Netlist tensors
    tensors = netlist.build_tensors(comp_refs, device=dev)
    pin_comp_idx = tensors["pin_comp_idx"]
    pin_offset_x = tensors["pin_offset_x"] * MM_TO_UM
    pin_offset_y = tensors["pin_offset_y"] * MM_TO_UM
    net_mask = tensors["net_mask"]

    # Per-net weight tensor for WL-LSE (feedback from routing failures plus
    # generic bus-bundle normalization).
    net_names = tensors.get("net_names", [])
    wl_net_weights = None
    if net_names:
        w_list = [float(net_weights.get(name, 1.0)) if net_weights else 1.0 for name in net_names]
        bundle_scale = pair_bundle_normalization(pin_comp_idx, net_mask)
        normalized = sum(1 for scale in bundle_scale if scale < 1.0)
        if normalized:
            print(f"  Pair-bundle normalization: {normalized} repeated two-pin nets")
        w_list = [weight * scale for weight, scale in zip(w_list, bundle_scale)]
        if any(abs(w - 1.0) > 1e-6 for w in w_list):
            wl_net_weights = torch.tensor(w_list, dtype=torch.float32, device=dev)
            boosted = sum(1 for w in w_list if w > 1.0)
            if boosted:
                print(f"  Net weights: {boosted} nets boosted (from routing feedback)")

    # Near constraint tensors
    if near_pairs:
        pairs_t = torch.tensor(near_pairs, dtype=torch.int64, device=dev)
        max_dists_t = torch.tensor([d * MM_TO_UM for d in near_max_dists], dtype=torch.float32, device=dev)
    else:
        pairs_t = torch.zeros((0, 2), dtype=torch.int64, device=dev)
        max_dists_t = torch.zeros((0,), dtype=torch.float32, device=dev)

    # Gamma schedule
    gamma = 5.0 / max(board_w, board_h)

    # Adaptive iteration count: scale with component count
    # ~30 iters per component, clamped to [500, max_iterations]
    effective_iters = max(500, min(max_iterations, N * 30))
    max_iterations = effective_iters

    # Learning rate from average component width
    avg_w = float(widths.mean())
    lr = avg_w * 0.05 * lr_scale
    print(f"  LR={lr:.1f}, gamma={gamma:.2e}, iters={max_iterations} (N={N})")

    # Preconditioning: smaller components move more
    areas = widths * heights
    median_area = areas.median()
    precond = 1.0 / (areas + median_area)
    precond = precond / precond.mean()
    precond_2d = precond.unsqueeze(1).expand(N, 2)

    bin_size_um = density_bin_size_mm * MM_TO_UM

    # Convert exclusion zones from mm to µm for the density function
    excl_zones_um = None
    if exclusion_zones_mm:
        excl_zones_um = [(x * MM_TO_UM, y * MM_TO_UM, w * MM_TO_UM, h * MM_TO_UM)
                         for (x, y, w, h) in exclusion_zones_mm]
        print(f"  Exclusion zones: {len(excl_zones_um)} zones (cartouche etc.)")

    t0 = time.monotonic()
    diag_interval = max(200, max_iterations // 10)
    w_dn_current = w_dn
    prev_overflow = 1.0
    overflow = 1.0

    with torch.no_grad():
        for it in range(max_iterations):
            # Gamma schedule
            if it > 0 and it % gamma_step == 0:
                if overflow < prev_overflow * 0.95:
                    gamma *= 1.5
                prev_overflow = overflow

            # Nesterov lookahead
            y = pos + beta * velocity

            # 1. Wirelength gradient (analytical, with per-net weights from feedback)
            grad_wl, loss_wl = wl_lse_grad(
                y, pin_comp_idx, pin_offset_x, pin_offset_y, net_mask, gamma,
                net_weights=wl_net_weights)

            # 2. Density gradient (analytical, with exclusion zones)
            grad_dn, loss_dn, overflow = density_bell_grad(
                y, widths, heights, board_w, board_h, bin_size_um, target_density,
                exclusion_zones=excl_zones_um)

            # ePlace-style density weight feedback
            # Target overflow for feedback: 0.2 (tighter than target_density).
            # When overflow > 0.2, increase w_dn to spread components more.
            overflow_target = 0.2
            if overflow > overflow_target:
                w_dn_current *= 1.0 + 0.02 * (overflow - overflow_target)
            else:
                w_dn_current *= 0.998
            w_dn_current = max(0.1, min(w_dn_current, 50.0))

            # 3. Near constraint gradient (analytical)
            grad_nr, loss_nr = near_constraint_grad(y, pairs_t, max_dists_t)

            # 4. Module pair gradient (keep pairs aligned)
            grad_pair = torch.zeros_like(pos)
            if module_pairs:
                for (ia, ib, sp_mm) in module_pairs:
                    sp = sp_mm * MM_TO_UM
                    dy = y[ia, 1] - y[ib, 1]
                    grad_pair[ia, 1] += dy * 10.0
                    grad_pair[ib, 1] -= dy * 10.0
                    dx = y[ib, 0] - y[ia, 0] - sp
                    grad_pair[ia, 0] -= dx * 10.0
                    grad_pair[ib, 0] += dx * 10.0

            # NaN protection
            grad_wl = torch.nan_to_num(grad_wl, nan=0.0)
            grad_dn = torch.nan_to_num(grad_dn, nan=0.0)
            grad_nr = torch.nan_to_num(grad_nr, nan=0.0)
            grad_pair = torch.nan_to_num(grad_pair, nan=0.0)

            # Normalize per-term gradients
            wl_norm = grad_wl.norm().clamp(min=1e-6)
            dn_norm = grad_dn.norm().clamp(min=1e-6)
            nr_norm = grad_nr.norm().clamp(min=1e-6)
            pair_norm = grad_pair.norm().clamp(min=1e-6)

            grad = (grad_wl
                    + w_dn_current * (wl_norm / dn_norm) * grad_dn
                    + w_nr * (wl_norm / nr_norm) * grad_nr
                    + 10.0 * (wl_norm / pair_norm) * grad_pair)

            # Preconditioning
            grad = grad * precond_2d

            # Clip gradient
            grad_norm = grad.norm()
            max_grad = board_w * 0.05
            if grad_norm > max_grad:
                grad = grad * (max_grad / grad_norm)

            # Zero fixed components
            grad = torch.where(fixed_2d, torch.zeros_like(grad), grad)

            # Project gradients at edges
            eps = 1.0
            at_left = y[:, 0] <= eps
            at_right = y[:, 0] >= board_w - eps
            at_top = y[:, 1] <= eps
            at_bot = y[:, 1] >= board_h - eps
            grad[:, 0] = torch.where(at_left & (grad[:, 0] < 0), torch.zeros_like(grad[:, 0]), grad[:, 0])
            grad[:, 0] = torch.where(at_right & (grad[:, 0] > 0), torch.zeros_like(grad[:, 0]), grad[:, 0])
            grad[:, 1] = torch.where(at_top & (grad[:, 1] < 0), torch.zeros_like(grad[:, 1]), grad[:, 1])
            grad[:, 1] = torch.where(at_bot & (grad[:, 1] > 0), torch.zeros_like(grad[:, 1]), grad[:, 1])

            # Nesterov update
            velocity = beta * velocity - lr * grad
            pos_new = pos + velocity

            # Clamp to board
            pos_new[:, 0].clamp_(0.0, board_w)
            pos_new[:, 1].clamp_(0.0, board_h)
            clamped = (pos_new != (pos + velocity))
            velocity[clamped] = 0.0

            # Restore fixed positions
            pos_new = torch.where(fixed_2d, init_mm * MM_TO_UM, pos_new)
            pos = pos_new

            # Diagnostics
            if it % diag_interval == 0 or it == max_iterations - 1:
                elapsed = time.monotonic() - t0
                it_per_s = (it + 1) / elapsed if elapsed > 0 else 0
                total_loss = loss_wl + w_dn_current * loss_dn + w_nr * loss_nr
                print(f"  iter {it:4d} | loss {total_loss:10.1f} | wl {loss_wl:10.1f} "
                      f"| dn {loss_dn:8.1f} | ovfl {overflow:.3f} | w_dn {w_dn_current:.3f} "
                      f"| γ {gamma:.2e} | {it_per_s:.0f} it/s")

    elapsed = time.monotonic() - t0
    print(f"  fast_placer: {max_iterations} iters in {elapsed:.1f}s ({max_iterations/elapsed:.0f} it/s)")

    # Return in mm
    return pos / MM_TO_UM
