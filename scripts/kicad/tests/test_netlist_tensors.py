# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for Netlist.build_tensors — PyTorch index tensor construction."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import pytest
from placer.netlist import Netlist, NetInfo


def _make_netlist() -> tuple[Netlist, list[str]]:
    """Build a minimal test netlist with three components and two signal nets.

    Components:
        U1 at (10.0, 20.0)
        U2 at (30.0, 20.0)
        U3 at (50.0, 20.0)

    Nets:
        CLK:  U1 pad at (10.5, 20.5), U2 pad at (30.5, 20.5)
        DATA: U2 pad at (30.0, 21.0), U3 pad at (50.0, 21.0)
        GND:  U1 pad at (10.0, 19.0), U2 pad at (30.0, 19.0)  ← power net, excluded
    """
    nl = Netlist()

    # Component centers
    nl.ref_positions = {
        'U1': (10.0, 20.0),
        'U2': (30.0, 20.0),
        'U3': (50.0, 20.0),
    }

    # CLK net
    nl.nets['CLK'] = NetInfo(name='CLK', pads=[
        ('U1', 10.5, 20.5),
        ('U2', 30.5, 20.5),
    ])
    nl.ref_nets['U1'].add('CLK')
    nl.ref_nets['U2'].add('CLK')

    # DATA net
    nl.nets['DATA'] = NetInfo(name='DATA', pads=[
        ('U2', 30.0, 21.0),
        ('U3', 50.0, 21.0),
    ])
    nl.ref_nets['U2'].add('DATA')
    nl.ref_nets['U3'].add('DATA')

    # GND power net
    nl.nets['GND'] = NetInfo(name='GND', pads=[
        ('U1', 10.0, 19.0),
        ('U2', 30.0, 19.0),
    ])
    nl.ref_nets['U1'].add('GND')
    nl.ref_nets['U2'].add('GND')

    ref_order = ['U1', 'U2', 'U3']
    return nl, ref_order


class TestBuildTensorsShapes:
    def test_build_tensors_shapes(self):
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        # GND is a power net and should be excluded → 2 signal nets remain
        num_nets = len(result['net_names'])
        assert num_nets == 2, f"Expected 2 signal nets, got {num_nets}"

        max_pins = 2  # Both CLK and DATA have exactly 2 pins
        for key in ('pin_comp_idx', 'pin_offset_x', 'pin_offset_y', 'net_mask'):
            tensor = result[key]
            assert tensor.shape == (num_nets, max_pins), (
                f"{key} shape {tensor.shape} != ({num_nets}, {max_pins})"
            )

    def test_dtypes(self):
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        assert result['pin_comp_idx'].dtype == torch.int64
        assert result['pin_offset_x'].dtype == torch.float32
        assert result['pin_offset_y'].dtype == torch.float32
        assert result['net_mask'].dtype == torch.bool

    def test_net_names_list(self):
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        assert isinstance(result['net_names'], list)
        assert set(result['net_names']) == {'CLK', 'DATA'}


class TestBuildTensorsPinMapping:
    def test_build_tensors_pin_mapping(self):
        """CLK net must map to component indices 0 (U1) and 1 (U2)."""
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        net_names = result['net_names']
        clk_row = net_names.index('CLK')

        comp_indices = result['pin_comp_idx'][clk_row]
        mask = result['net_mask'][clk_row]

        # Only the valid pins
        valid_indices = comp_indices[mask].tolist()
        assert set(valid_indices) == {0, 1}, (
            f"CLK should map to component indices {{0, 1}}, got {set(valid_indices)}"
        )

    def test_data_net_pin_mapping(self):
        """DATA net must map to component indices 1 (U2) and 2 (U3)."""
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        net_names = result['net_names']
        data_row = net_names.index('DATA')

        comp_indices = result['pin_comp_idx'][data_row]
        mask = result['net_mask'][data_row]

        valid_indices = comp_indices[mask].tolist()
        assert set(valid_indices) == {1, 2}, (
            f"DATA should map to component indices {{1, 2}}, got {set(valid_indices)}"
        )


class TestExcludesPowerNets:
    def test_excludes_power_nets(self):
        """GND and other POWER_NETS entries must be excluded from tensors."""
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        assert 'GND' not in result['net_names'], "GND power net should be excluded"

    def test_excludes_all_defined_power_nets(self):
        """All POWER_NETS members are excluded even when present in the netlist."""
        nl, ref_order = _make_netlist()

        for pnet in Netlist.POWER_NETS:
            nl.nets[pnet] = NetInfo(name=pnet, pads=[
                ('U1', 10.0, 10.0),
                ('U2', 30.0, 10.0),
            ])

        result = nl.build_tensors(ref_order)

        for pnet in Netlist.POWER_NETS:
            assert pnet not in result['net_names'], (
                f"Power net {pnet!r} should be excluded"
            )

    def test_single_pin_net_excluded(self):
        """Nets with only one valid pin in ref_order are excluded."""
        nl, ref_order = _make_netlist()

        # Add a net whose second pad belongs to a ref not in ref_order
        nl.nets['ORPHAN'] = NetInfo(name='ORPHAN', pads=[
            ('U1', 10.0, 10.0),
            ('U99', 99.0, 10.0),  # not in ref_order
        ])

        result = nl.build_tensors(ref_order)
        assert 'ORPHAN' not in result['net_names'], (
            "Net with only 1 valid pin should be excluded"
        )


class TestPadOffsetsRelativeToComponent:
    def test_pad_offsets_relative_to_component(self):
        """Offsets must equal pad_pos - comp_center for each pin."""
        nl, ref_order = _make_netlist()
        result = nl.build_tensors(ref_order)

        net_names = result['net_names']
        clk_row = net_names.index('CLK')
        mask = result['net_mask'][clk_row]

        comp_indices = result['pin_comp_idx'][clk_row][mask].tolist()
        offsets_x = result['pin_offset_x'][clk_row][mask].tolist()
        offsets_y = result['pin_offset_y'][clk_row][mask].tolist()

        # Build expected offsets per component index
        expected = {
            0: (10.5 - 10.0, 20.5 - 20.0),  # U1: pad(10.5,20.5) - center(10.0,20.0)
            1: (30.5 - 30.0, 20.5 - 20.0),  # U2: pad(30.5,20.5) - center(30.0,20.0)
        }

        for idx, ox, oy in zip(comp_indices, offsets_x, offsets_y):
            exp_x, exp_y = expected[idx]
            assert abs(ox - exp_x) < 1e-5, (
                f"Component {idx}: offset_x {ox} != expected {exp_x}"
            )
            assert abs(oy - exp_y) < 1e-5, (
                f"Component {idx}: offset_y {oy} != expected {exp_y}"
            )

    def test_zero_offset_when_pad_at_center(self):
        """A pad located exactly at the component center has zero offset."""
        nl = Netlist()
        nl.ref_positions = {
            'A': (5.0, 5.0),
            'B': (15.0, 5.0),
        }
        nl.nets['SIG'] = NetInfo(name='SIG', pads=[
            ('A', 5.0, 5.0),   # pad at center of A → offset (0, 0)
            ('B', 15.0, 5.0),  # pad at center of B → offset (0, 0)
        ])
        nl.ref_nets['A'].add('SIG')
        nl.ref_nets['B'].add('SIG')

        result = nl.build_tensors(['A', 'B'])
        sig_row = result['net_names'].index('SIG')
        mask = result['net_mask'][sig_row]

        offsets_x = result['pin_offset_x'][sig_row][mask].tolist()
        offsets_y = result['pin_offset_y'][sig_row][mask].tolist()

        for ox, oy in zip(offsets_x, offsets_y):
            assert abs(ox) < 1e-5, f"Expected offset_x=0, got {ox}"
            assert abs(oy) < 1e-5, f"Expected offset_y=0, got {oy}"

    def test_max_pins_pads_correctly(self):
        """Nets with fewer than max_pins pins have False mask entries for padding slots."""
        nl = Netlist()
        nl.ref_positions = {
            'A': (0.0, 0.0),
            'B': (10.0, 0.0),
            'C': (20.0, 0.0),
        }
        # NET1 has 3 pins, NET2 has 2 pins → max_pins = 3
        nl.nets['NET1'] = NetInfo(name='NET1', pads=[
            ('A', 0.1, 0.1),
            ('B', 10.1, 0.1),
            ('C', 20.1, 0.1),
        ])
        nl.nets['NET2'] = NetInfo(name='NET2', pads=[
            ('A', 0.2, 0.2),
            ('B', 10.2, 0.2),
        ])

        result = nl.build_tensors(['A', 'B', 'C'])
        assert result['pin_comp_idx'].shape == (2, 3)

        net_names = result['net_names']
        net2_row = net_names.index('NET2')
        mask = result['net_mask'][net2_row]

        # NET2 has 2 pins → first 2 slots valid, last slot padding
        assert mask[0].item() is True
        assert mask[1].item() is True
        assert mask[2].item() is False
