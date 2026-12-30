//! Circuit-function structure extraction for auto-placement (#25):
//! symmetric differential-pair series passives, crystal + load-cap sub-clusters,
//! monotonic 2-pin series signal chains, and split pour domains + bridging NetTies.

use super::cost::{
    CompStatic, DiffPairSymPair, NetBinding, PourBridgeSpec, SignalChainSpec, SoftProximitySpec,
};
use kinection_model::{BoardState, NetRole};
use std::collections::{BTreeMap, BTreeSet};

pub(super) struct CircuitConstraints {
    pub(super) sym_pairs: Vec<DiffPairSymPair>,
    pub(super) soft_proximities: Vec<SoftProximitySpec>,
    pub(super) signal_chains: Vec<SignalChainSpec>,
    pub(super) pour_domains: Vec<Vec<usize>>,
    pub(super) pour_bridges: Vec<PourBridgeSpec>,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn extract_circuit_constraints(
    board: &BoardState,
    comps: &[CompStatic],
    nets: &[NetBinding],
    comp_non_pour_nets: &[Vec<(usize, String)>],
    crystal_indices: &BTreeSet<usize>,
    path_to_idx: &BTreeMap<String, usize>,
    ref_to_idx: &BTreeMap<String, usize>,
    neighbor_weights: &mut [BTreeMap<usize, f64>],
) -> CircuitConstraints {
    // 1. Detect symmetric 2-pin passive pairs wired to differential pairs
    let mut sym_pairs: Vec<DiffPairSymPair> = Vec::new();
    let mut paired_comps: BTreeSet<(usize, usize)> = BTreeSet::new();
    for dp in &board.rules.diffpairs {
        let pos_2pin: Vec<usize> = (0..comps.len())
            .filter(|&ci| {
                comps[ci].pad_count == 2
                    && !comps[ci].has_thru_hole
                    && comp_non_pour_nets[ci].iter().any(|(_, n)| n == &dp.pos_net)
            })
            .collect();
        let neg_2pin: Vec<usize> = (0..comps.len())
            .filter(|&ci| {
                comps[ci].pad_count == 2
                    && !comps[ci].has_thru_hole
                    && comp_non_pour_nets[ci].iter().any(|(_, n)| n == &dp.neg_net)
            })
            .collect();
        for &ca in &pos_2pin {
            for &cb in &neg_2pin {
                if ca == cb {
                    continue;
                }
                let key = (ca.min(cb), ca.max(cb));
                if !paired_comps.insert(key) {
                    continue;
                }
                let area_ratio = (comps[ca].courtyard_area / comps[cb].courtyard_area)
                    .max(comps[cb].courtyard_area / comps[ca].courtyard_area);
                if area_ratio > 2.2 {
                    continue;
                }
                let ideal_pitch_mm =
                    (comps[ca].approx_radius.max(comps[cb].approx_radius) * 1.65).clamp(1.2, 2.2);
                sym_pairs.push(DiffPairSymPair {
                    comp_a: ca,
                    comp_b: cb,
                    ideal_pitch_mm,
                });
                *neighbor_weights[ca].entry(cb).or_insert(0.0) += 4.0;
                *neighbor_weights[cb].entry(ca).or_insert(0.0) += 4.0;
                break;
            }
        }
    }

    // 2. Detect crystal + load-cap sub-clusters wired to a hub IC
    let pour_net_names: BTreeSet<String> = board
        .nets
        .iter()
        .filter(|n| n.role == NetRole::Pour)
        .map(|n| n.name.clone())
        .collect();
    let mut soft_proximities: Vec<SoftProximitySpec> = Vec::new();
    for &x_idx in crystal_indices {
        let mut hub_pads_by_ic: BTreeMap<usize, (Vec<usize>, Vec<usize>)> = BTreeMap::new();
        let mut xtal_sig_nets: Vec<usize> = Vec::new();
        for &(ni, _) in &comp_non_pour_nets[x_idx] {
            if nets[ni].pads.len() <= 5 {
                xtal_sig_nets.push(ni);
                let x_pads: Vec<usize> = nets[ni]
                    .pads
                    .iter()
                    .filter(|&&(ci, _)| ci == x_idx)
                    .map(|&(_, pi)| pi)
                    .collect();
                for &(ci, pi) in &nets[ni].pads {
                    if ci != x_idx && comps[ci].pad_count >= 6 {
                        let entry = hub_pads_by_ic.entry(ci).or_default();
                        entry.0.push(pi);
                        entry.1.extend(x_pads.iter().copied());
                    }
                }
            }
        }
        if let Some((hub_idx, (mut hpads, mut xpads))) = hub_pads_by_ic
            .into_iter()
            .max_by_key(|&(_, (ref hp, _))| hp.len())
        {
            hpads.sort_unstable();
            hpads.dedup();
            xpads.sort_unstable();
            xpads.dedup();
            soft_proximities.push(SoftProximitySpec {
                anchor_idx: hub_idx,
                anchor_pads: hpads,
                target_idx: x_idx,
                target_pads: xpads,
                ideal_max_mm: 5.0,
                weight: 4.5,
            });
            *neighbor_weights[x_idx].entry(hub_idx).or_insert(0.0) += 6.0;
            *neighbor_weights[hub_idx].entry(x_idx).or_insert(0.0) += 6.0;
        }
        let mut seen_caps = BTreeSet::new();
        for ni in xtal_sig_nets {
            let x_pads: Vec<usize> = nets[ni]
                .pads
                .iter()
                .filter(|&&(ci, _)| ci == x_idx)
                .map(|&(_, pi)| pi)
                .collect();
            for &(ci, pi) in &nets[ni].pads {
                if ci == x_idx || comps[ci].pad_count != 2 || !seen_caps.insert(ci) {
                    continue;
                }
                let touches_pour = board.components[ci]
                    .pads
                    .iter()
                    .any(|p| p.net.as_deref().is_some_and(|n| pour_net_names.contains(n)));
                if touches_pour {
                    soft_proximities.push(SoftProximitySpec {
                        anchor_idx: x_idx,
                        anchor_pads: x_pads.clone(),
                        target_idx: ci,
                        target_pads: vec![pi],
                        ideal_max_mm: 3.0,
                        weight: 4.0,
                    });
                    *neighbor_weights[ci].entry(x_idx).or_insert(0.0) += 5.0;
                    *neighbor_weights[x_idx].entry(ci).or_insert(0.0) += 5.0;
                }
            }
        }
    }

    // 3. Detect 2-pin passive series signal chains (e.g. `driver -> R1 -> R2 -> load`)
    let mut is_series_passive = vec![false; comps.len()];
    for ci in 0..comps.len() {
        if comps[ci].pad_count == 2
            && !comps[ci].has_thru_hole
            && !crystal_indices.contains(&ci)
            && comp_non_pour_nets[ci].len() == 2
        {
            is_series_passive[ci] = true;
        }
    }
    let mut signal_chains: Vec<SignalChainSpec> = Vec::new();
    let mut visited_series = vec![false; comps.len()];
    for start_ci in 0..comps.len() {
        if !is_series_passive[start_ci] || visited_series[start_ci] {
            continue;
        }
        let next_step = |cur: usize, prev_net: Option<usize>| -> Option<usize> {
            for &(ni, _) in &comp_non_pour_nets[cur] {
                if Some(ni) == prev_net || nets[ni].pads.len() > 4 {
                    continue;
                }
                let has_other = nets[ni].pads.iter().any(|&(c, _)| c != cur);
                if has_other {
                    return Some(ni);
                }
            }
            None
        };

        let n0 = comp_non_pour_nets[start_ci][0].0;
        let n1 = comp_non_pour_nets[start_ci][1].0;
        let walk_dir = |first_net: usize| -> Vec<usize> {
            let mut path = Vec::new();
            let mut net_to_use = first_net;
            let mut seen = BTreeSet::new();
            seen.insert(start_ci);
            loop {
                if nets[net_to_use].pads.len() > 4 {
                    break;
                }
                let cands: Vec<usize> = nets[net_to_use]
                    .pads
                    .iter()
                    .map(|&(c, _)| c)
                    .filter(|&c| !seen.contains(&c))
                    .collect();
                if let Some(&nxt_p) = cands.iter().find(|&&c| is_series_passive[c]) {
                    seen.insert(nxt_p);
                    path.push(nxt_p);
                    if path.len() >= 8 {
                        break;
                    }
                    if let Some(nn) = next_step(nxt_p, Some(net_to_use)) {
                        net_to_use = nn;
                    } else {
                        break;
                    }
                } else {
                    if let Some(&anchor) = cands
                        .iter()
                        .find(|&&c| comps[c].pad_count != 2 || !is_series_passive[c])
                    {
                        path.push(anchor);
                    }
                    break;
                }
            }
            path
        };
        let left = walk_dir(n0);
        let right = walk_dir(n1);
        let mut nodes = Vec::with_capacity(left.len() + 1 + right.len());
        for &x in left.iter().rev() {
            nodes.push(x);
        }
        nodes.push(start_ci);
        nodes.extend(right);
        for &x in &nodes {
            if is_series_passive[x] {
                visited_series[x] = true;
            }
        }
        let series_cnt = nodes.iter().filter(|&&x| is_series_passive[x]).count();
        if series_cnt >= 2 && nodes.len() >= 3 {
            signal_chains.push(SignalChainSpec { nodes });
        }
    }

    // 4. Detect split pour domains (e.g. `AGND` vs `GND`) and bridging NetTies
    let mut pour_members: Vec<(String, BTreeSet<usize>)> = Vec::new();
    for net in &board.nets {
        if net.role != NetRole::Pour {
            continue;
        }
        let mut members = BTreeSet::new();
        for pref in &net.pads {
            if let Some(&ci) = path_to_idx
                .get(&pref.component_path)
                .or_else(|| ref_to_idx.get(&pref.component_ref))
            {
                members.insert(ci);
            }
        }
        for (ci, comp) in board.components.iter().enumerate() {
            if comp
                .pads
                .iter()
                .any(|p| p.net.as_deref() == Some(net.name.as_str()))
            {
                members.insert(ci);
            }
        }
        if !members.is_empty() {
            pour_members.push((net.name.clone(), members));
        }
    }
    let mut pour_domains: Vec<Vec<usize>> = Vec::new();
    let mut pour_bridges: Vec<PourBridgeSpec> = Vec::new();
    if pour_members.len() >= 2 {
        pour_members.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.0.cmp(&b.0)));
        let mut comp_pour_indices: Vec<Vec<usize>> = vec![Vec::new(); comps.len()];
        for (pi, (_, members)) in pour_members.iter().enumerate() {
            for &ci in members {
                comp_pour_indices[ci].push(pi);
            }
        }
        let bridge_set: BTreeSet<usize> = (0..comps.len())
            .filter(|&ci| comp_pour_indices[ci].len() >= 2)
            .collect();
        for (_, members) in pour_members.iter().skip(1) {
            let pure: Vec<usize> = members
                .iter()
                .copied()
                .filter(|ci| !bridge_set.contains(ci))
                .collect();
            if pure.len() >= 2 {
                pour_domains.push(pure);
            }
        }
        for &b_ci in &bridge_set {
            let p0 = comp_pour_indices[b_ci][0];
            let p1 = comp_pour_indices[b_ci][1];
            let dom_a: Vec<usize> = pour_members[p0]
                .1
                .iter()
                .copied()
                .filter(|&ci| ci != b_ci && !bridge_set.contains(&ci))
                .collect();
            let dom_b: Vec<usize> = pour_members[p1]
                .1
                .iter()
                .copied()
                .filter(|&ci| ci != b_ci && !bridge_set.contains(&ci))
                .collect();
            if !dom_a.is_empty() && !dom_b.is_empty() {
                pour_bridges.push(PourBridgeSpec {
                    bridge_idx: b_ci,
                    domain_a: dom_a,
                    domain_b: dom_b,
                });
            }
        }
    }

    CircuitConstraints {
        sym_pairs,
        soft_proximities,
        signal_chains,
        pour_domains,
        pour_bridges,
    }
}
