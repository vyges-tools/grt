// SPDX-License-Identifier: Apache-2.0
//! GlobalRouter's database callbacks (`GRouteDbCbk`) inside an incremental bracket
//! (`startIncremental` … `endIncremental`): which nets a netlist edit marks dirty.
//!
//! A terminal disconnected (`inDbITermPreDisconnect`, and each terminal `dbInst::destroy` and
//! `dbNet::destroy` disconnect) or connected (`inDbITermPostConnect`) calls `addDirtyNet` on its
//! net when the net is set and not special. `addDirtyNet` marks only a net the global router holds
//! (`db_net_map_`). A net created is added (`addNet`, if routable); a net destroyed is removed
//! (`removeNet`), which takes it out of the dirty set.

use std::collections::BTreeSet;

/// `dirty_nets_` over a bracket, with the callbacks' trace (`VYGC|cb|…`) as the reference prints it.
#[derive(Debug, Default)]
pub struct DirtyNets {
    dirty: BTreeSet<String>,
    /// The nets `inDbNetPostGuideRestore` asked to be restored from their guides
    /// (`setRestoreRouteFromGuides(true)`), each also dirty.
    restore: BTreeSet<String>,
    /// The records since the last [`DirtyNets::take_trace`].
    trace: Vec<String>,
}

impl DirtyNets {
    /// A terminal of `net` (dis)connected: `addDirtyNet`, when the net is set and not special.
    ///
    /// Upstream rule: `addDirtyNet` marks only a net in `db_net_map_` — one the global router holds.
    pub fn mark(&mut self, net: &str, special: bool, held: bool) {
        if net.is_empty() || special {
            return;
        }
        self.trace.push(format!("VYGC|cb|dirty|{net}|held={}", i32::from(held)));
        if held {
            self.dirty.insert(net.to_string());
        }
    }

    /// `inDbNetPostGuideRestore`: an undone ECO re-created one of the net's guides. A net the
    /// router holds is to be restored from its guides (`setRestoreRouteFromGuides(true)`,
    /// `setIsResAware(false)`) and is dirty; any other net is ignored (`getNet` is null).
    pub fn guide_restored(&mut self, net: &str, held: bool) {
        self.trace.push(format!("VYGC|cb|guide_restore|{net}|held={}", i32::from(held)));
        if held {
            self.restore.insert(net.to_string());
            self.dirty.insert(net.to_string());
        }
    }

    /// Whether `net` is to be restored from its guides (`restoreRouteFromGuides`).
    pub fn restore_requested(&self, net: &str) -> bool {
        self.restore.contains(net)
    }

    /// `addNet` (`inDbNetCreate`): `made` when the net is routable and the router now holds it.
    pub fn added(&mut self, net: &str, made: bool) {
        self.trace.push(format!("VYGC|cb|add|{net}|made={}", i32::from(made)));
    }

    /// `removeNet` (`inDbNetDestroy`).
    ///
    /// Upstream rule: the destroyed net leaves the dirty set — `dirty_nets_` holds the dbNet itself,
    /// so a later net of the same name is a different net, dirty only if marked.
    pub fn removed(&mut self, net: &str) {
        self.trace.push(format!("VYGC|cb|remove|{net}"));
        self.dirty.remove(net);
        self.restore.remove(net);
    }

    /// `dirty_nets_` in its order (a PtrSet: the block's).
    pub fn in_block_order(&self, order: &[String]) -> Vec<String> {
        order.iter().filter(|n| self.dirty.contains(*n)).cloned().collect()
    }

    pub fn take_trace(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace)
    }
}

/// `dbInst::setOrigin` (under `setLocation`): whether a move reaches the callbacks
/// (`inDbPostMoveInst` → `instItermsDirty`). An instance PLACED, FIRM, LOCKED or COVER
/// (`isPlaced`) already at the new origin returns before them; any other move reaches them (a
/// fixed one errors first, ODB-0359, as the database call does).
pub fn move_reaches_callbacks(status_before: &str, origin_before: (i32, i32), origin_after: (i32, i32)) -> bool {
    let placed = matches!(status_before, "PLACED" | "FIRM" | "LOCKED" | "COVER");
    !(placed && origin_before == origin_after)
}

/// `dbDatabase::beginEco` … `undoEco` as it reaches the global router: the guides each net held
/// when the ECO opened, and which nets had a guide DELETED inside it.
///
/// Upstream rules (`dbJournal::undo`): the journal replays backwards. Undoing a guide's creation
/// destroys it and fires nothing; undoing a deletion re-creates it and fires
/// `inDbNetPostGuideRestore(net)`. So each net touched comes back to the guides it held when the
/// ECO opened, and the callback fires for exactly the nets that lost a guide inside it — a
/// `saveGuides` that clears a net's guides and writes the same ones back still counts. A net that
/// had no guide and gained some fires nothing. Instance moves are the database's own (see the CLI).
#[derive(Debug, Default)]
pub struct GuideEco<T: Clone> {
    levels: Vec<EcoLevel<T>>,
}

#[derive(Debug)]
struct EcoLevel<T> {
    /// Each net's guides as the level found them (first touch); `None` = it had none.
    before: std::collections::BTreeMap<String, Option<T>>,
    /// Nets that lost a guide inside the level.
    deleted: BTreeSet<String>,
}

impl<T: Clone> GuideEco<T> {
    /// `beginEco`.
    pub fn begin(&mut self) {
        self.levels.push(EcoLevel { before: Default::default(), deleted: BTreeSet::new() });
    }

    pub fn is_open(&self) -> bool {
        !self.levels.is_empty()
    }

    /// A net's guides are replaced (`clearGuides` then `dbGuide::create`): `old` is what it held,
    /// and `had_guides` whether that was at least one guide (a deletion is journaled per guide).
    pub fn replaced(&mut self, net: &str, old: Option<&T>, had_guides: bool) {
        let Some(level) = self.levels.last_mut() else { return };
        level.before.entry(net.to_string()).or_insert_with(|| old.cloned());
        if had_guides {
            level.deleted.insert(net.to_string());
        }
    }

    /// `undoEco`: each touched net's guides as the level opened (`None` = remove them), and the
    /// nets whose guides were restored (`inDbNetPostGuideRestore`), in net-name order.
    #[allow(clippy::type_complexity)]
    pub fn undo(&mut self) -> Option<(Vec<(String, Option<T>)>, Vec<String>)> {
        let level = self.levels.pop()?;
        Some((level.before.into_iter().collect(), level.deleted.into_iter().collect()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Upstream rule (`dbInst::setOrigin`): a placed instance (any `isPlaced` status) left at its
    // origin fires no callback, so marks no net; an unplaced one fires even where it stands.
    #[test]
    fn a_move_reaches_the_callbacks_unless_a_placed_instance_stays_put() {
        assert!(move_reaches_callbacks("PLACED", (0, 0), (10, 0)));
        for s in ["PLACED", "FIRM", "LOCKED", "COVER"] {
            assert!(!move_reaches_callbacks(s, (5, 5), (5, 5)), "{s}");
        }
        for s in ["NONE", "UNPLACED", "SUGGESTED"] {
            assert!(move_reaches_callbacks(s, (5, 5), (5, 5)), "{s}");
        }
    }

    // Upstream rule (`addDirtyNet`): a net the global router does not hold is not marked, though
    // the callback fired. Every net the corpus marks is held.
    #[test]
    fn an_unheld_net_is_not_marked() {
        let mut d = DirtyNets::default();
        d.mark("a", false, false);
        d.mark("b", false, true);
        d.mark("s", true, true);
        d.mark("", false, true);
        let order = ["a", "b", "s"].map(String::from);
        assert_eq!(d.in_block_order(&order), vec!["b".to_string()]);
        assert_eq!(d.take_trace(), vec!["VYGC|cb|dirty|a|held=0".to_string(), "VYGC|cb|dirty|b|held=1".to_string()]);
    }

    // Upstream rule (`dbJournal::undo` + `GRouteDbCbk::inDbNetPostGuideRestore`): an undone ECO
    // gives each net back the guides it held when the ECO opened; the callback fires for the nets
    // that LOST a guide inside it (rewritten with the same guides counts), not for one that only
    // gained guides. A restored net the router holds is dirty and to be restored from guides.
    #[test]
    fn an_undone_eco_restores_the_guides_and_fires_for_deleted_ones() {
        let mut e: GuideEco<Vec<i32>> = GuideEco::default();
        e.begin();
        let a = vec![1, 2];
        e.replaced("a", Some(&a), true);
        e.replaced("a", Some(&vec![9]), true);
        e.replaced("b", None, false);
        e.replaced("c", Some(&vec![3]), true);
        let (before, fired) = e.undo().unwrap();
        assert_eq!(before, vec![("a".to_string(), Some(a)), ("b".to_string(), None), ("c".to_string(), Some(vec![3]))]);
        assert_eq!(fired, vec!["a".to_string(), "c".to_string()]);
        assert!(e.undo().is_none());
        let mut d = DirtyNets::default();
        d.guide_restored("a", true);
        d.guide_restored("c", false);
        assert!(d.restore_requested("a") && !d.restore_requested("c"));
        assert_eq!(d.in_block_order(&["a".to_string(), "c".to_string()]), vec!["a".to_string()]);
    }

    // Upstream rule (`removeNet`): a destroyed net leaves the dirty set, so a net later created
    // under its name is not dirty unless marked. The corpus never re-creates one.
    #[test]
    fn a_destroyed_net_leaves_the_dirty_set() {
        let mut d = DirtyNets::default();
        d.mark("n", false, true);
        d.removed("n");
        d.added("n", true);
        assert!(d.in_block_order(&["n".to_string()]).is_empty());
    }
}
