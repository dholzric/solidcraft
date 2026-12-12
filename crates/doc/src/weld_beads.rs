//! Weld beads as bodies of the model (#15131): each weld of the design is built where its picks'
//! names find its parts ([`crate::weld_follow::follow_weld`], through the one builder,
//! [`crate::weld_build::build_weld`]) and its beads are added to the model's final state after
//! every feature, as a weldment's beads come after its members. So they are shown, measured,
//! exported and drawn as the design's other bodies are.
//!
//! - A bead is named after its weld: `W1 bead`, or the weld's label (`Rail weld bead`); a weld
//!   built as several bodies gives `W1 bead`, `W1 bead (2)`… A name a body of the design already
//!   has is never taken: the bead gets the next number.
//! - Its `feature` is the weld's id, which no feature has (welds and features draw their ids from
//!   the one counter).
//! - It is shown in [`BEAD_COLOR`] unless the design gives that body a look of its own.
//! - Only the final state has them: no feature is evaluated on a bead, and a weld that does not
//!   build (lost, failed, its part suppressed) adds nothing; `weld.status` says why.
//! - A weld is built again only when its settings or one of the parts its picks name change; a
//!   weld with a pick that names no part (a fixed point) is built again when any part changes.
//! - Its picks are in the world, as `weld.create` and `weld.status` read them: it is built on the
//!   parts where the design's occurrences place them, so a weld on a moved component's parts is
//!   built where they stand, and its beads (no component's) stay there.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex};

use solidcraft_kernel::Body;

use crate::weld::WeldRecord;
use crate::weld_follow::{WeldStatus, follow_weld};
use crate::{Document, ModelBody, ModelState, PlacedBodies};

/// The colour a weld bead is shown and exported in when the design gives it no look of its own
/// (sRGB, 0–1): a dark bronze, apart from the default grey of the parts.
pub const BEAD_COLOR: [f32; 3] = [0.70, 0.45, 0.22];

/// The beads laid on a model's final state, and each weld's beads as last built.
#[derive(Clone, Debug, Default)]
pub(crate) struct Beads {
    /// The final state they were laid on, the welds they were laid for, and that state with them.
    laid: Option<Laid>,
    /// Each weld's beads by its id, with what they were built from.
    built: BTreeMap<u64, Built>,
    /// The parts last placed in the world, reused while unchanged: a part placed again would be a
    /// new solid, and every weld on it built again.
    placed: Arc<Mutex<PlacedBodies>>,
}

#[derive(Clone, Debug)]
struct Laid {
    base: Arc<ModelState>,
    welds: Vec<WeldRecord>,
    /// Where the occurrences placed the parts: moving one moves the parts its welds are on.
    placements: Vec<(u64, Vec<u64>, crate::Mat)>,
    shown: Arc<ModelState>,
}

/// One weld's beads, none when it does not build, and the inputs they were built from: its
/// settings and the parts it reads. The parts are held, so their identities stay theirs.
#[derive(Clone, Debug)]
struct Built {
    settings: crate::weld::WeldSettings,
    parts: Vec<Body>,
    beads: Arc<[Body]>,
}

impl Beads {
    /// `base` with the beads of `doc`'s welds, when they are laid on it.
    pub(crate) fn shown_on(&self, base: &Arc<ModelState>) -> Option<Arc<ModelState>> {
        self.laid.as_ref().filter(|l| Arc::ptr_eq(&l.base, base)).map(|l| l.shown.clone())
    }

    /// Lays the beads of `doc`'s welds on `base`, the model's final state. Nothing is built when
    /// the welds and the state are those of the last call; a weld whose settings and parts are
    /// unchanged keeps its beads.
    pub(crate) fn lay(&mut self, doc: &Document, base: &Arc<ModelState>) {
        if doc.welds.is_empty() {
            *self = Beads::default();
            return;
        }
        let placements = if doc.occurrences.is_empty() { Vec::new() } else { doc.placements() };
        if self.laid.as_ref().is_some_and(|l| Arc::ptr_eq(&l.base, base) && l.welds == doc.welds && l.placements == placements) {
            return;
        }
        let _span = solidcraft_profile::span("doc", "weld beads");
        let world = in_world(doc, base, &self.placed);
        let parts: Vec<&ModelBody> = world.bodies.iter().collect();
        let mut taken: BTreeSet<String> = base.bodies.iter().map(|b| b.name.clone()).chain(base.reserved_body_names.iter().cloned()).collect();
        let mut bodies = base.bodies.clone();
        let mut built = BTreeMap::new();
        for record in &doc.welds {
            let read = parts_read(record, &world);
            let kept = self.built.remove(&record.id).filter(|b| b.settings == record.settings && same_parts(&b.parts, &read));
            let beads = match kept {
                Some(b) => b.beads,
                None => build(record, &parts),
            };
            let stem = format!("{} bead", record.label.clone().unwrap_or_else(|| format!("W{}", record.number)));
            for bead in beads.iter() {
                let name = free_name(&stem, &taken);
                taken.insert(name.clone());
                bodies.push(ModelBody::new(name, bead.clone(), record.id));
            }
            built.insert(record.id, Built { settings: record.settings.clone(), parts: read, beads });
        }
        let shown = Arc::new(base.with_bodies(bodies));
        self.built = built;
        self.laid = Some(Laid { base: base.clone(), welds: doc.welds.clone(), placements, shown });
    }
}

/// `base` with its bodies where the design's occurrences place them, as the welds' picks see the
/// parts; `base` itself when the design has no occurrences or cannot be placed.
fn in_world(doc: &Document, base: &Arc<ModelState>, placed: &Mutex<PlacedBodies>) -> Arc<ModelState> {
    if doc.occurrences.is_empty() {
        return base.clone();
    }
    let mut placed = placed.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    crate::world_state_moved_reusing_keeping_forms(doc, base, &BTreeMap::new(), &mut placed).map_or_else(|_| base.clone(), Arc::new)
}

/// The weld `record` built on `parts`, its beads in [`BEAD_COLOR`]; none when it does not build.
fn build(record: &WeldRecord, parts: &[&ModelBody]) -> Arc<[Body]> {
    let followed = follow_weld(&record.settings, parts);
    match (followed.status, followed.built) {
        (WeldStatus::Built, Some(built)) => built.bodies.into_iter().map(|b| b.with_color(Some(BEAD_COLOR))).collect(),
        _ => Arc::from([]),
    }
}

/// The parts of `base` the weld `record` reads: those its picks name, or every part when a pick
/// names none (its sheets are found under a fixed point).
fn parts_read(record: &WeldRecord, base: &ModelState) -> Vec<Body> {
    let picks = || record.settings.picks.values().flatten();
    if picks().any(|p| p.body.is_none()) {
        return base.bodies.iter().map(|b| b.body.clone()).collect();
    }
    let names: BTreeSet<&str> = picks().filter_map(|p| p.body.as_deref()).collect();
    base.bodies.iter().filter(|b| names.contains(b.name.as_str())).map(|b| b.body.clone()).collect()
}

fn same_parts(a: &[Body], b: &[Body]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.solid_id() == b.solid_id())
}

/// `stem`, or `stem (2)`, `stem (3)`… : the first that no body has.
fn free_name(stem: &str, taken: &BTreeSet<String>) -> String {
    if !taken.contains(stem) {
        return stem.to_owned();
    }
    (2..).map(|n| format!("{stem} ({n})")).find(|name| !taken.contains(name)).unwrap_or_else(|| stem.to_owned())
}
