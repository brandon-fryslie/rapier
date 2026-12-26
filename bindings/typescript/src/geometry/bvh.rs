use rapier::geometry::Aabb;
use rapier::math::{Vector, DIM};
use rapier::parry::partitioning::{Bvh, BvhBuildStrategy, BvhWorkspace};
use wasm_bindgen::prelude::*;

// [LAW:parse-dont-validate] Check the packed representation before starting
// a native traversal. Neither path needs an intermediate array of boxes.
fn aabbs(data: &[f32]) -> Result<impl ExactSizeIterator<Item = Aabb> + '_, JsError> {
    let chunks = data.chunks_exact(2 * DIM);
    if !chunks.remainder().is_empty() {
        return Err(JsError::new("Expected complete AABB corner pairs"));
    }
    let boxes = chunks.map(|c| Aabb::new(Vector::from_slice(c), Vector::from_slice(&c[DIM..])));
    if boxes
        .clone()
        .any(|b| !b.mins.is_finite() || !b.maxs.is_finite() || !b.mins.cmple(b.maxs).all())
    {
        return Err(JsError::new("Expected finite, ordered AABB bounds"));
    }
    Ok(boxes)
}

#[wasm_bindgen]
pub struct RawBvh(Bvh);

#[wasm_bindgen]
impl RawBvh {
    #[wasm_bindgen(constructor)]
    pub fn new(bounds: &[f32]) -> Result<Self, JsError> {
        Ok(Self(Bvh::from_iter(
            BvhBuildStrategy::Binned,
            aabbs(bounds)?.enumerate(),
        )))
    }

    pub fn intersectingPairs(&self) -> Vec<u32> {
        let mut pairs = Vec::new();
        self.0
            .traverse_bvtt_single_tree::<false>(&mut BvhWorkspace::default(), &mut |a, b| {
                pairs.extend([a, b])
            });
        pairs
    }

    pub fn intersectionsWithAabbs(&self, queries: &[f32]) -> Result<Vec<u32>, JsError> {
        let mut pairs = Vec::new();
        for (index, query) in aabbs(queries)?.enumerate() {
            for leaf in self.0.intersect_aabb(&query) {
                pairs.extend([leaf, index as u32]);
            }
        }
        Ok(pairs)
    }
}
