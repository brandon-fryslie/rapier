use crate::geometry::{RawPointProjection, RawRayIntersection, RawShapeCastHit, RawShapeContact};
use crate::math::{RawRotation, RawVector};
use rapier::geometry::{Shape, SharedShape, TriMeshFlags};
use rapier::math::{DIM, IVector, Pose, Rotation, Vector};
use rapier::parry::query;
use rapier::parry::query::{
    DefaultQueryDispatcher, NonlinearRigidMotion, QueryDispatcher, Ray, ShapeCastOptions,
};
use rapier::parry::transformation::vhacd::{VHACD, VHACDParameters};
#[cfg(feature = "dim3")]
use rapier::parry::utils::Array2;
use wasm_bindgen::prelude::*;

pub trait SharedShapeUtility {
    fn castShape(
        &self,
        shapePos1: &Pose,
        shapeVel1: &Vector,
        shape2: &dyn Shape,
        shapePos2: &Pose,
        shapeVel2: &Vector,
        target_distance: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit>;

    fn castShapeNonlinear(
        &self,
        motion1: &NonlinearRigidMotion,
        shape2: &dyn Shape,
        motion2: &NonlinearRigidMotion,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit>;

    fn intersectsShape(&self, shapePos1: &Pose, shape2: &dyn Shape, shapePos2: &Pose) -> bool;

    fn contactShape(
        &self,
        shapePos1: &Pose,
        shape2: &dyn Shape,
        shapePos2: &Pose,
        prediction: f32,
    ) -> Option<RawShapeContact>;

    fn containsPoint(&self, shapePos: &Pose, point: &Vector) -> bool;

    fn projectPoint(&self, shapePos: &Pose, point: &Vector, solid: bool) -> RawPointProjection;

    fn intersectsRay(&self, shapePos: &Pose, rayOrig: Vector, rayDir: Vector, maxToi: f32) -> bool;

    fn castRay(
        &self,
        shapePos: &Pose,
        rayOrig: Vector,
        rayDir: Vector,
        maxToi: f32,
        solid: bool,
    ) -> f32;

    fn castRayAndGetNormal(
        &self,
        shapePos: &Pose,
        rayOrig: Vector,
        rayDir: Vector,
        maxToi: f32,
        solid: bool,
    ) -> Option<RawRayIntersection>;
}

#[cfg(feature = "dim3")]
pub(crate) fn normalized_convex_polyhedron_mesh(
    polyhedron: &rapier::parry::shape::ConvexPolyhedron,
) -> Option<(Vec<Vector>, Vec<u32>)> {
    let (points, indices) =
        rapier::parry::transformation::try_convex_hull(polyhedron.points()).ok()?;
    let flat_indices = indices
        .iter()
        .flat_map(|triangle| triangle.iter())
        .copied()
        .collect();
    Some((points, flat_indices))
}

// for RawShape & Collider
impl SharedShapeUtility for SharedShape {
    fn castShape(
        &self,
        shapePos1: &Pose,
        shapeVel1: &Vector,
        shape2: &dyn Shape,
        shapePos2: &Pose,
        shapeVel2: &Vector,
        target_distance: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit> {
        query::cast_shapes(
            shapePos1,
            *shapeVel1,
            &*self.0,
            shapePos2,
            *shapeVel2,
            shape2,
            ShapeCastOptions {
                max_time_of_impact: maxToi,
                target_distance,
                stop_at_penetration,
                compute_impact_geometry_on_penetration: true,
            },
        )
        .ok()
        .flatten()
        .map(|hit| RawShapeCastHit { hit })
    }

    fn castShapeNonlinear(
        &self,
        motion1: &NonlinearRigidMotion,
        shape2: &dyn Shape,
        motion2: &NonlinearRigidMotion,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit> {
        cast_shapes_nonlinear_with_contact(
            motion1,
            &*self.0,
            motion2,
            shape2,
            start_time,
            maxToi,
            stop_at_penetration,
        )
        .map(|hit| RawShapeCastHit { hit })
    }

    fn intersectsShape(&self, shapePos1: &Pose, shape2: &dyn Shape, shapePos2: &Pose) -> bool {
        #[cfg(feature = "dim2")]
        {
            return oriented_polyline_2d::shapes_intersect(shapePos1, &*self.0, shapePos2, shape2);
        }
        #[cfg(feature = "dim3")]
        {
            query::intersection_test(shapePos1, &*self.0, shapePos2, shape2)
                .is_ok_and(|hit| hit.intersecting)
        }
    }

    fn contactShape(
        &self,
        shapePos1: &Pose,
        shape2: &dyn Shape,
        shapePos2: &Pose,
        prediction: f32,
    ) -> Option<RawShapeContact> {
        #[cfg(feature = "dim2")]
        {
            return oriented_polyline_2d::contact_shapes(
                shapePos1, &*self.0, shapePos2, shape2, prediction,
            )
            .map(|contact| RawShapeContact { contact });
        }
        #[cfg(feature = "dim3")]
        {
            query::contact(shapePos1, &*self.0, shapePos2, shape2, prediction)
                .ok()
                .flatten()
                .map(|contact| RawShapeContact { contact })
        }
    }

    fn containsPoint(&self, shapePos: &Pose, point: &Vector) -> bool {
        #[cfg(feature = "dim2")]
        {
            return oriented_polyline_2d::shape_contains_point(shapePos, self.as_ref(), *point);
        }
        #[cfg(feature = "dim3")]
        {
            self.as_ref().contains_point(shapePos, *point)
        }
    }

    fn projectPoint(&self, shapePos: &Pose, point: &Vector, solid: bool) -> RawPointProjection {
        RawPointProjection(self.as_ref().project_point(shapePos, *point, solid))
    }

    fn intersectsRay(&self, shapePos: &Pose, rayOrig: Vector, rayDir: Vector, maxToi: f32) -> bool {
        self.as_ref()
            .intersects_ray(shapePos, &Ray::new(rayOrig, rayDir), maxToi)
    }

    fn castRay(
        &self,
        shapePos: &Pose,
        rayOrig: Vector,
        rayDir: Vector,
        maxToi: f32,
        solid: bool,
    ) -> f32 {
        self.as_ref()
            .cast_ray(shapePos, &Ray::new(rayOrig, rayDir), maxToi, solid)
            .unwrap_or(-1.0) // Negative value = no hit.
    }

    fn castRayAndGetNormal(
        &self,
        shapePos: &Pose,
        rayOrig: Vector,
        rayDir: Vector,
        maxToi: f32,
        solid: bool,
    ) -> Option<RawRayIntersection> {
        self.as_ref()
            .cast_ray_and_get_normal(shapePos, &Ray::new(rayOrig, rayDir), maxToi, solid)
            .map(|inter| RawRayIntersection(inter))
    }
}

fn with_leaf_shape<R>(
    pos: &Pose,
    shape: &dyn Shape,
    subshape: u32,
    mut f: impl FnMut(&Pose, Option<&Pose>, &dyn Shape) -> R,
) -> R {
    if let Some(composite) = shape.as_composite_shape() {
        let mut result = None;
        composite.map_part_at(subshape, &mut |part_pos, part_shape, _| {
            let world_pos = part_pos.map_or(*pos, |p| *pos * *p);
            result = Some(f(&world_pos, part_pos, part_shape));
        });
        if let Some(result) = result {
            return result;
        }
    }
    f(pos, None, shape)
}

pub(crate) fn populate_local_nonlinear_hit_contact(
    dispatcher: &dyn QueryDispatcher,
    pos1: &Pose,
    g1: &dyn Shape,
    pos2: &Pose,
    g2: &dyn Shape,
    hit: &mut rapier::geometry::ShapeCastHit,
) {
    with_leaf_shape(pos1, g1, hit.subshape1, |leaf_pos1, part_pos1, leaf1| {
        with_leaf_shape(pos2, g2, hit.subshape2, |leaf_pos2, part_pos2, leaf2| {
            let pos12 = leaf_pos1.inv_mul(leaf_pos2);
            if let Ok(Some(contact)) = dispatcher.contact(&pos12, leaf1, leaf2, f32::MAX) {
                hit.witness1 = part_pos1.map_or(contact.point1, |p| *p * contact.point1);
                hit.witness2 = part_pos2.map_or(contact.point2, |p| *p * contact.point2);
                hit.normal1 = part_pos1.map_or(contact.normal1, |p| p.rotation * contact.normal1);
                hit.normal2 = part_pos2.map_or(contact.normal2, |p| p.rotation * contact.normal2);
            }
        });
    });
}

pub(crate) fn cast_shapes_nonlinear_with_contact(
    motion1: &NonlinearRigidMotion,
    g1: &dyn Shape,
    motion2: &NonlinearRigidMotion,
    g2: &dyn Shape,
    start_time: f32,
    max_toi: f32,
    stop_at_penetration: bool,
) -> Option<rapier::geometry::ShapeCastHit> {
    let mut hit = DefaultQueryDispatcher
        .cast_shapes_nonlinear(
            motion1,
            g1,
            motion2,
            g2,
            start_time,
            max_toi,
            stop_at_penetration,
        )
        .ok()??;
    populate_local_nonlinear_hit_contact(
        &DefaultQueryDispatcher,
        &motion1.position_at_time(hit.time_of_impact),
        g1,
        &motion2.position_at_time(hit.time_of_impact),
        g2,
        &mut hit,
    );
    Some(hit)
}

#[wasm_bindgen]
#[cfg(feature = "dim2")]
pub enum RawShapeType {
    Ball = 0,
    Cuboid = 1,
    Capsule = 2,
    Segment = 3,
    Polyline = 4,
    Triangle = 5,
    TriMesh = 6,
    HeightField = 7,
    Compound = 8,
    ConvexPolygon = 9,
    RoundCuboid = 10,
    RoundTriangle = 11,
    RoundConvexPolygon = 12,
    HalfSpace = 13,
    Voxels = 14,
}

#[wasm_bindgen]
#[cfg(feature = "dim3")]
pub enum RawShapeType {
    Ball = 0,
    Cuboid = 1,
    Capsule = 2,
    Segment = 3,
    Polyline = 4,
    Triangle = 5,
    TriMesh = 6,
    HeightField = 7,
    Compound = 8,
    ConvexPolyhedron = 9,
    Cylinder = 10,
    Cone = 11,
    RoundCuboid = 12,
    RoundTriangle = 13,
    RoundCylinder = 14,
    RoundCone = 15,
    RoundConvexPolyhedron = 16,
    HalfSpace = 17,
    Voxels = 18,
}

/// Parameters for VHACD convex decomposition algorithm
#[wasm_bindgen]
pub struct RawVHACDParameters(pub(crate) VHACDParameters);

#[wasm_bindgen]
impl RawVHACDParameters {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        RawVHACDParameters(VHACDParameters::default())
    }

    #[wasm_bindgen(getter)]
    pub fn alpha(&self) -> f32 {
        self.0.alpha
    }
    #[wasm_bindgen(setter)]
    pub fn set_alpha(&mut self, val: f32) {
        self.0.alpha = val.clamp(0.0, 1.0);
    }

    #[wasm_bindgen(getter)]
    pub fn beta(&self) -> f32 {
        self.0.beta
    }
    #[wasm_bindgen(setter)]
    pub fn set_beta(&mut self, val: f32) {
        self.0.beta = val.clamp(0.0, 1.0);
    }

    #[wasm_bindgen(getter)]
    pub fn concavity(&self) -> f32 {
        self.0.concavity
    }
    #[wasm_bindgen(setter)]
    pub fn set_concavity(&mut self, val: f32) {
        self.0.concavity = val.clamp(0.0, 1.0);
    }

    #[wasm_bindgen(getter)]
    pub fn plane_downsampling(&self) -> u32 {
        self.0.plane_downsampling
    }
    #[wasm_bindgen(setter)]
    pub fn set_plane_downsampling(&mut self, val: u32) {
        self.0.plane_downsampling = val;
    }

    #[wasm_bindgen(getter)]
    pub fn convex_hull_downsampling(&self) -> u32 {
        self.0.convex_hull_downsampling
    }
    #[wasm_bindgen(setter)]
    pub fn set_convex_hull_downsampling(&mut self, val: u32) {
        self.0.convex_hull_downsampling = val;
    }

    #[wasm_bindgen(getter)]
    pub fn max_convex_hulls(&self) -> u32 {
        self.0.max_convex_hulls
    }
    #[wasm_bindgen(setter)]
    pub fn set_max_convex_hulls(&mut self, val: u32) {
        self.0.max_convex_hulls = val;
    }

    #[wasm_bindgen(getter)]
    pub fn resolution(&self) -> u32 {
        self.0.resolution
    }
    #[wasm_bindgen(setter)]
    pub fn set_resolution(&mut self, val: u32) {
        self.0.resolution = val;
    }

    #[wasm_bindgen(getter)]
    pub fn convex_hull_approximation(&self) -> bool {
        self.0.convex_hull_approximation
    }
    #[wasm_bindgen(setter)]
    pub fn set_convex_hull_approximation(&mut self, val: bool) {
        self.0.convex_hull_approximation = val;
    }
}

/// The vertex/index buffers of a convex polyhedron’s convex hull.
#[cfg(feature = "dim3")]
#[wasm_bindgen(getter_with_clone)]
pub struct RawConvexMeshData {
    pub vertices: Vec<f32>,
    pub indices: Vec<u32>,
}

#[wasm_bindgen]
pub struct RawShape(pub(crate) SharedShape);

#[wasm_bindgen]
impl RawShape {
    pub fn shapeType(&self) -> RawShapeType {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::Ball => RawShapeType::Ball,
            rapier::geometry::ShapeType::Cuboid => RawShapeType::Cuboid,
            rapier::geometry::ShapeType::Capsule => RawShapeType::Capsule,
            rapier::geometry::ShapeType::Segment => RawShapeType::Segment,
            rapier::geometry::ShapeType::Polyline => RawShapeType::Polyline,
            rapier::geometry::ShapeType::Triangle => RawShapeType::Triangle,
            rapier::geometry::ShapeType::TriMesh => RawShapeType::TriMesh,
            rapier::geometry::ShapeType::HeightField => RawShapeType::HeightField,
            rapier::geometry::ShapeType::Compound => RawShapeType::Compound,
            rapier::geometry::ShapeType::HalfSpace => RawShapeType::HalfSpace,
            rapier::geometry::ShapeType::Voxels => RawShapeType::Voxels,
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::ConvexPolyhedron => RawShapeType::ConvexPolyhedron,
            #[cfg(feature = "dim2")]
            rapier::geometry::ShapeType::ConvexPolygon => RawShapeType::ConvexPolygon,
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::Cylinder => RawShapeType::Cylinder,
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::Cone => RawShapeType::Cone,
            rapier::geometry::ShapeType::RoundCuboid => RawShapeType::RoundCuboid,
            rapier::geometry::ShapeType::RoundTriangle => RawShapeType::RoundTriangle,
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCylinder => RawShapeType::RoundCylinder,
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCone => RawShapeType::RoundCone,
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundConvexPolyhedron => {
                RawShapeType::RoundConvexPolyhedron
            }
            #[cfg(feature = "dim2")]
            rapier::geometry::ShapeType::RoundConvexPolygon => RawShapeType::RoundConvexPolygon,
            rapier::geometry::ShapeType::Custom => panic!("Not yet implemented."),
        }
    }

    pub fn halfspaceNormal(&self) -> Option<RawVector> {
        self.0
            .as_halfspace()
            .map(|halfspace| halfspace.normal.into())
    }

    pub fn halfExtents(&self) -> Option<RawVector> {
        self.0
            .as_cuboid()
            .map(|cuboid| cuboid.half_extents.into())
            .or_else(|| {
                self.0
                    .as_round_cuboid()
                    .map(|cuboid| cuboid.inner_shape.half_extents.into())
            })
    }

    pub fn radius(&self) -> Option<f32> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::Ball => self.0.as_ball().map(|ball| ball.radius),
            rapier::geometry::ShapeType::Capsule => {
                self.0.as_capsule().map(|capsule| capsule.radius)
            }
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::Cylinder => {
                self.0.as_cylinder().map(|cylinder| cylinder.radius)
            }
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCylinder => self
                .0
                .as_round_cylinder()
                .map(|cylinder| cylinder.inner_shape.radius),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::Cone => self.0.as_cone().map(|cone| cone.radius),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCone => {
                self.0.as_round_cone().map(|cone| cone.inner_shape.radius)
            }
            _ => None,
        }
    }

    pub fn halfHeight(&self) -> Option<f32> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::Capsule => {
                self.0.as_capsule().map(|capsule| capsule.half_height())
            }
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::Cylinder => {
                self.0.as_cylinder().map(|cylinder| cylinder.half_height)
            }
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCylinder => self
                .0
                .as_round_cylinder()
                .map(|cylinder| cylinder.inner_shape.half_height),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::Cone => self.0.as_cone().map(|cone| cone.half_height),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCone => self
                .0
                .as_round_cone()
                .map(|cone| cone.inner_shape.half_height),
            _ => None,
        }
    }

    pub fn roundRadius(&self) -> Option<f32> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::RoundCuboid => {
                self.0.as_round_cuboid().map(|cuboid| cuboid.border_radius)
            }
            rapier::geometry::ShapeType::RoundTriangle => self
                .0
                .as_round_triangle()
                .map(|triangle| triangle.border_radius),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCylinder => self
                .0
                .as_round_cylinder()
                .map(|cylinder| cylinder.border_radius),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundCone => {
                self.0.as_round_cone().map(|cone| cone.border_radius)
            }
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundConvexPolyhedron => self
                .0
                .as_round_convex_polyhedron()
                .map(|polyhedron| polyhedron.border_radius),
            #[cfg(feature = "dim2")]
            rapier::geometry::ShapeType::RoundConvexPolygon => self
                .0
                .as_round_convex_polygon()
                .map(|polygon| polygon.border_radius),
            _ => None,
        }
    }

    pub fn voxelData(&self) -> Option<Vec<i32>> {
        let voxels = self.0.as_voxels()?;
        Some(
            voxels
                .voxels()
                .filter_map(|vox| (!vox.state.is_empty()).then_some(vox.grid_coords))
                .flat_map(|ids| ids.to_array())
                .collect(),
        )
    }

    pub fn voxelSize(&self) -> Option<RawVector> {
        self.0
            .as_voxels()
            .map(|voxels| RawVector(voxels.voxel_size()))
    }

    /// The vertices of this shape, if it is vertex-based.
    ///
    /// For convex polyhedra, this returns the vertices of a convex hull recomputed with
    /// `try_convex_hull` (so they may differ in count and order from the points the shape
    /// was built from), ensuring the result can be fed back to `RawShape::convexMesh`.
    /// If both `vertices` and `indices` are needed, prefer `convexMeshData` which computes
    /// the convex hull only once.
    pub fn vertices(&self) -> Option<Vec<f32>> {
        let flatten =
            |vertices: &[Vector]| vertices.iter().flat_map(|point| point.to_array()).collect();

        match self.0.shape_type() {
            rapier::geometry::ShapeType::TriMesh => {
                self.0.as_trimesh().map(|mesh| flatten(mesh.vertices()))
            }
            #[cfg(feature = "dim2")]
            rapier::geometry::ShapeType::Polyline => self
                .0
                .as_polyline()
                .map(|polyline| flatten(polyline.vertices())),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::ConvexPolyhedron => self
                .0
                .as_convex_polyhedron()
                .and_then(normalized_convex_polyhedron_mesh)
                .map(|(points, _)| flatten(&points)),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundConvexPolyhedron => self
                .0
                .as_round_convex_polyhedron()
                .and_then(|polyhedron| normalized_convex_polyhedron_mesh(&polyhedron.inner_shape))
                .map(|(points, _)| flatten(&points)),
            #[cfg(feature = "dim2")]
            rapier::geometry::ShapeType::ConvexPolygon => self
                .0
                .as_convex_polygon()
                .map(|polygon| flatten(polygon.points())),
            #[cfg(feature = "dim2")]
            rapier::geometry::ShapeType::RoundConvexPolygon => self
                .0
                .as_round_convex_polygon()
                .map(|polygon| flatten(polygon.inner_shape.points())),
            rapier::geometry::ShapeType::Segment => self
                .0
                .as_segment()
                .map(|segment| flatten(&[segment.a, segment.b])),
            rapier::geometry::ShapeType::RoundTriangle => {
                self.0.as_round_triangle().map(|triangle| {
                    flatten(&[
                        triangle.inner_shape.a,
                        triangle.inner_shape.b,
                        triangle.inner_shape.c,
                    ])
                })
            }
            rapier::geometry::ShapeType::Triangle => self
                .0
                .as_triangle()
                .map(|triangle| flatten(&[triangle.a, triangle.b, triangle.c])),
            _ => None,
        }
    }

    pub fn indices(&self) -> Option<Vec<u32>> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::TriMesh => self.0.as_trimesh().map(|mesh| {
                mesh.indices()
                    .iter()
                    .flat_map(|triangle| triangle.iter())
                    .copied()
                    .collect()
            }),
            rapier::geometry::ShapeType::Polyline => self.0.as_polyline().map(|polyline| {
                polyline
                    .indices()
                    .iter()
                    .flat_map(|segment| segment.iter())
                    .copied()
                    .collect()
            }),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::ConvexPolyhedron => self
                .0
                .as_convex_polyhedron()
                .and_then(normalized_convex_polyhedron_mesh)
                .map(|(_, indices)| indices),
            #[cfg(feature = "dim3")]
            rapier::geometry::ShapeType::RoundConvexPolyhedron => self
                .0
                .as_round_convex_polyhedron()
                .and_then(|polyhedron| normalized_convex_polyhedron_mesh(&polyhedron.inner_shape))
                .map(|(_, indices)| indices),
            _ => None,
        }
    }

    /// The vertices and indices of the convex hull of this convex polyhedron, recomputed
    /// with `try_convex_hull` so that the result can always be fed back to
    /// `RawShape::convexMesh`.
    ///
    /// This computes the convex hull only once, unlike calling both `vertices()` and
    /// `indices()`.
    #[cfg(feature = "dim3")]
    pub fn convexMeshData(&self) -> Option<RawConvexMeshData> {
        let polyhedron = match self.0.shape_type() {
            rapier::geometry::ShapeType::ConvexPolyhedron => self.0.as_convex_polyhedron(),
            rapier::geometry::ShapeType::RoundConvexPolyhedron => self
                .0
                .as_round_convex_polyhedron()
                .map(|polyhedron| &polyhedron.inner_shape),
            _ => None,
        }?;
        let (points, indices) = normalized_convex_polyhedron_mesh(polyhedron)?;
        Some(RawConvexMeshData {
            vertices: points.iter().flat_map(|point| point.to_array()).collect(),
            indices,
        })
    }

    pub fn compoundFlags(&self) -> Option<u32> {
        self.0
            .as_compound()
            .map(|compound| compound.flags().bits() as u32)
    }

    pub fn polylineFlags(&self) -> Option<u32> {
        self.0
            .as_polyline()
            .map(|polyline| polyline.flags().bits() as u32)
    }

    pub fn triMeshFlags(&self) -> Option<u32> {
        self.0
            .as_trimesh()
            .map(|trimesh| trimesh.flags().bits() as u32)
    }

    #[cfg(feature = "dim3")]
    pub fn heightFieldFlags(&self) -> Option<u32> {
        self.0
            .as_heightfield()
            .map(|heightfield| heightfield.flags().bits() as u32)
    }

    pub fn heightfieldHeights(&self) -> Option<Vec<f32>> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::HeightField => {
                self.0.as_heightfield().map(|heightfield| {
                    #[cfg(feature = "dim2")]
                    {
                        heightfield.heights().as_slice().to_vec()
                    }
                    #[cfg(feature = "dim3")]
                    {
                        heightfield.heights().data().to_vec()
                    }
                })
            }
            _ => None,
        }
    }

    pub fn heightfieldScale(&self) -> Option<RawVector> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::HeightField => self
                .0
                .as_heightfield()
                .map(|heightfield| RawVector(heightfield.scale())),
            _ => None,
        }
    }

    #[cfg(feature = "dim3")]
    pub fn heightfieldNRows(&self) -> Option<usize> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::HeightField => self
                .0
                .as_heightfield()
                .map(|heightfield| heightfield.nrows()),
            _ => None,
        }
    }

    #[cfg(feature = "dim3")]
    pub fn heightfieldNCols(&self) -> Option<usize> {
        match self.0.shape_type() {
            rapier::geometry::ShapeType::HeightField => self
                .0
                .as_heightfield()
                .map(|heightfield| heightfield.ncols()),
            _ => None,
        }
    }

    pub fn compoundLen(&self) -> Option<usize> {
        self.0.as_compound().map(|compound| compound.shapes().len())
    }

    pub fn compoundShape(&self, index: usize) -> Option<RawShape> {
        self.0
            .as_compound()
            .and_then(|compound| compound.shapes().get(index))
            .map(|(_, shape)| RawShape(shape.clone()))
    }

    pub fn compoundTranslation(&self, index: usize) -> Option<RawVector> {
        self.0
            .as_compound()
            .and_then(|compound| compound.shapes().get(index))
            .map(|(position, _)| position.translation.into())
    }

    pub fn compoundRotation(&self, index: usize) -> Option<RawRotation> {
        self.0
            .as_compound()
            .and_then(|compound| compound.shapes().get(index))
            .map(|(position, _)| position.rotation.into())
    }

    #[cfg(feature = "dim2")]
    pub fn cuboid(hx: f32, hy: f32) -> Self {
        Self(SharedShape::cuboid(hx, hy))
    }

    #[cfg(feature = "dim3")]
    pub fn cuboid(hx: f32, hy: f32, hz: f32) -> Self {
        Self(SharedShape::cuboid(hx, hy, hz))
    }

    #[cfg(feature = "dim2")]
    pub fn roundCuboid(hx: f32, hy: f32, borderRadius: f32) -> Self {
        Self(SharedShape::round_cuboid(hx, hy, borderRadius))
    }

    #[cfg(feature = "dim3")]
    pub fn roundCuboid(hx: f32, hy: f32, hz: f32, borderRadius: f32) -> Self {
        Self(SharedShape::round_cuboid(hx, hy, hz, borderRadius))
    }

    pub fn ball(radius: f32) -> Self {
        Self(SharedShape::ball(radius))
    }

    pub fn halfspace(normal: &RawVector) -> Self {
        Self(SharedShape::halfspace(normal.0.normalize()))
    }

    pub fn capsule(halfHeight: f32, radius: f32) -> Self {
        let p2 = Vector::Y * halfHeight;
        let p1 = -p2;
        Self(SharedShape::capsule(p1, p2, radius))
    }

    #[cfg(feature = "dim3")]
    pub fn cylinder(halfHeight: f32, radius: f32) -> Self {
        Self(SharedShape::cylinder(halfHeight, radius))
    }

    #[cfg(feature = "dim3")]
    pub fn roundCylinder(halfHeight: f32, radius: f32, borderRadius: f32) -> Self {
        Self(SharedShape::round_cylinder(
            halfHeight,
            radius,
            borderRadius,
        ))
    }

    #[cfg(feature = "dim3")]
    pub fn cone(halfHeight: f32, radius: f32) -> Self {
        Self(SharedShape::cone(halfHeight, radius))
    }

    #[cfg(feature = "dim3")]
    pub fn roundCone(halfHeight: f32, radius: f32, borderRadius: f32) -> Self {
        Self(SharedShape::round_cone(halfHeight, radius, borderRadius))
    }

    pub fn voxels(voxel_size: &RawVector, grid_coords: Vec<i32>) -> Self {
        let grid_coords: Vec<_> = grid_coords
            .chunks_exact(DIM)
            .map(IVector::from_slice)
            .collect();
        Self(SharedShape::voxels(voxel_size.0, &grid_coords))
    }

    pub fn voxelsFromPoints(voxel_size: &RawVector, points: Vec<f32>) -> Self {
        let points: Vec<_> = points.chunks_exact(DIM).map(Vector::from_slice).collect();
        Self(SharedShape::voxels_from_points(voxel_size.0, &points))
    }

    pub fn polyline(vertices: Vec<f32>, indices: Vec<u32>, flags: u32) -> Self {
        use rapier::parry::shape::{Polyline, PolylineFlags};
        let flags = PolylineFlags::from_bits(flags as u8).unwrap_or_default();
        let vertices = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        let indices: Vec<_> = indices.chunks(2).map(|v| [v[0], v[1]]).collect();
        let indices = if indices.is_empty() {
            None
        } else {
            Some(indices)
        };
        Self(SharedShape::new(Polyline::with_flags(
            vertices, indices, flags,
        )))
    }

    pub fn trimesh(vertices: Vec<f32>, indices: Vec<u32>, flags: u32) -> Option<RawShape> {
        let flags = TriMeshFlags::from_bits(flags as u16).unwrap_or_default();
        let vertices = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        let indices = indices.chunks(3).map(|v| [v[0], v[1], v[2]]).collect();
        SharedShape::trimesh_with_flags(vertices, indices, flags)
            .ok()
            .map(Self)
    }

    #[cfg(feature = "dim2")]
    pub fn heightfield(heights: Vec<f32>, scale: &RawVector) -> Self {
        Self(SharedShape::heightfield(heights, scale.0))
    }

    #[cfg(feature = "dim3")]
    pub fn heightfield(
        nrows: u32,
        ncols: u32,
        heights: Vec<f32>,
        scale: &RawVector,
        flags: u32,
    ) -> Self {
        let flags =
            rapier::parry::shape::HeightFieldFlags::from_bits(flags as u8).unwrap_or_default();
        let heights = Array2::new(nrows as usize + 1, ncols as usize + 1, heights);
        Self(SharedShape::heightfield_with_flags(heights, scale.0, flags))
    }

    pub fn segment(p1: &RawVector, p2: &RawVector) -> Self {
        Self(SharedShape::segment(p1.0.into(), p2.0.into()))
    }

    pub fn triangle(p1: &RawVector, p2: &RawVector, p3: &RawVector) -> Self {
        Self(SharedShape::triangle(p1.0.into(), p2.0.into(), p3.0.into()))
    }

    pub fn roundTriangle(
        p1: &RawVector,
        p2: &RawVector,
        p3: &RawVector,
        borderRadius: f32,
    ) -> Self {
        Self(SharedShape::round_triangle(
            p1.0.into(),
            p2.0.into(),
            p3.0.into(),
            borderRadius,
        ))
    }

    pub fn convexHull(points: Vec<f32>) -> Option<RawShape> {
        let points: Vec<_> = points.chunks(DIM).map(|v| Vector::from_slice(v)).collect();
        SharedShape::convex_hull(&points).map(|s| Self(s))
    }

    pub fn roundConvexHull(points: Vec<f32>, borderRadius: f32) -> Option<RawShape> {
        let points: Vec<_> = points.chunks(DIM).map(|v| Vector::from_slice(v)).collect();
        SharedShape::round_convex_hull(&points, borderRadius).map(|s| Self(s))
    }

    #[cfg(feature = "dim2")]
    pub fn convexPolyline(vertices: Vec<f32>) -> Option<RawShape> {
        let vertices = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        SharedShape::convex_polyline(vertices).map(|s| Self(s))
    }

    #[cfg(feature = "dim2")]
    pub fn roundConvexPolyline(vertices: Vec<f32>, borderRadius: f32) -> Option<RawShape> {
        let vertices = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        SharedShape::round_convex_polyline(vertices, borderRadius).map(|s| Self(s))
    }

    #[cfg(feature = "dim3")]
    pub fn convexMesh(vertices: Vec<f32>, indices: Vec<u32>) -> Option<RawShape> {
        let vertices = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        let indices: Vec<_> = indices.chunks(3).map(|v| [v[0], v[1], v[2]]).collect();
        SharedShape::convex_mesh(vertices, &indices).map(|s| Self(s))
    }

    #[cfg(feature = "dim3")]
    pub fn roundConvexMesh(
        vertices: Vec<f32>,
        indices: Vec<u32>,
        borderRadius: f32,
    ) -> Option<RawShape> {
        let vertices = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        let indices: Vec<_> = indices.chunks(3).map(|v| [v[0], v[1], v[2]]).collect();
        SharedShape::round_convex_mesh(vertices, &indices, borderRadius).map(|s| Self(s))
    }

    pub fn compound(
        shapes: Vec<RawShape>,
        positions: Vec<f32>,
        rotations: Vec<f32>,
        flags: u32,
    ) -> RawShape {
        let mut compound_parts = Vec::new();
        let num_shapes = shapes.len();

        assert_eq!(
            positions.len(),
            num_shapes * DIM,
            "The compound positions array must contain DIM entries per shape."
        );
        #[cfg(feature = "dim2")]
        assert_eq!(
            rotations.len(),
            num_shapes,
            "The compound rotations array must contain one angle per shape."
        );
        #[cfg(feature = "dim3")]
        assert_eq!(
            rotations.len(),
            num_shapes * 4,
            "The compound rotations array must contain one quaternion (4 entries) per shape."
        );

        for i in 0..num_shapes {
            let pos_offset = i * DIM;

            #[cfg(feature = "dim2")]
            let translation = Vector::new(positions[pos_offset], positions[pos_offset + 1]);

            #[cfg(feature = "dim3")]
            let translation = Vector::new(
                positions[pos_offset],
                positions[pos_offset + 1],
                positions[pos_offset + 2],
            );

            #[cfg(feature = "dim2")]
            let rotation = Rotation::new(rotations[i]);

            #[cfg(feature = "dim3")]
            let rotation = {
                let rot_offset = i * 4;
                Rotation::from_xyzw(
                    rotations[rot_offset],     // x
                    rotations[rot_offset + 1], // y
                    rotations[rot_offset + 2], // z
                    rotations[rot_offset + 3], // w
                )
            };

            let pose = Pose::from_parts(translation, rotation);
            compound_parts.push((pose, shapes[i].0.clone()));
        }

        Self(compound_with_flags(compound_parts, flags))
    }

    pub fn convexDecomposition(
        vertices: Vec<f32>,
        indices: Vec<u32>,
        flags: u32,
    ) -> Option<RawShape> {
        Self::convexDecompositionWithParams(vertices, indices, &RawVHACDParameters::new(), flags)
    }

    pub fn convexDecompositionWithParams(
        vertices: Vec<f32>,
        indices: Vec<u32>,
        params: &RawVHACDParameters,
        flags: u32,
    ) -> Option<RawShape> {
        let vertices: Vec<_> = vertices
            .chunks(DIM)
            .map(|v| Vector::from_slice(v))
            .collect();
        #[cfg(feature = "dim2")]
        let indices: Vec<_> = indices.chunks(2).map(|v| [v[0], v[1]]).collect();
        #[cfg(feature = "dim3")]
        let indices: Vec<_> = indices.chunks(3).map(|v| [v[0], v[1], v[2]]).collect();

        // Same as `SharedShape::convex_decomposition_with_params`, except that a
        // decomposition yielding no convex part returns `None` instead of panicking
        // when building the empty compound.
        let decomp = VHACD::decompose(&params.0, &vertices, &indices, true);
        let mut parts = vec![];

        #[cfg(feature = "dim2")]
        for hull_vertices in decomp.compute_exact_convex_hulls(&vertices, &indices) {
            if let Some(convex) = SharedShape::convex_polyline(hull_vertices) {
                parts.push((Pose::identity(), convex));
            }
        }

        #[cfg(feature = "dim3")]
        for (hull_vertices, hull_indices) in decomp.compute_exact_convex_hulls(&vertices, &indices)
        {
            if let Some(convex) = SharedShape::convex_mesh(hull_vertices, &hull_indices) {
                parts.push((Pose::identity(), convex));
            }
        }

        if parts.is_empty() {
            return None;
        }

        Some(Self(compound_with_flags(parts, flags)))
    }

    pub fn castShape(
        &self,
        shapePos1: &RawVector,
        shapeRot1: &RawRotation,
        shapeVel1: &RawVector,
        shape2: &RawShape,
        shapePos2: &RawVector,
        shapeRot2: &RawRotation,
        shapeVel2: &RawVector,
        target_distance: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit> {
        let pos1 = Pose::from_parts(shapePos1.0.into(), shapeRot1.0);
        let pos2 = Pose::from_parts(shapePos2.0.into(), shapeRot2.0);

        self.0.castShape(
            &pos1,
            &shapeVel1.0,
            &*shape2.0,
            &pos2,
            &shapeVel2.0,
            target_distance,
            maxToi,
            stop_at_penetration,
        )
    }

    #[cfg(feature = "dim2")]
    pub fn castShapeNonlinear(
        &self,
        shape1Pos: &RawVector,
        shape1Rot: &RawRotation,
        shape1LocalCenter: &RawVector,
        shape1Linvel: &RawVector,
        shape1Angvel: f32,
        shape2: &RawShape,
        shape2Pos: &RawVector,
        shape2Rot: &RawRotation,
        shape2LocalCenter: &RawVector,
        shape2Linvel: &RawVector,
        shape2Angvel: f32,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit> {
        let motion1 = NonlinearRigidMotion::new(
            Pose::from_parts(shape1Pos.0.into(), shape1Rot.0),
            shape1LocalCenter.0,
            shape1Linvel.0,
            shape1Angvel,
        );
        let motion2 = NonlinearRigidMotion::new(
            Pose::from_parts(shape2Pos.0.into(), shape2Rot.0),
            shape2LocalCenter.0,
            shape2Linvel.0,
            shape2Angvel,
        );
        self.0.castShapeNonlinear(
            &motion1,
            &*shape2.0,
            &motion2,
            start_time,
            maxToi,
            stop_at_penetration,
        )
    }

    #[cfg(feature = "dim3")]
    pub fn castShapeNonlinear(
        &self,
        shape1Pos: &RawVector,
        shape1Rot: &RawRotation,
        shape1LocalCenter: &RawVector,
        shape1Linvel: &RawVector,
        shape1Angvel: &RawVector,
        shape2: &RawShape,
        shape2Pos: &RawVector,
        shape2Rot: &RawRotation,
        shape2LocalCenter: &RawVector,
        shape2Linvel: &RawVector,
        shape2Angvel: &RawVector,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
    ) -> Option<RawShapeCastHit> {
        let motion1 = NonlinearRigidMotion::new(
            Pose::from_parts(shape1Pos.0.into(), shape1Rot.0),
            shape1LocalCenter.0,
            shape1Linvel.0,
            shape1Angvel.0,
        );
        let motion2 = NonlinearRigidMotion::new(
            Pose::from_parts(shape2Pos.0.into(), shape2Rot.0),
            shape2LocalCenter.0,
            shape2Linvel.0,
            shape2Angvel.0,
        );
        self.0.castShapeNonlinear(
            &motion1,
            &*shape2.0,
            &motion2,
            start_time,
            maxToi,
            stop_at_penetration,
        )
    }

    pub fn intersectsShape(
        &self,
        shapePos1: &RawVector,
        shapeRot1: &RawRotation,
        shape2: &RawShape,
        shapePos2: &RawVector,
        shapeRot2: &RawRotation,
    ) -> bool {
        let pos1 = Pose::from_parts(shapePos1.0.into(), shapeRot1.0);
        let pos2 = Pose::from_parts(shapePos2.0.into(), shapeRot2.0);

        self.0.intersectsShape(&pos1, &*shape2.0, &pos2)
    }

    pub fn contactShape(
        &self,
        shapePos1: &RawVector,
        shapeRot1: &RawRotation,
        shape2: &RawShape,
        shapePos2: &RawVector,
        shapeRot2: &RawRotation,
        prediction: f32,
    ) -> Option<RawShapeContact> {
        let pos1 = Pose::from_parts(shapePos1.0.into(), shapeRot1.0);
        let pos2 = Pose::from_parts(shapePos2.0.into(), shapeRot2.0);

        self.0.contactShape(&pos1, &*shape2.0, &pos2, prediction)
    }

    pub fn containsPoint(
        &self,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        point: &RawVector,
    ) -> bool {
        let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);

        self.0.containsPoint(&pos, &point.0.into())
    }

    pub fn projectPoint(
        &self,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        point: &RawVector,
        solid: bool,
    ) -> RawPointProjection {
        let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);

        self.0.projectPoint(&pos, &point.0.into(), solid)
    }

    pub fn intersectsRay(
        &self,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        rayOrig: &RawVector,
        rayDir: &RawVector,
        maxToi: f32,
    ) -> bool {
        let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);

        self.0
            .intersectsRay(&pos, rayOrig.0.into(), rayDir.0.into(), maxToi)
    }

    pub fn castRay(
        &self,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        rayOrig: &RawVector,
        rayDir: &RawVector,
        maxToi: f32,
        solid: bool,
    ) -> f32 {
        let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);

        self.0
            .castRay(&pos, rayOrig.0.into(), rayDir.0.into(), maxToi, solid)
    }

    pub fn castRayAndGetNormal(
        &self,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        rayOrig: &RawVector,
        rayDir: &RawVector,
        maxToi: f32,
        solid: bool,
    ) -> Option<RawRayIntersection> {
        let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);

        self.0
            .castRayAndGetNormal(&pos, rayOrig.0.into(), rayDir.0.into(), maxToi, solid)
    }
}

#[cfg(all(test, feature = "dim3"))]
mod tests {
    use super::RawShape;

    #[test]
    fn convex_decomposition_of_degenerate_mesh_returns_none() {
        // A single zero-area triangle can’t produce any convex part.
        let vertices = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 0.0, 0.0];
        let indices = vec![0, 1, 2];
        assert!(RawShape::convexDecomposition(vertices, indices).is_none());
    }

    #[test]
    fn raw_convex_mesh_accessors_round_trip_with_collinear_boundary_vertex() {
        let vertices = vec![
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0,
            1.0, 1.0, 1.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.5,
        ];
        let indices = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 8],
            [8, 5, 4],
            [0, 8, 7],
            [8, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
        ];
        let flat_indices: Vec<u32> = indices
            .iter()
            .flat_map(|triangle| triangle.iter())
            .copied()
            .collect();

        let raw_shape = RawShape::convexMesh(vertices, flat_indices).unwrap();
        let roundtrip_vertices = raw_shape.vertices().unwrap();
        let roundtrip_indices = raw_shape.indices().unwrap();

        assert!(RawShape::convexMesh(roundtrip_vertices, roundtrip_indices).is_some());
    }

    #[test]
    fn captured_invalid_convex_mesh_export_is_not_reconstructable() {
        let vertices = vec![
            -3.2503600120544434,
            19.476539611816406,
            -2.0955400466918945,
            -3.3597400188446045,
            19.960920333862305,
            -2.0330400466918945,
            -3.1253600120544434,
            20.30466079711914,
            -2.126800060272217,
            -2.3614742755889893,
            20.145801544189453,
            -1.71620512008667,
            -3.3284800052642822,
            20.007780075073242,
            -1.8768000602722168,
            -2.3614742755889893,
            20.138565063476562,
            -1.8094041347503662,
            -3.1878600120544434,
            19.476539611816406,
            -1.8924200534820557,
            -2.3614742755889893,
            20.05278968811035,
            -1.4539750814437866,
            -2.3614742755889893,
            20.1295166015625,
            -1.4817370176315308,
            -3.0941200256347656,
            20.382780075073242,
            -1.8768000602722168,
            -2.3614742755889893,
            19.238826751708984,
            -1.366246223449707,
            -2.3614742755889893,
            19.214706420898438,
            -1.3726158142089844,
            -2.3614742755889893,
            19.113746643066406,
            -1.4277477264404297,
            -2.3614742755889893,
            19.131973266601562,
            -1.6892800331115723,
            -2.3614742755889893,
            19.141845703125,
            -1.792968511581421,
            -2.526392936706543,
            20.19354248046875,
            -1.9115056991577148,
            -2.448280096054077,
            19.144739151000977,
            -1.7378942966461182,
            -2.448280096054077,
            19.153003692626953,
            -1.824700117111206,
            -2.7034800052642822,
            19.195280075073242,
            -2.0174200534820557,
            -2.448280096054077,
            19.155406951904297,
            -1.8499374389648438,
            -2.406599998474121,
            20.17966079711914,
            -1.5018000602722168,
            -2.4691200256347656,
            20.085920333862305,
            -1.4705400466918945,
            -2.688455820083618,
            19.69875144958496,
            -2.0099079608917236,
            -2.6722400188446045,
            20.24216079711914,
            -2.001800060272217,
            -2.7034800052642822,
            19.185195922851562,
            -1.9115058183670044,
            -2.6722400188446045,
            20.320280075073242,
            -1.6580400466918945,
            -2.7034800052642822,
            19.164039611816406,
            -1.6892800331115723,
        ];
        let indices = vec![
            1, 4, 9, 1, 0, 4, 6, 4, 0, 6, 10, 4, 2, 1, 9, 2, 0, 1, 26, 6, 0, 26, 12, 6, 11, 6, 12,
            11, 10, 6, 21, 20, 25, 21, 25, 9, 21, 9, 4, 21, 4, 10, 8, 20, 21, 8, 21, 7, 26, 0, 18,
            13, 12, 26, 13, 26, 18, 13, 18, 14, 3, 5, 25, 3, 25, 20, 3, 20, 8, 7, 21, 10, 7, 10,
            11, 7, 11, 12, 7, 12, 13, 7, 13, 14, 7, 14, 5, 7, 5, 3, 7, 3, 8, 18, 0, 2, 18, 23, 5,
            25, 5, 23, 23, 15, 5, 23, 22, 18, 23, 18, 2, 23, 2, 9, 23, 9, 25, 18, 5, 14,
        ];

        assert!(RawShape::convexMesh(vertices, indices).is_none());
    }

    #[test]
    fn raw_convex_hull_accessors_round_trip_with_redundant_points() {
        let vertices = vec![
            -3.2503600120544434,
            19.476539611816406,
            -2.0955400466918945,
            -3.3597400188446045,
            19.960920333862305,
            -2.0330400466918945,
            -3.1253600120544434,
            20.30466079711914,
            -2.126800060272217,
            -2.3614742755889893,
            20.145801544189453,
            -1.71620512008667,
            -3.3284800052642822,
            20.007780075073242,
            -1.8768000602722168,
            -2.3614742755889893,
            20.138565063476562,
            -1.8094041347503662,
            -3.1878600120544434,
            19.476539611816406,
            -1.8924200534820557,
            -2.3614742755889893,
            20.05278968811035,
            -1.4539750814437866,
            -2.3614742755889893,
            20.1295166015625,
            -1.4817370176315308,
            -3.0941200256347656,
            20.382780075073242,
            -1.8768000602722168,
            -2.3614742755889893,
            19.238826751708984,
            -1.366246223449707,
            -2.3614742755889893,
            19.214706420898438,
            -1.3726158142089844,
            -2.3614742755889893,
            19.113746643066406,
            -1.4277477264404297,
            -2.3614742755889893,
            19.131973266601562,
            -1.6892800331115723,
            -2.3614742755889893,
            19.141845703125,
            -1.792968511581421,
            -2.526392936706543,
            20.19354248046875,
            -1.9115056991577148,
            -2.448280096054077,
            19.144739151000977,
            -1.7378942966461182,
            -2.448280096054077,
            19.153003692626953,
            -1.824700117111206,
            -2.7034800052642822,
            19.195280075073242,
            -2.0174200534820557,
            -2.448280096054077,
            19.155406951904297,
            -1.8499374389648438,
            -2.406599998474121,
            20.17966079711914,
            -1.5018000602722168,
            -2.4691200256347656,
            20.085920333862305,
            -1.4705400466918945,
            -2.688455820083618,
            19.69875144958496,
            -2.0099079608917236,
            -2.6722400188446045,
            20.24216079711914,
            -2.001800060272217,
            -2.7034800052642822,
            19.185195922851562,
            -1.9115058183670044,
            -2.6722400188446045,
            20.320280075073242,
            -1.6580400466918945,
            -2.7034800052642822,
            19.164039611816406,
            -1.6892800331115723,
        ];

        let raw_shape = RawShape::convexHull(vertices).unwrap();
        let roundtrip_vertices = raw_shape.vertices().unwrap();
        let roundtrip_indices = raw_shape.indices().unwrap();

        assert!(RawShape::convexMesh(roundtrip_vertices, roundtrip_indices).is_some());
    }
}

/// A compound shape with the given `CompoundFlags` bits (the default weld tolerance).
fn compound_with_flags(parts: Vec<(Pose, SharedShape)>, flags: u32) -> SharedShape {
    use rapier::parry::shape::{Compound, CompoundFlags};
    let flags = CompoundFlags::from_bits(flags as u8).unwrap_or_default();
    SharedShape::new(Compound::with_flags(parts, flags, None))
}

#[cfg(feature = "dim2")]
mod oriented_polyline_2d {
    use rapier::geometry::Shape;
    use rapier::math::{Pose, Vector};
    use rapier::parry::query::{self, Contact};
    use rapier::parry::shape::{Polyline, PolylineFlags, TypedShape};

    #[derive(Copy, Clone)]
    struct PolyEdge {
        a: Vector,
        b: Vector,
        outward: Vector,
    }

    struct WorldPoly {
        edges: Vec<PolyEdge>,
    }

    fn solid_polyline(shape: &dyn Shape) -> Option<&Polyline> {
        let poly = shape.as_polyline()?;
        if !poly.flags().contains(PolylineFlags::ORIENTED) {
            return None;
        }
        let indices = poly.indices();
        if indices.len() < 3 {
            return None;
        }
        let n_verts = poly.vertices().len();
        let mut balance = vec![0i32; n_verts];
        for &[a, b] in indices {
            let (ai, bi) = (a as usize, b as usize);
            if ai >= n_verts || bi >= n_verts || ai == bi {
                return None;
            }
            balance[ai] += 1;
            balance[bi] -= 1;
        }
        balance.into_iter().all(|b| b == 0).then_some(poly)
    }

    fn has_solid_polyline(shape: &dyn Shape) -> bool {
        solid_polyline(shape).is_some()
            || shape
                .as_compound()
                .is_some_and(|c| c.shapes().iter().any(|(_, s)| has_solid_polyline(&**s)))
    }

    impl WorldPoly {
        fn from_polyline(pos: &Pose, poly: &Polyline) -> Option<Self> {
            let verts: Vec<Vector> = poly.vertices().iter().map(|&v| *pos * v).collect();
            let twice_area: f32 = poly
                .indices()
                .iter()
                .map(|&[a, b]| {
                    let pa = verts[a as usize];
                    let pb = verts[b as usize];
                    pa.x * pb.y - pa.y * pb.x
                })
                .sum();
            let sign = if twice_area >= 0.0 { 1.0 } else { -1.0 };
            let mut edges = Vec::with_capacity(poly.indices().len());
            for &[a, b] in poly.indices() {
                let pa = verts[a as usize];
                let pb = verts[b as usize];
                let d = pb - pa;
                let len = d.length();
                if len > 1.0e-9 {
                    edges.push(PolyEdge {
                        a: pa,
                        b: pb,
                        outward: Vector::new(sign * d.y / len, -sign * d.x / len),
                    });
                }
            }
            (edges.len() >= 3).then_some(Self { edges })
        }

        fn from_loop(pos: &Pose, local_pts: &[Vector]) -> Option<Self> {
            if local_pts.len() < 3 {
                return None;
            }
            let verts: Vec<Vector> = local_pts.iter().map(|&v| *pos * v).collect();
            let n = verts.len();
            let twice_area: f32 = (0..n)
                .map(|i| {
                    let pa = verts[i];
                    let pb = verts[(i + 1) % n];
                    pa.x * pb.y - pa.y * pb.x
                })
                .sum();
            if twice_area.abs() <= 1.0e-14 {
                return None;
            }
            let sign = if twice_area >= 0.0 { 1.0 } else { -1.0 };
            let mut edges = Vec::with_capacity(n);
            for i in 0..n {
                let pa = verts[i];
                let pb = verts[(i + 1) % n];
                let d = pb - pa;
                let len = d.length();
                if len > 1.0e-9 {
                    edges.push(PolyEdge {
                        a: pa,
                        b: pb,
                        outward: Vector::new(sign * d.y / len, -sign * d.x / len),
                    });
                }
            }
            (edges.len() >= 3).then_some(Self { edges })
        }

        fn from_cuboid(pos: &Pose, he: Vector) -> Option<Self> {
            Self::from_loop(
                pos,
                &[
                    Vector::new(-he.x, -he.y),
                    Vector::new(he.x, -he.y),
                    Vector::new(he.x, he.y),
                    Vector::new(-he.x, he.y),
                ],
            )
        }

        fn contains_point(&self, p: Vector) -> bool {
            let mut inside = false;
            for e in &self.edges {
                let (a, b) = (e.a, e.b);
                let ab = b - a;
                let len_sq = ab.length_squared();
                if len_sq > 0.0 {
                    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
                    if (a + ab * t - p).length_squared() <= 1.0e-14 {
                        return true;
                    }
                }
                if (a.y > p.y) != (b.y > p.y) {
                    let x_cross = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
                    if p.x < x_cross {
                        inside = !inside;
                    }
                }
            }
            inside
        }

        fn project_point(&self, p: Vector) -> (Vector, Vector, f32) {
            let mut best_d2 = f32::INFINITY;
            let mut best_q = p;
            let mut best_n = Vector::Y;
            for e in &self.edges {
                let ab = e.b - e.a;
                let len_sq = ab.length_squared();
                let t = if len_sq > 0.0 {
                    ((p - e.a).dot(ab) / len_sq).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let q = e.a + ab * t;
                let d2 = (p - q).length_squared();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_q = q;
                    best_n = e.outward;
                }
            }
            (best_q, best_n, best_d2.sqrt())
        }
    }

    fn flip_contact(c: Contact) -> Contact {
        Contact::new(c.point2, c.point1, c.normal2, c.normal1, c.dist)
    }

    fn best_contact(a: Option<Contact>, b: Option<Contact>) -> Option<Contact> {
        match (a, b) {
            (Some(ca), Some(cb)) => Some(if cb.dist < ca.dist { cb } else { ca }),
            (Some(ca), None) => Some(ca),
            (None, Some(cb)) => Some(cb),
            (None, None) => None,
        }
    }

    fn cross2(a: Vector, b: Vector) -> f32 {
        a.x * b.y - a.y * b.x
    }

    fn segment_closest_points(
        a1: Vector,
        b1: Vector,
        a2: Vector,
        b2: Vector,
    ) -> (Vector, Vector, f32) {
        let d1 = b1 - a1;
        let d2 = b2 - a2;
        let denom = cross2(d1, d2);
        if denom.abs() > 1.0e-12 {
            let t = cross2(a2 - a1, d2) / denom;
            let u = cross2(a2 - a1, d1) / denom;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                let p = a1 + d1 * t;
                return (p, p, 0.0);
            }
        }
        let candidates = [
            {
                let len2 = d2.length_squared();
                let u = if len2 > 0.0 {
                    ((a1 - a2).dot(d2) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (a1, a2 + d2 * u)
            },
            {
                let len2 = d2.length_squared();
                let u = if len2 > 0.0 {
                    ((b1 - a2).dot(d2) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (b1, a2 + d2 * u)
            },
            {
                let len1 = d1.length_squared();
                let t = if len1 > 0.0 {
                    ((a2 - a1).dot(d1) / len1).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (a1 + d1 * t, a2)
            },
            {
                let len1 = d1.length_squared();
                let t = if len1 > 0.0 {
                    ((b2 - a1).dot(d1) / len1).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (a1 + d1 * t, b2)
            },
        ];
        let mut best = (candidates[0].0, candidates[0].1, f32::INFINITY);
        for (q1, q2) in candidates {
            let d2 = (q2 - q1).length_squared();
            if d2 < best.2 {
                best = (q1, q2, d2);
            }
        }
        best
    }

    fn push_unique_normal(normals: &mut Vec<Vector>, n: Vector) {
        if let Some(unit) = n.try_normalize() {
            if !normals.iter().any(|m| m.dot(unit) > 0.999_999) {
                normals.push(unit);
            }
        }
    }

    #[derive(Copy, Clone)]
    struct SlabTrap {
        lo_l: f32,
        hi_l: f32,
        lo_r: f32,
        hi_r: f32,
    }

    fn poly_slab_traps(
        poly: &WorldPoly,
        t: Vector,
        n: Vector,
        tau_l: f32,
        tau_r: f32,
    ) -> Vec<SlabTrap> {
        let tau_mid = 0.5 * (tau_l + tau_r);
        let mut crossings: Vec<(f32, f32, f32)> = Vec::new();
        for e in &poly.edges {
            let ta = e.a.dot(t);
            let tb = e.b.dot(t);
            let (min_t, max_t) = if ta <= tb { (ta, tb) } else { (tb, ta) };
            if min_t <= tau_l && max_t >= tau_r {
                let dt = tb - ta;
                let sa = e.a.dot(n);
                let ds = e.b.dot(n) - sa;
                let s_l = sa + ((tau_l - ta) / dt) * ds;
                let s_m = sa + ((tau_mid - ta) / dt) * ds;
                let s_r = sa + ((tau_r - ta) / dt) * ds;
                crossings.push((s_m, s_l, s_r));
            }
        }
        crossings.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut traps = Vec::with_capacity(crossings.len() / 2);
        let mut i = 0;
        while i + 1 < crossings.len() {
            let low = crossings[i];
            let high = crossings[i + 1];
            traps.push(SlabTrap {
                lo_l: low.1.min(high.1),
                hi_l: low.1.max(high.1),
                lo_r: low.2.min(high.2),
                hi_r: low.2.max(high.2),
            });
            i += 2;
        }
        traps
    }

    struct SeparationWitness {
        delta: f32,
        point1: Vector,
    }

    fn directional_separation(
        p1: &WorldPoly,
        p2_traps_at: impl Fn(Vector, Vector, f32, f32, &mut Vec<SlabTrap>),
        p2_taus: &[Vector],
        n: Vector,
    ) -> Option<SeparationWitness> {
        let t = Vector::new(-n.y, n.x);
        let mut p1_min_t = f32::INFINITY;
        let mut p1_max_t = f32::NEG_INFINITY;
        let mut taus: Vec<f32> = Vec::with_capacity(p1.edges.len() + p2_taus.len() + 2);
        for e in &p1.edges {
            let tau = e.a.dot(t);
            p1_min_t = p1_min_t.min(tau);
            p1_max_t = p1_max_t.max(tau);
            taus.push(tau);
        }
        let mut p2_min_t = f32::INFINITY;
        let mut p2_max_t = f32::NEG_INFINITY;
        for &v in p2_taus {
            let tau = v.dot(t);
            p2_min_t = p2_min_t.min(tau);
            p2_max_t = p2_max_t.max(tau);
            taus.push(tau);
        }
        let slab_lo = p1_min_t.max(p2_min_t);
        let slab_hi = p1_max_t.min(p2_max_t);
        if slab_hi - slab_lo <= 1.0e-7 {
            return None;
        }
        taus.retain(|&tau| tau >= slab_lo && tau <= slab_hi);
        taus.push(slab_lo);
        taus.push(slab_hi);
        taus.sort_by(|a, b| a.total_cmp(b));

        #[derive(Copy, Clone)]
        struct Forbidden {
            lo: f32,
            hi: f32,
            tau_l: f32,
            tau_r: f32,
            gap_l: f32,
            gap_r: f32,
            s1_l: f32,
            s1_r: f32,
        }

        let mut forbidden: Vec<Forbidden> = Vec::new();
        let mut traps2 = Vec::new();
        for w in taus.windows(2) {
            let (tau_l, tau_r) = (w[0], w[1]);
            if tau_r - tau_l <= 1.0e-7 {
                continue;
            }
            let traps1 = poly_slab_traps(p1, t, n, tau_l, tau_r);
            if traps1.is_empty() {
                continue;
            }
            traps2.clear();
            p2_traps_at(t, n, tau_l, tau_r, &mut traps2);
            if traps2.is_empty() {
                continue;
            }
            for a in &traps1 {
                for b in &traps2 {
                    let lo = (a.lo_l - b.hi_l).min(a.lo_r - b.hi_r);
                    let gap_l = a.hi_l - b.lo_l;
                    let gap_r = a.hi_r - b.lo_r;
                    let hi = gap_l.max(gap_r);
                    if hi > 1.0e-7 {
                        forbidden.push(Forbidden {
                            lo,
                            hi,
                            tau_l,
                            tau_r,
                            gap_l,
                            gap_r,
                            s1_l: a.hi_l,
                            s1_r: a.hi_r,
                        });
                    }
                }
            }
        }

        if !forbidden.iter().any(|f| f.lo < -1.0e-7 && f.hi > 1.0e-7) {
            return None;
        }
        forbidden.sort_by(|a, b| a.lo.total_cmp(&b.lo));

        let mut delta = 0.0f32;
        let mut active_end = 0usize;
        for (idx, f) in forbidden.iter().enumerate() {
            let blocks = if delta == 0.0 {
                f.lo < -1.0e-7
            } else {
                f.lo < delta - 1.0e-7
            };
            if blocks {
                if f.hi > delta {
                    delta = f.hi;
                }
                active_end = idx + 1;
            } else if delta > 0.0 && f.lo >= delta - 1.0e-7 {
                break;
            }
        }
        if !(delta > 0.0) {
            return None;
        }

        let tol = (1.0e-3 * delta).max(1.0e-5);
        let mut patch_min = f32::INFINITY;
        let mut patch_max = f32::NEG_INFINITY;
        for f in &forbidden[..active_end] {
            if f.hi >= delta - tol {
                if f.gap_l >= delta - tol {
                    patch_min = patch_min.min(f.tau_l);
                    patch_max = patch_max.max(f.tau_l);
                }
                if f.gap_r >= delta - tol {
                    patch_min = patch_min.min(f.tau_r);
                    patch_max = patch_max.max(f.tau_r);
                }
            }
        }
        let tau_c = if patch_min.is_finite() && patch_max.is_finite() {
            0.5 * (patch_min + patch_max)
        } else {
            0.5 * (slab_lo + slab_hi)
        };
        let mut best_s1 = 0.0f32;
        let mut best_gap = f32::NEG_INFINITY;
        for f in &forbidden[..active_end] {
            if f.hi >= delta - tol && tau_c >= f.tau_l - 1.0e-5 && tau_c <= f.tau_r + 1.0e-5 {
                let u = ((tau_c - f.tau_l) / (f.tau_r - f.tau_l)).clamp(0.0, 1.0);
                let gap = f.gap_l + u * (f.gap_r - f.gap_l);
                if gap > best_gap {
                    best_gap = gap;
                    best_s1 = f.s1_l + u * (f.s1_r - f.s1_l);
                }
            }
        }
        if !best_gap.is_finite() {
            for f in &forbidden[..active_end] {
                if f.hi > best_gap {
                    best_gap = f.hi;
                    best_s1 = if f.gap_l >= f.gap_r { f.s1_l } else { f.s1_r };
                }
            }
        }
        Some(SeparationWitness {
            delta,
            point1: t * tau_c + n * best_s1,
        })
    }

    fn contact_poly_vs_poly(
        p1: &WorldPoly,
        p2: &WorldPoly,
        r2: f32,
        prediction: f32,
    ) -> Option<Contact> {
        let mut best_d2 = f32::INFINITY;
        let mut best_q1 = p1.edges[0].a;
        let mut best_q2 = p2.edges[0].a;
        let mut touch_n = p1.edges[0].outward;
        for e1 in &p1.edges {
            for e2 in &p2.edges {
                let (q1, q2, d2) = segment_closest_points(e1.a, e1.b, e2.a, e2.b);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_q1 = q1;
                    best_q2 = q2;
                    touch_n = (e1.outward - e2.outward)
                        .try_normalize()
                        .unwrap_or(e1.outward);
                }
            }
        }

        if best_d2 > 1.0e-14 {
            let p2_in_p1 = p1.contains_point(p2.edges[0].a);
            let p1_in_p2 = !p2_in_p1 && p2.contains_point(p1.edges[0].a);
            if !p2_in_p1 && !p1_in_p2 {
                let d_boundary = best_d2.sqrt();
                let dist = d_boundary - r2;
                if dist > prediction {
                    return None;
                }
                let n1 = (best_q2 - best_q1) / d_boundary;
                return Some(Contact::new(best_q1, best_q2 - n1 * r2, n1, -n1, dist));
            }
        }

        let mut candidates = Vec::with_capacity(p1.edges.len() + p2.edges.len());
        for e1 in &p1.edges {
            push_unique_normal(&mut candidates, e1.outward);
        }
        for e2 in &p2.edges {
            push_unique_normal(&mut candidates, -e2.outward);
        }
        let p2_verts: Vec<Vector> = p2.edges.iter().map(|e| e.a).collect();
        let mut best: Option<(Vector, SeparationWitness)> = None;
        for n in candidates {
            if let Some(w) = directional_separation(
                p1,
                |t, dir, tau_l, tau_r, out| {
                    *out = poly_slab_traps(p2, t, dir, tau_l, tau_r);
                },
                &p2_verts,
                n,
            ) {
                if best.as_ref().is_none_or(|(_, bw)| w.delta < bw.delta) {
                    best = Some((n, w));
                }
            }
        }

        if let Some((n1, w)) = best {
            let dist = -(w.delta + r2);
            return Some(Contact::new(
                w.point1,
                w.point1 - n1 * (w.delta + r2),
                n1,
                -n1,
                dist,
            ));
        }

        // Measure-zero boundary touch without 2D interior overlap.
        let dist = -r2;
        (dist <= prediction)
            .then(|| Contact::new(best_q1, best_q1 - touch_n * r2, touch_n, -touch_n, dist))
    }

    fn contact_poly_vs_point(
        p1: &WorldPoly,
        center: Vector,
        r2: f32,
        prediction: f32,
    ) -> Option<Contact> {
        let (q1, edge_n, d0) = p1.project_point(center);
        let inside = p1.contains_point(center);
        if !inside {
            let dist = d0 - r2;
            if dist > prediction {
                return None;
            }
            let n1 = if d0 > 1.0e-7 {
                (center - q1) / d0
            } else {
                edge_n
            };
            Some(Contact::new(q1, center - n1 * r2, n1, -n1, dist))
        } else {
            let n1 = if d0 > 1.0e-7 {
                (q1 - center) / d0
            } else {
                edge_n
            };
            let dist = -d0 - r2;
            Some(Contact::new(q1, center - n1 * r2, n1, -n1, dist))
        }
    }

    fn contact_poly_vs_segment(
        p1: &WorldPoly,
        seg: [Vector; 2],
        r2: f32,
        prediction: f32,
    ) -> Option<Contact> {
        let seg_vec = seg[1] - seg[0];
        if seg_vec.length_squared() <= 1.0e-14 {
            return contact_poly_vs_point(p1, seg[0], r2, prediction);
        }
        let mut best_d2 = f32::INFINITY;
        let mut best_q1 = p1.edges[0].a;
        let mut best_q2 = seg[0];
        let mut touch_n = p1.edges[0].outward;
        for e1 in &p1.edges {
            let (q1, q2, d2) = segment_closest_points(e1.a, e1.b, seg[0], seg[1]);
            if d2 < best_d2 {
                best_d2 = d2;
                best_q1 = q1;
                best_q2 = q2;
                touch_n = e1.outward;
            }
        }
        if best_d2 > 1.0e-14 && !p1.contains_point(seg[0]) {
            let d_boundary = best_d2.sqrt();
            let dist = d_boundary - r2;
            if dist > prediction {
                return None;
            }
            let n1 = (best_q2 - best_q1) / d_boundary;
            return Some(Contact::new(best_q1, best_q2 - n1 * r2, n1, -n1, dist));
        }

        let mut candidates = Vec::with_capacity(p1.edges.len() + 2);
        for e1 in &p1.edges {
            push_unique_normal(&mut candidates, e1.outward);
        }
        let perp = Vector::new(seg_vec.y, -seg_vec.x);
        push_unique_normal(&mut candidates, perp);
        push_unique_normal(&mut candidates, -perp);

        let mut best: Option<(Vector, SeparationWitness)> = None;
        for n in candidates {
            if let Some(w) = directional_separation(
                p1,
                |t, dir, tau_l, tau_r, out| {
                    let ta = seg[0].dot(t);
                    let tb = seg[1].dot(t);
                    let (min_t, max_t) = if ta <= tb { (ta, tb) } else { (tb, ta) };
                    if min_t <= tau_l && max_t >= tau_r {
                        let dt = tb - ta;
                        let sa = seg[0].dot(dir);
                        let ds = seg[1].dot(dir) - sa;
                        let s_l = sa + ((tau_l - ta) / dt) * ds;
                        let s_r = sa + ((tau_r - ta) / dt) * ds;
                        out.push(SlabTrap {
                            lo_l: s_l,
                            hi_l: s_l,
                            lo_r: s_r,
                            hi_r: s_r,
                        });
                    }
                },
                &seg,
                n,
            ) {
                if best.as_ref().is_none_or(|(_, bw)| w.delta < bw.delta) {
                    best = Some((n, w));
                }
            }
        }
        if let Some((n1, w)) = best {
            let dist = -(w.delta + r2);
            return Some(Contact::new(
                w.point1,
                w.point1 - n1 * (w.delta + r2),
                n1,
                -n1,
                dist,
            ));
        }
        let dist = -r2;
        (dist <= prediction)
            .then(|| Contact::new(best_q1, best_q2 - touch_n * r2, touch_n, -touch_n, dist))
    }

    pub(super) fn shape_contains_point(pos: &Pose, shape: &dyn Shape, point: Vector) -> bool {
        if let Some(poly) = solid_polyline(shape).and_then(|p| WorldPoly::from_polyline(pos, p)) {
            return poly.contains_point(point);
        }
        if let Some(comp) = shape.as_compound() {
            return comp.shapes().iter().any(|(sub_pos, sub_shape)| {
                shape_contains_point(&(*pos * *sub_pos), &**sub_shape, point)
            });
        }
        shape.contains_point(pos, point)
    }

    pub(super) fn shapes_intersect(
        pos1: &Pose,
        shape1: &dyn Shape,
        pos2: &Pose,
        shape2: &dyn Shape,
    ) -> bool {
        if !has_solid_polyline(shape1) && !has_solid_polyline(shape2) {
            return query::intersection_test(pos1, shape1, pos2, shape2)
                .is_ok_and(|hit| hit.intersecting);
        }
        contact_shapes(pos1, shape1, pos2, shape2, 0.0).is_some_and(|c| c.dist <= 0.0)
    }

    pub(super) fn contact_shapes(
        pos1: &Pose,
        shape1: &dyn Shape,
        pos2: &Pose,
        shape2: &dyn Shape,
        prediction: f32,
    ) -> Option<Contact> {
        if !has_solid_polyline(shape1) && !has_solid_polyline(shape2) {
            return query::contact(pos1, shape1, pos2, shape2, prediction)
                .ok()
                .flatten();
        }
        if let Some(comp1) = shape1.as_compound() {
            let mut best = None;
            for (sub_pos, sub_shape) in comp1.shapes() {
                best = best_contact(
                    best,
                    contact_shapes(&(*pos1 * *sub_pos), &**sub_shape, pos2, shape2, prediction),
                );
            }
            return best;
        }
        if let Some(comp2) = shape2.as_compound() {
            let mut best = None;
            for (sub_pos, sub_shape) in comp2.shapes() {
                best = best_contact(
                    best,
                    contact_shapes(pos1, shape1, &(*pos2 * *sub_pos), &**sub_shape, prediction),
                );
            }
            return best;
        }
        let Some(poly1) = solid_polyline(shape1).and_then(|p| WorldPoly::from_polyline(pos1, p))
        else {
            return contact_shapes(pos2, shape2, pos1, shape1, prediction).map(flip_contact);
        };

        match shape2.as_typed_shape() {
            TypedShape::Polyline(poly2) => {
                if solid_polyline(shape2).is_some() {
                    if let Some(wp2) = WorldPoly::from_polyline(pos2, poly2) {
                        return contact_poly_vs_poly(&poly1, &wp2, 0.0, prediction);
                    }
                }
                let mut best = None;
                for seg in poly2.segments() {
                    best = best_contact(
                        best,
                        contact_poly_vs_segment(
                            &poly1,
                            [*pos2 * seg.a, *pos2 * seg.b],
                            0.0,
                            prediction,
                        ),
                    );
                }
                best
            }
            TypedShape::Cuboid(cub) => WorldPoly::from_cuboid(pos2, cub.half_extents)
                .and_then(|wp2| contact_poly_vs_poly(&poly1, &wp2, 0.0, prediction)),
            TypedShape::RoundCuboid(rc) => {
                WorldPoly::from_cuboid(pos2, rc.inner_shape.half_extents).and_then(|wp2| {
                    contact_poly_vs_poly(&poly1, &wp2, rc.border_radius, prediction)
                })
            }
            TypedShape::ConvexPolygon(cp) => WorldPoly::from_loop(pos2, cp.points())
                .and_then(|wp2| contact_poly_vs_poly(&poly1, &wp2, 0.0, prediction)),
            TypedShape::RoundConvexPolygon(rcp) => {
                WorldPoly::from_loop(pos2, rcp.inner_shape.points()).and_then(|wp2| {
                    contact_poly_vs_poly(&poly1, &wp2, rcp.border_radius, prediction)
                })
            }
            TypedShape::Triangle(tri) => {
                if let Some(wp2) = WorldPoly::from_loop(pos2, &[tri.a, tri.b, tri.c]) {
                    contact_poly_vs_poly(&poly1, &wp2, 0.0, prediction)
                } else {
                    contact_poly_vs_segment(&poly1, [*pos2 * tri.a, *pos2 * tri.b], 0.0, prediction)
                }
            }
            TypedShape::RoundTriangle(rt) => {
                let tri = &rt.inner_shape;
                if let Some(wp2) = WorldPoly::from_loop(pos2, &[tri.a, tri.b, tri.c]) {
                    contact_poly_vs_poly(&poly1, &wp2, rt.border_radius, prediction)
                } else {
                    contact_poly_vs_segment(
                        &poly1,
                        [*pos2 * tri.a, *pos2 * tri.b],
                        rt.border_radius,
                        prediction,
                    )
                }
            }
            TypedShape::Ball(ball) => {
                contact_poly_vs_point(&poly1, pos2.translation, ball.radius, prediction)
            }
            TypedShape::Segment(seg) => {
                contact_poly_vs_segment(&poly1, [*pos2 * seg.a, *pos2 * seg.b], 0.0, prediction)
            }
            TypedShape::Capsule(cap) => contact_poly_vs_segment(
                &poly1,
                [*pos2 * cap.segment.a, *pos2 * cap.segment.b],
                cap.radius,
                prediction,
            ),
            TypedShape::TriMesh(tm) => {
                let mut best = None;
                for i in 0..tm.num_triangles() {
                    let tri = tm.triangle(i as u32);
                    let c = if let Some(wp2) = WorldPoly::from_loop(pos2, &[tri.a, tri.b, tri.c]) {
                        contact_poly_vs_poly(&poly1, &wp2, 0.0, prediction)
                    } else {
                        contact_poly_vs_segment(
                            &poly1,
                            [*pos2 * tri.a, *pos2 * tri.b],
                            0.0,
                            prediction,
                        )
                    };
                    best = best_contact(best, c);
                }
                best
            }
            TypedShape::HalfSpace(hs) => {
                let n_hs = pos2.rotation * hs.normal;
                let mut best_d = f32::INFINITY;
                let mut best_p1 = poly1.edges[0].a;
                for e in &poly1.edges {
                    let d = (e.a - pos2.translation).dot(n_hs);
                    if d < best_d {
                        best_d = d;
                        best_p1 = e.a;
                    }
                }
                (best_d <= prediction)
                    .then(|| Contact::new(best_p1, best_p1 - n_hs * best_d, -n_hs, n_hs, best_d))
            }
            _ => query::contact(pos1, shape1, pos2, shape2, prediction)
                .ok()
                .flatten(),
        }
    }
}
