//! Collision layers: which colliders interact with which.

use std::ops::{BitAnd, BitOr, Not};

use bevy::prelude::*;

/// A set of up to 32 collision layers, one per bit.
#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[reflect(Debug, PartialEq, Hash, Default)]
pub struct LayerMask(pub u32);

impl LayerMask {
    /// A mask with no layers.
    pub const NONE: Self = Self(0);
    /// A mask with every layer.
    pub const ALL: Self = Self(!0);
    /// The first layer, which colliders without [`CollisionLayers`] belong to.
    pub const DEFAULT: Self = Self(1);

    /// Whether the masks share a layer.
    pub const fn intersects(self, other: Self) -> bool {
        self.0 & other.0 != 0
    }

    /// Whether every layer of `other` is in `self`.
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }
}

impl From<u32> for LayerMask {
    fn from(bits: u32) -> Self {
        Self(bits)
    }
}

impl<L: PhysicsLayer> From<L> for LayerMask {
    fn from(layer: L) -> Self {
        Self(layer.to_bits())
    }
}

impl<L: PhysicsLayer, const N: usize> From<[L; N]> for LayerMask {
    fn from(layers: [L; N]) -> Self {
        Self(layers.iter().fold(0, |bits, layer| bits | layer.to_bits()))
    }
}

impl BitOr for LayerMask {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitAnd for LayerMask {
    type Output = Self;
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

impl Not for LayerMask {
    type Output = Self;
    fn not(self) -> Self {
        Self(!self.0)
    }
}

/// An application's collision layers, usually a field-less enum:
///
/// ```
/// use bevy_physx5::prelude::*;
///
/// #[derive(Clone, Copy)]
/// enum Layer {
///     Ground,
///     Player,
///     Enemy,
/// }
///
/// impl PhysicsLayer for Layer {
///     fn to_bits(&self) -> u32 {
///         1 << (*self as u32 + 1) // bit 0 is LayerMask::DEFAULT
///     }
/// }
///
/// let player = CollisionLayers::new(Layer::Player, [Layer::Ground, Layer::Enemy]);
/// let enemy = CollisionLayers::new(Layer::Enemy, [Layer::Ground, Layer::Player]);
/// assert!(player.interacts_with(&enemy));
/// ```
pub trait PhysicsLayer {
    /// The bits of the layers this value stands for.
    fn to_bits(&self) -> u32;
}

/// The layers a collider belongs to and the layers it interacts with. Two colliders
/// collide, report events and trigger sensors only if each one's `memberships`
/// intersect the other's `filters`; scene queries match against `memberships`.
///
/// Without this component a collider belongs to [`LayerMask::DEFAULT`] and interacts
/// with every layer. Changing it takes effect in the next step without rebuilding the
/// shape, and touching pairs that are no longer allowed separate.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[component(on_discard = crate::sync::mark_filter)]
#[reflect(Component, Debug, PartialEq, Hash, Default)]
pub struct CollisionLayers {
    /// Layers this collider belongs to.
    pub memberships: LayerMask,
    /// Layers this collider accepts for simulation.
    pub filters: LayerMask,
}

impl Default for CollisionLayers {
    fn default() -> Self {
        Self {
            memberships: LayerMask::DEFAULT,
            filters: LayerMask::ALL,
        }
    }
}

impl CollisionLayers {
    /// Interacts with nothing.
    pub const NONE: Self = Self {
        memberships: LayerMask::NONE,
        filters: LayerMask::NONE,
    };

    /// Sets the collider's layers and the layers it accepts for simulation.
    pub fn new(memberships: impl Into<LayerMask>, filters: impl Into<LayerMask>) -> Self {
        Self {
            memberships: memberships.into(),
            filters: filters.into(),
        }
    }

    /// Whether colliders with these layers interact.
    pub fn interacts_with(&self, other: &Self) -> bool {
        self.memberships.intersects(other.filters) && other.memberships.intersects(self.filters)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Copy)]
    enum Layer {
        A,
        B,
    }

    impl PhysicsLayer for Layer {
        fn to_bits(&self) -> u32 {
            1 << (*self as u32 + 1)
        }
    }

    #[test]
    fn layers_interact_symmetrically() {
        let a = CollisionLayers::new(Layer::A, Layer::B);
        let b = CollisionLayers::new(Layer::B, LayerMask::ALL);
        let c = CollisionLayers::new(Layer::B, Layer::B);
        assert!(a.interacts_with(&b) && b.interacts_with(&a));
        assert!(!a.interacts_with(&c) && !c.interacts_with(&a));
        assert!(!a.interacts_with(&CollisionLayers::default()));
        assert!(CollisionLayers::default().interacts_with(&b));
        assert_eq!(LayerMask::from([Layer::A, Layer::B]), LayerMask(0b110));
        assert!(LayerMask(0b110).contains(Layer::A.into()));
    }
}
