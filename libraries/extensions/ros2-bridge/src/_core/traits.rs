use std::convert::TryInto;

use super::string::U16String;
use array_init::array_init;

// I was going to use `std::default::Default`, however generic arrays do not implement `std::default::Default`.
pub trait InternalDefault {
    fn _default() -> Self;
}

impl<T> InternalDefault for Vec<T> {
    fn _default() -> Self {
        Self::new()
    }
}

impl<T, const N: usize> InternalDefault for [T; N]
where
    T: InternalDefault + std::fmt::Debug,
{
    fn _default() -> Self {
        array_init(|_| InternalDefault::_default())
    }
}

macro_rules! impl_trait {
    ($type: ty) => {
        impl InternalDefault for $type {
            fn _default() -> Self {
                Self::default()
            }
        }
    };
}

impl_trait!(i8);
impl_trait!(i16);
impl_trait!(i32);
impl_trait!(i64);
impl_trait!(u8);
impl_trait!(u16);
impl_trait!(u32);
impl_trait!(u64);
impl_trait!(f32);
impl_trait!(f64);
impl_trait!(bool);
impl_trait!(String);
impl_trait!(U16String);

/// Converts a view of C-owned rosidl data into an owned Rust value.
pub trait FFIToRust {
    type Target;

    /// Copies the data `self` views into a Rust value.
    ///
    /// # Safety
    ///
    /// The memory `self` points to must be valid for the implementation's
    /// documented contract: in general, every non-empty buffer must be
    /// non-null, aligned, and hold its stated number of initialized elements,
    /// readable for the duration of the call.
    unsafe fn to_rust(&self) -> Self::Target;
}

impl<T, const N: usize> FFIToRust for [T; N]
where
    T: FFIToRust,
    T::Target: std::fmt::Debug,
{
    type Target = [T::Target; N];

    /// # Safety
    ///
    /// Every element must satisfy the safety contract of `T::to_rust`.
    unsafe fn to_rust(&self) -> <Self as FFIToRust>::Target {
        self.iter()
            // SAFETY: the caller upholds `T::to_rust`'s contract for every
            // element (see this method's `# Safety`).
            .map(|v| unsafe { v.to_rust() })
            .collect::<Vec<_>>()
            .try_into()
            .unwrap()
    }
}

/// Builds rosidl-layout data from a Rust value.
pub trait FFIFromRust {
    type From;

    /// Converts `from` into the FFI representation.
    ///
    /// # Safety
    ///
    /// The caller must uphold the implementation's documented precondition.
    /// The owned implementations (`OwnedFFIString`, `OwnedFFIWString`, and
    /// `OwnedFFISeq` of those) have none. An implementation may instead
    /// return a value that borrows `from` without a lifetime tying them
    /// together (`RefFFISeq`); then `from` must outlive every use of the
    /// result and must not be mutated or moved from in the meantime.
    unsafe fn from_rust(from: &Self::From) -> Self;
}

impl<T, const N: usize> FFIFromRust for [T; N]
where
    T: FFIFromRust + std::fmt::Debug,
{
    type From = [T::From; N];

    /// # Safety
    ///
    /// Every element must satisfy the safety contract of `T::from_rust`.
    unsafe fn from_rust(from: &Self::From) -> Self {
        from.iter()
            // SAFETY: the caller upholds `T::from_rust`'s contract for every
            // element (see this method's `# Safety`).
            .map(|v| unsafe { FFIFromRust::from_rust(v) })
            .collect::<Vec<_>>()
            .try_into()
            .unwrap()
    }
}
