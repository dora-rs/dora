use std::{marker::PhantomData, mem::ManuallyDrop, ops::Deref};

use super::traits::{FFIFromRust, FFIToRust};

/// A view of a rosidl sequence (`data`/`size`/`capacity`) owned by C.
///
/// The fields are private and there is no constructor, so a value of this
/// type only exists where unsafe code reinterpreted memory produced by the C
/// typesupport layer as an `FFISeq<T>`. That code must guarantee the type's
/// invariant for as long as the value is used: either `size == 0`, or `data`
/// is non-null, aligned, and points to `size` initialized values of `T` that
/// are valid for reads and not mutated while borrowed.
#[repr(C)]
#[derive(Debug)]
pub struct FFISeq<T> {
    data: *mut T,
    size: usize,
    capacity: usize,
}

impl<T> FFISeq<T> {
    /// Extracts a slice.
    pub fn as_slice(&self) -> &[T] {
        self
    }

    /// Returns the length of the sequence.
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the sequence has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl<T> FFIToRust for FFISeq<T>
where
    T: FFIToRust,
{
    type Target = Vec<T::Target>;

    /// # Safety
    ///
    /// Every element must satisfy the safety contract of `T::to_rust`.
    unsafe fn to_rust(&self) -> Self::Target {
        // SAFETY: the caller guarantees each element meets `T::to_rust`'s
        // contract (see this method's `# Safety`).
        self.iter().map(|v| unsafe { v.to_rust() }).collect()
    }
}

macro_rules! impl_traits_to_primitive {
    ($type: ty) => {
        impl FFIToRust for FFISeq<$type> {
            type Target = Vec<$type>;

            unsafe fn to_rust(&self) -> Self::Target {
                self.iter().cloned().collect()
            }
        }
    };
}

impl_traits_to_primitive!(i8);
impl_traits_to_primitive!(i16);
impl_traits_to_primitive!(i32);
impl_traits_to_primitive!(i64);
impl_traits_to_primitive!(u8);
impl_traits_to_primitive!(u16);
impl_traits_to_primitive!(u32);
impl_traits_to_primitive!(u64);
impl_traits_to_primitive!(f32);
impl_traits_to_primitive!(f64);
impl_traits_to_primitive!(bool);

impl<T> Deref for FFISeq<T> {
    type Target = [T];

    fn deref(&self) -> &[T] {
        if self.size == 0 {
            return &[];
        }
        // SAFETY: `size != 0`, so by the type invariant (see `FFISeq`'s docs)
        // `data` is non-null, aligned, and points to `size` initialized `T`s
        // that stay valid and unmutated while `self` is borrowed.
        unsafe { std::slice::from_raw_parts(self.data, self.len()) }
    }
}

impl<T> AsRef<[T]> for FFISeq<T> {
    fn as_ref(&self) -> &[T] {
        self
    }
}

/// A rosidl sequence that owns a Rust-allocated buffer.
///
/// Invariant: either `data` is null and `size == capacity == 0`, or `data`,
/// `size` and `capacity` are the pointer, length and capacity of a leaked
/// `Vec<T>` (with `size == capacity`) that this value owns. The fields are
/// private and `from_rust` is the only constructor, so the invariant holds as
/// long as C code handed this struct does not change or free its buffer.
#[repr(C)]
#[derive(Debug)]
pub struct OwnedFFISeq<T> {
    data: *mut T,
    size: usize,
    capacity: usize,
}

impl<T> OwnedFFISeq<T> {
    /// Extracts a slice.
    pub fn as_slice(&self) -> &[T] {
        // `from_rust` stores a null `data` pointer for an empty sequence, and
        // `slice::from_raw_parts` is UB with a null pointer even for length 0.
        // Guard the empty case, mirroring `FFISeq::deref`.
        if self.size == 0 {
            return &[];
        }
        // SAFETY: `size != 0`, so by the type invariant `data` is the pointer
        // of a live `Vec<T>` that `self` owns, holding `size` initialized
        // elements; it cannot be freed or mutated while `self` is borrowed.
        unsafe { std::slice::from_raw_parts(self.data, self.len()) }
    }

    /// Returns the length of the sequence.
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the sequence has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl<T> FFIFromRust for OwnedFFISeq<T>
where
    T: FFIFromRust,
{
    type From = Vec<T::From>;

    /// # Safety
    ///
    /// Converts each element with `T::from_rust`, so the caller must uphold
    /// that function's contract for every element of `vec`. This
    /// function adds no precondition of its own.
    unsafe fn from_rust(vec: &Self::From) -> Self {
        if vec.is_empty() {
            Self {
                data: std::ptr::null_mut(),
                size: 0,
                capacity: 0,
            }
        } else {
            let mut new_vec = vec
                .iter()
                // SAFETY: the caller upholds `T::from_rust`'s contract for
                // every element (see this method's `# Safety`).
                .map(|v| unsafe { FFIFromRust::from_rust(v) })
                .collect::<Vec<_>>();
            new_vec.shrink_to_fit();
            assert_eq!(new_vec.len(), new_vec.capacity());
            let mut new_vec = ManuallyDrop::new(new_vec);
            Self {
                data: new_vec.as_mut_ptr(),
                size: new_vec.len(),
                capacity: new_vec.len(),
            }
        }
    }
}

impl<T> Drop for OwnedFFISeq<T> {
    fn drop(&mut self) {
        // `from_rust` stores a null `data` pointer for an empty sequence (as
        // rosidl requires). `Vec::from_raw_parts(null, 0, 0)` is undefined
        // behavior — it feeds the null pointer to `Unique::new_unchecked`,
        // which aborts under debug assertions — so skip reconstruction when
        // there is nothing to free. Mirrors the `as_slice` empty-case guard.
        if self.data.is_null() {
            return;
        }
        // SAFETY: `data` is non-null, so by the type invariant `data`, `size`
        // and `capacity` are exactly the parts of the `Vec<T>` that
        // `from_rust` leaked, owned by `self` and not freed before.
        unsafe { Vec::from_raw_parts(self.data, self.size, self.capacity) };
    }
}

/// A rosidl sequence that borrows the buffer of a Rust slice.
///
/// The lifetime `'a` ties the sequence to the slice it was built from, so the
/// borrow checker rejects dropping or mutating the source while the sequence
/// (and therefore [`RefFFISeq::as_slice`]) is still usable:
///
/// ```compile_fail,E0505
/// use dora_ros2_bridge::_core::RefFFISeq;
///
/// let data = vec![1_i32, 2, 3];
/// let seq = RefFFISeq::new(&data);
/// drop(data); // error[E0505]: cannot move out of `data` because it is borrowed
/// assert_eq!(seq.as_slice(), &[1, 2, 3]);
/// ```
///
/// Invariant: either `data` is null and `size == capacity == 0`, or `data`
/// points to `size` initialized values of `T` that stay valid and unmutated
/// for `'a`.
#[repr(C)]
#[derive(Debug)]
pub struct RefFFISeq<'a, T> {
    data: *mut T,
    size: usize,
    capacity: usize,
    _borrow: PhantomData<&'a [T]>,
}

impl<'a, T> RefFFISeq<'a, T> {
    /// Borrows `slice` as a rosidl sequence. An empty slice gives a null
    /// `data` pointer, as rosidl expects.
    pub fn new(slice: &'a [T]) -> Self {
        if slice.is_empty() {
            Self {
                data: std::ptr::null_mut(),
                size: 0,
                capacity: 0,
                _borrow: PhantomData,
            }
        } else {
            Self {
                // `*mut` only to match the rosidl layout; nothing writes
                // through it from Rust.
                data: slice.as_ptr().cast_mut(),
                size: slice.len(),
                capacity: slice.len(),
                _borrow: PhantomData,
            }
        }
    }

    /// Extracts a slice.
    pub fn as_slice(&self) -> &'a [T] {
        // `new` stores a null `data` pointer for an empty sequence, and
        // `slice::from_raw_parts` is UB with a null pointer even for length 0.
        // Guard the empty case, mirroring `FFISeq::deref`.
        if self.size == 0 {
            return &[];
        }
        // SAFETY: `size != 0`, so by the type invariant `data` points to
        // `size` initialized `T`s borrowed (shared) for `'a`.
        unsafe { std::slice::from_raw_parts(self.data, self.len()) }
    }

    /// Returns the length of the sequence.
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the sequence has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl<'a, T> FFIFromRust for RefFFISeq<'a, T> {
    type From = Vec<T>;

    /// Prefer the safe [`RefFFISeq::new`], which ties `'a` to the borrow.
    ///
    /// # Safety
    ///
    /// The trait signature cannot link `'a` to the borrow of `vec`, so `'a`
    /// is unbounded here. The caller must make sure `vec` outlives every use
    /// of the result and is not mutated or moved from while the result is in
    /// use.
    unsafe fn from_rust(vec: &Self::From) -> Self {
        // SAFETY: the pointer comes from a live `&[T]`, so dereferencing it
        // is valid now. The reborrow gets the unbounded lifetime `'a`; the
        // caller guarantees `vec` stays alive and unmutated for as long as
        // the result is used (see `# Safety`).
        Self::new(unsafe { &*std::ptr::from_ref::<[T]>(vec.as_slice()) })
    }
}

#[cfg(test)]
mod tests {
    use super::super::string::OwnedFFIString;
    use super::*;

    // `from_rust` deliberately stores a null `data` pointer for an empty
    // sequence (see the `vec.is_empty()` branches). `slice::from_raw_parts`
    // is undefined behavior when given a null pointer even for a zero
    // length, so `as_slice` must special-case the empty sequence — exactly
    // as `FFISeq::deref` already does. These tests exercise the empty and
    // non-empty paths of that guard.
    //
    // `RefFFISeq` is used because it borrows (no `Drop`) and `new` is
    // unconstrained in `T`, so the empty case can be built safely.
    //
    // The use-after-free that `RefFFISeq` once allowed (drop the source
    // `Vec`, then call the safe `as_slice`) is now a compile error; the
    // `compile_fail` doctest on `RefFFISeq` is the regression test for it.

    #[test]
    fn ref_seq_as_slice_empty_is_safe() {
        let empty: Vec<i32> = Vec::new();
        let seq = RefFFISeq::new(&empty);
        assert!(seq.is_empty());
        assert_eq!(seq.as_slice(), &[] as &[i32]);
    }

    #[test]
    fn ref_seq_as_slice_non_empty_roundtrips() {
        let data = vec![1_i32, 2, 3];
        let seq = RefFFISeq::new(&data);
        assert_eq!(seq.as_slice(), data.as_slice());
    }

    #[test]
    fn ref_seq_from_rust_matches_new() {
        let data = vec![1_i32, 2, 3];
        // SAFETY: `data` outlives `seq` and is not mutated while it is used.
        let seq: RefFFISeq<'_, i32> = unsafe { FFIFromRust::from_rust(&data) };
        assert_eq!(seq.as_slice(), data.as_slice());
        let empty: Vec<i32> = Vec::new();
        // SAFETY: as above, for `empty`.
        let seq: RefFFISeq<'_, i32> = unsafe { FFIFromRust::from_rust(&empty) };
        assert!(seq.as_slice().is_empty());
    }

    #[test]
    fn owned_seq_as_slice_empty_is_safe() {
        // Build the empty representation `from_rust` produces (null data,
        // size 0) directly, since `OwnedFFISeq::from_rust` requires
        // `T: FFIFromRust`. Letting it drop at end of scope also exercises the
        // `Drop` guard (`Vec::from_raw_parts` must not run on the null
        // pointer), so no `mem::forget` is needed.
        let seq: OwnedFFISeq<i32> = OwnedFFISeq {
            data: std::ptr::null_mut(),
            size: 0,
            capacity: 0,
        };
        assert!(seq.is_empty());
        assert_eq!(seq.as_slice(), &[] as &[i32]);
    }

    // The `OwnedFFISeq` tests above build the null/empty representation by hand,
    // because `OwnedFFISeq::from_rust` requires `T: FFIFromRust`. `OwnedFFIString`
    // satisfies that bound, so this drives the *real* constructor and would catch a
    // `from_rust` that stopped storing null for the empty case. Run under
    // `cargo +nightly miri test` to exercise the pointer-validity checks.
    #[test]
    fn owned_seq_from_rust_empty_slice_and_drop_without_ub() {
        let empty: Vec<String> = Vec::new();
        // SAFETY: `empty` is a valid `Vec<String>` (the `From` type of
        // `OwnedFFIString`); the produced sequence borrows nothing from it.
        let seq: OwnedFFISeq<OwnedFFIString> = unsafe { FFIFromRust::from_rust(&empty) };
        assert!(seq.is_empty());
        assert_eq!(seq.len(), 0);
        // `as_slice` on the empty (null-backed) sequence must not deref null.
        assert!(seq.as_slice().is_empty());
        // Dropping here must not hit `Vec::from_raw_parts(null, 0, 0)`.
        drop(seq);
    }

    #[test]
    fn owned_seq_empty_drop_is_safe() {
        // `from_rust` stores a null `data` pointer for an empty sequence.
        // `Drop` must not feed it to `Vec::from_raw_parts`, which reaches
        // `Unique::new_unchecked(null)` and aborts under debug assertions.
        // Building the empty representation and dropping it exercises the
        // guard directly (this is the more reachable case: `OwnedFFISeq` is
        // what msg-gen emits for every non-primitive sequence field).
        let seq: OwnedFFISeq<i32> = OwnedFFISeq {
            data: std::ptr::null_mut(),
            size: 0,
            capacity: 0,
        };
        drop(seq);
    }

    #[test]
    fn owned_seq_non_empty_drop_frees() {
        // The guard only skips the null/empty case: a non-null sequence must
        // still be reconstructed and freed. Build one from a leaked `Vec`
        // (matching what `from_rust` stores) and let it drop; miri/ASan would
        // flag a leak or double-free if the guard were too broad.
        let mut v = ManuallyDrop::new(vec![1_i32, 2, 3]);
        let seq: OwnedFFISeq<i32> = OwnedFFISeq {
            data: v.as_mut_ptr(),
            size: v.len(),
            capacity: v.capacity(),
        };
        drop(seq);
    }
}
