use std::{
    ffi::CString,
    ops::{Deref, DerefMut},
    os::raw::c_char,
};

use widestring::U16CString;

use super::traits::{FFIFromRust, FFIToRust};

#[derive(
    Debug,
    Default,
    Clone,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    serde::Serialize,
    serde::Deserialize,
)]
#[serde(from = "Vec<u16>", into = "Vec<u16>")]
#[repr(transparent)]
pub struct U16String(widestring::U16String);

impl U16String {
    pub fn new() -> Self {
        Self(widestring::U16String::new())
    }

    #[allow(clippy::should_implement_trait)]
    pub fn from_str(arg: &str) -> U16String {
        Self(widestring::U16String::from_str(arg))
    }
}

impl Deref for U16String {
    type Target = widestring::U16String;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl DerefMut for U16String {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl AsRef<widestring::U16Str> for U16String {
    fn as_ref(&self) -> &widestring::U16Str {
        self.0.as_ref()
    }
}

impl From<U16String> for Vec<u16> {
    fn from(value: U16String) -> Self {
        value.0.into_vec()
    }
}

impl From<Vec<u16>> for U16String {
    fn from(value: Vec<u16>) -> Self {
        Self(value.into())
    }
}

/// A view of a rosidl `string` (8-bit characters) owned by C.
///
/// The fields are private and there is no constructor, so a value of this
/// type only exists where unsafe code reinterpreted memory produced by the C
/// typesupport layer as an `FFIString`. See [`FFIString::to_str`] for the
/// contract that memory must satisfy.
#[repr(C)]
#[derive(Debug)]
pub struct FFIString {
    data: *mut c_char,
    size: usize,
    capacity: usize,
}

impl FFIString {
    /// Returns the length of the string (excluding the null byte)
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the string has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Borrows the characters as a `&str`, failing if they are not UTF-8.
    ///
    /// # Safety
    ///
    /// Unless `len()` is 0, `data` must be non-null and point to at least
    /// `len()` initialized bytes that are valid for reads and are not mutated
    /// or freed while the returned `&str` is in use.
    pub unsafe fn to_str(&self) -> Result<&str, std::str::Utf8Error> {
        if self.is_empty() {
            Ok("")
        } else {
            // Use `size` to bound the read instead of `CStr::from_ptr` which
            // scans for null and can read past the buffer.
            // SAFETY: `size != 0`, so the caller guarantees `data` points to
            // `size` readable, initialized bytes that outlive the borrow of
            // `self` (see `# Safety`); `u8` has no alignment requirement.
            let bytes = unsafe { std::slice::from_raw_parts(self.data as *const u8, self.size) };
            std::str::from_utf8(bytes)
        }
    }
}

impl FFIToRust for FFIString {
    type Target = String;

    /// # Safety
    ///
    /// Same contract as [`FFIString::to_str`].
    unsafe fn to_rust(&self) -> Self::Target {
        // `to_str` already bounds the read by `size` and returns the borrowed
        // `&str` for valid UTF-8 (and `""` when empty). A ROS2 `string` field
        // is nominally UTF-8, but the bytes come off the wire / out of the C
        // typesupport layer, so a buggy or hostile peer can deliver arbitrary
        // bytes. `to_str` was deliberately made fallible precisely to handle
        // that; discarding its `Err` with `expect` re-introduced a whole-process
        // abort on a single malformed field. Fall back to lossy decoding
        // instead, so an invalid field degrades to replacement characters —
        // matching the sibling `FFIWString::to_rust`, which likewise never
        // panics.
        // SAFETY: this method has the same contract as `to_str`, which the
        // caller upholds.
        match unsafe { self.to_str() } {
            Ok(s) => s.to_string(),
            Err(_) => {
                // SAFETY: `to_str` only returns `Err` when `size != 0`, so by
                // the caller's contract `data` points to `size` readable,
                // initialized bytes.
                let bytes =
                    unsafe { std::slice::from_raw_parts(self.data as *const u8, self.size) };
                String::from_utf8_lossy(bytes).into_owned()
            }
        }
    }
}

/// A NUL-terminated rosidl `string` that owns a Rust-allocated buffer.
///
/// Invariant: `data` is the pointer of a leaked `Box<[u8]>` of exactly
/// `capacity` bytes (`size` characters plus the NUL terminator) that this
/// value owns. `Drop` frees it with that stored `capacity`, never by scanning
/// for the terminator, so the deallocation layout stays correct even if C
/// writes an interior NUL. C code handed this struct must not change `data`
/// or `capacity` or free the buffer (e.g. with `rosidl_runtime_c__String__fini`,
/// which would use a different allocator).
#[repr(C)]
#[derive(Debug)]
pub struct OwnedFFIString {
    data: *mut c_char,
    size: usize,
    capacity: usize,
}

impl OwnedFFIString {
    /// Returns the length of the string (excluding the null byte)
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the string has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl FFIFromRust for OwnedFFIString {
    type From = String;

    /// Copies `string` into a new NUL-terminated buffer.
    ///
    /// # Safety
    ///
    /// None: this function performs no unsafe operation; it is `unsafe` only
    /// because the [`FFIFromRust`] trait method is.
    ///
    /// # Panics
    ///
    /// Panics if `string` contains an interior NUL byte.
    unsafe fn from_rust(string: &Self::From) -> Self {
        let cstring = CString::new(string.clone()).expect("CString::new failed");
        let bytes = cstring.into_bytes_with_nul().into_boxed_slice();
        let capacity = bytes.len();
        Self {
            data: Box::into_raw(bytes).cast::<c_char>(),
            size: capacity - 1,
            capacity,
        }
    }
}

impl Drop for OwnedFFIString {
    fn drop(&mut self) {
        let buffer = std::ptr::slice_from_raw_parts_mut(self.data.cast::<u8>(), self.capacity);
        // SAFETY: by the type invariant, `data` and `capacity` are exactly the
        // pointer and length of the `Box<[u8]>` leaked in `from_rust`, owned
        // by `self` and not freed before. Rebuilding it from the stored
        // length gives the same layout it was allocated with.
        drop(unsafe { Box::from_raw(buffer) });
    }
}

/// A view of a rosidl `wstring` (16-bit characters) owned by C.
///
/// The fields are private and there is no constructor, so a value of this
/// type only exists where unsafe code reinterpreted memory produced by the C
/// typesupport layer as an `FFIWString`. See the `# Safety` section of its
/// [`FFIToRust::to_rust`] impl for the contract that memory must satisfy.
#[repr(C)]
#[derive(Debug)]
pub struct FFIWString {
    data: *mut u16,
    size: usize,
    capacity: usize,
}

impl FFIWString {
    /// Returns the length of the string (excluding the null byte)
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the sequence has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl FFIToRust for FFIWString {
    type Target = U16String;

    /// # Safety
    ///
    /// Unless `len()` is 0, `data` must be non-null, aligned for `u16`, and
    /// point to at least `len()` initialized `u16`s that are valid for reads
    /// for the duration of the call.
    unsafe fn to_rust(&self) -> Self::Target {
        if self.is_empty() {
            Self::Target::new()
        } else {
            // Use `size` to bound the read instead of `U16CStr::from_ptr_str`,
            // which scans for a NUL terminator. Scanning would truncate
            // wstrings that contain an embedded U+0000 and could read past the
            // buffer if it is not NUL-terminated. This mirrors the hardened
            // 8-bit `FFIString::to_str` path.
            // SAFETY: `size != 0`, so the caller guarantees `data` is
            // non-null, aligned, and points to `size` readable, initialized
            // `u16`s (see `# Safety`).
            let slice = unsafe { std::slice::from_raw_parts(self.data, self.size) };
            U16String(widestring::U16String::from_vec(slice))
        }
    }
}

/// A NUL-terminated rosidl `wstring` that owns a Rust-allocated buffer.
///
/// Invariant: `data` is the pointer of a leaked `Box<[u16]>` of exactly
/// `capacity` elements (`size` characters plus the NUL terminator) that this
/// value owns. As for [`OwnedFFIString`], `Drop` frees it with the stored
/// `capacity`, and C code must not change `data` or `capacity` or free the
/// buffer itself.
#[repr(C)]
#[derive(Debug)]
pub struct OwnedFFIWString {
    data: *mut u16,
    size: usize,
    capacity: usize,
}

impl OwnedFFIWString {
    /// Returns the length of the string (excluding the null byte)
    pub const fn len(&self) -> usize {
        self.size
    }

    /// Returns `true` if the sequence has a length of 0.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl FFIFromRust for OwnedFFIWString {
    type From = U16String;

    /// Copies `string` into a new NUL-terminated buffer.
    ///
    /// # Safety
    ///
    /// None: this function performs no unsafe operation; it is `unsafe` only
    /// because the [`FFIFromRust`] trait method is.
    ///
    /// # Panics
    ///
    /// Panics if `string` contains an interior NUL.
    unsafe fn from_rust(string: &Self::From) -> Self {
        let cstring = U16CString::from_ustr(string).expect("U16CString::new failed");
        let chars = cstring.into_vec_with_nul().into_boxed_slice();
        let capacity = chars.len();
        Self {
            data: Box::into_raw(chars).cast::<u16>(),
            size: capacity - 1,
            capacity,
        }
    }
}

impl Drop for OwnedFFIWString {
    fn drop(&mut self) {
        let buffer = std::ptr::slice_from_raw_parts_mut(self.data, self.capacity);
        // SAFETY: by the type invariant, `data` and `capacity` are exactly the
        // pointer and length of the `Box<[u16]>` leaked in `from_rust`, owned
        // by `self` and not freed before. Rebuilding it from the stored
        // length gives the same layout it was allocated with.
        drop(unsafe { Box::from_raw(buffer) });
    }
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn owned_ffi_string_new() {
        let string = "abcde".into();
        // SAFETY: `OwnedFFIString::from_rust` has no precondition.
        let cstring = unsafe { OwnedFFIString::from_rust(&string) };
        let native_string = FFIString {
            data: cstring.data,
            size: cstring.size,
            capacity: cstring.capacity,
        };

        // SAFETY: `native_string` views `cstring`'s live buffer of `size`
        // initialized bytes.
        assert_eq!(string, unsafe { native_string.to_rust() });
    }

    #[test]
    fn owned_ffi_wstring_new() {
        let wstring = U16String::from_str("あいうえお");
        // SAFETY: `OwnedFFIWString::from_rust` has no precondition.
        let cwstring = unsafe { OwnedFFIWString::from_rust(&wstring) };
        let native_wstring = FFIWString {
            data: cwstring.data,
            size: cwstring.size,
            capacity: cwstring.capacity,
        };

        // SAFETY: `native_wstring` views `cwstring`'s live buffer of `size`
        // initialized `u16`s.
        assert_eq!(wstring, unsafe { native_wstring.to_rust() });
    }

    // `Drop` must free the buffer with the length it was allocated with, not
    // one re-derived by scanning for NUL. C may legitimately write a shorter
    // string (or an interior NUL) into the buffer; with a NUL scan the
    // deallocation layout would then mismatch the allocation, which Miri
    // reports as UB (`cargo +nightly miri test -p dora-ros2-bridge _core`).
    #[test]
    fn owned_ffi_string_drop_after_interior_nul() {
        // SAFETY: `OwnedFFIString::from_rust` has no precondition.
        let cstring = unsafe { OwnedFFIString::from_rust(&"abcde".to_string()) };
        // SAFETY: index 1 is inside the `capacity`-byte buffer `cstring` owns.
        unsafe { *cstring.data.add(1) = 0 };
        drop(cstring);
    }

    #[test]
    fn owned_ffi_wstring_drop_after_interior_nul() {
        let wstring = U16String::from_str("abcde");
        // SAFETY: `OwnedFFIWString::from_rust` has no precondition.
        let cwstring = unsafe { OwnedFFIWString::from_rust(&wstring) };
        // SAFETY: index 1 is inside the `capacity`-element buffer `cwstring`
        // owns.
        unsafe { *cwstring.data.add(1) = 0 };
        drop(cwstring);
    }

    #[test]
    fn ffi_wstring_preserves_embedded_nul() {
        // A `wstring` payload may legitimately contain an embedded U+0000.
        // `to_rust` must bound the read by `size`, not scan for a NUL
        // terminator, so the bytes after the embedded NUL are preserved.
        // (We construct the `FFIWString` by hand because `OwnedFFIWString`
        // round-trips through a NUL-terminated `U16CString`, which cannot hold
        // an interior NUL.)
        let mut data: Vec<u16> = vec![b'a'.into(), 0, b'b'.into()];
        let native_wstring = FFIWString {
            data: data.as_mut_ptr(),
            size: data.len(),
            capacity: data.len(),
        };

        // SAFETY: `native_wstring` views `data`, which is alive and holds
        // `size` initialized `u16`s.
        let result = unsafe { native_wstring.to_rust() };

        assert_eq!(result, U16String::from(vec![b'a'.into(), 0, b'b'.into()]));
        // Keep `data` alive until after the read above; `FFIWString` borrows it.
        drop(data);
    }

    #[test]
    fn ffi_string_to_rust_is_lossy_on_invalid_utf8() {
        // A `string` field is nominally UTF-8, but the bytes come off the wire
        // / out of the C typesupport layer, so `to_rust` must degrade on
        // invalid UTF-8 rather than abort the whole process. We construct the
        // `FFIString` by hand to inject non-UTF-8 bytes (a Rust `String` could
        // not hold them).
        let mut data: Vec<u8> = vec![b'a', 0xFF, 0xFE, b'b'];
        let native_string = FFIString {
            data: data.as_mut_ptr() as *mut c_char,
            size: data.len(),
            capacity: data.len(),
        };

        // Must not panic; the invalid bytes become replacement chars while the
        // surrounding valid ASCII survives.
        // SAFETY: `native_string` views `data`, which is alive and holds
        // `size` initialized bytes.
        let result = unsafe { native_string.to_rust() };
        assert!(result.starts_with('a'), "unexpected result: {result:?}");
        assert!(result.ends_with('b'), "unexpected result: {result:?}");
        assert!(
            result.contains('\u{FFFD}'),
            "expected a replacement char: {result:?}"
        );

        // Keep `data` alive until after the read above; `FFIString` borrows it.
        drop(data);
    }

    #[test]
    fn ffi_string_to_rust_empty() {
        let native_string = FFIString {
            data: std::ptr::null_mut(),
            size: 0,
            capacity: 0,
        };
        // SAFETY: `size` is 0, so `data` is never read.
        assert_eq!(unsafe { native_string.to_rust() }, "");
    }
}
