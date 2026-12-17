//! Read a source tensor's address, size and layout through DLPack.
//!
//! `register_tensor_pool` and `write_tensor_pool` copy `size` bytes from a
//! source tensor. They used to take that tensor's address as a plain integer
//! in a `{"ptr": ..., "size": ...}` dict, so pure Python could make them read
//! any memory (`{"ptr": 0x1000, ...}`). They now take the tensor object itself
//! and ask it for a DLPack capsule, whose producer (torch, numpy, cupy, ...)
//! vouches for the pointer, shape and strides and keeps the memory alive until
//! the capsule is dropped.
//!
//! What this relies on: the object's `__dlpack__` returns a capsule named
//! `"dltensor_versioned"` or `"dltensor"` that holds a valid managed tensor
//! (DLPack spec). Pure
//! Python cannot create such a capsule; doing so takes `ctypes`, which is
//! already outside Python's memory-safety guarantees.
//!
//! The capsule is *consumed*, as the DLPack consumer protocol says: it is
//! renamed to `"used_*"` before any Python code can run, and the managed
//! tensor's deleter is called when the [`TensorSource`] is dropped. Merely
//! holding an unconsumed capsule would not keep the memory alive: a
//! `__dlpack__` written in Python can keep a reference to the capsule it
//! returns and hand it to another consumer (`np.from_dlpack`), which would
//! take it over and free the memory while we still read it.

use std::ffi::c_void;

use eyre::{Context, ContextCompat};
use pyo3::{
    prelude::*,
    types::{PyCapsule, PyDict},
};

/// Largest source the transport accepts (1 GiB), as before.
pub(crate) const MAX_TENSOR_BYTES: usize = 1024 * 1024 * 1024;

// The C layout of the DLPack structs, from `dlpack.h` (v0.8+). Only read,
// never written, and only behind a capsule the producer created.
#[repr(C)]
#[derive(Clone, Copy)]
struct DLDevice {
    device_type: i32,
    device_id: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct DLDataType {
    code: u8,
    bits: u8,
    lanes: u16,
}

#[repr(C)]
struct DLTensor {
    data: *mut c_void,
    device: DLDevice,
    ndim: i32,
    dtype: DLDataType,
    shape: *const i64,
    strides: *const i64,
    byte_offset: u64,
}

#[repr(C)]
struct DLManagedTensor {
    dl_tensor: DLTensor,
    manager_ctx: *mut c_void,
    deleter: Option<unsafe extern "C" fn(*mut DLManagedTensor)>,
}

#[repr(C)]
struct DLPackVersion {
    major: u32,
    minor: u32,
}

/// DLPack 1.x (`dltensor_versioned` capsules).
#[repr(C)]
struct DLManagedTensorVersioned {
    version: DLPackVersion,
    manager_ctx: *mut c_void,
    deleter: Option<unsafe extern "C" fn(*mut DLManagedTensorVersioned)>,
    flags: u64,
    dl_tensor: DLTensor,
}

const KDL_CPU: i32 = 1;
const KDL_CUDA: i32 = 2;
const KDL_CUDA_HOST: i32 = 3;

const KDL_INT: u8 = 0;
const KDL_UINT: u8 = 1;
const KDL_FLOAT: u8 = 2;
const KDL_BFLOAT: u8 = 4;
const KDL_COMPLEX: u8 = 5;
const KDL_BOOL: u8 = 6;

/// A managed tensor taken over from a consumed DLPack capsule. Calls the
/// producer's deleter when dropped, which releases the memory.
///
/// Not `Send` (it holds raw pointers), and only created with the GIL held;
/// [`TensorSource`] ties it to a `Python<'py>` token, so it is also dropped
/// with the GIL held, as some producers' deleters require.
enum ManagedTensor {
    Legacy(std::ptr::NonNull<DLManagedTensor>),
    Versioned(std::ptr::NonNull<DLManagedTensorVersioned>),
}

impl ManagedTensor {
    fn dl_tensor(&self) -> &DLTensor {
        // SAFETY: we own the managed tensor (the capsule was renamed to
        // "used_*", so neither its destructor nor another consumer touches
        // it), and its producer keeps it valid until we call its deleter in
        // `drop`. A `Versioned` value is only built after checking major
        // version 1, so the 1.x layout applies.
        unsafe {
            match self {
                ManagedTensor::Legacy(m) => &m.as_ref().dl_tensor,
                ManagedTensor::Versioned(m) => &m.as_ref().dl_tensor,
            }
        }
    }
}

impl Drop for ManagedTensor {
    fn drop(&mut self) {
        // SAFETY: as in `dl_tensor`, we own the managed tensor, so calling
        // its deleter once, here, is the release the DLPack spec asks of a
        // consumer. A null deleter means there is nothing to release.
        unsafe {
            match self {
                ManagedTensor::Legacy(m) => {
                    if let Some(deleter) = m.as_ref().deleter {
                        deleter(m.as_ptr());
                    }
                }
                ManagedTensor::Versioned(m) => {
                    if let Some(deleter) = m.as_ref().deleter {
                        deleter(m.as_ptr());
                    }
                }
            }
        }
    }
}

/// A source tensor's memory, as its DLPack producer describes it.
///
/// Owns the consumed managed tensor, which keeps the memory alive: `ptr` is
/// valid for reads of `size` bytes for as long as this value exists. Don't
/// keep `ptr` past the drop.
pub(crate) struct TensorSource<'py> {
    _managed: ManagedTensor,
    _py: Python<'py>,
    /// Address of the first byte (`data + byte_offset`). A host address for
    /// `device == "cpu"`, a CUDA device address for `"cuda:N"`.
    pub ptr: u64,
    /// Total bytes, row-major and contiguous; never 0 and at most
    /// [`MAX_TENSOR_BYTES`].
    pub size: usize,
    /// Element type, in the `torch.<name>` spelling `tensor_from_info`
    /// understands.
    pub dtype: String,
    pub shape: Vec<i64>,
    /// `"cpu"` (also for pinned host memory) or `"cuda:N"`.
    pub device: String,
}

/// Get the tensor to copy from: a DLPack-capable object, or a legacy
/// `get_tensor_info` dict, whose `"tensor"` entry is used. A dict's `"ptr"`
/// and `"size"` are never read. A non-contiguous torch tensor or numpy array
/// is copied into a contiguous one first, as `get_tensor_info` did.
pub(crate) fn tensor_source<'py>(source: &Bound<'py, PyAny>) -> eyre::Result<TensorSource<'py>> {
    let tensor = match source.cast::<PyDict>() {
        Ok(dict) => dict.get_item("tensor")?.context(
            "a tensor_info dict must hold the tensor under \"tensor\" (as \
             dora_tensor_pool.get_tensor_info builds it); raw \"ptr\" values are \
             not accepted. Pass the tensor itself instead.",
        )?,
        Err(_) => source.clone(),
    };
    let py = tensor.py();
    let tensor = exportable(tensor)?;
    let managed = export(&tensor)?;
    let tensor = managed.dl_tensor();
    let ndim = usize::try_from(tensor.ndim).ok().context("negative ndim")?;
    let (shape, strides) = if ndim == 0 {
        (Vec::new(), None)
    } else {
        // SAFETY: the producer keeps the `shape`/`strides` arrays valid
        // until the deleter runs, which is not before `managed` drops. For
        // `ndim > 0`, `shape` points to `ndim` values, and `strides` is null
        // or points to `ndim` values (DLPack spec).
        unsafe {
            eyre::ensure!(!tensor.shape.is_null(), "DLPack shape is null");
            let shape = std::slice::from_raw_parts(tensor.shape, ndim).to_vec();
            let strides = (!tensor.strides.is_null())
                .then(|| std::slice::from_raw_parts(tensor.strides, ndim).to_vec());
            (shape, strides)
        }
    };
    let layout = Layout {
        data: tensor.data as u64,
        byte_offset: tensor.byte_offset,
        device: tensor.device,
        dtype: tensor.dtype,
        shape,
        strides,
    };
    let checked = layout.check()?;
    Ok(TensorSource {
        _managed: managed,
        _py: py,
        ptr: checked.ptr,
        size: checked.size,
        dtype: checked.dtype,
        shape: layout.shape,
        device: checked.device,
    })
}

/// Make `tensor` exportable the way `get_tensor_info` prepared it.
///
/// torch refuses to export a tensor that requires grad: a detached view
/// shares its memory. A non-contiguous torch tensor or numpy array is copied
/// into a contiguous one (the capsule keeps that copy alive). Anything else
/// goes through unchanged; `Layout::check` still refuses a strided layout.
fn exportable<'py>(tensor: Bound<'py, PyAny>) -> eyre::Result<Bound<'py, PyAny>> {
    fn flag(value: PyResult<Bound<'_, PyAny>>) -> Option<bool> {
        value.and_then(|v| v.extract::<bool>()).ok()
    }
    let mut tensor = tensor;
    if flag(tensor.getattr("requires_grad")) == Some(true) {
        tensor = tensor.call_method0("detach")?;
    }
    if flag(tensor.call_method0("is_contiguous")) == Some(false) {
        tensor = tensor.call_method0("contiguous")?;
    } else if flag(
        tensor
            .getattr("flags")
            .and_then(|f| f.getattr("c_contiguous")),
    ) == Some(false)
    {
        tensor = tensor
            .py()
            .import("numpy")?
            .call_method1("ascontiguousarray", (&tensor,))?;
    }
    Ok(tensor)
}

/// Export `tensor` through DLPack and consume the capsule, taking over its
/// managed tensor.
///
/// Asks for a versioned (DLPack 1.x) capsule first, which numpy needs to
/// export a read-only array, and falls back to the legacy call for producers
/// that predate `max_version`. A CUDA tensor is exported for the legacy
/// default stream (`stream=1`), so the producer orders its pending work
/// before the synchronous copies the transport makes on that stream.
fn export(tensor: &Bound<'_, PyAny>) -> eyre::Result<ManagedTensor> {
    let py = tensor.py();
    let is_cuda = tensor
        .call_method0("__dlpack_device__")
        .and_then(|d| d.extract::<(i32, i32)>())
        .is_ok_and(|(device_type, _)| device_type == KDL_CUDA);
    let kwargs = PyDict::new(py);
    if is_cuda {
        kwargs.set_item("stream", 1)?;
    }
    let legacy_kwargs = kwargs.copy()?;
    kwargs.set_item("max_version", (1, 0))?;

    let dlpack = tensor
        .getattr("__dlpack__")
        .map_err(|e| eyre::eyre!("the tensor must support DLPack (`__dlpack__`): {e}"))?;
    let exported = match dlpack.call((), Some(&kwargs)) {
        Ok(capsule) => capsule,
        // A producer without `max_version` support rejects the keyword.
        Err(e) if e.is_instance_of::<pyo3::exceptions::PyTypeError>(py) => dlpack
            .call((), Some(&legacy_kwargs))
            .map_err(|e| eyre::eyre!("DLPack export failed: {e}"))?,
        Err(e) => eyre::bail!("DLPack export failed: {e}"),
    };
    let capsule = exported
        .cast_into::<PyCapsule>()
        .map_err(|_| eyre::eyre!("`__dlpack__` did not return a capsule"))?;

    // From here until the rename, nothing may run Python code: another
    // thread or a finalizer could otherwise consume the capsule first.
    if let Ok(versioned) = capsule.pointer_checked(Some(c"dltensor_versioned")) {
        let versioned = versioned.cast::<DLManagedTensorVersioned>();
        // SAFETY: a capsule named "dltensor_versioned" holds a
        // `DLManagedTensorVersioned*` (DLPack spec), valid while the capsule
        // is unconsumed. Only `version` is read before the major version is
        // checked, as the spec requires: its layout is the same in every
        // version. The read goes through a place projection, not `as_ref()`,
        // so it claims only that field and not the whole 1.x struct.
        let major = unsafe { (*versioned.as_ptr()).version.major };
        // An unknown major version is left unconsumed, so the capsule's own
        // destructor releases it: we cannot call a deleter we can't locate.
        eyre::ensure!(
            major == 1,
            "unsupported DLPack major version {major} (need 1)"
        );
        consume(&capsule, c"used_dltensor_versioned")?;
        return Ok(ManagedTensor::Versioned(versioned));
    }
    let managed = capsule
        .pointer_checked(Some(c"dltensor"))
        .wrap_err("`__dlpack__` did not return an unconsumed DLPack capsule")?
        .cast::<DLManagedTensor>();
    consume(&capsule, c"used_dltensor")?;
    Ok(ManagedTensor::Legacy(managed))
}

/// Mark `capsule` as consumed, so its destructor and other consumers leave
/// the managed tensor to us (DLPack spec). The caller must then release the
/// tensor through its deleter.
fn consume(capsule: &Bound<'_, PyCapsule>, used_name: &'static std::ffi::CStr) -> eyre::Result<()> {
    // SAFETY: `capsule` is a live capsule object, and `used_name` is a
    // static C string, so it outlives the capsule as `PyCapsule_SetName`
    // requires.
    let status = unsafe { pyo3::ffi::PyCapsule_SetName(capsule.as_ptr(), used_name.as_ptr()) };
    if status != 0 {
        return Err(PyErr::fetch(capsule.py())).wrap_err("could not consume the DLPack capsule");
    }
    Ok(())
}

/// The fields of a `DLTensor`, copied out so they can be checked without
/// `unsafe` (and tested without a producer).
struct Layout {
    data: u64,
    byte_offset: u64,
    device: DLDevice,
    dtype: DLDataType,
    shape: Vec<i64>,
    strides: Option<Vec<i64>>,
}

#[derive(Debug, PartialEq)]
struct Checked {
    ptr: u64,
    size: usize,
    dtype: String,
    device: String,
}

impl Layout {
    /// Everything the copy relies on: a known device and element type, a
    /// contiguous row-major layout (so `size` bytes from `ptr` are exactly
    /// the tensor), and a size that neither overflows nor exceeds the cap.
    fn check(&self) -> eyre::Result<Checked> {
        let device = match self.device.device_type {
            KDL_CPU | KDL_CUDA_HOST => "cpu".to_string(),
            KDL_CUDA => format!("cuda:{}", self.device.device_id),
            other => eyre::bail!("unsupported DLPack device type {other} (need CPU or CUDA)"),
        };
        let DLDataType { code, bits, lanes } = self.dtype;
        let dtype = match (code, bits, lanes) {
            (KDL_INT, 8, 1) => "torch.int8",
            (KDL_INT, 16, 1) => "torch.int16",
            (KDL_INT, 32, 1) => "torch.int32",
            (KDL_INT, 64, 1) => "torch.int64",
            (KDL_UINT, 8, 1) => "torch.uint8",
            (KDL_UINT, 16, 1) => "torch.uint16",
            (KDL_UINT, 32, 1) => "torch.uint32",
            (KDL_UINT, 64, 1) => "torch.uint64",
            (KDL_FLOAT, 16, 1) => "torch.float16",
            (KDL_FLOAT, 32, 1) => "torch.float32",
            (KDL_FLOAT, 64, 1) => "torch.float64",
            (KDL_BFLOAT, 16, 1) => "torch.bfloat16",
            (KDL_COMPLEX, 64, 1) => "torch.complex64",
            (KDL_COMPLEX, 128, 1) => "torch.complex128",
            (KDL_BOOL, 8, 1) => "torch.bool",
            _ => eyre::bail!(
                "unsupported element type (DLPack code {code}, {bits} bits, {lanes} lanes)"
            ),
        };
        let elem_size = usize::from(bits / 8);

        let mut elems: usize = 1;
        for &dim in &self.shape {
            let dim = usize::try_from(dim).ok().context("negative dimension")?;
            elems = elems.checked_mul(dim).context("tensor size overflows")?;
        }
        let size = elems
            .checked_mul(elem_size)
            .context("tensor size overflows")?;
        if size == 0 || size > MAX_TENSOR_BYTES {
            eyre::bail!("Invalid size: {size} bytes");
        }

        if let Some(strides) = &self.strides {
            // Row-major contiguous: each stride (in elements) is the product
            // of the later dimensions. A dimension of extent 1 may have any
            // stride, since it is never stepped over.
            let mut expected: i64 = 1;
            for (&dim, &stride) in self.shape.iter().zip(strides).rev() {
                if dim != 1 && stride != expected {
                    eyre::bail!(
                        "the tensor is not contiguous; pass `tensor.contiguous()` \
                         (shape {:?}, strides {strides:?})",
                        self.shape
                    );
                }
                // Cannot overflow: the product of all dimensions fit above.
                expected *= dim;
            }
        }

        let ptr = self
            .data
            .checked_add(self.byte_offset)
            .context("tensor address overflows")?;
        if ptr == 0 {
            eyre::bail!("Invalid source pointer (NULL)");
        }
        ptr.checked_add(size as u64)
            .context("tensor extends past the end of the address space")?;
        Ok(Checked {
            ptr,
            size,
            dtype: dtype.to_string(),
            device,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn layout(shape: &[i64], strides: Option<&[i64]>) -> Layout {
        Layout {
            data: 0x1000,
            byte_offset: 0,
            device: DLDevice {
                device_type: KDL_CPU,
                device_id: 0,
            },
            dtype: DLDataType {
                code: KDL_FLOAT,
                bits: 32,
                lanes: 1,
            },
            shape: shape.to_vec(),
            strides: strides.map(<[i64]>::to_vec),
        }
    }

    #[test]
    fn contiguous_tensor_is_accepted() {
        let checked = layout(&[2, 3], Some(&[3, 1])).check().unwrap();
        assert_eq!(
            checked,
            Checked {
                ptr: 0x1000,
                size: 24,
                dtype: "torch.float32".into(),
                device: "cpu".into(),
            }
        );
        // Null strides mean row-major contiguous.
        assert_eq!(layout(&[2, 3], None).check().unwrap().size, 24);
        // Extent-1 dimensions may carry any stride.
        assert_eq!(
            layout(&[2, 1, 3], Some(&[3, 99, 1])).check().unwrap().size,
            24
        );
    }

    #[test]
    fn non_contiguous_tensor_is_rejected() {
        // A transposed 2x3 view: copying 24 bytes would read the wrong data.
        let err = layout(&[3, 2], Some(&[1, 3])).check().unwrap_err();
        assert!(err.to_string().contains("not contiguous"), "{err}");
        // A strided slice would make the copy read past the slice's data.
        assert!(layout(&[3], Some(&[2])).check().is_err());
    }

    #[test]
    fn bad_sizes_are_rejected() {
        assert!(layout(&[0, 4], None).check().is_err());
        assert!(layout(&[-1], None).check().is_err());
        assert!(layout(&[i64::MAX, i64::MAX], None).check().is_err());
        assert!(
            layout(&[(MAX_TENSOR_BYTES / 4 + 1) as i64], None)
                .check()
                .is_err()
        );
    }

    #[test]
    fn address_is_checked() {
        let mut l = layout(&[4], None);
        l.data = 0;
        assert!(l.check().is_err(), "null data");
        l.data = u64::MAX - 8;
        assert!(l.check().is_err(), "data + size wraps");
        l.data = 0x1000;
        l.byte_offset = 16;
        assert_eq!(l.check().unwrap().ptr, 0x1010);
    }

    #[test]
    fn device_and_dtype_are_mapped() {
        let mut l = layout(&[4], None);
        l.device = DLDevice {
            device_type: KDL_CUDA,
            device_id: 1,
        };
        assert_eq!(l.check().unwrap().device, "cuda:1");
        l.device.device_type = 7; // Vulkan
        assert!(l.check().is_err());

        let mut l = layout(&[4], None);
        l.dtype = DLDataType {
            code: KDL_FLOAT,
            bits: 32,
            lanes: 4,
        };
        assert!(l.check().is_err(), "vector lanes");
        l.dtype = DLDataType {
            code: KDL_UINT,
            bits: 1,
            lanes: 1,
        };
        assert!(l.check().is_err(), "sub-byte elements");
    }

    /// End to end through a real producer, when numpy is installed.
    #[test]
    fn numpy_array_through_dlpack() {
        Python::initialize();
        Python::attach(|py| {
            let np = match py.import("numpy") {
                Ok(np) => np,
                // The only test of the `unsafe` capsule reads; CI installs
                // numpy, so never let it pass vacuously there.
                Err(e) if std::env::var_os("CI").is_some() => {
                    panic!("numpy is required under CI: {e}")
                }
                Err(_) => {
                    eprintln!("numpy not installed; skipping");
                    return;
                }
            };
            let array = np
                .call_method1("ones", (6,))
                .unwrap()
                .call_method1("astype", ("float32",))
                .unwrap()
                .call_method1("reshape", ((2, 3),))
                .unwrap();
            let data_ptr: u64 = array
                .getattr("ctypes")
                .unwrap()
                .getattr("data")
                .unwrap()
                .extract()
                .unwrap();

            let source = tensor_source(&array).unwrap();
            assert_eq!(source.ptr, data_ptr);
            assert_eq!(source.size, 24);
            assert_eq!(source.shape, vec![2, 3]);
            assert_eq!(source.dtype, "torch.float32");
            assert_eq!(source.device, "cpu");

            // A legacy dict is read through its "tensor" entry only.
            let dict = PyDict::new(py);
            dict.set_item("ptr", 0x1000).unwrap();
            dict.set_item("size", 1 << 20).unwrap();
            dict.set_item("tensor", &array).unwrap();
            let source = tensor_source(dict.as_any()).unwrap();
            assert_eq!((source.ptr, source.size), (data_ptr, 24));

            // A transposed view is made contiguous (a copy), as
            // `get_tensor_info` did, rather than copied wrongly.
            let transposed = array.getattr("T").unwrap();
            let source = tensor_source(&transposed).unwrap();
            assert_eq!(source.shape, vec![3, 2]);
            assert_ne!(source.ptr, data_ptr);

            // A producer whose `__dlpack__` rejects `max_version` (as older
            // torch releases do) is retried without it and returns a legacy
            // "dltensor" capsule.
            let legacy = pyo3::types::PyModule::from_code(
                py,
                c"class Legacy:\n    def __init__(self, a):\n        self.a = a\n    def __dlpack__(self, stream=None):\n        return self.a.__dlpack__(stream=stream)\n    def __dlpack_device__(self):\n        return self.a.__dlpack_device__()\n",
                c"legacy.py",
                c"legacy",
            )
            .unwrap()
            .getattr("Legacy")
            .unwrap()
            .call1((&array,))
            .unwrap();
            let source = tensor_source(&legacy).unwrap();
            assert_eq!((source.ptr, source.size), (data_ptr, 24));
            assert_eq!(source.shape, vec![2, 3]);
            assert_eq!(source.dtype, "torch.float32");

            // The capsule is consumed: a producer that keeps a reference to
            // the capsule it returned cannot hand it to another consumer and
            // have the memory freed while the source is held, and the memory
            // is released once the source is dropped.
            let keeper = pyo3::types::PyModule::from_code(
                py,
                c"import weakref\nimport numpy as np\nclass Keeper:\n    def __init__(self):\n        a = np.ones(1 << 18, dtype=np.float32)\n        self.ref = weakref.ref(a)\n        self.a = a\n    def __dlpack__(self, **kwargs):\n        self.c = self.a.__dlpack__(**kwargs)\n        del self.a\n        return self.c\n    def __dlpack_device__(self):\n        return (1, 0)\nclass Steal:\n    def __init__(self, c):\n        self.c = c\n    def __dlpack__(self, **kwargs):\n        return self.c\n    def __dlpack_device__(self):\n        return (1, 0)\ndef steal(keeper):\n    try:\n        np.from_dlpack(Steal(keeper.c))\n    except Exception:\n        return False\n    return True\n",
                c"keeper.py",
                c"keeper",
            )
            .unwrap();
            let evil = keeper.getattr("Keeper").unwrap().call0().unwrap();
            let alive =
                |evil: &Bound<'_, PyAny>| !evil.getattr("ref").unwrap().call0().unwrap().is_none();
            let source = tensor_source(&evil).unwrap();
            assert_eq!(source.size, 1 << 20);
            let stolen: bool = keeper
                .getattr("steal")
                .unwrap()
                .call1((&evil,))
                .unwrap()
                .extract()
                .unwrap();
            assert!(!stolen, "a consumed capsule must not be consumable again");
            assert!(alive(&evil), "the memory must live while the source does");
            drop(source);
            evil.delattr("c").unwrap();
            assert!(!alive(&evil), "dropping the source must release the memory");

            // A read-only array exports through a versioned capsule.
            let kwargs = PyDict::new(py);
            kwargs.set_item("write", false).unwrap();
            array.call_method("setflags", (), Some(&kwargs)).unwrap();
            let source = tensor_source(&array).unwrap();
            assert_eq!((source.ptr, source.size), (data_ptr, 24));
        });
    }

    #[test]
    fn raw_pointer_dict_is_rejected() {
        Python::initialize();
        Python::attach(|py| {
            let dict = PyDict::new(py);
            dict.set_item("ptr", 0x1000).unwrap();
            dict.set_item("size", 4096).unwrap();
            let Err(err) = tensor_source(dict.as_any()) else {
                panic!("a dict without \"tensor\" must be refused");
            };
            assert!(err.to_string().contains("\"tensor\""), "{err}");

            let not_a_tensor = 0x1000_i64.into_pyobject(py).unwrap();
            assert!(tensor_source(not_a_tensor.as_any()).is_err());
        });
    }
}
