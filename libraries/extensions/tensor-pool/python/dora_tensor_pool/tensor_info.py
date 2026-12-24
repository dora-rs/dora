"""Pool-side tensor helpers, parked out of `dora/cuda.py`.

`get_tensor_info` / `tensor_from_info` were the documented way to feed the
removed `register_tensor_pool` / `write_tensor_pool` / `read_tensor_pool`
methods, and the two dtype maps existed only to serve them. They have no
other caller in dora, so they travelled with the transport.

`_CudaArrayInterface` lives in `cuda.py` alongside these — `open_ipc_handle` still uses
it. Reinstating these belongs on the dora-pool side of the seam, not in the
`dora` package. See ../README.md.
"""

import ctypes

import numpy as np
import torch

from .cuda import _CudaArrayInterface

_DTYPE_MAP = {
    "<i8": torch.int64,
    "<i4": torch.int32,
    "<i2": torch.int16,
    "<f4": torch.float32,
    "<f8": torch.float64,
    "<f2": torch.float16,
    "<u1": torch.uint8,
    "|u1": torch.uint8,
    "<i1": torch.int8,
    "|i1": torch.int8,
    "|b1": torch.bool,
    "int64": torch.int64,
    "int32": torch.int32,
    "int16": torch.int16,
    "int8": torch.int8,
    "float32": torch.float32,
    "float64": torch.float64,
    "float16": torch.float16,
    "uint8": torch.uint8,
    "bool": torch.bool,
    # Torch type names (used by tensor_from_info)
    "torch.int64": torch.int64,
    "torch.int32": torch.int32,
    "torch.int16": torch.int16,
    "torch.float32": torch.float32,
    "torch.float64": torch.float64,
    "torch.float16": torch.float16,
    "torch.uint8": torch.uint8,
    "torch.bool": torch.bool,
    "torch.int8": torch.int8,
    "torch.bfloat16": torch.bfloat16,
}

_TORCH_TO_NUMPY_DTYPE_MAP = {
    torch.int64: np.int64,
    torch.float32: np.float32,
    torch.float64: np.float64,
    torch.int32: np.int32,
    torch.int16: np.int16,
    torch.int8: np.int8,
    torch.uint8: np.uint8,
    torch.bool: np.bool_,
    torch.float16: np.float16,
    torch.bfloat16: np.float16,  # bfloat16 maps to float16 in numpy
}


# ---------------------------------------------------------------------------
# Tensor info helpers for tensor-pool operations
# ---------------------------------------------------------------------------


class _ArrayInterface:
    """Minimal object implementing ``__array_interface__`` so that
    ``torch.as_tensor`` can wrap raw CPU memory as a tensor (zero-copy)."""

    def __init__(self, ptr, shape, strides, dtype_str):
        self.__array_interface__ = {
            "shape": tuple(shape),
            "strides": tuple(strides) if strides else None,
            "typestr": dtype_str,
            "data": (ptr, False),
            "version": 3,
        }


def get_tensor_info(tensor: torch.Tensor) -> dict:
    """Serialize a tensor into a ``tensor_info`` dict containing pointer,
    size, dtype, shape, and device.

    This is the canonical way to pass tensor metadata to tensor-pool
    operations such as ``register_tensor_pool`` and ``write_tensor_pool``.

    The dict also holds the tensor that ``ptr`` points into, so the memory
    stays valid for as long as the dict is alive.
    """
    if not tensor.is_contiguous():
        tensor = tensor.contiguous()
    return {
        "ptr": tensor.data_ptr(),
        "size": tensor.nbytes,
        "dtype": str(tensor.dtype),
        "shape": list(tensor.shape),
        "device": str(tensor.device),
        # A non-contiguous input is copied above, and nothing else references
        # that copy: without this entry it is freed on return and `ptr` points
        # at memory the allocator hands to the next tensor. The Rust side reads
        # only the keys above, so it ignores this one.
        "tensor": tensor,
    }


def tensor_from_info(tensor_info: dict) -> torch.Tensor:
    """Reconstruct a PyTorch tensor from a ``tensor_info`` dict (zero-copy).

    The returned tensor shares the same underlying memory as the original
    tensor that produced the ``tensor_info``.  Used by consumers that read
    a tensor pool via ``read_tensor_pool``.
    """
    ptr = tensor_info.get('ptr', 0)
    if ptr == 0:
        raise ValueError("tensor_info has null pointer (ptr=0); pool may not exist or has been freed")
    dtype_str = tensor_info["dtype"]
    shape = tensor_info["shape"]
    device = tensor_info.get("device", "cpu")
    size = tensor_info.get("size", 0)

    dtype = _DTYPE_MAP.get(dtype_str)
    if dtype is None:
        # Never guess: defaulting an unrecognised dtype (e.g.
        # "torch.complex64" or "torch.uint16" from a peer's header) to
        # int64 silently reinterprets the buffer's bits as the wrong
        # type instead of surfacing the mismatch.
        raise ValueError(f"Unsupported dtype: {dtype_str!r}")

    # Reject negative dimensions on both paths: the CUDA size check
    # below uses a plain running product, which a negative dim makes
    # negative so `expected_bytes > size` would be False and the guard
    # silently bypassed; on the CPU path numpy reshape instead treats
    # -1 as "infer this dimension", accepting a corrupted header. A
    # zero dim is a legitimate empty tensor and passes.
    if any(dim < 0 for dim in shape):
        raise ValueError(
            f"tensor shape {shape} has a negative dimension — header may be corrupted"
        )

    if device.startswith("cuda"):
        # CUDA tensor — zero-copy via __cuda_array_interface__
        np_dtype = _TORCH_TO_NUMPY_DTYPE_MAP.get(dtype)
        if np_dtype is None:
            raise ValueError(f"Unsupported dtype: {dtype}")

        # Validate that product(shape) * itemsize(dtype) does not
        # exceed the registered size — a peer-controlled header that
        # claims a large shape over a small buffer would produce an
        # out-of-bounds GPU tensor (the CPU path is saved by numpy
        # reshape, but the GPU path has no equivalent backstop).
        # Negative dimensions are rejected above, before this product.
        expected_bytes = np.dtype(np_dtype).itemsize
        for dim in shape:
            expected_bytes *= dim
        if expected_bytes > size:
            raise ValueError(
                f"tensor shape {shape} * {np_dtype} itemsize = {expected_bytes} bytes "
                f"exceeds registered size {size} bytes — header may be corrupted"
            )

        typestr = np.dtype(np_dtype).str
        wrapper = _CudaArrayInterface(ptr, shape, None, typestr)
        return torch.as_tensor(wrapper, device="cuda")
    else:
        # CPU tensor — zero-copy via numpy / torch.frombuffer
        np_dtype = _TORCH_TO_NUMPY_DTYPE_MAP.get(dtype)
        if np_dtype is None and dtype != torch.bfloat16:
            raise ValueError(f"Unsupported dtype: {dtype}")

        c_array = (ctypes.c_byte * size).from_address(ptr)

        if dtype == torch.bfloat16:
            byte_tensor = torch.frombuffer(c_array, dtype=torch.uint8)
            return byte_tensor.view(dtype=torch.bfloat16).reshape(shape)

        np_array = np.frombuffer(c_array, dtype=np_dtype).reshape(shape)
        return torch.from_numpy(np_array)
