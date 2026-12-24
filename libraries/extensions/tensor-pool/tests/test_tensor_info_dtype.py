"""Regression tests for dtype/shape validation in `tensor_from_info`.

Run: python -m unittest discover -s libraries/extensions/tensor-pool/tests
Skipped where torch, numpy or pyarrow is not installed (the CI interpreter).
"""
import importlib.util
import sys
import unittest
from pathlib import Path

DEPS = all(importlib.util.find_spec(name) for name in ('torch', 'numpy', 'pyarrow'))
if DEPS:
    import torch

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
    from dora_tensor_pool import get_tensor_info, tensor_from_info


@unittest.skipUnless(DEPS, 'requires torch, numpy and pyarrow')
class TensorFromInfoValidationTests(unittest.TestCase):
    def test_unknown_dtype_is_rejected_not_reinterpreted_as_int64(self):
        # A dtype the map does not know (e.g. complex64 from a peer's
        # header) used to default to int64, silently reinterpreting the
        # buffer's bits as the wrong type.
        source = torch.tensor([1 + 2j], dtype=torch.complex64)
        info = get_tensor_info(source)
        with self.assertRaisesRegex(ValueError, 'Unsupported dtype'):
            tensor_from_info(info)

    def test_int8_typestr_round_trips(self):
        source = torch.tensor([-5, 2], dtype=torch.int8)
        for typestr in ('<i1', '|i1'):
            info = get_tensor_info(source)
            info['dtype'] = typestr
            self.assertTrue(torch.equal(tensor_from_info(info), source))

    def test_uint8_canonical_typestr_round_trips(self):
        # NumPy's canonical single-byte typestr is '|u1'
        # (np.dtype(np.uint8).str), not '<u1'.
        source = torch.tensor([0, 255], dtype=torch.uint8)
        for typestr in ('<u1', '|u1'):
            info = get_tensor_info(source)
            info['dtype'] = typestr
            self.assertTrue(torch.equal(tensor_from_info(info), source))

    def test_negative_shape_dim_is_rejected_on_cpu(self):
        # numpy reshape treats -1 as "infer this dimension", so without
        # an explicit check a corrupted header is silently accepted on
        # the CPU path (the CUDA path already rejected it).
        source = torch.arange(4, dtype=torch.float32)
        info = get_tensor_info(source)
        info['shape'] = [-1]
        with self.assertRaisesRegex(ValueError, 'negative dimension'):
            tensor_from_info(info)


if __name__ == '__main__':
    unittest.main()
