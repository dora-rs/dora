//! Hybrid Apache Arrow ↔ wire payload codec (`bytes` and declarative `pod`).

use crate::config::{PodFieldSpec, PortConfig, PortEncoding};
use crate::error::BridgeError;
use arrow::array::{
    Array, ArrayRef, BinaryArray, BooleanArray, FixedSizeListArray, GenericBinaryArray,
    LargeBinaryArray, OffsetSizeTrait, PrimitiveArray, StructArray, UInt8Array,
};
use arrow::datatypes::{
    ArrowPrimitiveType, DataType, Field, Fields, Float32Type, Float64Type, Int8Type, Int16Type,
    Int32Type, Int64Type, UInt8Type, UInt16Type, UInt32Type, UInt64Type,
};
use dora_node_rtos::wire::PORT_USER_BASE;
use std::collections::HashSet;
use std::sync::Arc;

/// Supported primitive scalar types in a declarative POD schema.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PodScalarType {
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    U64,
    I64,
    F32,
    F64,
    Bool,
}

impl PodScalarType {
    /// Parses a scalar type name such as `"f32"`, `"u16"`, or `"bool"`.
    pub fn parse(s: &str) -> Result<Self, BridgeError> {
        match s {
            "u8" => Ok(Self::U8),
            "i8" => Ok(Self::I8),
            "u16" => Ok(Self::U16),
            "i16" => Ok(Self::I16),
            "u32" => Ok(Self::U32),
            "i32" => Ok(Self::I32),
            "u64" => Ok(Self::U64),
            "i64" => Ok(Self::I64),
            "f32" => Ok(Self::F32),
            "f64" => Ok(Self::F64),
            "bool" => Ok(Self::Bool),
            other => Err(BridgeError::Config(format!(
                "unsupported POD scalar type '{other}'"
            ))),
        }
    }

    /// Byte size of one scalar value on the wire.
    pub const fn size(self) -> usize {
        match self {
            Self::U8 | Self::I8 | Self::Bool => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
            Self::U64 | Self::I64 | Self::F64 => 8,
        }
    }

    /// Natural C ABI alignment of this scalar type in bytes.
    pub const fn align(self) -> usize {
        self.size()
    }

    /// Corresponding Apache Arrow `DataType` for this scalar.
    pub fn arrow_data_type(self) -> DataType {
        match self {
            Self::U8 => DataType::UInt8,
            Self::I8 => DataType::Int8,
            Self::U16 => DataType::UInt16,
            Self::I16 => DataType::Int16,
            Self::U32 => DataType::UInt32,
            Self::I32 => DataType::Int32,
            Self::U64 => DataType::UInt64,
            Self::I64 => DataType::Int64,
            Self::F32 => DataType::Float32,
            Self::F64 => DataType::Float64,
            Self::Bool => DataType::Boolean,
        }
    }
}

/// Supported field types in a declarative POD schema.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PodFieldType {
    Scalar(PodScalarType),
    FixedArray(PodScalarType, usize),
}

impl PodFieldType {
    /// Parses a POD field type string such as `"f32"`, `"f32[7]"`, or `"u16[4]"`.
    pub fn parse(s: &str) -> Result<Self, BridgeError> {
        let trimmed = s.trim();
        if let Some(open) = trimmed.find('[') {
            if !trimmed.ends_with(']') {
                return Err(BridgeError::Config(format!(
                    "malformed POD array type '{s}'"
                )));
            }
            let inner = &trimmed[open + 1..trimmed.len() - 1];
            if inner.contains('[') || inner.contains(']') {
                return Err(BridgeError::Config(format!(
                    "malformed POD array type '{s}'"
                )));
            }
            let scalar = PodScalarType::parse(trimmed[..open].trim())?;
            let inner = inner.trim();
            if inner.is_empty() || !inner.bytes().all(|b| b.is_ascii_digit()) {
                return Err(BridgeError::Config(format!(
                    "invalid array length in POD type '{s}'"
                )));
            }
            let len: usize = inner.parse().map_err(|_| {
                BridgeError::Config(format!("invalid array length in POD type '{s}'"))
            })?;
            if len == 0 || len > i32::MAX as usize {
                return Err(BridgeError::Config(format!(
                    "POD array length ({len}) in '{s}' must be in 1..={}",
                    i32::MAX
                )));
            }
            len.checked_mul(scalar.size()).ok_or_else(|| {
                BridgeError::Config(format!("POD array byte size overflow for '{s}'"))
            })?;
            Ok(Self::FixedArray(scalar, len))
        } else {
            if trimmed.contains(']') {
                return Err(BridgeError::Config(format!(
                    "malformed POD scalar type '{s}'"
                )));
            }
            Ok(Self::Scalar(PodScalarType::parse(trimmed)?))
        }
    }

    pub const fn scalar(self) -> PodScalarType {
        match self {
            Self::Scalar(s) | Self::FixedArray(s, _) => s,
        }
    }

    pub const fn element_count(self) -> usize {
        match self {
            Self::Scalar(_) => 1,
            Self::FixedArray(_, n) => n,
        }
    }

    pub fn byte_size(self) -> Result<usize, BridgeError> {
        self.scalar()
            .size()
            .checked_mul(self.element_count())
            .ok_or_else(|| BridgeError::Config("POD field byte size overflow".to_string()))
    }

    pub fn arrow_data_type(self) -> DataType {
        match self {
            Self::Scalar(s) => s.arrow_data_type(),
            Self::FixedArray(s, len) => DataType::FixedSizeList(
                Arc::new(Field::new("item", s.arrow_data_type(), false)),
                len as i32,
            ),
        }
    }
}

/// Precomputed byte layout for a single field in a [`CompiledPodSchema`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CompiledField {
    pub name: String,
    pub field_type: PodFieldType,
    pub offset: usize,
    pub size: usize,
    pub align: usize,
}

/// Precomputed little-endian C-ABI layout and Arrow schema for a `pod` port.
#[derive(Debug, Clone)]
pub struct CompiledPodSchema {
    fields: Vec<CompiledField>,
    arrow_fields: Fields,
    wire_size: usize,
}

impl CompiledPodSchema {
    /// Validates field specs and precomputes offsets, alignment, and wire size.
    pub fn compile(fields: &[PodFieldSpec], packed: bool) -> Result<Self, BridgeError> {
        if fields.is_empty() {
            return Err(BridgeError::Config(
                "pod port must declare at least one field".to_string(),
            ));
        }

        let mut seen_names = HashSet::with_capacity(fields.len());
        let mut compiled = Vec::with_capacity(fields.len());
        let mut arrow_fields = Vec::with_capacity(fields.len());
        let mut cursor = 0usize;
        let mut max_align = 1usize;

        for spec in fields {
            if spec.name.trim().is_empty() {
                return Err(BridgeError::Config(
                    "POD field name must not be empty".to_string(),
                ));
            }
            if !seen_names.insert(spec.name.as_str()) {
                return Err(BridgeError::Config(format!(
                    "duplicate POD field name '{}'",
                    spec.name
                )));
            }

            let field_type = PodFieldType::parse(&spec.field_type)?;
            let size = field_type.byte_size()?;
            let align = if packed {
                1
            } else {
                field_type.scalar().align()
            };
            let offset = align_up(cursor, align)?;
            cursor = offset
                .checked_add(size)
                .ok_or_else(|| BridgeError::Config("POD struct size overflow".to_string()))?;
            max_align = max_align.max(align);

            arrow_fields.push(Field::new(
                spec.name.clone(),
                field_type.arrow_data_type(),
                false,
            ));
            compiled.push(CompiledField {
                name: spec.name.clone(),
                field_type,
                offset,
                size,
                align,
            });
        }

        let total_align = if packed { 1 } else { max_align };
        let wire_size = align_up(cursor, total_align)?;

        Ok(Self {
            fields: compiled,
            arrow_fields: Fields::from(arrow_fields),
            wire_size,
        })
    }

    pub fn fields(&self) -> &[CompiledField] {
        &self.fields
    }

    pub fn wire_size(&self) -> usize {
        self.wire_size
    }

    pub fn arrow_fields(&self) -> &Fields {
        &self.arrow_fields
    }
}

/// Compiled encoder/decoder for a configured bridge port (`bytes` or `pod`).
#[derive(Debug, Clone)]
pub struct CompiledPortCodec {
    dora_id: String,
    port_id: u16,
    encoding: PortEncoding,
    max_payload: usize,
    pod: Option<CompiledPodSchema>,
}

impl CompiledPortCodec {
    /// Compiles and validates a [`PortConfig`] against `max_payload`.
    pub fn compile(port: &PortConfig, max_payload: usize) -> Result<Self, BridgeError> {
        if port.dora_id.trim().is_empty() {
            return Err(BridgeError::Config(
                "port dora_id must not be empty".to_string(),
            ));
        }
        if port.port_id < PORT_USER_BASE {
            return Err(BridgeError::Config(format!(
                "port '{}' uses reserved port_id {} (must be >= {PORT_USER_BASE})",
                port.dora_id, port.port_id
            )));
        }
        if max_payload == 0 || max_payload > usize::from(u16::MAX) {
            return Err(BridgeError::Config(format!(
                "max_payload ({max_payload}) for port '{}' must be in 1..={}",
                port.dora_id,
                u16::MAX
            )));
        }

        let pod = match port.encoding {
            PortEncoding::Bytes => {
                if !port.fields.is_empty() {
                    return Err(BridgeError::Config(format!(
                        "bytes port '{}' must not declare POD fields",
                        port.dora_id
                    )));
                }
                None
            }
            PortEncoding::Pod => {
                let schema = CompiledPodSchema::compile(&port.fields, port.packed)?;
                if schema.wire_size() > max_payload {
                    return Err(BridgeError::Config(format!(
                        "pod port '{}' wire_size ({}) exceeds max_payload ({max_payload})",
                        port.dora_id,
                        schema.wire_size()
                    )));
                }
                Some(schema)
            }
        };

        Ok(Self {
            dora_id: port.dora_id.clone(),
            port_id: port.port_id,
            encoding: port.encoding,
            max_payload,
            pod,
        })
    }

    /// Encodes a Dora Arrow array into raw little-endian wire payload bytes.
    pub fn encode_arrow(&self, array: &dyn Array) -> Result<Vec<u8>, BridgeError> {
        match &self.pod {
            None => encode_bytes_array(array, &self.dora_id, self.max_payload),
            Some(schema) => encode_pod_struct(array, &self.dora_id, schema),
        }
    }

    /// Decodes raw little-endian wire payload bytes into an Arrow array.
    pub fn decode_to_arrow(&self, bytes: &[u8]) -> Result<ArrayRef, BridgeError> {
        match &self.pod {
            None => {
                if bytes.len() > self.max_payload {
                    return Err(BridgeError::Codec(format!(
                        "bytes port '{}' payload length {} exceeds max_payload {}",
                        self.dora_id,
                        bytes.len(),
                        self.max_payload
                    )));
                }
                Ok(Arc::new(UInt8Array::from(bytes.to_vec())))
            }
            Some(schema) => decode_pod_struct(bytes, &self.dora_id, schema),
        }
    }

    /// Returns the fixed wire payload size in bytes for `pod` ports, or `None` for `bytes`.
    pub fn wire_size(&self) -> Option<usize> {
        self.pod.as_ref().map(CompiledPodSchema::wire_size)
    }

    pub fn pod_schema(&self) -> Option<&CompiledPodSchema> {
        self.pod.as_ref()
    }

    pub fn dora_id(&self) -> &str {
        &self.dora_id
    }

    pub fn port_id(&self) -> u16 {
        self.port_id
    }

    pub fn encoding(&self) -> PortEncoding {
        self.encoding
    }
}

fn align_up(offset: usize, align: usize) -> Result<usize, BridgeError> {
    let rem = offset % align;
    if rem == 0 {
        Ok(offset)
    } else {
        offset
            .checked_add(align - rem)
            .ok_or_else(|| BridgeError::Config("POD field alignment overflow".to_string()))
    }
}

fn encode_bytes_array(
    array: &dyn Array,
    dora_id: &str,
    max_payload: usize,
) -> Result<Vec<u8>, BridgeError> {
    let slice: &[u8] = if let Some(u8_arr) = array.as_any().downcast_ref::<UInt8Array>() {
        if u8_arr.null_count() != 0 {
            return Err(BridgeError::Codec(format!(
                "bytes port '{dora_id}' received UInt8Array with {} null(s)",
                u8_arr.null_count()
            )));
        }
        u8_arr.values().as_ref()
    } else if let Some(bin_arr) = array.as_any().downcast_ref::<BinaryArray>() {
        extract_single_binary_row(bin_arr, dora_id, "BinaryArray")?
    } else if let Some(lbin_arr) = array.as_any().downcast_ref::<LargeBinaryArray>() {
        extract_single_binary_row(lbin_arr, dora_id, "LargeBinaryArray")?
    } else {
        return Err(BridgeError::Codec(format!(
            "bytes port '{dora_id}' expected UInt8, Binary, or LargeBinary array, got {:?}",
            array.data_type()
        )));
    };

    if slice.len() > max_payload {
        return Err(BridgeError::Codec(format!(
            "bytes port '{dora_id}' payload length {} exceeds max_payload {max_payload}",
            slice.len()
        )));
    }
    Ok(slice.to_vec())
}

fn extract_single_binary_row<'a, O: OffsetSizeTrait>(
    arr: &'a GenericBinaryArray<O>,
    dora_id: &str,
    type_name: &str,
) -> Result<&'a [u8], BridgeError> {
    if arr.len() != 1 {
        return Err(BridgeError::Codec(format!(
            "bytes port '{dora_id}' expected 1-row {type_name}, got {} rows",
            arr.len()
        )));
    }
    if arr.is_null(0) {
        return Err(BridgeError::Codec(format!(
            "bytes port '{dora_id}' received {type_name} with null row 0"
        )));
    }
    Ok(arr.value(0))
}

fn check_single_non_null(array: &dyn Array, label: &str) -> Result<(), BridgeError> {
    if array.len() != 1 {
        return Err(BridgeError::Codec(format!(
            "{label} expected 1 row, got {}",
            array.len()
        )));
    }
    if array.is_null(0) {
        return Err(BridgeError::Codec(format!("{label} row 0 is null")));
    }
    Ok(())
}

fn encode_pod_struct(
    array: &dyn Array,
    dora_id: &str,
    schema: &CompiledPodSchema,
) -> Result<Vec<u8>, BridgeError> {
    let st = array
        .as_any()
        .downcast_ref::<StructArray>()
        .ok_or_else(|| {
            BridgeError::Codec(format!(
                "pod port '{dora_id}' expected StructArray, got {:?}",
                array.data_type()
            ))
        })?;
    check_single_non_null(st, &format!("pod port '{dora_id}' StructArray"))?;

    if st.num_columns() != schema.fields.len() {
        return Err(BridgeError::Codec(format!(
            "pod port '{dora_id}' expected {} fields, got {}",
            schema.fields.len(),
            st.num_columns()
        )));
    }

    let mut out = vec![0u8; schema.wire_size];
    for field in &schema.fields {
        let col = st.column_by_name(&field.name).ok_or_else(|| {
            BridgeError::Codec(format!(
                "pod port '{dora_id}' missing StructArray field '{}'",
                field.name
            ))
        })?;
        check_single_non_null(col.as_ref(), &format!("field '{}'", field.name))?;
        let dst = &mut out[field.offset..field.offset + field.size];
        encode_field(col.as_ref(), field, dst)?;
    }

    Ok(out)
}

fn encode_field(col: &dyn Array, field: &CompiledField, dst: &mut [u8]) -> Result<(), BridgeError> {
    match field.field_type {
        PodFieldType::Scalar(scalar) => encode_values(scalar, 1, col, &field.name, dst),
        PodFieldType::FixedArray(scalar, expected_len) => {
            let fsl = col
                .as_any()
                .downcast_ref::<FixedSizeListArray>()
                .ok_or_else(|| {
                    BridgeError::Codec(format!(
                        "field '{}' expected FixedSizeList({:?}, {expected_len}), got {:?}",
                        field.name,
                        scalar.arrow_data_type(),
                        col.data_type()
                    ))
                })?;
            if fsl.value_length() as usize != expected_len {
                return Err(BridgeError::Codec(format!(
                    "field '{}' expected FixedSizeList length {expected_len}, got {}",
                    field.name,
                    fsl.value_length()
                )));
            }
            let inner = fsl.value(0);
            if inner.len() != expected_len {
                return Err(BridgeError::Codec(format!(
                    "field '{}' inner array length {} != {expected_len}",
                    field.name,
                    inner.len()
                )));
            }
            if inner.null_count() != 0 {
                return Err(BridgeError::Codec(format!(
                    "field '{}' fixed array contains {} null element(s)",
                    field.name,
                    inner.null_count()
                )));
            }
            encode_values(scalar, expected_len, inner.as_ref(), &field.name, dst)
        }
    }
}

fn decode_pod_struct(
    bytes: &[u8],
    dora_id: &str,
    schema: &CompiledPodSchema,
) -> Result<ArrayRef, BridgeError> {
    if bytes.len() != schema.wire_size {
        return Err(BridgeError::Codec(format!(
            "pod port '{dora_id}' expected {} bytes, got {}",
            schema.wire_size,
            bytes.len()
        )));
    }

    let mut columns = Vec::with_capacity(schema.fields.len());
    for field in &schema.fields {
        let src = &bytes[field.offset..field.offset + field.size];
        columns.push(decode_field(src, field)?);
    }

    let st = StructArray::try_new(schema.arrow_fields.clone(), columns, None)
        .map_err(|err| BridgeError::Codec(format!("failed to build StructArray: {err}")))?;
    Ok(Arc::new(st))
}

fn decode_field(src: &[u8], field: &CompiledField) -> Result<ArrayRef, BridgeError> {
    match field.field_type {
        PodFieldType::Scalar(scalar) => decode_values(scalar, 1, src, &field.name),
        PodFieldType::FixedArray(scalar, len) => {
            let values = decode_values(scalar, len, src, &field.name)?;
            let item_field = Arc::new(Field::new("item", scalar.arrow_data_type(), false));
            let fsl = FixedSizeListArray::try_new(item_field, len as i32, values, None).map_err(
                |err| BridgeError::Codec(format!("failed to build FixedSizeListArray: {err}")),
            )?;
            Ok(Arc::new(fsl))
        }
    }
}

trait PodNumeric: ArrowPrimitiveType
where
    Self::Native: Copy,
{
    const ELEM_BYTES: usize;
    fn write_le(val: Self::Native, dst: &mut [u8]);
    fn read_le(src: &[u8]) -> Self::Native;
}

macro_rules! impl_pod_numeric {
    ($arrow_ty:ty, $native_ty:ty, $bytes:expr) => {
        impl PodNumeric for $arrow_ty {
            const ELEM_BYTES: usize = $bytes;

            fn write_le(val: Self::Native, dst: &mut [u8]) {
                dst.copy_from_slice(&val.to_le_bytes());
            }

            fn read_le(src: &[u8]) -> Self::Native {
                let mut buf = [0u8; $bytes];
                buf.copy_from_slice(src);
                <$native_ty>::from_le_bytes(buf)
            }
        }
    };
}

impl_pod_numeric!(UInt8Type, u8, 1);
impl_pod_numeric!(Int8Type, i8, 1);
impl_pod_numeric!(UInt16Type, u16, 2);
impl_pod_numeric!(Int16Type, i16, 2);
impl_pod_numeric!(UInt32Type, u32, 4);
impl_pod_numeric!(Int32Type, i32, 4);
impl_pod_numeric!(UInt64Type, u64, 8);
impl_pod_numeric!(Int64Type, i64, 8);
impl_pod_numeric!(Float32Type, f32, 4);
impl_pod_numeric!(Float64Type, f64, 8);

fn encode_numeric<T: PodNumeric>(
    arr: &dyn Array,
    count: usize,
    field_name: &str,
    dst: &mut [u8],
) -> Result<(), BridgeError>
where
    T::Native: Copy,
{
    let typed = arr
        .as_any()
        .downcast_ref::<PrimitiveArray<T>>()
        .ok_or_else(|| {
            BridgeError::Codec(format!(
                "field '{field_name}' expected {:?}, got {:?}",
                T::DATA_TYPE,
                arr.data_type()
            ))
        })?;
    if typed.len() != count || typed.null_count() != 0 {
        return Err(BridgeError::Codec(format!(
            "field '{field_name}' expected {count} non-null {:?} element(s)",
            T::DATA_TYPE
        )));
    }
    for (idx, chunk) in dst.chunks_exact_mut(T::ELEM_BYTES).enumerate() {
        T::write_le(typed.value(idx), chunk);
    }
    Ok(())
}

fn decode_numeric<T: PodNumeric>(count: usize, src: &[u8]) -> ArrayRef
where
    T::Native: Copy,
{
    let vals: Vec<T::Native> = src
        .chunks_exact(T::ELEM_BYTES)
        .take(count)
        .map(T::read_le)
        .collect();
    Arc::new(PrimitiveArray::<T>::from_iter_values(vals))
}

fn encode_bool(
    arr: &dyn Array,
    count: usize,
    field_name: &str,
    dst: &mut [u8],
) -> Result<(), BridgeError> {
    let typed = arr.as_any().downcast_ref::<BooleanArray>().ok_or_else(|| {
        BridgeError::Codec(format!(
            "field '{field_name}' expected Boolean, got {:?}",
            arr.data_type()
        ))
    })?;
    if typed.len() != count || typed.null_count() != 0 {
        return Err(BridgeError::Codec(format!(
            "field '{field_name}' expected {count} non-null Boolean element(s)"
        )));
    }
    for (idx, out_byte) in dst[..count].iter_mut().enumerate() {
        *out_byte = u8::from(typed.value(idx));
    }
    Ok(())
}

fn decode_bool(count: usize, src: &[u8], field_name: &str) -> Result<ArrayRef, BridgeError> {
    let mut vals = Vec::with_capacity(count);
    for (idx, &byte) in src[..count].iter().enumerate() {
        match byte {
            0 => vals.push(false),
            1 => vals.push(true),
            other => {
                return Err(BridgeError::Codec(format!(
                    "field '{field_name}' invalid bool wire byte {other} at element {idx} (expected 0 or 1)"
                )));
            }
        }
    }
    Ok(Arc::new(BooleanArray::from(vals)))
}

fn encode_values(
    scalar: PodScalarType,
    count: usize,
    arr: &dyn Array,
    field_name: &str,
    dst: &mut [u8],
) -> Result<(), BridgeError> {
    match scalar {
        PodScalarType::U8 => encode_numeric::<UInt8Type>(arr, count, field_name, dst),
        PodScalarType::I8 => encode_numeric::<Int8Type>(arr, count, field_name, dst),
        PodScalarType::U16 => encode_numeric::<UInt16Type>(arr, count, field_name, dst),
        PodScalarType::I16 => encode_numeric::<Int16Type>(arr, count, field_name, dst),
        PodScalarType::U32 => encode_numeric::<UInt32Type>(arr, count, field_name, dst),
        PodScalarType::I32 => encode_numeric::<Int32Type>(arr, count, field_name, dst),
        PodScalarType::U64 => encode_numeric::<UInt64Type>(arr, count, field_name, dst),
        PodScalarType::I64 => encode_numeric::<Int64Type>(arr, count, field_name, dst),
        PodScalarType::F32 => encode_numeric::<Float32Type>(arr, count, field_name, dst),
        PodScalarType::F64 => encode_numeric::<Float64Type>(arr, count, field_name, dst),
        PodScalarType::Bool => encode_bool(arr, count, field_name, dst),
    }
}

fn decode_values(
    scalar: PodScalarType,
    count: usize,
    src: &[u8],
    field_name: &str,
) -> Result<ArrayRef, BridgeError> {
    match scalar {
        PodScalarType::U8 => Ok(decode_numeric::<UInt8Type>(count, src)),
        PodScalarType::I8 => Ok(decode_numeric::<Int8Type>(count, src)),
        PodScalarType::U16 => Ok(decode_numeric::<UInt16Type>(count, src)),
        PodScalarType::I16 => Ok(decode_numeric::<Int16Type>(count, src)),
        PodScalarType::U32 => Ok(decode_numeric::<UInt32Type>(count, src)),
        PodScalarType::I32 => Ok(decode_numeric::<Int32Type>(count, src)),
        PodScalarType::U64 => Ok(decode_numeric::<UInt64Type>(count, src)),
        PodScalarType::I64 => Ok(decode_numeric::<Int64Type>(count, src)),
        PodScalarType::F32 => Ok(decode_numeric::<Float32Type>(count, src)),
        PodScalarType::F64 => Ok(decode_numeric::<Float64Type>(count, src)),
        PodScalarType::Bool => decode_bool(count, src, field_name),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use arrow::array::{
        BinaryArray, BooleanArray, FixedSizeListArray, Float32Array, Float64Array, Int8Array,
        Int16Array, Int32Array, Int64Array, LargeBinaryArray, StructArray, UInt8Array, UInt16Array,
        UInt32Array, UInt64Array,
    };
    use arrow::buffer::NullBuffer;
    use arrow::datatypes::{DataType, Field};
    use std::sync::Arc;

    fn pod_port(dora_id: &str, port_id: u16, packed: bool, fields: &[(&str, &str)]) -> PortConfig {
        PortConfig {
            dora_id: dora_id.to_string(),
            port_id,
            encoding: PortEncoding::Pod,
            packed,
            fields: fields
                .iter()
                .map(|(name, ty)| PodFieldSpec {
                    name: (*name).to_string(),
                    field_type: (*ty).to_string(),
                })
                .collect(),
        }
    }

    fn bytes_port(dora_id: &str, port_id: u16) -> PortConfig {
        PortConfig {
            dora_id: dora_id.to_string(),
            port_id,
            encoding: PortEncoding::Bytes,
            packed: true,
            fields: Vec::new(),
        }
    }

    #[test]
    fn pod_field_type_parse_cases() {
        assert_eq!(
            PodFieldType::parse("f32").unwrap(),
            PodFieldType::Scalar(PodScalarType::F32)
        );
        assert_eq!(
            PodFieldType::parse("bool").unwrap(),
            PodFieldType::Scalar(PodScalarType::Bool)
        );
        assert_eq!(
            PodFieldType::parse("f32[7]").unwrap(),
            PodFieldType::FixedArray(PodScalarType::F32, 7)
        );
        assert_eq!(
            PodFieldType::parse("u16[4]").unwrap(),
            PodFieldType::FixedArray(PodScalarType::U16, 4)
        );

        for invalid in [
            "", "string", "f16", "f32[]", "f32[0]", "f32[-1]", "f32[abc]", "u8[4", "u84]",
            "f32[+7]",
        ] {
            assert!(
                matches!(PodFieldType::parse(invalid), Err(BridgeError::Config(_))),
                "expected Config error for '{invalid}'"
            );
        }
    }

    #[test]
    fn bytes_codec_roundtrips_uint8_and_accepts_binary() {
        let codec = CompiledPortCodec::compile(&bytes_port("raw", 16), 64).unwrap();
        assert_eq!(codec.wire_size(), None);

        // UInt8Array round-trip
        let input = UInt8Array::from(vec![0xDE, 0xAD, 0xBE, 0xEF, 0x01]);
        let wire = codec.encode_arrow(&input).unwrap();
        assert_eq!(wire, vec![0xDE, 0xAD, 0xBE, 0xEF, 0x01]);

        let decoded = codec.decode_to_arrow(&wire).unwrap();
        let decoded_u8 = decoded
            .as_any()
            .downcast_ref::<UInt8Array>()
            .expect("decoded bytes array must be UInt8Array");
        assert_eq!(
            decoded_u8.values().as_ref(),
            &[0xDE, 0xAD, 0xBE, 0xEF, 0x01]
        );

        // Sliced UInt8Array respects offset/length
        let sliced = input.slice(1, 3);
        assert_eq!(codec.encode_arrow(&sliced).unwrap(), vec![0xAD, 0xBE, 0xEF]);

        // Empty payload
        let empty = UInt8Array::from(Vec::<u8>::new());
        assert!(codec.encode_arrow(&empty).unwrap().is_empty());
        assert_eq!(
            codec
                .decode_to_arrow(&[])
                .unwrap()
                .as_any()
                .downcast_ref::<UInt8Array>()
                .unwrap()
                .len(),
            0
        );

        // Accepts BinaryArray and LargeBinaryArray
        let bin = BinaryArray::from_vec(vec![b"hello-rtos"]);
        assert_eq!(codec.encode_arrow(&bin).unwrap(), b"hello-rtos");
        let lbin = LargeBinaryArray::from_vec(vec![b"large-bin"]);
        assert_eq!(codec.encode_arrow(&lbin).unwrap(), b"large-bin");

        // Rejects nulls, multi-row BinaryArray, wrong type, and oversize payload
        let null_u8 = UInt8Array::from(vec![Some(1), None]);
        assert!(matches!(
            codec.encode_arrow(&null_u8),
            Err(BridgeError::Codec(_))
        ));

        let multi_bin = BinaryArray::from_vec(vec![b"a", b"b"]);
        assert!(matches!(
            codec.encode_arrow(&multi_bin),
            Err(BridgeError::Codec(_))
        ));

        let wrong_type = Int32Array::from(vec![1, 2]);
        assert!(matches!(
            codec.encode_arrow(&wrong_type),
            Err(BridgeError::Codec(_))
        ));

        let too_big = UInt8Array::from(vec![0u8; 65]);
        assert!(matches!(
            codec.encode_arrow(&too_big),
            Err(BridgeError::Codec(_))
        ));
    }

    #[test]
    fn pod_packed_encodes_exact_little_endian_and_roundtrips() {
        let port = pod_port(
            "cmd_vel",
            16,
            true,
            &[("seq", "u32"), ("vx", "f32"), ("wz", "f32")],
        );
        let codec = CompiledPortCodec::compile(&port, 64).unwrap();
        assert_eq!(codec.wire_size(), Some(12));

        let seq = 0x1122_3344_u32;
        let vx = 1.25_f32;
        let wz = -0.5_f32;

        let arr = StructArray::from(vec![
            (
                Arc::new(Field::new("seq", DataType::UInt32, false)),
                Arc::new(UInt32Array::from(vec![seq])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("vx", DataType::Float32, false)),
                Arc::new(Float32Array::from(vec![vx])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("wz", DataType::Float32, false)),
                Arc::new(Float32Array::from(vec![wz])) as ArrayRef,
            ),
        ]);

        let wire = codec.encode_arrow(&arr).unwrap();
        let mut expected = Vec::new();
        expected.extend_from_slice(&seq.to_le_bytes());
        expected.extend_from_slice(&vx.to_le_bytes());
        expected.extend_from_slice(&wz.to_le_bytes());
        assert_eq!(wire, expected);
        assert_eq!(wire.len(), 12);

        let decoded = codec.decode_to_arrow(&wire).unwrap();
        let st = decoded
            .as_any()
            .downcast_ref::<StructArray>()
            .expect("decoded pod must be StructArray");
        assert_eq!(st.len(), 1);
        assert_eq!(
            st.column_by_name("seq")
                .unwrap()
                .as_any()
                .downcast_ref::<UInt32Array>()
                .unwrap()
                .value(0),
            seq
        );
        assert_eq!(
            st.column_by_name("vx")
                .unwrap()
                .as_any()
                .downcast_ref::<Float32Array>()
                .unwrap()
                .value(0),
            vx
        );
        assert_eq!(
            st.column_by_name("wz")
                .unwrap()
                .as_any()
                .downcast_ref::<Float32Array>()
                .unwrap()
                .value(0),
            wz
        );
    }

    #[test]
    fn pod_unpacked_inserts_natural_c_alignment_and_tail_padding() {
        // { flag: u8, val: u32 } -> wire_size == 8, offset(val) == 4
        let port1 = pod_port("p1", 16, false, &[("flag", "u8"), ("val", "u32")]);
        let codec1 = CompiledPortCodec::compile(&port1, 64).unwrap();
        assert_eq!(codec1.wire_size(), Some(8));
        let schema1 = codec1.pod_schema().unwrap();
        assert_eq!(schema1.fields()[0].offset, 0);
        assert_eq!(schema1.fields()[1].offset, 4);

        let arr1 = StructArray::from(vec![
            (
                Arc::new(Field::new("flag", DataType::UInt8, false)),
                Arc::new(UInt8Array::from(vec![0xAAu8])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("val", DataType::UInt32, false)),
                Arc::new(UInt32Array::from(vec![0x1234_5678_u32])) as ArrayRef,
            ),
        ]);
        let wire1 = codec1.encode_arrow(&arr1).unwrap();
        assert_eq!(wire1, vec![0xAA, 0, 0, 0, 0x78, 0x56, 0x34, 0x12]);

        let dec1 = codec1.decode_to_arrow(&wire1).unwrap();
        let st1 = dec1.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(
            st1.column_by_name("flag")
                .unwrap()
                .as_any()
                .downcast_ref::<UInt8Array>()
                .unwrap()
                .value(0),
            0xAA
        );
        assert_eq!(
            st1.column_by_name("val")
                .unwrap()
                .as_any()
                .downcast_ref::<UInt32Array>()
                .unwrap()
                .value(0),
            0x1234_5678
        );

        // { val: u32, flag: u8 } -> wire_size == 8 with 3B tail padding
        let port2 = pod_port("p2", 17, false, &[("val", "u32"), ("flag", "u8")]);
        let codec2 = CompiledPortCodec::compile(&port2, 64).unwrap();
        assert_eq!(codec2.wire_size(), Some(8));
        let schema2 = codec2.pod_schema().unwrap();
        assert_eq!(schema2.fields()[0].offset, 0);
        assert_eq!(schema2.fields()[1].offset, 4);

        let arr2 = StructArray::from(vec![
            (
                Arc::new(Field::new("val", DataType::UInt32, false)),
                Arc::new(UInt32Array::from(vec![0xCAFE_BABE_u32])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("flag", DataType::UInt8, false)),
                Arc::new(UInt8Array::from(vec![0x55u8])) as ArrayRef,
            ),
        ]);
        let wire2 = codec2.encode_arrow(&arr2).unwrap();
        assert_eq!(wire2, vec![0xBE, 0xBA, 0xFE, 0xCA, 0x55, 0, 0, 0]);

        // Arbitrary nonzero tail padding from C stack is ignored on decode.
        let dirty_tail = vec![0xBE, 0xBA, 0xFE, 0xCA, 0x55, 0xFF, 0xEE, 0xDD];
        let dec2 = codec2.decode_to_arrow(&dirty_tail).unwrap();
        let st2 = dec2.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(
            st2.column_by_name("flag")
                .unwrap()
                .as_any()
                .downcast_ref::<UInt8Array>()
                .unwrap()
                .value(0),
            0x55
        );
    }

    #[test]
    fn pod_supports_fixed_arrays() {
        let port = pod_port("arm_cmd", 16, true, &[("joints", "f32[7]")]);
        let codec = CompiledPortCodec::compile(&port, 64).unwrap();
        assert_eq!(codec.wire_size(), Some(28));

        let joints = [0.1_f32, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7];
        let item_field = Arc::new(Field::new("item", DataType::Float32, false));
        let fsl = FixedSizeListArray::try_new(
            item_field.clone(),
            7,
            Arc::new(Float32Array::from(joints.to_vec())),
            None,
        )
        .unwrap();
        let arr = StructArray::from(vec![(
            Arc::new(Field::new(
                "joints",
                DataType::FixedSizeList(item_field, 7),
                false,
            )),
            Arc::new(fsl) as ArrayRef,
        )]);

        let wire = codec.encode_arrow(&arr).unwrap();
        assert_eq!(wire.len(), 28);

        let decoded = codec.decode_to_arrow(&wire).unwrap();
        let st = decoded.as_any().downcast_ref::<StructArray>().unwrap();
        let dec_fsl = st
            .column_by_name("joints")
            .unwrap()
            .as_any()
            .downcast_ref::<FixedSizeListArray>()
            .expect("decoded joints must be FixedSizeListArray");
        assert_eq!(dec_fsl.len(), 1);
        assert_eq!(dec_fsl.value_length(), 7);
        let vals_ref = dec_fsl.value(0);
        let vals = vals_ref
            .as_any()
            .downcast_ref::<Float32Array>()
            .expect("FixedSizeList inner values must be Float32Array");
        assert_eq!(vals.values().as_ref(), &joints);
    }

    #[test]
    fn pod_supports_all_scalar_types_and_fixed_bool_array() {
        let port = pod_port(
            "all_types",
            18,
            false,
            &[
                ("a_u8", "u8"),
                ("b_i8", "i8"),
                ("c_u16", "u16"),
                ("d_i16", "i16"),
                ("e_u32", "u32"),
                ("f_i32", "i32"),
                ("g_u64", "u64"),
                ("h_i64", "i64"),
                ("i_f32", "f32"),
                ("j_f64", "f64"),
                ("k_bool", "bool"),
                ("l_bools", "bool[3]"),
            ],
        );
        let codec = CompiledPortCodec::compile(&port, 256).unwrap();

        let bool_item = Arc::new(Field::new("item", DataType::Boolean, true));
        let bool_list = FixedSizeListArray::try_new(
            bool_item.clone(),
            3,
            Arc::new(BooleanArray::from(vec![true, false, true])),
            None,
        )
        .unwrap();

        let arr = StructArray::from(vec![
            (
                Arc::new(Field::new("a_u8", DataType::UInt8, false)),
                Arc::new(UInt8Array::from(vec![250u8])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("b_i8", DataType::Int8, false)),
                Arc::new(Int8Array::from(vec![-42i8])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("c_u16", DataType::UInt16, false)),
                Arc::new(UInt16Array::from(vec![60_000u16])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("d_i16", DataType::Int16, false)),
                Arc::new(Int16Array::from(vec![-12_345i16])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("e_u32", DataType::UInt32, false)),
                Arc::new(UInt32Array::from(vec![3_000_000_000u32])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("f_i32", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![-1_000_000_000i32])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("g_u64", DataType::UInt64, false)),
                Arc::new(UInt64Array::from(vec![9_000_000_000_000u64])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("h_i64", DataType::Int64, false)),
                Arc::new(Int64Array::from(vec![-9_000_000_000_000i64])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("i_f32", DataType::Float32, false)),
                Arc::new(Float32Array::from(vec![3.25f32])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("j_f64", DataType::Float64, false)),
                Arc::new(Float64Array::from(vec![-123.456_789_f64])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("k_bool", DataType::Boolean, false)),
                Arc::new(BooleanArray::from(vec![true])) as ArrayRef,
            ),
            (
                Arc::new(Field::new(
                    "l_bools",
                    DataType::FixedSizeList(bool_item, 3),
                    false,
                )),
                Arc::new(bool_list) as ArrayRef,
            ),
        ]);

        let wire = codec.encode_arrow(&arr).unwrap();
        let dec = codec.decode_to_arrow(&wire).unwrap();
        let st = dec.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(
            st.column_by_name("b_i8")
                .unwrap()
                .as_any()
                .downcast_ref::<Int8Array>()
                .unwrap()
                .value(0),
            -42
        );
        assert_eq!(
            st.column_by_name("j_f64")
                .unwrap()
                .as_any()
                .downcast_ref::<Float64Array>()
                .unwrap()
                .value(0),
            -123.456_789
        );
        assert!(
            st.column_by_name("k_bool")
                .unwrap()
                .as_any()
                .downcast_ref::<BooleanArray>()
                .unwrap()
                .value(0)
        );
        let dec_bools_fsl = st
            .column_by_name("l_bools")
            .unwrap()
            .as_any()
            .downcast_ref::<FixedSizeListArray>()
            .unwrap();
        let inner = dec_bools_fsl.value(0);
        let bool_arr = inner.as_any().downcast_ref::<BooleanArray>().unwrap();
        assert!(bool_arr.value(0));
        assert!(!bool_arr.value(1));
        assert!(bool_arr.value(2));
    }

    #[test]
    fn pod_rejects_wrong_payload_length_and_invalid_arrow_inputs() {
        let port = pod_port("cmd", 16, true, &[("ok", "bool"), ("vals", "u16[2]")]);
        let codec = CompiledPortCodec::compile(&port, 64).unwrap();
        assert_eq!(codec.wire_size(), Some(5));

        // Wrong payload lengths never panic
        for bad in [&[][..], &[1, 2, 3, 4], &[1, 0, 0, 0, 0, 0]] {
            assert!(
                matches!(codec.decode_to_arrow(bad), Err(BridgeError::Codec(_))),
                "wrong payload len {} must return BridgeError::Codec",
                bad.len()
            );
        }

        // Invalid bool wire byte (> 1)
        assert!(matches!(
            codec.decode_to_arrow(&[2, 0, 0, 0, 0]),
            Err(BridgeError::Codec(_))
        ));

        // Wrong top-level array type
        let raw = UInt8Array::from(vec![1, 2, 3, 4, 5]);
        assert!(matches!(
            codec.encode_arrow(&raw),
            Err(BridgeError::Codec(_))
        ));

        // 2-row StructArray rejected
        let item_field = Arc::new(Field::new("item", DataType::UInt16, false));
        let two_row_fsl = FixedSizeListArray::try_new(
            item_field.clone(),
            2,
            Arc::new(UInt16Array::from(vec![1, 2, 3, 4])),
            None,
        )
        .unwrap();
        let two_row = StructArray::from(vec![
            (
                Arc::new(Field::new("ok", DataType::Boolean, false)),
                Arc::new(BooleanArray::from(vec![true, false])) as ArrayRef,
            ),
            (
                Arc::new(Field::new(
                    "vals",
                    DataType::FixedSizeList(item_field.clone(), 2),
                    false,
                )),
                Arc::new(two_row_fsl) as ArrayRef,
            ),
        ]);
        assert!(matches!(
            codec.encode_arrow(&two_row),
            Err(BridgeError::Codec(_))
        ));

        // Top-level null row in StructArray rejected without panic
        let one_row_fsl = FixedSizeListArray::try_new(
            item_field.clone(),
            2,
            Arc::new(UInt16Array::from(vec![1, 2])),
            None,
        )
        .unwrap();
        let null_top = StructArray::new(
            vec![
                Field::new("ok", DataType::Boolean, false),
                Field::new(
                    "vals",
                    DataType::FixedSizeList(item_field.clone(), 2),
                    false,
                ),
            ]
            .into(),
            vec![
                Arc::new(BooleanArray::from(vec![true])) as ArrayRef,
                Arc::new(one_row_fsl) as ArrayRef,
            ],
            Some(NullBuffer::new_null(1)),
        );
        assert!(matches!(
            codec.encode_arrow(&null_top),
            Err(BridgeError::Codec(_))
        ));

        // Wrong FixedSizeList length (3 instead of 2) rejected
        let wrong_len_fsl = FixedSizeListArray::try_new(
            item_field.clone(),
            3,
            Arc::new(UInt16Array::from(vec![1, 2, 3])),
            None,
        )
        .unwrap();
        let wrong_len = StructArray::from(vec![
            (
                Arc::new(Field::new("ok", DataType::Boolean, false)),
                Arc::new(BooleanArray::from(vec![true])) as ArrayRef,
            ),
            (
                Arc::new(Field::new(
                    "vals",
                    DataType::FixedSizeList(item_field, 3),
                    false,
                )),
                Arc::new(wrong_len_fsl) as ArrayRef,
            ),
        ]);
        assert!(matches!(
            codec.encode_arrow(&wrong_len),
            Err(BridgeError::Codec(_))
        ));

        // 0-row sliced StructArray rejected without panic
        let zero_row = two_row.slice(0, 0);
        assert!(matches!(
            codec.encode_arrow(&zero_row),
            Err(BridgeError::Codec(_))
        ));

        // Sliced 2-row StructArray selects row 1 cleanly (both scalar & FixedSizeList)
        let sliced_row1 = two_row.slice(1, 1);
        let wire_row1 = codec.encode_arrow(&sliced_row1).unwrap();
        assert_eq!(wire_row1, vec![0, 3, 0, 4, 0]);

        // Duplicate and empty POD field names rejected
        let dup_field = pod_port("dup", 16, true, &[("x", "f32"), ("x", "u32")]);
        assert!(matches!(
            CompiledPortCodec::compile(&dup_field, 64),
            Err(BridgeError::Config(_))
        ));
        let empty_field = pod_port("empty", 16, true, &[(" ", "f32")]);
        assert!(matches!(
            CompiledPortCodec::compile(&empty_field, 64),
            Err(BridgeError::Config(_))
        ));
    }

    #[test]
    fn bytes_codec_rejects_empty_and_null_binary_without_panicking() {
        let codec = CompiledPortCodec::compile(&bytes_port("raw", 16), 64).unwrap();
        let nullable_bin = BinaryArray::from(vec![Some(b"a".as_slice()), None]);
        let empty_sliced_bin = nullable_bin.slice(0, 0);
        assert!(matches!(
            codec.encode_arrow(&empty_sliced_bin),
            Err(BridgeError::Codec(_))
        ));

        let null_row_bin = nullable_bin.slice(1, 1);
        assert!(matches!(
            codec.encode_arrow(&null_row_bin),
            Err(BridgeError::Codec(_))
        ));

        let empty_lbin = LargeBinaryArray::from(vec![Some(b"a".as_slice()), None]).slice(0, 0);
        assert!(matches!(
            codec.encode_arrow(&empty_lbin),
            Err(BridgeError::Codec(_))
        ));

        assert!(matches!(
            codec.decode_to_arrow(&[0u8; 65]),
            Err(BridgeError::Codec(_))
        ));
    }
}
