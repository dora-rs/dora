//! Internal node/daemon framing. A frame is fully prepared before any I/O,
//! so the synchronous and async writers share the same size guard and bytes.

use crate::{
    ENVELOPE_SIZE_HINT, MAX_MESSAGE_BYTES,
    common::{DataMessage, Timestamped},
    daemon_to_node::{DaemonReply, NodeEvent},
    node_to_daemon::DaemonRequest,
};
use serde::Serialize;
use std::{borrow::Cow, io};

/// Bodies up to this size coalesce. In larger frames, only payloads at
/// least this large warrant a separate borrowed segment.
pub const COALESCE_THRESHOLD: usize = 16 * 1024;

// Frozen postcard variant indices. The wire tests compare each split
// variant against the original derived Serialize impl, including the
// DataMessage tag nested inside Some and the timestamp after each payload.
const DATA_VEC: u32 = 0;
const SEND_MESSAGE: u32 = 2;
const EXTENSION_STORE: u32 = 9;
const EXTENSION_REQUEST: u32 = 12;
const NEXT_EVENTS: u32 = 1;
const EXTENSION_VALUE: u32 = 3;
const EXTENSION_REPLY: u32 = 5;
const INPUT: u32 = 2;
const PARAM_UPDATE: u32 = 7;

pub struct TcpFrame<'a> {
    head: Vec<u8>,
    rest: Vec<Cow<'a, [u8]>>,
}

impl<'a> TcpFrame<'a> {
    pub fn segments(&self) -> impl Iterator<Item = &[u8]> {
        std::iter::once(self.head.as_slice()).chain(self.rest.iter().map(|s| s.as_ref()))
    }

    /// Frame a body already encoded by another codec (dynamic node JSON).
    pub fn raw(body: &'a [u8]) -> io::Result<Self> {
        let mut frame = Self::new(body.len())?;
        if body.len() <= COALESCE_THRESHOLD {
            frame.head.extend_from_slice(body);
        } else {
            frame.rest.push(Cow::Borrowed(body));
        }
        Ok(frame)
    }

    fn new(len: usize) -> io::Result<Self> {
        if len > MAX_MESSAGE_BYTES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("outgoing message size {len} exceeds maximum {MAX_MESSAGE_BYTES}"),
            ));
        }
        let capacity = if len <= COALESCE_THRESHOLD {
            len
        } else {
            ENVELOPE_SIZE_HINT
        };
        let mut head = Vec::with_capacity(8 + capacity);
        head.extend_from_slice(&(len as u64).to_le_bytes());
        Ok(Self {
            head,
            rest: Vec::new(),
        })
    }

    pub fn request(request: &'a Timestamped<DaemonRequest>) -> io::Result<Self> {
        Self::encode(request, |frame| {
            // Postcard structs and tuples concatenate their fields. Enum tags
            // are varint u32s, Some is a single 1, and a byte vector is its
            // varint length followed by the bytes.
            let Timestamped { inner, timestamp } = request;
            match inner {
                DaemonRequest::SendMessage {
                    output_id,
                    metadata,
                    data: Some(DataMessage::Vec(bytes)),
                } => frame.payload(&(SEND_MESSAGE, output_id, metadata, Some(DATA_VEC)), bytes)?,
                DaemonRequest::ExtensionStore {
                    namespace,
                    key,
                    value,
                } => frame.payload(&(EXTENSION_STORE, namespace, key), value)?,
                DaemonRequest::ExtensionRequest { namespace, payload } => {
                    frame.payload(&(EXTENSION_REQUEST, namespace), payload)?
                }
                _ => return frame.control(request),
            }
            frame.control(timestamp)
        })
    }

    pub fn reply(reply: &'a DaemonReply) -> io::Result<Self> {
        Self::encode(reply, |frame| match reply {
            DaemonReply::NextEvents(events) => {
                frame.control(&(NEXT_EVENTS, events.len()))?;
                for Timestamped { inner, timestamp } in events {
                    match inner {
                        NodeEvent::Input {
                            id,
                            metadata,
                            data: Some(data),
                        } => {
                            let DataMessage::Vec(bytes) = &**data;
                            frame.payload(&(INPUT, id, metadata, Some(DATA_VEC)), bytes)?;
                        }
                        NodeEvent::ParamUpdate { key, value_json } => {
                            frame.payload(&(PARAM_UPDATE, key), value_json)?
                        }
                        _ => frame.control(inner)?,
                    }
                    frame.control(timestamp)?;
                }
                Ok(())
            }
            DaemonReply::ExtensionValue { value: Some(value) } => {
                frame.payload(&(EXTENSION_VALUE, Some(())), value)
            }
            DaemonReply::ExtensionReply { payload } => frame.payload(&EXTENSION_REPLY, payload),
            _ => frame.control(reply),
        })
    }

    fn encode(
        value: &impl Serialize,
        large: impl FnOnce(&mut Self) -> io::Result<()>,
    ) -> io::Result<Self> {
        let len = crate::serialized_size(value).map_err(io::Error::other)?;
        let mut frame = Self::new(len)?;
        if len <= COALESCE_THRESHOLD {
            frame.head = postcard::to_extend(value, frame.head).map_err(io::Error::other)?;
        } else {
            large(&mut frame)?;
        }
        if frame.segments().map(<[u8]>::len).sum::<usize>() != len + 8 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "inconsistent TCP frame size",
            ));
        }
        Ok(frame)
    }

    fn payload(&mut self, prefix: &impl Serialize, bytes: &'a [u8]) -> io::Result<()> {
        self.control(&(prefix, bytes.len()))?;
        if bytes.len() >= COALESCE_THRESHOLD {
            self.rest.push(Cow::Borrowed(bytes));
        } else {
            self.owned().extend_from_slice(bytes);
        }
        Ok(())
    }

    fn control(&mut self, value: &impl Serialize) -> io::Result<()> {
        postcard::to_io(value, self.owned()).map_err(io::Error::other)?;
        Ok(())
    }

    // Keep adjacent control fields and small payloads together, even when
    // their combined size exceeds the borrowing threshold.
    fn owned(&mut self) -> &mut Vec<u8> {
        if matches!(self.rest.last(), Some(Cow::Borrowed(_))) {
            self.rest
                .push(Cow::Owned(Vec::with_capacity(ENVELOPE_SIZE_HINT)));
        }
        self.rest.last_mut().map_or(&mut self.head, Cow::to_mut)
    }
}

#[cfg(test)]
mod tests;
