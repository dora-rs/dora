#![cfg_attr(not(feature = "std"), no_std)]

#[cfg(all(test, not(feature = "std")))]
extern crate std;

pub mod node;
pub mod ring;
pub mod shm;
pub mod watchdog;
pub mod wire;
