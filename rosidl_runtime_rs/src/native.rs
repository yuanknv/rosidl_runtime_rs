// Copyright 2026 Open Source Robotics Foundation, Inc.
// SPDX-License-Identifier: Apache-2.0

//! Native ROS buffer bindings shared by runtime sequences and buffer APIs.

pub use cxx::UniquePtr;
use std::fmt;

#[cxx::bridge(namespace = "rosidl_runtime_rs")]
pub mod ffi {
    // SAFETY: references borrow live native objects, slices carry their bounds,
    // and fallible C++ operations translate exceptions into Result.
    unsafe extern "C++" {
        include!("rosidl_runtime_rs/src/buffer_bridge.hpp");

        type CxxBuffer;

        fn size(self: &CxxBuffer) -> usize;
        fn create_cpu(data: &[u8]) -> Result<UniquePtr<CxxBuffer>>;
        fn clone_buffer(buffer: &CxxBuffer, error_code: &mut i32) -> Result<UniquePtr<CxxBuffer>>;
        fn are_equal(lhs: &CxxBuffer, rhs: &CxxBuffer, error_code: &mut i32) -> Result<bool>;
        fn equals_data(buffer: &CxxBuffer, data: &[u8], error_code: &mut i32) -> Result<bool>;
        fn backend_type(buffer: &CxxBuffer, error_code: &mut i32) -> Result<String>;
        fn copy_to_host(buffer: &CxxBuffer, output: &mut [u8], error_code: &mut i32) -> Result<()>;
        /// Logs once that misplaced opaque storage is copied to CPU memory before a publish.
        fn warn_misplaced_opaque_storage();
    }
}

pub use ffi::CxxBuffer;

/// A buffer allocation or transfer failure.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BufferError {
    /// A native buffer operation returned a failure code.
    Native {
        /// Operation that failed.
        operation: &'static str,
        /// Native return code.
        code: i32,
    },
    /// Host allocation failed.
    Allocation(std::string::String),
}

impl fmt::Display for BufferError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Native { operation, code } => write!(f, "{operation} failed (code {code})"),
            Self::Allocation(message) => f.write_str(message),
        }
    }
}
impl std::error::Error for BufferError {}

/// Transfer a C++ buffer into the native message sequence without copying.
pub fn into_buffer(buffer: UniquePtr<CxxBuffer>) -> Result<crate::Buffer<u8>, BufferError> {
    let size = buffer
        .as_ref()
        .ok_or(BufferError::Native {
            operation: "adopt buffer",
            code: 1,
        })?
        .size();
    // SAFETY: into_raw releases the sole owner of this non-null native buffer.
    // Sequence finalization uses the canonical native buffer destructor.
    let sequence =
        unsafe { crate::Sequence::from_owned_rosidl_buffer(buffer.into_raw().cast(), size) }
            .expect("validated native buffer");
    Ok(sequence.into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_buffer_transfers_to_sequence_and_remains_cloneable() {
        let owner = ffi::create_cpu(&[1, 2, 3]).unwrap();
        let pointer = owner.as_ref().unwrap() as *const CxxBuffer;
        let buffer = into_buffer(owner).unwrap();
        assert_eq!(
            buffer
                .as_sequence()
                .rosidl_buffer_ptr()
                .unwrap()
                .cast_const(),
            pointer.cast()
        );
        assert_eq!(buffer.backend_type().unwrap(), "cpu");
        let clone = buffer.try_clone().unwrap();
        drop(buffer);
        assert_eq!(clone.to_vec().unwrap(), [1, 2, 3]);
        assert_eq!(clone, crate::Buffer::from(vec![1u8, 2, 3]));
    }

    #[test]
    fn native_sequence_copy_replaces_cpu_and_native_storage() {
        use crate::{Sequence, SequenceAlloc};

        let source = into_buffer(ffi::create_cpu(&[2, 4, 6]).unwrap())
            .unwrap()
            .into_sequence();
        let mut target = Sequence::from(&[9u8][..]);
        assert!(u8::sequence_copy(&source, &mut target));
        assert!(target.is_rosidl_buffer());
        assert_ne!(target.rosidl_buffer_ptr(), source.rosidl_buffer_ptr());
        assert_eq!(target, source);
        assert!(u8::sequence_copy(&source, &mut target));
        drop(source);
        assert_eq!(target.try_to_vec().unwrap(), [2, 4, 6]);

        let cpu = Sequence::from(&[7u8, 8][..]);
        assert!(u8::sequence_copy(&cpu, &mut target));
        assert!(!target.is_rosidl_buffer());
        assert_eq!(target, cpu);
    }

    #[test]
    fn native_sequence_equality_compares_contents_in_both_directions() {
        for values in [vec![], vec![1, 2, 3]] {
            let native = into_buffer(ffi::create_cpu(&values).unwrap()).unwrap();
            let another = into_buffer(ffi::create_cpu(&values).unwrap()).unwrap();
            let cpu = crate::Buffer::from(values);
            assert_eq!(native, another);
            assert_eq!(native, cpu);
            assert_eq!(cpu, native);
            assert_ne!(native, crate::Buffer::from(vec![9u8, 8, 7]));
            assert_ne!(crate::Buffer::from(vec![9u8, 8, 7]), native);
            let different = into_buffer(ffi::create_cpu(&[9, 8, 7]).unwrap()).unwrap();
            assert_ne!(native, different);
        }
    }
}
