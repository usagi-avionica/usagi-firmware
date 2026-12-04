use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

macro_rules! fixint_newtype {
    ($($name:ident($int:ty)),* $(,)?) => {$(
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord,
                 Serialize, Deserialize)]
        pub struct $name(#[serde(with = "postcard::fixint::le")] pub $int);

        impl MaxSize for $name {
            const POSTCARD_MAX_SIZE: usize = core::mem::size_of::<$int>();
        }

        impl defmt::Format for $name {
            fn format(&self, f: defmt::Formatter) {
                self.0.format(f)
            }
        }

        impl From<$int> for $name {
            fn from(v: $int) -> Self { Self(v) }
        }

        impl core::ops::Deref for $name {
            type Target = $int;

            fn deref(&self) -> &Self::Target {
                        &self.0
            }
        }

        impl core::ops::DerefMut for $name {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}
    )*};
}

fixint_newtype!(
    FixI16(i16),
    FixU16(u16),
    FixI32(i32),
    FixU32(u32),
    FixU64(u64)
);
