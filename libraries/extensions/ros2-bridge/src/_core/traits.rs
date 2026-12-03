use array_init::array_init;

// I was going to use `std::default::Default`, however generic arrays do not implement `std::default::Default`.
pub trait InternalDefault {
    fn _default() -> Self;
}

impl<T> InternalDefault for Vec<T> {
    fn _default() -> Self {
        Self::new()
    }
}

impl<T, const N: usize> InternalDefault for [T; N]
where
    T: InternalDefault + std::fmt::Debug,
{
    fn _default() -> Self {
        array_init(|_| InternalDefault::_default())
    }
}

macro_rules! impl_trait {
    ($type: ty) => {
        impl InternalDefault for $type {
            fn _default() -> Self {
                Self::default()
            }
        }
    };
}

impl_trait!(i8);
impl_trait!(i16);
impl_trait!(i32);
impl_trait!(i64);
impl_trait!(u8);
impl_trait!(u16);
impl_trait!(u32);
impl_trait!(u64);
impl_trait!(f32);
impl_trait!(f64);
impl_trait!(bool);
impl_trait!(String);
