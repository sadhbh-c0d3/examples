#[cfg(feature = "with_errors")]
pub fn foo() -> &u32 {
    let val: u32 = 1;
    &val
}

pub struct Bar {
    val: u32,
}

pub fn bar(bar: &Bar) -> &u32 {
    &bar.val
}

#[cfg(feature = "with_errors")]
pub struct Baz {
    pub val: &u32,
}

#[cfg(feature = "with_errors")]
pub fn baz(bar: &Bar) -> Baz {
    Baz { val: &bar.val }
}

#[cfg(not(feature = "with_errors"))]
pub struct Baz<'a> {
    pub val: &'a u32,
}

#[cfg(feature = "with_warnings")]
pub fn baz(bar: &Bar) -> Baz {
    Baz { val: &bar.val }
}

#[cfg(not(feature = "with_warnings"))]
pub fn baz<'a>(bar: &'a Bar) -> Baz<'a> {
    Baz { val: &bar.val }
}

#[cfg(test)]
mod test {
    use std::assert_eq;

    use crate::ep1_threads_and_lifetimes::s1_rust_lifetimes::{bar, baz, Bar};

    #[test]
    fn test_bar() {
        let a = Bar { val: 10 };
        let b: &u32 = bar(&a);
        assert_eq!(a.val, *b);
    }

    #[test]
    fn test_baz() {
        let a = Bar { val: 10 };
        let b = baz(&a);
        assert_eq!(a.val, *b.val);
    }
}
