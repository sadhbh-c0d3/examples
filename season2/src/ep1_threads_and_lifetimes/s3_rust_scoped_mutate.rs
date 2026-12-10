use std::{sync, thread};
use parking_lot;

pub struct Foo {
    val: String,
}

#[cfg(feature = "with_errors")]
pub fn foo() -> String {
    let mut foo = Foo {
        val: String::from("10"),
    };

    foo.val = String::from("101");

    thread::scope(|s| {
        s.spawn(|| {
            foo.val += "2";
        });

        foo.val = String::from("103");
        foo.val
    })
}

#[cfg(not(feature = "with_errors"))]
pub fn foo() -> String {
    let mut foo = Foo {
        val: String::from("10"),
    };

    thread::scope(|s| {
        foo.val += "1";
        s.spawn(|| {
            foo.val += "2";
        });
    });
    foo.val += "3";
    foo.val
}

#[cfg(feature = "with_errors")]
pub fn bar() -> String {
    let mut foo = Foo {
        val: String::from("10"),
    };

    thread::scope(|s| {
        foo.val += "1";
        s.spawn(|| {
            foo.val += "2";
        });
        s.spawn(|| {
            foo.val += "3";
        });
        foo.val += "4";
    });
    foo.val += "5";
    foo.val
}

#[cfg(not(feature = "with_errors"))]
pub fn bar() -> String {
    let foo = sync::RwLock::new(Foo {
        val: String::from("10"),
    });

    thread::scope(|s| {
        foo.write().expect("Lock failed").val += "1";
        s.spawn(|| {
            foo.write().expect("Lock failed").val += "2";
        });
        s.spawn(|| {
            foo.write().expect("Lock failed").val += "3";
        });
        foo.write().expect("Lock failed").val += "4";
    });
    let mut val = foo.into_inner().expect("Into inner failed").val;
    val += "5";
    val
}

pub fn baz() -> String {
    let foo = parking_lot::RwLock::new(Foo {
        val: String::from("10"),
    });

    thread::scope(|s| {
        foo.write().val += "1";
        s.spawn(|| {
            foo.write().val += "2";
        });
        s.spawn(|| {
            foo.write().val += "3";
        });
        foo.write().val += "4";
    });
    let mut val = foo.into_inner().val;
    val += "5";
    val
}

#[cfg(test)]
mod test {
    use std::{assert_eq, collections::HashMap};

    use super::*;

    #[test]
    fn test_foo() {
        let res = foo();
        assert_eq!(res, "10123");
    }

    #[test]
    fn test_bar() {
        let res = bar();
        assert!(res.starts_with("10"));
        let counts = res.chars().fold(HashMap::new(), |mut h, c| {
            h.entry(c).and_modify(|n| *n += 1).or_insert(1);
            h
        });
        assert_eq!(counts[&'0'], 1);
        assert_eq!(counts[&'1'], 2);
        assert_eq!(counts[&'2'], 1);
        assert_eq!(counts[&'3'], 1);
        assert_eq!(counts[&'4'], 1);
        assert_eq!(counts[&'5'], 1);
    }
    
    #[test]
    fn test_baz() {
        let res = baz();
        assert!(res.starts_with("10"));
        let counts = res.chars().fold(HashMap::new(), |mut h, c| {
            h.entry(c).and_modify(|n| *n += 1).or_insert(1);
            h
        });
        assert_eq!(counts[&'0'], 1);
        assert_eq!(counts[&'1'], 2);
        assert_eq!(counts[&'2'], 1);
        assert_eq!(counts[&'3'], 1);
        assert_eq!(counts[&'4'], 1);
        assert_eq!(counts[&'5'], 1);
    }
}
