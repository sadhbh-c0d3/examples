use std::{
    println,
    thread::{self, JoinHandle},
};

pub struct Foo {
    val: String,
}

#[cfg(feature = "with_errors")]
pub fn foo() -> JoinHandle<String> {
    let foo = Foo {
        val: String::from("10"),
    };
    thread::spawn(|| foo.val.to_owned())
}

#[cfg(not(feature = "with_errors"))]
pub fn foo() -> JoinHandle<String> {
    let foo = Foo {
        val: String::from("10"),
    };
    thread::spawn(move || foo.val)
}

#[cfg(feature = "with_errors")]
pub fn bar() {
    let foo = Foo { val: "10".into() };
    thread::scope(|s| {
        s.spawn(|| {
            let v = foo.val;
            println!("bar: v={}", v)
        });
    });
    println!("bar: foo.val={}", foo.val);
}

#[cfg(not(feature = "with_errors"))]
pub fn bar() {
    let foo = Foo { val: "10".into() };
    thread::scope(|s| {
        s.spawn(|| {
            let v = &foo.val;
            println!("bar: v={}", v)
        });
    });
    println!("bar: foo.val={}", foo.val);
}

#[cfg(feature = "with_errors")]
pub fn baz() -> (String, String) {
    let foo = Foo {
        val: String::from("10"),
    };
    let (u, v) = thread::scope(|s| {
        let h1 = {
            s.spawn(|| {
                let f = foo;
                f.val.to_owned() + "1"
            })
        };
        let h2 = { s.spawn(|| foo.val.to_owned() + "2") };
        (
            h1.join().expect("Unexpected scoped thread 1 exit"),
            h2.join().expect("Unexpected scoped thread 2 exit"),
        )
    });
    (u, v)
}

#[cfg(not(feature = "with_errors"))]
pub fn baz() -> (String, String) {
    let foo = Foo {
        val: String::from("10"),
    };
    let (u, v) = thread::scope(|s| {
        let h1 = {
            s.spawn(|| {
                let f = &foo;
                f.val.to_owned() + "1"
            })
        };
        let h2 = { s.spawn(|| foo.val.to_owned() + "2") };
        (
            h1.join().expect("Unexpected scoped thread 1 exit"),
            h2.join().expect("Unexpected scoped thread 2 exit"),
        )
    });
    (u, v)
}

#[cfg(feature = "with_errors")]
pub fn baf() -> [Option<String>; 4] {
    let foo = Foo {
        val: String::from("10"),
    };
    let mut res = std::array::from_fn(|_| None);
    thread::scope(|s| {
        let mut next: &mut [Option<String>] = &mut res;
        let mut next_index = 0;
        while let Some((x, r)) = next.split_first_mut() {
            next = r;
            next_index += 1;
            let index = next_index;
            let v = foo.val;
            s.spawn({
                || {
                    *x = Some(v.to_owned() + index.to_string().as_str());
                }
            });
        }
    });
    res
}

#[cfg(not(feature = "with_errors"))]
pub fn baf() -> [Option<String>; 4] {
    let foo = Foo {
        val: String::from("10"),
    };
    let mut res = std::array::from_fn(|_| None);
    thread::scope(|s| {
        let mut next: &mut [Option<String>] = &mut res;
        let mut next_index = 0;
        while let Some((x, r)) = next.split_first_mut() {
            next = r;
            next_index += 1;
            let index = next_index;
            let v = &foo.val;
            s.spawn({
                move || {
                    *x = Some(v.to_owned() + index.to_string().as_str());
                }
            });
        }
    });
    res
}

#[cfg(test)]
mod test {
    use std::assert_eq;

    use super::*;

    #[test]
    fn test_foo() {
        let handle = foo();
        let res = handle.join().expect("Unexpected thread exit");
        assert_eq!(res, "10".to_owned());
    }

    #[test]
    fn test_bar() {
        bar();
    }

    #[test]
    fn test_baz() {
        let res = baz();
        assert_eq!(res, ("101".to_owned(), "102".to_owned()));
    }

    #[test]
    fn test_baf() {
        let res = baf().map(|x| x.unwrap_or_default());
        assert_eq!(
            res,
            [
                "101".to_owned(),
                "102".to_owned(),
                "103".to_owned(),
                "104".to_owned(),
            ]
        );
    }
}
